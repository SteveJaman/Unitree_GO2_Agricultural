#!/usr/bin/env python3
"""
semantic_nbv.py: a target-aware, YOLO-driven next-best-view planner for the wrist camera (the
planner only: numpy, no ROS). Instead of a fixed list of camera poses, it picks the next arm pose
from what the camera has seen so far, trading the expected new view of the plant (and of its
lesions) against the arm motion it costs.

Used by:
  scripts/tools/plant_study/nbv_replay.py     offline: replays recorded views (the grid capture)
  scripts/nodes/semantic_nbv_node.py           live: drives the arm in Gazebo (orbit_waypoints)

The model of the plant (all in the world frame):
  - Envelope. An ellipsoid around the plant, sampled at N fixed directions (Fibonacci sphere).
    It starts as a sphere of the plant's nominal radius at the first centre guess and is refitted
    after each view to the plant points seen so far (5-95 % extent + 1 cm; along the viewing
    direction the centre is one lateral half-width behind the near surface, as only the near side
    is seen). Each sample keeps a
    view count across refits (the counts belong to the directions, not to the positions).
  - Semantic point map. Each view's plant-coloured depth pixels (leaf green, fruit red or lesion:
    not the rack, the channel or the wall) inside the target plant's YOLO box, within the envelope
    (enlarged), are back-projected and stored in 3 mm voxels with a label: plant, or
    lesion when the box's class is a diseased one and the pixel has the lesion colour (a stand-in
    for a lesion segmentation model; the real robot would use YOLO or SAM masks).
  - Seen. An envelope sample is seen in a view when it is in the image, in front of the camera,
    facing it (angle < 80 deg) and not hidden: the measured depth at its pixel is not more than
    4 cm in front of it. Hidden samples (the rack's channel lip, a neighbour) are remembered with
    the direction they were hidden from. A sample's remaining information halves with every view
    that sees it (0.5^k after k views): one view rarely shows a lettuce surface fully, as its own
    leaves hide parts of it, so a second and third angle still add.
  - Lesion-near. Samples within 4 cm of a lesion point.

The choice. For every reachable candidate camera pose (its IK solution is known in advance):
  predicted new samples = sum of 0.5^k over the samples the candidate would see (same test,
  without depth; a sample hidden before from within 20 deg of the candidate's direction counts
  as hidden), k = views that have seen it
  g = w_lesion * log(1 + new lesion-near samples) + w_plant * log(1 + new samples)
      (the target-aware gain of the SSL-Semantic-NBV protocol, CLAUDE.md: w1 = 1, w2 = 0.1;
       the plant term keeps it exploring while no lesion is visible)
  cost = sum_i w_i |q_i(candidate) - q_i(now)|   (joint travel, proximal joints weighted more: a
         proxy for the arm's energy; the live node measures the real energy)
  utility = g * exp(-lambda * cost); the best candidate is next. The discount is a factor, not a
  subtraction, so the trade-off does not depend on the gain's scale: the lesion term is about 10x
  the plant term once lesions are seen, and a subtracted cost then stopped mattering (the first
  live lesion runs, 2026-12-01). It stops when the best candidate would add less than stop_frac
  of the envelope and less than stop_frac of the lesion-near samples, or at the budget.
"""

import math

import numpy as np

JOINT_W = np.array(
    [1.0, 1.5, 1.5, 0.8, 0.5, 0.3]
)  # cost weights per joint (shoulder/elbow carry the arm)


def fibonacci_sphere(n):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    th = math.pi * (1 + 5**0.5) * i
    return np.stack(
        [np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], axis=1
    )


def lesion_pixels(rgb):
    """Lesion-coloured pixels (necrotic brown and chlorotic yellow): red well above blue and not
    below green, never true for leaf green or the rack (the rule of lettuce_dataset.py)."""
    r, g, b = (rgb[..., k].astype(np.int32) for k in range(3))
    return (r > 1.05 * g + 4) & (r > b + 40)


def plant_pixels(rgb):
    """Pixels that can be plant: leaf green (green above red and blue, not the rack's dark green),
    lesion colours, or ripe fruit red. Excludes the grey channel, the dark-green rack and the wall."""
    r, g, b = (rgb[..., k].astype(np.int32) for k in range(3))
    leaf = (g > r + 8) & (g > b + 15) & (g >= 55)
    fruit = (r > g + 30) & (r > b + 30) & (r >= 80)
    return leaf | fruit | lesion_pixels(rgb)


class SemanticNBV:
    def __init__(
        self,
        centre,
        radius=0.12,
        fx=462.76,
        w=640,
        h=480,
        n_env=2000,
        voxel=0.003,
        w_lesion=1.0,
        w_plant=0.1,
        lam=0.06,
        stop_frac=0.02,
        budget=15,
        diseased_classes=("lettuce_diseased",),
        lesion_near=0.04,
    ):
        self.fx, self.W, self.H = fx, w, h
        self.dirs = fibonacci_sphere(n_env)
        self.centre = np.asarray(centre, float)
        self.axes = np.full(3, radius)
        self.seen = np.zeros(
            n_env
        )  # views that have seen each sample (fractional: see observe)
        self.lesion_near = np.zeros(n_env, bool)
        self.blocked = []  # (mask over samples, unit directions sample -> camera) per view
        self.voxels = {}  # voxel key -> label (1 plant, 2 lesion)
        self.voxel = voxel
        self.w_lesion, self.w_plant, self.lam = w_lesion, w_plant, lam
        self.stop_frac, self.budget = stop_frac, budget
        self.diseased = set(diseased_classes)
        self.lesion_r = lesion_near
        self.cams = []  # camera positions of the views so far
        self.gate = 0.03  # m added to the envelope when collecting plant points (neighbours touch)
        self.p_diseased = []  # per view: the target box's diseased confidence (0 when healthy)

    # ------------------------------------------------------------ geometry
    def env_points(self):
        p = self.centre + self.dirs * self.axes
        n = self.dirs / self.axes
        return p, n / np.linalg.norm(n, axis=1, keepdims=True)

    def project(self, R, c, pts):
        pc = (pts - c) @ R  # camera_link: x out of the lens, y left, z up
        x = pc[:, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.W / 2 - self.fx * pc[:, 1] / x
            v = self.H / 2 - self.fx * pc[:, 2] / x
        return u, v, x

    def visible(self, R, c):
        """(in view and facing the camera, unit directions sample -> camera, u, v, depth)."""
        p, n = self.env_points()
        u, v, x = self.project(R, c, p)
        to_cam = c - p
        to_cam /= np.linalg.norm(to_cam, axis=1, keepdims=True)
        ok = (x > 0.1) & (x < 1.2) & (u >= 0) & (u < self.W) & (v >= 0) & (v < self.H)
        ok &= np.einsum("ij,ij->i", n, to_cam) > math.cos(math.radians(80))
        return ok, to_cam, u, v, x

    # ------------------------------------------------------------ perception
    def pick_box(self, R, c, dets):
        """The detection of the target plant: the box nearest the projected centre estimate."""
        u, v, x = self.project(R, c, self.centre[None])
        if not dets or x[0] <= 0:
            return None

        def dist(d):
            b = d[0]
            inside = b[0] <= u[0] <= b[2] and b[1] <= v[0] <= b[3]
            return (
                0 if inside else 1,
                math.hypot((b[0] + b[2]) / 2 - u[0], (b[1] + b[3]) / 2 - v[0]),
            )

        return min(dets, key=dist)

    def observe(self, rgb, depth, R, c, dets):
        """Fuse one view: rgb (H, W, 3) uint8, depth (H, W) metres (0 = none), camera_link pose
        R (3x3), c (3,) in the world, dets = [(xyxy, class_name, conf), ...] from YOLO."""
        R, c = np.asarray(R, float), np.asarray(c, float)
        box = self.pick_box(R, c, dets)
        diseased = box is not None and box[1] in self.diseased
        self.p_diseased.append(box[2] if diseased else 0.0)
        if box is not None:
            x0, y0, x1, y1 = (int(round(t)) for t in box[0])
            x0, y0 = max(x0, 0), max(y0, 0)
            x1, y1 = min(x1, self.W - 1), min(y1, self.H - 1)
            vv, uu = np.mgrid[y0 : y1 + 1, x0 : x1 + 1]
            z = depth[y0 : y1 + 1, x0 : x1 + 1]
            ok = z > 0.05
            zo, uo, vo = z[ok], uu[ok], vv[ok]
            pl = np.stack(
                [
                    zo,
                    -(uo - self.W / 2) * zo / self.fx,
                    -(vo - self.H / 2) * zo / self.fx,
                ],
                axis=1,
            )
            pw = pl @ R.T + c
            rel = (pw - self.centre) / (self.axes + self.gate)
            near = (np.einsum("ij,ij->i", rel, rel) <= 1.0) & plant_pixels(rgb[vo, uo])
            les = lesion_pixels(rgb[vo, uo]) & diseased
            for pts, lab in ((pw[near & ~les], 1), (pw[near & les], 2)):
                for k in map(tuple, np.floor(pts / self.voxel).astype(np.int64)):
                    if self.voxels.get(k, 0) < lab:
                        self.voxels[k] = lab
        # seen / hidden envelope samples (before the refit: the depth test uses this view's envelope)
        ok, to_cam, u, v, x = self.visible(R, c)
        ui = np.clip(np.nan_to_num(u).astype(int), 0, self.W - 1)
        vi = np.clip(np.nan_to_num(v).astype(int), 0, self.H - 1)
        zm = depth[vi, ui]
        hidden = ok & (zm > 0.05) & (zm < x - 0.04)
        self.seen += (ok & ~hidden).astype(float)
        self.blocked.append((hidden, to_cam))
        self.cams.append(c)
        self.refit()

    def refit(self):
        if not self.voxels:
            return
        keys = np.array(list(self.voxels.keys()))
        labs = np.array(list(self.voxels.values()))
        pts = (keys + 0.5) * self.voxel
        if len(pts) >= 200:
            # the camera sees the plant's near side only: along the horizontal viewing direction u
            # the far side is unseen, so the centre is put one lateral half-width behind the near
            # surface (a plant about as deep as it is wide), not in the middle of the points seen
            u = (
                np.mean([self.centre - c for c in self.cams], axis=0)
                if self.cams
                else np.array([1.0, 0, 0])
            )
            u[2] = 0.0
            u = u / (np.linalg.norm(u) or 1.0)
            v = np.array([-u[1], u[0], 0.0])
            pu, pv, pz = pts @ u, pts @ v, pts[:, 2]
            lo_v, hi_v = np.percentile(pv, [5, 95])
            lo_z, hi_z = np.percentile(pz, [5, 95])
            half_v, half_z = (hi_v - lo_v) / 2, (hi_z - lo_z) / 2
            c_u = np.percentile(pu, 5) + half_v
            self.centre = (
                c_u * u + (lo_v + hi_v) / 2 * v + np.array([0, 0, (lo_z + hi_z) / 2])
            )
            h = np.clip(half_v + 0.01, 0.05, 0.20)
            self.axes = np.array([h, h, np.clip(half_z + 0.01, 0.03, 0.20)])
        les = pts[labs == 2]
        if len(les):
            p, _ = self.env_points()
            from scipy.spatial import cKDTree

            d, _ = cKDTree(les).query(p, k=1)
            self.lesion_near = d < self.lesion_r

    # ------------------------------------------------------------ choice
    def predict(self, R, c):
        """(new samples, new lesion-near samples) a candidate camera pose would add."""
        ok, to_cam, _, _, _ = self.visible(np.asarray(R, float), np.asarray(c, float))
        cos20 = math.cos(math.radians(20))
        for hid, dirs in self.blocked:
            ok &= ~(hid & (np.einsum("ij,ij->i", dirs, to_cam) > cos20))
        info = np.where(
            ok, 0.5**self.seen, 0.0
        )  # what a sample still offers halves with each view
        return float(info.sum()), float(info[self.lesion_near].sum())

    def gain(self, n_new, n_les):
        return self.w_lesion * math.log1p(n_les) + self.w_plant * math.log1p(n_new)

    @staticmethod
    def cost(q_from, q_to):
        if q_from is None:
            return 0.0
        return float(np.sum(JOINT_W * np.abs(np.asarray(q_to) - np.asarray(q_from))))

    def choose(self, cands, q_now, n_done, force=False):
        """cands: [(id, R, c, q), ...] not visited yet. (best id or None to stop, details). force:
        return the best even when the stop rule fires (info["stop"] says it did; for the curves)."""
        if n_done >= self.budget or not cands:
            return None, {
                "reason": "budget" if n_done >= self.budget else "no candidates"
            }
        scored = []
        for cid, R, c, q in cands:
            n_new, n_les = self.predict(R, c)
            g, k = self.gain(n_new, n_les), self.cost(q_now, q)
            scored.append((g * math.exp(-self.lam * k), cid, n_new, n_les, g, k))
        best = max(scored, key=lambda s: s[0])
        info = {
            "utility": best[0],
            "new": best[2],
            "new_lesion": best[3],
            "gain": best[4],
            "cost": best[5],
            "stop": bool(
                best[2] < self.stop_frac * len(self.dirs)
                and best[3] < self.stop_frac * max(1, int(self.lesion_near.sum()))
            ),
        }
        if info["stop"] and not force:
            info["reason"] = "low gain"
            return None, info
        return best[1], info

    def diagnosis(self):
        """P(diseased) fused over the views so far (noisy-OR of the target box's diseased confidences)."""
        p = 1.0
        for c in self.p_diseased:
            p *= 1.0 - c
        return 1.0 - p
