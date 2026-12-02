#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# This file imports and runs code of SSL-Semantic-NBV (Ci et al., IROS 2026,
# https://github.com/WUR-ABE/SSL-Semantic-NBV, GPL-3.0). It is therefore GPL-3.0, unlike the rest
# of this repository (MIT); see README.md in this folder. It copies none of their code: their
# clone is imported unchanged from --ssl-root.
"""
ssl_voxel_server.py: SSL-Semantic-NBV's voxel next-best-view planner (their `voxel_global_nbv`
planner, active_vision.volumetric_planner.ActivePlanner) choosing the views of OUR arm, the D1 on
the Go2, live in Gazebo. The host side of semantic_nbv_node.py --policy ssl_voxel.

  python3 ssl_voxel_server.py --container go2-sim --target lesion

Protocol (the same file exchange as nbv_detector.py; go2-sim's mounts are read-only):
  the node writes /tmp/nbv_io/<run>__v<k>.npz in the container:
    has_obs, depth (H, W) m (0 = no return), mask (H, W) uint8 (1 = target pixel: plant or
    lesion, chosen by the node from the YOLO box), cam_pos (3,), cam_R (3, 3) camera_link in the
    world (x out of the lens, y left, z up), cand_id (N,), cand_pos (N, 3), cand_R (N, 3, 3),
    grid_center (3,)
  this server copies it out, and per run keeps one of their ActivePlanner voxel grids:
    1. on the first request: init_voxel_grid(grid_size, voxel 3 mm, grid_center) as their
       compare_diff_planners.py does, with our camera (640 x 480, fx = fy = 462.76)
    2. depth_to_voxels(depth, semantics, viewpoint) for the new view: their semantics image
       (score 0.7, label 1 on target pixels), their viewpoint format (x y z, w x y z), and their
       update_roi_bbox rule for the target box (the first view with > 5 target points sets it,
       +- dim/2 in x and y, the full grid height; dim 0.8 for PLANT, 0.3 for FRUIT; later views
       with target points grow it; it is always clipped to the grid)
    3. voxel_grid.crop_grid(roi) and active_view(candidates): their volumetric gain (entropy of
       occupancy along every pixel's ray, transmittance-weighted), the best candidate wins
  and replies <run>__v<k>.json {"id": candidate id, "gain": ..., "ms": planning time, "roi": [...]}.

Their camera model: RaySampler puts the optical frame at T_oc = (0.008, 0, 0.045) m from the
camera body frame (their L515 mount). Our camera_link is the optical centre, so each pose is sent
shifted back by R @ T_oc: their rays then start where our camera is.
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time
import types

import numpy as np

T_OC = np.array([0.008, 0.0, 0.045])  # their RaySampler's optical-frame offset (body frame)
W, H, FX = 640, 480, 462.76  # the simulated D435i (gazebo/, the grid capture README)


def load_theirs(root):
    """Import their ActivePlanner from the clone, with no-op stand-ins for the ROS-only helpers
    it imports (rviz markers, geometry_msgs poses): this host runs ROS 2, their code ROS 1."""
    for sub in ("src/active_vision/src", "src/common/utils/src"):
        sys.path.insert(0, os.path.join(root, sub))
    import utils  # their package (common/utils): torch_utils is used as is

    stub = types.ModuleType("utils.utils")

    def T_from_rot_trans(rot, trans):  # same maths as theirs (a 4x4 from R and t)
        T = np.eye(4)
        T[:3, :3] = rot
        T[:3, 3:] = np.asarray(trans).T
        return T

    stub.T_from_rot_trans = T_from_rot_trans
    stub.numpy_to_pose = stub.numpy_to_pose_array = lambda *a, **k: None
    sys.modules["utils.utils"] = stub
    utils.utils = stub
    viz = types.ModuleType("utils.rviz_visualizer")

    class RvizVisualizer:
        def __getattr__(self, _):
            return lambda *a, **k: None

    viz.RvizVisualizer = RvizVisualizer
    sys.modules["utils.rviz_visualizer"] = viz
    from active_vision.volumetric_planner import ActivePlanner

    return ActivePlanner


def quat_wxyz(R):
    from scipy.spatial.transform import Rotation

    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z])


def viewpoint(pos, R):
    """Their viewpoint (x y z w x y z) for our camera_link pose."""
    return np.concatenate([np.asarray(pos) - np.asarray(R) @ T_OC, quat_wxyz(R)])


class Run:
    def __init__(self, ActivePlanner, grid_center, a):
        import torch

        self.torch = torch
        p = ActivePlanner()
        p.image_size = np.array([W, H])
        p.intrinsics = np.array([[FX, 0.0, W / 2], [0.0, FX, H / 2], [0.0, 0.0, 1.0]])
        p.init_voxel_grid(
            grid_size=np.full(3, a.grid),
            voxel_size=np.array([a.voxel]),
            grid_center=np.asarray(grid_center, float),
        )
        self.p, self.a = p, a
        self.c = np.asarray(grid_center, float)
        self.roi = None  # their node_bbox: fixed by the first view with > 5 target points

    def insert(self, depth, mask, pos, R):
        d = depth.astype(np.float32).copy()
        d[d <= 0.05] = np.nan  # their convention: NaN = no return (ray to the far plane, free)
        sem = np.zeros((H, W, 2), np.float32)
        sem[mask > 0, 0] = 0.7
        sem[mask > 0, 1] = 1.0
        self.p.depth_to_voxels(d, self.torch.tensor(sem), viewpoint(pos, R))
        # their environment.update_roi_bbox (simulation): the target box +- dim/2 in x and y and the
        # full grid height, set by the first view with > 5 target points, then grown by every later
        # one, and always clipped to the grid. The clip matters: crop_grid zeroes grid[0:x_min] and
        # a box corner outside the grid gives a negative index, which wipes nearly the whole grid.
        v, u = np.nonzero((mask > 0) & np.isfinite(d))
        z = d[v, u]
        pts = np.stack([z, -(u - W / 2) * z / FX, -(v - H / 2) * z / FX], 1) @ np.asarray(R).T + pos
        if len(pts) > 5:
            lo, hi = pts.min(0), pts.max(0)
            g = self.a.grid / 2
            box = np.array([lo[0] - self.a.dim / 2, lo[1] - self.a.dim / 2, self.c[2] - g,
                            hi[0] + self.a.dim / 2, hi[1] + self.a.dim / 2, self.c[2] + g])
            if self.roi is not None:
                box[:3] = np.minimum(box[:3], self.roi[:3])
                box[3:] = np.maximum(box[3:], self.roi[3:])
            # clip half a voxel inside: a bound exactly on the grid edge floors to index -1 in
            # float32 (their origin) and wipes the grid the same way
            h = self.a.voxel / 2
            self.roi = np.concatenate([np.maximum(box[:3], self.c - g + h), np.minimum(box[3:], self.c + g - h)])

    def choose(self, cand_pos, cand_R):
        if self.roi is not None:
            self.p.voxel_grid.crop_grid(self.roi)
        views = np.stack([viewpoint(p_, R_) for p_, R_ in zip(cand_pos, cand_R)])
        _, idx, loss, _ = self.p.active_view(views)
        return int(idx), float(1.0 - loss)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ssl-root", default=os.path.expanduser("~/files/ext/SSL-Semantic-NBV"))
    ap.add_argument("--container", default="go2-sim")
    ap.add_argument("--cio", default="/tmp/nbv_io")
    ap.add_argument("--io", default="/tmp/ssl_voxel_io")
    ap.add_argument("--target", choices=("plant", "lesion"), default="plant",
                    help="plant = their PLANT target (box dim 0.8), lesion = their FRUIT rule (0.3)")
    ap.add_argument("--grid", type=float, default=0.45, help="voxel grid edge (m), centred on the plant guess")
    ap.add_argument("--voxel", type=float, default=0.003, help="their octo_resolution")
    ap.add_argument("--stop-file", default="")
    a = ap.parse_args()
    a.dim = 0.8 if a.target == "plant" else 0.3
    ActivePlanner = load_theirs(a.ssl_root)
    os.makedirs(a.io, exist_ok=True)
    runs = {}
    running = [True]
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: running.__setitem__(0, False))
    print(f"[ssl_voxel] their planner from {a.ssl_root}, target {a.target}, watching {a.container}:{a.cio}",
          flush=True)
    n = 0
    while running[0] and not (a.stop_file and os.path.exists(a.stop_file)):
        r = subprocess.run(
            ["docker", "exec", a.container, "sh", "-c",
             f'cd {a.cio} 2>/dev/null && for f in *__v*.npz; do [ -f "$f" ] && [ ! -f "${{f%.npz}}.json" ] '
             f'&& echo "$f"; done'], capture_output=True, text=True)
        for f in r.stdout.split():
            local = os.path.join(a.io, f)
            if subprocess.run(["docker", "cp", f"{a.container}:{a.cio}/{f}", local],
                              capture_output=True).returncode != 0:
                continue
            try:
                d = dict(np.load(local))
            except Exception as e:  # half-written: next round
                print(f"[ssl_voxel] {f}: {e}", flush=True)
                continue
            rid = f.split("__v")[0]
            t0 = time.monotonic()
            if rid not in runs:
                # one run at a time: free the previous grid and ray buffers (about 1 GB each on the
                # GPU; keeping them all ran an 8 GB card out of memory after 8 runs)
                runs.clear()
                import torch

                torch.cuda.empty_cache()
                runs[rid] = Run(ActivePlanner, d["grid_center"], a)
            run = runs[rid]
            if int(d["has_obs"]):
                run.insert(d["depth"], d["mask"], d["cam_pos"], d["cam_R"])
            idx, gain = run.choose(d["cand_pos"], d["cand_R"])
            ms = (time.monotonic() - t0) * 1000
            reply = {"id": int(d["cand_id"][idx]), "gain": gain, "ms": round(ms, 1),
                     "roi": None if run.roi is None else run.roi.round(4).tolist(),
                     "n_candidates": int(len(d["cand_id"]))}
            out = local[:-4] + ".json"
            json.dump(reply, open(out, "w"))
            name = os.path.basename(out)
            subprocess.run(["docker", "cp", out, f"{a.container}:{a.cio}/{name}.part"], capture_output=True)
            subprocess.run(["docker", "exec", a.container, "mv", f"{a.cio}/{name}.part", f"{a.cio}/{name}"],
                           capture_output=True)
            n += 1
            print(f"[ssl_voxel] {f}: view {reply['id']} of {reply['n_candidates']}, gain {gain:.1f}, "
                  f"{ms:.0f} ms", flush=True)
        time.sleep(0.2)
    print(f"[ssl_voxel] stopped after {n} choices", flush=True)


if __name__ == "__main__":
    main()
