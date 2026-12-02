#!/usr/bin/env python3
"""
semantic_nbv_node.py: the arm chooses its own camera views around a plant (Gazebo, inside go2-sim;
scripts/runtime/run_semantic_nbv.sh starts it). The live test of scripts/nodes/semantic_nbv.py,
against the fixed orbit.

  python3 semantic_nbv_node.py --policy semantic --d 0.40 --out DIR --run-id R
  policies: semantic (gain x exp(-lambda x joint travel), own stop), nocost (gain only),
            predefined (the fixed sweep: shells low to high, azimuth left to right), random,
            ssl_voxel (SSL-Semantic-NBV's voxel planner and arm control on our D1, below)

1. Park as the orbit does (the plant d ahead of the arm base, the dog tail-first), set the scene.
2. Candidates: camera poses on two spheres around the plant-centre guess, r = 0.25 and 0.32 m,
   elevations -20, -10, 0, +10, +15 deg, azimuth -90 ... +90 in 15 deg steps (130 poses), each
   checked for IK and collisions once, without moving (the orbit's IK: damped least squares,
   rolls 0 / +-30, MoveIt's state validity). Unreachable poses are dropped. Every policy draws
   from the same reachable set and the same budget (15 views).
3. Per view: the policy picks a candidate; the camera is re-aimed at the planner's current
   plant-centre estimate (YOLO box + depth, refitted every view: the arm follows what the camera
   sees, not the world file) and the IK solved again (the precomputed joints if that fails);
   RRTConnect plan and execute; settle; hold 0.5 s; one wrist RGB-D frame; YOLO on it (on the
   host: nbv_detector.py --container copies the frame out of go2-sim's /tmp/nbv_io and the
   reply back in as JSON; the container's mounts are read-only); the planner fuses it. Energy is measured as the orbit does:
   integral of sum |tau_i omega_i| over the move and settling, plus the hold.
4. Writes the orbit's layout (waypoints.csv, run.json, frames/), so coverage_eval.py scores it
   unchanged, plus nbv_steps.csv (the planner's predicted gain, cost, utility, centre estimate,
   aim error against Gazebo's centre, diagnosis).

ssl_voxel: the next view is chosen by SSL-Semantic-NBV's own planner (Ci et al., IROS 2026; their
voxel_global_nbv, run unchanged from their clone by
scripts/tools/plant_study/ssl_nbv_bridge/ssl_voxel_server.py on the host, over the same file
exchange as YOLO): after each view the node sends the depth, the target pixel mask (plant, or
lesion with --ssl-target lesion) and the camera pose; their voxel grid fuses it and their
volumetric gain ranks the reachable candidates not yet visited. The arm then moves as their
ArmControl::MoveToGoal moves the ABB: a MoveIt pose goal for the camera (position 5 mm, viewing
axis 0.03 rad, roll free), MoveIt solving the IK itself; only if that fails, our joint goal from
the candidate's IK. No re-aim and no stop rule (they have neither): it runs to the budget.

The plant-centre guess is the world file's centre with a random error of up to +-3 cm (--guess-err)
per axis: the planner has to find the plant with YOLO. Watchdog as the orbit's: exit 42 on a hang.
"""

import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault("MISSION_DIR", HERE)
import orbit_waypoints as ow  # noqa: E402
import semantic_nbv as sn  # noqa: E402

sdt, fm = ow.sdt, ow.fm
RADII = (0.25, 0.32)
ELS = (-20.0, -10.0, 0.0, 10.0, 15.0)
AZS = tuple(range(-90, 91, 15))
IO = "/tmp/nbv_io"
SSL = "ssl_voxel"  # inside go2-sim; nbv_detector.py --container copies frames out and replies in


def log(msg):
    print(f"[nbv] {msg}", flush=True)


def quat_R(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class NBV(ow.Orbit):
    # ------------------------------------------------------------ frames
    def arm_to_world(self, p):
        dog = self.m.gz.dog
        yaw = dog[3] + math.pi
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([dog[0], dog[1], 0.0]) + np.array(
            [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        ) @ np.asarray(p)

    def world_to_arm(self, p):
        dog = self.m.gz.dog
        yaw = dog[3] + math.pi
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ (
            np.asarray(p) - np.array([dog[0], dog[1], 0.0])
        )

    # ------------------------------------------------------------ IK at a general aim point
    def ik_view(self, P, r, az, el, seed, n_seeds=None):
        """(joints, roll) for a camera on the sphere of radius r around P (arm frame), looking at P.
        n_seeds limits the random restarts (the candidate pre-check uses 3: about 3x faster)."""
        sv = np.array([seed[j] for j in fm.ARM_JOINTS])
        a_, e_ = math.radians(az), math.radians(el)
        C = P + r * np.array(
            [-math.cos(e_) * math.cos(a_), math.cos(e_) * math.sin(a_), math.sin(e_)]
        )
        q0 = fm.look_at(C, P)
        for roll in ow.ROLLS:
            hr = math.radians(roll) / 2
            q = ow._qmul(q0, (math.sin(hr), 0.0, 0.0, math.cos(hr))) if roll else q0
            sols = self.dls(
                C,
                quat_R(q),
                [sv] + self.seeds[: n_seeds if n_seeds is not None else None],
            )
            for qq in sorted(sols, key=lambda x: np.abs(x - sv).sum()):
                if self.state_valid(qq):
                    return dict(zip(fm.ARM_JOINTS, qq.tolist())), roll
        return None, None

    # ------------------------------------------------------------ YOLO on the host
    def detect(self, rgb_path, tag):
        import shutil

        os.makedirs(IO, exist_ok=True)
        req = os.path.join(IO, f"{tag}.jpg")
        shutil.copy(rgb_path, req + ".part")
        os.replace(req + ".part", req)
        reply = os.path.join(IO, f"{tag}.json")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60:
            self.check_clock()
            if os.path.exists(reply):
                try:
                    d = json.load(open(reply))
                    return [(b["xyxy"], b["cls"], b["conf"]) for b in d["boxes"]]
                except (ValueError, KeyError):
                    pass
            time.sleep(0.05)
        log(f"{tag}: no detector reply in 60 s (is nbv_detector.py running?)")
        return []

    # ------------------------------------------------------------ SSL-Semantic-NBV (host)
    def ssl_choose(self, req, left, obs, grid_center):
        """Their planner's choice among the candidates `left`: (candidate, reply) or (None, {})."""
        os.makedirs(IO, exist_ok=True)
        path = os.path.join(IO, f"{req}.npz")
        z = np.zeros((1, 1))
        with open(path + ".part", "wb") as f:
            np.savez(
                f,
                has_obs=int(obs is not None),
                depth=(obs["depth"] if obs else z).astype(np.float32),
                mask=(obs["mask"] if obs else z).astype(np.uint8),
                cam_pos=obs["c"] if obs else np.zeros(3),
                cam_R=obs["R"] if obs else np.eye(3),
                cand_id=np.array([c_["id"] for c_ in left]),
                cand_pos=np.array([c_["c_w"] for c_ in left]),
                cand_R=np.array([c_["R_w"] for c_ in left]),
                grid_center=np.asarray(grid_center, float),
            )
        os.replace(path + ".part", path)
        reply = os.path.join(IO, f"{req}.json")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 120:
            self.check_clock()
            if os.path.exists(reply):
                try:
                    d = json.load(open(reply))
                    return next(c_ for c_ in left if c_["id"] == d["id"]), d
                except (ValueError, KeyError, StopIteration):
                    pass
            time.sleep(0.05)
        log(f"{req}: no reply from ssl_voxel_server.py in 120 s")
        return None, {}

    def pose_goal(self, q):
        """Their arm control (ArmControl::MoveToGoal): a MoveIt pose goal for the camera, planned and
        executed in one call. (ok, plan_s, exec_s, reason)."""
        p, R = self.m.kin.pose(q)
        t0 = time.monotonic()
        ok, why, traj = self.m.move_to(
            self.m.pose_constraints(p, fm.quat_from_matrix(R))
        )
        total = time.monotonic() - t0
        te = 0.0
        try:
            tf = traj.joint_trajectory.points[-1].time_from_start
            te = tf.sec + tf.nanosec * 1e-9
        except (AttributeError, IndexError):
            pass
        return ok, max(total - te, 0.0), te, ("" if ok else f"POSE_GOAL({why})")

    @staticmethod
    def target_mask(planner, rgb, depth, R, c, dets, lesion):
        """Target pixels for their semantics image: inside the target plant's YOLO box, plant
        colours (or lesion colours inside a diseased box with lesion=True), with a depth return."""
        mask = np.zeros(depth.shape, np.uint8)
        box = planner.pick_box(np.asarray(R, float), np.asarray(c, float), dets)
        if box is None:
            return mask
        x0, y0, x1, y1 = (int(round(t)) for t in box[0])
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, depth.shape[1] - 1), min(y1, depth.shape[0] - 1)
        sub = rgb[y0 : y1 + 1, x0 : x1 + 1]
        if lesion:
            m_ = sn.lesion_pixels(sub) & (box[1] in planner.diseased)
        else:
            m_ = sn.plant_pixels(sub)
        mask[y0 : y1 + 1, x0 : x1 + 1] = m_ & (depth[y0 : y1 + 1, x0 : x1 + 1] > 0.05)
        return mask

    # ------------------------------------------------------------ the run
    def run(self):
        a = self.a
        rng = np.random.default_rng(a.seed)
        rid = a.run_id or f"{a.policy}_{int(time.time())}"
        out = os.path.join(a.out, rid)
        fdir = os.path.join(out, "frames")
        os.makedirs(fdir, exist_ok=True)
        m = self.m
        for c in (m.move, m.exec):
            c.wait_for_server(timeout_sec=120)
        self.ik.wait_for_service(timeout_sec=60)
        t0 = time.monotonic()
        while (
            m.current_q() is None or m.dog_pose() is None
        ) and time.monotonic() - t0 < 60:
            time.sleep(0.2)
        self.clear_scene()
        ok, why, _ = m.move_to(m.joint_goal(fm.STOW))
        if not ok:
            m.move_to(m.joint_goal(fm.STOW))
        vd = self.virtual_dog(a.d)
        park_err, yaw_off = self.drive_to(vd[0], vd[1], vd[3])
        log(
            f"{rid}: parked {park_err * 1000:.0f} mm / {yaw_off:+.1f} deg off (d={a.d})"
        )
        self.add_scene(m.gz.dog)

        truth_w = np.array(self.plant_rec["center"], float)
        guess_w = truth_w + rng.uniform(-a.guess_err, a.guess_err, 3)
        P0 = self.world_to_arm(guess_w)

        # candidates (no motion): IK once per pose around the guess; cached per trial seed (the
        # guess depends only on it), so every policy of a trial reuses the same candidates
        t_ik = time.monotonic()
        cands, seed = [], dict(sdt.START)
        cache = os.path.join(a.out, f"candidates_seed{a.seed}.json")
        if os.path.exists(cache):
            for c_ in json.load(open(cache)):
                q = c_["q"]
                p_cam, R = m.kin.pose(q)
                cands.append(
                    {
                        **c_,
                        "qv": np.array([q[j] for j in fm.ARM_JOINTS]),
                        "c_w": self.arm_to_world(p_cam),
                        "R_w": self.arm_R_world(R),
                    }
                )
        for r in RADII if not cands else ():
            for el in ELS:
                for az in AZS if ELS.index(el) % 2 == 0 else AZS[::-1]:
                    self.check_clock()
                    self.wp_t0 = time.monotonic()
                    q, roll = self.ik_view(P0, r, az, el, seed, n_seeds=3)
                    if q is None:
                        continue
                    seed = q
                    qv = np.array([q[j] for j in fm.ARM_JOINTS])
                    p_cam, R = m.kin.pose(q)
                    cands.append(
                        {
                            "id": len(cands),
                            "r": r,
                            "el": el,
                            "az": az,
                            "q": q,
                            "qv": qv,
                            "roll": roll,
                            "c_w": self.arm_to_world(p_cam),
                            "R_w": self.arm_R_world(R),
                        }
                    )
        if not os.path.exists(cache):
            json.dump(
                [
                    {k_: c_[k_] for k_ in ("id", "r", "el", "az", "q", "roll")}
                    for c_ in cands
                ],
                open(cache, "w"),
            )
        log(
            f"{rid}: {len(cands)} of {len(RADII) * len(ELS) * len(AZS)} candidates reachable "
            f"({time.monotonic() - t_ik:.0f} s)"
        )
        if not cands:
            return 3

        planner = sn.SemanticNBV(
            guess_w,
            radius=float(self.plant_rec.get("radius", 0.12)),
            lam=0.0 if a.policy == "nocost" else a.lam,
            budget=a.budget,
            diseased_classes=a.diseased,
        )
        if a.policy == "predefined":
            queue = list(cands)  # the sweep order of the candidate loop
        elif a.policy == "random":
            queue = [cands[i] for i in rng.permutation(len(cands))]
        start = min(
            cands, key=lambda c_: (abs(c_["el"]), abs(c_["az"]), c_["r"])
        )  # facing the plant
        visited, rows, steps = set(), [], []
        last_obs, n_req = None, 0  # ssl_voxel: the view not yet sent to their planner
        q_now, k, att, stop_reason = None, 0, 0, "budget"
        while k < a.budget:
            self.check_clock()
            left = [c_ for c_ in cands if c_["id"] not in visited]
            if not left:
                stop_reason = "no candidates"
                break
            info = {}
            if k == 0 and a.policy in ("semantic", "nocost", SSL):
                cand = start
            elif a.policy == SSL:
                cand, rep_ = self.ssl_choose(
                    f"{rid}__v{n_req:02d}", left, last_obs, guess_w
                )
                n_req += 1
                last_obs = None
                if cand is None:
                    stop_reason = "no planner reply"
                    break
                info = {"gain": rep_.get("gain", 0.0), "plan_ms": rep_.get("ms", 0.0)}
            elif a.policy in ("semantic", "nocost"):
                cid, info = planner.choose(
                    [(c_["id"], c_["R_w"], c_["c_w"], c_["qv"]) for c_ in left],
                    q_now,
                    k,
                )
                if cid is None:
                    stop_reason = info.get("reason", "stop")
                    break
                cand = cands[cid]
            else:
                cand = next(c_ for c_ in queue if c_["id"] not in visited)
            visited.add(cand["id"])
            self.wp_t0 = time.monotonic()
            # re-aim at the current centre estimate (YOLO + depth)
            P_est = self.world_to_arm(planner.centre)
            q_goal, roll = cand["q"], cand["roll"]
            if (
                a.policy in ("semantic", "nocost")
                and np.linalg.norm(planner.centre - guess_w) > 0.01
            ):
                qa, ra = self.ik_view(
                    P_est, cand["r"], cand["az"], cand["el"], cand["q"]
                )
                if qa is not None:
                    q_goal, roll = qa, ra
            # the orbit's frame naming (coverage_eval.py finds frames by it); att counts every attempt
            shell = f"r{cand['r']:.2f}el{cand['el']:+.0f}"
            tag = f"k{att:02d}_{shell}_az{cand['az']:+04d}"
            att += 1
            row = {
                "run_id": rid,
                "d": a.d,
                "r": cand["r"],
                "shell": shell,
                "waypoint_k": att - 1,
                "azimuth_deg": cand["az"],
                "elevation_deg": cand["el"],
                "ik_success": 1,
                "plan_success": 0,
                "fail_reason": "",
                "plan_time_s": "",
                "exec_time_s": "",
                "settle_time_s": "",
                "hold_energy_j": "",
                "exec_energy_j": "",
                "camera_x": "",
                "camera_y": "",
                "camera_z": "",
                "dist_to_plant_m": "",
                "park_error_m": f"{park_err:.4f}",
            }
            ts = time.monotonic()
            control = "joint_goal"
            if a.policy == SSL:
                ok, tp, te, why = self.pose_goal(q_goal)
                control = "pose_goal"
                if not ok:
                    log(f"{rid} {tag}: {why}, falling back to the joint goal")
                    ok, tp2, te, why2 = self.plan_exec(q_goal)
                    tp, why, control = tp + tp2, (why2 or why), "joint_goal_fallback"
            else:
                ok, tp, te, why = self.plan_exec(q_goal)
            row["plan_time_s"] = f"{tp:.3f}"
            if not ok:
                row["fail_reason"] = why
                row["plan_success"] = int(why.startswith("EXEC_FAIL"))
                rows.append(row)
                log(f"{rid} {tag}: {why}")
                continue  # a failed view does not use the budget
            row["plan_success"] = 1
            tsettle = self.settle()
            te_end = time.monotonic()
            th = time.monotonic()
            time.sleep(0.5)
            hold = self.js_window(th, time.monotonic())
            tau = (
                np.mean([[abs(x) for x in s_[3]] for s_ in hold], axis=0)
                if hold
                else np.zeros(6)
            )
            metas = self.capture(fdir, tag, n=1)
            e_exec = self.energy(self.js_window(ts, te_end))
            row.update(
                exec_time_s=f"{te:.3f}",
                settle_time_s=f"{tsettle:.3f}",
                exec_energy_j=f"{e_exec:.4f}",
                hold_energy_j=f"{float(np.sum(tau)) * 0.5:.4f}",
            )
            q_now = (
                np.array([m.current_q()[j] for j in fm.ARM_JOINTS])
                if m.current_q()
                else cand["qv"]
            )
            dets = []
            if metas:
                mm = metas[0]
                cw, ca = np.array(mm["camera_world"]), np.array(mm["camera_arm"])
                row.update(
                    camera_x=f"{ca[0]:.4f}",
                    camera_y=f"{ca[1]:.4f}",
                    camera_z=f"{ca[2]:.4f}",
                    dist_to_plant_m=f"{np.linalg.norm(cw - truth_w):.4f}",
                )
                from PIL import Image

                rgb_path = os.path.join(fdir, f"{tag}_f0.jpg")
                rgb = np.asarray(Image.open(rgb_path).convert("RGB"))
                depth = np.load(os.path.join(fdir, f"{tag}_f0.npz"))["depth"].astype(
                    np.float64
                )
                dets = self.detect(rgb_path, f"{rid}_{tag}")
                # every policy feeds the model (the baselines ignore it; it logs their centre and diagnosis)
                planner.observe(rgb, depth, np.array(mm["R_world"]), cw, dets)
                if a.policy == SSL:
                    Rw = np.array(mm["R_world"])
                    last_obs = {
                        "depth": depth,
                        "mask": self.target_mask(
                            planner, rgb, depth, Rw, cw, dets, a.ssl_target == "lesion"
                        ),
                        "R": Rw,
                        "c": cw,
                    }
            rows.append(row)
            steps.append(
                {
                    "run_id": rid,
                    "k": k,
                    "waypoint_k": att - 1,
                    "candidate": cand["id"],
                    "r": cand["r"],
                    "el": cand["el"],
                    "az": cand["az"],
                    "roll_deg": roll,
                    "pred_new": f"{info.get('new', 0):.1f}",
                    "pred_new_lesion": f"{info.get('new_lesion', 0):.1f}",
                    "gain": f"{info.get('gain', 0):.4f}",
                    "cost": f"{info.get('cost', 0):.4f}",
                    "utility": f"{info.get('utility', 0):.4f}",
                    "detections": len(dets),
                    "classes": "|".join(sorted({d_[1] for d_ in dets})),
                    "centre_x": f"{planner.centre[0]:.4f}",
                    "centre_y": f"{planner.centre[1]:.4f}",
                    "centre_z": f"{planner.centre[2]:.4f}",
                    "centre_err_mm": f"{np.linalg.norm(planner.centre - truth_w) * 1000:.1f}",
                    "p_diseased": f"{planner.diagnosis():.3f}",
                    "exec_energy_j": row["exec_energy_j"],
                    "hold_energy_j": row["hold_energy_j"],
                    "exec_time_s": row["exec_time_s"],
                    "arm_control": control,
                    "plan_ms": f"{info.get('plan_ms', 0):.0f}",
                }
            )
            log(
                f"{rid} {tag}: ok, E {e_exec:.2f} J, {len(dets)} boxes, centre err "
                f"{steps[-1]['centre_err_mm']} mm"
                + (
                    f", gain {info['gain']:.2f} cost {info['cost']:.2f}"
                    if "cost" in info
                    else ""
                )
                + (
                    f", their gain {info['gain']:.3g} ({info['plan_ms']:.0f} ms)"
                    if "plan_ms" in info
                    else ""
                )
            )
            k += 1
        m.move_to(m.joint_goal(fm.STOW))
        for name, data in (("waypoints.csv", rows), ("nbv_steps.csv", steps)):
            if data:
                with open(os.path.join(out, name), "w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
                    w.writeheader()
                    w.writerows(data)
        json.dump(
            {
                "run_id": rid,
                "policy": a.policy,
                "lambda": a.lam,
                "ssl_target": a.ssl_target if a.policy == SSL else None,
                "d": a.d,
                "r": RADII[0],
                "h_p": float(truth_w[2]),
                "plant": self.plant_rec.get("name", "target"),
                "species": self.world.get("species", "lettuce"),
                "plant_center_world": truth_w.tolist(),
                "plant_center_guess": guess_w.tolist(),
                "plant_sample_spec": self.plant_rec.get("sample_spec"),
                "dog_parked": list(m.gz.dog[:4]),
                "candidates": len(cands),
                "views": k,
                "stop_reason": stop_reason,
                "p_diseased": planner.diagnosis(),
                "base_clear": self.base_clear(a.d),
            },
            open(os.path.join(out, "run.json"), "w"),
            indent=1,
        )
        log(f"{rid}: {k} views, stop: {stop_reason} -> {out}")
        return 0

    def arm_R_world(self, R):
        yaw = self.m.gz.dog[3] + math.pi
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.asarray(R)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "--policy",
        choices=("semantic", "nocost", "predefined", "random", SSL),
        default="semantic",
    )
    ap.add_argument("--d", type=float, default=0.40)
    ap.add_argument("--lam", type=float, default=0.06)
    ap.add_argument("--budget", type=int, default=15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--guess-err", type=float, default=0.03)
    ap.add_argument("--diseased", nargs="*", default=["lettuce_diseased"])
    ap.add_argument(
        "--ssl-target",
        choices=("plant", "lesion"),
        default="plant",
        help="ssl_voxel: the target pixels sent to their planner",
    )
    ap.add_argument(
        "--plant",
        default="",
        help="a front_plants name of the world JSON (default: its target)",
    )
    ap.add_argument("--out", required=True)
    ap.add_argument("--run-id", default="")
    ap.add_argument("--world-json", default="/sim/worlds/cropking_nft46.json")
    ap.add_argument("--urdf", default="/tmp/sim-gen/d1_moveit.urdf")
    ap.add_argument("--vel-scale", type=float, default=0.3)
    a = ap.parse_args()
    a.r, a.shells, a.home, a.only_k = RADII[0], "all", None, None
    n = NBV(a)
    if (
        not a.plant
    ):  # the target's front_plants entry carries the mesh spec coverage_eval needs
        tc = n.world["target_plant"]["center"]
        n.plant_rec = next(
            (
                p
                for p in n.world["front_plants"]
                if np.allclose(p["center"][:2], tc[:2], atol=1e-6)
            ),
            n.plant_rec,
        )
    code = 1
    try:
        code = n.run()
    finally:
        for ex in n.m.executors:
            ex.shutdown()
    return code


if __name__ == "__main__":
    sys.stdout.flush()
    os._exit(main())
