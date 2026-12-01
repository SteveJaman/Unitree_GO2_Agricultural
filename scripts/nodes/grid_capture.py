#!/usr/bin/env python3
"""
grid_capture.py: a dense, regular grid of camera positions around the lettuce, one RGB image,
one depth map and the exact arm pose at each. The visual baseline dataset for the target-aware
next-best-view work (the planner itself is not part of this script).

Runs inside go2-sim next to orbit_waypoints.py, whose collision-checked IK, MoveIt planning
(RRTConnect), settle check and hang watchdog it reuses (scripts/runtime/run_grid_capture.sh
does the copying and the simulation start-up):

  python3 grid_capture.py --d 0.80 --out /tmp/grid_out

Frame. x, y, z are the camera's position in the arm-base frame MoveIt uses: the origin on the
ground under the arm base, x along the arm (towards the plant, the dog parks tail-first), y to
the left of x, z up (the lettuce centroid is at z = 0.844 m). The grid is anchored to the dog,
not to the plant:

  x in (0.35, 0.40, 0.45)   y in (-0.20, -0.10, 0.00, 0.10, 0.20)   z in (0.65, 0.75, 0.85, 0.95)

60 points. The plant is NOT at x = 0.40 (the camera would then sit inside it): the dog parks so
that the plant centroid is --d (default 0.80 m) from the arm base, which keeps the camera at least
0.35 m from the centroid (a real D435i's minimum range is about 0.28 m) and, of the stand-offs
tried (reach only), the most grid points reachable. Every camera looks at the plant centroid
(ground truth from Gazebo, so a few mm of parking error do not tilt the view), roll 0 first,
then +-30 deg about the optical axis if roll 0 has no solution.

Per point, in a boustrophedon order (z, then x, then y alternating) so consecutive points are
close: IK + collision check -> MoveIt plan and execute -> settle (max joint speed < 0.01 rad/s
for 200 ms) -> wait 0.3 s for a fresh frame -> save <name>_rgb.png (8-bit RGB) and
<name>_depth.png (16-bit grey, millimetres, 0 = no return; aligned with the RGB, the
simulated camera's depth is rendered from the same sensor), and one row in metadata.csv:

  image_name, x, y, z, joint_1..joint_6, distance_to_plant_centroid       (as specified)
  status, roll_deg, achieved_x/y/z, position_error_mm, plant_x/y/z, plan_s, exec_s, settle_s

status: CAPTURED; UNREACHABLE (no IK solution within the joint limits: the joint columns say
UNREACHABLE too); COLLISION (IK solutions exist, all collide with the scene); PLAN_FAIL or
EXEC_FAIL(code) (MoveIt). Only CAPTURED rows have images. joint_n is the measured joint angle
(rad) at capture; distance_to_plant_centroid is camera to plant centroid in metres (Gazebo
ground truth); achieved_* is the camera position from the measured joints (forward kinematics).

--resume keeps the CAPTURED, UNREACHABLE and COLLISION rows of metadata.csv and runs the other
points again (EXEC_FAIL: the effort-controlled arm's trajectory controller timed out, a transient
failure; PLAN_FAIL; NO_FRAME; and the points a Gazebo hang, exit code 42, never reached). The
`attempt` column counts the tries, and the file is rewritten in grid order at the end.
"""

import argparse
import csv
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault("MISSION_DIR", HERE)
import orbit_waypoints as ow  # noqa: E402

sdt, fm = ow.sdt, ow.fm

XS = (0.35, 0.40, 0.45)
YS = (-0.20, -0.10, 0.0, 0.10, 0.20)
ZS = (0.65, 0.75, 0.85, 0.95)
COLUMNS = (
    ["image_name", "x", "y", "z"]
    + [f"joint_{i}" for i in range(1, 7)]
    + ["distance_to_plant_centroid"]
    + [
        "status",
        "roll_deg",
        "achieved_x",
        "achieved_y",
        "achieved_z",
        "position_error_mm",
        "plant_x",
        "plant_y",
        "plant_z",
        "plan_s",
        "exec_s",
        "settle_s",
        "attempt",
        # camera_link in the Gazebo world frame (x out of the lens), and the parked dog: what the
        # SSL-Semantic-NBV export needs to put each view's point cloud in the world frame
        "cam_world_x",
        "cam_world_y",
        "cam_world_z",
        "cam_world_qx",
        "cam_world_qy",
        "cam_world_qz",
        "cam_world_qw",
        "dog_x",
        "dog_y",
        "dog_yaw",
    ]
)
STABLE = ("CAPTURED", "UNREACHABLE", "COLLISION")  # results a retry cannot change


def log(msg):
    print(f"[grid] {msg}", flush=True)


def grid_points():
    """The 60 (x, y, z) points, in capture order: z outer, x, then y alternating direction."""
    pts = []
    for iz, z in enumerate(ZS):
        for ix, x in enumerate(XS):
            ys = YS if (iz * len(XS) + ix) % 2 == 0 else YS[::-1]
            pts += [(x, y, z) for y in ys]
    return pts


def point_name(x, y, z):
    return f"img_x{x:.2f}_y{y:.2f}_z{z:.2f}"


def rot_from_quat(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class Grid(ow.Orbit):
    def look_pose(self, C, P, roll_deg):
        """(camera position, quaternion) looking at P, rolled about the optical axis."""
        q = fm.look_at(C, P)
        if roll_deg:
            hr = math.radians(roll_deg) / 2
            roll = (math.sin(hr), 0.0, 0.0, math.cos(hr))
            q = tuple(
                fm.quat_mul(q, roll) if hasattr(fm, "quat_mul") else ow._qmul(q, roll)
            )
        return C, q

    def ik_point(self, C, P, seed):
        """(joints, roll, reason): damped least-squares IK from the seed, then from the stored
        seeds, then rolled +-30 deg; the solutions nearest the seed are collision-checked with
        MoveIt; KDL last. IK_FAIL: none within the joint limits. COLLISION: all collide."""
        sv = np.array([seed[j] for j in fm.ARM_JOINTS])
        poses = {rl: self.look_pose(C, P, rl) for rl in ow.ROLLS}
        tries = [(0.0, [sv])] + [(rl, [sv] + self.seeds) for rl in ow.ROLLS]
        any_sol = False
        for roll, seeds in tries:
            Cc, q = poses[roll]
            sols = self.dls(Cc, rot_from_quat(q), seeds)
            if not sols:
                continue
            any_sol = True
            for s in sorted(sols, key=lambda s: np.abs(s - sv).sum()):
                if self.state_valid(s):
                    return dict(zip(fm.ARM_JOINTS, s.tolist())), roll, ""
        for roll in ow.ROLLS:
            q = self.ik_solve(poses[roll], seed, timeout=0.2)
            if q:
                return q, roll, ""
        return None, None, "COLLISION" if any_sol else "IK_FAIL"

    def save_frame(self, out, name, t_after):
        """Save the next colour+depth frame stamped after t_after; True when saved."""
        from PIL import Image as PILImage

        t0 = time.monotonic()
        while time.monotonic() - t0 < 10:
            time.sleep(0.03)
            col, dep = self.wrist.latest()
            if col is None or dep is None or col[0] < t_after or dep[0] < t_after:
                continue
            PILImage.fromarray(col[1]).save(os.path.join(out, name + "_rgb.png"))
            mm = np.clip(np.nan_to_num(dep[1]) * 1000.0, 0, 65535).astype(np.uint16)
            PILImage.fromarray(mm).save(os.path.join(out, name + "_depth.png"))
            return True
        return False

    def run(self):
        a = self.a
        out = a.out
        os.makedirs(out, exist_ok=True)
        m = self.m
        for c in (m.move, m.exec):
            c.wait_for_server(timeout_sec=120)
        self.ik.wait_for_service(timeout_sec=60)
        t0 = time.monotonic()
        while (
            m.current_q() is None or m.dog_pose() is None
        ) and time.monotonic() - t0 < 60:
            time.sleep(0.2)
        csv_path = os.path.join(out, "metadata.csv")
        kept, attempts = {}, {}
        if a.resume and os.path.exists(csv_path):
            for r in csv.DictReader(open(csv_path)):
                attempts[r["image_name"]] = int(r.get("attempt") or 1)
                if r["status"] in STABLE:
                    kept[r["image_name"]] = r
            log(f"resuming: keeping {len(kept)} rows, retrying the rest")
        fh = open(csv_path, "w", newline="")
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        w.writeheader()
        for r in kept.values():
            w.writerow(
                {c: r.get(c) or ("1" if c == "attempt" else "") for c in COLUMNS}
            )
        fh.flush()

        self.clear_scene()
        ok, why, _ = m.move_to(m.joint_goal(fm.STOW))
        if not ok:
            log(f"stow failed ({why}); trying again")
            m.move_to(m.joint_goal(fm.STOW))
        vd = self.virtual_dog(a.d)
        park_err, yaw_off = self.drive_to(vd[0], vd[1], vd[3])
        log(
            f"parked {park_err * 1000:.0f} mm / {yaw_off:+.1f} deg off, plant {a.d} m from the arm base"
        )
        self.add_scene(m.gz.dog)
        P = self.to_arm(self.plant, m.gz.dog)  # the plant centroid, from ground truth
        log(f"plant centroid in the arm frame: {np.round(P, 3).tolist()}")

        pts = [p for p in grid_points() if point_name(*p) not in kept]
        if a.limit:
            pts = pts[: a.limit]
        seed = dict(sdt.START)
        counts = {}
        for i, (x, y, z) in enumerate(pts):
            self.check_clock()
            self.wp_t0 = time.monotonic()
            name = point_name(x, y, z)
            row = {c: "" for c in COLUMNS}
            row.update(image_name=name, x=f"{x:.2f}", y=f"{y:.2f}", z=f"{z:.2f}")
            row["attempt"] = attempts.get(name, 0) + 1
            row.update(
                plant_x=f"{P[0]:.4f}", plant_y=f"{P[1]:.4f}", plant_z=f"{P[2]:.4f}"
            )
            C = np.array([x, y, z])
            q, roll, why = self.ik_point(C, P, seed)
            if q is None:
                row["status"] = "UNREACHABLE" if why == "IK_FAIL" else why
                if why == "IK_FAIL":
                    for k in range(1, 7):
                        row[f"joint_{k}"] = "UNREACHABLE"
            else:
                row["roll_deg"] = f"{roll:+.0f}"
                ok, tp, te, why = self.plan_exec(q)
                row.update(plan_s=f"{tp:.2f}", exec_s=f"{te:.2f}")
                if not ok:
                    row["status"] = why if why.startswith("EXEC_FAIL") else "PLAN_FAIL"
                else:
                    ts = self.settle()
                    t_after = time.time() + 0.3
                    time.sleep(0.3)
                    if self.save_frame(out, name, t_after):
                        gt = self.ground_truth()
                        qn = m.current_q()
                        p_cam, R_cam = m.kin.pose(qn)
                        dog = m.gz.dog
                        yaw = (
                            dog[3] + math.pi
                        )  # arm frame -> world (the arm faces the tail)
                        Rz = np.array(
                            [
                                [math.cos(yaw), -math.sin(yaw), 0.0],
                                [math.sin(yaw), math.cos(yaw), 0.0],
                                [0.0, 0.0, 1.0],
                            ]
                        )
                        cw = np.array([dog[0], dog[1], 0.0]) + Rz @ np.asarray(p_cam)
                        qw = fm.quat_from_matrix(Rz @ np.asarray(R_cam))
                        row.update(
                            cam_world_x=f"{cw[0]:.5f}",
                            cam_world_y=f"{cw[1]:.5f}",
                            cam_world_z=f"{cw[2]:.5f}",
                            cam_world_qx=f"{qw[0]:.6f}",
                            cam_world_qy=f"{qw[1]:.6f}",
                            cam_world_qz=f"{qw[2]:.6f}",
                            cam_world_qw=f"{qw[3]:.6f}",
                            dog_x=f"{dog[0]:.5f}",
                            dog_y=f"{dog[1]:.5f}",
                            dog_yaw=f"{dog[3]:.6f}",
                        )
                        row["status"] = "CAPTURED"
                        row["settle_s"] = f"{ts:.2f}"
                        for k, j in enumerate(fm.ARM_JOINTS, 1):
                            row[f"joint_{k}"] = f"{qn[j]:.5f}"
                        row["distance_to_plant_centroid"] = (
                            f"{gt['range']:.4f}"
                            if gt
                            else f"{np.linalg.norm(P - p_cam):.4f}"
                        )
                        row["achieved_x"], row["achieved_y"], row["achieved_z"] = (
                            f"{v:.4f}" for v in p_cam
                        )
                        row["position_error_mm"] = (
                            f"{np.linalg.norm(p_cam - C) * 1000:.1f}"
                        )
                        seed = qn
                    else:
                        row["status"] = "NO_FRAME"
            counts[row["status"]] = counts.get(row["status"], 0) + 1
            w.writerow(row)
            fh.flush()
            log(f"{i + 1}/{len(pts)} {name}: {row['status']}")
        fh.close()
        order = {
            point_name(*p): i for i, p in enumerate(grid_points())
        }  # rewrite in grid order
        rows = sorted(
            csv.DictReader(open(csv_path)), key=lambda r: order[r["image_name"]]
        )
        with open(csv_path, "w", newline="") as fo:
            wo = csv.DictWriter(fo, fieldnames=COLUMNS)
            wo.writeheader()
            wo.writerows(rows)
        m.move_to(m.joint_goal(fm.STOW))
        log(
            "done: "
            + ", ".join(f"{k} {v}" for k, v in sorted(counts.items()))
            + f" -> {out}"
        )
        return 0


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "--d",
        type=float,
        default=0.80,
        help="plant centroid distance from the arm base (m)",
    )
    ap.add_argument("--out", required=True)
    ap.add_argument(
        "--limit", type=int, default=0, help="only the first N points (a dry run)"
    )
    ap.add_argument(
        "--resume", action="store_true", help="skip the points already in metadata.csv"
    )
    ap.add_argument("--world-json", default="/sim/worlds/cropking_nft46.json")
    ap.add_argument("--urdf", default="/tmp/sim-gen/d1_moveit.urdf")
    ap.add_argument("--vel-scale", type=float, default=0.3)
    a = ap.parse_args()
    a.plant, a.home = "", None
    g = Grid(a)
    code = 1
    try:
        code = g.run()
    finally:
        for ex in g.m.executors:
            ex.shutdown()
    return code


if __name__ == "__main__":
    sys.stdout.flush()
    os._exit(main())
