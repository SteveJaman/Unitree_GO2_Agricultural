#!/usr/bin/env python3
"""
ssl_nbv_export.py: write the grid capture (data/grid_capture_baseline) in the data layout of
SSL-Semantic-NBV (Ci et al., IROS 2026), so the views can train and evaluate an NBV planner later.

  python3 scripts/tools/plant_study/ssl_nbv_export.py            # -> data/grid_capture_baseline/ssl_nbv/

Their layout (read from their repository; no code of theirs is used here, see
docs/plant_inspection/PLAN.md):

  <root>/simulation/meshes/plant<i>.ply                                   the plant mesh
  <root>/simulation/gt_pcd/plant<i>.pcd                                   200,000 points sampled on it
  <root>/simulation/views/plant<i>/xyzr_0_0_0_0/pcd/pcd_<row>_<col>.npy   (1, N, 6) float32
  <root>/simulation/views/plant<i>/xyzr_0_0_0_0/view/view_<row>_<col>.npy (7,) camera x y z qx qy qz qw

- pcd: the view's points in the Gazebo world frame: x, y, z (m), r, g, b (0-1); only camera depths
  below 1.5 m; averaged into 3 mm voxels (their simulation resolution). An empty or unreachable
  view is one zero point, (1, 1, 6), as their own code writes it.
- view: camera_link's pose in the world frame (x out of the lens), from the measured joints and
  the parked dog (grid_capture.py's cam_world_* columns); for views not captured, the commanded
  pose (the grid point, looking at the plant centroid, roll 0).
- Mesh and ground truth are in the same world frame, at the plant's pose and scale in the world
  SDF, so the plant offset folder is xyzr_0_0_0_0 (no extra offset, no rotation).
- Our 3-D grid (3 x * 5 y * 4 z) maps onto their rows x cols: row = z index * 3 + x index (12
  rows), col = y index (5 cols).

Extra files (their loader ignores them): viewpoints.npy (12, 5, 7), reachable.npy (12, 5), and
export_report.json with the format check and the alignment check (how close each view's points
near the plant are to the ground-truth cloud: a few mm when depth, intrinsics and poses agree).
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(REPO, "scripts", "nodes"))
import coverage_eval as ce  # noqa: E402  (our OBJ loader and area-weighted sampler)

XS = (0.35, 0.40, 0.45)
YS = (-0.20, -0.10, 0.0, 0.10, 0.20)
ZS = (0.65, 0.75, 0.85, 0.95)
W, H, HFOV = 640, 480, 1.21  # the simulated D435i (d1_go2.urdf.xacro)
FX = W / 2 / math.tan(HFOV / 2)
CX, CY = W / 2, H / 2
MAX_DEPTH, VOXEL, N_GT = 1.5, 0.003, 200_000
POSE_DIR = "xyzr_0_0_0_0"


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quat_to_R(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def R_to_quat(m):
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return np.array([(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s])
    i = int(np.argmax(np.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(max(0.0, 1.0 + m[i, i] - m[j, j] - m[k, k])) * 2
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return q


def look_at(eye, target):
    """camera_link rotation (x out of the lens, z as near up as possible) looking from eye to target."""
    x = (np.asarray(target) - np.asarray(eye)) / np.linalg.norm(np.asarray(target) - np.asarray(eye))
    z = np.array([0.0, 0.0, 1.0]) - x[2] * x
    z /= np.linalg.norm(z)
    return np.column_stack([x, np.cross(z, x), z])


def voxel_mean(pts, size):
    """Average the points (N, 6) falling in each size-metre voxel of their xyz."""
    key = np.floor(pts[:, :3] / size).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    n = np.bincount(inv)
    return np.stack([np.bincount(inv, weights=pts[:, c]) / n for c in range(pts.shape[1])], axis=1)


def view_cloud(rgb_png, depth_png, c_world, q_world):
    """(N, 6) world-frame xyz + rgb (0-1) of one view, depth < MAX_DEPTH, 3 mm voxels."""
    rgb = np.asarray(Image.open(rgb_png).convert("RGB"), dtype=np.float64) / 255.0
    z = np.asarray(Image.open(depth_png), dtype=np.float64) / 1000.0  # 16-bit PNG, millimetres
    v, u = np.mgrid[0:H, 0:W]
    ok = (z > 0) & (z < MAX_DEPTH)
    zo = z[ok]
    xo, yo = (u[ok] - CX) * zo / FX, (v[ok] - CY) * zo / FX
    # optical frame (x right, y down, z forward) -> camera_link (x forward, y left, z up)
    p_link = np.stack([zo, -xo, -yo], axis=1)
    p_world = p_link @ quat_to_R(q_world).T + np.asarray(c_world)
    pts = np.concatenate([p_world, rgb[ok]], axis=1)
    return voxel_mean(pts, VOXEL) if len(pts) else np.zeros((1, 6))


def target_plant(world):
    t = world["target_plant"]
    return next(
        p for p in world["front_plants"] if np.allclose(p["center"][:2], t["center"][:2], atol=1e-6)
    )


def write_pcd(path, xyz):
    """ASCII PCD v0.7 (open3d, PCL and their loader read it)."""
    with open(path, "w") as f:
        f.write(
            "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
            f"COUNT 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA ascii\n"
        )
        np.savetxt(f, xyz, fmt="%.5f")


def write_ply(path, V, F):
    with open(path, "w") as f:
        f.write(
            f"ply\nformat ascii 1.0\nelement vertex {len(V)}\nproperty float x\nproperty float y\n"
            f"property float z\nelement face {len(F)}\nproperty list uchar int vertex_indices\nend_header\n"
        )
        np.savetxt(f, V, fmt="%.5f")
        np.savetxt(f, np.column_stack([np.full(len(F), 3), F]), fmt="%d")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--grid", default=os.path.join(REPO, "data", "grid_capture_baseline"))
    ap.add_argument("--world-json", default=os.path.join(REPO, "gazebo", "worlds", "cropking_nft46.json"))
    ap.add_argument("--out", default="", help="data root (default: <grid>/ssl_nbv)")
    ap.add_argument("--plant-id", type=int, default=1)
    a = ap.parse_args()
    root = a.out or os.path.join(a.grid, "ssl_nbv")
    sim = os.path.join(root, "simulation")
    pdir = os.path.join(sim, "views", f"plant{a.plant_id}", POSE_DIR)
    for d in ("meshes", "gt_pcd"):
        os.makedirs(os.path.join(sim, d), exist_ok=True)
    for d in ("pcd", "view"):
        os.makedirs(os.path.join(pdir, d), exist_ok=True)

    # ground truth: the target lettuce's mesh at its pose and scale in the world SDF
    world = json.load(open(a.world_json))
    spec = target_plant(world)["sample_spec"]
    V, F = ce.load_obj(os.path.join(REPO, spec["mesh"]))
    x0, y0, z0, yaw = spec["pose"]
    Vw = (V * np.array(spec["scale"])) @ rz(yaw).T + np.array([x0, y0, z0])
    write_ply(os.path.join(sim, "meshes", f"plant{a.plant_id}.ply"), Vw, F)
    gt = ce.sample_mesh(Vw, F, N_GT, seed=0)
    write_pcd(os.path.join(sim, "gt_pcd", f"plant{a.plant_id}.pcd"), gt)
    centre = np.array(target_plant(world)["center"])

    rows = list(csv.DictReader(open(os.path.join(a.grid, "metadata.csv"))))
    cap = [r for r in rows if r["status"] == "CAPTURED"]
    if not cap or not cap[0].get("cam_world_x"):
        sys.exit("metadata.csv has no cam_world_* columns: rerun scripts/runtime/run_grid_capture.sh")
    dog = np.array([float(cap[0]["dog_x"]), float(cap[0]["dog_y"]), float(cap[0]["dog_yaw"])])
    Rd = rz(dog[2] + math.pi)  # arm frame -> world (the arm faces the dog's tail)
    plant_arm = np.array([float(cap[0][k]) for k in ("plant_x", "plant_y", "plant_z")])

    from scipy.spatial import cKDTree

    tree = cKDTree(gt)
    viewpoints = np.zeros((len(ZS) * len(XS), len(YS), 7))
    reachable = np.zeros((len(ZS) * len(XS), len(YS)), bool)
    align = []
    for r in rows:
        x, y, z = float(r["x"]), float(r["y"]), float(r["z"])
        row, col = ZS.index(z) * len(XS) + XS.index(x), YS.index(y)
        if r["status"] == "CAPTURED":
            c = np.array([float(r[f"cam_world_{k}"]) for k in "xyz"])
            q = np.array([float(r[f"cam_world_q{k}"]) for k in "xyzw"])
            n = r["image_name"]
            pts = view_cloud(os.path.join(a.grid, n + "_rgb.png"), os.path.join(a.grid, n + "_depth.png"), c, q)
            near = pts[np.linalg.norm(pts[:, :3] - centre, axis=1) < 0.15]
            if len(near):
                d, _ = tree.query(near[:, :3])
                align.append(
                    {"view": n, "points": int(len(pts)), "points_near_plant": int(len(near)),
                     "median_mm_to_gt": round(float(np.median(d)) * 1000, 2),
                     "share_within_1cm": round(float((d < 0.01).mean()), 3)}
                )
            reachable[row, col] = True
        else:
            c_arm = np.array([x, y, z])
            c = np.array([dog[0], dog[1], 0.0]) + Rd @ c_arm
            q = R_to_quat(Rd @ look_at(c_arm, plant_arm))
            pts = np.zeros((1, 6))
        viewpoints[row, col] = np.concatenate([c, q])
        np.save(os.path.join(pdir, "pcd", f"pcd_{row}_{col}.npy"), pts.reshape(1, -1, 6).astype(np.float32))
        np.save(os.path.join(pdir, "view", f"view_{row}_{col}.npy"), np.concatenate([c, q]))
    np.save(os.path.join(pdir, "viewpoints.npy"), viewpoints)
    np.save(os.path.join(pdir, "reachable.npy"), reachable)

    # format check against their layout
    problems = []
    for row in range(viewpoints.shape[0]):
        for col in range(viewpoints.shape[1]):
            p = np.load(os.path.join(pdir, "pcd", f"pcd_{row}_{col}.npy"))
            v = np.load(os.path.join(pdir, "view", f"view_{row}_{col}.npy"))
            if p.ndim != 3 or p.shape[0] != 1 or p.shape[2] != 6 or p.dtype != np.float32:
                problems.append(f"pcd_{row}_{col}: {p.shape} {p.dtype}")
            if v.shape != (7,) or abs(np.linalg.norm(v[3:]) - 1) > 1e-3:
                problems.append(f"view_{row}_{col}: {v.shape}")
    report = {
        "root": root, "plant": f"plant{a.plant_id}", "views": int(viewpoints.shape[0] * viewpoints.shape[1]),
        "reachable": int(reachable.sum()), "gt_points": N_GT, "voxel_m": VOXEL, "max_depth_m": MAX_DEPTH,
        "format_problems": problems,
        "alignment_median_mm_to_gt": round(float(np.median([v["median_mm_to_gt"] for v in align])), 2) if align else None,
        "alignment_per_view": align,
    }
    json.dump(report, open(os.path.join(root, "export_report.json"), "w"), indent=1)
    print(f"[ssl-export] {report['views']} views ({report['reachable']} captured), GT {N_GT} points -> {root}")
    print(f"[ssl-export] format problems: {len(problems)}; points near the plant: median "
          f"{report['alignment_median_mm_to_gt']} mm from the ground truth")


if __name__ == "__main__":
    main()
