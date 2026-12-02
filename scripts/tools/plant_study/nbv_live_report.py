#!/usr/bin/env python3
"""
nbv_live_report.py: the live next-best-view runs (run_semantic_nbv.sh) as curves and a table.

  python3 scripts/tools/plant_study/nbv_live_report.py --runs log/nbv_live/<tag>/runs \
      --coverage log/nbv_live/<tag>/nbv_waypoints_frames.csv --out results/nbv_live/<tag>

Per run, in the order the views were taken: R(n) = the union of the plant samples covered by
the first n views (coverage_eval.py's test, the dog-side half of the plant), energy(n) = the
measured arm energy (move + settle + hold, J), time(n) = execution + settling + planning (s).
Failed views (no plan or execution) count for time and energy spent, not as views.

Diseased plants: when the run's plant mesh has a lesion material (build_lesion_lettuce.py), the
lesion recall L(n) is reported too: 20,000 points sampled on the lesion-material faces, kept where
their texture coordinate falls on the lesion mask (the ground truth), the dog-side half; a point is
seen by a frame with the same projection and 1.5 cm depth test as the coverage.

Writes per_view.csv (one row per run and view), summary.csv (per policy: views, R at the stop
and at n = 5 / 10 / 15, AUC@15, energy and time, mean and 95 % CI over trials), summary.md and
nbv_live.png (R(n) and energy(n)).
"""
import argparse
import csv
import glob
import json
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))

BUDGET = 15
ORDER = ("semantic", "nocost", "ssl_voxel", "predefined", "random")
COLOURS = {"semantic": "#1b7837", "nocost": "#5aae61", "predefined": "#2166ac", "random": "#b2182b",
           "ssl_voxel": "#e08214"}


def ci95(x):
    x = np.asarray(x, float)
    return 1.96 * x.std(ddof=1) / math.sqrt(len(x)) if len(x) > 1 else 0.0


def lesion_points(spec, n=20000, seed=0):
    """World-frame ground-truth lesion points of a lesion lettuce (None for a healthy mesh)."""
    obj = os.path.join(REPO, spec["mesh"])
    mask_p = os.path.join(os.path.dirname(obj), "lettuce_leaf_lesion_mask.png")
    if not os.path.exists(mask_p):
        return None
    V, T, F, mat = [], [], [], None
    for line in open(obj):
        p = line.split()
        if not p:
            continue
        if p[0] == "v":
            V.append([float(x) for x in p[1:4]])
        elif p[0] == "vt":
            T.append([float(x) for x in p[1:3]])
        elif p[0] == "usemtl":
            mat = p[1]
        elif p[0] == "f" and mat == "leaf_lesion":
            idx = [(int(t.split("/")[0]) - 1, int(t.split("/")[1]) - 1) for t in p[1:]]
            F += [[idx[0], idx[k], idx[k + 1]] for k in range(1, len(idx) - 1)]
    V, T, F = np.array(V), np.array(T), np.array(F)
    a, b, c = V[F[:, 0, 0]], V[F[:, 1, 0]], V[F[:, 2, 0]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    rng = np.random.default_rng(seed)
    pick = rng.choice(len(F), n, p=area / area.sum())
    u, v = rng.random(n), rng.random(n)
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    w0 = 1 - u - v
    f = F[pick]
    P = w0[:, None] * V[f[:, 0, 0]] + u[:, None] * V[f[:, 1, 0]] + v[:, None] * V[f[:, 2, 0]]
    UV = w0[:, None] * T[f[:, 0, 1]] + u[:, None] * T[f[:, 1, 1]] + v[:, None] * T[f[:, 2, 1]]
    mask = np.asarray(Image.open(mask_p)) > 0
    H, W = mask.shape
    col = np.clip((UV[:, 0] % 1.0) * W, 0, W - 1).astype(int)
    row = np.clip((1 - UV[:, 1] % 1.0) * H, 0, H - 1).astype(int)
    P = P[mask[row, col]]
    x, y, z, yaw = spec["pose"]
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return (P * np.array(spec.get("scale", [1, 1, 1]))) @ Rz.T + np.array([x, y, z])


def frame_seen(fjson, pts):
    meta = json.load(open(fjson))
    depth = np.load(fjson.replace(".json", ".npz"))["depth"].astype(np.float32)
    R, cam = np.array(meta["R_world"]), np.array(meta["camera_world"])
    pc = (pts - cam) @ R
    x = pc[:, 0]
    fx, W, H = meta["fx"], meta["w"], meta["h"]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = W / 2 - fx * pc[:, 1] / x
        v = H / 2 - fx * pc[:, 2] / x
    ok = (x > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
    ui = np.clip(np.nan_to_num(u).astype(int), 0, W - 1)
    vi = np.clip(np.nan_to_num(v).astype(int), 0, H - 1)
    return ok & (np.abs(depth[vi, ui] - x) < 0.015)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", required=True)
    ap.add_argument("--coverage", required=True, help="coverage_eval.py's <csv>_frames.csv")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    seen = {}
    for r in csv.DictReader(open(a.coverage)):
        s = {int(i) for i in r["seen_idx"].split()} if r["seen_idx"] else set()
        seen.setdefault((r["run_id"], int(r["waypoint_k"])), set()).update(s)
    nvis = None
    per_view, runs = [], []
    for rdir in sorted(glob.glob(os.path.join(a.runs, "*"))):
        if not os.path.exists(os.path.join(rdir, "run.json")):
            continue
        run = json.load(open(os.path.join(rdir, "run.json")))
        wps = list(csv.DictReader(open(os.path.join(rdir, "waypoints.csv")))) if os.path.exists(
            os.path.join(rdir, "waypoints.csv")) else []
        cov_runs = os.path.join(os.path.dirname(a.coverage), os.path.basename(a.coverage).replace("_frames", "_runs"))
        if nvis is None and os.path.exists(cov_runs):
            nvis = int(next(csv.DictReader(open(cov_runs)))["visible_samples"])
        union, n, e, t = set(), 0, 0.0, 0.0
        les = lesion_points(run["plant_sample_spec"]) if run.get("plant_sample_spec") else None
        if les is not None:
            les = les[les[:, 0] <= run["plant_center_world"][0]]  # the dog-side half, as the coverage
            les_seen = np.zeros(len(les), bool)
        for w in wps:
            e += float(w["exec_energy_j"] or 0) + float(w["hold_energy_j"] or 0)
            t += float(w["plan_time_s"] or 0) + float(w["exec_time_s"] or 0) + float(w["settle_time_s"] or 0)
            if w["fail_reason"]:
                continue
            n += 1
            union |= seen.get((run["run_id"], int(w["waypoint_k"])), set())
            row = {"policy": run["policy"], "run_id": run["run_id"], "n": n, "R": len(union) / (nvis or 1),
                   "energy_j": e, "time_s": t, "shell": w["shell"], "azimuth_deg": w["azimuth_deg"]}
            if les is not None:
                tag = f"k{int(w['waypoint_k']):02d}_{w['shell']}_az{int(float(w['azimuth_deg'])):+04d}"
                for fj in glob.glob(os.path.join(rdir, "frames", tag + "_f*.json")):
                    les_seen |= frame_seen(fj, les)
                row["L"] = float(les_seen.mean())
            per_view.append(row)
        runs.append({"policy": run["policy"], "run_id": run["run_id"], "views": n, "stop": run.get("stop_reason"),
                     "R": len(union) / (nvis or 1), "L": float(les_seen.mean()) if les is not None else None,
                     "energy_j": e, "time_s": t, "candidates": run.get("candidates"),
                     "fails": sum(1 for w in wps if w["fail_reason"])})
    with open(os.path.join(a.out, "per_view.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(per_view[0]))
        w.writeheader()
        w.writerows({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()} for r in per_view)

    def at(run_id, n, key):
        rows = [r for r in per_view if r["run_id"] == run_id and r["n"] <= n]
        return rows[-1][key] if rows else 0.0

    summ = []
    for p in ORDER:
        rs = [r for r in runs if r["policy"] == p]
        if not rs:
            continue
        auc = [np.mean([at(r["run_id"], n, "R") for n in range(1, BUDGET + 1)]) for r in rs]
        d = {"policy": p, "trials": len(rs), "views": np.mean([r["views"] for r in rs]),
             "R_end": np.mean([r["R"] for r in rs]), "R_end_ci": ci95([r["R"] for r in rs]),
             "auc15": np.mean(auc), "auc15_ci": ci95(auc),
             "energy_j": np.mean([r["energy_j"] for r in rs]), "energy_ci": ci95([r["energy_j"] for r in rs]),
             "time_s": np.mean([r["time_s"] for r in rs]), "fails": np.mean([r["fails"] for r in rs]),
             "stops": "|".join(sorted({str(r["stop"]) for r in rs}))}
        if rs[0]["L"] is not None:
            aucl = [np.mean([at(r["run_id"], n, "L") for n in range(1, BUDGET + 1)]) for r in rs]
            d.update(L_end=np.mean([r["L"] for r in rs]), L_end_ci=ci95([r["L"] for r in rs]),
                     aucL15=np.mean(aucl), aucL15_ci=ci95(aucl))
        for n in (5, 10, 15):
            d[f"R@{n}"] = np.mean([at(r["run_id"], n, "R") for r in rs])
            if rs[0]["L"] is not None:
                d[f"L@{n}"] = np.mean([at(r["run_id"], n, "L") for r in rs])
            d[f"E@{n}"] = np.mean([at(r["run_id"], n, "energy_j") for r in rs])
        summ.append(d)
    keys = list(summ[0])
    with open(os.path.join(a.out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in s.items()} for s in summ)
    md = ["| Policy | Trials | Views | R at the end | AUC@15 | R@5 | R@10 | Energy (J) | Time (s) | Failed moves |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for s in summ:
        md.append(f"| {s['policy']} | {s['trials']} | {s['views']:.1f} | {s['R_end']:.3f} ± {s['R_end_ci']:.3f} | "
                  f"{s['auc15']:.3f} ± {s['auc15_ci']:.3f} | {s['R@5']:.3f} | {s['R@10']:.3f} | "
                  f"{s['energy_j']:.1f} ± {s['energy_ci']:.1f} | {s['time_s']:.0f} | {s['fails']:.1f} |")
    if "L_end" in summ[0]:
        md += ["", "| Policy | Lesion recall at the end | Lesion AUC@15 | L@5 | L@10 |", "|---|---|---|---|---|"]
        for s in summ:
            md.append(f"| {s['policy']} | {s['L_end']:.3f} ± {s['L_end_ci']:.3f} | {s['aucL15']:.3f} ± "
                      f"{s['aucL15_ci']:.3f} | {s['L@5']:.3f} | {s['L@10']:.3f} |")
    open(os.path.join(a.out, "summary.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))
    plot(per_view, os.path.join(a.out, "nbv_live.png"))


def plot(per_view, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    keys = ("R", "L", "energy_j") if "L" in per_view[0] else ("R", "energy_j")
    fig, ax = plt.subplots(1, len(keys), figsize=(5 * len(keys), 3.8))
    for p in ORDER:
        rows = [r for r in per_view if r["policy"] == p]
        if not rows:
            continue
        for k, key in enumerate(keys):
            ns = sorted({r["n"] for r in rows})
            vals = [[r[key] for r in rows if r["n"] == n] for n in ns]
            m = np.array([np.mean(v) for v in vals])
            c = np.array([ci95(v) for v in vals])
            ax[k].plot(ns, m, color=COLOURS[p], label=p, lw=1.8, marker="o", ms=3)
            ax[k].fill_between(ns, m - c, m + c, color=COLOURS[p], alpha=0.15, lw=0)
    ax[0].set(xlabel="views n", ylabel="coverage R(n), dog-side half", title="plant coverage")
    if len(keys) == 3:
        ax[1].set(xlabel="views n", ylabel="lesion recall L(n), dog-side half", title="lesion recall")
    ax[-1].set(xlabel="views n", ylabel="arm energy (J, measured)", title="arm energy")
    ax[0].legend(fontsize=8, frameon=False)
    for x in ax:
        x.spines[["top", "right"]].set_visible(False)
        x.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(path)


if __name__ == "__main__":
    main()
