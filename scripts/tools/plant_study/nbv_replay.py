#!/usr/bin/env python3
"""
nbv_replay.py: the semantic next-best-view planner (scripts/nodes/semantic_nbv.py) against fixed
and random view orders, replayed offline on recorded grid views (no simulation, no arm motion).

  python3 scripts/tools/plant_study/nbv_replay.py                     # the lettuce grid
  python3 scripts/tools/plant_study/nbv_replay.py --species basil     # a species grid
  python3 scripts/tools/plant_study/nbv_replay.py --combine           # all species' results in one
      figure: docs/plant_inspection/figures/nbv_replay_species.png

Candidates: the captured views of a grid capture (data/grid_capture_baseline[/species/<s>]): each
has RGB, depth, the camera's world pose and the measured joints, so a planner choosing a view gets
exactly the image the arm took there. Unreachable grid points are not candidates (the live planner
also knows reachability before moving: IK).

Policies (the SSL-Semantic-NBV protocol's baselines, CLAUDE.md), each from the same random start
view, --trials times (start view and a +-3 cm error in the plant-centre guess are random):
  semantic    the planner, w_lesion 1, w_plant 0.1, lambda 0.06 (gain x exp(-lambda x joint travel);
              the sweep 0.03-0.25 on the lettuce, basil and spinach grids: 0.06 keeps AUC at or
              above the fixed order with about 25 % less joint travel by view 10)
  nbv_nocost  the same gain, lambda 0 (pure view gain: where the motion cost matters)
  predefined  the grid in its capture (snake) order, started at the start view
  random      a random order
Ground truth: 3000 points sampled on the target plant's mesh (as coverage_eval.py); a point is
covered by a view when it projects into the image, in front of the camera, and the rendered depth
there is within 1.5 cm of its own. R(n) = covered / all points after n views; the upper bound is
the union of all captured views. Cost(n) = cumulative weighted joint travel (semantic_nbv.JOINT_W,
radians); the arm's real energy is measured by the live node.

Outputs (--out, default results/nbv_replay/<name>/): steps.csv (policy, trial, n, view, R, cost,
stop flag), summary.json (AUC@15, R and cost at n = 5/10/15, the semantic stop point, Mann-Whitney
U of AUC against each baseline) and nbv_replay.png (R(n) and cost(n), mean and 95 % CI).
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
sys.path.insert(0, HERE)
import coverage_eval as ce  # noqa: E402
import semantic_nbv as sn  # noqa: E402
from ssl_nbv_export import quat_to_R, rz, target_plant  # noqa: E402

FX, W, H = 462.76, 640, 480
POLICIES = ("semantic", "nbv_nocost", "predefined", "random")
BUDGET = 15


def load_views(data):
    rows = [r for r in csv.DictReader(open(os.path.join(data, "metadata.csv"))) if r["status"] == "CAPTURED"]
    views = []
    for r in rows:
        rgb = os.path.join(data, r["image_name"] + "_rgb.png")
        if not os.path.exists(rgb):
            continue
        q = [float(r[f"cam_world_q{k}"]) for k in "xyzw"]
        views.append({
            "name": r["image_name"],
            "rgb": np.asarray(Image.open(rgb).convert("RGB")),
            "depth": np.asarray(Image.open(os.path.join(data, r["image_name"] + "_depth.png")), np.float64) / 1000.0,
            "R": quat_to_R(q),
            "c": np.array([float(r[f"cam_world_{k}"]) for k in "xyz"]),
            "q": np.array([float(r[f"joint_{i}"]) for i in range(1, 7)]),
        })
    return views


def gt_points(world_json, n=3000):
    world = json.load(open(world_json))
    tp = target_plant(world)
    spec = tp["sample_spec"]
    V, F = ce.load_obj(os.path.join(REPO, spec["mesh"]))
    x0, y0, z0, yaw = spec["pose"]
    Vw = (V * np.array(spec["scale"])) @ rz(yaw).T + np.array([x0, y0, z0])
    return ce.sample_mesh(Vw, F, n, seed=0), np.array(tp["center"]), float(tp.get("radius", 0.12))


def covered(view, pts):
    meta = {"R_world": view["R"], "camera_world": view["c"], "fx": FX, "w": W, "h": H}
    u, v, x = ce.project(meta, pts)
    ok = (x > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
    ui, vi = np.clip(np.nan_to_num(u).astype(int), 0, W - 1), np.clip(np.nan_to_num(v).astype(int), 0, H - 1)
    return ok & (np.abs(view["depth"][vi, ui] - x) < 0.015)


def detect(views, model_path, conf=0.25):
    from ultralytics import YOLO

    model = YOLO(model_path)
    for v in views:
        r = model(v["rgb"][..., ::-1].copy(), conf=conf, verbose=False)[0]
        names = r.names
        v["dets"] = [(b, names[int(c)], float(s)) for b, c, s in
                     zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist(), r.boxes.conf.tolist())]


def run_policy(policy, views, cov, start, centre, radius, rng, args):
    n_views = len(views)
    order, stop_n = [start], None
    planner = None
    if policy in ("semantic", "nbv_nocost"):
        planner = sn.SemanticNBV(centre, radius=radius, lam=args.lam if policy == "semantic" else 0.0,
                                 budget=BUDGET, diseased_classes=args.diseased)
        v = views[start]
        planner.observe(v["rgb"], v["depth"], v["R"], v["c"], v["dets"])
        while len(order) < min(BUDGET, n_views):
            cands = [(i, views[i]["R"], views[i]["c"], views[i]["q"]) for i in range(n_views) if i not in order]
            nxt, info = planner.choose(cands, views[order[-1]]["q"], len(order), force=True)
            if info.get("stop") and stop_n is None:
                stop_n = len(order)
            order.append(nxt)
            v = views[nxt]
            planner.observe(v["rgb"], v["depth"], v["R"], v["c"], v["dets"])
    elif policy == "predefined":
        order = [(start + k) % n_views for k in range(min(BUDGET, n_views))]
    else:
        rest = [i for i in range(n_views) if i != start]
        order += [int(i) for i in rng.permutation(rest)[: min(BUDGET, n_views) - 1]]
    seen = np.zeros(cov.shape[1], bool)
    cost, out = 0.0, []
    for n, i in enumerate(order, 1):
        seen |= cov[i]
        if n > 1:
            cost += sn.SemanticNBV.cost(views[order[n - 2]]["q"], views[i]["q"])
        out.append((n, views[i]["name"], seen.mean(), cost))
    return out, stop_n, (planner.diagnosis() if planner else None)


def ci95(x):
    x = np.asarray(x, float)
    return 1.96 * x.std(ddof=1) / math.sqrt(len(x)) if len(x) > 1 else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--species", help="a species grid (data/grid_capture_baseline/species/<s>)")
    ap.add_argument("--data")
    ap.add_argument("--world-json")
    ap.add_argument("--model", help="YOLO weights (default ~/.cache/go2-yolo/<species>_yolo11s.pt)")
    ap.add_argument("--diseased", nargs="*", default=["lettuce_diseased"], help="diseased class names")
    ap.add_argument("--trials", type=int, default=25)
    ap.add_argument("--lam", type=float, default=0.06)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out")
    ap.add_argument("--combine", action="store_true", help="one figure of every results/nbv_replay/<species>")
    a = ap.parse_args()
    if a.combine:
        return combine()
    sp = a.species or "lettuce"
    base = os.path.join(REPO, "data", "grid_capture_baseline")
    a.data = a.data or (os.path.join(base, "species", a.species) if a.species else base)
    a.world_json = a.world_json or os.path.join(
        REPO, "gazebo", "worlds", f"cropking_nft46{'_' + a.species if a.species else ''}.json")
    a.model = a.model or os.path.expanduser(f"~/.cache/go2-yolo/{sp}_yolo11s.pt")
    a.out = a.out or os.path.join(REPO, "results", "nbv_replay", sp)
    os.makedirs(a.out, exist_ok=True)

    views = load_views(a.data)
    if len(views) < 3:
        sys.exit(f"{a.data}: only {len(views)} captured views with images")
    pts, centre, radius = gt_points(a.world_json)
    cov = np.array([covered(v, pts) for v in views])
    upper = float(cov.any(axis=0).mean())
    detect(views, a.model)
    n_det = sum(bool(v["dets"]) for v in views)
    print(f"{sp}: {len(views)} views ({n_det} with a detection), upper bound R = {upper:.3f}")

    rng = np.random.default_rng(a.seed)
    rows, stops, auc = [], [], {p: [] for p in POLICIES}
    for t in range(a.trials):
        start = int(rng.integers(len(views)))
        guess = centre + rng.uniform(-0.03, 0.03, 3)
        for p in POLICIES:
            steps, stop_n, _ = run_policy(p, views, cov, start, guess, radius, np.random.default_rng(1000 * t + 1),
                                          a)
            for n, name, R, c in steps:
                rows.append({"policy": p, "trial": t, "n": n, "view": name, "R": f"{R:.4f}", "cost": f"{c:.3f}",
                             "stop": int(stop_n is not None and n == stop_n)})
            Rs = [s[2] for s in steps] + [steps[-1][2]] * (BUDGET - len(steps))
            auc[p].append(float(np.mean(Rs[:BUDGET])))
            if p == "semantic":
                stops.append((stop_n, steps[(stop_n or len(steps)) - 1][2], steps[(stop_n or len(steps)) - 1][3]))
    with open(os.path.join(a.out, "steps.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    from scipy.stats import mannwhitneyu

    summ = {"species": sp, "views": len(views), "views_with_detection": n_det, "trials": a.trials,
            "budget": BUDGET, "lambda": a.lam, "upper_bound_R": round(upper, 4), "policies": {}}
    for p in POLICIES:
        d = {"auc15_mean": round(float(np.mean(auc[p])), 4), "auc15_ci95": round(ci95(auc[p]), 4)}
        for n in (5, 10, 15):
            sel = [r for r in rows if r["policy"] == p and r["n"] == n]
            if sel:
                d[f"R@{n}"] = round(float(np.mean([float(r["R"]) for r in sel])), 4)
                d[f"cost@{n}"] = round(float(np.mean([float(r["cost"]) for r in sel])), 3)
        if p != "semantic":
            d["auc_vs_semantic_mannwhitney_p"] = float(f"{mannwhitneyu(auc['semantic'], auc[p]).pvalue:.3g}")
        summ["policies"][p] = d
    st = [s for s in stops if s[0] is not None]
    summ["semantic_stop"] = {
        "trials_stopped_before_budget": len(st),
        "views_mean": round(float(np.mean([s[0] for s in st])), 2) if st else None,
        "R_at_stop_mean": round(float(np.mean([s[1] for s in st])), 4) if st else None,
        "cost_at_stop_mean": round(float(np.mean([s[2] for s in st])), 3) if st else None,
    }
    json.dump(summ, open(os.path.join(a.out, "summary.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1))
    plot(rows, upper, sp, os.path.join(a.out, "nbv_replay.png"))


def plot(rows, upper, sp, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colours = {"semantic": "#1b7837", "nbv_nocost": "#5aae61", "predefined": "#2166ac", "random": "#b2182b"}
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    for p in POLICIES:
        for k, key in enumerate(("R", "cost")):
            ns = sorted({r["n"] for r in rows if r["policy"] == p})
            m = [np.mean([float(r[key]) for r in rows if r["policy"] == p and r["n"] == n]) for n in ns]
            c = [ci95([float(r[key]) for r in rows if r["policy"] == p and r["n"] == n]) for n in ns]
            ax[k].plot(ns, m, color=colours[p], label=p, lw=1.8)
            ax[k].fill_between(ns, np.array(m) - c, np.array(m) + c, color=colours[p], alpha=0.15, lw=0)
    ax[0].axhline(upper, color="grey", ls="--", lw=1, label="upper bound (all views)")
    ax[0].set(xlabel="views n", ylabel="coverage R(n)", title=f"{sp}: plant coverage")
    ax[1].set(xlabel="views n", ylabel="joint travel (weighted rad)", title="arm motion cost")
    ax[0].legend(fontsize=8, frameon=False)
    for x in ax:
        x.spines[["top", "right"]].set_visible(False)
        x.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(path)


def combine():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colours = {"semantic": "#1b7837", "nbv_nocost": "#5aae61", "predefined": "#2166ac", "random": "#b2182b"}
    species = [s for s in ("lettuce", "basil", "spinach", "strawberry", "tomato")
               if os.path.exists(os.path.join(REPO, "results", "nbv_replay", s, "steps.csv"))]
    fig, ax = plt.subplots(2, len(species), figsize=(3.1 * len(species), 5.6), squeeze=False)
    for j, sp in enumerate(species):
        rows = list(csv.DictReader(open(os.path.join(REPO, "results", "nbv_replay", sp, "steps.csv"))))
        summ = json.load(open(os.path.join(REPO, "results", "nbv_replay", sp, "summary.json")))
        for p in POLICIES:
            for k, key in enumerate(("R", "cost")):
                ns = sorted({int(r["n"]) for r in rows if r["policy"] == p})
                vals = [[float(r[key]) for r in rows if r["policy"] == p and int(r["n"]) == n] for n in ns]
                m, c = np.array([np.mean(v) for v in vals]), np.array([ci95(v) for v in vals])
                ax[k, j].plot(ns, m, color=colours[p], lw=1.6, label=p.replace("nbv_nocost", "no cost"))
                ax[k, j].fill_between(ns, m - c, m + c, color=colours[p], alpha=0.15, lw=0)
        ax[0, j].axhline(summ["upper_bound_R"], color="grey", ls="--", lw=1, label="all views")
        st = summ["semantic_stop"]
        if st["views_mean"]:
            ax[0, j].plot(st["views_mean"], st["R_at_stop_mean"], "v", color=colours["semantic"], ms=7,
                          label="planner stops")
        ax[0, j].set_title(f"{sp} ({summ['views']} views)", fontsize=10)
        ax[1, j].set_xlabel("views n")
        for k in range(2):
            ax[k, j].spines[["top", "right"]].set_visible(False)
            ax[k, j].grid(alpha=0.25)
    ax[0, 0].set_ylabel("coverage R(n)")
    ax[1, 0].set_ylabel("joint travel (weighted rad)")
    ax[0, 0].legend(fontsize=7, frameon=False, loc="lower right")
    fig.tight_layout()
    path = os.path.join(REPO, "docs", "plant_inspection", "figures", "nbv_replay_species.png")
    fig.savefig(path, dpi=120)
    print(path, f"{os.path.getsize(path) / 1024:.0f} KB")


if __name__ == "__main__":
    main()
