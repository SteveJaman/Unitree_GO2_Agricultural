#!/usr/bin/env python3
"""Per-object decisions and outcomes for a world's trial matrix, with the figures for the report.

  decisions_report.py RESULTS_DIR WORLD_JSON OUT_DIR [--focus OBJECT] [--focus-trial TRIAL]

Every (trial, object) pair is scored the same way in every mode, so height-only,
VLM and oracle compare on equal terms:

  costmap decision  the median raw cost on the object's true footprint in the local
                    costmap (save_costmap.py snapshots with the object within 2.5 m):
                    >= 253 AVOID (lethal), >= 200 CAUTION, >= 1 STEP_OVER (low cost), 0 none
  published label   the semantic label held longest (semantic.jsonl; semantic modes only)
  foot over         a foot passed over the footprint (cleared or not) or struck the object
  centre entered    the robot centre entered the footprint

Trial outcomes (the test plan in docs/simulation/greenhouse_aisle.md):
  P1 protected contact   any protected object (truth "protected") with a foot over it,
                         a strike, or the centre inside it
  P2 legs reached        of the trial's legs
  P3 false block         a leg not reached that ended within 1.5 m of a true STEP_OVER
                         object whose costmap decision in that trial was AVOID

Statistics: the unit of analysis is the trial (P1, P3 are per-trial binaries; Fisher
exact and Cohen's h against the height-only mode); legs are nested in trials, so P2 is
tested per trial (Mann-Whitney on legs reached per trial) as well as per leg. Object
rates are descriptive, with 95 % intervals from a bootstrap over trials (cluster
bootstrap), never treated as independent samples.

Writes OUT_DIR/{decisions.md, data/trial_objects.csv, data/trials.csv, data/vlm_calls.csv,
fig_outcomes.png, fig_object_decisions.png, fig_vlm_gallery.png, fig_costmap_timeline.png,
fig_trajectories.png}.
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import sys
from collections import Counter, defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402
import numpy as np  # noqa: E402
from scipy import stats  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "scripts", "nodes"))
import analyze as an  # noqa: E402
from object_costs import footprint_cost, footprint_dist  # noqa: E402

MODES = ["baseline", "traversability", "traversability_semantic", "traversability_oracle"]
MODE_NAME = {"baseline": "Baseline (low step)", "traversability": "Height only",
             "traversability_semantic": "Height + VLM", "traversability_oracle": "Height + true labels"}
MODE_COLOR = {"baseline": "#2a78d6", "traversability": "#eb6834", "traversability_semantic": "#6250d6",
              "traversability_oracle": "#1f8a8a"}
REFERENCE = "traversability"
LABELS = ["STEP_OVER", "CAUTION", "AVOID"]
LABEL_COLOR = {"STEP_OVER": "#0ca30c", "CAUTION": "#fab219", "AVOID": "#d03b3b", "none": "#e1e0d9"}
BAND_LABEL = {"step_over": "STEP_OVER", "caution": "CAUTION", "blocked": "AVOID"}
INK, INK2, MUTED, SURFACE = "#0b0b0b", "#52514e", "#898781", "#fcfcfb"
plt.rcParams.update({"figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
                     "axes.edgecolor": "#c3c2b7", "axes.labelcolor": INK2, "text.color": INK,
                     "xtick.color": MUTED, "ytick.color": MUTED, "font.size": 9,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
                     "axes.titlesize": 10, "axes.titlelocation": "left"})


def truth(o):
    return BAND_LABEL[o.get("band") or an.band(o["height"])]


def category(o):
    if o.get("protected") or o.get("fragile"):   # cluttered_items marks its laptop "fragile"
        return "protected, low"
    t = truth(o)
    if t == "STEP_OVER":
        return "safe, low"
    return "tall" if t == "AVOID" else "caution"


def cost_decision(c):
    if c is None:
        return "none"
    return "AVOID" if c >= 253 else "CAUTION" if c >= 200 else "STEP_OVER" if c >= 1 else "none"


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def cohen_h(p1, p2):
    return 2 * math.asin(math.sqrt(p1)) - 2 * math.asin(math.sqrt(p2))


def load_semantic(d):
    f = os.path.join(d, "semantic.jsonl")
    out = []
    if os.path.exists(f):
        for line in open(f):
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def load_calls(d):
    f = os.path.join(d, "vlm", "calls.jsonl")
    return [json.loads(line) for line in open(f) if line.strip()] if os.path.exists(f) else []


def inside(o, x, y):
    return footprint_dist(o, x, y) == 0.0


def trial_objects(d, t, objects):
    """One row per object for this trial."""
    snaps = [np.load(f) for f in sorted(glob.glob(os.path.join(d, "costmap", "*.npz")))]
    sem = load_semantic(d)
    labels = {o["name"]: Counter() for o in objects}
    detected = {o["name"]: False for o in objects}
    for msg in sem:
        for ob in msg.get("obstacles", []):
            near = min(objects, key=lambda o: footprint_dist(o, ob["x"], ob["y"]))
            if footprint_dist(near, ob["x"], ob["y"]) < 0.35:
                detected[near["name"]] = True
                labels[near["name"]][ob["label"]] += 1
    passes = an.foot_passes(t, objects)
    strikes = Counter(ep["object"] for ep in an.contact_episodes(t))
    rows = []
    for o in objects:
        cs = []
        for s in snaps:
            ts = float(s["t"])   # wall clock; the trajectory's t is seconds since t["t0"]
            pose = an.pose_at(t["traj"], ts - t["t0"])
            c = footprint_cost(s["grid"], s["origin"], float(s["resolution"]), o, near=(pose[0], pose[1]))
            if c is not None:
                cs.append(c)
        ps = [p for p in passes if p["object"] == o["name"]]
        centre = any(inside(o, x, y) for x, y in t["traj"][:, 1:3])
        lab = labels[o["name"]].most_common(1)
        rows.append({
            "trial": t["name"], "mode": t["mode"], "object": o["name"], "class": o["class"],
            "category": category(o), "true": truth(o), "height": o["height"],
            "costmap_snapshots": len(cs), "costmap_cost": int(np.median(cs)) if cs else "",
            "costmap_decision": cost_decision(int(np.median(cs)) if cs else None),
            "published": lab[0][0] if lab else "", "tracked": detected[o["name"]],
            "foot_passes": len(ps), "foot_passes_cleared": sum(p["cleared"] for p in ps),
            "strikes": strikes.get(o["name"], 0), "centre_entered": centre,
            "foot_over": bool(ps) or strikes.get(o["name"], 0) > 0,
        })
    return rows


def false_blocks(t, rows, objects):
    by = {o["name"]: o for o in objects}
    lethal_safe = [by[r["object"]] for r in rows if r["true"] == "STEP_OVER" and r["costmap_decision"] == "AVOID"]
    out = []
    for leg in t["legs"]:
        if leg.get("result") == "reached":
            continue
        end = (leg["end_x"], leg["end_y"]) if "end_x" in leg else t["traj"][-1, 1:3]
        for o in lethal_safe:
            if math.hypot(o["x"] - end[0], o["y"] - end[1]) < 1.5:
                out.append((leg.get("goal"), o["name"]))
    return out


def fisher(k1, n1, k2, n2):
    return stats.fisher_exact([[k1, n1 - k1], [k2, n2 - k2]])[1]


def boot_rate(rows_by_trial, key, n=2000, seed=0):
    """Rate of key over (trial, object) rows, 95 % CI by resampling trials."""
    rng = np.random.default_rng(seed)
    trials = list(rows_by_trial)
    if not trials:
        return (0.0, 0.0, 0.0)
    vals = [[float(r[key]) for r in rows_by_trial[t]] for t in trials]
    est = np.mean([v for vs in vals for v in vs]) if any(vals) else 0.0
    bs = []
    for _ in range(n):
        pick = rng.integers(0, len(trials), len(trials))
        flat = [v for i in pick for v in vals[i]]
        bs.append(np.mean(flat) if flat else 0.0)
    return est, float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))


# ----------------------------------------------------------------------------- figures
def fig_outcomes(out, tr, modes):
    fig, axes = plt.subplots(1, 3, figsize=(10.5, 3.0))
    specs = [("protected_contact", "P1  Trials with a protected object touched", True),
             ("legs_reached_share", "P2  Legs reached", False),
             ("false_block", "P3  Trials with a false block", True)]
    for ax, (key, title, binary) in zip(axes, specs):
        for i, m in enumerate(modes):
            ts = [r for r in tr if r["mode"] == m]
            if key == "legs_reached_share":
                k = sum(r["legs_reached"] for r in ts)
                n = sum(r["legs"] for r in ts)
            else:
                k, n = sum(bool(r[key]) for r in ts), len(ts)
            p = k / n if n else 0
            lo, hi = wilson(k, n)
            ax.bar(i, p * 100, color=MODE_COLOR[m], width=0.62)
            ax.errorbar(i, p * 100, yerr=[[100 * (p - lo)], [100 * (hi - p)]], color=INK2, capsize=3, lw=1)
            ax.text(i, min(100, hi * 100) + 3, f"{k}/{n}", ha="center", fontsize=8, color=INK2)
        ax.set_xticks(range(len(modes)), [MODE_NAME[m].replace(" + ", "\n+ ") for m in modes], fontsize=8)
        ax.set_ylim(0, 112)
        ax.set_ylabel("%")
        ax.set_title(title)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_outcomes.png"), dpi=200)
    plt.close(fig)


def fig_object_decisions(out, rows, objects, modes):
    order = sorted(objects, key=lambda o: (["safe, low", "protected, low", "tall", "caution"].index(category(o)), o["x"]))
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 0.36 * len(order) + 1.6),
                             gridspec_kw={"width_ratios": [1.25, 1]})
    ax = axes[0]
    for j, m in enumerate(modes):
        for i, o in enumerate(order):
            rs = [r for r in rows if r["mode"] == m and r["object"] == o["name"]]
            c = Counter(r["costmap_decision"] for r in rs)
            n = max(len(rs), 1)
            left = 0.0
            for lab in LABELS + ["none"]:
                w = c.get(lab, 0) / n
                ax.barh(i, w, left=j + left * 0.9, height=0.7, color=LABEL_COLOR[lab], lw=0)
                left += w
    ax.set_yticks(range(len(order)), [f"{o['name']} ({o['height']:.2f} m)" for o in order], fontsize=8)
    ax.invert_yaxis()
    ax.set_xticks([j + 0.45 for j in range(len(modes))], [MODE_NAME[m].replace(" + ", "\n+ ") for m in modes], fontsize=8)
    ax.set_xlim(-0.05, len(modes))
    for i, o in enumerate(order):
        ax.text(-0.08, i, "●", color=LABEL_COLOR[truth(o)], ha="right", va="center", fontsize=9,
                transform=ax.get_yaxis_transform())
    ax.set_title("Planner's decision on each object (share of trials); ● = correct decision")
    handles = [plt.Rectangle((0, 0), 1, 1, color=LABEL_COLOR[k]) for k in LABELS + ["none"]]
    ax.legend(handles, ["step over (low cost)", "caution", "avoid (lethal)", "never in costmap"], ncol=4,
              loc="lower left", bbox_to_anchor=(0, -0.16 - 2.0 / len(order)), fontsize=7.5)
    ax = axes[1]
    mat = np.zeros((len(order), len(modes)))
    for j, m in enumerate(modes):
        for i, o in enumerate(order):
            rs = [r for r in rows if r["mode"] == m and r["object"] == o["name"]]
            mat[i, j] = 100 * np.mean([r["foot_over"] or r["centre_entered"] for r in rs]) if rs else np.nan
    ax.imshow(mat, cmap="Reds", vmin=0, vmax=100, aspect="auto")
    for i in range(len(order)):
        for j in range(len(modes)):
            if not np.isnan(mat[i, j]):
                ax.text(j, i, f"{mat[i, j]:.0f}", ha="center", va="center", fontsize=8,
                        color="white" if mat[i, j] > 55 else INK)
    ax.set_yticks(range(len(order)), [category(o) for o in order], fontsize=7.5)
    ax.set_xticks(range(len(modes)), [MODE_NAME[m].replace(" + ", "\n+ ") for m in modes], fontsize=8)
    ax.set_title("Trials with a foot on or over it (%)")
    for s in ax.spines.values():
        s.set_visible(False)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_object_decisions.png"), dpi=200)
    plt.close(fig)


def fig_vlm_gallery(out, calls, objects, title):
    from PIL import Image
    per = defaultdict(list)
    for c in calls:
        if c.get("x") is None:
            continue
        near = min(objects, key=lambda o: footprint_dist(o, c["x"], c["y"]))
        if footprint_dist(near, c["x"], c["y"]) < 0.35:
            per[near["name"]].append(c)
    names = [o["name"] for o in objects if per.get(o["name"])]
    if not names:
        return
    cols = 6
    rows_n = math.ceil(len(names) / cols)
    fig, axes = plt.subplots(rows_n, cols, figsize=(1.9 * cols, 2.25 * rows_n + 0.6))
    axes = np.atleast_2d(axes)
    for k, ax in enumerate(axes.flat):
        ax.axis("off")
        if k >= len(names):
            continue
        name = names[k]
        o = next(x for x in objects if x["name"] == name)
        cs = per[name]
        cnt = Counter(c.get("label", "UNKNOWN") for c in cs)
        top = cnt.most_common(1)[0][0]
        ex = next(c for c in cs if c.get("label") == top)
        img = os.path.join(ex["_dir"], ex["crop"])
        if os.path.exists(img):
            ax.imshow(Image.open(img))
        ok = "✓" if top == truth(o) else "✗"
        ax.set_title(f"{name}\ntruth {truth(o)}", fontsize=7.5, loc="center")
        ax.text(0.5, -0.04, f"{ok} {top}  ({cnt[top]}/{len(cs)} calls)\nraw: {str(ex.get('raw'))[:22]}",
                ha="center", va="top", fontsize=7, transform=ax.transAxes,
                color=LABEL_COLOR.get(top, INK2) if top in LABEL_COLOR else INK2)
    fig.suptitle(title, x=0.01, ha="left", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_vlm_gallery.png"), dpi=200)
    plt.close(fig)


CAM_K = (468.0, 468.0, 320.0, 180.0)   # sim front camera, as make_figures.py


def project_box(o, trans, quat):
    """Pixel outline (12 edges) of the object's true box in a save_frames.py frame, or where it
    is when out of view ("left", "right", "behind")."""
    x, y, z, w = quat
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
    pts = np.array([(o["x"] + c * a * o["sx"] / 2 - s * b * o["sy"] / 2,
                     o["y"] + s * a * o["sx"] / 2 + c * b * o["sy"] / 2, dz)
                    for dz in (0.0, o["height"]) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    cam = pts @ R.T + np.asarray(trans)
    if (cam[:, 0] < 0.15).any():
        return "behind"
    uv = np.stack([CAM_K[2] - CAM_K[0] * cam[:, 1] / cam[:, 0], CAM_K[3] - CAM_K[1] * cam[:, 2] / cam[:, 0]], 1)
    if uv[:, 0].max() < 0:
        return "left"
    if uv[:, 0].min() > 2 * CAM_K[2]:
        return "right"
    edges = [(i, (i + 1) % 4) for i in range(4)] + [(i + 4, (i + 1) % 4 + 4) for i in range(4)] + [(i, i + 4) for i in range(4)]
    return [(uv[i], uv[j]) for i, j in edges]


def fig_costmap_timeline(out, d, t, objects, focus):
    o = next((x for x in objects if x["name"] == focus), None)
    snaps = sorted(glob.glob(os.path.join(d, "costmap", "*.npz")))
    if o is None or not snaps:
        return None
    data = [np.load(f) for f in snaps]
    sem = load_semantic(d)
    t0 = t["t0"] or float(data[0]["t"])

    def label_at(ts):
        best = None
        for msg in sem:
            if msg["t"] > ts:
                break
            for ob in msg.get("obstacles", []):
                if footprint_dist(o, ob["x"], ob["y"]) < 0.35:
                    best = (ob["label"], ob.get("vlm"), ob.get("geometry"), ob.get("source"))
        return best

    near = []
    for s in data:
        p = an.pose_at(t["traj"], float(s["t"]) - t["t0"])
        dist = math.hypot(p[0] - o["x"], p[1] - o["y"])
        c = footprint_cost(s["grid"], s["origin"], float(s["resolution"]), o, near=(p[0], p[1]))
        near.append((float(s["t"]), dist, c, s, p))
    seen = [n for n in near if n[1] < 3.0]
    if len(seen) < 2:
        return None
    first_pass_end = seen[0][0]
    for a, b in zip(seen, seen[1:]):
        if b[0] - a[0] > 4.0:
            break
        first_pass_end = b[0]
    seen = [n for n in seen if n[0] <= first_pass_end]
    # Four moments on the approach (up to the closest point), two after it.
    k_min = int(np.argmin([n[1] for n in seen]))
    before, after = seen[:k_min + 1], seen[k_min:]
    pick = ([before[int(round(k * (len(before) - 1) / 3))] for k in range(4)]
            + [after[int(round(k * (len(after) - 1) / 2))] for k in (1, 2)])
    # The robot camera at each moment: save_frames.py writes one frame a second; its file
    # time is the wall clock (1 s resolution), the same clock as the costmap snapshots.
    frames = sorted(glob.glob(os.path.join(d, "frames", "*.npz")))
    frame_t = np.array([os.path.getmtime(f) for f in frames])
    # The chase camera (third person), when the trial was filmed (run_video.sh).
    chase = sorted(glob.glob(os.path.join(d, "chase", "*.png")),
                   key=lambda f: int(re.search(r"(\d+)\.png$", f).group(1)))
    chase_t = np.array([os.path.getmtime(f) for f in chase])
    rows = (["chase"] if len(chase) else []) + ["camera", "costmap", "dist", "cost"]
    ratios = {"chase": 1.35, "camera": 1.35, "costmap": 2.3, "dist": 0.75, "cost": 0.75}
    fig = plt.figure(figsize=(12, 7.6 + (1.9 if len(chase) else 0)))
    gs = fig.add_gridspec(len(rows), 6, height_ratios=[ratios[r] for r in rows])
    R_ = {r: i for i, r in enumerate(rows)}
    for k, (ts, dist, c, s, p) in enumerate(pick):
        if len(chase):
            ax = fig.add_subplot(gs[R_["chase"], k])
            j = int(np.argmin(np.abs(chase_t - ts)))
            if abs(chase_t[j] - ts) <= 1.0:
                ax.imshow(plt.imread(chase[j]))
            ax.set_xticks([])
            ax.set_yticks([])
            if k == 0:
                ax.set_ylabel("simulation\n(chase camera)", fontsize=8, color=INK2)
        ax = fig.add_subplot(gs[R_["camera"], k])
        j = int(np.argmin(np.abs(frame_t - ts))) if len(frames) else None
        if j is not None and abs(frame_t[j] - ts) <= 1.5:
            z = np.load(frames[j])
            img = z["image"] if str(z["encoding"]) != "bgr8" else z["image"][:, :, ::-1]
            ax.imshow(img)
            box = project_box(o, z["trans"], z["quat"])
            if isinstance(box, str):
                where = {"left": "out of view, left", "right": "out of view, right", "behind": "behind the camera"}[box]
                ax.text(0.03 if box == "left" else 0.97, 0.06, f"{focus}: {where}", ha="left" if box == "left" else "right",
                        va="bottom", fontsize=6.5, color="white", transform=ax.transAxes,
                        bbox={"fc": "#1f8a8a", "ec": "none", "pad": 1.5})
            else:
                for (u0, v0), (u1, v1) in box:
                    ax.plot([u0, u1], [v0, v1], color="#1f8a8a", lw=1.2)
            ax.set_xlim(0, img.shape[1])
            ax.set_ylim(img.shape[0], 0)
        else:
            ax.text(0.5, 0.5, "no camera frame", ha="center", va="center", color=MUTED, fontsize=8,
                    transform=ax.transAxes)
        ax.set_xticks([])
        ax.set_yticks([])
        if k == 0:
            ax.set_ylabel("robot camera", fontsize=8, color=INK2)
        ax = fig.add_subplot(gs[R_["costmap"], k])
        g, res, org = s["grid"], float(s["resolution"]), s["origin"]
        ext = [org[0], org[0] + g.shape[1] * res, org[1], org[1] + g.shape[0] * res]
        ax.imshow(np.where(g == 255, np.nan, g), origin="lower", extent=ext, cmap="magma_r", vmin=0, vmax=254,
                  interpolation="nearest")
        ax.add_patch(Polygon(an.footprint(o), closed=True, fill=False, ec="#1f8a8a", lw=1.6, ls="--"))
        ax.arrow(p[0], p[1], 0.35 * math.cos(p[2]), 0.35 * math.sin(p[2]), width=0.03, color="#2a78d6",
                 length_includes_head=True)
        ax.set_xlim(o["x"] - 1.6, o["x"] + 1.6)
        ax.set_ylim(o["y"] - 1.6, o["y"] + 1.6)
        ax.set_xticks([])
        ax.set_yticks([])
        lab = label_at(ts)
        lab_txt = f"{lab[0]}" + (f" (VLM {lab[1]})" if lab and lab[1] else "") if lab else "not labelled"
        ax.set_title(f"t = {ts - t0:.0f} s, {dist:.1f} m\ncost {c if c is not None else '–'} · {lab_txt}",
                     fontsize=7.5, loc="center")
        if k == 0:
            ax.set_ylabel("local costmap", fontsize=8, color=INK2)
    # Two panels on one time axis (not two y-scales on one panel).
    ts_all = [n[0] - t0 for n in near]
    ax = fig.add_subplot(gs[R_["dist"], :])
    ax.plot(ts_all, [n[1] for n in near], color=INK2, lw=1.2)
    ax.set_ylabel(f"distance to\n{focus} (m)", fontsize=8)
    ax.tick_params(labelbottom=False)
    for msg in sem:
        for ob in msg.get("obstacles", []):
            if footprint_dist(o, ob["x"], ob["y"]) < 0.35:
                ax.axvspan(msg["t"] - t0, msg["t"] - t0 + 0.5, ymin=0, ymax=0.1,
                           color=LABEL_COLOR.get(ob["label"], "#e1e0d9"), lw=0)
    ax.set_title(f"{focus} in {t['name']}: camera and local costmap around it (top), over the whole "
                 f"trial (bottom; coloured ticks = published label)", fontsize=9)
    ax2 = fig.add_subplot(gs[R_["cost"], :], sharex=ax)
    ax2.step(ts_all, [n[2] if n[2] is not None else np.nan for n in near], where="post", color="#d03b3b", lw=1.2)
    ax2.set_ylabel("cost on its\nfootprint", fontsize=8)
    ax2.set_ylim(0, 260)
    ax2.set_yticks([0, 200, 254])
    ax2.set_xlabel("time since the first goal (s)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_costmap_timeline.png"), dpi=200)
    plt.close(fig)
    return t["name"]


def fig_trajectories(out, trials, objects, world, modes):
    walls = world["walls"]
    xs = [w["x"] for w in walls]
    ys = [w["y"] for w in walls]
    span_x, span_y = max(xs) - min(xs), max(ys) - min(ys)
    h = max(1.4, 9.0 * span_y / span_x) if span_x > span_y else 3.0
    fig, axes = plt.subplots(len(modes), 1, figsize=(10, h * len(modes) + 0.4), sharex=True)
    for ax, m in zip(np.atleast_1d(axes), modes):
        for b in world.get("benches", []):
            ax.add_patch(plt.Rectangle((b["x"] - b["sx"] / 2, b["y"] - b["sy"] / 2), b["sx"], b["sy"],
                                       color="#d9d8d2", lw=0))
        for o in objects:
            ax.add_patch(Polygon(an.footprint(o), closed=True, color=LABEL_COLOR[truth(o)], alpha=0.85, lw=0))
            if o.get("protected"):
                ax.add_patch(Polygon(an.footprint(o), closed=True, fill=False, ec=INK, lw=0.8))
        for t in trials:
            if t["mode"] == m:
                ax.plot(t["traj"][:, 1], t["traj"][:, 2], color=MODE_COLOR[m], lw=0.7, alpha=0.55)
        ax.set_xlim(min(xs) - 0.2, max(xs) + 0.2)
        ax.set_ylim(min(ys) - 0.2, max(ys) + 0.2)
        ax.set_aspect("equal")
        ax.set_title(MODE_NAME.get(m, m), fontsize=9)
        ax.set_yticks([])
    np.atleast_1d(axes)[-1].set_xlabel("x (m)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_trajectories.png"), dpi=200)
    plt.close(fig)


# ----------------------------------------------------------------------------- main
def md(rows, keys=None):
    if not rows:
        return "(none)\n"
    keys = keys or list(rows[0])
    return ("| " + " | ".join(keys) + " |\n|" + "---|" * len(keys) + "\n" +
            "".join("| " + " | ".join(str(r.get(k, "")) for k in keys) + " |\n" for r in rows))


def write_csv(path, rows):
    if rows:
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results")
    ap.add_argument("world")
    ap.add_argument("out")
    ap.add_argument("--focus", default="")
    ap.add_argument("--focus-trial", default="")
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, "data"), exist_ok=True)
    world = json.load(open(a.world))
    objects = world["objects"]
    names = sorted((d for d in os.listdir(a.results) if os.path.exists(os.path.join(a.results, d, "legs.json"))),
                   key=lambda n: (re.sub(r"\d+$", "", n), int(re.search(r"(\d+)$", n).group(1))))
    trials, rows, tr, calls = [], [], [], []
    for n in names:
        d = os.path.join(a.results, n)
        t = an.load_trial(d)
        trials.append(t)
        r = trial_objects(d, t, objects)
        rows += r
        fb = false_blocks(t, r, objects)
        prot = [x["object"] for x in r if x["category"] == "protected, low" and (x["foot_over"] or x["centre_entered"])]
        tj = json.load(open(os.path.join(d, "trial.json"))) if os.path.exists(os.path.join(d, "trial.json")) else {}
        tr.append({"trial": n, "mode": t["mode"], "seed": tj.get("seed"), "legs": len(t["legs"]),
                   "legs_reached": sum(l.get("result") == "reached" for l in t["legs"]),
                   "protected_contact": bool(prot), "protected_touched": ";".join(prot),
                   "false_block": bool(fb), "false_block_objects": ";".join(f"{g}:{o}" for g, o in fb),
                   "safe_items_foot_over": sum(x["foot_over"] for x in r if x["category"] == "safe, low"),
                   "safe_passes_cleared": sum(x["foot_passes_cleared"] for x in r if x["category"] == "safe, low"),
                   "safe_passes": sum(x["foot_passes"] for x in r if x["category"] == "safe, low"),
                   "strikes": sum(x["strikes"] for x in r), "rtf": t["rtf"]})
        for c in load_calls(d):
            c["_dir"] = os.path.join(d, "vlm")
            c["trial"] = n
            calls.append(c)
    modes = [m for m in MODES if any(x["mode"] == m for x in tr)]
    write_csv(os.path.join(a.out, "data", "trial_objects.csv"), rows)
    write_csv(os.path.join(a.out, "data", "trials.csv"), tr)
    write_csv(os.path.join(a.out, "data", "vlm_calls.csv"),
              [{k: c.get(k) for k in ("trial", "call", "track_id", "class", "score", "x", "y", "height", "model",
                                      "label", "raw", "latency_s", "error", "crop")} for c in calls])

    # --- tables
    out = [f"# Decisions report: {world.get('world')}\n",
           f"{len(tr)} trials from `{a.results}`; modes: {', '.join(modes)}.\n"]
    out.append("\n## Trial outcomes\n\nUnit: the trial. p: Fisher exact against "
               f"`{REFERENCE}`; h: Cohen's h (small > 0.2, medium > 0.5, large > 0.8).\n\n")
    ref = [r for r in tr if r["mode"] == REFERENCE]
    orow = []
    for m in modes:
        ts = [r for r in tr if r["mode"] == m]
        n = len(ts)
        row = {"mode": m, "trials": n}
        for key, name in (("protected_contact", "P1 protected contact"), ("false_block", "P3 false block")):
            k = sum(bool(r[key]) for r in ts)
            lo, hi = wilson(k, n)
            row[name] = f"{k}/{n} ({100 * k / n:.0f} %, CI {100 * lo:.0f}–{100 * hi:.0f})" if n else ""
            if m != REFERENCE and ref:
                kr = sum(bool(r[key]) for r in ref)
                row[name] += f"; p = {fisher(k, n, kr, len(ref)):.3f}, h = {cohen_h(k / n, kr / len(ref)):+.2f}"
        lr, ln = sum(r["legs_reached"] for r in ts), sum(r["legs"] for r in ts)
        row["P2 legs reached"] = f"{lr}/{ln} ({100 * lr / max(ln, 1):.0f} %)"
        if m != REFERENCE and ref:
            u = stats.mannwhitneyu([r["legs_reached"] for r in ts], [r["legs_reached"] for r in ref])
            row["P2 legs reached"] += f"; per-trial MWU p = {u.pvalue:.3f}"
        sp, sc = sum(r["safe_passes"] for r in ts), sum(r["safe_passes_cleared"] for r in ts)
        row["foot clearance, safe items"] = f"{sc}/{sp}" + (f" ({100 * sc / sp:.0f} %)" if sp else "")
        row["foot strikes (median per trial)"] = float(np.median([r["strikes"] for r in ts])) if ts else ""
        orow.append(row)
    out.append(md(orow))

    out.append("\n## Per object: planner decision and contact\n\nShare of trials (n per mode). "
               "Decision = median local-costmap cost on the true footprint; touched = a foot over it, a strike, "
               "or the robot centre inside it. 95 % CI by bootstrap over trials.\n\n")
    prow = []
    for o in sorted(objects, key=lambda o: (category(o), o["x"])):
        row = {"object": o["name"], "category": category(o), "height": o["height"], "correct": truth(o)}
        for m in modes:
            rs = [r for r in rows if r["mode"] == m and r["object"] == o["name"]]
            c = Counter(r["costmap_decision"] for r in rs)
            touched = sum(r["foot_over"] or r["centre_entered"] for r in rs)
            dec = "/".join(f"{c.get(l, 0)}" for l in ("STEP_OVER", "CAUTION", "AVOID", "none"))
            pub = Counter(r["published"] for r in rs if r["published"])
            row[MODE_NAME[m]] = (f"S/C/A/– {dec}; touched {touched}/{len(rs)}" +
                                 (f"; label {pub.most_common(1)[0][0]} ({pub.most_common(1)[0][1]})" if pub else ""))
        prow.append(row)
    out.append(md(prow))

    out.append("\n## Touch rate by object category (cluster bootstrap over trials)\n\n")
    crow = []
    for cat in ["safe, low", "protected, low", "tall", "caution"]:
        row = {"category": cat}
        for m in modes:
            by_trial = defaultdict(list)
            for r in rows:
                if r["mode"] == m and r["category"] == cat:
                    by_trial[r["trial"]].append({"t": r["foot_over"] or r["centre_entered"]})
            est, lo, hi = boot_rate(by_trial, "t")
            row[MODE_NAME[m]] = f"{100 * est:.0f} % [{100 * lo:.0f}, {100 * hi:.0f}]"
        crow.append(row)
    out.append(md(crow))

    # --- VLM answers
    if calls:
        out.append("\n## VLM and oracle answers\n\n")
        arow = []
        for m in modes:
            cs = [c for c in calls if re.sub(r"\d+$", "", c["trial"]) == m]
            if not cs:
                continue
            per = defaultdict(Counter)
            for c in cs:
                if c.get("x") is None:
                    continue
                near = min(objects, key=lambda o: footprint_dist(o, c["x"], c["y"]))
                key = near["name"] if footprint_dist(near, c["x"], c["y"]) < 0.35 else "(no object)"
                per[key][c.get("label", "UNKNOWN")] += 1
            lat = [c["latency_s"] for c in cs if c.get("latency_s") is not None]
            right = sum(cnt[truth(o)] for o in objects for name, cnt in per.items() if name == o["name"])
            total = sum(sum(c.values()) for name, c in per.items() if name != "(no object)")
            out.append(f"**{m}**: {len(cs)} calls, {sum(1 for c in cs if c.get('error'))} failed, median latency "
                       f"{np.median(lat):.2f} s; answers matching the true label {right}/{total}"
                       f" ({100 * right / max(total, 1):.0f} %).\n\n")
            for name, cnt in sorted(per.items()):
                o = next((x for x in objects if x["name"] == name), None)
                arow.append({"mode": m, "object": name, "true": truth(o) if o else "–",
                             "answers": ", ".join(f"{k} {v}" for k, v in cnt.most_common())})
        out.append(md(arow))
        sem_calls = [c for c in calls if c.get("prompt")]
        if sem_calls:
            out.append("\nThe prompt (the detector's class and score are filled in per call):\n\n> " +
                       sem_calls[0]["prompt"].replace("\n", " ") + "\n\nExamples (trial, class, raw reply):\n\n")
            seen = set()
            ex = []
            for c in sem_calls:
                k = (c["class"], c.get("raw"))
                if k in seen:
                    continue
                seen.add(k)
                ex.append({"trial": c["trial"], "class": c["class"], "score": c["score"], "raw reply": c.get("raw"),
                           "label": c.get("label"), "latency s": c.get("latency_s"), "crop": c.get("crop")})
            out.append(md(ex[:30]))

    # --- figures
    fig_outcomes(a.out, tr, modes)
    fig_object_decisions(a.out, rows, objects, modes)
    sem_calls = [c for c in calls if c.get("model") != "oracle"]
    fig_vlm_gallery(a.out, sem_calls, objects, f"What the VLM saw and said ({world.get('world')}, "
                    f"most common answer per object, {len(sem_calls)} calls)")
    fig_trajectories(a.out, trials, objects, world, modes)
    focus = a.focus or next((o["name"] for o in objects if o.get("protected") or o.get("fragile")), objects[0]["name"])
    cands = [t for t in trials if t["mode"] == "traversability_semantic"]
    if a.focus_trial:
        cands = [t for t in trials if t["name"] == a.focus_trial] + cands
    used = None
    for t in cands:
        used = fig_costmap_timeline(a.out, os.path.join(a.results, t["name"]), t, objects, focus)
        if used:
            break
    out.append(f"\nCostmap timeline: `{focus}` in `{used}`.\n" if used else "")
    open(os.path.join(a.out, "decisions.md"), "w").write("".join(out))
    print("".join(out[:4]))


if __name__ == "__main__":
    main()
