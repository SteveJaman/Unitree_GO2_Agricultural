#!/usr/bin/env python3
"""
nbv_trials_stats.py: the statistics and figures of docs/simulation/nbv_trials.md, from the live
NBV runs (run_semantic_nbv.sh).

  python3 scripts/tools/plant_study/nbv_trials_stats.py

For each condition (healthy lettuce, diseased lettuce) it reads
  results/nbv_live/<tag>/per_view.csv           (nbv_live_report.py: R(n), L(n), energy per view)
  log/nbv_live/<tag>/runs/*/{run.json, nbv_steps.csv}   (the raw runs, git-ignored)
and writes
  results/nbv_live/<tag>/trials_stats.md        per-run metrics, mean +- 95 % CI, two-sided
                                                Mann-Whitney U of SSL-Semantic-NBV's planner
                                                (ssl_voxel) against each other policy
  results/nbv_live/<tag>/arm_steps.csv          every view of every run: policy, arm control
                                                (pose goal / joint goal / fallback), planning ms,
                                                energy (committed: the raw runs are not)
  docs/simulation/figures/nbv_trials_<cond>.png R(n), L(n) and energy(n), mean +- 95 % CI
Only trials run by every compared policy are used (paired by seed).
"""

import csv
import glob
import json
import os

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
CONDS = {"healthy": "cropking_nft46", "diseased": "cropking_nft46_lesion_lettuce_0_4"}
POLICIES = ("ssl_voxel", "semantic", "predefined", "random")
NAMES = {"ssl_voxel": "SSL-Semantic-NBV voxel planner (theirs)", "semantic": "semantic (ours)",
         "predefined": "predefined sweep", "random": "random"}
COLOURS = {"ssl_voxel": "#e08214", "semantic": "#1b7837", "predefined": "#2166ac", "random": "#b2182b"}
BUDGET = 15


def ci95(x):
    x = np.asarray(x, float)
    return 1.96 * x.std(ddof=1) / np.sqrt(len(x)) if len(x) > 1 else 0.0


def mwu(a, b):
    from scipy.stats import mannwhitneyu

    if len(a) < 2 or len(b) < 2:
        return float("nan")
    return float(mannwhitneyu(a, b, alternative="two-sided").pvalue)


def fmt_p(p):
    if not np.isfinite(p):
        return "n/a"
    return f"{p:.3f}" if p >= 0.001 else "< 0.001"


def load(tag):
    pv = list(csv.DictReader(open(os.path.join(REPO, "results/nbv_live", tag, "per_view.csv"))))
    for r in pv:
        r["n"] = int(r["n"])
        for k in ("R", "energy_j", "time_s", "L"):
            if r.get(k) not in (None, ""):
                r[k] = float(r[k])
    runs = {}
    for d in sorted(glob.glob(os.path.join(REPO, "log/nbv_live", tag, "runs", "*"))):
        if not os.path.exists(os.path.join(d, "run.json")):
            continue
        rj = json.load(open(os.path.join(d, "run.json")))
        st = os.path.join(d, "nbv_steps.csv")
        steps = list(csv.DictReader(open(st))) if os.path.exists(st) else []
        wp = os.path.join(d, "waypoints.csv")
        fails = sum(1 for w in csv.DictReader(open(wp)) if w["fail_reason"]) if os.path.exists(wp) else 0
        runs[rj["run_id"]] = {"policy": rj["policy"], "views": rj["views"], "stop": rj["stop_reason"],
                              "steps": steps, "fails": fails}
    return pv, runs


def per_run(pv, runs):
    out = {}
    for rid, info in runs.items():
        rows = sorted((r for r in pv if r["run_id"] == rid), key=lambda r: r["n"])
        if not rows:
            continue

        def at(n, key):
            sel = [r[key] for r in rows if r["n"] <= n]
            return sel[-1] if sel else 0.0

        d = {"policy": info["policy"], "trial": rid.rsplit("_t", 1)[1], "views": info["views"],
             "R_end": rows[-1]["R"], "auc15": np.mean([at(n, "R") for n in range(1, BUDGET + 1)]),
             "R10": at(10, "R"), "energy": rows[-1]["energy_j"], "time": rows[-1]["time_s"],
             "fails": info["fails"]}
        if isinstance(rows[0].get("L"), float):
            d.update(L_end=rows[-1]["L"], aucL=np.mean([at(n, "L") for n in range(1, BUDGET + 1)]),
                     L10=at(10, "L"))
        out[rid] = d
    return out


def table(cond, tag, pv, runs):
    pr = per_run(pv, runs)
    trials = sorted({d["trial"] for d in pr.values()}, key=int)
    common = [t for t in trials if all(f"{p}_t{t}" in pr for p in POLICIES)]
    if not common:
        print(f"{cond}: no trial run by all of {', '.join(POLICIES)} yet, skipped")
        return None
    by = {p: [pr[f"{p}_t{t}"] for t in common] for p in POLICIES}
    metrics = [("views", "Views", "{:.1f}"), ("R_end", "Coverage R at the end", "{:.3f}"),
               ("auc15", "AUC@15", "{:.3f}"), ("R10", "R@10", "{:.3f}"),
               ("energy", "Arm energy (J)", "{:.1f}"), ("time", "Arm time (s)", "{:.0f}")]
    if "L_end" in by["ssl_voxel"][0]:
        metrics += [("L_end", "Lesion recall at the end", "{:.3f}"), ("aucL", "Lesion AUC@15", "{:.3f}"),
                    ("L10", "L@10", "{:.3f}")]
    md = [f"### {cond} ({tag}): {len(common)} trials per policy (seeds {', '.join(common)})", "",
          "| Policy | " + " | ".join(m[1] for m in metrics) + " | Failed moves |",
          "|---|" + "---|" * (len(metrics) + 1)]
    for p in POLICIES:
        cells = []
        for k, _, f in metrics:
            v = [d[k] for d in by[p]]
            cells.append(f.format(np.mean(v)) + (" ± " + f.format(ci95(v)) if k != "views" else ""))
        md.append(f"| {NAMES[p]} | " + " | ".join(cells) + f" | {sum(d['fails'] for d in by[p])} |")
    md += ["", "Two-sided Mann-Whitney U, SSL-Semantic-NBV's planner against each policy:", "",
           "| Against | " + " | ".join(m[1] for m in metrics[1:]) + " |", "|---|" + "---|" * (len(metrics) - 1)]
    for p in POLICIES[1:]:
        md.append(f"| {NAMES[p]} | " + " | ".join(
            fmt_p(mwu([d[k] for d in by["ssl_voxel"]], [d[k] for d in by[p]])) for k, _, _ in metrics[1:]) + " |")
    # their arm control and planning time
    steps = [s for rid, r in runs.items() if r["policy"] == "ssl_voxel" for s in r["steps"]]
    ctrl = {c: sum(1 for s in steps if s.get("arm_control") == c) for c in ("pose_goal", "joint_goal_fallback")}
    ms = [float(s["plan_ms"]) for s in steps if s.get("plan_ms") not in (None, "", "0")]
    md += ["", f"Their arm control (MoveIt pose goal): {ctrl['pose_goal']} of {len(steps)} views reached by the "
           f"pose goal, {ctrl['joint_goal_fallback']} by the joint-goal fallback. Their planner: "
           f"{np.mean(ms):.0f} ± {ci95(ms):.0f} ms per choice (median {np.median(ms):.0f}, max {np.max(ms):.0f}), "
           f"{len(ms)} choices." if ms else ""]
    open(os.path.join(REPO, "results/nbv_live", tag, "trials_stats.md"), "w").write("\n".join(md) + "\n")
    # every view, committed (the raw runs are git-ignored)
    with open(os.path.join(REPO, "results/nbv_live", tag, "arm_steps.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run_id", "policy", "k", "r", "el", "az", "arm_control", "plan_ms", "exec_energy_j",
                    "hold_energy_j", "exec_time_s", "detections", "centre_err_mm", "p_diseased"])
        for rid in sorted(runs):
            for s in runs[rid]["steps"]:
                w.writerow([rid, runs[rid]["policy"], s["k"], s["r"], s["el"], s["az"],
                            s.get("arm_control", "joint_goal"), s.get("plan_ms", ""), s["exec_energy_j"],
                            s["hold_energy_j"], s["exec_time_s"], s["detections"], s["centre_err_mm"],
                            s["p_diseased"]])
    plot(cond, pv, common)
    md += energy_budget(cond, pv, common)
    open(os.path.join(REPO, "results/nbv_live", tag, "trials_stats.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))
    return by


def plot(cond, pv, common):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    keys = [("R", "coverage R(n)"), ("energy_j", "arm energy (J, measured)")]
    if isinstance(pv[0].get("L"), float):
        keys.insert(1, ("L", "lesion recall L(n)"))
    fig, ax = plt.subplots(1, len(keys), figsize=(4.8 * len(keys), 3.6))
    for p in POLICIES:
        ids = {f"{p}_t{t}" for t in common}
        rows = [r for r in pv if r["run_id"] in ids]
        ns = range(1, BUDGET + 1)
        for k, (key, lab) in enumerate(keys):
            vals = []
            for rid in ids:
                rr = sorted((r for r in rows if r["run_id"] == rid), key=lambda r: r["n"])
                # a run that stopped early keeps its last value (it takes no more views)
                vals.append([next((r[key] for r in reversed(rr) if r["n"] <= n), 0.0) for n in ns])
            v = np.array(vals)
            m, c = v.mean(0), np.array([ci95(v[:, i]) for i in range(v.shape[1])])
            ax[k].plot(ns, m, color=COLOURS[p], label=NAMES[p], lw=1.8, marker="o", ms=3)
            ax[k].fill_between(ns, m - c, m + c, color=COLOURS[p], alpha=0.15, lw=0)
            ax[k].set(xlabel="views n", ylabel=lab)
    ax[0].legend(fontsize=7.5, frameon=False)
    for x in ax:
        x.spines[["top", "right"]].set_visible(False)
        x.grid(alpha=0.25)
    fig.suptitle(f"Live D1 arm in Gazebo, {cond} lettuce, {len(common)} trials per policy", fontsize=10)
    fig.tight_layout()
    out = os.path.join(REPO, "docs/simulation/figures", f"nbv_trials_{cond}.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=130)
    print(out)


def at_energy(pv, rid, key, e):
    """The value of `key` after the last view whose cumulative arm energy is within e joules."""
    rr = sorted((r for r in pv if r["run_id"] == rid), key=lambda r: r["n"])
    sel = [r[key] for r in rr if r["energy_j"] <= e]
    return sel[-1] if sel else 0.0


def energy_budget(cond, pv, common):
    """Coverage (and lesion recall) against the arm energy spent rather than the view count: a
    figure, and a table at 10, 15 and 20 J."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    keys = [("R", "coverage R")]
    if isinstance(pv[0].get("L"), float):
        keys.append(("L", "lesion recall L"))
    es = np.arange(0, 30.5, 0.5)
    fig, ax = plt.subplots(1, len(keys), figsize=(4.8 * len(keys), 3.6), squeeze=False)
    for p in POLICIES:
        for k, (key, lab) in enumerate(keys):
            v = np.array([[at_energy(pv, f"{p}_t{t}", key, e) for e in es] for t in common])
            m, c = v.mean(0), np.array([ci95(v[:, i]) for i in range(len(es))])
            ax[0, k].plot(es, m, color=COLOURS[p], label=NAMES[p], lw=1.8)
            ax[0, k].fill_between(es, m - c, m + c, color=COLOURS[p], alpha=0.15, lw=0)
            ax[0, k].set(xlabel="arm energy budget (J, measured)", ylabel=lab)
    ax[0, 0].legend(fontsize=7.5, frameon=False)
    for x in ax[0]:
        x.spines[["top", "right"]].set_visible(False)
        x.grid(alpha=0.25)
    fig.suptitle(f"What each policy has seen for a given arm energy, {cond} lettuce, {len(common)} trials",
                 fontsize=10)
    fig.tight_layout()
    out = os.path.join(REPO, "docs/simulation/figures", f"nbv_energy_{cond}.png")
    fig.savefig(out, dpi=130)
    print(out)
    md = ["", "At an equal arm-energy budget (the value after the last view within the budget), mean ± 95 % CI:",
          "", "| Policy | " + " | ".join(f"{lab} at {e} J" for key, lab in keys for e in (10, 15, 20)) + " |",
          "|---|" + "---|" * (3 * len(keys))]
    for p in POLICIES:
        cells = []
        for key, _ in keys:
            for e in (10, 15, 20):
                v = [at_energy(pv, f"{p}_t{t}", key, e) for t in common]
                cells.append(f"{np.mean(v):.3f} ± {ci95(v):.3f}")
        md.append(f"| {NAMES[p]} | " + " | ".join(cells) + " |")
    return md


def contact_sheet(cond, tag, runs, seed):
    """Every wrist-camera view of one seed, in the order each policy took them (5 x 3 tiles per
    policy, one sheet per policy), labelled with the view and the YOLO detections."""
    from PIL import Image, ImageDraw

    tw, th = 256, 192
    outs = []
    for p in POLICIES:
        rid = f"{p}_t{seed}"
        if rid not in runs:
            continue
        fdir = os.path.join(REPO, "log/nbv_live", tag, "runs", rid, "frames")
        steps = runs[rid]["steps"]
        sheet = Image.new("RGB", (5 * tw, 3 * th + 28), "white")
        d = ImageDraw.Draw(sheet)
        d.text((6, 6), f"{NAMES[p]}, {cond} lettuce, seed {seed}: views in the order taken", fill="black")
        for i, s in enumerate(steps[:15]):
            hits = sorted(glob.glob(os.path.join(fdir, f"k{int(s['k']):02d}_*.jpg")))
            if not hits:
                continue
            im = Image.open(hits[0]).convert("RGB").resize((tw, th))
            x, y = (i % 5) * tw, 28 + (i // 5) * th
            sheet.paste(im, (x, y))
            lab = f"n={i + 1} el {float(s['el']):+.0f} az {float(s['az']):+.0f}  det {s['detections']}"
            if float(s.get("p_diseased") or 0) > 0:
                lab += f" p_dis {float(s['p_diseased']):.2f}"
            d.rectangle([x, y, x + tw, y + 14], fill=(0, 0, 0))
            d.text((x + 3, y + 2), lab, fill="white")
        out = os.path.join(REPO, "docs/simulation/figures", f"nbv_views_{cond}_{p}.jpg")
        sheet.save(out, quality=78)
        outs.append(out)
    print("\n".join(outs))


def view_paths(cond, runs, seed):
    """The (azimuth, elevation) path of each policy on one seed: where the arm went, in order."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, len(POLICIES), figsize=(3.4 * len(POLICIES), 3.0), sharey=True)
    for a, p in zip(ax, POLICIES):
        steps = runs.get(f"{p}_t{seed}", {}).get("steps", [])[:BUDGET]
        az = [float(s["az"]) for s in steps]
        el = [float(s["el"]) for s in steps]
        far = np.array([float(s["r"]) > 0.3 for s in steps], bool)
        a.plot(az, el, color=COLOURS[p], lw=1, alpha=0.6)
        order = np.arange(len(az))
        for sel, mk, lab in ((~far, "o", "r = 0.25 m"), (far, "s", "r = 0.32 m")):
            a.scatter(np.array(az)[sel], np.array(el)[sel], c=order[sel], cmap="viridis", vmin=0,
                      vmax=max(len(az) - 1, 1), marker=mk, s=40, zorder=3, edgecolor="k", lw=0.4, label=lab)
        for i, (x, y) in enumerate(zip(az, el)):
            a.annotate(str(i + 1), (x, y), xytext=(3, 3), textcoords="offset points", fontsize=6.5)
        a.set(title=NAMES[p].split(" (")[0], xlabel="azimuth (deg)", xlim=(-100, 100))
        a.grid(alpha=0.25)
        a.spines[["top", "right"]].set_visible(False)
    ax[0].set_ylabel("elevation (deg)")
    ax[0].legend(fontsize=7, frameon=False, loc="lower left")
    fig.suptitle(f"View order on seed {seed}, {cond} lettuce (1 = first view; circle near shell, "
                 "square far shell)", fontsize=10)
    fig.tight_layout()
    out = os.path.join(REPO, "docs/simulation/figures", f"nbv_paths_{cond}.png")
    fig.savefig(out, dpi=120)
    print(out)


def main():
    for cond, tag in CONDS.items():
        if os.path.exists(os.path.join(REPO, "results/nbv_live", tag, "per_view.csv")):
            pv, runs = load(tag)
            if table(cond, tag, pv, runs) is not None:
                contact_sheet(cond, tag, runs, 0)
                view_paths(cond, runs, 0)


if __name__ == "__main__":
    main()
