#!/usr/bin/env python3
"""
station_reach_check.py: how much of the view sphere around a plant the D1 + claw camera can reach
when the dog may park at several stations along the rack, against a single park.

  python3 scripts/tools/plant_study/station_reach_check.py --urdf D1_URDF --out results/station_reach

The orbit study parks the dog once (stand-off d, tail-first) and the arm reaches only a narrow
slice of the view sphere (az about +-40 deg level, 0 deg from above). A mobile base can add
parking stations. This is the cheap test of that idea: reach only (the same damped-least-squares
IK as orbit_reach_check.py, joint limits, no collision checking), so the numbers are an UPPER
BOUND on what is executable, and a view-direction proxy, not mesh coverage.

Geometry. World frame: x from the dog towards the rack, y along the rack, z up; the plant centre
is P = (0, 0, h_p). A station is a base position b = (-d, s) (lateral offset s along the rack) and
a base yaw psi. The camera view (az, el, r) is C = P + r(-cos el cos az, cos el sin az, sin el),
looking at P with the camera up as near vertical as possible (the orbit's definition, az and el
measured in the world frame, not the base's), so the same (az, el) is the same view of the plant
from every station. In the arm frame C_a = Rz(-psi)(C - b), R_a = Rz(-psi) R. With s = 0, psi = 0
this is orbit_reach_check.cam() exactly (validated against results/orbit_frontier/reach.json).

Neighbours. Plants on the channel are PITCH = 0.203 m apart, so a wide-azimuth view of an interior
plant puts the camera inside the next plant. A view is "clear" when the camera is farther than
nb_r (planning-scene radius + a 3 cm margin; per config) from every neighbour centre
(0, +-k PITCH, h_p), k = 1, 2. Line-of-sight occlusion by neighbours and the dog/rack collisions are
NOT modelled: "reach + clear" is still an upper bound.

Station kinds: "parallel" (psi = 0, the dog faces along x as parked at the rack) and "toward"
(psi = atan2(-s, d): the dog turns in place to face the plant).

Outputs (--out): reach.csv (one row per config, station, az, el, reachable), summary.json,
summary.md.
"""
import argparse
import csv
import itertools
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import orbit_reach_check as orc  # noqa: E402

AZS = list(range(-90, 91, 10))
ELS = [-20, -10, 0, 10, 15]
LATERALS = [-0.4, -0.2, 0.0, 0.2, 0.4]
PITCH = 0.203   # spacing of the plant sites along the channel (m)


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def view_world(h_p, r, az, el):
    a, e = math.radians(az), math.radians(el)
    P = np.array([0.0, 0.0, h_p])
    C = P + r * np.array([-math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    x = (P - C) / np.linalg.norm(P - C)
    z = np.array([0.0, 0.0, 1.0]) - x[2] * x
    z /= np.linalg.norm(z)
    return C, np.column_stack([x, np.cross(z, x), z])


def clear_of_neighbours(h_p, r, az, el, nb_r):
    C, _ = view_world(h_p, r, az, el)
    return all(math.dist(C, (0.0, k * PITCH, h_p)) > nb_r for k in (-2, -1, 1, 2))


def station_name(s, kind):
    return f"s{s:+.1f}_{kind}"


def solve(job):
    urdf, d, r, h_p, s, kind, az, el = job
    K = orc.kin(urdf)
    rng = np.random.default_rng(5)
    seeds = [np.array([0, 0.25, 0.30, 0, -0.55, 0]), np.zeros(6)] + [rng.uniform(K["lo"], K["hi"]) for _ in range(14)]
    psi = 0.0 if kind == "parallel" else math.atan2(-s, d)
    b = np.array([-d, s, 0.0])
    C, R = view_world(h_p, r, az, el)
    Ra = rz(-psi)
    ok = orc.dls(K, Ra @ (C - b), Ra @ R, seeds) is not None
    return (d, r, h_p, s, kind, az, el, ok)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--jobs", type=int, default=14)
    ap.add_argument("--configs", default="lettuce:0.844:0.25:0.40:0.14,lettuce:0.844:0.25:0.50:0.14,tomato:1.09:0.35:0.40:0.28,tomato:1.09:0.35:0.50:0.28",
                    help="comma list of name:h_p:r:d:neighbour_radius")
    a = ap.parse_args()
    cfgs = [c.split(":") for c in a.configs.split(",")]
    stations = sorted({(s, "parallel" if s == 0 else k) for s in LATERALS for k in ("parallel", "toward")})
    jobs = [(a.urdf, float(d), float(r), float(h), s, k, az, el) for _, h, r, d, _nb in cfgs for s, k in stations for az in AZS for el in ELS]
    print(f"[stations] {len(jobs)} IK solves on {a.jobs} processes", flush=True)
    with Pool(a.jobs) as pool:
        res = pool.map(solve, jobs, chunksize=8)
    os.makedirs(a.out, exist_ok=True)
    names = {(float(d), float(r), float(h)): n for n, h, r, d, _nb in cfgs}
    nbr = {(float(d), float(r), float(h)): float(nb) for n, h, r, d, nb in cfgs}
    res = [(d, r, h, s, k, az, el, ok, clear_of_neighbours(h, r, az, el, nbr[(d, r, h)])) for d, r, h, s, k, az, el, ok in res]
    with open(os.path.join(a.out, "reach.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["config", "d", "r", "h_p", "station", "lateral_m", "kind", "az_deg", "el_deg", "reachable", "clear_of_neighbours"])
        for d, r, h, s, k, az, el, ok, cl in res:
            w.writerow([names[(d, r, h)], d, r, h, station_name(s, k), s, k, az, el, int(ok), int(cl)])

    mode = {"clear": False}

    def reach(d, r, h, picks):
        """Set of (az, el) reached by at least one of the picked (s, kind) stations (and, in
        mode clear, with the camera clear of the neighbouring plants)."""
        return {(az, el) for (dd, rr, hh, s, k, az, el, ok, cl) in res
                if ok and (cl or not mode["clear"]) and (dd, rr, hh) == (d, r, h) and (s, k) in picks}

    total = len(AZS) * len(ELS)
    summary = {}
    for name, h, r, d, _nb in cfgs:
        d, r, h = float(d), float(r), float(h)
        for m in ("reach", "reach+clear"):
            mode["clear"] = m == "reach+clear"
            key = f"{name}_d{d:.2f}_r{r:.2f}|{m}"
            per = {station_name(s, k): len(reach(d, r, h, {(s, k)})) for s, k in stations}
            sets = {
                "static (s=0)": {(0.0, "parallel")},
                "3 stations parallel (0, +-0.2)": {(0.0, "parallel"), (0.2, "parallel"), (-0.2, "parallel")},
                "3 stations turning (0, +-0.2)": {(0.0, "parallel"), (0.2, "toward"), (-0.2, "toward")},
                "5 stations parallel (0, +-0.2, +-0.4)": {(s, "parallel") for s in LATERALS},
                "5 stations turning (0, +-0.2, +-0.4)": {(0.0, "parallel")} | {(s, "toward") for s in LATERALS if s},
                "all 9 stations": set(stations),
            }
            union = {n: reach(d, r, h, p) for n, p in sets.items()}
            covered, order, curve, left = set(), [], [], set(stations)
            while left:  # greedy: the station that adds the most new views each time
                best = max(left, key=lambda p: len(reach(d, r, h, {p}) - covered))
                if not reach(d, r, h, {best}) - covered:
                    break
                covered |= reach(d, r, h, {best})
                order.append(station_name(*best))
                curve.append(len(covered))
                left.discard(best)
            span = {}
            for el in ELS:
                azs = sorted(az for az, e in union["all 9 stations"] if e == el)
                span[el] = [azs[0], azs[-1]] if azs else None
            summary[key] = {"views_total": total, "per_station": per, "union": {n: len(v) for n, v in union.items()},
                            "greedy_order": order, "greedy_cumulative_views": curve, "az_span_all_stations": span}
    json.dump(summary, open(os.path.join(a.out, "summary.json"), "w"), indent=1)

    md = ["# Station reach check (an upper bound: no collisions, no line-of-sight)", "",
          f"View grid: az {AZS[0]}..{AZS[-1]} step 10 x el {ELS} = {total} views per plant. A view counts when the camera",
          "pose is reachable (joint limits) from at least one station of the set. 'reach+clear' also requires the",
          f"camera to be clear of the neighbouring plants ({PITCH} m pitch).", ""]
    for key, v in summary.items():
        md += [f"## {key.replace('|', ' | ')}", "", "| Station set | Reachable views | Share |", "|---|---|---|"]
        md += [f"| {n} | {c} | {c / total:.0%} |" for n, c in v["union"].items()]
        md += ["", "Greedy order, cumulative views: " + ", ".join(f"{n} ({c})" for n, c in zip(v["greedy_order"], v["greedy_cumulative_views"])), ""]
        md += ["Azimuth span reached by any station, per elevation: " + ", ".join(f"{el:+d} deg: {sp}" for el, sp in v["az_span_all_stations"].items()), ""]
    open(os.path.join(a.out, "summary.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))

if __name__ == "__main__":
    sys.exit(main())
