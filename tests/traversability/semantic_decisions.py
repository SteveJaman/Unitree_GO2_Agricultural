#!/usr/bin/env python3
"""What the semantic layer changed, object by object, from the phase-4 trial CSVs.

The foot-clearance rate alone (traversability 53 %, semantic 41 %) cannot say
whether the semantic layer's extra caution was right. This joins each
trial-object's published label (semantic_objects.csv) with the foot passes and
foot contacts on that object (data/foot_passes.csv, data/contacts.csv) and reports:

  1. the protected-object pair: book_1 (0.051 m, step over) vs laptop_1
     (0.060 m, fragile), per trial and seed, in all three modes;
  2. the laptop's outcome by its published label;
  3. how often each true step-over item was published AVOID (over-caution);
  4. foot clearance by gait, which is where the 53 % -> 41 % drop comes from.

Trial n used seed 1233 + n in every mode (run_all.sh), so trial numbers pair up.

Usage: python3 tests/traversability/semantic_decisions.py [PHASE4_DIR] > out.md
"""
import collections
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT = os.path.join(HERE, "..", "..", "docs", "simulation", "results", "phase4")
MODES = ("baseline", "traversability", "traversability_semantic")
SHORT = {"baseline": "base", "traversability": "trav", "traversability_semantic": "sem"}
LOW_M = 0.10
PROTECTED = "laptop_1"
PAIR = ("book_1", PROTECTED)


def load(d):
    rd = lambda p: list(csv.DictReader(open(os.path.join(d, p))))
    return rd("data/foot_passes.csv"), rd("data/contacts.csv"), rd("semantic_objects.csv")


def trial_no(name):
    return int(name.rstrip("0123456789") and name[len(name.rstrip("0123456789")):])


def pct(a, b):
    return f"{a}/{b} ({100 * a / b:.0f} %)" if b else "0/0"


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else DEFAULT
    passes, contacts, labels = load(d)
    label = {(trial_no(r["trial"]), r["object"]): r["vlm"] for r in labels}

    def outcome(mode, n, obj):
        p = [r for r in passes if r["mode"] == mode and trial_no(r["trial"]) == n and r["object"] == obj]
        c = [r for r in contacts if r["mode"] == mode and trial_no(r["trial"]) == n and r["object"] == obj
             and r["link"] != "base"]
        return len(p), sum(r["cleared"] == "True" for r in p), len(c)

    print("## 1. Same height, different object: book vs laptop\n")
    print("Foot passes (cleared) and foot strikes on each object; `sem label` is the published")
    print("semantic label for that trial (blank: never labelled).\n")
    print("| Trial (seed) | Object | base | trav | sem label | sem |")
    print("|---|---|---|---|---|---|")
    for n in range(1, 11):
        for obj in PAIR:
            cells = [outcome(m, n, obj) for m in MODES]
            lab = label.get((n, obj), "")
            if not lab and not any(c[0] or c[2] for c in cells):
                continue
            fmt = lambda c: f"{c[0]} ({c[1]}), {c[2]} strike{'s' * (c[2] != 1)}" if c[0] or c[2] else "not crossed"
            print(f"| {n} ({1233 + n}) | {obj} | {fmt(cells[0])} | {fmt(cells[1])} | {lab} | {fmt(cells[2])} |")

    print("\n## 2. The laptop by its published label (semantic mode)\n")
    print("| Published label | Trials | Trials crossed | Foot passes | Foot strikes |")
    print("|---|---|---|---|---|")
    by = collections.defaultdict(list)
    for (n, obj), lab in label.items():
        if obj == PROTECTED:
            by[lab].append(n)
    for lab, ns in sorted(by.items()):
        o = [outcome("traversability_semantic", n, PROTECTED) for n in ns]
        print(f"| {lab} | {len(ns)} ({', '.join(map(str, sorted(ns)))}) | {sum(x[0] > 0 for x in o)} "
              f"| {sum(x[0] for x in o)} | {sum(x[2] for x in o)} |")
    for m in MODES:
        p = [r for r in passes if r["mode"] == m and r["object"] == PROTECTED]
        c = [r for r in contacts if r["mode"] == m and r["object"] == PROTECTED and r["link"] != "base"]
        print(f"\nAll trials, {m}: {len(p)} foot passes over the laptop, {len(c)} foot strikes.", end="")
    print("\n")

    print("## 3. Published labels on true step-over items (≤ 0.10 m, not the laptop)\n")
    print("| Item | Height m | STEP_OVER | CAUTION | AVOID | UNKNOWN |")
    print("|---|---|---|---|---|---|")
    tot = collections.Counter()
    items = collections.defaultdict(collections.Counter)
    for r in labels:
        if r["true"] == "STEP_OVER" and r["object"] != PROTECTED:
            items[(r["object"], float(r["true_h"]))][r["vlm"]] += 1
    for (obj, h), c in sorted(items.items(), key=lambda x: x[0][1]):
        tot.update(c)
        print(f"| {obj} | {h:.3f} | {c['STEP_OVER']} | {c['CAUTION']} | {c['AVOID']} | {c['UNKNOWN']} |")
    print(f"| **all** | | {tot['STEP_OVER']} | {tot['CAUTION']} | {tot['AVOID']} | {tot['UNKNOWN']} |\n")

    print("## 4. Foot clearance on items ≤ 0.10 m, by gait\n")
    print("| Mode | All | Without the laptop | HIGH_STEP | CAREFUL | STOP | NORMAL | HIGH_STEP share |")
    print("|---|---|---|---|---|---|---|---|")
    for m in MODES:
        p = [r for r in passes if r["mode"] == m and float(r["height"]) <= LOW_M]
        ok = lambda rows: pct(sum(r["cleared"] == "True" for r in rows), len(rows))
        g = lambda name: ok([r for r in p if (r["gait"] or "NORMAL") == name])
        hs = sum(r["gait"] == "HIGH_STEP" for r in p)
        print(f"| {m} | {ok(p)} | {ok([r for r in p if r['object'] != PROTECTED])} | {g('HIGH_STEP')} "
              f"| {g('CAREFUL')} | {g('STOP')} | {g('NORMAL')} | {pct(hs, len(p))} |")


if __name__ == "__main__":
    main()
