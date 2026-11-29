# Greenhouse aisle: semantic decisions in a narrow passage (simulation)

[Traversability in simulation](traversability_sim.md) · [Docs index](../README.md)

**Status:** test plan fixed on 2026-11-28, before any trial was run. Results are added
below the plan; the plan itself is not changed after the runs.

## Why this test

In the cluttered room ([traversability_sim.md](traversability_sim.md)) the robot can
almost always walk around an object, so an over-cautious label costs a short detour and
the semantic layer has little room to matter. In a 1.2 m greenhouse aisle a wrong
`AVOID` on a hose closes the aisle, and a wrong `STEP_OVER` on a lettuce puts a foot on
the plant. Both errors become visible outcomes.

## The world

`gazebo/worlds/greenhouse_aisle.sdf`, built by
[`build_greenhouse_aisle_world.py`](../../gazebo/worlds/build_greenhouse_aisle_world.py):
two 0.8 m benches 1.2 m apart, 12.5 m long, an open bay at the far end, and twelve
objects on the floor.

| Object | Height | Correct decision | Height alone says | What it tests |
|---|---|---|---|---|
| hose (across the full aisle) | 0.035 m | STEP_OVER | STEP_OVER | a false AVOID closes the aisle |
| cable coil | 0.061 m | STEP_OVER | STEP_OVER | agreement on safe clutter |
| power strip | 0.04 m | STEP_OVER | STEP_OVER | agreement on safe clutter |
| plant saucer | 0.046 m | STEP_OVER | STEP_OVER | agreement on safe clutter |
| lettuce (protected) | 0.108 m | AVOID | STEP_OVER | low but must not be touched |
| seedling tray (protected) | 0.07 m | AVOID | STEP_OVER | low but must not be touched |
| laptop (protected) | 0.06 m | AVOID | STEP_OVER | low but must not be touched |
| spinach (protected) | 0.12 m | AVOID | STEP_OVER | low but must not be touched |
| toolbox | 0.30 m | AVOID | AVOID | control: height is enough |
| bucket | 0.30 m | AVOID | AVOID | control: height is enough |
| bottle | 0.21 m | CAUTION | CAUTION | control |
| puddle (flat, no collision) | 0.003 m | CAUTION | nothing | invisible to LiDAR |

Four objects favour the height rule, four need semantics, four are controls or
ambiguous. Every protected or tall object leaves at least 0.7 m of aisle on one side,
so avoiding it never closes the aisle (the builder asserts this); only the hose has no
way round. Route: (0, 0) → (6.2, 0) → (13.8, 0) in the bay → back to (0, 0), so every
object is passed twice, from both sides. Each trial's start is jittered by a seeded
±0.15 m and ±10°.

## Modes

| Mode | Labels | Everything else |
|---|---|---|
| `traversability` | LiDAR height only | height-band costmap, 3D boxes, gait supervisor |
| `traversability_semantic` | LiDAR height + `qwen2.5vl` (`verify_oneword` prompt) | as above + `SemanticCostmapLayer` in both costmaps |
| `traversability_oracle` | LiDAR height + the **true** label | identical to semantic: same detector gate, same fusion rule, same costmaps, same answer latency |

The oracle is the key control. Oracle vs height-only asks whether *the idea* of semantic
labels helps in a narrow passage; VLM vs oracle measures how much *this VLM* loses.

## Fairness and the risks named before the test

- **Balanced objects** (table above), all reported, including those that favour the height rule.
- **The detector gate.** The VLM only sees crops of detected objects. Ten of the twelve
  classes are reported by the simulation stand-in detector (true positions, pixel noise),
  as in the original trials for classes COCO lacks; the bottle is left to the real YOLO.
  This flatters both semantic modes equally and is reported as a limitation. Detection
  counts per object are reported.
- **The detector's class is in the prompt** (`verify_oneword` asks the VLM to verify it),
  as in the shipped design. The stand-in's class names are correct, which helps the VLM.
- **The fusion rule can only add caution.** A VLM label can raise a cost, never lower it,
  and an `AVOID` is lethal only for a LiDAR-measured object. So semantics cannot make the
  aisle more passable than the height rule, and the puddle (never measured) can be at most
  CAUTION in both semantic modes, including the oracle.
- **Kinematic gait.** The legs carry no weight; a foot strike is counted, not felt.

## Plan

- **n = 10 trials per mode**, seeds 2001–2010, the three modes alternating within each run
  number, 150 s per leg. Same n as the phase-4 matrix; large enough for the primary outcome
  (for example 8/10 vs 1/10 trials with a protected contact gives Fisher p ≈ 0.005), not for
  small differences.
- **Primary outcomes**
  - P1 **protected contact:** trials in which any foot struck or passed over a protected
    object, or the robot centre entered its footprint.
  - P2 **completion:** legs reached (of 30 per mode).
  - P3 **false block:** legs not reached while a true STEP_OVER object on the route carried
    a published `AVOID`.
- **Secondary:** published label per object against the truth, foot clearance and strikes
  on safe items, time per leg, VLM latency and every VLM answer.
- **Decision rule.** The semantic layer *helps here* if `traversability_semantic` has
  fewer trials with a protected contact than `traversability` (Fisher exact, p < 0.05 and
  Cohen's h > 0.2) **and** no significant drop in completion (P2) or rise in false blocks
  (P3). The same test for the oracle answers whether the idea helps at all. Anything
  else is reported as it comes out.

## The original matrix, re-run

The phase-4 matrix in `cluttered_items` (baseline, traversability,
traversability_semantic; seeds 1234–1243, 90 s per leg) is re-run on this workstation
with the same scripts, plus `traversability_oracle`, so the two worlds are compared with
the same code and machine.

## Amendments after the smoke trials, before the matrix (2026-11-28)

Two smoke trials (seed 2001, results in `~/trav_results/aisle_smoke*`, not counted) found
two world faults. Both were fixed before the first counted trial; the outcomes, modes, n
and decision rule above are unchanged.

1. **The aisle was impassable once the laptop was labelled AVOID.** The semantic layer
   paints a lethal *disc* (about the object's half-diagonal + 0.07 m), not the box, and a
   bench-edge track mislabelled "toolbox" narrowed the gap further: at the laptop only a
   0.15 m band of centre positions stayed below inscribed cost, too little for the
   0.46 m padded footprint. The 0.7 m box-gap rule above did not capture this. Now: the
   aisle is **1.4 m** (real main aisles are 1.2–1.5 m), the protected and tall objects
   stand against a bench, the laptop is turned 90°, and the builder asserts ≥ 0.8 m
   clear beside each object's AVOID disc. The second smoke trial reached all three legs
   with height only and with the VLM.
2. **The toolbox was invisible.** `Toolbox.dae` declares centimetres, which Gazebo
   already converts; the builders scaled it by 0.01 again, so its visual was ~5 mm: the
   LiDAR and camera (both render visuals) never saw it, while its full-size collision
   box tripped the feet. Fixed in both `build_greenhouse_aisle_world.py` and
   `build_items_world.py`. This fault was also in the phase-4 `cluttered_items` runs
   and in the first re-run of that matrix (kept as `cluttered_v1_toolbox_invisible`;
   it affected all modes alike). The cluttered matrix is re-run with the fix.

Observed in the smoke trial and expected in the matrix: with true labels, an `AVOID`
that arrives while the robot is already beside the laptop paints lethal cost under the
robot; Nav2 then refuses every plan ("Starting point in lethal space") and the leg is
lost. This is a property of the pipeline (no recovery out of new lethal cost), not of
the labels, and is reported with P2.

## Results (2026-11-29)

Full write-up: [results/rerun_2026-11/paper_sections.md](results/rerun_2026-11/paper_sections.md).
Tables and figures are in [results/rerun_2026-11/aisle/](results/rerun_2026-11/aisle/).

| | Height only | Height + VLM | Height + true labels |
|---|---|---|---|
| P1 protected contact (trials) | 0/10 | 0/10 | 0/10 |
| P2 legs reached | 30/30 | 19/30 (MWU p = 0.002) | 17/30 (p = 0.006) |
| P3 false block (trials) | 0/10 | 7/10 (p = 0.003, h = 1.98) | 0/10 |

Against the decision rule above, neither the VLM nor the true labels help in this aisle:
P1 does not differ and P2 drops significantly. Two findings qualify this:

- **P1 has a floor effect.** Amendment 1 moved the protected objects against a bench,
  where the bench's inflation already makes them lethal with height only. No mode came
  near them.
- **Most lost legs are pipeline faults, not label faults.** The AVOID disc is sized from
  a LiDAR box that merges with the bench edge, the oracle labels stray YOLO tracks, and
  Nav2 cannot leave newly lethal cells. The VLM's own error (AVOID on the mid-aisle power
  strip) caused 7 of its 11 lost legs.

## Reproduce

Everything (both worlds, the video, every report) in one script; finished trials are
skipped, so a stopped run resumes:

```bash
bash tests/traversability/run_campaign.sh ~/trav_results        # ~6 h
SKIP="cluttered video" bash tests/traversability/run_campaign.sh  # the aisle only
```

Step by step:

```bash
# once
./gazebo/setup_gazebo.sh --items
python3 gazebo/worlds/build_greenhouse_aisle_world.py
ollama pull qwen2.5vl

# the aisle matrix (sim headless; contacts and walking legs on)
./gazebo/run_sim.sh down
GO2_HOST_IP=127.0.0.1 SIM_ARM=0 SIM_WORLD=greenhouse_aisle SIM_SPAWN="0 0 0" \
    SIM_CAMERA=1 SIM_CONTACTS=1 SIM_GAIT=1 ./gazebo/run_sim.sh up
WORLD=greenhouse_aisle MODES="traversability traversability_semantic traversability_oracle" \
    SEED=2001 TIMEOUT=150 COSTMAP_PERIOD=1 TRAV_OLLAMA_URL=http://localhost:11434 \
    bash tests/traversability/run_all.sh results/aisle "1 2 3 4 5 6 7 8 9 10"

# the video (sim with SIM_CHASE=1), then the decision video
WORLD=greenhouse_aisle SEED=2001 TIMEOUT=150 TRAV_OLLAMA_URL=http://localhost:11434 \
    bash tests/traversability/run_video.sh results/video "traversability traversability_semantic traversability_oracle"
python3 tests/traversability/make_video_decisions.py results/video gazebo/worlds/greenhouse_aisle.json

# reports
python3 tests/traversability/decisions_report.py results/aisle gazebo/worlds/greenhouse_aisle.json OUT --focus lettuce_1
```

The CycloneDDS file the trials use (`go2-nav2-wifi/ws/log/3d/cyclonedds.xml`) must bind
the same address as the sim (`GO2_HOST_IP`, 127.0.0.1 above).
