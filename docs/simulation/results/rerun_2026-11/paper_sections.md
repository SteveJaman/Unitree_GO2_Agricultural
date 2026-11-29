# Paper draft: Sections 4 and 5 (simulation campaign, November 2026)

Every number below comes from `stats.md`, `safety.md` and `decisions.md` in
[`aisle/`](aisle/) and [`cluttered/`](cluttered/), and from the raw trials in
`~/trav_results/{aisle,cluttered,video}`. The whole campaign is rebuilt by
`bash tests/traversability/run_campaign.sh ~/trav_results` (about 6 h).

## 4. Experimental setup

### 4.1 Worlds and objects

Both worlds are built with Gazebo Harmonic and run headless at a real-time factor of
1.00 in every trial. The robot is a Go2 model with kinematic (non-load-bearing) walking
legs, a gpu_lidar standing in for the L1/Mid-360, and a 640×360 front camera.

**W1: cluttered room** (`cluttered_items`, from phase 4). Twenty objects on an open
floor. The robot can almost always walk round an object. Route: three goals, 90 s
per leg. *Should cross?* = the correct decision is STEP_OVER.

| Object | Height (m) | Correct | Should cross? |
|---|---|---|---|
| keyboard, power strip ×2, saucer, book, cable coil, pot, blue mug | 0.024–0.095 | STEP_OVER | yes |
| laptop ("protected, low") | 0.06 | CAUTION | no |
| white mug, plastic cup, shoe, bottle | 0.115–0.21 | CAUTION | slowly, if at all |
| toolbox, trash bin, backpack, side table, cabinet, chair, shelf | 0.30–1.84 | AVOID | no |

**W2: greenhouse aisle** (`greenhouse_aisle`, new). Two 0.8 m benches 1.4 m apart,
12.5 m long, twelve objects on the floor. Route: (0, 0) → (6.2, 0) → (13.8, 0) →
(0, 0), 150 s per leg, so every object is passed twice.

| Object | Height (m) | Correct | Height rule alone says | Should cross? |
|---|---|---|---|---|
| hose (full width) | 0.035 | STEP_OVER | STEP_OVER | yes (the only way through) |
| cable coil, power strip, saucer | 0.04–0.061 | STEP_OVER | STEP_OVER | yes |
| lettuce, seedling tray, laptop, spinach | 0.06–0.12 | AVOID | STEP_OVER | no |
| toolbox, bucket | 0.30 | AVOID | AVOID | no |
| bottle | 0.21 | CAUTION | CAUTION | no |
| puddle (no collision) | 0.003 | CAUTION | (not seen) | slowly |

The aisle's plan, n and decision rule were written down before any counted trial
([greenhouse_aisle.md](../../greenhouse_aisle.md)). It was amended once after two smoke
trials (aisle widened from 1.2 to 1.4 m; toolbox scale bug fixed). The toolbox bug also
affected the phase-4 runs and the first re-run of W1, which was therefore repeated; the
first run is kept as `cluttered_v1_toolbox_invisible`.

**Spawn and goal sampling.** Goals are fixed per world. The start pose is jittered from
a per-trial seed (W1: seeds 1234–1243; W2: 2001–2010; ±0.15 m and ±10°). Trial *k* uses
the same seed in every mode, so modes are paired by start pose.

### 4.2 Modes compared

| Mode | Label | Costmap | Gait | Labels |
|---|---|---|---|---|
| `baseline` | Baseline (low step) | 2D LiDAR obstacles | fixed NORMAL | none |
| `traversability` | Height only | height bands (step-over ≤ 0.12 m, lethal ≥ 0.22 m) | supervisor: 3D boxes + costmap backstop | height |
| `traversability_semantic` | Height + VLM | as above + `SemanticCostmapLayer` | as above | qwen2.5vl, `verify_oneword` prompt |
| `traversability_oracle` | Height + true labels | identical to semantic | as above | ground-truth label of the nearest object; same detector gate, fusion rule and 1.0 s latency |

The baseline was run in W1 only. In W1 the planner's foot lift is fixed at the low step,
and the goal of the aisle (W2) is to test labels, not gait.

The fusion rule can only add caution. A VLM label can raise a cost and never lower it,
and AVOID becomes lethal only for an object the LiDAR has measured (otherwise it becomes
CAUTION). The semantic layer paints AVOID as a lethal disc of radius
= LiDAR box half-diagonal + 0.07 m.

### 4.3 Trials

- **N = 10 trials per mode in each world:** W1 40 trials (120 legs), W2 30 trials (90 legs).
- Modes alternate within each run number (trial 1 of every mode, then trial 2, …).
- One workstation (NCSL-X), one Gazebo instance, restarted between worlds.
- **Video:** one extra filmed trial per mode in W2 (seed 2001, chase camera), not counted.

### 4.4 Metrics

| Metric | Definition | Unit of analysis |
|---|---|---|
| P1 protected contact | trial in which any foot struck or passed over a protected object, or the robot centre entered its footprint | trial |
| P2 legs reached | legs that ended within the goal tolerance before the timeout | leg (reported per mode out of 30); tested per trial |
| P3 false block | trial with a leg not reached while a true STEP_OVER object on the route carried a published AVOID | trial |
| Foot clearance | for each foot path crossing an object ≤ 0.10 m tall: lowest foot height above the top; *cleared* if > 0 | pass (clustered by trial) |
| Foot strikes | contact-sensor hits from a foot on an object | trial |
| Planner decision per object | median local-costmap cost on the object's true footprint while within 2.5 m: S (< 128), C (128–252), A (≥ 253), – (never in the window) | object × trial |
| Published label | the semantic layer's label for the track nearest the object | object × trial |
| VLM answer accuracy | answers equal to the object's true label; non-format answers count as wrong (UNKNOWN) | VLM call |
| Backstop raised | gait samples where the costmap backstop lifted the gait above the box-based gait | gait sample (reported per trial) |
| Gait agreement | share of gait samples whose gait equals the gait the true objects ahead call for | gait sample |
| Collision aborts, plans refused | Nav2 controller aborts, "Starting point in lethal space" refusals | trial |

### 4.5 Statistical tests

- **Proportions over trials (P1, P3):** Fisher exact test against `traversability`, with
  Cohen's h as effect size and Wilson 95 % intervals.
- **P2:** Mann-Whitney U on legs reached per trial (each trial is one observation), plus a
  per-leg Fisher test for comparison with phase 4.
- **Per-object and per-pass rates:** 95 % CIs by cluster bootstrap that resamples whole trials,
  so repeated passes within one trial are not treated as independent.
- **Continuous per-trial metrics:** Welch's t-test (`stats.md`) and Mann-Whitney U with
  r as effect size (`safety.md`).
- **Significance:** a result counts only if p < 0.05 and the effect is above "small"
  (h > 0.2, r > 0.1). With n = 10 per mode, only large effects can reach this; all
  others are reported as estimates with intervals.
- No correction for multiple comparisons. Only P1–P3 were pre-specified; every other test
  is exploratory.

## 5. Results

![Outcomes, aisle](aisle/fig_outcomes.png)
![Outcomes, cluttered room](cluttered/fig_outcomes.png)

### 5.1 Does height-aware gait improve foot clearance?

**Claim.** In W1, with the height-aware gait, feet cleared low items about twice as
often as with the fixed low step. With n = 10 this is suggestive but not significant.

| W1, items ≤ 0.10 m | Passes | Cleared | Cluster 95 % CI | Median clearance |
|---|---|---|---|---|
| Baseline (fixed NORMAL) | 31 | 29 % | 9–45 % | −1.3 cm |
| Height only | 41 | 54 % | 39–73 % | +3.5 cm |
| Height + true labels | 41 | 59 % | 42–79 % | +6.8 cm |
| Height + VLM | 17 | 41 % | 7–78 % | −1.2 cm |

Figure: `cluttered/foot_clearance.png`.

**Tests.**
- Height only vs baseline, per pass: p = 0.064, h = 0.51. Per trial (share cleared,
  Mann-Whitney): p = 0.077.
- Oracle vs baseline, per pass: p = 0.025, h = 0.60.
- Foot strikes on step-over items: 2.0 vs 0.7 per trial (Welch p = 0.11).

In W2 every height-aware mode cleared 84–91 % of passes. The hose alone gives each
trial at least four passes. W2 has no baseline (fixed-gait) mode, so these numbers show
that the gait works in the aisle, not that it is better than a fixed gait there. The
comparison rests on W1 alone.

**Caveats.**
- The legs are kinematic: a foot that "clears" by 3 cm in simulation has not been
  validated on the real gait.
- Clearance comes from the gait the supervisor publishes. In W1, 22 of the 41
  height-only passes were logged under STOP, which means the robot crept over the item
  while the supervisor asked for a stop (see 5.3).
- The VLM mode has the fewest passes (17) because it avoided more objects.

### 5.2 Were the semantic decisions appropriate?

**Claim.** qwen2.5vl's answers matched the true label in fewer than half of the calls.
Two failure types dominate:
- **Format non-compliance:** the model answers with a class name, "NO" or "MATCH"
  instead of one of the three words.
- **Over-avoidance of low objects.**

Its protective effect in W1 comes from that over-avoidance, not from correct labels.
The oracle (true labels) does not reproduce the effect.

| | W2 aisle | W1 room |
|---|---|---|
| VLM calls (matched to an object) | 704 | 391 |
| Answers not in the format (→ UNKNOWN) | 230 (33 %) | 61 (16 %) |
| Correct, all answers | 290 (41 %) | 179 (46 %) |
| Correct, answers in the format | 290/474 (61 %) | 179/330 (54 %) |
| Median latency | 0.97 s | 0.97 s |

Systematic errors (true label → most frequent VLM answer):
- **W2:** seedling tray AVOID → STEP_OVER (41 of 64); power strip STEP_OVER → AVOID
  (15 of 25); puddle CAUTION → STEP_OVER (49 of 81); toolbox AVOID → STEP_OVER or
  UNKNOWN (123 of 142). Lettuce, laptop, spinach and bucket were mostly AVOID when an
  answer was in the format.
- **W1:** chair AVOID → STEP_OVER (21 of 25); shoe CAUTION → STEP_OVER (25 of 33);
  laptop CAUTION → AVOID (12 of 17); pot STEP_OVER → AVOID (9 of 13).

Laptop/book in W1:
- **Laptop (true CAUTION):** the VLM published AVOID in 5 trials, and the planner treated
  the laptop as lethal in 6 of 10, against 0 of 10 with height only. Laptop touched in
  1/10 VLM trials vs 4/10 height-only and 4/10 oracle.
- **Book (true STEP_OVER):** labelled in 1 trial, touched 2/10 in every height-aware mode.

So the VLM "protected" the laptop by giving it a stronger label than the true one; the
oracle, which gives CAUTION, does not protect it.

**P1** (protected contact, W1):
- VLM 1/10 vs height only 4/10: p = 0.30, h = −0.73 (large effect, not significant).
- Oracle 4/10: p = 1.0.

**P1** (W2): 0/10 in all three modes, so there is nothing to test (see caveat).

Figures:
- `*/fig_object_decisions.png`: decision and contact per object.
- `*/fig_vlm_gallery.png`: crops with the raw replies.
- `*/fig_costmap_timeline.png`: one object over a whole trial, with the robot camera
  above the costmap.
- Every prompt and raw reply is in `*/data/vlm_calls.csv`, and the prompt text is in
  `decisions.md`.

**Caveats.**
- **Aisle floor effect.** In the amended aisle, the protected objects stand against a
  bench, so the bench's inflation already makes their footprints lethal with height only
  (S/C/A = 0/0/10/0 for all four). No mode came near them, so the aisle cannot show a
  protection benefit. The amendment that made the aisle passable also removed P1's power.
  This was not foreseen when the amendment was made.
- **Detector stand-in.** The VLM only sees crops from a simulation stand-in detector with
  correct class names, and the prompt includes that class.
- **Rendered images.** Crops are rendered meshes, not photographs.
- **Truth tables differ between worlds.** The laptop is CAUTION in W1 (inherited from
  phase 4) and AVOID in W2.

### 5.3 Does the backstop change gait selection?

**Claim.** Yes. The costmap backstop chooses the gait most of the time, and it never let
NORMAL through when the costmap saw an object.

| | W1 height only | W1 VLM | W1 oracle | W2 height only | W2 VLM | W2 oracle |
|---|---|---|---|---|---|---|
| Gait samples raised by the backstop (median share per trial) | 77 % | 68 % | 76 % | 65 % | 33 % | 65 % |
| NORMAL while the costmap saw an object (backstop failure) | 0 / 1330 | 0 / 3387 | 0 / 1930 | 0 | 0 | 0 |
| NORMAL, seen by neither costmap nor boxes (perception gap) | 2 / 1330 | 2 / 3387 | 0 / 1930 | 0 | 0 | 0 |

Gait agreement with the true gait (pooled over modes):
- **W1:** 0.25 from the boxes and 0.50 with the costmap.
- **W2:** 0.12 and 0.23.

The low agreement in W2 is over-caution. The benches are always inside the costmap
corridor, so the backstop keeps the gait at CAREFUL or STOP along most of the aisle.
That is safe, but slow. The time cost was not measured, because no mode walks the
aisle at NORMAL gait.

**Test.** None. This campaign has no `nobackstop` ablation, so the result is a
description of what the backstop did, not a causal effect on contact.

**Caveat.** "Backstop raised" counts samples, not decisions. In W2 the VLM mode's lower
share is because those trials ended early (fewer metres in the aisle), not because the
backstop behaved differently.

### 5.4 Navigation success (goals reached)

**Claim.**
- Height-only navigation is as reliable as the baseline in W1 and perfect in W2.
- Both semantic modes lose about a third of the legs in W2. The cause is mainly in how
  AVOID is painted, not in which label is given, because true labels lose as many legs
  as the VLM.

| Legs reached (of 30) | Baseline | Height only | Height + VLM | Height + true labels |
|---|---|---|---|---|
| W1 room | 28 | 28 | 18 (MWU p = 0.052) | 25 (p = 0.32) |
| W2 aisle | n/a | 30 | 19 (p = 0.002) | 17 (p = 0.006) |

**P3** (false block, trials):
- **W2:** VLM 7/10 vs 0/10, p = 0.003, h = 1.98; oracle 0/10.
- **W1:** VLM 4/10 vs 0/10, p = 0.087.

**Pre-registered decision rule, W2:**
- **VLM:** no P1 difference (0 vs 0), significant drop in P2 and rise in P3, so the
  semantic layer **does not help in this aisle**.
- **Oracle:** no P1 difference and a significant drop in P2, so **the idea, as
  implemented, does not help in this aisle either**.

Where the 24 lost legs in W2 stalled (`aisle/fig_aisle_blockages.png`):

| Cause | VLM legs | Oracle legs |
|---|---|---|
| VLM labelled the power strip (mid-aisle, true STEP_OVER) AVOID: its disc closes the centre | 7 (4 trials) | 0 |
| Two AVOID discs on opposite benches leave less than the padded footprint between them (toolbox/laptop at 8.3–9.3 m; spinach/bucket at 11.4–12.2 m) | 4 | 7 |
| Disc on the seedling tray, enlarged by a stray YOLO "keyboard" box at the same spot | 0 | 6 |

The pipeline faults behind the second and third causes:
1. **The disc radius comes from the LiDAR box.** An object against a bench is often
   clustered together with the bench edge (the toolbox box was 1.27 m long, disc
   r = 0.70 m), so its disc covers half the aisle. The builder's ≥ 0.8 m check used the
   true size.
2. **The oracle labels every track, including YOLO false positives.** It gives each
   track the label of the nearest true object, so "suitcase", "cup", "kite" and
   "keyboard" tracks next to protected objects became extra AVOID discs.
3. **No recovery from lethal cost under the robot.** When an AVOID disc arrives while
   the robot is beside the object, Nav2 refuses every plan ("Starting point in lethal
   space": 3.0 per trial with the VLM, 4.6 with the oracle, 0 with height only) and the
   leg times out. This is the smaller cause. The stalls inspected end in "No valid path",
   because the discs had closed the aisle ahead of the robot. Recovery alone would not
   have saved those legs; the disc shape (fault 1) is the main fix.

The P3 count (VLM 7/10) is wider than the VLM's own errors. P3 counts a trial when any
true STEP_OVER object on the route carried an AVOID while a leg was lost. By where the
robot stopped, the VLM's error closed the aisle in 4 of 10 trials (the power strip). The
other 3 stalled between correctly labelled discs, as the oracle did. Likewise, the
oracle's "perfect labels" are perfect on real objects only: 6 of its 13 lost legs involve
discs on YOLO false-positive tracks.

The VLM mode also aborted more often in W1 (5.0 Nav2 collision aborts per trial vs 0.5)
and walked less (13.5 m vs 19.4 m). In W1 those losses come from the VLM's labels,
because the oracle lost only 3 legs.

**Caveat.** Most of the W2 loss is a property of this costmap implementation in a
1.4 m aisle, and these causes are identified from the logs after the runs, not
pre-specified. Each of the three faults has a direct fix (see the list after 5.5).

### 5.5 Real-robot tests

Not part of this campaign. To write this section from what was actually done:
- **List** each real-robot session (date, place, what ran, outcome, logs).
- **Missing:** no recorded rosbag that has the camera, costmap and gait together, so the
  costmap timeline cannot be made for a real run.
- **Pending:** the Point-LIO accelerometer + gravity test (`pointlio_accel_go2.yaml`
  replay, CMU IMU calibration as fallback) is planned with the dog.
- **State plainly:** foot clearance, contacts and VLM accuracy on real images are not
  measured.

### What the experiments show

1. **The height-aware gait** roughly doubles the share of feet that clear low clutter
   (29 % → 54–59 % of passes). With n = 10 this does not reach p < 0.05, but the
   interval and effect size are consistent across both height-aware modes.
2. **The costmap backstop** sets the gait most of the time and never failed to lift it
   when the costmap saw something. It is also over-cautious next to static structure
   (benches), which costs time but not success.
3. **The VLM is not accurate enough to act on.** It answered correctly 41–46 % of the
   time and out of format 16–33 % of the time. Its apparent protection of the laptop in
   W1 comes from over-avoidance, which also costs 10 of 30 legs.
4. **True labels don't help either, with this costmap.** Even with perfect labels the
   pipeline loses legs in a narrow aisle, because AVOID is painted as a disc sized by a
   LiDAR box that merges with nearby structure, and because Nav2 cannot leave newly
   lethal cells. Fixing the label source alone will not make semantic AVOID safe to use
   in narrow rows.
5. **n = 10 per mode is enough to detect losses in completion, but not differences in
   contact rates.** The first W1 re-run gave height-only P1 = 1/10 and the repeat gave
   4/10.

### Threats to validity

- Simulation only, with kinematic legs (contacts counted, not felt).
- A stand-in detector with correct class names gates the VLM.
- Rendered images.
- One machine and one Ollama model.
- The truth tables were set by the authors, and the laptop's label differs between worlds.
- The phase-4 and first W1 results had an invisible toolbox.
- Some meshes are untextured (toolbox, saucer).
- The aisle amendment created a P1 floor effect.
- No backstop ablation.
- The blockage analysis was done after the runs.

### What to add, or run next

1. **Paint AVOID as the oriented LiDAR box** (or the camera box projected to the ground),
   not a disc, and clip it against static structure. Then re-run the aisle.
2. **Recover from lethal cost under the robot:** ignore semantic cost inside the current
   footprint, or clear and back up.
3. **Make the oracle label only tracks that match a true object**, so stray YOLO tracks
   are not labelled.
4. **Constrain the VLM's output** to the three labels (structured or JSON output, or
   logit-restricted decoding), then report accuracy again. This removes the 16–33 %
   out-of-format replies, but answers in the format were still only 54–61 % correct, so
   accuracy needs its own fix (a better prompt or model, or a few labelled examples).
5. **Run a second, pre-registered aisle** with protected objects 0.3 m off the bench, so
   P1 can differ between modes. First confirm in a smoke trial that the height-only mode
   actually touches the plants in that layout; otherwise P1 has the same floor effect.
6. **Run a `traversability_nobackstop` ablation** so 5.3 can make a causal claim.
7. **Record one real-robot rosbag** with camera, costmap and gait together for 5.5.

### Media

- **Videos** (not in git). Each shows the three modes side by side, with the same
  seed (2001) and settings as the counted trials. Per-mode clips are in the same folders.
  - **Top view:** `~/trav_results/video_top/side_by_side.mp4`. The camera follows the
    robot from behind and 1.5 m above, like a third-person game camera, so the aisle and
    the objects about 3 m ahead are in view. Best for presentations. These filmed trials
    are not counted. Outcomes: height only 3/3 legs; VLM 1/3; true labels 1/3. They show
    the same failure as the counted runs.
  - **Side view:** `~/trav_results/video/side_by_side.mp4`. The camera is beside the
    robot at leg height, to show the feet over the objects.
- **Video stills:** [`video/`](video/) (side) and [`video_top/`](video_top/) (top).
- **To film again:** start the sim with `SIM_CHASE=1 SIM_CHASE_VIEW=top` (or leave
  `SIM_CHASE_VIEW` unset for the side view), then run `run_video.sh` and
  `make_video_decisions.py`.
- **Costmap timeline with robot camera:** `*/fig_costmap_timeline.png`.
- **Aisle blockages:** [`aisle/fig_aisle_blockages.png`](aisle/fig_aisle_blockages.png).
