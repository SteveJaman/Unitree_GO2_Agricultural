# Next-best-view trials: SSL-Semantic-NBV's planner and arm control on our D1 arm

Live Gazebo trials, run headless. The Unitree D1-550 arm on the Go2 (mounted at the dog's rear;
the dog parks tail-first) takes wrist RGB-D views of a lettuce on the CropKing NFT 4-6 rack. Each
next view is chosen by one of four policies:

- **`ssl_voxel`**: the next-best-view planner of SSL-Semantic-NBV (Ci et al., IROS 2026,
  [github.com/WUR-ABE/SSL-Semantic-NBV](https://github.com/WUR-ABE/SSL-Semantic-NBV)), with their
  arm control (a MoveIt pose goal per view). Their code runs unchanged; only the arm is ours.
- **`semantic`**: our YOLO-driven, target-aware planner with a motion cost and its own stop rule
  ([arm_image_capture_report.md §4.10](arm_image_capture_report.md)).
- **`predefined`**: the fixed sweep.
- **`random`**: random view order.

This document is the trial record. The wider study (the grid capture, the orbit, the offline
replay) is in [arm_image_capture_report.md](arm_image_capture_report.md) §5.9.

**Status (2026-12-02):** done for both conditions. 10 paired trials per policy on a healthy
lettuce and on a diseased one: 80 live runs and 1,133 wrist images. A bug in our bridge to their
planner was found and fixed on the way, and all 20 of its runs were redone (§2.4).

## 1. Summary

| | Healthy lettuce | Diseased lettuce |
|---|---|---|
| Plant coverage R after 15 views: theirs / ours / sweep / random | **0.634** / 0.583 / 0.559 / 0.604 | **0.616** / 0.568 / 0.529 / 0.569 |
| Lesion recall L after 15 views | – | **0.812** / 0.761 / 0.721 / 0.755 |
| Arm energy (J): theirs / ours | 25.9 / **14.5** (−44 %) | 26.5 / **18.2** (−31 %) |
| Arm time (s): theirs / ours | 110 / **45** (−59 %) | 110 / **52** (−53 %) |
| R at an equal 15 J budget: theirs / ours | 0.574 / 0.573 | 0.546 / 0.540 |

- **Their planner sees the most of the plant, and of its lesions, in 15 views.** It beats ours,
  the fixed sweep and random on final coverage (Mann-Whitney p ≤ 0.03 in both conditions). On the
  diseased plant it also has the highest lesion recall: 0.812 against 0.761 for ours (p = 0.009).
- **It pays for that in arm energy and time.** It uses 1.4–1.8 times our planner's energy and
  more than twice its time (p < 0.001). Its views are far apart (a median step of 38° against
  18° for ours), and it has no stop rule, so it always uses the whole budget.
- **For the same energy, the two planners see the same.** At 10, 15 and 20 J their coverage and
  lesion recall lie within each other's 95 % CI (Figure 3, §3.3). Its extra coverage is bought
  with energy that ours does not spend: ours stops after 10.6 (healthy) or 12.7 (diseased) views.
- **Both beat the fixed sweep and random**, per view and per joule.
- **Their arm control works on the D1.** All 300 of its moves reached the view through the MoveIt
  pose goal alone, with MoveIt solving the IK; none needed our joint-goal fallback.
- **Their planner is slow.** It takes 2.2 s per choice on the host GPU, against milliseconds for
  ours on the CPU.
- **The diagnosis is easy on this plant.** Every policy reaches P(diseased) ≥ 0.9 within 2–4
  views in all 10 trials. The policies differ in how much of the plant and its lesions they see,
  not in the diagnosis.

In their own simulation (tomato plants, a 1.2 m × 1.2 m plane of 81 views in front of an ABB arm),
the same voxel planner reaches a whole-plant AUC of 0.575, against 0.44 for their fixed order and
0.28 for random (their published `NO_COLOR_RESULTS/0_PLANT`). On our arm its ranking holds: it is
first, ahead of random, and the fixed sweep is last. The gaps are smaller (AUC@15 0.502 / 0.484 /
0.397) because the D1 reaches only 33 of the 130 candidate views, all within ±45° of the plant's
front.

## 2. What was run

### 2.1 Their code on our arm

SSL-Semantic-NBV is a ROS 1 (Noetic) workspace for an ABB IRB 1200 with an L515 camera. Two of
its parts move the arm:

| Their part | What it does | How it runs here |
|---|---|---|
| `abb_control` (`ArmControl::MoveToGoal`) | MoveIt: `setPoseTarget(view)`, `plan`, `execute` | The same call on our MoveIt 2 (`move_group` action, pose constraints on `camera_link`: 5 mm, 0.03 rad on the viewing axis, roll free). MoveIt's KDL solver finds the IK. If MoveIt fails, the node falls back to a joint goal from our IK. |
| `active_vision` (`voxel_global_nbv`, adapted from gradientnbv) | Voxel occupancy and semantics from depth; the volumetric gain of each candidate view, by ray casting; the best candidate is next | Imported **unchanged** from a clone outside this repository (tested at `d3062ae`), by [`ssl_voxel_server.py`](../../scripts/tools/plant_study/ssl_nbv_bridge/ssl_voxel_server.py) on the host GPU |

Their learned network (`ssl_semantic_nbv_NOCOLOR`) is **not** used. Its output head scores exactly
the 81 views of their 9 × 9 plane at 0.15 m spacing, a 1.2 m wide plane, which is far beyond the
D1's reach (about 0.55 m). It would have to be retrained on our candidate set.

The voxel planner is the paper's strongest non-learned baseline. It needs no checkpoints and
works on any candidate set.

### 2.2 The bridge

[`semantic_nbv_node.py`](../../scripts/nodes/semantic_nbv_node.py) `--policy ssl_voxel` runs
inside the `go2-sim` container (ROS 2 Humble). Their planner runs on the host (PyTorch, CUDA) and
talks to the node through files, the same exchange as the YOLO detector. After each view the node
sends:

- the depth (m);
- the target mask: plant-coloured pixels inside the target plant's YOLO box, or lesion pixels on a
  diseased plant;
- the camera pose in the world;
- the poses of the candidates not yet visited.

The server then calls their functions in the order their `compare_diff_planners.py` does:

1. `init_voxel_grid`: a 0.45 m cube at 3 mm (their `octo_resolution`), centred on the plant-centre
   guess.
2. `depth_to_voxels`: their semantics image (score 0.7, label 1 on target pixels) and their
   viewpoint format (x y z w x y z).
3. `crop_grid` on their region-of-interest rule (`environment.update_roi_bbox`):
   - set by the first view with more than 5 target points: ± dim/2 in x and y around the target
     points, the full grid height (dim 0.8 m for PLANT, 0.3 m for FRUIT; we use FRUIT for lesions);
   - grown by every later view with target points;
   - clipped to the grid.
4. `active_view` over the candidates; its best one is the reply.

**Frames and camera.** Their ray sampler puts the optical frame 0.008 m forward and 0.045 m up from
the camera body (their L515 mount). Our `camera_link` is the optical centre, so the server sends
each pose shifted back by that offset. It also sets their intrinsics to our simulated D435i
(640 × 480, fx = fy = 462.76 px).

**Geometry check** on a recorded grid view (`img_x0.40_y0.00_z0.75`): the voxels their grid marks
occupied lie a median **1.3 mm** from our own back-projection of the same depth, and our points lie
1.9 mm from theirs. The frames, the intrinsics and the offset agree.

**Their ROS-1-only imports** are replaced by no-op stand-ins: RViz markers and `geometry_msgs`
poses. Their `T_from_rot_trans` is a 4 × 4 matrix from a rotation and a translation, re-written in
the same four lines.

**Licence.** Their code is GPL-3.0, and this repository is MIT. The bridge folder
([`ssl_nbv_bridge/`](../../scripts/tools/plant_study/ssl_nbv_bridge/README.md)) is therefore marked
GPL-3.0-or-later. It imports their clone and copies none of it. The rest of the repository talks
to it only through files.

### 2.3 Differences from their protocol

| Item | Theirs (paper, simulation) | Here |
|---|---|---|
| Arm, camera | ABB IRB 1200, L515 | D1-550 on a parked Go2, D435i (simulated) |
| Candidate views | 9 × 9 plane, 0.15 m spacing, 1.2 m × 1.2 m, every view assumed reachable | Two spheres around the plant (r = 0.25 and 0.32 m, elevations −20…+15°, azimuth −90…+90° in 15° steps, 130 poses), IK- and collision-checked: **33 reachable** (34 on the diseased plant) |
| Views | Precomputed point clouds (offline) | Live: the arm moves, and each view is rendered after it settles |
| Repeated views | Allowed (logged as "repeat view") | Excluded: only unvisited candidates are offered |
| Start view | Random | The candidate facing the plant, the same for every policy |
| Budget | 15 | 15 |
| Trials | 25 per condition | 10 paired trials (seeds 0–9: the plant-centre guess, ±3 cm per axis, is the same for every policy within a trial) |
| Coverage | Points within 3 mm of the ground-truth cloud | The orbit study's coverage: ground-truth mesh samples seen, on the plant's dog-side half (`coverage_eval.py`) |
| Lesion recall | Fruit / peduncle points | Ground-truth lesion-mask samples seen (the lesion texture's mask) |
| Energy, time | Not measured | Measured: ∫ Σ \|τᵢωᵢ\| dt over each move and settling, plus the 0.5 s hold |

### 2.4 A bridge bug, found and fixed (all `ssl_voxel` runs redone)

The first campaign's `ssl_voxel` runs were invalid. After the first view the planner's gain was
**exactly 98.2 for every candidate**, and it took the candidates in id order: it had become a
fixed order, not a planner. Its view paths walked the candidate list like a raster sweep.

The cause was in our port of their ROI rule, not in their planner:

- Their `crop_grid` zeroes everything outside the box with index slices such as
  `grid[0:x_min] = 0`.
- Our first port padded the target box (± 0.4 m for PLANT) but did not clip it to the 0.45 m
  grid, as their `update_roi_bbox` does. A box corner outside the grid gives a negative `x_min`,
  and `grid[0:-k]` is "all but the last k slices": the crop wiped nearly the whole grid.
- Clipping exactly to the grid edge was still not enough: the edge floors to index −1 in their
  float32 origin and wipes the grid the same way. The server now clips half a voxel inside.
- 98.2 is the entropy floor: about 39 M ray samples (640 × 480 × 128) each at p = 10⁻⁷.

**Check.** The saved requests of a failed run, replayed through the fixed server, give gains of
3.1–5.1 million, different for each candidate, falling as views are added, with a different best
view each time. In the rerun, the gain falls from about 5.0 to 1.8 million over a trial.

The invalid runs are kept in `log/nbv_live/<world>/runs_invalid_roi/` (not in git). For the
record they reached R = 0.568 (healthy) and 0.499 (diseased), below random; every number in this
document is from the rerun. A box edge on the grid edge could hit the same floor in their own
code; we did not test their set-up.

## 3. Results: healthy lettuce

Data: [`results/nbv_live/cropking_nft46/`](../../results/nbv_live/cropking_nft46/)
(`trials_stats.md`, `per_view.csv`, `arm_steps.csv`). The world is `cropking_nft46`, the target
the front lettuce, the detector the plain lettuce YOLO (no disease class).

### 3.1 Coverage, energy and time

Means ± 95 % CI over 10 paired trials (seeds 0–9). All four policies use the same 33 candidates and
the same centre guess within a trial.

| Policy | Views | Coverage R at the end | AUC@15 | R@10 | Arm energy (J) | Arm time (s) | Failed moves |
|---|---|---|---|---|---|---|---|
| **ssl_voxel** (their planner and arm control) | 15.0 | **0.634 ± 0.011** | **0.502 ± 0.006** | **0.602 ± 0.010** | 25.9 ± 0.9 | 110 ± 9 | 0 |
| semantic (ours) | 10.6 (own stop) | 0.583 ± 0.016 | 0.469 ± 0.013 | 0.570 ± 0.011 | **14.5 ± 1.0** | **45 ± 4** | 0 |
| predefined sweep | 15.0 | 0.559 ± 0.022 | 0.397 ± 0.009 | 0.442 ± 0.013 | 20.6 ± 0.9 | 75 ± 9 | 0 |
| random | 15.0 | 0.604 ± 0.020 | 0.484 ± 0.020 | 0.547 ± 0.023 | 25.8 ± 1.8 | 99 ± 5 | 1 |

Two-sided Mann-Whitney U, `ssl_voxel` against each other policy (n = 10 each):

| Against | R at the end | AUC@15 | R@10 | Energy | Time |
|---|---|---|---|---|---|
| semantic (ours) | < 0.001 | 0.003 | < 0.001 | < 0.001 | < 0.001 |
| predefined sweep | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 |
| random | 0.028 | 0.43 | < 0.001 | 0.57 | 0.10 |

![Live trials, healthy lettuce: coverage and arm energy per view](figures/nbv_trials_healthy.png)

*Figure 1. Healthy lettuce. Coverage R(n), left, and cumulative measured arm energy, right, mean ±
95 % CI over 10 trials. Our planner stops on its own after 10.6 views on average; after its stop,
its curve keeps its last value, and its energy curve goes flat.*

**Coverage.**

- Their planner is level with the others for the first five views, then pulls ahead from view 6
  and ends 0.05 above ours and 0.03 above random.
- It favours the far shell: 12.4 of its 15 views are at r = 0.32 m, against 7.6 of ours and none of
  the sweep's (Figure 2). The far shell's wider field of view takes in more of the plant per view,
  and their gain, which counts unknown voxels in the whole grid, rewards exactly that.
- The fixed sweep is last throughout: it spends its first views on the low shell, which the rack's
  channel lip partly hides.

**Energy and time.**

- Their planner has no motion term and no stop rule. It runs all 15 views and jumps between
  distant candidates: a median step of 38° on the view sphere, against 18° for ours and 15° for
  the sweep.
- Its median move costs 0.92 J and 7.1 s, against 0.43 J and 2.8 s for ours and 0.41 J and 3.4 s
  for the sweep. Random is similar to theirs (0.86 J, 6.2 s).
- Ours uses 44 % less energy and 59 % less time than theirs, for 0.05 less final coverage.

### 3.2 Where the arm went, and what it saw

![View order on seed 0, healthy lettuce](figures/nbv_paths_healthy.png)

*Figure 2. The views of seed 0 in the order each policy took them (azimuth and elevation around the
plant; circles on the near shell, r = 0.25 m, squares on the far shell, r = 0.32 m; colour from
first, dark, to last, yellow).*

The wrist images of the same trial, every view in the order taken. The label above each image is
the view count n, the elevation and azimuth, and the number of YOLO detections.

![Seed 0, healthy, their planner: all 15 wrist images](figures/nbv_views_healthy_ssl_voxel.jpg)

*Figure 2a. Their planner (`ssl_voxel`), seed 0.*

![Seed 0, healthy, our planner](figures/nbv_views_healthy_semantic.jpg)

*Figure 2b. Our planner (`semantic`), seed 0. It stopped itself after 10 views.*

![Seed 0, healthy, fixed sweep](figures/nbv_views_healthy_predefined.jpg)

*Figure 2c. The fixed sweep, seed 0.*

![Seed 0, healthy, random](figures/nbv_views_healthy_random.jpg)

*Figure 2d. Random order, seed 0.*

### 3.3 Coverage for a given energy

The arm's energy, not the view count, is what a battery-powered legged robot runs out of. Coverage
after the last view that fits within an energy budget:

| Policy | R at 10 J | R at 15 J | R at 20 J |
|---|---|---|---|
| ssl_voxel (theirs) | 0.495 ± 0.024 | 0.574 ± 0.013 | **0.608 ± 0.011** |
| semantic (ours) | **0.509 ± 0.025** | 0.573 ± 0.011 | 0.583 ± 0.016 (stopped) |
| predefined sweep | 0.385 ± 0.020 | 0.438 ± 0.016 | 0.535 ± 0.017 |
| random | 0.471 ± 0.028 | 0.520 ± 0.020 | 0.570 ± 0.017 |

![Coverage against the arm energy budget, healthy lettuce](figures/nbv_energy_healthy.png)

*Figure 3. Healthy lettuce: coverage against the arm-energy budget, mean ± 95 % CI.*

Up to about 15 J the two planners are level. After that, ours has stopped (at 14.5 J on average)
and theirs keeps buying coverage: 0.03 more for its last 11 J.

### 3.4 Their arm control and planning time

- **Arm control.** 150 of 150 moves reached the view through the MoveIt pose goal alone, with no
  fallback.
  - In the first (invalid) campaign, 3 of 300 moves timed out in execution (MoveIt −6) and the
    fallback joint goal moved the arm a long way (19 J and 28 J in one move).
  - The pose goal leaves the IK branch to the KDL solver; we have no control over the arm's
    configuration.
- **Planning time.** 2.20 ± 0.06 s per choice (median 2.19, max 3.0 s; 140 choices).
  - The cost is a 640 × 480 ray cast at 128 samples per ray, about 70 ms per candidate, on a
    Quadro RTX 4000 (8 GB) with a 3.2 GB peak.
  - It falls from about 2.7 s to 1.5 s over a trial, as fewer candidates remain.
  - Ours takes a few milliseconds per choice on the CPU.

## 4. Results: diseased lettuce

Data: [`results/nbv_live/cropking_nft46_lesion_lettuce_0_4/`](../../results/nbv_live/cropking_nft46_lesion_lettuce_0_4/).

- **Plant and detector.** The world is `cropking_nft46_lesion`, and the target is `lettuce_0_4`,
  the severe plant (6.6 % of its leaf area in lesions) at front site 4. The detector is the
  healthy-versus-diseased YOLO11s.
- **Their target.** Their planner is given the lesion pixels as its target (their FRUIT rule: the
  region of interest is the lesions ± 0.15 m).
- **Lesion recall L(n).** The share of ground-truth lesion-mask samples seen after n views.

### 4.1 Coverage, lesion recall, energy and time

| Policy | Views | R at the end | AUC@15 | R@10 | Lesion recall L at the end | Lesion AUC@15 | L@10 | Energy (J) | Time (s) | Failed moves |
|---|---|---|---|---|---|---|---|---|---|---|
| **ssl_voxel** (theirs) | 15.0 | **0.616 ± 0.014** | **0.485 ± 0.012** | **0.582 ± 0.017** | **0.812 ± 0.019** | **0.657 ± 0.018** | **0.780 ± 0.024** | 26.5 ± 1.0 | 110 ± 8 | 0 |
| semantic (ours) | 12.7 (own stop) | 0.568 ± 0.023 | 0.450 ± 0.027 | 0.539 ± 0.021 | 0.761 ± 0.025 | 0.611 ± 0.032 | 0.734 ± 0.024 | **18.2 ± 1.8** | **52 ± 5** | 0 |
| predefined sweep | 15.0 | 0.529 ± 0.021 | 0.361 ± 0.011 | 0.396 ± 0.011 | 0.721 ± 0.021 | 0.525 ± 0.013 | 0.569 ± 0.013 | 20.3 ± 0.8 | 74 ± 8 | 1 |
| random | 15.0 | 0.569 ± 0.023 | 0.450 ± 0.023 | 0.519 ± 0.028 | 0.755 ± 0.032 | 0.615 ± 0.032 | 0.703 ± 0.038 | 25.8 ± 1.3 | 93 ± 8 | 1 |

Two-sided Mann-Whitney U, `ssl_voxel` against each other policy (n = 10 each):

| Against | R at the end | AUC@15 | R@10 | Energy | Time | L at the end | Lesion AUC@15 | L@10 |
|---|---|---|---|---|---|---|---|---|
| semantic (ours) | 0.011 | 0.064 | 0.009 | < 0.001 | < 0.001 | 0.009 | 0.045 | 0.028 |
| predefined sweep | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 | < 0.001 |
| random | 0.004 | 0.031 | 0.002 | 0.43 | 0.014 | 0.014 | 0.064 | 0.004 |

![Live trials, diseased lettuce: coverage, lesion recall and arm energy per view](figures/nbv_trials_diseased.png)

*Figure 4. Diseased lettuce. Coverage R(n), lesion recall L(n) and cumulative arm energy, mean ±
95 % CI over 10 trials.*

- **Their planner leads on both coverage and lesion recall** from view 7 on. It sees 81 % of the
  lesion area in 15 views, against 76 % for ours, random's 76 % and the sweep's 72 %.
- **Ours keeps pace with it up to view 10** (L@10 0.734 against 0.780). It stops after 12.7 views
  on average, using 31 % less energy and 53 % less time.
- **Its moves cost as on the healthy plant.** Their median move is 0.98 J and 6.6 s, with a 38°
  median step and 12.8 of 15 views on the far shell. Ours is 0.53 J and 2.9 s, with an 18° step.
- **The diagnosis.** Every policy reaches P(diseased) ≥ 0.9 in all 10 trials, after a mean of
  2.1 views (random), 2.2 (ours), 3.5 (sweep) and 3.7 (theirs). On a plant this diseased the
  diagnosis comes almost free. Their planner is the slowest to it, because its gain ignores the
  detector: it fills in voxels, whatever they show.

### 4.2 Where the arm went, and what it saw

![View order on seed 0, diseased lettuce](figures/nbv_paths_diseased.png)

*Figure 5. The views of seed 0 on the diseased plant (circles near shell, squares far shell).*

![Seed 0, diseased, their planner](figures/nbv_views_diseased_ssl_voxel.jpg)

*Figure 5a. Their planner, seed 0. The label adds P(diseased) after each view.*

![Seed 0, diseased, our planner](figures/nbv_views_diseased_semantic.jpg)

*Figure 5b. Our planner, seed 0.*

![Seed 0, diseased, fixed sweep](figures/nbv_views_diseased_predefined.jpg)

*Figure 5c. The fixed sweep, seed 0.*

![Seed 0, diseased, random](figures/nbv_views_diseased_random.jpg)

*Figure 5d. Random order, seed 0.*

### 4.3 Coverage and lesion recall for a given energy

| Policy | R at 10 J | R at 15 J | R at 20 J | L at 10 J | L at 15 J | L at 20 J |
|---|---|---|---|---|---|---|
| ssl_voxel (theirs) | **0.458 ± 0.026** | **0.546 ± 0.020** | **0.587 ± 0.017** | **0.621 ± 0.034** | **0.749 ± 0.030** | **0.788 ± 0.022** |
| semantic (ours) | 0.439 ± 0.039 | 0.540 ± 0.020 | 0.563 ± 0.022 | 0.603 ± 0.057 | 0.734 ± 0.023 | 0.758 ± 0.024 |
| predefined sweep | 0.351 ± 0.015 | 0.407 ± 0.017 | 0.497 ± 0.025 | 0.508 ± 0.022 | 0.582 ± 0.019 | 0.691 ± 0.024 |
| random | 0.425 ± 0.035 | 0.486 ± 0.036 | 0.538 ± 0.025 | 0.592 ± 0.052 | 0.665 ± 0.048 | 0.721 ± 0.034 |

![Coverage and lesion recall against the arm energy budget, diseased lettuce](figures/nbv_energy_diseased.png)

*Figure 6. Diseased lettuce: coverage and lesion recall against the arm-energy budget.*

At each budget theirs is a little ahead (0.01–0.03), well within the 95 % CIs. The sweep and
random trail both planners at every budget.

### 4.4 Their arm control and planning time

150 of 150 moves reached the view through the MoveIt pose goal, with no fallback. Their planner
takes 2.20 ± 0.05 s per choice (median 2.19, max 3.0 s; 140 choices).

## 5. Reading the results

- **Their planner is sound on our arm.** Run unchanged, with their arm control, it beats a
  fixed sweep and random order on the D1, as in their paper. It has the best plant coverage and
  the best lesion recall in 15 views.
- **The robot's cost is what separates it from ours.** Its gain is information only, and it runs
  to the budget. Ours weighs gain against motion and stops itself. For the same arm energy the
  two see the same, so the choice is between the most coverage for any energy (theirs) and nearly
  as much for about half the energy and time (ours). That is the trade the whiteboard's step ④
  asks to measure: Acc_opt against Acc_B, with the energy saved.
- **The far shell matters.** Their planner prefers the far shell (r = 0.32 m), which shows more of
  the plant per view. Our planner's motion cost keeps it on shorter moves. A larger
  plant-envelope term in our gain, or the far shell first, could close the coverage gap at little
  energy cost.
- **Its edge over random is small.** The D1 reaches 33 of 130 candidates, all in front of the
  plant, so any order sees much of the same. This is the assumption their paper does not test:
  that every view is reachable.
- **For the protocol in CLAUDE.md (target-aware against whole-plant NBV):** their planner, with
  their own code, is now the whole-plant baseline (with the lesion ROI on the diseased plant).
  It is not a re-implementation.

## 6. Open items

1. **Trials.** The protocol asks for at least 25 per condition. The runner resumes, so
   `--trials 25` adds only the missing ones (about 2.5 min per run, 3.5 min for `ssl_voxel`).
2. **Their gain with a motion cost.** As an ablation, divide their volumetric gain by our measured
   move cost, and add our stop rule. This would show whether their gain with our cost beats both.
3. **Their learned planner.** Retrain `ssl_semantic_nbv_NOCOLOR` on our candidate set. Its output
   head must match our 33–130 views, and their training needs pytorch3d and their PVCNN CUDA
   operators built for our Python. Our grid export (`data/grid_capture_baseline/ssl_nbv/`) is
   already in their data layout.
4. **Harder plants.** This severe plant is diagnosed by nearly any view. Mild lesions (1.5 %),
   fresh lesion seeds, heavy occlusion and the growth stages are still to run (CLAUDE.md plan,
   steps 1–6).
5. **Pose goal and joint goal.** Their arm control lets MoveIt choose the IK branch. Seeding MoveIt
   with the current joints, or a joint-travel limit, would prevent the rare far swings seen in the
   first campaign.
6. **Report upstream.** The ROI clip in their `update_roi_bbox` lands exactly on the grid edge,
   which can floor to index −1 in `crop_grid` (§2.4). Worth an issue on their repository once we
   have reproduced it in their own set-up.

## 7. Reproduce

```bash
git clone https://github.com/WUR-ABE/SSL-Semantic-NBV ~/files/ext/SSL-Semantic-NBV   # tested at d3062ae
pip install --user pytransform3d
./scripts/runtime/run_semantic_nbv.sh --policies "ssl_voxel semantic predefined random" --trials 10
./scripts/runtime/run_semantic_nbv.sh --world cropking_nft46_lesion --plant lettuce_0_4 \
    --model ~/.cache/go2-yolo/lettuce_lesion_yolo11s.pt \
    --policies "ssl_voxel semantic predefined random" --trials 10
python3 scripts/tools/plant_study/nbv_trials_stats.py     # tables and figures of this document
```

The two campaigns take about 2 and 2.5 hours on the lab PC. `go2-lidar3d` must have no Nav2
session left over from an earlier run; otherwise the sim's start check stops.

| File | What it is |
|---|---|
| [`scripts/tools/plant_study/ssl_nbv_bridge/ssl_voxel_server.py`](../../scripts/tools/plant_study/ssl_nbv_bridge/ssl_voxel_server.py) | Their planner on the host (GPL-3.0) |
| [`scripts/nodes/semantic_nbv_node.py`](../../scripts/nodes/semantic_nbv_node.py) | The arm in the sim: all policies; `ssl_voxel` = their planner and their pose-goal arm control |
| [`scripts/runtime/run_semantic_nbv.sh`](../../scripts/runtime/run_semantic_nbv.sh) | Sim, detector, planner server, every policy × trial, scoring |
| [`scripts/tools/plant_study/nbv_trials_stats.py`](../../scripts/tools/plant_study/nbv_trials_stats.py) | Statistics, `arm_steps.csv`, every figure of this document |
| `results/nbv_live/<world>/` | Per-view and per-run results, statistics (committed); `nbv_live.png` is the runner's own summary plot |
| `log/nbv_live/<world>/runs/` | Raw runs: every wrist image, depth, waypoints (git-ignored); `runs_invalid_roi/` holds the invalid first `ssl_voxel` runs |
