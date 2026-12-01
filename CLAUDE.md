# Project Context: Unitree GO2 + D1 Arm
- **Hardware:** Unitree GO2 with a D1 arm mounted facing the BACK of the dog.
- **Network:** Camera (RealSense) runs on DDS Domain 64. MoveIt runs on DDS Domain 78.
- **Current Objective:** Final semester demo in Gazebo.

## The Pipeline Goal
1. Spawn a CropKing NFT 4-6 hydroponic rack with a realistic lettuce plant.
2. Dog drives to the rack (Nav2) and parks tail-first.
3. Arm lifts to a forward-facing pose.
4. Simulated camera runs YOLO.
5. Arm uses `distance_servo.py` to approach the plant to 0.50m.
6. Capture an image + JSON data.
7. Generate a matplotlib graph showing the arm's distance over time to prove the servo worked.

## Rules for the Agent
- ALWAYS test in Gazebo headless mode (`gz sim -s`) and check `ros2 topic echo` to verify logic, rather than relying on GUI.
- Do not modify real-hardware scripts (like `arm_moveit.sh --real`) unless explicitly asked.
- Save all new Gazebo assets in `gazebo/worlds/`.

## Status (2026-12-04)
- Pipeline goal above: done (`scripts/runtime/run_sim_demo.sh`). In the sim, MoveIt runs on domain 66.
- Arm orbit study: done, 8 phases. Write-up: `docs/plant_inspection/README.md`; data: `results/`;
  videos: `~/files/go2-nav2-wifi/ws/log/orbit_video/` (not in git).
  - Best cell d = 0.40 m, r = 0.25 m. Shells: eq 0°, top +15° (+30° unreachable), under −20°.
    About 7-9 reachable views per plant on the 30° grid.
  - 5 species detectors pass their floors. Tomato is out of the arm's reach.
  - The entropy early stop saves 45-62 % energy with the same detections, but fails the 2 %
    coverage limit.
- PI whiteboard: ① sim world ✅, ② arm control ✅, ③ YOLO + arm control ✅ for plant detection
  (❌ disease), ④ baseline vs optimized 🟡: energy is measured, but accuracy (Acc_B vs Acc_opt)
  is not.

## This week (2026-11-30 to 2026-12-04): what was done
All work is on `main` (pushed; `arm-capture` was merged into `main` and kept only as history).
Thursday's update for PI Xu Tao: the arm image capture in sim, and SSL-Semantic-NBV's data layout.

1. **Repo cleanup (step 1).** The plant-study tools are in `scripts/tools/plant_study/`; the
   duplicate root `run_sim_demo.sh` is removed; `weights/` and `yolo11s.pt` are git-ignored.
   Still to do: the rest of `scripts/tools/` and `docs/simulation/` (the traversability and
   paper folders belong to their authors; confirm before moving them).
2. **Dense grid capture (whiteboard step 2).** `scripts/nodes/grid_capture.py` +
   `scripts/runtime/run_grid_capture.sh`: 60 points, x 0.35/0.40/0.45, y -0.20..0.20, z 0.65..0.95,
   the camera on the plant centroid, the plant 0.80 m from the arm base. Last run: **32 captured,
   26 unreachable, 2 execution failures**. Nothing at z = 0.95 is reachable. Metadata includes the
   camera's world pose and the parked dog. Images are git-ignored (`data/grid_capture_baseline/`).
3. **SSL-Semantic-NBV data bridge (Phase 2 of the plan).** `scripts/tools/plant_study/ssl_nbv_export.py`
   writes the grid in their layout (`ssl_nbv/`): per-view world-frame point clouds (3 mm voxels,
   depth < 1.5 m), camera poses, the 200,000-point ground truth. 0 format problems; points on the
   plant a median 6.0 mm from the ground truth.
4. **MIT `LICENSE` and the reimplementation decision.** `LICENSE` was empty; it now holds the MIT
   text. Their code is GPL-3.0: we reimplement the network from the paper, copy none of it, and
   replace pytorch3d's k-NN with plain PyTorch. Plan: `docs/plant_inspection/PLAN.md`.
5. **Synthetic lesions (whiteboard step 3 prep).** `gazebo/worlds/build_lesion_lettuce.py`: three
   variants (mild 1.5 %, severe 6.6 %, severe_b 4.3 % of leaf area) with brown-centre, yellow-halo
   spots on a random subset of the outer leaves, plus a ground-truth mask. `build_cropking_nft46_world.py
   --lesion` makes `cropking_nft46_lesion` (3 diseased, label 6; 5 healthy, label 1). The control
   world is unchanged (checked byte for byte).
6. **Healthy vs diseased detector.** `scripts/tools/lettuce_dataset.py --classes 1:lettuce_healthy,
   6:lettuce_diseased`: 400 frames (2,046 healthy and 326 diseased boxes). YOLO11s, 30 epochs:
   **mAP50 0.91** on 50 held-out frames (healthy 0.89, diseased 0.93). Caveat: the held-out frames
   show the same 8 plants, so this proves the pipeline, not new-plant generalisation.
   Write-up: `docs/plant_inspection/disease_baseline.md`.
7. **Station reach test (mobile-base direction).** `scripts/tools/plant_study/station_reach_check.py`:
   3-5 parking stations add +59 % to +104 % reachable views for lettuce (neighbours clear); the
   tomato is not rescued. Upper bound only. Write-up: `docs/plant_inspection/mobile_base.md`.
8. **David's plant_inspection world (verified 2026-12-01).** Meshes `plant_1..3` downloaded to
   `gazebo/models/plants` (not in git; `./gazebo/setup_gazebo.sh --plants`). Boot with the
   **default spawn** (do not set `SIM_SPAWN`; the NFT `0 0 0` looks at a blank wall):
   `SIM_WORLD=plant_inspection SIM_MOVEIT=1 SIM_ARM=0 SIM_WRIST_CAMERA=d435i ./gazebo/run_sim.sh up`.
   YOLO11s gives `potted plant` 0.87-0.95 on the pots. Still to decide with David: this world or the NFT rack.

**Open, not done:**
- **Real arm capture:** the D435i is not on the arm's end (USB-C cable). `orbit_scanner.py` still
  has a placeholder. Fallback for the demo: real arm moves with the sim camera, stated plainly.
- **Point-LIO accelerometer A/B test (real Go2, about 30 min, not run):** `docs/hardware/pointlio_accel_test.md`.
  Scripted: `scripts/tools/pointlio_accel_ab.sh on|restore|check`. Start with `--no-explore --no-ai`.
- **SSL-Semantic-NBV training and the dynamic NBV planner:** waiting for the Thursday decision.
- **Close-out:** demo runbook with a fallback video, report or paper sections, slides.
- **Other branches:** `wifi-3d-nav` (one robot clock-offset commit) and Yassine's
  `protected/ysalimi-VLM-traversability` (10 commits) are not in `main` and conflict with it.
- **Uncommitted edits by another session** in the working tree (not ours): `docs/hardware/z_drift.md`,
  `scripts/runtime/wifi_3d_nav.sh`, `scripts/tools/mapping_stop_timeouts.py`,
  `scripts/tools/sport_bridge_features.py`. Check with their author before committing.

## Plan: lettuce disease + growth stages (disease step started 2026-12-01; growth stages not built)
Goal (whiteboard ④): diagnose lettuce disease from the wrist camera with Acc_opt ≈ Acc_B, using
fewer views and less arm energy than a dense baseline. One checkpoint commit and one gate per step.

1. **Growth-stage lettuce models.** A procedural generator, not a scaled mesh. Stages S1 sprout
   (2-3 cm), S2 seedling (6-8 cm), S3 rosette (12-18 cm), S4 head forming (20-25 cm), S5 mature
   (25-30 cm, matched to the current model). Each gets its own collision shape. Check them against
   photos of our lettuce.
2. **Disease textures with ground-truth lesion masks**, at healthy / mild (~5 %) / severe (~20 %):
   - downy mildew (yellow on top, grey underneath), S2-S5;
   - bacterial leaf spot, S2-S5;
   - tipburn, S4-S5;
   - optionally damping-off, S1.
3. **Stage-scaled orbit grid** (`orbit_waypoints.py --grid`): the orbit centre follows the canopy,
   r ≥ 0.20 m (the D435i's minimum depth), 10° azimuth steps, elevations −20..+15°, about 60
   poses. Expect top-down views only for S1-S2 (the channel lip blocks eq and under).
4. **Fast dataset capture:** the camera is placed by Gazebo set-pose, no arm motion (as in
   `lettuce_dataset.py`), across all stages × conditions, for detector training.
5. **Disease YOLO** (lesion classes + healthy leaf), fine-tuned from the lettuce weights and
   evaluated on held-out *plants*. Plus a stage classifier, and canopy size from depth. A per-plant
   diagnosis combines the views, without counting a lesion twice.
6. **Arm trials** (effort control, energy measured), following the benchmark protocol below, on a core set: S2/S3/S5 × healthy / downy
   mildew / leaf spot × 3 plants. Baseline = all about 60 views. Optimized = stage-aware shell order,
   stopping when the diagnosis entropy is low AND the next view is expected to find few new lesions.
   Rerun on fresh plants (new lesion seeds), comparing against all five baselines of the protocol.
7. **Compare:**
   - diagnosis accuracy, lesion recall, severity error, false alarms on healthy plants;
   - stage accuracy and canopy size error;
   - views, time, energy (relative).

   Report R(n), lesion recall(n), accuracy(n) and energy(n) curves, plus AUC@VR (view budget 15).
   Statistics: Wilson, Mann-Whitney U, Fisher, and non-inferiority. Gate: Acc_opt ≥ Acc_B − 2 pts,
   ≤ 5 % lesion-recall loss, ≥ 30 % energy saving, and the target-aware method has the highest
   lesion AUC@VR. Docs go in `docs/plant_inspection/` (the disease baseline is `disease_baseline.md`).

Estimate: about 4-5 days, mostly unattended sim time.

Open questions for the PI (ask before step 1):
- which diseases;
- what "Acc" means: diagnosis, lesion recall, or distance prediction;
- the lettuce cultivar;
- whether sprouts grow on the NFT or in a nursery tray;
- how many stages;
- whether growth estimation is a goal in itself.

## Benchmark protocol (adopted from SSL-Semantic-NBV, Ci et al., IROS 2026)
Reference: "SSL-Semantic-NBV: A Self-Supervised Learning-Based NBV for Target-Aware 3D
Reconstruction in Agricultural Robotics" (Wageningen; code: github.com/WUR-ABE/SSL-Semantic-NBV).
The disease study's arm benchmark follows their protocol, plus what they leave out (energy,
reachability, a legged base):

- **Metrics as curves over the number of views, not single numbers.**
  - Coverage ratio R(n) = |seen ∩ ground truth| / |ground truth| after n views, for the whole
    plant and for the target (lesions), separately.
  - Lesion recall(n) and diagnosis accuracy(n).
  - **AUC@VR**: the area under R(n) up to a fixed view budget (15). It is the headline efficiency
    number.
  - Draw an **upper bound** line: R from fusing all candidate views (our dense baseline).
- **Our additions:** energy(n), time(n) including arm motion, and the share of candidate views
  that are reachable. The paper assumes every view is reachable and ignores energy; for a D1 on a
  Go2 that is the contribution.
- **Baselines (all on the same candidate set and budget):**
  1. Random next view.
  2. Pre-defined: the fixed grid in randomized order.
  3. Whole-plant NBV: coverage gain only, not target-aware.
  4. Target-aware NBV: lesion-weighted gain, the method.
  5. Our earlier entropy early stop.
- **Target-aware information gain** for a candidate view:
  g = w1·log|new lesion points| + w2·log|new plant points|, with w1 = 1 and w2 = 0.1. The second
  term keeps it exploring when no lesion is visible yet.
  - A point is "new" when its nearest accumulated point is more than σ away.
  - This replaces E6's plain coverage gain.
- **Reconstruct from depth, not only mesh visibility.**
  - Fuse wrist RGB-D into an accumulated point cloud (voxel grid, σ = 3 mm), labelled per point
    (plant / lesion type).
  - Ground truth: uniform samples on the plant mesh. Lesion labels come from the texture masks.
  - The same code then runs on the real robot. There, use SAM3 or the YOLO masks for labels and
    COLMAP for the ground truth.
- **Randomized, repeated trials.**
  - Each trial: a random starting view, and the plant randomly yawed (0-360°) and shifted (a few
    cm within the net cup).
  - At least 25 repetitions per condition. Report mean ± 95 % CI per view count, and a t-test or
    Mann-Whitney between methods at each n.
- **Occlusion as a factor.** Normal vs heavy-occlusion plant sets (wider leaves, tighter leaf
  angles, crowded neighbours on the channel), as the paper does.
- **Plants from measured traits.** Generate the growth-stage lettuce from measured traits (leaf
  count, length, width, inclination, phyllotaxis per week) with added variation. This is a
  functional-structural model like their GroIMP tomato. Measure 10 of our real lettuces weekly if
  possible.
- **Train / test split by plant** (7 / 3 per set). Report the planner's inference time per
  iteration separately from robot motion time.
- **Ablations** for any learned part: drop the lesion term, the exploration term, and the stage
  prior, one at a time.
- **Optional:** run their released SSL-Semantic-NBV as a learned baseline on our lettuce.

## Direction: mobile-base next-best view (adopted 2026-12-01)
The Ci et al. paper uses a fixed arm; our Go2 can reposition. First test done
(`docs/plant_inspection/mobile_base.md`, `scripts/tools/plant_study/station_reach_check.py`, reach only):
parking at 3-5 stations along the rack gives +59 % to +104 % reachable views for lettuce
(neighbours clear, d = 0.40 m); turning in place adds nothing over parking parallel; tomato is
not rescued (no level or top views: a vertical limit). Upper bound only: no collisions, no line of
sight, views are not information. Next: (1) collision-checked version in the sim (dog set-pose per
station, `check_state_validity`); (2) mesh coverage from stations vs static; (3) greedy NBV over
(station, arm pose) candidates, gain/cost, against random, pre-defined and static-base baselines.
Localization drift across base moves (Point-LIO test) is the main risk.

## Lessons from the orbit study
- Never edit a bash script while it is running: bash reads it by byte offset, and an edit broke a
  sweep. Copy the script first, or wait until it finishes.
- Background "wait until done" loops must not match their own command line (`pgrep -f`). Wait on
  a marker line in a log file instead.
- `desktop_capture.py record` stops ffmpeg with SIGINT; ffmpeg ignores its `q` key in background
  jobs. Raise the sim windows before recording, or the capture shows whatever is on top.
- One sim world per species: `run_orbit_sweep.sh` restarts the stack between worlds and stops a
  left-over `wifi_nav.sh --sim` session.
- Never commit `weights/*.pt` or MP4s. Gzip per-frame CSVs (`*_frames.csv.gz`): the 500 KB
  pre-commit limit. Run `pre-commit` before committing.
- Plant models live in `gazebo/models/<name>_plant/` (`gazebo/.gitignore` allows `*_plant/`);
  worlds in `gazebo/worlds/`.
