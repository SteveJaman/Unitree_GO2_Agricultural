# Arm-Mounted RGB-D Plant Imaging from a Legged Robot: A Simulation Study on a Hydroponic NFT Rack

[← README](../../README.md) · [Docs index](../README.md) · [Plant inspection folder](../plant_inspection/README.md) ·
[Plan](../plant_inspection/PLAN.md) · [Grid dataset](../../data/grid_capture_baseline/README.md)

*Unitree_GO2_Agricultural project — simulation report, 2026-12-01. All numbers in this report are
computed from the committed data in [`results/`](../../results/) and
[`data/grid_capture_baseline/`](../../data/grid_capture_baseline/); every table names its source.*

---

## Abstract

We study how well a Unitree Go2 quadruped carrying a Unitree D1-550 arm with an Intel RealSense
D435i on its claw can image plants on a CropKing NFT 4-6 hydroponic rack, in a Gazebo simulation of
our laboratory with an effort-controlled arm under gravity. Parking tail-first at the rack, the arm
reaches all three viewing elevations around a lettuce in **9 of 16** stand-off and orbit-radius
combinations once the upper elevation is lowered to +15°; none reach +30°. The binding limit is the
wrist's dexterity, not radial reach: a planar reach model over-predicts the reachable azimuth by
55–138°. From the best parking position, orbits see **49 %** of a lettuce's robot-facing surface and
**78–79 %** of basil, spinach and strawberry, with the plant detected in every frame (665/665);
a tomato is out of reach. A detection-confidence early-stopping rule saves **45–62 %** of the arm's
energy index but loses **20–32 %** of the coverage. We then release a dense 60-point grid baseline
(**32 views** captured, camera positions within **4.7 mm** of the commanded grid) exported in the
data layout of the SSL-Semantic-NBV planner of Ci et al., whose point clouds agree with the plant's
mesh to a median **6.0 mm**. A synthetic leaf-spot disease model on a random subset of lettuce
leaves supports a healthy-versus-diseased detector with **mAP50 0.91**. Finally, a reach analysis
shows that letting the dog repark at 3–5 stations along the rack adds **59–104 %** reachable views.
Last, we replace the fixed sweep with a **semantic next-best-view planner** that steers the arm
from YOLO detections and depth. On the live simulated arm it covers a healthy lettuce better than
the fixed sweep (0.566 vs 0.538) with **37 % less arm energy**, stopping by itself after about 10
views. On a diseased lettuce it sees **27 % more lesion area** by the tenth view. Offline replays
on all five species' grids (25 trials each) confirm the coverage gain over a fixed order in four
of five species.

---

## 1. Introduction

Plant phenotyping and disease scouting need close, multi-view images of individual plants.
Fixed-base arms in greenhouses can do this, but they cannot move between racks. A quadruped can, and
a small arm on its back adds the viewpoints a body-mounted camera cannot reach: under the canopy,
level with the leaves, and around the sides of a plant.

The question this report answers is narrower and practical: **with the hardware we have — a Go2, a
D1-550 arm and a D435i on the claw — which views of a plant on our NFT rack can the arm actually
reach and execute, how much of the plant do they show, and what does that mean for an efficient,
target-aware view planner?**

**Contributions.**

1. A **reach and execution map** of a 6-DoF hobby-grade arm on a quadruped around a rack-mounted
   plant, separating kinematic reachability, collision-free reachability and execution under an
   effort-controlled arm (§5.1–5.2).
2. **Per-shell coverage and unique-detection measurements** for five crop species, and an honest
   negative result for a detection-confidence stopping rule (§5.3–5.4).
3. A **dense grid baseline dataset** in the SSL-Semantic-NBV layout, validated against the plant's
   ground-truth geometry (§5.5–5.6).
4. A **synthetic disease baseline** (leaf-spot lesions with ground-truth masks, a two-class
   detector) and a **mobile-base reach analysis** that sets up the next step: next-best-view
   planning over base and arm poses (§5.7–5.8).
5. A **semantic next-best-view arm controller**, with energy measured on the live simulated arm
   against fixed, random and cost-free baselines, including the lesion recall of a diseased plant
   (§4.10, §5.9).

---

## 2. Related work

**Next-best-view (NBV) planning in agriculture.** NBV planners choose camera poses that maximise
information gain about a plant. Ray-casting planners on voxel maps are accurate but slow; learned
planners predict the information gain of candidate views from the current reconstruction. Burusa
et al. proposed semantics-aware and attention-driven NBV for plant parts, and Ci et al. a
self-supervised NBV (SSL-NBV).

**SSL-Semantic-NBV.** Ci et al. (IROS 2026) extend SSL-NBV to *target-aware* reconstruction of
specific plant parts (fruits, nodes) on tomato, with a new information-gain metric for sparse
targets, a view-trajectory network, and training by robotic self-supervision. They evaluate the
reconstruction ratio after *n* views and its area under the curve (AUC@VR) against random,
pre-defined, SSL-NBV and voxel-NBV baselines, in simulation and on a fixed ABB arm. Their candidate
views are a planar grid in front of the plant, all assumed reachable; they note that no method
exceeded a reconstruction ratio of 0.9 because those views could not see the plant's backside.

**What this report adds.** Our arm sits on a legged base, so reachability, execution failures and
arm energy are first-class quantities rather than assumptions, and the base can move to widen the
set of views. We adopt their data layout and evaluation protocol so that results can be compared
(see [PLAN.md](../plant_inspection/PLAN.md)); we reimplement rather than reuse their code, which is
GPL-3.0, to keep this repository MIT-licensed.

---

## 3. System

![The NFT 4-6 rack in Gazebo](../plant_inspection/figures/world_rack.jpg)

| Component | Simulation model |
|---|---|
| Base | Unitree Go2; parks tail-first at the rack (the arm is mounted facing the dog's rear) |
| Arm | Unitree D1-550, 6 DoF, 0.605 m reach; **effort-controlled under gravity** (PID gains, damping, friction), so it sags and lags like the real arm |
| Camera | Intel RealSense D435i on a bracket at the claw tip: 640 × 480 RGB-D, 69° horizontal field of view, 15 Hz, the real driver's topics |
| Planning | MoveIt 2 (RRTConnect), collision-checked IK (damped least squares, KDL fallback), planning scene with the rack and plants |
| World | Our lab's CropKing NFT 4-6 rack (six 4 ft channels, 8 in site pitch, 31 in to the channel tops), built from photographs |
| Plants | A generated butterhead lettuce (22 leaves, centroid 0.844 m above the floor) and geometric stand-ins for basil, spinach, tomato and strawberry |
| Detection | YOLO11s fine-tuned per species on Gazebo frames, on the host GPU |
| Stack | Gazebo Harmonic, ROS 2 Humble; MoveIt on DDS domain 66, the camera on domain 64 |

Health check before every experiment: colour 15.0 Hz, depth 15.0 Hz, tracker 15 colour+depth pairs
per second ([`sim_health.md`](../plant_inspection/sim_health.md)).

---

## 4. Methods

### 4.1 Views

The plant centroid is **P** = (d, 0, h_p) in the arm-base frame, with *d* the stand-off of the parked
arm base from the plant. A camera at azimuth θ and elevation φ on a sphere of radius *r* sits at

  **C**(θ, φ) = **P** + r (−cos φ cos θ, cos φ sin θ, sin φ),

looking at **P** with its up-axis as near vertical as possible. Views are grouped into three
**shells**: *under* (φ = −20°), *equatorial* (φ = 0°, θ ∈ [−90°, 90°]) and *top* (φ = +15°;
+30° was unreachable everywhere), on a 30° azimuth grid (17 waypoints).

The **dense grid** (§4.7) instead places the camera on a regular 3 × 5 × 4 lattice of positions in
the arm-base frame — x ∈ {0.35, 0.40, 0.45} m, y ∈ {−0.20, …, 0.20} m, z ∈ {0.65, …, 0.95} m — all
looking at the plant centroid, with the plant 0.80 m from the arm base.

### 4.2 Reachability and execution

Each view is tested in three stages, and its outcome is recorded:

1. **Kinematic**: an IK solution within the joint limits (position < 1 mm, orientation
   < 0.02 rad; roll about the optical axis 0°, or ±30° as a fallback).
2. **Collision-free**: the solution passes MoveIt's state-validity check against the dog, the rack
   and the plants.
3. **Executed**: RRTConnect plans to the joint goal and the effort-controlled arm completes the
   trajectory and settles (joint speed < 0.01 rad/s for 200 ms).

An early version of our IK used the common cross-product orientation error, which vanishes for
180° rotations and returned cameras facing away from the plant; the axis-angle error used here does
not.

### 4.3 Coverage

3,000 points are sampled area-weighted on the plant mesh, placed at the plant's pose. A point is
*seen* in a frame when it projects into the image in front of the camera, the rendered depth at its
pixel is within 1.5 cm of its own depth (not occluded), the plant spans ≥ 30 px, and the frame is
sharp (variance of the Laplacian ≥ 15). **Coverage** is the fraction of the robot-facing half of
the plant seen by a set of frames.

### 4.4 Unique detections

A frame's *detection region* is the set of its seen points inside its YOLO box for the plant. A frame
of shell *s* is a **unique detection** when at least 20 points (and ≥ 20 %) of its region were not in
the detection region of any frame of the other shells: it shows a part of the plant no other shell
detected.

### 4.5 Energy

E = Σᵢ ∫ |τᵢ ωᵢ| dt + Σᵢ |τ_gravity,i| · t_hold, from the simulated joint torques and velocities
(the second term over a 1 s hold before capture). It is a **relative index** for comparing policies
in simulation, not battery energy; one calibration per term on the real arm would convert it.

### 4.6 Stopping policies

*Early stop*: per shell, fuse the detector's confidence over frames on the log-odds and stop the
shell when the binary entropy stays below 0.3 bit for 3 frames. *Three-stop*: one view per shell
(θ = 0). Both are evaluated by replaying recorded full orbits, against the full sweep.

### 4.7 Dense grid capture and SSL-Semantic-NBV export

At every reachable grid point the arm settles and the camera saves an 8-bit RGB image and a 16-bit
depth image (millimetres), with the measured joints and the camera's pose in the world frame
([`grid_capture.py`](../../scripts/nodes/grid_capture.py)). The exporter
([`ssl_nbv_export.py`](../../scripts/tools/plant_study/ssl_nbv_export.py)) writes them in the layout
SSL-Semantic-NBV reads: per view, the depth back-projected to world-frame *xyz* with *rgb* in [0, 1],
cut at 1.5 m and averaged into 3 mm voxels; the camera pose; the plant mesh and a 200,000-point
ground-truth cloud sampled on it. The 3-D grid maps onto their 2-D candidate grid as
row = z-index × 3 + x-index, column = y-index. Unreached views are written as one zero point, as
their code does for an empty view.

### 4.8 Synthetic lesions and the two-class detector

Each generated lettuce leaf is a separate block of the mesh. A lesion variant
([`build_lesion_lettuce.py`](../../gazebo/worlds/build_lesion_lettuce.py)) chooses a seeded random
subset of the 16 outer leaves and assigns them a second material: the leaf texture with painted leaf
spots (a dark brown necrotic centre inside a yellow chlorotic halo about twice as wide). A
ground-truth mask records every lesion. A rack world holds 3 diseased lettuces (Gazebo label 6) and
5 healthy ones (label 1).

The dataset generator renders frames around the rack and takes Gazebo's 2-D boxes. A diseased
plant is labelled *diseased* in a frame only when at least 30 lesion-coloured pixels lie in its box
(a colour test that never fires on the healthy lettuce or the rack); otherwise it looks, and is
labelled, healthy. Boxes of plants mostly outside the frame (touching three image edges, or under
15 % leaf or lesion pixels) are dropped.

### 4.9 Mobile-base stations

The reach test of §4.2 (stage 1, plus a clearance check against the neighbouring plants on the
channel) is repeated with the dog parked at 9 stations: lateral offsets of 0, ±0.2 and ±0.4 m along
the rack, facing the aisle or turned towards the plant. Views are expressed in the world frame so the
same (θ, φ) is the same view of the plant from every station.

### 4.10 Semantic next-best-view arm control

The orbit and the grid visit a fixed list of camera poses. The next-best-view (NBV) planner
([`semantic_nbv.py`](../../scripts/nodes/semantic_nbv.py)) instead chooses each next arm pose from
what the camera has seen so far, trading the view it expects to gain against the arm motion it
costs. It is target-aware in the sense of the SSL-Semantic-NBV protocol, but it uses an explicit
geometric model of the plant, not a learned network:

- **Plant model.** An ellipsoid envelope around the plant, sampled at 2,000 fixed directions. It
  starts as a 0.12 m sphere at a guess of the plant's centre (the world file's centre ± 3 cm, so
  the planner has to find the plant). After every view it is refitted to the plant points seen so
  far:
  - The points come from the depth pixels inside YOLO's box of the target plant. Only
    plant-coloured pixels count (leaf green, fruit red or lesion), within 3 cm of the envelope; the
    rack, the channel and the neighbours are left out.
  - The camera sees only the plant's near side. Along the viewing direction, the centre is
    therefore placed one lateral half-width behind the near surface, not in the middle of the
    points seen.
- **Seen and hidden.** A sample is *seen* in a view when it projects into the image, faces the
  camera (< 80°) and the measured depth there is not more than 4 cm in front of it. A sample with
  something closer in front is *hidden*, and the direction it was hidden from is remembered. Each
  view that sees a sample halves what that sample still offers (0.5^k after k views): a lettuce's
  own leaves hide parts of it, so a second and third angle still add.
- **Semantics.** Pixels inside a box of a diseased class that have the lesion colour are stored as
  lesion points. The samples within 4 cm of a lesion are *lesion-near*. A real robot would use a
  lesion segmentation model or SAM masks for this step.
- **Choice.** For every reachable candidate camera pose, the planner predicts how much it would
  add, *n*: the sum of 0.5^k over the samples it would see, minus those hidden before from within
  20° of its direction. It scores the candidate with
  *g* = 1 · log(1 + *n*_lesion-near) + 0.1 · log(1 + *n*) (the protocol's target-aware gain) and
  picks the best utility *g* · exp(−λ·*c*). The cost *c* = Σ*ᵢ* *wᵢ* |Δ*qᵢ*| is weighted joint travel
  (*w* = 1, 1.5, 1.5, 0.8, 0.5, 0.3 from the base to the wrist), standing in for energy.
  λ = 0.06 was chosen in an offline sweep (0.03–0.25) on the lettuce, basil and spinach grids. The
  cost is a discount, not a subtraction, so the trade-off does not depend on the size of the gain
  (§5.9 shows why this matters).
- **Stop.** The planner stops when the best candidate would add less than 2 % of the envelope and
  less than 2 % of the lesion-near samples, or at the budget of 15 views.

**Live arm control** ([`semantic_nbv_node.py`](../../scripts/nodes/semantic_nbv_node.py),
[`run_semantic_nbv.sh`](../../scripts/runtime/run_semantic_nbv.sh)):

- The dog parks at d = 0.40 m, the best cell of §5.1.
- **Candidates.** 130 camera poses on spheres of r = 0.25 and 0.32 m around the guessed centre:
  elevations −20, −10, 0, +10 and +15°, azimuths −90° to +90° in 15° steps. Each is checked once
  for IK and collisions without moving, with the orbit's IK and MoveIt's state validity. All
  policies use the same reachable set and budget.
- **Each view.**
  1. The policy picks a candidate.
  2. For the planner, the camera is **re-aimed at the planner's current centre estimate** from YOLO
     and depth, and the IK is solved again: the arm follows what the camera sees.
  3. RRTConnect plans the move and the arm executes it, then settles.
  4. The camera takes one RGB-D frame. YOLO runs on the host: the sim container has no ultralytics,
     so [`nbv_detector.py`](../../scripts/tools/plant_study/nbv_detector.py) copies the frame out
     and the boxes back in.
  5. The planner adds the frame to its plant model.
- **Energy** is measured as in §4.5: ∫Σ|τ·ω| d*t* over the move and the settling, plus the hold.
- **Policies** compared:
  - *semantic*: the planner;
  - *nocost*: the planner with λ = 0;
  - *predefined*: the fixed sweep over the candidates, by elevation, then azimuth left to right;
    this is our orbit and grid approach;
  - *random*: a random order.
- **Coverage** is scored with `coverage_eval.py` (§4.3), unchanged.

**Offline replay** ([`nbv_replay.py`](../../scripts/tools/plant_study/nbv_replay.py)) runs the same
planner on the recorded grid views of §5.5, one species at a time, with no arm motion: the candidates
are the captured views, each with its real image, depth and joints. Each policy runs 25 trials from
a random start view, with a random ±3 cm error in the centre guess. The upper bound is the union of
all views.

---

## 5. Results

### 5.1 Reach frontier

![Reach frontier](../plant_inspection/figures/F1_reach_frontier.png)

Collision-free azimuth limits for the equatorial / top / under shells (source:
[`results/orbit_frontier/frontier.md`](../../results/orbit_frontier/frontier.md)):

| d (m) | r = 0.25 m | r = 0.30 m | r = 0.35 m | r = 0.40 m |
|---|---|---|---|---|
| 0.35 | ±46 / ±18 / ±30 † | ±41 / ±10 / ±22 † | ±34 / – / ±8 † | ±27 / – / – † |
| 0.40 | **±44 / ±9 / ±28** | ±40 / ±13 / ±23 | ±36 / ±2 / ±16 | ±31 / – / – |
| 0.45 | ±41 / ±15 / ±25 | ±39 / ±6 / ±22 | ±36 / ±9 / ±18 | ±32 / – / ±13 |
| 0.50 | ±38 / ±24 / ±30 | ±37 / ±14 / ±20 | ±35 / ±4 / ±17 | skipped (R > 0.625 m) |

† The parked dog's rear legs would hit the rack's reservoir at d = 0.35 m.

- **9 of 16 cells reach all three shells** (top at +15°); none reach +30°.
- The equatorial arc reaches **±31–46°**, far from the ±90° planned.
- The planar reach model R(θ) = √((d − r cos θ)² + (r sin θ)²) ≤ 0.605 m over-predicts the
  observed limit by **55–138°** in every cell: the binding constraint is turning the camera onto
  a plant 0.36 m above the shoulder while keeping it level, not radial reach.

### 5.2 Executed orbits

24 orbits of the lettuce (9 cells × 1, plus 3 repeats of the best 5 cells; source:
[`results/orbit_trials_runs.csv`](../../results/orbit_trials_runs.csv),
[`results/orbit_stats.md`](../../results/orbit_stats.md)):

| (d, r) m | Runs | Coverage (mean) | Waypoints executed / feasible |
|---|---|---|---|
| **(0.40, 0.25)** | 4 | **0.519** | 20/20 (Wilson 95 % CI [84, 100] %) |
| (0.40, 0.30) | 4 | 0.517 | 20/20 |
| (0.45, 0.25) | 4 | 0.484 | 20/20 |
| (0.50, 0.25) | 4 | 0.520 | 24/28 — top view never executes |
| (0.50, 0.30) | 4 | 0.364 | 12/20 (60 %, CI [39, 78] %) |

**Execution is stricter than kinematics.** At (0.50, 0.25), the cell with the widest kinematic
frontier, the effort-controlled arm times out on the move to the top view in every run.
(0.40, 0.25) executes every feasible waypoint and is used for the species study.

### 5.3 Species

Detectors (held-out frames; source: [`results/species_map.csv`](../../results/species_map.csv)):

| Species | mAP50 | mAP50-95 | Floor (mAP50-95) |
|---|---|---|---|
| lettuce (control) | 0.988 | 0.815 | 0.80 |
| basil | 0.993 | 0.898 | 0.75 |
| spinach | 0.980 | 0.869 | 0.70 |
| tomato | 0.952 | 0.766 | 0.70 |
| strawberry | 0.981 | 0.859 | 0.65 |

Coverage, mean ± sd over 5 plants at (0.40, 0.25) (source:
[`results/species/`](../../results/species/)):

| Species | All shells | Equatorial | Top | Under | Unique detections / frames (eq · top · under) |
|---|---|---|---|---|---|
| lettuce | 0.487 ± 0.032 | 0.304 ± 0.055 | 0.233 ± 0.064 | 0.201 ± 0.063 | 51/75 · 20/25 · 35/35 |
| basil | 0.785 ± 0.028 | 0.450 ± 0.095 | not reached | 0.705 ± 0.023 | 44/65 · – · 95/105 |
| spinach | 0.785 ± 0.047 | 0.485 ± 0.039 | 0.182 ± 0.035 | 0.676 ± 0.092 | 16/75 · 14/25 · 70/75 |
| tomato | 0 | 0 | 0 | 0 | not reachable |
| strawberry | 0.782 ± 0.042 | 0.435 ± 0.045 | 0.230 ± 0.047 | 0.708 ± 0.053 | 11/75 · 8/25 · 65/85 |

![Coverage and unique detections per species and shell](../plant_inspection/figures/F3_species_shell.png)

- Every executed frame detected its plant (665/665).
- **The under shell is the most valuable** on every reachable species: the most unique detections,
  and the highest coverage on the low, spreading plants.
- **The tomato is out of reach**: its centroid is 0.61 m above the shoulder.

### 5.4 Stopping policies

Per orbit, replayed against the full sweep (source: [`results/policy/`](../../results/policy/)):

| Species | Early stop: energy saved | Early stop: coverage lost | Three-stop: saved / lost | Same detection set |
|---|---|---|---|---|
| lettuce | 44.9 % | 20.3 % | 46.6 % / 21.7 % | 5/5 |
| basil | 61.8 % | 31.5 % | 68.3 % / 46.8 % | 5/5 |
| spinach | 49.1 % | 24.5 % | 62.7 % / 32.2 % | 5/5 |
| strawberry | 51.9 % | 28.3 % | 65.7 % / 33.1 % | 5/5 |

![Energy against number of stops](../plant_inspection/figures/F4_energy_pareto.png)

The energy saving is significant (Mann–Whitney U, p = 0.008 for every species, n = 5 per group),
and no detection is lost, but **the coverage loss is 10–16 times the 2 % target**: the detector is
confident within the first view, so each shell stops before its other azimuths. A stopping rule
must reason about *unseen surface*, not detection certainty — the motivation for a target-aware
information gain.

### 5.5 Dense grid baseline

Status of the 60 grid points (source:
[`data/grid_capture_baseline/metadata.csv`](../../data/grid_capture_baseline/metadata.csv)):

```text
z = 0.65    z = 0.75    z = 0.85    z = 0.95       C captured, . unreachable,
. . . . .   C C C C C   C C C C E   . . . . .      E execution failure
. C . C .   C C C C C   . C C C E   . . . . .      rows: x = 0.35, 0.40, 0.45 m
C C C C C   C C C C C   . C C C .   . . . . .      columns: y = -0.20 ... +0.20 m
```

- **32 captured, 26 unreachable, 2 execution failures** (after up to three attempts).
- Achieved camera positions are within **4.7 mm** of the commanded grid on average (9.5 mm worst);
  the camera is 0.34–0.49 m from the plant centroid, above a real D435i's ~0.28 m minimum range.
- **No point at z = 0.95 m is reachable**: the wrist cannot look down on the plant from above. This
  matches §5.1 and is the arm's main viewpoint gap.

![Centre, far-left and highest-reachable views with depth](../plant_inspection/figures/grid_capture_samples.jpg)

**All views.** Figure 5.5 shows every image of the grid, laid out like the map above: one block per
height (highest first), one row per x and one column per y. Grey tiles have no image, and each
shows why. Under each image are the camera's measured orientation and its distance to the plant
centroid.

![Every grid point: the 32 captured RGB images with their camera orientation; grey tiles are unreachable or failed points](../plant_inspection/figures/grid_capture_all_views.jpg)

*Figure 5.5. The dense grid, all 60 points (source:
[`grid_contact_sheet.py`](../../scripts/tools/plant_study/grid_contact_sheet.py)).*

The orientations come from the camera's measured pose (`cam_world_q*` in `metadata.csv`), turned
into the arm-base frame (x towards the plant, y to the left, z up):

- **yaw**: the heading of the optical axis about z. 0° looks straight along x; positive turns left.
- **tilt**: the optical axis's elevation. Positive looks up.
- **roll**: the rotation about the optical axis. It is 0° unless roll 0 had no IK solution; then
  ±30° was used (two views at z = 0.65).
- **aim error**: the angle between the optical axis and the line from the camera to the plant
  centroid (Gazebo ground truth).

The camera points at the plant within **1.4° on average (2.9° at worst)**. Yaw follows y: about
±15° at y = ±0.10 m and ±25–32° at ±0.20 m. Tilt follows z: about +26–29° at z = 0.65 m, +10–15°
at 0.75 m and level (−2° to 0°) at 0.85 m. No reachable view tilts down onto the plant, the gap
already noted above.

Table 5.5. Every captured view, sorted by z, then x, then y. The quaternion is camera_link in the
Gazebo world frame (x out of the lens).

<!-- grid-views-table -->
| # | Image | x | y | z (m) | yaw (°) | tilt (°) | roll (°) | aim error (°) | distance (m) | quaternion world (qx, qy, qz, qw) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `img_x0.40_y-0.10_z0.65` | 0.40 | -0.10 | 0.65 | +15.1 | +25.2 | -30.0 | 0.7 | 0.449 | -0.223, -0.242, 0.066, 0.942 |
| 2 | `img_x0.40_y0.10_z0.65` | 0.40 | +0.10 | 0.65 | -14.5 | +25.7 | +29.6 | 0.9 | 0.446 | 0.220, -0.245, -0.063, 0.942 |
| 3 | `img_x0.45_y-0.20_z0.65` | 0.45 | -0.20 | 0.65 | +30.6 | +25.3 | +0.7 | 1.6 | 0.443 | 0.064, -0.210, 0.259, 0.941 |
| 4 | `img_x0.45_y-0.10_z0.65` | 0.45 | -0.10 | 0.65 | +16.8 | +28.6 | +0.0 | 0.4 | 0.405 | 0.036, -0.244, 0.142, 0.959 |
| 5 | `img_x0.45_y0.00_z0.65` | 0.45 | +0.00 | 0.65 | -0.3 | +29.1 | +0.5 | 1.6 | 0.392 | 0.004, -0.252, -0.001, 0.968 |
| 6 | `img_x0.45_y0.10_z0.65` | 0.45 | +0.10 | 0.65 | -16.1 | +28.6 | +0.9 | 0.5 | 0.403 | -0.027, -0.246, -0.134, 0.960 |
| 7 | `img_x0.45_y0.20_z0.65` | 0.45 | +0.20 | 0.65 | -30.7 | +26.4 | +1.6 | 1.0 | 0.439 | -0.048, -0.224, -0.255, 0.940 |
| 8 | `img_x0.35_y-0.20_z0.75` | 0.35 | -0.20 | 0.75 | +25.6 | +9.9 | +0.4 | 2.2 | 0.491 | 0.022, -0.083, 0.220, 0.972 |
| 9 | `img_x0.35_y-0.10_z0.75` | 0.35 | -0.10 | 0.75 | +14.3 | +11.9 | -0.5 | 1.6 | 0.463 | 0.009, -0.103, 0.122, 0.987 |
| 10 | `img_x0.35_y0.00_z0.75` | 0.35 | +0.00 | 0.75 | +1.6 | +12.3 | -0.8 | 1.8 | 0.452 | -0.006, -0.107, 0.012, 0.994 |
| 11 | `img_x0.35_y0.10_z0.75` | 0.35 | +0.10 | 0.75 | -11.0 | +11.8 | -0.3 | 2.0 | 0.461 | -0.012, -0.102, -0.097, 0.990 |
| 12 | `img_x0.35_y0.20_z0.75` | 0.35 | +0.20 | 0.75 | -24.4 | +10.8 | +0.7 | 0.9 | 0.488 | -0.014, -0.093, -0.211, 0.973 |
| 13 | `img_x0.40_y-0.20_z0.75` | 0.40 | -0.20 | 0.75 | +26.9 | +12.2 | -0.2 | 0.9 | 0.454 | 0.023, -0.104, 0.231, 0.967 |
| 14 | `img_x0.40_y-0.10_z0.75` | 0.40 | -0.10 | 0.75 | +14.1 | +12.2 | +0.3 | 2.0 | 0.415 | 0.016, -0.105, 0.123, 0.987 |
| 15 | `img_x0.40_y0.00_z0.75` | 0.40 | +0.00 | 0.75 | +0.4 | +13.8 | +0.6 | 0.3 | 0.402 | 0.005, -0.120, 0.004, 0.993 |
| 16 | `img_x0.40_y0.10_z0.75` | 0.40 | +0.10 | 0.75 | -15.5 | +13.1 | +1.4 | 2.9 | 0.413 | -0.004, -0.114, -0.133, 0.985 |
| 17 | `img_x0.40_y0.20_z0.75` | 0.40 | +0.20 | 0.75 | -27.6 | +12.3 | +1.2 | 1.6 | 0.444 | -0.015, -0.107, -0.236, 0.966 |
| 18 | `img_x0.45_y-0.20_z0.75` | 0.45 | -0.20 | 0.75 | +31.6 | +12.2 | +0.6 | 2.5 | 0.407 | 0.034, -0.101, 0.268, 0.958 |
| 19 | `img_x0.45_y-0.10_z0.75` | 0.45 | -0.10 | 0.75 | +18.5 | +15.2 | -1.2 | 2.9 | 0.370 | 0.010, -0.132, 0.154, 0.979 |
| 20 | `img_x0.45_y0.00_z0.75` | 0.45 | +0.00 | 0.75 | +1.5 | +15.4 | -1.1 | 1.7 | 0.352 | -0.008, -0.134, 0.008, 0.991 |
| 21 | `img_x0.45_y0.10_z0.75` | 0.45 | +0.10 | 0.75 | -15.4 | +14.3 | +0.1 | 0.7 | 0.365 | -0.016, -0.124, -0.136, 0.983 |
| 22 | `img_x0.45_y0.20_z0.75` | 0.45 | +0.20 | 0.75 | -30.8 | +13.2 | +0.2 | 1.7 | 0.403 | -0.029, -0.111, -0.267, 0.957 |
| 23 | `img_x0.35_y-0.20_z0.85` | 0.35 | -0.20 | 0.85 | +26.2 | -1.7 | +0.2 | 2.3 | 0.483 | -0.002, 0.015, 0.224, 0.975 |
| 24 | `img_x0.35_y-0.10_z0.85` | 0.35 | -0.10 | 0.85 | +12.9 | -0.2 | -0.2 | 0.8 | 0.455 | -0.002, 0.002, 0.113, 0.994 |
| 25 | `img_x0.35_y0.00_z0.85` | 0.35 | +0.00 | 0.85 | -0.2 | -0.7 | -0.2 | 1.0 | 0.441 | -0.002, 0.006, 0.000, 1.000 |
| 26 | `img_x0.35_y0.10_z0.85` | 0.35 | +0.10 | 0.85 | -11.5 | -0.8 | +0.9 | 0.9 | 0.453 | 0.008, 0.006, -0.099, 0.995 |
| 27 | `img_x0.40_y-0.10_z0.85` | 0.40 | -0.10 | 0.85 | +14.7 | -0.8 | -0.8 | 0.3 | 0.410 | -0.008, 0.006, 0.123, 0.992 |
| 28 | `img_x0.40_y0.00_z0.85` | 0.40 | +0.00 | 0.85 | +0.0 | -0.6 | -0.9 | 0.9 | 0.394 | -0.008, 0.005, -0.005, 1.000 |
| 29 | `img_x0.40_y0.10_z0.85` | 0.40 | +0.10 | 0.85 | -13.0 | -1.8 | +0.9 | 2.0 | 0.401 | 0.010, 0.014, -0.128, 0.992 |
| 30 | `img_x0.45_y-0.10_z0.85` | 0.45 | -0.10 | 0.85 | +17.0 | -1.7 | -0.5 | 1.5 | 0.354 | -0.007, 0.014, 0.154, 0.988 |
| 31 | `img_x0.45_y0.00_z0.85` | 0.45 | +0.00 | 0.85 | +1.1 | -1.2 | +0.5 | 1.0 | 0.344 | 0.004, 0.010, 0.016, 1.000 |
| 32 | `img_x0.45_y0.10_z0.85` | 0.45 | +0.10 | 0.85 | -15.1 | -1.3 | +0.3 | 1.4 | 0.351 | 0.005, 0.011, -0.143, 0.990 |
<!-- /grid-views-table -->

#### 5.5.1 The other species

The same 60-point grid was captured on the four other species' racks (`cropking_nft46_<species>`;
`run_grid_capture.sh --world`, 2026-12-01). It is the same capture as for the lettuce: the same
arm-frame grid, the plant centroid 0.80 m from the arm base, and up to three attempts per point.
Only the plant changes, and with it the height of its centroid, at which every camera aims.

| Species | Centroid height (m) | Captured | Unreachable | Execution failures | Camera to centroid (m) | Position error, mean / max (mm) |
|---|---|---|---|---|---|---|
| lettuce (above) | 0.844 | 32 | 26 | 2 | 0.34–0.49 | 4.7 / 9.5 |
| basil | 0.933 | 28 | 29 | 3 | 0.35–0.52 | 4.3 / 10.6 |
| spinach | 0.849 | 28 | 26 | 6 | 0.36–0.50 | 4.9 / 8.7 |
| strawberry | 0.857 | 29 | 27 | 4 | 0.34–0.50 | 4.9 / 9.0 |
| tomato | 1.090 | 31 | 24 | 5 | 0.42–0.59 | 4.7 / 10.2 |

Reachability maps (same layout as above: blocks z = 0.65 … 0.95 m, rows x = 0.35 / 0.40 /
0.45 m, columns y = −0.20 … +0.20 m; C captured, `.` unreachable, E execution failure):

```text
            z = 0.65    z = 0.75    z = 0.85    z = 0.95
basil       . . . . .   C C C C C   C C C C C   . . C . .
            . . . . .   C C C C C   E C C C E   . . . . .
            C . . . C   C C C C C   . E C C .   . . . . .
spinach     . . . . .   C C C C C   C C C C E   . . . . .
            . C . . .   C C C C C   E C C E E   . . . . .
            C C C C C   C C C C C   . E E C .   . . . . .
strawberry  . . . . .   C C C C C   C C C C C   . . . . .
            . . . . .   C C C C C   E C C E E   . . . . .
            C C C C C   C C C C C   . C C E .   . . . . .
tomato      . . . . .   . C C C .   C C C C C   . C C E .
            . . . . .   C C C C C   C C C C C   . C E E .
            C . . . C   C C C C C   E C C C E   . . . . .
```

- **What can be reached depends on where the camera must look.** The grid positions are the same
  for every species, but each camera must point at the plant's centroid. The tomato's centroid is
  0.25 m higher, so the cameras look up by +17° to +48° instead of −2° to +29°. That makes five
  z = 0.95 m points reachable that are out of reach for the lettuce, and costs most of the
  z = 0.65 m row.
- The basil (centroid 0.09 m higher than the lettuce) also loses most of the lowest row.
- **Camera pointing is as accurate as for the lettuce:** within 1.2–1.4° on average and 3.2° at
  worst, for every species.
- **Execution failures (2–6 per species) cluster at the grid's edges** (y = ±0.20 m at z =
  0.85 m), where the arm is near its joint limits.

Figures 5.5b–e show every view, laid out as Figure 5.5; Tables 5.5b–e list each view's measured
orientation, defined as in Table 5.5.

![Basil: every grid point, the 28 captured images with their camera orientation](../plant_inspection/figures/grid_capture_all_views_basil.jpg)

*Figure 5.5b. Basil.*

![Spinach: every grid point, the 28 captured images with their camera orientation](../plant_inspection/figures/grid_capture_all_views_spinach.jpg)

*Figure 5.5c. Spinach.*

![Strawberry: every grid point, the 29 captured images with their camera orientation](../plant_inspection/figures/grid_capture_all_views_strawberry.jpg)

*Figure 5.5d. Strawberry.*

![Tomato: every grid point, the 31 captured images with their camera orientation](../plant_inspection/figures/grid_capture_all_views_tomato.jpg)

*Figure 5.5e. Tomato.*

Table 5.5b. Basil, every captured view.

<!-- grid-views-table:basil -->
| # | Image | x | y | z (m) | yaw (°) | tilt (°) | roll (°) | aim error (°) | distance (m) | quaternion world (qx, qy, qz, qw) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `img_x0.45_y-0.20_z0.65` | 0.45 | -0.20 | 0.65 | +31.7 | +35.4 | -29.7 | 0.9 | 0.484 | -0.155, -0.349, 0.175, 0.907 |
| 2 | `img_x0.45_y0.20_z0.65` | 0.45 | +0.20 | 0.65 | -30.2 | +35.3 | +30.2 | 0.9 | 0.484 | 0.165, -0.347, -0.160, 0.909 |
| 3 | `img_x0.35_y-0.20_z0.75` | 0.35 | -0.20 | 0.75 | +26.4 | +21.1 | -1.1 | 2.0 | 0.514 | 0.033, -0.181, 0.226, 0.957 |
| 4 | `img_x0.35_y-0.10_z0.75` | 0.35 | -0.10 | 0.75 | +14.1 | +22.1 | -0.3 | 0.7 | 0.485 | 0.021, -0.190, 0.122, 0.974 |
| 5 | `img_x0.35_y0.00_z0.75` | 0.35 | +0.00 | 0.75 | +0.9 | +23.0 | +0.0 | 0.8 | 0.478 | 0.002, -0.199, 0.010, 0.980 |
| 6 | `img_x0.35_y0.10_z0.75` | 0.35 | +0.10 | 0.75 | -11.7 | +22.4 | -0.1 | 0.7 | 0.486 | -0.020, -0.193, -0.098, 0.976 |
| 7 | `img_x0.35_y0.20_z0.75` | 0.35 | +0.20 | 0.75 | -22.6 | +20.5 | -0.3 | 1.6 | 0.520 | -0.037, -0.174, -0.190, 0.965 |
| 8 | `img_x0.40_y-0.20_z0.75` | 0.40 | -0.20 | 0.75 | +27.8 | +22.4 | -0.1 | 0.3 | 0.472 | 0.047, -0.188, 0.239, 0.951 |
| 9 | `img_x0.40_y-0.10_z0.75` | 0.40 | -0.10 | 0.75 | +13.9 | +24.0 | +1.2 | 1.6 | 0.441 | 0.036, -0.205, 0.124, 0.970 |
| 10 | `img_x0.40_y0.00_z0.75` | 0.40 | +0.00 | 0.75 | -0.1 | +25.2 | +0.6 | 1.5 | 0.430 | 0.006, -0.218, 0.005, 0.976 |
| 11 | `img_x0.40_y0.10_z0.75` | 0.40 | +0.10 | 0.75 | -14.4 | +24.4 | +0.7 | 1.2 | 0.441 | -0.019, -0.211, -0.118, 0.970 |
| 12 | `img_x0.40_y0.20_z0.75` | 0.40 | +0.20 | 0.75 | -27.3 | +22.3 | +0.1 | 1.2 | 0.473 | -0.045, -0.188, -0.229, 0.954 |
| 13 | `img_x0.45_y-0.20_z0.75` | 0.45 | -0.20 | 0.75 | +31.2 | +24.9 | -0.3 | 0.4 | 0.435 | 0.056, -0.209, 0.264, 0.940 |
| 14 | `img_x0.45_y-0.10_z0.75` | 0.45 | -0.10 | 0.75 | +17.2 | +27.0 | -0.1 | 0.3 | 0.401 | 0.035, -0.231, 0.147, 0.961 |
| 15 | `img_x0.45_y0.00_z0.75` | 0.45 | +0.00 | 0.75 | +1.7 | +29.2 | -0.9 | 2.2 | 0.386 | -0.004, -0.252, 0.014, 0.968 |
| 16 | `img_x0.45_y0.10_z0.75` | 0.45 | +0.10 | 0.75 | -14.9 | +27.7 | -1.2 | 0.9 | 0.398 | -0.041, -0.236, -0.127, 0.963 |
| 17 | `img_x0.45_y0.20_z0.75` | 0.45 | +0.20 | 0.75 | -30.5 | +25.1 | +0.3 | 1.0 | 0.433 | -0.054, -0.210, -0.254, 0.942 |
| 18 | `img_x0.35_y-0.20_z0.85` | 0.35 | -0.20 | 0.85 | +25.1 | +10.0 | -0.5 | 0.7 | 0.490 | 0.015, -0.086, 0.220, 0.972 |
| 19 | `img_x0.35_y-0.10_z0.85` | 0.35 | -0.10 | 0.85 | +12.4 | +10.5 | +0.7 | 1.4 | 0.459 | 0.016, -0.090, 0.112, 0.989 |
| 20 | `img_x0.35_y0.00_z0.85` | 0.35 | +0.00 | 0.85 | +0.7 | +9.0 | -0.1 | 2.8 | 0.446 | 0.000, -0.079, 0.010, 0.997 |
| 21 | `img_x0.35_y0.10_z0.85` | 0.35 | +0.10 | 0.85 | -13.2 | +9.7 | +0.5 | 2.1 | 0.458 | -0.005, -0.085, -0.110, 0.990 |
| 22 | `img_x0.35_y0.20_z0.85` | 0.35 | +0.20 | 0.85 | -23.9 | +9.9 | +0.0 | 0.2 | 0.495 | -0.018, -0.085, -0.203, 0.975 |
| 23 | `img_x0.40_y-0.10_z0.85` | 0.40 | -0.10 | 0.85 | +15.8 | +11.9 | -0.5 | 1.1 | 0.413 | 0.010, -0.103, 0.137, 0.985 |
| 24 | `img_x0.40_y0.00_z0.85` | 0.40 | +0.00 | 0.85 | +1.5 | +12.0 | -0.1 | 1.3 | 0.402 | 0.001, -0.104, 0.013, 0.994 |
| 25 | `img_x0.40_y0.10_z0.85` | 0.40 | +0.10 | 0.85 | -12.5 | +10.5 | -0.6 | 3.2 | 0.411 | -0.015, -0.090, -0.108, 0.990 |
| 26 | `img_x0.45_y0.00_z0.85` | 0.45 | +0.00 | 0.85 | +0.3 | +14.2 | +0.6 | 1.5 | 0.352 | 0.006, -0.124, 0.010, 0.992 |
| 27 | `img_x0.45_y0.10_z0.85` | 0.45 | +0.10 | 0.85 | -16.2 | +13.1 | +1.0 | 0.6 | 0.369 | -0.007, -0.114, -0.132, 0.985 |
| 28 | `img_x0.35_y0.00_z0.95` | 0.35 | +0.00 | 0.95 | +1.2 | -2.2 | -0.3 | 0.9 | 0.444 | -0.003, 0.019, 0.014, 1.000 |
<!-- /grid-views-table:basil -->

Table 5.5c. Spinach, every captured view.

<!-- grid-views-table:spinach -->
| # | Image | x | y | z (m) | yaw (°) | tilt (°) | roll (°) | aim error (°) | distance (m) | quaternion world (qx, qy, qz, qw) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `img_x0.40_y-0.10_z0.65` | 0.40 | -0.10 | 0.65 | +16.0 | +26.4 | -30.9 | 1.7 | 0.450 | -0.226, -0.254, 0.069, 0.938 |
| 2 | `img_x0.45_y-0.20_z0.65` | 0.45 | -0.20 | 0.65 | +31.1 | +26.4 | -1.0 | 0.7 | 0.442 | 0.054, -0.222, 0.259, 0.938 |
| 3 | `img_x0.45_y-0.10_z0.65` | 0.45 | -0.10 | 0.65 | +16.3 | +28.1 | +0.7 | 2.0 | 0.410 | 0.040, -0.239, 0.139, 0.960 |
| 4 | `img_x0.45_y0.00_z0.65` | 0.45 | +0.00 | 0.65 | -0.1 | +30.7 | -0.3 | 1.4 | 0.396 | -0.003, -0.265, -0.001, 0.964 |
| 5 | `img_x0.45_y0.10_z0.65` | 0.45 | +0.10 | 0.65 | -16.7 | +28.9 | +1.3 | 1.3 | 0.408 | -0.025, -0.248, -0.138, 0.959 |
| 6 | `img_x0.45_y0.20_z0.65` | 0.45 | +0.20 | 0.65 | -30.4 | +26.4 | +0.6 | 1.0 | 0.445 | -0.055, -0.221, -0.255, 0.940 |
| 7 | `img_x0.35_y-0.20_z0.75` | 0.35 | -0.20 | 0.75 | +24.8 | +10.9 | -0.2 | 1.0 | 0.497 | 0.019, -0.094, 0.213, 0.972 |
| 8 | `img_x0.35_y-0.10_z0.75` | 0.35 | -0.10 | 0.75 | +14.4 | +12.1 | -0.4 | 1.8 | 0.464 | 0.009, -0.105, 0.123, 0.987 |
| 9 | `img_x0.35_y0.00_z0.75` | 0.35 | +0.00 | 0.75 | +1.2 | +11.6 | -0.9 | 1.9 | 0.452 | -0.007, -0.101, 0.008, 0.995 |
| 10 | `img_x0.35_y0.10_z0.75` | 0.35 | +0.10 | 0.75 | -11.9 | +11.8 | -0.4 | 1.0 | 0.464 | -0.014, -0.102, -0.105, 0.989 |
| 11 | `img_x0.35_y0.20_z0.75` | 0.35 | +0.20 | 0.75 | -24.1 | +11.6 | +0.7 | 0.4 | 0.495 | -0.015, -0.100, -0.208, 0.973 |
| 12 | `img_x0.40_y-0.20_z0.75` | 0.40 | -0.20 | 0.75 | +27.1 | +12.6 | -0.1 | 0.5 | 0.454 | 0.025, -0.107, 0.232, 0.966 |
| 13 | `img_x0.40_y-0.10_z0.75` | 0.40 | -0.10 | 0.75 | +13.6 | +13.5 | +0.6 | 2.1 | 0.418 | 0.019, -0.116, 0.118, 0.986 |
| 14 | `img_x0.40_y0.00_z0.75` | 0.40 | +0.00 | 0.75 | +0.0 | +14.6 | +0.5 | 1.0 | 0.407 | 0.004, -0.127, 0.001, 0.992 |
| 15 | `img_x0.40_y0.10_z0.75` | 0.40 | +0.10 | 0.75 | -15.3 | +14.2 | +1.6 | 2.7 | 0.417 | -0.003, -0.125, -0.131, 0.984 |
| 16 | `img_x0.40_y0.20_z0.75` | 0.40 | +0.20 | 0.75 | -26.4 | +12.4 | -0.5 | 1.2 | 0.454 | -0.029, -0.104, -0.228, 0.968 |
| 17 | `img_x0.45_y-0.20_z0.75` | 0.45 | -0.20 | 0.75 | +31.8 | +12.9 | -0.9 | 1.8 | 0.406 | 0.023, -0.111, 0.271, 0.956 |
| 18 | `img_x0.45_y-0.10_z0.75` | 0.45 | -0.10 | 0.75 | +17.2 | +15.7 | -1.4 | 1.4 | 0.371 | 0.008, -0.137, 0.143, 0.980 |
| 19 | `img_x0.45_y0.00_z0.75` | 0.45 | +0.00 | 0.75 | +1.4 | +16.1 | +0.3 | 1.6 | 0.357 | 0.004, -0.140, 0.009, 0.990 |
| 20 | `img_x0.45_y0.10_z0.75` | 0.45 | +0.10 | 0.75 | -15.4 | +15.2 | -0.6 | 0.8 | 0.368 | -0.023, -0.131, -0.137, 0.982 |
| 21 | `img_x0.45_y0.20_z0.75` | 0.45 | +0.20 | 0.75 | -30.1 | +13.4 | +0.0 | 1.9 | 0.401 | -0.030, -0.113, -0.258, 0.959 |
| 22 | `img_x0.35_y-0.20_z0.85` | 0.35 | -0.20 | 0.85 | +25.5 | -0.3 | -1.1 | 1.1 | 0.483 | -0.010, 0.000, 0.221, 0.975 |
| 23 | `img_x0.35_y-0.10_z0.85` | 0.35 | -0.10 | 0.85 | +13.4 | +0.9 | -0.4 | 1.9 | 0.457 | -0.003, -0.008, 0.118, 0.993 |
| 24 | `img_x0.35_y0.00_z0.85` | 0.35 | +0.00 | 0.85 | +0.5 | -1.2 | +1.5 | 1.5 | 0.443 | 0.013, 0.011, 0.006, 1.000 |
| 25 | `img_x0.35_y0.10_z0.85` | 0.35 | +0.10 | 0.85 | -12.7 | -1.0 | +0.8 | 1.5 | 0.453 | 0.008, 0.008, -0.109, 0.994 |
| 26 | `img_x0.40_y-0.10_z0.85` | 0.40 | -0.10 | 0.85 | +14.2 | -0.1 | -0.3 | 0.7 | 0.412 | -0.002, 0.000, 0.119, 0.993 |
| 27 | `img_x0.40_y0.00_z0.85` | 0.40 | +0.00 | 0.85 | +0.8 | -1.3 | -0.5 | 2.1 | 0.393 | -0.005, 0.011, 0.002, 1.000 |
| 28 | `img_x0.45_y0.10_z0.85` | 0.45 | +0.10 | 0.85 | -16.0 | -0.8 | +0.3 | 1.3 | 0.360 | 0.004, 0.006, -0.138, 0.990 |
<!-- /grid-views-table:spinach -->

Table 5.5d. Strawberry, every captured view.

<!-- grid-views-table:strawberry -->
| # | Image | x | y | z (m) | yaw (°) | tilt (°) | roll (°) | aim error (°) | distance (m) | quaternion world (qx, qy, qz, qw) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `img_x0.45_y-0.20_z0.65` | 0.45 | -0.20 | 0.65 | +31.2 | +26.8 | +0.1 | 1.8 | 0.447 | 0.063, -0.223, 0.263, 0.936 |
| 2 | `img_x0.45_y-0.10_z0.65` | 0.45 | -0.10 | 0.65 | +16.9 | +30.2 | +0.0 | 0.0 | 0.410 | 0.039, -0.258, 0.144, 0.955 |
| 3 | `img_x0.45_y0.00_z0.65` | 0.45 | +0.00 | 0.65 | -1.4 | +31.0 | +0.8 | 2.8 | 0.397 | 0.004, -0.267, -0.008, 0.964 |
| 4 | `img_x0.45_y0.10_z0.65` | 0.45 | +0.10 | 0.65 | -17.4 | +30.1 | +0.6 | 2.0 | 0.408 | -0.033, -0.257, -0.142, 0.955 |
| 5 | `img_x0.45_y0.20_z0.65` | 0.45 | +0.20 | 0.65 | -30.3 | +27.2 | +0.2 | 1.1 | 0.447 | -0.060, -0.228, -0.253, 0.939 |
| 6 | `img_x0.35_y-0.20_z0.75` | 0.35 | -0.20 | 0.75 | +24.2 | +12.1 | +0.1 | 1.3 | 0.498 | 0.023, -0.103, 0.209, 0.972 |
| 7 | `img_x0.35_y-0.10_z0.75` | 0.35 | -0.10 | 0.75 | +13.8 | +13.2 | -0.4 | 1.2 | 0.463 | 0.011, -0.115, 0.119, 0.986 |
| 8 | `img_x0.35_y0.00_z0.75` | 0.35 | +0.00 | 0.75 | +0.6 | +13.1 | -0.7 | 1.1 | 0.454 | -0.005, -0.114, 0.005, 0.993 |
| 9 | `img_x0.35_y0.10_z0.75` | 0.35 | +0.10 | 0.75 | -11.9 | +14.2 | -0.3 | 1.8 | 0.464 | -0.015, -0.123, -0.103, 0.987 |
| 10 | `img_x0.35_y0.20_z0.75` | 0.35 | +0.20 | 0.75 | -24.5 | +12.4 | -0.4 | 0.7 | 0.491 | -0.027, -0.105, -0.211, 0.972 |
| 11 | `img_x0.40_y-0.20_z0.75` | 0.40 | -0.20 | 0.75 | +27.5 | +13.3 | +0.8 | 1.1 | 0.453 | 0.034, -0.110, 0.238, 0.964 |
| 12 | `img_x0.40_y-0.10_z0.75` | 0.40 | -0.10 | 0.75 | +14.9 | +14.8 | +0.1 | 0.5 | 0.414 | 0.018, -0.127, 0.131, 0.983 |
| 13 | `img_x0.40_y0.00_z0.75` | 0.40 | +0.00 | 0.75 | -0.5 | +14.7 | +0.4 | 1.7 | 0.405 | 0.003, -0.128, -0.003, 0.992 |
| 14 | `img_x0.40_y0.10_z0.75` | 0.40 | +0.10 | 0.75 | -14.8 | +14.7 | +0.5 | 1.2 | 0.414 | -0.012, -0.128, -0.126, 0.984 |
| 15 | `img_x0.40_y0.20_z0.75` | 0.40 | +0.20 | 0.75 | -27.5 | +14.0 | +0.9 | 1.3 | 0.449 | -0.021, -0.120, -0.233, 0.965 |
| 16 | `img_x0.45_y-0.20_z0.75` | 0.45 | -0.20 | 0.75 | +31.7 | +15.1 | -0.7 | 1.2 | 0.405 | 0.030, -0.128, 0.270, 0.954 |
| 17 | `img_x0.45_y-0.10_z0.75` | 0.45 | -0.10 | 0.75 | +17.5 | +16.3 | +0.3 | 1.7 | 0.368 | 0.024, -0.140, 0.151, 0.978 |
| 18 | `img_x0.45_y0.00_z0.75` | 0.45 | +0.00 | 0.75 | +0.7 | +17.4 | -0.6 | 0.5 | 0.357 | -0.004, -0.151, 0.005, 0.989 |
| 19 | `img_x0.45_y0.10_z0.75` | 0.45 | +0.10 | 0.75 | -15.6 | +16.2 | +0.0 | 1.0 | 0.368 | -0.019, -0.139, -0.135, 0.981 |
| 20 | `img_x0.45_y0.20_z0.75` | 0.45 | +0.20 | 0.75 | -30.1 | +15.3 | -1.0 | 0.9 | 0.410 | -0.043, -0.126, -0.258, 0.957 |
| 21 | `img_x0.35_y-0.20_z0.85` | 0.35 | -0.20 | 0.85 | +26.2 | +0.5 | -0.4 | 2.0 | 0.480 | -0.002, -0.005, 0.228, 0.974 |
| 22 | `img_x0.35_y-0.10_z0.85` | 0.35 | -0.10 | 0.85 | +13.6 | +0.4 | +0.4 | 1.2 | 0.449 | 0.004, -0.003, 0.123, 0.992 |
| 23 | `img_x0.35_y0.00_z0.85` | 0.35 | +0.00 | 0.85 | +0.2 | +0.6 | +1.4 | 0.7 | 0.439 | 0.012, -0.005, 0.007, 1.000 |
| 24 | `img_x0.35_y0.10_z0.85` | 0.35 | +0.10 | 0.85 | -12.2 | +0.4 | +0.5 | 0.6 | 0.452 | 0.004, -0.004, -0.102, 0.995 |
| 25 | `img_x0.35_y0.20_z0.85` | 0.35 | +0.20 | 0.85 | -25.0 | +0.4 | -0.3 | 1.5 | 0.479 | -0.003, -0.003, -0.215, 0.977 |
| 26 | `img_x0.40_y-0.10_z0.85` | 0.40 | -0.10 | 0.85 | +14.7 | +0.1 | -1.2 | 1.3 | 0.404 | -0.010, -0.002, 0.126, 0.992 |
| 27 | `img_x0.40_y0.00_z0.85` | 0.40 | +0.00 | 0.85 | +0.9 | +0.3 | -1.2 | 1.9 | 0.388 | -0.011, -0.003, 0.007, 1.000 |
| 28 | `img_x0.45_y-0.10_z0.85` | 0.45 | -0.10 | 0.85 | +17.3 | +0.5 | -0.6 | 1.5 | 0.353 | -0.004, -0.005, 0.157, 0.988 |
| 29 | `img_x0.45_y0.00_z0.85` | 0.45 | +0.00 | 0.85 | +0.6 | -0.1 | +0.7 | 2.7 | 0.339 | 0.006, 0.001, 0.013, 1.000 |
<!-- /grid-views-table:strawberry -->

Table 5.5e. Tomato, every captured view.

<!-- grid-views-table:tomato -->
| # | Image | x | y | z (m) | yaw (°) | tilt (°) | roll (°) | aim error (°) | distance (m) | quaternion world (qx, qy, qz, qw) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `img_x0.45_y-0.20_z0.65` | 0.45 | -0.20 | 0.65 | +30.7 | +47.7 | -29.7 | 0.3 | 0.594 | -0.123, -0.439, 0.133, 0.880 |
| 2 | `img_x0.45_y0.20_z0.65` | 0.45 | +0.20 | 0.65 | -30.9 | +48.1 | +30.5 | 1.2 | 0.589 | 0.129, -0.443, -0.128, 0.878 |
| 3 | `img_x0.35_y-0.10_z0.75` | 0.35 | -0.10 | 0.75 | +15.1 | +37.1 | +28.5 | 2.2 | 0.562 | 0.272, -0.275, 0.199, 0.901 |
| 4 | `img_x0.35_y0.00_z0.75` | 0.35 | +0.00 | 0.75 | +1.6 | +37.6 | -1.5 | 0.9 | 0.556 | -0.008, -0.322, 0.009, 0.947 |
| 5 | `img_x0.35_y0.10_z0.75` | 0.35 | +0.10 | 0.75 | -12.2 | +37.4 | +30.4 | 0.6 | 0.563 | 0.214, -0.334, -0.013, 0.918 |
| 6 | `img_x0.40_y-0.20_z0.75` | 0.40 | -0.20 | 0.75 | +28.0 | +37.6 | -30.8 | 0.4 | 0.556 | -0.168, -0.362, 0.139, 0.906 |
| 7 | `img_x0.40_y-0.10_z0.75` | 0.40 | -0.10 | 0.75 | +14.6 | +41.0 | -0.2 | 2.0 | 0.526 | 0.044, -0.348, 0.121, 0.929 |
| 8 | `img_x0.40_y0.00_z0.75` | 0.40 | +0.00 | 0.75 | -0.1 | +40.8 | +1.5 | 0.7 | 0.517 | 0.012, -0.349, 0.006, 0.937 |
| 9 | `img_x0.40_y0.10_z0.75` | 0.40 | +0.10 | 0.75 | -14.2 | +40.2 | +0.4 | 0.9 | 0.527 | -0.039, -0.342, -0.113, 0.932 |
| 10 | `img_x0.40_y0.20_z0.75` | 0.40 | +0.20 | 0.75 | -27.2 | +38.4 | +31.9 | 1.5 | 0.554 | 0.179, -0.368, -0.124, 0.904 |
| 11 | `img_x0.45_y-0.20_z0.75` | 0.45 | -0.20 | 0.75 | +31.7 | +39.8 | -0.3 | 1.1 | 0.520 | 0.091, -0.328, 0.257, 0.905 |
| 12 | `img_x0.45_y-0.10_z0.75` | 0.45 | -0.10 | 0.75 | +18.6 | +44.0 | -2.0 | 1.7 | 0.491 | 0.044, -0.372, 0.143, 0.916 |
| 13 | `img_x0.45_y0.00_z0.75` | 0.45 | +0.00 | 0.75 | +1.4 | +45.0 | +0.3 | 0.8 | 0.480 | 0.007, -0.383, 0.012, 0.924 |
| 14 | `img_x0.45_y0.10_z0.75` | 0.45 | +0.10 | 0.75 | -14.9 | +43.6 | -0.4 | 1.2 | 0.495 | -0.051, -0.368, -0.121, 0.921 |
| 15 | `img_x0.45_y0.20_z0.75` | 0.45 | +0.20 | 0.75 | -29.5 | +41.2 | +0.0 | 0.8 | 0.520 | -0.089, -0.340, -0.238, 0.905 |
| 16 | `img_x0.35_y-0.20_z0.85` | 0.35 | -0.20 | 0.85 | +25.2 | +26.0 | -0.3 | 0.6 | 0.538 | 0.047, -0.220, 0.213, 0.951 |
| 17 | `img_x0.35_y-0.10_z0.85` | 0.35 | -0.10 | 0.85 | +13.0 | +27.1 | +1.1 | 1.1 | 0.511 | 0.036, -0.232, 0.114, 0.965 |
| 18 | `img_x0.35_y0.00_z0.85` | 0.35 | +0.00 | 0.85 | -0.4 | +28.3 | +0.8 | 1.5 | 0.504 | 0.006, -0.245, -0.000, 0.970 |
| 19 | `img_x0.35_y0.10_z0.85` | 0.35 | +0.10 | 0.85 | -12.3 | +26.9 | +0.6 | 1.6 | 0.512 | -0.020, -0.232, -0.101, 0.967 |
| 20 | `img_x0.35_y0.20_z0.85` | 0.35 | +0.20 | 0.85 | -23.9 | +26.2 | +0.0 | 0.7 | 0.539 | -0.047, -0.222, -0.200, 0.953 |
| 21 | `img_x0.40_y-0.20_z0.85` | 0.40 | -0.20 | 0.85 | +28.7 | +28.8 | -0.3 | 1.4 | 0.499 | 0.059, -0.241, 0.240, 0.938 |
| 22 | `img_x0.40_y-0.10_z0.85` | 0.40 | -0.10 | 0.85 | +15.6 | +29.9 | -0.6 | 1.6 | 0.469 | 0.030, -0.256, 0.130, 0.957 |
| 23 | `img_x0.40_y0.00_z0.85` | 0.40 | +0.00 | 0.85 | +2.1 | +30.8 | -1.5 | 2.3 | 0.458 | -0.008, -0.266, 0.014, 0.964 |
| 24 | `img_x0.40_y0.10_z0.85` | 0.40 | +0.10 | 0.85 | -12.2 | +30.0 | -1.2 | 2.5 | 0.469 | -0.037, -0.256, -0.105, 0.960 |
| 25 | `img_x0.40_y0.20_z0.85` | 0.40 | +0.20 | 0.85 | -26.5 | +28.8 | +1.1 | 0.3 | 0.500 | -0.047, -0.244, -0.219, 0.943 |
| 26 | `img_x0.45_y-0.10_z0.85` | 0.45 | -0.10 | 0.85 | +16.7 | +33.8 | +0.9 | 0.2 | 0.426 | 0.051, -0.286, 0.146, 0.946 |
| 27 | `img_x0.45_y0.00_z0.85` | 0.45 | +0.00 | 0.85 | +0.6 | +34.7 | +1.1 | 0.5 | 0.417 | 0.012, -0.298, 0.013, 0.954 |
| 28 | `img_x0.45_y0.10_z0.85` | 0.45 | +0.10 | 0.85 | -15.5 | +33.9 | -0.1 | 0.3 | 0.431 | -0.039, -0.289, -0.124, 0.949 |
| 29 | `img_x0.35_y-0.10_z0.95` | 0.35 | -0.10 | 0.95 | +13.5 | +16.6 | -1.2 | 0.8 | 0.476 | 0.007, -0.144, 0.113, 0.983 |
| 30 | `img_x0.35_y0.00_z0.95` | 0.35 | +0.00 | 0.95 | +1.6 | +17.4 | -0.6 | 1.4 | 0.467 | -0.003, -0.151, 0.011, 0.988 |
| 31 | `img_x0.40_y-0.10_z0.95` | 0.40 | -0.10 | 0.95 | +15.7 | +18.0 | +0.0 | 2.6 | 0.425 | 0.021, -0.155, 0.134, 0.979 |
<!-- /grid-views-table:tomato -->

### 5.6 Data-bridge validation

The exported dataset contains all 60 views with **no format deviations** from the SSL-Semantic-NBV
layout. For every captured view, the points within 15 cm of the plant are compared with the
200,000-point ground-truth cloud: the median distance is **6.0 mm**, with about **72 %** within 1 cm
(source: [`export_report.json`](../../data/grid_capture_baseline/ssl_nbv/export_report.json)). Depth,
intrinsics, camera poses and the mesh placement therefore agree to within a few voxels.

### 5.7 Disease baseline

| Lesion variant | Diseased leaves | Lesion share of leaf area |
|---|---|---|
| mild | 4 of 22 | 1.5 % |
| severe | 8 of 22 | 6.6 % |
| severe_b | 7 of 22 | 4.3 % |

![Healthy texture, lesion texture and ground-truth mask](../plant_inspection/figures/lesion_textures.jpg)

400 frames (2,046 healthy and 326 diseased boxes; 605 diseased-plant boxes relabelled healthy
because no lesion was in view). YOLO11s, fine-tuned 30 epochs from the lettuce detector, on 50
held-out frames:

| Class | Precision | Recall | mAP50 | mAP50-95 |
|---|---|---|---|---|
| healthy | 0.945 | 0.804 | 0.894 | 0.731 |
| diseased | 0.899 | 0.872 | 0.926 | 0.811 |
| all | 0.922 | 0.838 | **0.910** | 0.771 |

![Detections on held-out frames](../plant_inspection/figures/lesion_detections.jpg)

The held-out frames show the same eight plants from new viewpoints, so this demonstrates the
pipeline, not generalisation to unseen plants.

### 5.8 Mobile-base stations

Reachable views out of 95 (azimuth −90…90° in 10° steps × 5 elevations), camera clear of the
neighbouring plants (source: [`results/station_reach/`](../../results/station_reach/)):

| Plant, (d, r) | Single park | 3 stations | 5 stations |
|---|---|---|---|
| lettuce, (0.40, 0.25) | 27 | 43 (+59 %) | 55 (+104 %) |
| lettuce, (0.50, 0.25) | 33 | 53 (+61 %) | 55 (+67 %) |
| tomato, (0.40, 0.35) | 7 | 11 | 11 |
| tomato, (0.50, 0.35) | 10 | 14 | 14 |

![Views reachable from the parking stations](../plant_inspection/figures/F7_station_reach.png)

Reparking widens the lettuce's equatorial range from ±30° to ±50°; turning in place adds nothing over
parking parallel to the aisle. For the tomato it adds only low views: its limit is vertical. These
are upper bounds (no collisions with the dog or the leaves, no line-of-sight test).

### 5.9 Semantic next-best-view arm control

SSL-Semantic-NBV's own planner and arm control, run on the D1 against these policies on a healthy
and a diseased lettuce (10 paired trials per policy and condition, a Mann-Whitney U per
comparison): [nbv_trials.md](nbv_trials.md). In short, their planner covers the most of the plant
and its lesions in 15 views, but needs 1.5-2 times our planner's arm energy. At an equal energy
budget the two are level.

**Offline replay on the five species' grids** (25 trials per policy, budget 15; source:
[`results/nbv_replay/`](../../results/nbv_replay/)). AUC@15 is the mean coverage over the first
15 views, the protocol's headline efficiency number. The p values are two-sided Mann–Whitney U
tests of AUC against the planner.

| Species | Views | AUC@15: planner | no cost | fixed order | random | vs fixed, p | vs random, p | Joint travel by view 10: planner / fixed / random (rad) | Planner stops after (views, R / upper bound) |
|---|---|---|---|---|---|---|---|---|---|
| lettuce | 32 | **0.302** | 0.313 | 0.264 | 0.289 | < 10⁻⁸ | < 10⁻³ | 20 / 25 / 33 | 8.8, 0.34 / 0.40 |
| basil | 28 | 0.703 | 0.767 | 0.697 | 0.721 | 0.82 | 0.04 (random higher) | 16 / 21 / 30 | 10.0, 0.85 / 0.89 |
| spinach | 28 | **0.609** | 0.638 | 0.558 | 0.594 | < 10⁻⁵ | 0.07 | 20 / 24 / 34 | 9.4, 0.70 / 0.78 |
| strawberry | 29 | **0.656** | 0.692 | 0.605 | 0.635 | < 10⁻³ | 0.26 | 21 / 19 / 32 | 9.1, 0.76 / 0.82 |
| tomato | 31 | **0.793** | 0.826 | 0.744 | 0.781 | 0.006 | 0.15 | 20 / 19 / 29 | 8.4, 0.87 / 0.92 |

![Offline replay: coverage and joint travel per view, five species](../plant_inspection/figures/nbv_replay_species.png)

*Figure 5.9a. Offline replay on the grid views: coverage R(n), top, and weighted joint travel,
bottom, mean ± 95 % CI over 25 trials. The triangle marks where the planner stops on average.*

- **Coverage.** The planner beats the fixed order in 4 of 5 species and ties it on basil. It beats
  random clearly only on the lettuce, and on basil random is slightly better.
- **Arm motion.** It moves the arm about as much as the fixed order and about 35 % less than
  random.
- **The motion cost decides the trade-off.** Without it, the planner (*no cost*) has the most
  coverage in every species, but at about twice the joint travel.
- **Stopping.** The planner stops on its own after 8–10 views, at 91–98 % of the coverage that
  15 fixed views reach.

**Live arm control in Gazebo**, healthy lettuce (3 trials per policy, the same candidates and
centre guess per trial; source:
[`results/nbv_live/cropking_nft46/`](../../results/nbv_live/cropking_nft46/)):

| Policy | Views | Coverage R at the end | AUC@15 | R@5 | R@10 | Arm energy (J) | Arm time (s) | Failed moves |
|---|---|---|---|---|---|---|---|---|
| **semantic** (the planner) | 9.7 (own stop) | 0.566 ± 0.020 | 0.446 ± 0.011 | 0.396 | 0.566 | **12.9 ± 1.4** | **40** | 0 |
| nocost | 10.7 (own stop) | 0.602 ± 0.019 | 0.512 ± 0.013 | 0.508 | 0.601 | 20.8 ± 1.6 | 68 | 0 |
| predefined (fixed sweep) | 15 | 0.538 ± 0.024 | 0.388 ± 0.010 | 0.356 | 0.429 | 20.5 ± 2.4 | 69 | 0 |
| random | 15 | 0.583 ± 0.033 | 0.455 ± 0.016 | 0.444 | 0.513 | 24.8 ± 1.1 | 103 | 0 |

![Live runs, healthy lettuce: coverage and measured arm energy per view](../plant_inspection/figures/nbv_live_healthy.png)

*Figure 5.9b. Live runs on the healthy lettuce, mean ± 95 % CI. Past a policy's shortest run, the
mean is over fewer runs.*

- **Compared with the fixed sweep**, the planner:
  - ends with more coverage (0.566 vs 0.538) after 9.7 views instead of 15;
  - has 15 % more coverage per view (AUC);
  - uses **37 % less arm energy** (12.9 vs 20.5 J) and **42 % less arm time**.
  - In each of the three trials it has both more coverage and less energy than the fixed sweep with
    the same centre guess.
- **Compared with random order**, it reaches similar coverage (0.566 vs 0.583) with **48 % less
  energy**.
- **The YOLO-guided aim.** The planner's estimate of the plant centre, from YOLO and depth, ended
  about 2 cm from Gazebo's centre: the arm aimed at the plant it saw, not at the world file.
- **Reliability.** All 400 arm moves of the live NBV runs planned and executed, and no simulation
  hung. That is the 315 views reported here, plus the first version's runs and the smoke test.

**Live arm control, diseased lettuce** (`cropking_nft46_lesion`, the severe plant at front site 4,
the healthy-versus-diseased detector of §5.7; source:
[`results/nbv_live/cropking_nft46_lesion_lettuce_0_4/`](../../results/nbv_live/cropking_nft46_lesion_lettuce_0_4/)).
Lesion recall L is the share of the ground-truth lesion area (from the lesion masks) on the
plant's dog-side half that the views have seen:

| Policy | Views | Lesion recall at the end | Lesion AUC@15 | L@5 | L@10 | Coverage AUC@15 | Arm energy (J) |
|---|---|---|---|---|---|---|---|
| **semantic** | 13.3 (own stop) | 0.768 ± 0.027 | 0.603 ± 0.067 | 0.551 | 0.717 | 0.447 ± 0.057 | **19.2 ± 2.2** |
| nocost | 11.3 (own stop) | 0.774 ± 0.061 | 0.651 ± 0.030 | 0.659 | 0.766 | 0.473 ± 0.024 | 21.1 ± 2.6 |
| predefined | 15 | 0.712 ± 0.017 | 0.531 ± 0.037 | 0.465 | 0.566 | 0.362 ± 0.029 | 20.8 ± 1.4 |
| random | 15 | 0.730 ± 0.046 | 0.557 ± 0.057 | 0.484 | 0.653 | 0.406 ± 0.032 | 24.7 ± 1.2 |

![Live runs, diseased lettuce: coverage, lesion recall and arm energy per view](../plant_inspection/figures/nbv_live_lesion.png)

*Figure 5.9c. Live runs on the diseased lettuce.*

- **YOLO's diagnosis.** It labelled the plant diseased in every run (fused P(diseased) = 1.0).
- **Lesions seen.** The planner saw **27 % more lesion area by view 10** than the fixed sweep
  (0.717 vs 0.566) and ended higher (0.768 vs 0.712). It used 8 % less energy (19.2 vs 20.8 J) and
  22 % less than random.
- **The cost of saving energy.** Without the motion cost, the planner sees lesions fastest (lesion
  AUC 0.651) but uses 10 % more energy.
- **Why the cost is a factor, not a subtraction.** The first live version subtracted the motion
  cost from the gain (*g* − λ*c*). Once lesions were seen, the lesion term was about 10 times the
  plant term, so a subtracted cost stopped mattering:
  - That version never stopped early: 15 of 15 views.
  - It used **28.8 J**, 38 % more than the fixed sweep, for a lesion AUC of 0.640.
  - The stop rule also needed *no* new lesion-near area at all.
  - The multiplicative discount and a relative lesion stop (§4.10) fixed both. That version's runs
    are kept in `log/nbv_live/v1_subtracted_cost/`.

**Caveat on the live numbers.** Three trials per policy show the direction and size of the effects
consistently, but cannot show significance: with 3 against 3, a Mann–Whitney test cannot go below
p = 0.1. The offline replay, with 25 trials, provides the statistics.

---

## 6. Discussion

**The arm, not the camera, limits what we see.** Across every experiment the same constraint
appears: the D1's wrist cannot turn the camera onto a plant well above its shoulder while keeping it
level. It explains the unreachable +30° shell, the ±40° equatorial arc, the empty z = 0.95 m layer of
the grid and the unreachable tomato. Reach models that ignore orientation over-predict by a wide
margin, so view planning on this platform must check reachability per candidate.

**Execution matters as much as kinematics.** A kinematically reachable view can still fail on the
real controller: the effort-controlled arm times out on long moves. Planners should prefer short
moves, or include execution failures in their cost.

**The view below the plant is the most informative.** The under shell sees the parts of the plant
no other shell sees, consistently across species. This favours a low arm posture on a quadruped,
which is also the posture that reaches.

**Detection certainty is the wrong stopping signal.** The early-stopping rule saves energy without
losing detections, but at a large coverage cost, because detection saturates long before coverage
does. This is exactly the gap a target-aware information gain (new target points, as in
SSL-Semantic-NBV) addresses, and it is the method we plan to implement.

**Choosing views beats sweeping them, mainly in energy.** The semantic planner sees more of the
plant per view than a fixed sweep on four of five species, and on the live arm it gets the same
or better coverage with a third less energy, because it stops by itself and avoids long moves. The
gain over random order is smaller than over the sweep: a sweep spends its first views on one side
of the plant. Making a cost-aware planner robust took two design choices: the cost must discount
the gain, not be subtracted from it, and the stop rule must be relative to what is left to see.
Both were found on the live diseased plant, not offline.

**A moving base is worth its complexity.** Reparking at three stations adds more reachable views than
any change of stand-off or radius at a single park. Unlike a fixed arm, the robot can also reach the
sides and, with more stations, the back of the plant — the limitation Ci et al. report for planar view
grids.

---

## 7. Limitations

- **Simulation only.** No real plant has been imaged yet; the real D435i is not yet mounted on the
  arm's end.
- **Synthetic plants and disease.** The lettuce is a generated mesh and the other species are
  geometric stand-ins; the lesions are painted spots with one appearance, without real pathology.
- **Same-plant evaluation.** The disease detector's held-out frames show the training plants;
  per-species detectors likewise. Held-out-plant splits are needed for any accuracy claim.
- **Relative energy.** The energy index ranks policies; it is not battery energy.
- **Near-deterministic simulation.** Repeats measure simulator noise; variance comes from changing
  the plant.
- **Upper bounds.** The station analysis ignores collisions with the dog and the leaves, and line of
  sight.
- **One plant pose in the grid baseline.** SSL-Semantic-NBV trains on many plants and poses.
- **NBV evaluation size.** The live NBV comparison has 3 trials per policy on one healthy and one
  diseased lettuce. The lesion labels come from a colour rule inside YOLO's diseased box (a
  stand-in for a lesion segmentation model). The planner's plant model is an ellipsoid, which fits
  rosettes better than the tomato (centre error about 10 cm there, against 1–3 cm for the others).

---

## 8. Conclusion and next steps

A Go2-mounted D1 arm with a claw camera can image rack-grown plants from three elevations in
simulation, with useful coverage from a single park and a clear, measurable viewpoint envelope. The
dense grid dataset, exported in the SSL-Semantic-NBV layout and validated against ground truth, and
the synthetic disease baseline provide the inputs for target-aware view planning. A first semantic
next-best-view planner already drives the arm in simulation: it covers the plant as well as or
better than a fixed sweep, with about a third less arm energy on a healthy lettuce, and sees more
of a diseased plant's lesions. The next steps are laid out in [PLAN.md](../plant_inspection/PLAN.md):

1. Scale the semantic NBV evaluation to the protocol: at least 25 live trials per policy, yawed and
   shifted plants, the mild and severe lesion plants, and the species racks.
2. Reimplement the SSL-Semantic-NBV network and loss in PyTorch (no pytorch3d), MIT-licensed, as a
   learned gain in place of the ellipsoid model.
3. Candidate views over **(station, arm pose)** pairs, collision-checked, with a cost of arm energy
   plus base motion.
4. Execute planned views on the simulated arm and base; train and compare against random,
   pre-defined, static-base and greedy planners with the reconstruction-ratio curves and AUC@VR,
   adding energy and reachability.
5. Mount the D435i on the real arm, calibrate it to the wrist, and repeat the grid and the NBV
   runs on a real plant.

---

## Reproducibility

| Result | Command | Output |
|---|---|---|
| Health check | `./scripts/runtime/run_sim_demo.sh --health --keep` | `health.json` |
| Frontier and orbits | `./scripts/runtime/run_orbit_sweep.sh --repeats 3` | `results/orbit_*` |
| Species orbits | `run_orbit_sweep.sh --orbit-only --world cropking_nft46_<species> …` | `results/species/` |
| Stopping policies | `python3 scripts/nodes/autonomy_policy.py --mode early_stop …` | `results/policy/` |
| Figures and statistics | `python3 scripts/tools/plant_study/make_paper_figures.py`, `make_stats_table.py` | `docs/plant_inspection/figures/`, `results/orbit_stats.md` |
| Station reach | `python3 scripts/tools/plant_study/station_reach_check.py --urdf <d1 urdf> --out results/station_reach` | `results/station_reach/` |
| Grid capture | `./scripts/runtime/run_grid_capture.sh` (then `--resume`) | `data/grid_capture_baseline/` |
| SSL export | `python3 scripts/tools/plant_study/ssl_nbv_export.py` | `data/grid_capture_baseline/ssl_nbv/` |
| All-views figure and Table 5.5 | `python3 scripts/tools/plant_study/grid_contact_sheet.py` | `docs/plant_inspection/figures/grid_capture_all_views.jpg`, the report |
| NBV offline replay | `python3 scripts/tools/plant_study/nbv_replay.py [--species S]`, then `--combine` | `results/nbv_replay/<species>/`, Figure 5.9a |
| NBV live, healthy | `./scripts/runtime/run_semantic_nbv.sh --trials 3` | `results/nbv_live/cropking_nft46/` |
| NBV live, diseased | `./scripts/runtime/run_semantic_nbv.sh --world cropking_nft46_lesion --plant lettuce_0_4 --model ~/.cache/go2-yolo/lettuce_lesion_yolo11s.pt --policies "semantic predefined nocost random" --trials 3` | `results/nbv_live/cropking_nft46_lesion_lettuce_0_4/` |
| Lesions and detector | `build_lesion_lettuce.py`, `build_cropking_nft46_world.py --lesion`, `lettuce_dataset.py --classes …` | see [`disease_baseline.md`](../plant_inspection/disease_baseline.md) |

Raw images, the exported point clouds, model weights and videos are kept out of git (sizes); every
one of them is regenerated by the commands above. Videos of the runs are listed in
[`videos.md`](../plant_inspection/videos.md).

---

## References

1. J. Ci, K. Smoleňová, X. Wang, A. Streit, E. J. van Henten, G. Kootstra, "SSL-Semantic-NBV: A
   Self-Supervised Learning-Based NBV for Target-Aware 3D Reconstruction in Agricultural Robotics,"
   *IEEE/RSJ IROS*, 2026. Code: <https://github.com/WUR-ABE/SSL-Semantic-NBV>.
2. J. Ci, E. J. van Henten, X. Wang, A. K. Burusa, G. Kootstra, "SSL-NBV: A self-supervised-learning-based
   next-best-view algorithm for efficient 3D plant reconstruction by a robot," *Computers and
   Electronics in Agriculture*, vol. 233, 2025.
3. A. K. Burusa, J. Scholten, X. Wang, D. Rapado-Rincón, E. J. van Henten, G. Kootstra,
   "Semantics-aware next-best-view planning for efficient search and detection of task-relevant
   plant parts," *Biosystems Engineering*, vol. 248, 2024.
4. A. K. Burusa, E. J. van Henten, G. Kootstra, "Attention-driven next-best-view planning for
   efficient reconstruction of plants and targeted plant parts," *Biosystems Engineering*, vol. 246,
   2024.
5. R. Zeng, W. Zhao, Y.-J. Liu, "PC-NBV: A point cloud based deep network for efficient next best
   view planning," *IEEE/RSJ IROS*, 2020.
