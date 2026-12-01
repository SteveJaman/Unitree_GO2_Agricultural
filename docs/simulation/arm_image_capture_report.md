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
shows that letting the dog repark at 3–5 stations along the rack adds **59–104 %** reachable views,
which motivates a next-best-view planner over joint base and arm poses.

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

---

## 8. Conclusion and next steps

A Go2-mounted D1 arm with a claw camera can image rack-grown plants from three elevations in
simulation, with useful coverage from a single park and a clear, measurable viewpoint envelope. The
dense grid dataset, exported in the SSL-Semantic-NBV layout and validated against ground truth, and
the synthetic disease baseline provide the inputs for the next stage, laid out in
[PLAN.md](../plant_inspection/PLAN.md):

1. Reimplement the SSL-Semantic-NBV network and loss in PyTorch (no pytorch3d), MIT-licensed.
2. Candidate views over **(station, arm pose)** pairs, collision-checked, with a cost of arm energy
   plus base motion.
3. Execute planned views on the simulated arm and base; train and compare against random,
   pre-defined, static-base and greedy planners with the reconstruction-ratio curves and AUC@VR,
   adding energy and reachability.
4. Mount the D435i on the real arm, calibrate it to the wrist, and repeat the grid on a real plant.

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
