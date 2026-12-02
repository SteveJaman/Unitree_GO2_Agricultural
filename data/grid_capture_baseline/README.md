# Grid capture baseline (Gazebo)

A regular 3-D grid of camera positions around the lettuce on the NFT 4-6 rack, one RGB image, one
depth map and the exact arm pose at each, plus the plant's ground-truth point cloud. The visual
baseline for the target-aware next-best-view work ([plan](../../docs/plant_inspection/PLAN.md)).
Made by [`scripts/nodes/grid_capture.py`](../../scripts/nodes/grid_capture.py), run with
[`scripts/runtime/run_grid_capture.sh`](../../scripts/runtime/run_grid_capture.sh), exported for
SSL-Semantic-NBV by [`ssl_nbv_export.py`](../../scripts/tools/plant_study/ssl_nbv_export.py).

## Result (2026-12-01, second run: with the camera's world pose)

| Status | Points | Meaning |
|---|---|---|
| CAPTURED | **32** | image, depth and pose saved |
| UNREACHABLE | **26** | no IK solution within the D1's joint limits (joint columns say UNREACHABLE) |
| EXEC_FAIL(-6) | **2** | IK and MoveIt planning succeeded, but the simulated arm's trajectory controller timed out in all 3 attempts |

Reachability map (rows: x = 0.35, 0.40, 0.45 m; columns: y = −0.20 … +0.20 m; C captured,
`.` unreachable, E execution failure):

```text
z = 0.65    z = 0.75    z = 0.85    z = 0.95
. . . . .   C C C C C   C C C C E   . . . . .      x = 0.35
. C . C .   C C C C C   . C C C E   . . . . .      x = 0.40
C C C C C   C C C C C   . C C C .   . . . . .      x = 0.45
```

The grid is wider than the arm's workspace: nothing at z = 0.95 m is reachable (the wrist cannot
look down at the plant from above), and the lowest row only partly. The edges of the reachable
set move a little between runs (the first run captured 33, this one 32): the IK starts from the
previous point's joints, so a borderline point can solve in one run and not the next.

Sample views (centre, far left, highest reachable):
[`grid_capture_samples.jpg`](../../docs/plant_inspection/figures/grid_capture_samples.jpg).

## Other species (`species/<species>/`)

The same grid on the basil, spinach, strawberry and tomato racks
(`run_grid_capture.sh --world cropking_nft46_<species>`, 2026-12-01). The layout is the same; only
`metadata.csv` is committed. Basil: 28 captured; spinach: 28; strawberry: 29; tomato: 31 (its
centroid is 0.25 m higher, so the cameras look up and five z = 0.95 m points become reachable).
All views, with their orientation:
[report §5.5.1](../../docs/simulation/arm_image_capture_report.md).

## Files

- `img_x{x}_y{y}_z{z}_rgb.png`: 640 × 480, 8-bit RGB (git-ignored).
- `img_x{x}_y{y}_z{z}_depth.png`: 640 × 480, 16-bit grey, **millimetres**, 0 = no return. Aligned
  with the RGB (the same simulated sensor renders both). Read with PIL or `cv2.IMREAD_UNCHANGED`
  (git-ignored).
- `metadata.csv`: one row per grid point, in grid order, all 60 rows (committed).
- `ssl_nbv/`: the same views in the SSL-Semantic-NBV layout (below; git-ignored, 32 MB, except
  `ssl_nbv/export_report.json`).

## Frame

x, y, z are the camera position in MoveIt's arm-base frame: origin on the ground under the arm
base, **x along the arm, towards the plant** (the dog parks tail-first), **y to the left** of x,
z up. The camera looks at the plant centroid, roll 0 first and ±30° about the optical axis only
when roll 0 has no solution (`roll_deg`: 30 views at 0, 2 rolled). Intrinsics (all images):
640 × 480, horizontal field of view 1.21 rad, fx = fy ≈ 462.8 px, principal point at the image
centre (the simulated D435i).

The grid is anchored to the dog, not to the plant. The dog parks so that the plant centroid is
**0.80 m** from the arm base (`--d`), at z = 0.844 m; Gazebo's ground truth then gives the exact
centroid (`plant_x/y/z`, about (0.79, 0.00, 0.844)). Why 0.80 and not the plant at x = 0.40: at
x = 0.40 the camera would sit inside the plant. Of the stand-offs tried, 0.80 m kept the camera at
least 0.34 m from the centroid (a real D435i's minimum range is about 0.28 m) with the most points
reachable.

## Columns of `metadata.csv`

As specified: `image_name, x, y, z, joint_1 … joint_6, distance_to_plant_centroid`, then:

| Column | Meaning |
|---|---|
| `image_name` | `img_x{x}_y{y}_z{z}`, add `_rgb.png` / `_depth.png` |
| `x, y, z` | the commanded camera position (m), arm frame |
| `joint_1 … joint_6` | the measured joint angles at capture (rad), or UNREACHABLE |
| `distance_to_plant_centroid` | camera to plant centroid (m), Gazebo ground truth (0.34-0.49 m) |
| `status` | CAPTURED, UNREACHABLE, COLLISION (IK solutions exist, all collide) or EXEC_FAIL(code) |
| `roll_deg` | camera roll about the optical axis (0, +30 or −30) |
| `achieved_x/y/z` | the camera position from the measured joints (forward kinematics), arm frame |
| `position_error_mm` | achieved minus commanded (captured points: mean 4.7 mm, max 9.5 mm) |
| `plant_x/y/z` | the plant centroid in the arm frame (ground truth) |
| `plan_s, exec_s, settle_s` | MoveIt planning time, execution time, settle time of the last attempt |
| `attempt` | the try that produced the row: 52 rows on the first, 5 on the second, 3 on the third |
| `cam_world_x/y/z`, `cam_world_qx/qy/qz/qw` | camera_link's pose in the Gazebo world frame (x out of the lens) |
| `dog_x, dog_y, dog_yaw` | the parked dog in the world frame (yaw in rad) |

## SSL-Semantic-NBV export (`ssl_nbv/`)

The layout their training and evaluation read (details and the reasoning in
[PLAN.md](../../docs/plant_inspection/PLAN.md)):

```text
ssl_nbv/simulation/meshes/plant1.ply                                 the lettuce mesh, world frame
ssl_nbv/simulation/gt_pcd/plant1.pcd                                 200,000 points sampled on it
ssl_nbv/simulation/views/plant1/xyzr_0_0_0_0/pcd/pcd_<row>_<col>.npy   (1, N, 6) float32: x y z (world) r g b (0-1)
ssl_nbv/simulation/views/plant1/xyzr_0_0_0_0/view/view_<row>_<col>.npy (7,): camera x y z qx qy qz qw
ssl_nbv/simulation/views/plant1/xyzr_0_0_0_0/viewpoints.npy          (12, 5, 7) every candidate's pose
ssl_nbv/simulation/views/plant1/xyzr_0_0_0_0/reachable.npy           (12, 5) captured or not
```

Row = z index × 3 + x index, col = y index (the centre point x 0.40, y 0, z 0.75 is `4_2`). Each
captured view's cloud is its depth back-projected, cut at 1.5 m and averaged into 3 mm voxels.
Views not captured are one zero point, as their code writes an empty view.

Checks ([`export_report.json`](ssl_nbv/export_report.json)): no format problems in the 60 views;
the points near the plant are a median **6.0 mm** from the ground-truth cloud (about 72 % within
1 cm), so the depth, the intrinsics, the camera poses and the mesh placement agree.

## Reproduce

```bash
./scripts/runtime/run_grid_capture.sh                    # all 60 points, headless Gazebo (about 10 min)
./scripts/runtime/run_grid_capture.sh --resume           # retry the failed points
python3 scripts/tools/plant_study/ssl_nbv_export.py      # -> ssl_nbv/ (about 4 min)
```

Each point: IK and collision check, MoveIt plan and execute, settle (joint speed < 0.01 rad/s for
200 ms), a 0.3 s wait for a fresh frame, then the images. Points are visited in a snake order so
consecutive points are at most 14 cm apart.

## Limits

- Simulation only; the lettuce is a static mesh and the camera noise-free.
- `COLLISION` is checked against MoveIt's scene (the rack and plants as boxes and spheres), not
  against the leaves' fine geometry.
- Several captured views have the rack's channel edge in front of the plant: the camera is below
  the plant at the lower heights. That is part of the baseline.
- One plant, one plant pose (`xyzr_0_0_0_0`). Their training uses many plants and poses; more
  plants and yaws are Phase 5 work.
