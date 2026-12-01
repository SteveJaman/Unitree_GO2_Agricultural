# Grid capture baseline (Gazebo)

A regular 3-D grid of camera positions around the lettuce on the NFT 4-6 rack, one RGB image, one
depth map and the exact arm pose at each. The visual ground-truth baseline for the target-aware
next-best-view work. Made by [`scripts/nodes/grid_capture.py`](../../scripts/nodes/grid_capture.py),
run with [`scripts/runtime/run_grid_capture.sh`](../../scripts/runtime/run_grid_capture.sh).

## Result (2026-12-01)

| Status | Points | Meaning |
|---|---|---|
| CAPTURED | **33** | image, depth and pose saved |
| UNREACHABLE | **24** | no IK solution within the D1's joint limits (joint columns say UNREACHABLE) |
| EXEC_FAIL(-6) | **3** | IK and MoveIt planning succeeded, but the simulated arm's trajectory controller timed out in all 3 attempts |

Reachability map (rows: x = 0.35, 0.40, 0.45 m; columns: y = −0.20 … +0.20 m; C captured,
`.` unreachable, E execution failure):

```text
z = 0.65    z = 0.75    z = 0.85    z = 0.95
. . . . .   C C C C C   C C C C E   . . . . .      x = 0.35
C C . C C   C C C C C   . C C C E   . . . . .      x = 0.40
C C C C C   C C C C C   . C E C .   . . . . .      x = 0.45
```

The grid is wider than the arm's workspace: nothing at z = 0.95 m is reachable (the wrist cannot
look down at the plant from above), and the lowest row is reachable only at x ≥ 0.40.

## Files

- `img_x{x}_y{y}_z{z}_rgb.png`: 640 × 480, 8-bit RGB (git-ignored).
- `img_x{x}_y{y}_z{z}_depth.png`: 640 × 480, 16-bit grey, **millimetres**, 0 = no return. Aligned
  with the RGB (the same simulated sensor renders both). Read with PIL or `cv2.IMREAD_UNCHANGED`
  (git-ignored).
- `metadata.csv`: one row per grid point, in grid order, all 60 rows.

## Frame

x, y, z are the camera position in MoveIt's arm-base frame: origin on the ground under the arm
base, **x along the arm, towards the plant** (the dog parks tail-first), **y to the left** of x,
z up. The camera looks at the plant centroid, roll 0 first and ±30° about the optical axis only
when roll 0 has no solution (`roll_deg`). Intrinsics (all images): 640 × 480, horizontal field of
view 1.21 rad, fx = fy ≈ 462.8 px, principal point at the image centre (the simulated D435i).

The grid is anchored to the dog, not to the plant. The dog parks so that the plant centroid is
**0.80 m** from the arm base (`--d`), at z = 0.844 m; Gazebo's ground truth then gives the exact
centroid (`plant_x/y/z`, about (0.80, 0.00, 0.844)). Why 0.80 and not the plant at x = 0.40: at
x = 0.40 the camera would sit inside the plant. Of the stand-offs tried, 0.80 m kept the camera at
least 0.35 m from the centroid (a real D435i's minimum range is about 0.28 m) with 31 of the 60
points reachable by a roll-0 IK scan (the roll fallback gave 33 captured).

## Columns of `metadata.csv`

As specified: `image_name, x, y, z, joint_1 … joint_6, distance_to_plant_centroid`, then:

| Column | Meaning |
|---|---|
| `image_name` | `img_x{x}_y{y}_z{z}`, add `_rgb.png` / `_depth.png` |
| `x, y, z` | the commanded camera position (m) |
| `joint_1 … joint_6` | the measured joint angles at capture (rad), or UNREACHABLE |
| `distance_to_plant_centroid` | camera to plant centroid (m), Gazebo ground truth |
| `status` | CAPTURED, UNREACHABLE, COLLISION (IK solutions exist, all collide) or EXEC_FAIL(code) |
| `roll_deg` | camera roll about the optical axis (0, +30 or −30) |
| `achieved_x/y/z` | the camera position from the measured joints (forward kinematics) |
| `position_error_mm` | achieved minus commanded (captured points: mean 5.0 mm, max 8.4 mm) |
| `plant_x/y/z` | the plant centroid in the arm frame (ground truth) |
| `plan_s, exec_s, settle_s` | MoveIt planning time, execution time, settle time of the last attempt |
| `attempt` | the try that produced the row: 51 rows on the first, 6 on the second, 3 on the third (the three EXEC_FAIL rows) |

## Reproduce

```bash
./scripts/runtime/run_grid_capture.sh              # all 60 points, headless Gazebo
./scripts/runtime/run_grid_capture.sh --resume     # retry the failed points
```

Each point: IK and collision check, MoveIt plan and execute, settle (joint speed < 0.01 rad/s for
200 ms), a 0.3 s wait for a fresh frame, then the images. Points are visited in a snake order so
consecutive points are at most 14 cm apart.

## Limits

- Simulation only; the lettuce is a static mesh and the camera noise-free.
- `COLLISION` is checked against MoveIt's scene (the rack and plants as boxes and spheres), not
  against the leaves' fine geometry.
- Of the 33 captured views, several have the rack's channel edge in front of the plant: the
  camera is below the plant at the lower heights. That is part of the baseline.
