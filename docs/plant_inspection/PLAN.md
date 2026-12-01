# Plan: SSL-Semantic-NBV on the Go2 + D1 arm

[Overview](README.md) · [Frontier](frontier.md) · [Species](species.md) · [Early stop](early_stop.md) ·
[Mobile base](mobile_base.md) · [Videos](videos.md) · [Equations](equations.md) ·
[Optimization](optimization.md) · [Sim health](sim_health.md) · [Docs index](../README.md)

**Goal.** Bring the target-aware next-best-view (NBV) method of Ci et al. to our arm: the D1-550
with a D435i on the claw, on a Go2 that can repark between views. Their method plans for a fixed
ABB arm; ours adds reachability, arm energy and a moving base.

**Reference.** J. Ci, K. Smoleňová, X. Wang, A. Streit, E. J. van Henten, G. Kootstra,
"SSL-Semantic-NBV: A Self-Supervised Learning-Based NBV for Target-Aware 3D Reconstruction in
Agricultural Robotics", IROS 2026. Code: <https://github.com/WUR-ABE/SSL-Semantic-NBV>
(GPL-3.0); data: <https://doi.org/10.4121/e3a3990d-ba37-4022-98c0-b53007cb4e6c>.

## Decisions (2026-12-01)

1. **Reimplement, do not copy.** Their code is GPL-3.0 and this repository is MIT
   ([LICENSE](../../LICENSE)). We reimplement the network and the planner from the paper and
   cite it; no file of theirs is copied into this repository. We read their repository only for
   the data layout, so our data can be compared with theirs.
2. **No pytorch3d.** Their network uses pytorch3d for one thing, the k-nearest-neighbour search in
   its Chamfer loss. Ours uses a plain PyTorch k-NN (`torch.cdist` + `topk`), so it runs in our
   environment (Python 3.10, current PyTorch) without their ROS Noetic / Python 3.8 /
   PyTorch 1.11 stack.
3. **Thursday's update: Phase 2 first.** The full implementation (Phases 1 and 3 to 6) waits.
   This week: the grid dataset in their layout (Phase 2) and a synthetic-lesion baseline for the
   disease step of the PI's whiteboard.

## Phases

| Phase | Work | Gate | Status |
|---|---|---|---|
| 0. Licence and scope | MIT `LICENSE`; reimplement, cite; Phase 2 first | decisions written | **done** (this page) |
| 1. Planner network | Reimplement the point-cloud IG network (PointNet features, self-attention, view-trajectory network) and the loss of the paper in PyTorch; k-NN without pytorch3d | a forward and a backward pass on a dummy cloud | waits |
| 2. Data bridge | Our Gazebo grid views written in their layout: per-view world-frame point clouds (xyz + rgb, 3 mm voxels), camera poses, the plant's ground-truth cloud from its mesh | the export passes a format check against their layout | **this week** |
| 3. Candidates and cost | Candidate views = collision-checked (station, arm pose) pairs; cost = arm energy + base move time | candidate list exported | waits |
| 4. Live control | The planner's chosen view executed by our MoveIt arm (and, later, a base move) instead of their camera teleport | 10 consecutive planned moves without an abort | waits |
| 5. Train and evaluate | One SSL-Semantic model and the SSL-NBV baseline on lettuce, against random, pre-defined, static-base and our greedy planner: R(n), AUC@VR (15 views), energy(n), with CIs | beats random and pre-defined | waits |
| 6. Dog + arm demo | The planner picks the station and the arm pose; runbook and a recorded run | one clean recorded run | waits |
| 7. Real robot | D435i on the arm, hand-eye calibration, bench capture, then on the dog | each step passes before the next | blocked on hardware |
| 8. Close-out | Results, citation, docs | merged to `main` | waits |

## Phase 2: the data layout (theirs, reproduced)

Their training and evaluation read, per plant `i` and plant pose:

```text
<root>/simulation/meshes/plant<i>.ply                                 the plant mesh
<root>/simulation/gt_pcd/plant<i>.pcd                                 200,000 points sampled uniformly on it
<root>/simulation/views/plant<i>/xyzr_<x>_<y>_<z>_<r>/pcd/pcd_<row>_<col>.npy   (1, N, 6) float32
<root>/simulation/views/plant<i>/xyzr_<x>_<y>_<z>_<r>/view/view_<row>_<col>.npy (7,)  float
```

- `pcd`: the view's point cloud in the **world frame**, columns x, y, z (m), r, g, b (0 to 1);
  only points closer than 1.5 m (camera depth), averaged into 3 mm voxels. An empty view is one
  zero point, `(1, 1, 6)`.
- `view`: the camera pose, position x, y, z and quaternion x, y, z, w.
- `xyzr_<x>_<y>_<z>_<r>`: the plant's offset (cm) and rotation; ours is `xyzr_0_0_0_0`.
- Their candidate views form a `rows × cols` grid. Ours is 3-D (3 x × 5 y × 4 z): **row = z index
  × 3 + x index (12 rows), col = y index (5 columns)**.

Our additions (their code ignores them): `viewpoints.npy` (12 × 5 × 7, every candidate's pose)
and `reachable.npy` (12 × 5, false where the arm cannot reach or execute the view; those views
are written as the empty cloud, so every file their loader expects exists).

The export: [`scripts/tools/plant_study/ssl_nbv_export.py`](../../scripts/tools/plant_study/ssl_nbv_export.py),
from the grid capture ([`data/grid_capture_baseline/`](../../data/grid_capture_baseline/README.md)).

## The lesion baseline (whiteboard step 3, prep)

Synthetic lesions on a random subset of the lettuce's leaves
([`gazebo/worlds/build_lesion_lettuce.py`](../../gazebo/worlds/build_lesion_lettuce.py)), a world
with healthy and diseased plants, and a two-class YOLO dataset (healthy / diseased). See
[`disease_baseline.md`](disease_baseline.md).
