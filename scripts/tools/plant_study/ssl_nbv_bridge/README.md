# SSL-Semantic-NBV bridge (GPL-3.0)

Runs SSL-Semantic-NBV's next-best-view planner (Ci et al., IROS 2026,
[github.com/WUR-ABE/SSL-Semantic-NBV](https://github.com/WUR-ABE/SSL-Semantic-NBV)) on our arm:
the D1-550 on the Go2, in Gazebo. Results and the method:
[docs/simulation/nbv_trials.md](../../../../docs/simulation/nbv_trials.md).

## Licence

The files in this folder are **GPL-3.0-or-later**, unlike the rest of the repository (MIT). They
import SSL-Semantic-NBV's code (GPL-3.0) at run time. Nothing of theirs is copied here: their
clone stays outside this repository and is imported as it is. The rest of the repository talks to
this folder only through files (`semantic_nbv_node.py --policy ssl_voxel` writes requests, and
`ssl_voxel_server.py` answers them), so it stays MIT.

## Setup

```bash
git clone https://github.com/WUR-ABE/SSL-Semantic-NBV ~/files/ext/SSL-Semantic-NBV   # tested at d3062ae
pip install --user pytransform3d                                                   # their voxel grid needs it
```

Nothing else is needed: no ROS 1, no catkin build, no checkpoints. Their ROS-1-only helpers (RViz
markers, `geometry_msgs` poses) are replaced by no-op stand-ins at import. Their `T_from_rot_trans`
is re-implemented: it is the same four-line 4 × 4 matrix. The planner runs on the host GPU (about
3.2 GB at 640 × 480, 128 samples per ray).

## Use

```bash
./scripts/runtime/run_semantic_nbv.sh --policies "ssl_voxel semantic predefined random" --trials 10
```

The runner starts `ssl_voxel_server.py` next to the YOLO detector. The server's docstring has the
protocol and the frame conventions.
