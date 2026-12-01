# Development

[← README](../../README.md) · [Docs index](../README.md) · [Scripts](scripts.md) · [Status](../status.md) · [Roadmap](../roadmap.md)

Repository layout, lint hooks, archived code and external projects.

---

## Repository Structure

> Code blocks can't contain clickable links. Use the [Documentation](../../README.md#documentation)
> section above, or browse the folders directly on GitHub.

```text
Unitree_GO2_Agricultural/
├── README.md
├── LICENSE
├── .gitignore
├── .gitattributes
├── .clang-format                     # C++ style for the RViz plugin
├── .pre-commit-config.yaml           # ruff, shellcheck, clang-format, markdownlint
├── config/
│   ├── README.md
│   ├── camera/                       # front_camera.yaml (calibration), sim_front_camera.yaml
│   ├── detection/object_detection.yaml # plant detector parameters
│   ├── nav2/go2_omni.yaml            # --omni: MPPI Omni + omni lattice settings
│   ├── foxglove_layout.json          # Foxglove layout (3D twin + camera), --foxglove
│   ├── tour.rviz                     # RViz layout (camera, path, costmap, waypoint panel)
│   └── semantic_locations.json       # named points from --save-location (created on first save)
├── docs/
│   ├── README.md                     # docs index
│   ├── status.md                     # current state: what works on the robot, in sim, open items
│   ├── changelog.md                  # session-by-session notes, newest first
│   ├── verification_checklist.md     # robot test checklist and session plan
│   ├── roadmap.md                    # milestones
│   ├── architecture.md               # scope, data flow, network / DDS
│   ├── troubleshooting.md            # problems, fixes, collision tuning
│   ├── setup/
│   │   ├── setup.md                  # one-time setup, everyday commands, flags
│   │   ├── scripts.md                # scripts reference
│   │   └── development.md            # this file
│   ├── navigation/
│   │   ├── explorer.md               # frontier explorer: run, goal choice, parameters, fixes, results
│   │   ├── drive_modes.md            # --drive hybrid | diff | omni, stuck recovery
│   │   ├── locomotion_comparison.md  # drive-mode trials (sim), how to test on the dog
│   │   ├── drift_and_shudder.md      # pose drift / shudder investigation
│   │   ├── voxel_costmap.md          # --voxel: 3D VoxelLayer + front-camera fusion
│   │   ├── tour.md                   # waypoint mode setup
│   │   └── lab_nav_fixes.md          # lab fixes for upstream go2-nav2-wifi
│   ├── ai_and_vision/
│   │   ├── 3d_nav.md                 # 3D digital twin (RTAB-Map, web dashboard, AI, survey, --resume)
│   │   ├── camera.md                 # live camera setup
│   │   ├── camera_lidar_fusion.md    # camera calibration + LiDAR overlay check, --fusion
│   │   ├── realsense.md              # RealSense D435i on the Go2 (boot service, topics)
│   │   └── plant_detection.md        # YOLO + 3D boxes on the arm camera (go2-lidar3d, robot, Gazebo)
│   ├── hardware/
│   │   ├── d1_arm.md                 # D1 arm runbook: direct control, Wi-Fi, Teach & Playback, MoveIt 2
│   │   └── traversability_handoff.md # traversability on the real dog: measurements, checks, flags
│   ├── simulation/
│   │   ├── gazebo.md                 # Gazebo Harmonic: Go2 + D1
│   │   ├── lab_office.md             # furnished indoor lab: drive-mode trials
│   │   ├── hydroponic_trial.md       # MoveIt 2 + Nav2 mission at a hydroponic rack
│   │   ├── traversability_sim.md     # traversability: height bands, gait, backstop, semantic layer
│   │   └── unity.md                  # CMU Unity sim: explorer + Nav2
│   └── images/                       # figures used by the docs
├── scripts/
│   ├── runtime/                      # shell entry points
│   │   ├── wifi_nav.sh               # main orchestrator
│   │   ├── wifi_3d_nav.sh            # the one command: wifi_nav.sh + 3D twin + AI + autonomous survey, --manual, --resume
│   │   ├── wifi_mapping.sh           # mapping-only wrapper
│   │   ├── start_rtabmap.sh          # older manual RTAB-Map launcher
│   │   ├── start_arm.sh              # D1-T arm entry point (preflight, fold, control)
│   │   ├── arm_moveit.sh             # MoveIt 2 for the arm on mock hardware, --inspect demo
│   │   ├── plant_detection.sh        # plant detector in go2-lidar3d (plant_detection_host.sh: host venv)
│   │   ├── sim_explore.sh            # CMU Unity sim + go2_nav2 + explorer, on the host
│   │   └── go2_net.sh                # shared IP detection / robot discovery
│   ├── nodes/                        # ROS 2 Python nodes
│   │   ├── frontier_explorer.py      # custom explorer
│   │   ├── go2_camera_relay.py       # camera bridge
│   │   ├── go2_floor_filter.py       # floor-plane filter
│   │   ├── go2_click_to_goal.py      # dashboard click -> Nav2 goal
│   │   ├── go2_teleop.py             # dashboard Drive pad -> gentle /cmd_vel
│   │   ├── go2_camera_info.py        # camera_info for the Go2 camera
│   │   ├── battery_manager.py        # AI (default): low battery -> dock
│   │   ├── vlm_reasoning_node.py     # AI (default): Ollama llava -> /vlm_decision; BLOCKED -> dock
│   │   ├── auto_localize.py          # AI (default)/--resume: /initialpose at the dock
│   │   ├── save_location.py          # --save-location: named points
│   │   ├── d1_arm_control.py         # D1-T arm control (chain CLI, lift, sweep)
│   │   ├── d1_arm_calibration.py     # D1-T folded-pose calibration
│   │   └── direct_test_movement.py   # small safe arm movement test
│   ├── robot/                        # run ON the robot (copied by wifi_nav.sh)
│   │   ├── go2_camera_wifi.{sh,py}   # front camera JPEG -> Wi-Fi DDS
│   │   ├── arm_bridge_wifi.{sh,py}   # D1 arm on the Go2 <-> laptop over TCP
│   │   └── unitree_arm/              # ArmString msg package the bridge is built with
│   ├── debug/                        # debugging aids
│   │   ├── debug_dashboard.py        # debug page on :3001 (why the dog isn't moving)
│   │   ├── go2_debug_probe.py        # its probe inside go2-lidar3d
│   │   └── go2_link_watch.py         # [link] warnings when the dog's data stops (every session)
│   └── tools/                        # diagnostics and setup helpers
│       ├── auto_walk.sh
│       ├── preflight.sh
│       ├── campus_session.sh
│       ├── tune_costmap.sh
│       ├── verify_costmap.sh
│       ├── save_rviz_config.sh
│       ├── export_tour.py
│       ├── add-yolo-costmap-source.sh # YOLO obstacles -> Nav2 costmap (automatic unless --no-ai)
│       ├── apply-lab-nav-fixes.sh    # one-time upstream go2-nav2-wifi fixes
│       ├── diag_arm.sh               # D1 arm diagnostic
│       └── calibrate_arm.py          # D1 arm per-joint offset calibration
├── gazebo/                           # Gazebo simulation (Go2 + D1), see docs/simulation/gazebo.md
│   ├── setup_gazebo.sh / run_sim.sh / test_sim.sh
│   ├── docker/Dockerfile             # go2-sim:local (Humble + Gazebo Harmonic)
│   ├── sim/                          # model builder, robot bridge, D1 emulator
│   ├── worlds/agri_field.sdf
│   └── models/                       # downloaded Unitree models (not in git)
├── twin/                             # go2-3d container for wifi_3d_nav.sh
│   ├── docker/Dockerfile             # go2-3d:local (Humble + RTAB-Map + rosbridge + CPU PyTorch + YOLO11s + dashboard build)
│   ├── start_inside.sh               # starts rosbridge, dashboard server, click-to-goal, rooms, survey, camera TF/info, RTAB-Map, YOLO, VLM; saves DB on stop
│   ├── yolo_node.py                  # YOLO11s detections -> /yolo/* and 3D obstacles
│   ├── nodes/
│   │   ├── image_compressor.py       # JPEG camera copies for the dashboard
│   │   └── room_segmentation_node.py # costmap -> rooms, names/merges -> config/semantic_rooms.json
│   ├── survey_manager.py             # autonomous survey: explore, rooms, visit + name each, report, dock
│   └── webapp/                       # web dashboard: React + three.js (Vite), full-screen map + glass UI, :3000
│       ├── src/Go2Model.jsx          # Unitree Go2 model, leg joints from /joint_states
│       ├── src/ros/cloudWorker.js    # point cloud decoding + voxels in a Web Worker
│       ├── src/ros/quality.js        # performance mode (software renderer detection)
│       └── public/go2/               # decimated go2_description meshes (build_go2_model.py)
├── src/
│   ├── go2_explore_panel/            # RViz panel with Auto Explore toggle
│   ├── d1_moveit_config/             # MoveIt 2 for the D1 on the Go2 (arm_moveit.sh), inspect_plant.py
│   ├── go2_sim_bridge/               # CMU Unity sim adapter + launch (sim_explore.sh)
│   ├── go2_vlm/                      # VLM answers -> Nav2 keepout mask + speed limit
│   ├── d1_active_perception/         # orbit_scanner: camera sweep around a plant (MoveIt)
│   ├── object_detection_rgbd/        # YOLOv5 + depth -> 2D and 3D detections (plant_detection.sh)
│   ├── semantic_traversability_layer/ # Nav2 plugins: HeightBandLayer, SemanticCostmapLayer
│   ├── go2_semantic_msgs/            # SemanticObstacle(Array) messages
│   └── legged_mppi_critic/           # MPPI StepOverCritic (builds in the go2-3d image)
└── tests/                            # manual tests and mocks
    ├── test_explore.sh / test_goal_cli.sh  # explorer and Nav2 goal checks
    ├── rgbd_test.py                  # RealSense depth + colour check
    ├── test_arm_tracker_pure.py      # RealSense -> YOLO -> D1 arm tracking experiment
    ├── mock_sim.py                   # fake robot + D1 arm for the dashboard (mock_arm_twin.sh)
    ├── test_*.py                     # unit tests (fusion, labeller, clusterer, gait backend, leg gait)
    ├── traversability/               # Gazebo traversability trials and analysis (run_all.sh, analyze.py)
    └── tools/                        # go2-nav2-wifi patch tests on a mock + live costmap checks
```

Folders: [`config/`](../../config/) · [`docs/`](../) · [`scripts/`](../../scripts/) · [`twin/`](../../twin/) · [`src/go2_explore_panel/`](../../src/go2_explore_panel/) · [`scripts/debug/`](../../scripts/debug/) · [`tests/`](../../tests/)

---

## ROS packages in the nav container

Nav2 and RViz run in the `go2-lidar3d` container, whose workspace `/ws` is
`~/files/go2-nav2-wifi/ws` on the host. It only mounts go2-nav2-wifi's own
`go2_nav2` and `go2_description`, so three packages from this repo's
[`src/`](../../src/) are **copied** into `/ws/src` and built there:

| Package | Used by |
|---|---|
| `go2_explore_panel` | RViz "Auto Explore" START / STOP panel |
| `go2_semantic_msgs` | Messages for the semantic layer |
| `semantic_traversability_layer` | `HeightBandLayer`, `SemanticCostmapLayer` (`--semantic`) |

[`sync_ws_packages.sh`](../../scripts/tools/sync_ws_packages.sh) does the copy
and the `colcon build`. It keeps a hash of each package's files and redoes only
the packages that changed (a message change also rebuilds the layer).

**When an edit takes effect:** `wifi_nav.sh` (and so `wifi_3d_nav.sh`) runs the
sync at the start of every session, so an edit to these packages is built by
the next session. Save, stop the session (Ctrl+C), start it again. A running
Nav2 or RViz never picks up a rebuilt plugin; it must restart. To build without
a session, with the container running:

```bash
./scripts/tools/sync_ws_packages.sh           # build what changed
./scripts/tools/sync_ws_packages.sh --check   # only report
./scripts/tools/sync_ws_packages.sh --force   # rebuild all three
```

Edit these packages in this repo, never in `~/files/go2-nav2-wifi/ws/src/`:
the copies there are replaced by the next sync. Python nodes under
[`scripts/nodes/`](../../scripts/nodes/) need none of this; the sessions run
them from this repo or copy them in at start.

Not synced: `legged_mppi_critic` (the MPPI step-over critic). It is only used by
the Gazebo trials, which run it from a separate colcon workspace built with the
`go2-3d:local` image (`MPPI_WS`, default `~/files/ws_mppi`; see
[`tests/traversability/run_all.sh`](../../tests/traversability/run_all.sh)).

---

## Lint and format

Lint and format checks run automatically on `git commit` once pre-commit is
installed:

```bash
pip install pre-commit
pre-commit install
pre-commit run --all-files    # first-time baseline
```

Hooks cover: Python (ruff), shell (shellcheck), C++ (clang-format), Markdown
(markdownlint), and general hygiene (trailing whitespace, EOF newline, large
files). To skip once: `git commit --no-verify`.

The current state is in [docs/status.md](../status.md); session notes in [docs/changelog.md](../changelog.md).

The Markdown rules are in [`.markdownlint.jsonc`](../../.markdownlint.jsonc).
Lint the docs by hand with:

```bash
npx markdownlint-cli2 README.md "docs/*.md"
```

---

## Legacy

Earlier work based on the CMU `autonomy_stack_go2` running over Ethernet was
kept in `cmu-legacy/` until 2026-11-01, then removed: it was not part of the
active pipeline. It stays in the git history (`git log -- cmu-legacy`;
`git show <commit>:cmu-legacy/README.md`). Its one live piece, the dashboard
mock `mock_sim.py`, is now [`tests/mock_sim.py`](../../tests/mock_sim.py). The
Unity simulation lives on in [`src/go2_sim_bridge`](../../src/go2_sim_bridge/).

---

## External Dependencies

| Project | Purpose |
|---|---|
| [`dancher00/go2-nav2-wifi`](https://github.com/dancher00/go2-nav2-wifi) | SLAM (Point-LIO) + Nav2 + Wi-Fi relay |
| [`IliaLarchenko/object_detection_rgbd`](https://github.com/IliaLarchenko/object_detection_rgbd) | The RGB-D object detection node in `src/object_detection_rgbd` (Apache-2.0), adapted for Humble, custom weights and `Detection3DArray` |
| [`ultralytics/yolov5`](https://github.com/ultralytics/yolov5) | YOLOv5 code and `yolov5s.pt`, fetched through `torch.hub` by `detection_setup.sh` (AGPL-3.0) |
| [RTAB-Map](https://github.com/introlab/rtabmap_ros) | Dense 3D mapping in the `go2-3d` container (`ros-humble-rtabmap-ros`) |
| [three.js](https://threejs.org) / [React Three Fiber](https://github.com/pmndrs/react-three-fiber) / [roslib](https://github.com/RobotWebTools/roslibjs) / [rosbridge](https://github.com/RobotWebTools/rosbridge_suite) | Web dashboard (`twin/webapp`) |
| [Foxglove](https://foxglove.dev) / [`foxglove_bridge`](https://github.com/foxglove/ros-foxglove-bridge) | Alternative 3D visualization (`--foxglove`); [Lichtblick](https://github.com/lichtblick-suite/lichtblick) works too |
| [`cyclonedds`](https://pypi.org/project/cyclonedds/) | Python DDS bindings used by the D1-T arm scripts (`python3 -m pip install --user cyclonedds` on the host) |
| [`ruckig`](https://pypi.org/project/ruckig/) | Jerk-limited (S-curve) trajectories for `play_arm.py` (`python3 -m pip install --user ruckig` on the host; not needed on the Go2) |
| [`JeewanthaSadaruwan/unitree-D1-550-Robot-ARM`](https://github.com/JeewanthaSadaruwan/unitree-D1-550-Robot-ARM) | Reference only: ideas behind an earlier smooth-motion version of the arm control (reimplemented, no code copied) |
