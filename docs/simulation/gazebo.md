# Gazebo Simulation: Go2 + D1

[← README](../../README.md) · [Docs index](../README.md) · [Unity sim](unity.md) · [Hydroponic trial](hydroponic_trial.md) · [Status](../status.md) · [Troubleshooting](../troubleshooting.md)

The simulation's files live in [`gazebo/`](../../gazebo/).

A Gazebo Harmonic simulation of the Unitree Go2 with the D1 arm on its back, in a
small field with raised beds and plants, plus a building with rooms for
exploration tests, or in an indoor research lab furnished with desks, chairs,
tables and shelves ([lab_office.md](lab_office.md)). The simulator stands in for the real
robot: the **unchanged** project scripts (`wifi_nav.sh`, `start_arm.sh`,
`d1_arm_control.py`, `d1_arm_calibration.py`, the explorer, `diag_arm.sh` …)
run against it.

```bash
./gazebo/setup_gazebo.sh                    # once: models + image + validation
./scripts/runtime/wifi_nav.sh --sim --arm   # the whole stack, simulated
```

Runs on the Ubuntu 22.04 workstation, next to the existing `go2-lidar3d`
container. Needs Docker and a desktop session (RViz and the Gazebo window). No
GPU required (software rendering works), but it is slow without one. The
real-time figures below were measured on the old 4-core VM.

---

## What is simulated

| Real system | Simulation |
|---|---|
| Jetson: Point-LIO → `/lidar3d/odom`, `/lidar3d/registered`, `/lidar3d/path` on DDS domain 64 | `sim_robot_bridge.py` publishes the same topics, same frames (`lidar3d_map`), from Gazebo |
| Leg joints from `/lf/lowstate` | `/joint_states` with a fixed standing pose |
| cmd_vel TCP server on Jetson :17999 (`go2_cmd_vel_tcp.py`) | Same 12-byte protocol on :17999 of this machine → Gazebo |
| Sport API walking | **Gliding base**: the body follows `/cmd_vel` (VelocityControl); legs hold a standing pose, no gait. The bridge also turns the base back to level (`--upright-gain`, default 2/s), so a knock can't leave it tilted. Feet and body are frictionless, so slow turns (0.1 rad/s) move it as commanded |
| Front camera | Gazebo camera → `/camera/image_raw` (no relay needed) |
| D1 arm over the wired `ARM_IFACE`, DDS domain 0, JSON on `rt/arm_Command` | `d1_arm_emulator.py` speaks the same protocol on interface `simarm0` and drives the Gazebo joints |

The laptop side is **the real one**: `wifi_nav.sh --sim` launches the same
`go2-session.sh start lidar3d-viz` (Nav2 + RViz) that `mapping.sh --3d --nav`
launches, pointed at this machine instead of the robot.

```text
 go2-lidar3d container (unchanged)            go2-sim container (this folder)
 ───────────────────────────────              ─────────────────────────────────
 Nav2 + RViz + explorer  ── DDS domain 64 ──► sim_robot_bridge.py ◄─ ros_gz_bridge ◄─ Gazebo
   go2_cmd_vel_tcp client ── TCP :17999 ────►   (cmd_vel server)                     │
 start_arm.sh / d1 scripts ─ DDS domain 0 ──► d1_arm_emulator.py ── gz-transport ────┘
                              on simarm0
```

## Models

`setup_gazebo.sh` downloads the official models into `gazebo/models/` (not in git):

| Model | Source | Notes |
|---|---|---|
| `go2_description` | [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros) `robots/go2_description`, commit `5994d4f`, BSD-3-Clause | URDF + DAE meshes |
| `d1_description` | Unitree D1 gripper-version package (`oss-global-cdn.unitree.com/…/90b2525b….zip`), SHA-256 checked | URDF + STL meshes, 6 joints + 2 fingers |
| `furniture/` | 3DGEMS models from the [Gazebo Models & Worlds Collection](https://github.com/leonhartyao/gazebo_models_worlds_collection), commit `cce115b`, GPL-3.0 (its `LICENSE` is copied next to them) | 15 furniture models for `lab_office` (`./gazebo/setup_gazebo.sh --furniture`) |
| `plants/` | 3DGEMS `plant_1`, `plant_2`, `plant_3` (same collection and commit, GPL-3.0; their Gazebo Classic material scripts are removed on download, Harmonic cannot read them) | Foliage for `plant_inspection` (`./gazebo/setup_gazebo.sh --plants`) |

`sim/build_model.py` combines them (run automatically at start):

- Go2 legs become fixed joints at a standing pose (trunk at ~0.29 m).
- The D1 is mounted on the trunk top (`SIM_D1_MOUNT`, default `0 0 0.057 0 0 3.14159`: facing the tail, as on the real dog).
- **The D1 URDF ships `effort=0 velocity=0` on every joint** (the controllers would
  apply no force); real limits are patched in.
- A virtual lidar is placed using the **same lidar mount the laptop uses**
  (`sensor_from_base` in go2-nav2-wifi `go2_nav2/config/lidar3d_robot_viz.yaml`,
  the file `go2_odom_tf` itself uses), so the laptop's `go2_odom_tf` recovers the
  exact body pose. `run_sim.sh` reads it at every start and passes it in
  `SIM_SENSOR_FROM_BASE` (set that variable to override); the file is also mounted
  for `build_model.py --sensor-yaml`. With the [lab fix](../navigation/lab_nav_fixes.md)
  applied, the lidar sits at the Go2 URDF mount (0.289, 0, −0.047 m). If the file
  is missing, the sim falls back to that same URDF mount and prints a warning. If
  the two differ, RViz shows the dog shifted, tilted or floating, and Nav2 plans
  from that wrong pose.

## Commands

```bash
./gazebo/setup_gazebo.sh            # models + image + gz sdf validation (re-run: --force)
./gazebo/run_sim.sh up              # start; waits for the first lidar frame
./gazebo/run_sim.sh status | logs | shell
./gazebo/run_sim.sh down            # stop; removes simarm0
./gazebo/test_sim.sh [--down]       # automated smoke test (topics, motion, arm)
./scripts/runtime/wifi_nav.sh --sim [--arm] [--no-explore]   # full stack
```

With `wifi_nav.sh --sim`, the simulator is started if needed and stopped on exit
(`SIM_KEEP=1` leaves it running). In RViz: set **2D Pose Estimate** at the robot,
then **Auto Explore: START** or a **2D Goal Pose**, as on the real robot.

Arm against the simulator (the arm "network" is `simarm0`, `192.168.123.51`, arm "at" `.100`):

```bash
export ARM_IFACE=simarm0 ARM_HOST_IP=192.168.123.51
./scripts/runtime/start_arm.sh read
./scripts/runtime/start_arm.sh fold
./scripts/runtime/start_arm.sh enable sleep 1 joint 0 20 sleep 3 feedback
```

`wifi_nav.sh --sim --arm` sets these variables for you. The arm scripts run on
the host, so the host needs `python3 -m pip install --user cyclonedds`.

## Settings

| Variable | Default | |
|---|---|---|
| `SIM_GUI` | `0` | `1` opens the Gazebo window. On the old 4-core VM the window slowed the sim to ~14 % of real time, so the robot crawled and goals timed out. `up` prints the real-time factor and warns below 0.8 |
| `SIM_RENDER_ENGINE` | `ogre2` | Use `ogre` if the window is black |
| `SIM_GL` | `auto` | `nvidia`, `intel` or `software`: who draws ([GPU rendering](gpu_rendering.md)) |
| `SIM_ARM` | `1` | Create `simarm0` and run the D1 emulator |
| `SIM_ARM_SUBNET` | `192.168.123` | Change if a real arm adapter already uses it |
| `SIM_LIDAR_HZ` | `5` | Lidar rate. Each scan is rendered in software and stalls physics: on the old 4-core VM 10 Hz ran the sim at 0.43× real time, 5 Hz at 0.85×. Nav2's costmap only needs a scan every 0.8 s |
| `SIM_CAMERA` | `1` | `0` drops the front camera (0.51× → 0.85× real time on the old 4-core VM). `wifi_nav.sh --sim --no-camera` sets it to 0 |
| `SIM_WORLD` | `agri_rooms` | `agri_rooms`: the field plus a building north of it (corridor, three rooms, doors). `agri_field`: the field only. `lab_office`: the furnished indoor lab ([lab_office.md](lab_office.md)). `hydroponic_station`: CropKing NFT 8-4 hydroponic rack in a greenhouse bay ([hydroponic_trial.md](hydroponic_trial.md)). `plant_inspection`: potted plants on a bench, for the plant detector ([plant_detection.md](../ai_and_vision/plant_detection.md)) |
| `SIM_SPAWN` | `-4.5 0 0` | Start pose `x y yaw` (headland west of the beds) |
| `SIM_D1_MOUNT` | `0 0 0.057 0 0 3.14159` | D1 pose on the trunk, `x y z roll pitch yaw` |
| `SIM_SENSOR_YAML` | `$NAV2_WIFI_DIR/go2_nav2/config/lidar3d_robot_viz.yaml` | File the lidar mount (`sensor_from_base`) is read from; must match the one the session's `go2_odom_tf` uses |
| `SIM_TIMEOUT` | `240` | Seconds to wait for the first lidar frame |
| `GO2_HOST_IP` | auto (the Wi-Fi interface, else the default-route interface, else `127.0.0.1`) | DDS address shared with `go2-lidar3d` |
| `SIM_SENSOR_FROM_BASE` | read from go2-nav2-wifi `lidar3d_robot_viz.yaml` | Lidar mount `x y z qx qy qz qw`; must match the laptop |
| `SIM_DRIFT_YAW` | `0` | Heading error added per radian turned (e.g. `0.02`). Tests drift tolerance |
| `SIM_DRIFT_SCALE` | `0` | Distance scale error (e.g. `0.03` = 3 % long) |
| `SIM_CONTACTS` | `0` | `1` puts a contact sensor on every robot link (the lumped Go2 body and legs, each D1 link) and the robot into the world file (Gazebo only sets up contact sensors of models loaded with the world, not spawned ones). Topics in `/tmp/sim-gen/contact_topics.txt`; `sim/contact_monitor.py` logs touches; used by `tests/sim_benchmark.py` |
| `SIM_MOVEIT` | `0` | `1` builds a MoveIt 2 workspace inside the container, xacros the D1-550 with `hardware:=gazebo end_effector:=camera`, and launches `demo.launch.py` on ROS domain 66 (`SIM_ARM_DOMAIN`). Requires `go2-sim-moveit:local` (`./gazebo/setup_gazebo.sh --moveit`) and `D1_ARM_DIR` pointing to the D1-550 description clone. Incompatible with `SIM_ARM=1` (the emulator). See [hydroponic_trial.md](hydroponic_trial.md) |
| `SIM_ARM_DOMAIN` | `66` | ROS domain for the MoveIt arm stack when `SIM_MOVEIT=1` |
| `SIM_WRIST_CAMERA` | `d405` | `SIM_MOVEIT=1` only: the wrist camera model. `d435i` is a RealSense D435i (640 × 480, 69°, 10 Hz), republished as `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw` and their `camera_info` like the real driver. See [plant_detection.md](../ai_and_vision/plant_detection.md) |
| `D1_ARM_DIR` | `~/files/unitree-D1-550-Robot-ARM` | Path to the JeewanthaSadaruwan/unitree-D1-550-Robot-ARM clone (MoveIt + Gazebo URDF and meshes) |

## Simulation differences

These are deliberate. They're listed so test results aren't over-read:

- **No gait.** Body sway, foot slip, stairs, and gait-induced lidar motion aren't simulated.
- **Perfect localization by default.** `/lidar3d/odom` is ground truth. Point-LIO
  startup jumps aren't simulated. To test how the explorer and Nav2 cope with
  drift, set `SIM_DRIFT_YAW` / `SIM_DRIFT_SCALE`: the reported pose then
  diverges from the truth and the lidar cloud is placed with the drifted pose,
  so walls smear and double as they do with real drift.
- **Lidar.** It's a level 360°×65° scanner (180×16 rays at 5 Hz, `SIM_LIDAR_HZ`), not the L1's hemispherical pattern.
- **D1 motion.**
  - Motion is rate-limited to 60°/s, or paced by `delay_ms`. The real controller's own profile is unknown.
  - **Release** holds the pose, because Gazebo joints can't go limp.
  - Motion commands sent before `enable` are acknowledged and ignored.
- **Gripper.** Protocol 0–65° maps to finger travel of 0–30 mm. That's an assumption.
- **Not simulated:** `wifi_mapping.sh` / `mapping.sh` themselves (they drive a real Jetson over SSH), the battery, and the hyperspectral camera.
- **3D twin:** `./scripts/runtime/wifi_3d_nav.sh --sim [--ai]` runs RTAB-Map, camera fusion, YOLO and the web dashboard (`http://localhost:3000`) against the simulated lidar and camera (horizontal FOV 68.75°). The battery manager stays idle (no `/lf/lowstate`). See [docs/ai_and_vision/3d_nav.md](../ai_and_vision/3d_nav.md).

## Troubleshooting

| Symptom | Fix |
|---|---|
| `image go2-sim:local missing` | `./gazebo/setup_gazebo.sh` |
| `no lidar frame after 240 s` | Software rendering is slow: `SIM_TIMEOUT=600`, or `SIM_GUI=0`, or `SIM_RENDER_ENGINE=ogre` |
| Robot crawls, explorer goals time out, Nav2 commands 0.3 m/s | Sim below real time (see the real-time factor from `up`). Nav2 runs on wall-clock time. Use `SIM_GUI=0` and close heavy apps |
| Gazebo window black or crashes | `SIM_RENDER_ENGINE=ogre ./gazebo/run_sim.sh up` |
| Gazebo crashes or draws garbage on the GPU | `SIM_GL=software ./gazebo/run_sim.sh up` |
| `<arm iface> already uses 192.168.123.x` | Real arm adapter is configured: unplug it, or `SIM_ARM_SUBNET=192.168.124` |
| Arm scripts: `DDS discovery failed` on `simarm0` | Check `ip link show simarm0` shows `MULTICAST,UP`. Then check `./gazebo/run_sim.sh logs` for `D1 ARM EMULATOR READY` |
| RViz dog tilted (~20°) and heading ~120° off in `--sim` | The sim and `go2_odom_tf` use different lidar mounts. Check that `./gazebo/run_sim.sh logs` says `sensor_from_base from /nav2_cfg/lidar3d_robot_viz.yaml`, then restart the sim (`./gazebo/run_sim.sh down`). `tf2_echo lidar3d_map base_link` should show roll and pitch at 0 |
| Headless (`SIM_GUI=0`): camera image black, LiDAR points all at the sensor | `ogre2` headless rendering fails on software GL: `SIM_RENDER_ENGINE=ogre` |
| `--sim` session stops right after start: `qt.qpa.xcb: could not connect to display :0`, then `lidar3d-viz: child exited` | `go2-lidar3d` was created without the X socket (`/tmp/.X11-unix` missing from `docker inspect go2-lidar3d`). Recreate it from its compose files: `docker rm -f go2-lidar3d`, then `cd ~/files/go2-nav2-wifi && GO2_HOST_IP=127.0.0.1 ./setup-lidar3d.sh --laptop` (or let the next session create it) |
| RViz shows no robot or cloud | `./gazebo/test_sim.sh` shows which topic is missing. The sim and the session must use the same `GO2_HOST_IP` |
| `D1 download checksum mismatch` | Unitree changed the file. Inspect it, then update `D1_SHA256` in `setup_gazebo.sh` |

## Files

| File | Role |
|---|---|
| `setup_gazebo.sh` | One-time: download models, build image, validate |
| `run_sim.sh` | Start/stop the sim container and the `simarm0` interface |
| `test_sim.sh` | Smoke test using the real `go2-lidar3d` container and arm scripts |
| `docker/Dockerfile` | `go2-sim:local`: ROS 2 Humble + Gazebo Harmonic + `ros-humble-ros-gzharmonic` |
| `sim/start_inside.sh` | Container entry: model, Gazebo, spawn, bridges, emulator |
| `sim/build_model.py` | Go2 + D1 → `go2_d1.urdf` + `sim_params.json` (stdlib only) |
| `sim/sim_robot_bridge.py` | The "Jetson": robot topics + cmd_vel TCP server |
| `sim/d1_arm_emulator.py` | The "D1 controller": JSON-over-DDS protocol → Gazebo joints |
| `sim/contact_monitor.py` | With `SIM_CONTACTS=1`: logs every contact between the robot and anything but the floor (JSON lines), for `tests/sim_benchmark.py` |
| `sim/bridge.yaml` | `ros_gz_bridge` topic map |
| `worlds/agri_field.sdf` | 12 × 8 m field, three planted beds, walls, crates |
| `worlds/agri_rooms.sdf` | Generated: the field + a 12 × 7 m building through a doorway in the field's north wall. A 2 m corridor, three 4 × 5 m rooms with 1.2 m doors (room 2 ↔ 3 too), crates, a workbench, an alcove. 1.2 m walls hide each room until the robot looks in |
| `worlds/build_rooms_world.py` | Writes `agri_rooms.sdf` from `agri_field.sdf`. Edit the layout there and rerun |
| `worlds/lab_office.sdf`, `lab_office.json` | Generated: the 14 × 11 m indoor lab (7 rooms off a corridor, 53 furniture pieces, 2.7 m ceiling); the JSON holds rooms, footprints and tour goals for the analysis |
| `worlds/build_lab_world.py` | Writes both from the layout tables in it, after checking every room and tour goal is reachable. `--plan PNG` draws the floor plan |
| `worlds/render_world.sh` | Renders a world with Gazebo for the docs: a cutaway overview and a view from inside (`docs/images/lab_office/world_*.png`) |
| `worlds/hydroponic_station.sdf`, `.json` | Generated: CropKing NFT 8-4 greenhouse bay (8 × 6 m); the JSON holds the target plant, waypoint, planning-scene objects |
| `worlds/build_hydroponic_world.py` | Writes the hydroponic station SDF and JSON |
| `worlds/plant_inspection.sdf`, `.json` | Generated: a room with a bench of potted plants behind the robot's spawn, for the plant detector; the JSON holds the plant positions. Needs `./gazebo/setup_gazebo.sh --plants` |
| `worlds/build_plant_inspection_world.py` | Writes both; `--download` fetches the foliage models into `models/plants/` |
| `docker/Dockerfile.moveit` | `go2-sim-moveit:local`: MoveIt 2, ros2_control, gz_ros2_control (0.7.21, built from source for Harmonic) |
| `tests/hydroponic_trial.py` | Orchestrator: starts the sim, waits for Nav2 + MoveIt, runs `full_mission_test.py`, collects results |
| `src/d1_moveit_config/` | MoveIt 2 config: URDF xacro, SRDF, launch, ros2_control, D1-550 arm macro, mission test, report |

## Exploration world

For a furnished indoor test (desks, chairs, tables, shelves, cluttered but
navigable), use `SIM_WORLD=lab_office`: see [lab_office.md](lab_office.md),
with the hybrid vs omni results.

![lab_office in Gazebo: cutaway from above the south-west corner](../images/lab_office/world_overview.png)

*`lab_office` rendered by Gazebo. Cutaway view: ceiling removed and walls cut
to 0.9 m for the picture (in the sim they reach the 2.7 m ceiling). Front:
break room (sofa, café table) and storage; middle: corridor, workshop
(pallet, cart) and office; back: open office, lab, conference room.*

![Inside the open office at head height](../images/lab_office/world_inside.png)

*Inside the open office, with full walls and ceiling: the island desk, a
bookshelf, chairs and the cubicle wall (right). The furniture is untextured
because Gazebo Harmonic does not read the models' Gazebo Classic material
scripts; the lidar sees the shapes all the same. Both images:
`./gazebo/worlds/render_world.sh lab_office docs/images/lab_office`.*

The open field is mapped from the spawn point in one scan, so the frontier
explorer reports "Exploration complete" after two or three goals. The default
`agri_rooms` world adds space that is only visible from inside: a corridor
and three rooms behind 1.2 m walls, entered through a doorway in the field's
north wall (x = -4). The whole site is 12 × 15 m, so it stays inside Nav2's
30 × 30 m rolling global costmap wherever the robot is, and mapped space is
not forgotten and explored again.

```bash
./scripts/runtime/wifi_nav.sh --sim --host-ip 127.0.0.1 --no-camera
# RViz: Auto Explore: START
SIM_WORLD=agri_field ./scripts/runtime/wifi_nav.sh --sim ...   # field only
```

First run (2026-10-24, `--no-camera`, 5 Hz lidar): the robot went through the
doorway, into the corridor and all three rooms in about 2 minutes (27.5 m).
Of 6 goals, 5 were reached and 1 was aborted by Nav2 at the room 3 door. Then
it reported "Exploration complete" with every area mapped (room 2 at 98 %,
the rest of the workbench's shadow).

The sim needs a desktop session even without the Gazebo window. The server
renders the lidar through `$DISPLAY`. `--headless-rendering` (EGL, used only
when there is no display) returns empty lidar scans on software GL (no GPU driver),
so Nav2 gets no map.

Explorer settings, results and the known "stuck next to a crate" case:
[docs/navigation/explorer.md](../navigation/explorer.md).

`run_sim.sh up` does nothing if the sim is already running. Run
`./gazebo/run_sim.sh down` first when you switch worlds.
