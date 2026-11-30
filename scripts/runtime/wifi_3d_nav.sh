#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# wifi_3d_nav.sh
#
# 3D "digital twin" session: the normal wifi_nav.sh session (relay,
# Point-LIO, Nav2, RViz, explorer, camera), plus a separate go2-3d container:
#   * RTAB-Map            dense 3D map of the run, saved to a .db file;
#                         coloured from the Go2 camera when it publishes
#   * Web dashboard       http://<host IP>:3000 (or http://localhost:3000 on this computer) (React + three.js, twin/webapp):
#                         3D map, robot, plan, camera, battery, click-to-go,
#                         over rosbridge ws://<host IP>:9090
#   * go2_click_to_goal   a point clicked in the dashboard becomes a Nav2 goal
#   * battery monitor     /battery_state (in go2-lidar3d)
#   * rooms + survey      room segmentation; the autonomous survey (explore,
#                         rooms, visit + name each, report, dock)
# and the AI (on by default, --no-ai turns it off):
#   * YOLO11s             camera detections -> /yolo/detections, /yolo/obstacles
#   * VLM (Ollama llava)  camera view -> /vlm_decision (HYDROPONIC/BLOCKED/CLEAR)
#   * battery dock        < 15 %: pause the explorer, go to the dock (map
#                         origin); explorer blocked until 20 %
#
# ONE COMMAND: with the dog standing at the dock,
#   ./scripts/runtime/wifi_3d_nav.sh
# builds (or refreshes) the go2-3d image when needed, starts Ollama and pulls
# the VLM model, starts the session, localizes at the dock, and runs the
# autonomous survey with no user input: the dog maps the area, splits it into
# rooms, names each, writes config/survey_report.json and returns to the dock.
#
# Obstacles: --voxel makes Nav2's obstacle layer a 3D VoxelLayer on the self-filtered
# LiDAR (scripts/tools/nav2_voxel_layer.py); with --camera-obstacles the front camera's
# LiDAR-scaled depth feeds the same voxel grid (camera + LiDAR fusion).
#
# Drive mode: hybrid by default (forward-facing Nav2; steps back or sideways
# only to get unstuck). --omni (MPPI: also reverses and sidesteps while
# driving), --diff or --drive diff|hybrid|omni pick another, as in wifi_nav.sh.
#
# Traversability: step over low items instead of detouring
# (docs/simulation/traversability_sim.md, docs/hardware/traversability_handoff.md).
# Three gates; the dog's feet are commanded only with all three:
#   --semantic   costmap layout (local: obstacle, height band 0.12/0.22 m, semantic;
#                global: obstacle, semantic; add-traversability-layers.sh edits the
#                external go2-nav2-wifi repo) and the traversability nodes in go2-lidar3d
#                (traversability_nodes.sh): LiDAR low-object clusters, gait supervisor
#                (/gait/command) and, with a camera calibration, YOLO -> 3D boxes ->
#                VLM labels (qwen2.5vl, scripts/config/ollama.yaml) -> semantic layer.
#                --sim: the Gazebo legs follow /gait/command (SIM_GAIT=1). Robot without
#                --hardware: gait decisions are logged only. Without --semantic the
#                layout is undone.
#   --hardware   (requires --semantic, not with --sim) gait supervisor backend
#                sport_client with scripts/config/hardware.yaml, still dry_run: logs
#                "[DRY_RUN] would send FootRaiseHeight(...)"
#   --send-gait  (requires --hardware) dry_run false: FootRaiseHeight reaches the legs.
#   --step-over-crawl [dry|align|crawl]  (requires --semantic) step OVER low objects on the
#                path with the low-level crawl (scripts/nodes/step_over_coordinator.py,
#                scripts/robot/step_over_crawl.py): dry (default) only logs which objects it
#                would step over; align pauses Nav2 and lines the dog up, no crawl; crawl
#                (real dog only) also runs the crawl on the dog, then resumes the goal.
#                docs/hardware/step_over_crawl.md.
#                Pre-session checks and the staged rollout: traversability_handoff.md.
# On exit the gait is set back to NORMAL before the nodes stop.
#
# wifi_nav.sh runs unchanged and every option not listed below is passed to
# it (--robot-ip, --sim, ...). RTAB-Map lives in its own container so the
# wifi_nav.sh teardown never kills it before it saves.
#
# Usage:
#   ./scripts/runtime/wifi_3d_nav.sh                 # everything: AI + unattended survey
#   ./scripts/runtime/wifi_3d_nav.sh --manual        # AI on, but you start/steer (dashboard Auto Survey, Auto Explore, clicks)
#   ./scripts/runtime/wifi_3d_nav.sh --no-explore    # click-to-go only (no explorer, so no survey)
#   ./scripts/runtime/wifi_3d_nav.sh --no-ai         # 3D map only: no YOLO, VLM or battery docking
#   ./scripts/runtime/wifi_3d_nav.sh --no-yolo       # leave one AI node out (also --no-vlm, --no-battery,
#                                                    #   --no-inspect, --no-periscope)
#   ./scripts/runtime/wifi_3d_nav.sh --wrist-camera  # D1 wrist camera mounted: its depth cloud
#                                                    #   (/wrist_camera/depth/points) marks the costmap
#                      The AI also: adds /yolo/obstacles to the Nav2 costmap config
#                      (add-yolo-costmap-source.sh), VLM BLOCKED -> pause + dock,
#                      and auto-localization at the dock.
#   ./scripts/runtime/wifi_3d_nav.sh --no-localize   # no /initialpose at start
#   ./scripts/runtime/wifi_3d_nav.sh --no-build      # never build the image by itself (offline)
#   ./scripts/runtime/wifi_3d_nav.sh --resume        # continue the newest map (after a battery swap)
#   ./scripts/runtime/wifi_3d_nav.sh --save-location # (2nd terminal) label clicked points
#   ./scripts/runtime/wifi_3d_nav.sh --lidar-only    # no camera fusion (no YOLO/VLM)
#   ./scripts/runtime/wifi_3d_nav.sh --camera        # require the Go2 camera
#   ./scripts/runtime/wifi_3d_nav.sh --fusion        # calibrated camera instead: undistorted,
#                                                    #   coloured map, /camera/lidar_overlay check
#   ./scripts/runtime/wifi_3d_nav.sh --camera-obstacles  # + camera depth (LiDAR-scaled)
#                                                    #   as Nav2 obstacles: glass, legs
#   ./scripts/runtime/wifi_3d_nav.sh --voxel         # 3D VoxelLayer obstacle layer (with
#                                                    #   --camera-obstacles: camera + LiDAR voxels)
#   ./scripts/runtime/wifi_3d_nav.sh --semantic      # traversability: height bands, gait, VLM labels
#   ./scripts/runtime/wifi_3d_nav.sh --semantic --hardware               # + sport_client backend, dry_run
#   ./scripts/runtime/wifi_3d_nav.sh --semantic --hardware --send-gait   # + foot lift sent to the dog
#   ./scripts/runtime/wifi_3d_nav.sh --avoid         # + the dog's own obstacle avoidance (the remote's
#                                                    #   Free Avoid: slows/steers for what is ahead;
#                                                    #   forward only). Fall recovery is always on
#                                                    #   (GO2_SPORT_AUTO_RECOVERY=0 turns it off)
#   ./scripts/runtime/wifi_3d_nav.sh --sim --world lab_office --semantic --manual
#                                                    # Gazebo lab world, traversability, goals
#                                                    #   from RViz 2D Goal Pose / dashboard
#   ./scripts/runtime/wifi_3d_nav.sh --rgbd          # RealSense colour/depth instead
#   ./scripts/runtime/wifi_3d_nav.sh --foxglove      # also foxglove_bridge :8765 (alternative viewer)
#   ./scripts/runtime/wifi_3d_nav.sh --no-web        # rosbridge only, no dashboard server
#   ./scripts/runtime/wifi_3d_nav.sh --no-bridge     # RTAB-Map only (no dashboard)
#   ./scripts/runtime/wifi_3d_nav.sh --export [DB]   # newest (or DB) -> PLY
#   ./scripts/runtime/wifi_3d_nav.sh --export --mesh # + solid Poisson mesh <db>_mesh.ply (dashboard "Mesh")
#   ./scripts/runtime/wifi_3d_nav.sh --view          # dashboard + saved meshes only, no robot (presentations)
#   ./scripts/runtime/wifi_3d_nav.sh --stop          # stop go2-3d, save DB
#   ./scripts/runtime/wifi_3d_nav.sh --build         # rebuild the image now
#   ./scripts/runtime/wifi_3d_nav.sh --verbose       # print everything (default: only progress,
#                                                    #   warnings, fixes and problems; all of it
#                                                    #   is in ws/log/3d/boot.log either way)
#   ./scripts/runtime/wifi_3d_nav.sh --no-hub        # no go2_hub.py: go2-3d serves the dashboard
#                                                    #   itself, without System / Settings
#   ./scripts/runtime/wifi_3d_nav.sh --sim --world NAME  # Gazebo world (gazebo/worlds/NAME.sdf:
#                                                    #   agri_rooms default, lab_office,
#                                                    #   cluttered_items, ...); spawn from NAME.json
#
# The dashboard (go2_hub.py, port 3000) starts first, before the image check
# and the session: Map, System (health, "why isn't it moving?", every log,
# debug report) and Settings (collision threshold, speed: live; changes need
# the session code printed at start, #code= in the dashboard address).
#   (--ai and --survey are the defaults now; still accepted.)
#
# Environment:
#   TWIN_WEB_PORT=3000  TWIN_ROSBRIDGE_PORT=9090  TWIN_FOXGLOVE_PORT=8765
#   TWIN_ARM=1          D1 arm in the dashboard + /d1_arm/command (orbit, scan, periscope)
#                       (arm_state_bridge.py; 0 = off)
#   TWIN_CLOUD_TOPIC=/lidar3d/registered
#   TWIN_RGB_TOPIC=/camera/image_raw   TWIN_CAMERA_WAIT=180 (s, camera auto-detect)
#   TWIN_CAMERA_TF="0.327 0 0.043 -1.5708 0 -1.5708"  base_link -> camera optical
#                                      frame (x y z yaw pitch roll; "none" = skip)
#   TWIN_CAMERA_HFOV_DEG=120 (68.75 with --sim)        approximate intrinsics
#   TWIN_CAMERA_INFO_FILE=config/camera/front_camera.yaml       (--fusion, --camera-obstacles; with
#                            --sim: config/camera/sim_front_camera.yaml)
#   TWIN_YOLO_MODEL=/opt/yolo/yolo11s.pt  TWIN_YOLO_RATE=2  TWIN_YOLO_CLASSES=chair,...|all
#   TWIN_VLM_URL=http://localhost:11434/api/generate  TWIN_VLM_MODEL=llava:7b  TWIN_VLM_PERIOD=5
#   TWIN_BATTERY_LOW=15  TWIN_BATTERY_RESUME=20  TWIN_DOCK="0 0 0" (x y yaw in lidar3d_map)
#   GO2_VLM_MAX_GB=4  unload the VLM model when Ollama's llama-server holds more (GO2_VLM_GUARD=0: off)
#   TWIN_VLM_ACT=1 (0 = VLM only reports)  TWIN_VLM_CONFIRM=2 (BLOCKED answers in a row)
#   TWIN_TELEOP=1 (dashboard Drive pad; 0 = off)
#   TWIN_RELAX_COSTMAP=1 (relax-costmap.sh at start: clear stray LiDAR marks, faster
#                    inflation decay; 0 = leave the costmap config alone)
#   TWIN_ROOMS=1 (room segmentation)  TWIN_ROOM_DOOR_WIDTH=0.9  TWIN_ROOM_MIN_AREA=1.5
#   TWIN_SURVEY=1 (survey node)  TWIN_SURVEY_AUTO=1 (start it unattended; --manual = 0)
#   TWIN_AUTO_BUILD=1 (build a missing/outdated image; --no-build = 0)
#   TWIN_DEPTH_TOPIC / TWIN_CAMINFO_TOPIC                       (--rgbd)
#   TWIN_MAP_FRAME=lidar3d_map   TWIN_BASE_FRAME=base_link
#   TWIN_RTAB_ARGS="--Grid/CellSize 0.1"   extra RTAB-Map parameters
#   TWIN_EXPORT_ARGS="--voxel 0.02"        extra rtabmap-export options (--export)
#   TWIN_MESH_TRIANGLES=300000  TWIN_MESH_ARGS="--depth 10 --trim 0.08"   (--mesh)
#   TWIN_DB_DIR=$NAV2_WIFI_DIR/ws/maps/rtabmap   TWIN_LOG_DIR=$NAV2_WIFI_DIR/ws/log/3d
#   TWIN_START_TIMEOUT=600   TWIN_STOP_TIMEOUT=60 (seconds RTAB-Map gets to save)
#   TWIN_NODE_SETTLE=10      seconds the session's go2_odom_tf must be up before its
#                            DDS settings are copied (it is restarted once at start)
#   Traversability (--semantic):
#   TRAV_CAMERA=1            0 = LiDAR only (clusters + costmap backstop; no YOLO, boxes, VLM).
#                            The camera path needs the calibration (TWIN_CAMERA_INFO_FILE,
#                            default config/camera/front_camera.yaml; --sim: sim_front_camera.yaml)
#                            and is skipped without it
#   TRAV_VLM=1               0 = no VLM labels (boxes, gait and the protected classes only)
#   TRAV_PROTECTED_FILE=scripts/config/protected_classes.yaml   classes never touched (AVOID)
#   TRAV_OLLAMA_URL=http://localhost:11434 (WSL --sim: the Windows host, the default gateway)
#   TRAV_SDK_IFACE=          network interface for unitree_sdk2py (--hardware)
#   Logs: $NAV2_WIFI_DIR/ws/log/3d/traversability/ (gait.log, clusterer.log, fusion.log, vlm.log, ...)
# ---------------------------------------------------------------------------
set -eo pipefail

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
REPO_DIR="$( cd "${SCRIPT_DIR}/../.." &> /dev/null && pwd )"
NODES_DIR="${REPO_DIR}/scripts/nodes"
TWIN_DIR="${REPO_DIR}/twin"
WIFI_NAV="${SCRIPT_DIR}/wifi_nav.sh"

# --- Configuration ---------------------------------------------------------
NAV2_WIFI_DIR="${NAV2_WIFI_DIR:-$HOME/files/go2-nav2-wifi}"
CONTAINER_NAME="${CONTAINER_NAME:-go2-lidar3d}"
TWIN_CONTAINER="${TWIN_CONTAINER:-go2-3d}"
TWIN_IMAGE="${TWIN_IMAGE:-go2-3d:local}"
TWIN_DB_DIR="${TWIN_DB_DIR:-${NAV2_WIFI_DIR}/ws/maps/rtabmap}"
TWIN_LOG_DIR="${TWIN_LOG_DIR:-${NAV2_WIFI_DIR}/ws/log/3d}"
TWIN_START_TIMEOUT="${TWIN_START_TIMEOUT:-600}"   # a session that rebuilds go2-lidar3d took 5 min (2026-11-11)
TWIN_STOP_TIMEOUT="${TWIN_STOP_TIMEOUT:-60}"
TWIN_NODE_SETTLE="${TWIN_NODE_SETTLE:-10}"
TWIN_CLOUD_TOPIC="${TWIN_CLOUD_TOPIC:-/lidar3d/registered}"
TWIN_MAP_FRAME="${TWIN_MAP_FRAME:-lidar3d_map}"
TWIN_BASE_FRAME="${TWIN_BASE_FRAME:-base_link}"
TWIN_CAMERA_WAIT="${TWIN_CAMERA_WAIT:-180}"

# --- Parse args ------------------------------------------------------------
ACTION="run"
TWIN_MODE="auto"
TWIN_CAMERA_OBSTACLES=0
TWIN_VOXEL=0           # --voxel: 3D VoxelLayer obstacle layer (nav2_voxel_layer.py)
TWIN_ROSBRIDGE="1"
TWIN_WEB="1"
TWIN_FOXGLOVE="0"
AI="true"            # one-and-done: YOLO + VLM + battery dock unless --no-ai
SURVEY_AUTO="1"      # ... and the unattended survey unless --manual
NO_AI=()
RESUME="false"
TRAV_SEMANTIC="false"   # --semantic   traversability costmap layout (add-traversability-layers.sh)
TRAV_HARDWARE="false"   # --hardware   sport_client backend armed, still dry_run
TRAV_SEND_GAIT="false"  # --send-gait  dry_run false
TRAV_CRAWL="off"        # --step-over-crawl [dry|align|crawl]
SIM="false"
EXPORT_DB=""
PASSTHRU=()
DRIVE="${GO2_DRIVE:-hybrid}"

while [ $# -gt 0 ]; do
    case "$1" in
        --rgbd)       TWIN_MODE="rgbd" ;;
        --lidar-only) TWIN_MODE="lidar" ;;
        --camera)     TWIN_MODE="camera" ;;
        --fusion)     TWIN_MODE="fusion" ;;
        --camera-obstacles) TWIN_CAMERA_OBSTACLES=1 ;;
        --voxel)      TWIN_VOXEL=1 ;;
        --ai|--survey) ;;  # the defaults now (kept for old command lines)
        --no-ai)      AI="false" ;;
        --manual)     SURVEY_AUTO="0" ;;
        --no-build)   TWIN_AUTO_BUILD="0" ;;
        --verbose)    VERBOSE=1 ;;
        --no-hub)     TWIN_HUB=0 ;;
        --no-explore|--plan|--nav)
                      SURVEY_AUTO="0"; PASSTHRU+=("$1") ;;   # no explorer: nothing for the survey to drive
        --wrist-camera) TWIN_WRIST_CAMERA=1 ;;
        --no-yolo|--no-vlm|--no-battery|--no-inspect|--no-periscope)
                      NO_AI+=("${1#--no-}") ;;
        --resume)     RESUME="true" ;;
        --no-localize) NO_LOCALIZE="true" ;;
        --save-location) ACTION="save-location" ;;
        --sim)        SIM="true"; PASSTHRU+=("$1") ;;
        --foxglove)   TWIN_FOXGLOVE="1" ;;
        --rosbridge)  ;;   # rosbridge is always on now (kept for old command lines)
        --no-web)     TWIN_WEB="0" ;;
        --no-bridge)  TWIN_ROSBRIDGE="0"; TWIN_WEB="0"; TWIN_FOXGLOVE="0" ;;
        --build)      ACTION="build" ;;
        --stop)       ACTION="stop" ;;
        --export)     ACTION="export"
                      if [ -n "${2:-}" ] && [ "${2#-}" = "$2" ]; then EXPORT_DB="$2"; shift; fi ;;
        --mesh)       MESH="true" ;;
        --view)       ACTION="view" ;;
        --check|--clean|--setup-ssh|--sync-clock)
                      ACTION="passthru"; PASSTHRU+=("$1") ;;
        --host-ip|--robot-ip|--iface)
                      PASSTHRU+=("$1")
                      if [ $# -ge 2 ]; then PASSTHRU+=("$2"); shift; fi ;;
        --drive)      DRIVE="${2:-}"; [ $# -ge 2 ] && shift ;;
        --diff|--hybrid|--omni) DRIVE="${1#--}" ;;
        --semantic)   TRAV_SEMANTIC="true" ;;
        --avoid)      export GO2_SPORT_AVOID=1 ;;
        --hardware)   TRAV_HARDWARE="true" ;;
        --send-gait)  TRAV_SEND_GAIT="true" ;;
        --step-over-crawl)
            case "${2:-}" in dry|align|crawl) TRAV_CRAWL="$2"; shift ;; *) TRAV_CRAWL="dry" ;; esac ;;
        --world)      SIM_WORLD_ARG="${2:-}"; [ $# -ge 2 ] && shift ;;
        -h|--help)    awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 0 ;;
        *)            PASSTHRU+=("$1") ;;
    esac
    shift
done

# --- Gazebo world (--sim --world NAME) ------------------------------------------
# run_sim.sh reads SIM_WORLD / SIM_SPAWN; the spawn comes from the world's truth file.
if [ -n "${SIM_WORLD_ARG:-}" ]; then
    [ "${SIM}" = "true" ] || { echo "[wifi_3d_nav] ERROR: --world needs --sim" >&2; exit 2; }
    [ -f "${REPO_DIR}/gazebo/worlds/${SIM_WORLD_ARG}.sdf" ] || {
        echo "[wifi_3d_nav] ERROR: --world ${SIM_WORLD_ARG}: gazebo/worlds/${SIM_WORLD_ARG}.sdf not found" >&2; exit 2; }
    export SIM_WORLD="${SIM_WORLD_ARG}"
    if [ -z "${SIM_SPAWN:-}" ] && [ -f "${REPO_DIR}/gazebo/worlds/${SIM_WORLD}.json" ]; then
        SIM_SPAWN="$(python3 -c 'import json,sys; s=json.load(open(sys.argv[1])).get("spawn"); print(*s) if s else None' \
            "${REPO_DIR}/gazebo/worlds/${SIM_WORLD}.json" 2>/dev/null || true)"
        [ -n "${SIM_SPAWN}" ] && export SIM_SPAWN || unset SIM_SPAWN
    fi
fi

# --- Traversability flags (docs/hardware/traversability_handoff.md) ---------------
# Three gates, each doing one thing; reaching the dog's legs needs all three:
#   --semantic   costmap layout (scripts/tools/add-traversability-layers.sh on the external
#                go2-nav2-wifi repo; a session without it runs the --undo) and the
#                traversability nodes (traversability_nodes.sh in go2-lidar3d)
#   --hardware   gait supervisor uses the sport_client backend with
#                scripts/config/hardware.yaml: enable_hardware_backend true (requires --semantic)
#   --send-gait  dry_run false: gait commands reach FootRaiseHeight (requires --hardware)
TRAV_HW_CONFIG="${REPO_DIR}/scripts/config/hardware.yaml"
GAIT_ENABLE_HARDWARE="false"
GAIT_DRY_RUN="true"
if [ "${TRAV_HARDWARE}" = "true" ] && [ "${TRAV_SEMANTIC}" != "true" ]; then
    echo "[wifi_3d_nav] ERROR: --hardware requires --semantic (the gait supervisor only runs with the traversability stack)" >&2
    exit 2
fi
if [ "${TRAV_HARDWARE}" = "true" ] && [ "${SIM}" = "true" ]; then
    echo "[wifi_3d_nav] ERROR: --hardware is for the real dog; in --sim the Gazebo legs follow /gait/command" >&2
    exit 2
fi
if [ "${TRAV_SEND_GAIT}" = "true" ] && [ "${TRAV_HARDWARE}" != "true" ]; then
    echo "[wifi_3d_nav] ERROR: --send-gait requires --hardware (dry_run false only means something with the sport_client backend)" >&2
    exit 2
fi
if [ "${TRAV_CRAWL}" != "off" ] && [ "${TRAV_SEMANTIC}" != "true" ]; then
    echo "[wifi_3d_nav] ERROR: --step-over-crawl requires --semantic (it steps over the objects the traversability nodes measure)" >&2
    exit 2
fi
if [ "${TRAV_CRAWL}" = "crawl" ] && [ "${SIM}" = "true" ] && [ "${SIM_GAIT:-1}" = "0" ]; then
    echo "[wifi_3d_nav] ERROR: --sim --step-over-crawl crawl replays the crawl on the sim's legs: needs SIM_GAIT=1" >&2
    exit 2
fi
if [ "${TRAV_CRAWL}" = "crawl" ] && [ "${SIM}" != "true" ]; then
    echo "[wifi_3d_nav] [WARN] --step-over-crawl crawl: the dog leaves sport mode and crawls over objects on its path" \
         "(Unitree's balance OFF while it does). Someone by the dog with the remote (docs/hardware/step_over_crawl.md)." >&2
fi
export TRAV_CRAWL
if [ "${TRAV_HARDWARE}" = "true" ]; then
    [ -f "${TRAV_HW_CONFIG}" ] || { echo "[wifi_3d_nav] ERROR: ${TRAV_HW_CONFIG} not found" >&2; exit 2; }
    GAIT_ENABLE_HARDWARE="true"
fi
[ "${TRAV_SEND_GAIT}" = "true" ] && GAIT_DRY_RUN="false"
export TRAV_HW_CONFIG GAIT_ENABLE_HARDWARE GAIT_DRY_RUN
echo "[wifi_3d_nav] semantic=${TRAV_SEMANTIC} hardware=${GAIT_ENABLE_HARDWARE} dry_run=${GAIT_DRY_RUN}$( \
    [ "${TRAV_HARDWARE}" = "true" ] && echo " config=${TRAV_HW_CONFIG}")"
if [ "${TRAV_SEND_GAIT}" = "true" ]; then
    echo "[wifi_3d_nav] [WARN] --send-gait: the gait supervisor will command FootRaiseHeight on the dog." \
         "First session: dog on a stand or held (docs/hardware/traversability_handoff.md)." >&2
fi
# The Gazebo legs follow /gait/command only with the sim's gait bridge.
[ "${TRAV_SEMANTIC}" = "true" ] && [ "${SIM}" = "true" ] && export SIM_GAIT="${SIM_GAIT:-1}"

# Drive: hybrid by default. Nav2 drives forward-facing like a differential
# robot (the LiDAR looks where the dog walks); stepping back or sideways
# happens only to get unstuck (go2_stuck_recovery.py) and from the Drive pad.
# omni (MPPI) also reverses and sidesteps while driving; in the sim it explored
# worse (docs/navigation/locomotion_comparison.md). wifi_nav.sh does the rest.
case "${DRIVE}" in
    diff|hybrid|omni) ;;
    *) echo "[3d] ERROR: --drive must be diff, hybrid or omni (got '${DRIVE}')" >&2; exit 2 ;;
esac
export GO2_DRIVE="${DRIVE}"
PASSTHRU+=(--drive "${DRIVE}")

# --ai turns the AI nodes on; --no-yolo / --no-vlm / --no-battery / --no-inspect win.
# inspect: inspection_mission.py (dashboard Inspect: walk to a 3D point, IK-aim the arm at it).
ai_default() { [ "${AI}" = "true" ] && [[ " ${NO_AI[*]} " != *" $1 "* ]] && echo 1 || echo 0; }
TWIN_YOLO="${TWIN_YOLO:-$(ai_default yolo)}"
TWIN_VLM="${TWIN_VLM:-$(ai_default vlm)}"
TWIN_BATTERY="${TWIN_BATTERY:-$(ai_default battery)}"
TWIN_INSPECT="${TWIN_INSPECT:-$(ai_default inspect)}"
TWIN_PERISCOPE="${TWIN_PERISCOPE:-$(ai_default periscope)}"
TWIN_WRIST_CAMERA="${TWIN_WRIST_CAMERA:-0}"
TWIN_ARM="${TWIN_ARM:-1}"
TWIN_BATTERY_LOW="${TWIN_BATTERY_LOW:-15}"
TWIN_BATTERY_RESUME="${TWIN_BATTERY_RESUME:-20}"
TWIN_DOCK="${TWIN_DOCK:-0 0 0}"
TWIN_VLM_ACT="${TWIN_VLM_ACT:-1}"
TWIN_VLM_CONFIRM="${TWIN_VLM_CONFIRM:-2}"
# Zero-touch localization at the dock whenever --ai or --resume is used.
if { [ "${AI}" = "true" ] || [ "${RESUME}" = "true" ]; } && [ "${NO_LOCALIZE:-false}" != "true" ]; then
    TWIN_AUTOLOCALIZE="${TWIN_AUTOLOCALIZE:-1}"
fi
TWIN_AUTOLOCALIZE="${TWIN_AUTOLOCALIZE:-0}"
TWIN_SURVEY_AUTO="${TWIN_SURVEY_AUTO:-${SURVEY_AUTO}}"
TWIN_AUTO_BUILD="${TWIN_AUTO_BUILD:-1}"
TWIN_HUB="${TWIN_HUB:-1}"
VERBOSE="${VERBOSE:-0}"
BOOT_LOG="${TWIN_LOG_DIR}/boot.log"
BOOT_STATUS="${TWIN_LOG_DIR}/boot_status.jsonl"

# No camera relay: nothing to wait for in auto mode.
[[ " ${PASSTHRU[*]} " == *" --no-camera "* ]] && [ "${TWIN_MODE}" = auto ] && TWIN_MODE="lidar"
if [ "${TWIN_MODE}" = rgbd ]; then
    TWIN_RGB_TOPIC="${TWIN_RGB_TOPIC:-/camera/color/image_raw}"
else
    TWIN_RGB_TOPIC="${TWIN_RGB_TOPIC:-/camera/image_raw}"
fi
# Gazebo camera: horizontal_fov 1.2 rad (gazebo/sim/build_model.py).
[ "${SIM}" = "true" ] && TWIN_CAMERA_HFOV_DEG="${TWIN_CAMERA_HFOV_DEG:-68.75}"
TWIN_CAMERA_HFOV_DEG="${TWIN_CAMERA_HFOV_DEG:-120}"

TWIN_WEB_PORT="${TWIN_WEB_PORT:-3000}"
TWIN_MESH_TRIANGLES="${TWIN_MESH_TRIANGLES:-300000}"   # browser-friendly (60 fps)
[ "${MESH:-false}" = "true" ] && [ "${ACTION}" = "run" ] && ACTION="export"
TWIN_ROSBRIDGE_PORT="${TWIN_ROSBRIDGE_PORT:-9090}"
TWIN_FOXGLOVE_PORT="${TWIN_FOXGLOVE_PORT:-8765}"

# ===========================================================================
# Helpers
# ===========================================================================
CUR_STAGE=""
die() {
    echo "ERROR: $*" >&2
    if [ -n "${CUR_STAGE}" ]; then
        boot_stage "${CUR_STAGE}" fail "$*"
        sleep 3   # the dashboard shows the failure before the hub stops
    fi
    stop_hub; end_quiet_terminal
    exit 1
}

twin_running()  { docker ps    --format '{{.Names}}' 2>/dev/null | grep -x "${TWIN_CONTAINER}" >/dev/null; }
twin_exists()   { docker ps -a --format '{{.Names}}' 2>/dev/null | grep -x "${TWIN_CONTAINER}" >/dev/null; }
image_present() { docker image inspect "${TWIN_IMAGE}" >/dev/null 2>&1; }

check_docker() {
    command -v docker >/dev/null 2>&1 || die "docker not found."
    docker ps >/dev/null 2>&1 || die "cannot talk to Docker daemon. Try: newgrp docker"
}

# --- Start-up progress for the dashboard and the terminal -------------------
# boot_stage <checks|image|session|twin> <run|ok|warn|fail> <detail>: one JSON
# line per change in BOOT_STATUS; go2_hub.py shows them (plus the live session).
boot_stage() {
    local d="${3//\\/\\\\}"; d="${d//\"/\\\"}"
    printf '{"t": %s, "stage": "%s", "state": "%s", "detail": "%s"}\n' "$(date +%s)" "$1" "$2" "$d" >> "${BOOT_STATUS}"
}
boot_say() { echo "[BOOT] $*"; }   # always reaches the terminal (boot_filter.awk)

# Start-up phases in the terminal: "[PROGRESS n/N] ..." always passes boot_filter.awk
# (and is in boot.log). N is 6 with --semantic (its own phase), else 5.
PROGRESS_TOTAL=5
P_TRAV=""
P_TWIN=5
progress() { echo "[PROGRESS $1/${PROGRESS_TOTAL}] $2"; }
# While waiting: on a terminal, one spinner line redrawn every second on fd 3 (the
# real terminal, past the filter and not in boot.log); boot_filter.awk clears it
# before printing a line. Elsewhere (--verbose, or output piped into a file), a
# "still waiting" line every 10 s instead.
SPIN_TTY=0
spin() {   # spin <step> <what> <seconds waited>
    if [ "${SPIN_TTY}" = 1 ]; then
        local frames='|/-\'
        printf '\r\033[K[PROGRESS %s/%s] %s %s %ss' "$1" "${PROGRESS_TOTAL}" "$2" "${frames:$(( $3 % 4 )):1}" "$3" >&3
    elif [ "$3" -gt 0 ] && [ $(( $3 % 10 )) = 0 ]; then
        progress "$1" "$2 (still working, $3 s)"
    fi
}
spin_clear() { [ "${SPIN_TTY}" = 1 ] && printf '\r\033[K' >&3; return 0; }

# Quiet terminal: everything goes to BOOT_LOG, the terminal shows progress,
# warnings with their fixes and PROBLEM boxes (scripts/runtime/boot_filter.awk).
# The filter ignores Ctrl+C, so shutdown messages still get through. Prompts
# (SSH / sudo passwords) talk to the terminal directly and are not affected.
FILTER_PID=""
quiet_terminal() {
    exec 3>&1
    : > "${BOOT_LOG}"
    if [ "${VERBOSE}" = 1 ]; then
        exec > >(trap '' INT TERM; exec tee -a "${BOOT_LOG}") 2>&1
    else
        # mawk (Ubuntu's awk) reads a pipe in blocks: without -W interactive a line waited
        # in its buffer until more output came, and the terminal sat silent for 30-60 s.
        local awk_opts=()
        awk -W version 2>&1 | grep -q mawk && awk_opts=(-W interactive)
        # TTY=1: the filter clears the progress spinner's line before each line it prints.
        exec > >(trap '' INT TERM; exec awk "${awk_opts[@]}" -v LOGFILE="${BOOT_LOG}" \
            -v TTY="$( [ -t 3 ] && echo 1 || echo 0 )" -f "${SCRIPT_DIR}/boot_filter.awk") 2>&1
        [ -t 3 ] && SPIN_TTY=1
    fi
    FILTER_PID=$!
}
end_quiet_terminal() {
    [ -n "${FILTER_PID}" ] || return 0
    exec 1>&3 2>&3
    for _ in $(seq 1 20); do kill -0 "${FILTER_PID}" 2>/dev/null || break; sleep 0.1; done
}

# go2_hub.py: the dashboard and its System / Settings tabs, on port 3000 from
# the start (before the image check), so the page shows the start-up itself.
HUB_PID=""
HUB_CODE=""
start_hub() {
    [ "${TWIN_HUB}" = 1 ] && [ "${TWIN_WEB}" = 1 ] || return 0
    if ! command -v python3 >/dev/null 2>&1; then
        echo "[hub] WARN: python3 not found: no dashboard hub (go2-3d serves the dashboard later)"
        return 0
    fi
    if (exec 9<>"/dev/tcp/127.0.0.1/${TWIN_WEB_PORT}") 2>/dev/null; then
        echo "[hub] WARN: port ${TWIN_WEB_PORT} is already in use: no dashboard hub (another session or --view running?)"
        return 0
    fi
    HUB_CODE="$(printf '%04d' $(( RANDOM % 10000 )))"
    NAV2_WIFI_DIR="${NAV2_WIFI_DIR}" GO2_CONTAINER="${CONTAINER_NAME}" GO2_DRIVE="${DRIVE}" \
        python3 -u "${SCRIPT_DIR}/go2_hub.py" --port "${TWIN_WEB_PORT}" --code "${HUB_CODE}" \
            --image "${TWIN_IMAGE}" --db-dir "${TWIN_DB_DIR}" --config-dir "${REPO_DIR}/config" \
            --boot-log "${BOOT_LOG}" --status-file "${BOOT_STATUS}" > "${TWIN_LOG_DIR}/hub.log" 2>&1 &
    HUB_PID=$!
    for _ in $(seq 1 30); do
        (exec 9<>"/dev/tcp/127.0.0.1/${TWIN_WEB_PORT}") 2>/dev/null && break
        kill -0 "${HUB_PID}" 2>/dev/null || break
        sleep 0.2
    done
    if ! kill -0 "${HUB_PID}" 2>/dev/null; then
        echo "[hub] WARN: go2_hub.py did not start (see ${TWIN_LOG_DIR}/hub.log); go2-3d serves the dashboard later"
        HUB_PID=""; HUB_CODE=""
        return 0
    fi
    TWIN_WEB=0   # go2-3d's own web server stays off: the hub serves the app
    local ip
    ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
    boot_say "Dashboard: http://${ip:-localhost}:${TWIN_WEB_PORT}/#code=${HUB_CODE}   (this computer: http://localhost:${TWIN_WEB_PORT})"
    boot_say "Session code for Settings: ${HUB_CODE}"
}
stop_hub() {
    [ -n "${HUB_PID}" ] || return 0
    kill "${HUB_PID}" 2>/dev/null || true
    wait "${HUB_PID}" 2>/dev/null || true
}

# Graceful stop: SIGTERM, RTAB-Map writes its database, then the container ends.
stop_twin() {
    if twin_running; then
        echo "[3d] Stopping ${TWIN_CONTAINER} (RTAB-Map saving its database, up to ${TWIN_STOP_TIMEOUT} s)..."
        docker stop -t "${TWIN_STOP_TIMEOUT}" "${TWIN_CONTAINER}" >/dev/null || true
    fi
}

newest_db() {
    ls -1t "${TWIN_DB_DIR}"/*.db 2>/dev/null | head -n1 || true
}

do_build() {
    [ -f "${TWIN_DIR}/docker/Dockerfile" ] || die "${TWIN_DIR}/docker/Dockerfile not found."
    echo "[3d] Building ${TWIN_IMAGE} (RTAB-Map, rosbridge, CPU PyTorch + YOLO11s, web dashboard; ~3-4 GB download)..."
    # Context is twin/: the image also builds the React dashboard (twin/webapp).
    docker build -t "${TWIN_IMAGE}" -f "${TWIN_DIR}/docker/Dockerfile" "${TWIN_DIR}"
    echo "[3d] Built ${TWIN_IMAGE}."
}

# The image bakes in only the Dockerfile and the dashboard (twin/webapp); the
# Python nodes are mounted. A source file newer than the image -> rebuild
# (Docker's layer cache keeps that to the changed stages).
image_stale() {
    local created
    created="$(docker image inspect -f '{{.Created}}' "${TWIN_IMAGE}" 2>/dev/null)" || return 1
    [ -n "$(find "${TWIN_DIR}/docker" "${TWIN_DIR}/webapp" \
              \( -name node_modules -o -name dist \) -prune -o \
              -type f -newermt "${created}" -print -quit 2>/dev/null)" ]
}

# Missing or outdated image: build it now (needs internet), unless --no-build.
ensure_image() {
    if ! image_present; then
        [ "${TWIN_AUTO_BUILD}" = 1 ] || die "image ${TWIN_IMAGE} missing: run $0 --build (one-time, needs internet)"
        echo "[3d] Image ${TWIN_IMAGE} missing: building it now (first run only; needs internet)."
        do_build
    elif image_stale; then
        if [ "${TWIN_AUTO_BUILD}" = 1 ]; then
            echo "[3d] Dashboard / Dockerfile changed since ${TWIN_IMAGE} was built: rebuilding (cached, usually < 1 min)..."
            do_build || echo "[3d] WARN: rebuild failed (offline?); using the existing image"
        else
            echo "[3d] NOTE: ${TWIN_IMAGE} is older than twin/webapp or twin/docker (--no-build: not rebuilt)"
        fi
    fi
}

# The VLM needs Ollama up with the model pulled. Start `ollama serve` if it is
# installed but not running, pull a missing model; never block the session.
ensure_ollama() {
    local url="${TWIN_VLM_URL:-http://localhost:11434/api/generate}" model="${TWIN_VLM_MODEL:-llava:7b}" base tags
    base="${url%/api/*}"
    command -v curl >/dev/null 2>&1 || return 0
    if ! tags="$(curl -s -m 3 "${base}/api/tags")"; then
        if [[ "${base}" == *://localhost* || "${base}" == *://127.0.0.1* ]] && command -v ollama >/dev/null 2>&1; then
            echo "[checks] Ollama not running: starting 'ollama serve' (log ${TWIN_LOG_DIR}/ollama.log)"
            nohup ollama serve > "${TWIN_LOG_DIR}/ollama.log" 2>&1 &
            local serve_pid=$!
            for _ in $(seq 1 15); do
                tags="$(curl -s -m 2 "${base}/api/tags")" && break
                kill -0 "${serve_pid}" 2>/dev/null || break   # serve exited (see ollama.log)
                sleep 1
            done
        fi
        if [ -z "${tags:-}" ]; then
            echo "[checks] WARN: Ollama not reachable at ${base}$(command -v ollama >/dev/null 2>&1 || echo " (not installed: curl -fsSL https://ollama.com/install.sh | sh)"); rooms are named from YOLO objects only"
            return 0
        fi
    fi
    if ! grep -q "\"${model}\"" <<< "${tags}"; then
        if command -v ollama >/dev/null 2>&1; then
            echo "[checks] Ollama has no ${model}: pulling it now (~4.7 GB, once)..."
            OLLAMA_HOST="${base}" ollama pull "${model}" \
                || { echo "[checks] WARN: 'ollama pull ${model}' failed (offline?); the VLM stays idle"; return 0; }
        else
            echo "[checks] WARN: Ollama at ${base} has no ${model}: run 'ollama pull ${model}' there"
            return 0
        fi
    fi
    echo "[checks] Ollama ${model} at ${base} ............ OK"
}

do_export() {
    local db="${EXPORT_DB:-$(newest_db)}" dir name out
    [ -n "${db}" ] || die "no database in ${TWIN_DB_DIR} (pass one: --export <file.db>)"
    [ -f "${db}" ] || die "${db} not found."
    ensure_image
    dir="$(cd "$(dirname "${db}")" && pwd)"
    name="$(basename "${db}" .db)"
    out="${dir}/${name}-export"
    mkdir -p "${out}"
    echo "[3d] Exporting ${db} -> ${out}/ (laser-scan point cloud, PLY)..."
    # shellcheck disable=SC2086
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
        -v "${dir}:/data" "${TWIN_IMAGE}" bash -c \
        "source /opt/ros/humble/setup.bash && rtabmap-export --scan ${TWIN_EXPORT_ARGS:-} --output_dir '/data/${name}-export' '/data/${name}.db'"
    ls -1 "${out}"
    if [ "${MESH}" != "true" ]; then
        echo "[3d] Solid mesh for the dashboard:  $0 --export --mesh"
        return 0
    fi

    # Poisson mesh (Open3D, in the image) -> <db>_mesh.ply next to the database,
    # where the dashboard's "Mesh" view finds it (served as maps/).
    local cloud="" f
    for f in "${out}"/*.ply; do   # the largest exported cloud
        [ -f "${f}" ] || continue
        if [ -z "${cloud}" ] || [ "$(stat -c %s "${f}")" -gt "$(stat -c %s "${cloud}")" ]; then cloud="${f}"; fi
    done
    [ -n "${cloud}" ] || die "rtabmap-export wrote no .ply in ${out}"
    echo "[3d] Meshing $(basename "${cloud}") -> ${dir}/${name}_mesh.ply (Poisson, <= ${TWIN_MESH_TRIANGLES} triangles; minutes for a big map)..."
    # shellcheck disable=SC2086
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
        -v "${dir}:/data" -v "${REPO_DIR}/scripts/tools:/tools:ro" "${TWIN_IMAGE}" \
        python3 /tools/export_tour.py "/data/${name}-export/$(basename "${cloud}")" --from-ply \
            -o "/data/${name}_mesh.ply" --max-triangles "${TWIN_MESH_TRIANGLES}" ${TWIN_MESH_ARGS:-}
    echo "[3d] Mesh ready: ${dir}/${name}_mesh.ply"
    echo "[3d] View it: dashboard -> 3D Scan (http://localhost:${TWIN_WEB_PORT}) during a session,"
    echo "     or without the robot: $0 --view   (docs/ai_and_vision/3d_nav.md#presentation-mesh)"
}

# Dashboard + saved meshes without a robot or session (presentations).
# Same served layout as start_inside.sh: app, maps/, config/. Ctrl+C stops.
do_view() {
    ensure_image
    twin_running && die "${TWIN_CONTAINER} is running: its dashboard already serves the meshes (port ${TWIN_WEB_PORT})."
    mkdir -p "${TWIN_DB_DIR}" "${REPO_DIR}/config"
    local meshes
    meshes="$(ls -1t "${TWIN_DB_DIR}"/*_mesh.ply 2>/dev/null | head -3 || true)"
    [ -n "${meshes}" ] || echo "[3d] NOTE: no *_mesh.ply in ${TWIN_DB_DIR} yet: run $0 --export --mesh first"
    echo "[3d] Dashboard (view only) on http://localhost:${TWIN_WEB_PORT}  ->  View: Mesh. Ctrl+C to stop."
    docker run --rm -it --name go2-3d-view --network host --user "$(id -u):$(id -g)" \
        -v "${TWIN_DB_DIR}:/data:ro" -v "${REPO_DIR}/config:/config:ro" -v "${TWIN_DIR}:/twin:ro" \
        "${TWIN_IMAGE}" bash -c '
            root=/opt/webapp
            [ /twin/webapp/dist/index.html -nt /opt/webapp/index.html ] && root=/twin/webapp/dist
            mkdir -p /tmp/view && for f in "$root"/*; do ln -s "$f" /tmp/view/; done
            ln -s /data /tmp/view/maps && ln -s /config /tmp/view/config
            exec python3 -m http.server '"${TWIN_WEB_PORT}"' --bind 0.0.0.0 --directory /tmp/view'
}

# Float ROS parameters reject "15"; make it "15.0".
float() { case "$1" in *.*|*[eE]*) echo "$1" ;; *) echo "$1.0" ;; esac; }

kill_battery_manager() {
    docker exec -u root "${CONTAINER_NAME}" pkill -f battery_manager.py >/dev/null 2>&1 || true
}

# battery_manager.py needs the unitree_go messages, so it runs in go2-lidar3d
# (like the camera relay). $@ = the session's DDS env as docker -e options.
start_battery_manager() {
    local dock_x dock_y dock_yaw
    read -r dock_x dock_y dock_yaw <<< "${TWIN_DOCK}"
    kill_battery_manager
    docker cp "${NODES_DIR}/battery_manager.py" "${CONTAINER_NAME}:/tmp/battery_manager.py" >/dev/null 2>&1 || return 1
    docker exec -u root "$@" "${CONTAINER_NAME}" bash -c \
        "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash 2>/dev/null; source /opt/go2-unitree-msgs/local_setup.bash 2>/dev/null; exec python3 -u /tmp/battery_manager.py --ros-args -p auto_dock:=$( [ "${TWIN_BATTERY}" = 1 ] && echo true || echo false ) -p low_soc:=$(float "${TWIN_BATTERY_LOW}") -p resume_soc:=$(float "${TWIN_BATTERY_RESUME}") -p dock_x:=$(float "${dock_x:-0}") -p dock_y:=$(float "${dock_y:-0}") -p dock_yaw:=$(float "${dock_yaw:-0}") -p map_frame:=${TWIN_MAP_FRAME} -p robot_base_frame:=${TWIN_BASE_FRAME}" \
        > "${TWIN_LOG_DIR}/battery.log" 2>&1 &
    sleep 4
    docker exec "${CONTAINER_NAME}" pgrep -f battery_manager.py >/dev/null 2>&1
}

# "PID UID" of the session's go2_odom_tf node (lidar3d_map -> base_link, the TF
# RTAB-Map needs), started after this script so a node left from an earlier
# session is never picked, and up for TWIN_NODE_SETTLE s because the session
# restarts it once while starting. go2-lidar3d shares the host PID namespace,
# so any --ros-args process would also match the simulator's and helpers.
session_ros_pid() {
    local age=$(( $(date +%s) - T0 ))
    docker exec -u root "${CONTAINER_NAME}" ps -eo pid=,uid=,etimes=,args= 2>/dev/null \
        | awk -v max="${age}" -v min="${TWIN_NODE_SETTLE}" '$3 <= max && $3 >= min && index($0, "--ros-args") \
              && index($0, "__node:=go2_odom_tf") {print $1, $2; exit}' || true
}

# DDS settings (one KEY=value per line) of a node, read as the node's own user:
# root in the container has no CAP_SYS_PTRACE, so it cannot read
# /proc/<pid>/environ of the go2 user's nodes.
node_dds_env() {   # $1 = pid, $2 = uid
    docker exec -u "$2" "${CONTAINER_NAME}" cat "/proc/$1/environ" 2>/dev/null | tr '\0' '\n' \
        | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|ROS_LOCALHOST_ONLY)=' || true
}

# --semantic: the traversability nodes in go2-lidar3d (traversability_nodes.sh, as root
# like the battery manager), YOLO for them in its own container from the go2-3d image
# (go2-lidar3d has no ultralytics). Called from start_twin_when_ready with its env_args
# (DDS settings), mounts (CycloneDDS config) and net. Stopped by trav_stop_cmd.
TRAV_D=/tmp/go2-trav
TRAV_YOLO_CONTAINER="${TRAV_YOLO_CONTAINER:-go2-trav-yolo}"
TRAV_LOG_IN=/ws/log/3d/traversability                 # = $NAV2_WIFI_DIR/ws/log/3d/traversability
trav_stop_cmd() {
    echo "docker exec -u root ${CONTAINER_NAME} bash -c '[ ! -f ${TRAV_D}/traversability_nodes.sh ] || bash ${TRAV_D}/traversability_nodes.sh stop' 2>/dev/null; docker rm -f ${TRAV_YOLO_CONTAINER} >/dev/null 2>&1; true"
}
start_traversability() {
    [ "${TRAV_SEMANTIC}" = "true" ] || return 0
    local f
    echo "[3d] Starting the traversability nodes in ${CONTAINER_NAME} (logs ${NAV2_WIFI_DIR}/ws/log/3d/traversability)..."
    docker exec -u root "${CONTAINER_NAME}" mkdir -p "${TRAV_D}" || return 1
    for f in "${TRAV_NODE_FILES[@]}"; do
        docker cp "${NODES_DIR}/${f}" "${CONTAINER_NAME}:${TRAV_D}/${f}" >/dev/null || return 1
    done
    docker cp "${SCRIPT_DIR}/traversability_nodes.sh" "${CONTAINER_NAME}:${TRAV_D}/traversability_nodes.sh" >/dev/null || return 1
    docker cp "${REPO_DIR}/scripts/config/ollama.yaml" "${CONTAINER_NAME}:${TRAV_D}/ollama.yaml" >/dev/null || return 1
    # The operator's protected classes (never touched: AVOID in the costmap).
    # The low-level step-over, for --sim --step-over-crawl crawl (runs here against the sim's legs).
    docker cp "${REPO_DIR}/scripts/robot/step_over_crawl.py" "${CONTAINER_NAME}:${TRAV_D}/step_over_crawl.py" >/dev/null || true
    docker cp "${TRAV_PROTECTED_FILE:-${REPO_DIR}/scripts/config/protected_classes.yaml}" \
        "${CONTAINER_NAME}:${TRAV_D}/protected_classes.yaml" >/dev/null \
        || echo "[3d] WARN: no protected classes (${TRAV_PROTECTED_FILE:-scripts/config/protected_classes.yaml} not copied)"
    [ "${TRAV_HARDWARE}" = "true" ] && { docker cp "${TRAV_HW_CONFIG}" "${CONTAINER_NAME}:${TRAV_D}/hardware.yaml" >/dev/null || return 1; }
    [ "${TRAV_CAMERA}" = 1 ] && { docker cp "${TRAV_CAMERA_INFO}" "${CONTAINER_NAME}:${TRAV_D}/camera.yaml" >/dev/null || return 1; }
    [ -n "${TRAV_WORLD_FILE}" ] && { docker cp "${TRAV_WORLD_FILE}" "${CONTAINER_NAME}:${TRAV_D}/world_objects.json" >/dev/null || return 1; }
    docker exec -u root "${CONTAINER_NAME}" bash -c "sed -i 's/\r\$//' ${TRAV_D}/*.sh"

    if [ "${TRAV_CAMERA}" = 1 ]; then
        docker rm -f "${TRAV_YOLO_CONTAINER}" >/dev/null 2>&1 || true
        docker run -d --name "${TRAV_YOLO_CONTAINER}" "${net[@]}" --user "$(id -u):$(id -g)" -e HOME=/tmp \
            "${env_args[@]}" "${mounts[@]}" -v "${NODES_DIR}:/nodes:ro" --entrypoint bash "${TWIN_IMAGE}" \
            -c "source /opt/ros/humble/setup.bash; exec python3 /nodes/yolo_json_node.py$( [ -n "${TWIN_YOLO_MODEL:-}" ] && echo " --ros-args -p model:=${TWIN_YOLO_MODEL}" )" \
            >/dev/null || echo "[3d] WARN: ${TRAV_YOLO_CONTAINER} did not start: no 3D boxes (gait from costmap and clusters)"
    fi

    local stand_in=""
    [ -n "${TRAV_WORLD_FILE}" ] && stand_in="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["stand_in"])' "${TRAV_WORLD_FILE}")"
    docker exec -u root "${env_args[@]}" \
        -e TRAV_SIM="$( [ "${SIM}" = "true" ] && echo 1 || echo 0 )" -e TRAV_CAMERA="${TRAV_CAMERA}" -e TRAV_VLM="${TRAV_VLM}" \
        -e TRAV_LOG="${TRAV_LOG_IN}" -e TRAV_CAMERA_INFO="${TRAV_D}/camera.yaml" \
        -e TRAV_WORLD_JSON="$( [ -n "${TRAV_WORLD_FILE}" ] && echo "${TRAV_D}/world_objects.json" )" -e TRAV_STAND_IN="${stand_in}" \
        -e TRAV_OLLAMA_URL="${TRAV_OLLAMA_URL:-}" -e TRAV_HW_CONFIG="${TRAV_D}/hardware.yaml" -e TRAV_STEP_OVER="${TRAV_STEP_OVER}" -e TRAV_VLM_MODEL="${TRAV_VLM_MODEL:-}" \
        -e GAIT_ENABLE_HARDWARE="${GAIT_ENABLE_HARDWARE}" -e GAIT_DRY_RUN="${GAIT_DRY_RUN}" -e TRAV_SDK_IFACE="${TRAV_SDK_IFACE:-}" \
        -e TRAV_CRAWL="${TRAV_CRAWL}" \
        -e TRAV_HOST_UID="$(id -u)" -e TRAV_HOST_GID="$(id -g)" \
        "${CONTAINER_NAME}" bash "${TRAV_D}/traversability_nodes.sh" start 2>&1 | sed 's/^/    /'
    return "${PIPESTATUS[0]}"
}

# Start go2-3d on the same DDS settings (domain, RMW, CycloneDDS config) as the
# session's own ROS nodes. Runs in the background while wifi_nav.sh runs.
start_twin_when_ready() {
    local deadline pid uid node env_lines line key val uri path netmode host_ip mode yolo vlm battery
    local env_args=() mounts=() net=()

    local wait_from now started hard_end
    wait_from=$(date +%s)
    hard_end=$(( wait_from + 3 * TWIN_START_TIMEOUT ))
    boot_stage twin run "waiting for the navigation session"
    echo "[3d] Waiting for the wifi_nav.sh session's go2_odom_tf node (up to ${TWIN_START_TIMEOUT} s)..."
    progress 4 "Waiting for the navigation session (SLAM on the dog, relay, Nav2)..."
    env_lines=""
    while :; do
        # A session that rebuilds the go2-lidar3d image restarts the container minutes
        # later (2026-11-11: the 300 s ran out during a 5 min build, so go2-3d and the
        # traversability nodes never started). Count from the container's (re)start, and
        # not at all while it is down; at most 3x the timeout in total.
        now=$(date +%s)
        if [ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null)" = true ]; then
            started=$(date -d "$(docker inspect -f '{{.State.StartedAt}}' "${CONTAINER_NAME}")" +%s 2>/dev/null || echo 0)
        else
            started=${now}
        fi
        [ "${started}" -gt "${wait_from}" ] || started=${wait_from}
        deadline=$(( started + TWIN_START_TIMEOUT ))
        [ "${now}" -lt "${deadline}" ] && [ "${now}" -lt "${hard_end}" ] || break
        node="$(session_ros_pid)"
        if [ -n "${node}" ]; then
            read -r pid uid <<< "${node}"
            env_lines="$(node_dds_env "${pid}" "${uid}")"
            grep -q '^ROS_DOMAIN_ID=' <<< "${env_lines}" && break
        fi
        # A line every ~15 s, no spinner: SSH / sudo password prompts may be on screen.
        [ $(( (now - wait_from) % 15 )) -lt 3 ] && [ "${now}" -gt "${wait_from}" ] \
            && progress 4 "Waiting for the navigation session... $(( now - wait_from )) s"
        sleep 3
    done
    # Without the session's domain go2-3d would sit alone on domain 0: the
    # bridge would list only go2-3d's own topics and never receive data.
    if ! grep -q '^ROS_DOMAIN_ID=' <<< "${env_lines}"; then
        echo "[3d] ERROR: could not read the session's DDS settings after ${TWIN_START_TIMEOUT} s — 3D stack NOT started."
        boot_stage twin fail "the session never came up (no DDS settings after ${TWIN_START_TIMEOUT} s)"
        return 1
    fi
    boot_stage twin run "starting go2-3d (RTAB-Map, rosbridge, AI nodes)"

    while IFS= read -r line; do
        [ -n "${line}" ] || continue
        key="${line%%=*}"; val="${line#*=}"
        env_args+=(-e "${key}=${val}")
        [ "${key}" = CYCLONEDDS_URI ] && uri="${val}"
    done <<< "${env_lines}"

    # Safety first: the battery manager does not depend on go2-3d coming up.
    # It always runs (monitor: /battery_state for the dashboard); --ai adds docking.
    if start_battery_manager "${env_args[@]}"; then
        if [ "${TWIN_BATTERY}" = 1 ]; then
            battery="dock (< ${TWIN_BATTERY_LOW} %: to ${TWIN_DOCK}; log battery.log)"
        else
            battery="monitor only (/battery_state; docking with --ai)"
        fi
        echo "[3d] Battery manager running in ${CONTAINER_NAME}: ${battery}"
    else
        battery="FAILED (see ${TWIN_LOG_DIR}/battery.log)"
        echo "[3d] WARN: battery manager did not start; see ${TWIN_LOG_DIR}/battery.log"
    fi

    # A file-based CycloneDDS config is copied out and mounted at the same path.
    if [ -n "${uri:-}" ] && [[ "${uri}" != *"<"* ]] && [[ "${uri}" != *","* ]]; then
        path="${uri#file://}"
        if docker cp "${CONTAINER_NAME}:${path}" "${TWIN_LOG_DIR}/cyclonedds.xml" >/dev/null 2>&1; then
            mounts+=(-v "${TWIN_LOG_DIR}/cyclonedds.xml:${path}:ro")
        else
            echo "[3d] WARN: could not copy the DDS config ${path} from ${CONTAINER_NAME}"
        fi
    fi

    netmode="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "${CONTAINER_NAME}" 2>/dev/null || true)"
    if [ "${netmode}" = host ]; then
        net=(--network host)
    else
        net=(--network "container:${CONTAINER_NAME}")
        echo "[3d] NOTE: ${CONTAINER_NAME} is not host-networked (${netmode}); sharing its network namespace."
    fi

    # --semantic: independent of go2-3d, so it starts first (and a failure never stops go2-3d).
    if [ "${TRAV_SEMANTIC}" = "true" ]; then
        progress "${P_TRAV}" "Starting traversability nodes (clusters, YOLO boxes, VLM, gait)..."
        if start_traversability; then
            boot_say "Traversability nodes running (gait: /gait/command; logs ws/log/3d/traversability)"
        else
            echo "[3d] WARN: traversability nodes did not all start (see above); costmap layout still applied"
            boot_say "WARN: traversability nodes did not all start (ws/log/3d/traversability)"
        fi
    fi

    twin_exists && docker rm -f "${TWIN_CONTAINER}" >/dev/null 2>&1
    local camera_args=()
    if [ "${TWIN_MODE}" = fusion ] || [ "${TWIN_CAMERA_OBSTACLES}" = 1 ]; then
        camera_args=(-v "${TWIN_CAMERA_INFO_FILE}:/camera_cfg/camera.yaml:ro"
                     -e TWIN_CAMERA_INFO=/camera_cfg/camera.yaml
                     -e TWIN_CAMERA_OBSTACLES="${TWIN_CAMERA_OBSTACLES}")
    fi
    progress "${P_TWIN}" "Starting the 3D twin (RTAB-Map, YOLO, VLM, dashboard)..."
    echo "[3d] Starting ${TWIN_CONTAINER} on DDS $(sed -n 's/^ROS_DOMAIN_ID=/domain /p' <<< "${env_lines}"): RTAB-Map (${TWIN_MODE}), rosbridge, dashboard, click-to-goal..."
    if ! docker run -d --name "${TWIN_CONTAINER}" "${net[@]}" \
            --stop-timeout "${TWIN_STOP_TIMEOUT}" \
            --user "$(id -u):$(id -g)" -e HOME=/tmp/go2-3d-home -e ROS_LOG_DIR=/logs/ros \
            "${env_args[@]}" \
            -e TWIN_DB="/data/${DB_NAME}" -e TWIN_MODE="${TWIN_MODE}" \
            -e TWIN_ROSBRIDGE="${TWIN_ROSBRIDGE}" -e TWIN_ROSBRIDGE_PORT="${TWIN_ROSBRIDGE_PORT}" \
            -e TWIN_WEB="${TWIN_WEB}" -e TWIN_WEB_PORT="${TWIN_WEB_PORT}" \
            -e TWIN_FOXGLOVE="${TWIN_FOXGLOVE}" -e TWIN_FOXGLOVE_PORT="${TWIN_FOXGLOVE_PORT}" \
            -e TWIN_CLOUD_TOPIC="${TWIN_CLOUD_TOPIC}" -e TWIN_RGB_TOPIC="${TWIN_RGB_TOPIC}" \
            -e TWIN_MAP_FRAME="${TWIN_MAP_FRAME}" -e TWIN_BASE_FRAME="${TWIN_BASE_FRAME}" \
            -e TWIN_CAMERA_WAIT="${TWIN_CAMERA_WAIT}" -e TWIN_CAMERA_HFOV_DEG="${TWIN_CAMERA_HFOV_DEG}" \
            -e TWIN_YOLO="${TWIN_YOLO}" -e TWIN_VLM="${TWIN_VLM}" \
            -e TWIN_DEPTH_TOPIC -e TWIN_CAMINFO_TOPIC -e TWIN_CAMERA_TF -e TWIN_CAMERA_FRAME \
            -e TWIN_YOLO_MODEL -e TWIN_YOLO_RATE -e TWIN_YOLO_CLASSES -e TWIN_RTAB_ARGS \
            -e TWIN_VLM_URL -e TWIN_VLM_MODEL -e TWIN_VLM_PERIOD \
            -e TWIN_VLM_ACT="${TWIN_VLM_ACT}" -e TWIN_VLM_CONFIRM="${TWIN_VLM_CONFIRM}" \
            -e TWIN_AUTOLOCALIZE="${TWIN_AUTOLOCALIZE}" -e TWIN_DOCK="${TWIN_DOCK}" \
            -e TWIN_ROOMS -e TWIN_ROOM_DOOR_WIDTH -e TWIN_ROOM_MIN_AREA \
            -e TWIN_TELEOP="${TWIN_TELEOP:-1}" -e TWIN_SURVEY -e TWIN_SURVEY_AUTO="${TWIN_SURVEY_AUTO:-0}" -e TWIN_INSPECT="${TWIN_INSPECT}" \
            -e TWIN_PERISCOPE="${TWIN_PERISCOPE}" -e TWIN_WRIST_CAMERA_TF \
            -v "${TWIN_DB_DIR}:/data" -v "${TWIN_LOG_DIR}:/logs" \
            -v "${REPO_DIR}/config:/config" \
            -v "${TWIN_DIR}:/twin:ro" -v "${NODES_DIR}:/nodes:ro" "${camera_args[@]}" \
            "${mounts[@]}" \
            "${TWIN_IMAGE}" bash /twin/start_inside.sh >/dev/null; then
        echo "[3d] ERROR: docker run failed — 3D stack NOT started."
        boot_stage twin fail "docker run go2-3d failed"
        return 1
    fi

    # Up to TWIN_CAMERA_WAIT s of this go to camera auto-detection in the container.
    local waited
    for waited in $(seq 1 $(( TWIN_CAMERA_WAIT + 60 ))); do
        if docker logs "${TWIN_CONTAINER}" 2>&1 | grep -q '\[go2-3d\] READY'; then
            spin_clear
            mode="$(docker logs "${TWIN_CONTAINER}" 2>&1 | sed -n 's/^\[go2-3d\] MODE //p' | tail -n1)"
            yolo="off"
            docker logs "${TWIN_CONTAINER}" 2>&1 | grep -q '^\[go2-3d\] yolo started' \
                && yolo="on (/yolo/detections, /yolo/obstacles, /yolo/markers, /yolo/image)"
            vlm="off"
            docker logs "${TWIN_CONTAINER}" 2>&1 | grep -q '^\[go2-3d\] vlm started' \
                && vlm="on (${TWIN_VLM_MODEL:-llava:7b} -> /vlm_decision; log vlm.log)"
            host_ip="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "${CONTAINER_NAME}" 2>/dev/null \
                | sed -n 's/^GO2_HOST_IP=//p' | head -n1)"
            host_ip="${host_ip:-$(hostname -I 2>/dev/null | awk '{print $1}')}"
            echo "================================================================"
            echo " 3D digital twin READY"
            echo "   RTAB-Map    : ${mode:-?} -> ${TWIN_DB_DIR}/${DB_NAME}"
            echo "   YOLO        : ${yolo}"
            echo "   VLM         : ${vlm}"
            echo "   Battery     : ${battery}"
            if [ "${TWIN_SURVEY_AUTO}" = 1 ]; then
                echo "   Survey      : AUTO - starts once the explorer is up; hands off until the dog is back at the dock"
                echo "                 (stop: dashboard Auto Survey; report: config/survey_report.json)"
            else
                echo "   Survey      : on demand - dashboard 'Auto Survey'"
            fi
            if [ "${TWIN_WEB}" = 1 ] || [ -n "${HUB_PID}" ]; then
                echo "   Dashboard   : http://${host_ip}:${TWIN_WEB_PORT}$( [ -n "${HUB_CODE}" ] && echo "/#code=${HUB_CODE}" )   (on this computer: http://localhost:${TWIN_WEB_PORT})"
                echo "   Click-to-go : dashboard toolbar 'Click-to-go', then click the floor"
            fi
            [ "${TWIN_ROSBRIDGE}" = 1 ] && echo "   rosbridge   : ws://${host_ip}:${TWIN_ROSBRIDGE_PORT}"
            [ "${TWIN_FOXGLOVE}" = 1 ] && echo "   Foxglove    : Open connection -> Foxglove WebSocket -> ws://${host_ip}:${TWIN_FOXGLOVE_PORT}"
            if [ "${TWIN_CAMERA_OBSTACLES}" = 1 ]; then
                echo "   Obstacles   : /camera/obstacle_points -> Nav2 (check: /camera/obstacle_depth image)"
                echo "                 Nav2 waits for the first camera obstacles before driving"
            fi
            if [ "${TWIN_MODE}" = fusion ]; then
                echo "   Fusion      : /rtabmap/cloud_map coloured from the calibrated camera"
                echo "                 /camera/lidar_overlay = LiDAR on the camera image (RViz/Foxglove Image)"
            fi
            echo "   Logs        : ${TWIN_LOG_DIR}/"
            echo "================================================================"
            boot_stage twin ok "RTAB-Map ${mode:-?}, YOLO ${yolo%% *}, VLM ${vlm%% *}"
            boot_say "3D twin READY (map: ${mode:-?}; YOLO ${yolo%% *}; VLM ${vlm%% *})$( [ -n "${HUB_PID}" ] && echo " · System and Settings tabs: http://localhost:${TWIN_WEB_PORT}" )"
            return 0
        fi
        twin_running || break
        spin "${P_TWIN}" "Waiting for the 3D twin to be READY" "${waited}"
        sleep 1
    done
    spin_clear
    boot_stage twin fail "${TWIN_CONTAINER} did not come up (see go2-3d's log in System > Logs)"
    echo "[3d] ERROR: ${TWIN_CONTAINER} did not come up. Last log lines:"
    docker logs --tail 20 "${TWIN_CONTAINER}" 2>&1 | sed 's/^/    /'
    return 1
}

# ===========================================================================
# Actions
# ===========================================================================
[ -f "${WIFI_NAV}" ] || die "${WIFI_NAV} not found."
check_docker

case "${ACTION}" in
    build)  do_build; exit 0 ;;
    export) do_export; exit 0 ;;
    view)   do_view; exit 0 ;;
    stop)   bash -c "$(trav_stop_cmd)" >/dev/null 2>&1 || true; stop_twin; echo "[3d] Done."; exit 0 ;;
    save-location)
        twin_running || die "${TWIN_CONTAINER} is not running: start a session first (wifi_3d_nav.sh), then run this in a second terminal."
        mkdir -p "${REPO_DIR}/config"
        exec docker exec -it "${TWIN_CONTAINER}" bash -c \
            "source /opt/ros/humble/setup.bash && exec python3 -u /nodes/save_location.py --ros-args -p map_frame:=${TWIN_MAP_FRAME}" ;;
    passthru)
        if [[ " ${PASSTHRU[*]} " == *" --check "* ]]; then
            if ! image_present; then
                echo "[checks] 3D image ${TWIN_IMAGE} ................. MISSING (built on the next run, or $0 --build)"
            elif image_stale; then
                echo "[checks] 3D image ${TWIN_IMAGE} ................. OUTDATED (rebuilt on the next run)"
            else
                echo "[checks] 3D image ${TWIN_IMAGE} ................. OK"
            fi
        fi
        [[ " ${PASSTHRU[*]} " == *" --clean "* ]] && stop_twin
        exec bash "${WIFI_NAV}" "${PASSTHRU[@]}" ;;
esac

mkdir -p "${TWIN_DB_DIR}" "${TWIN_LOG_DIR}" "${REPO_DIR}/config"
: > "${BOOT_STATUS}"
if [ "${TRAV_SEMANTIC}" = "true" ]; then PROGRESS_TOTAL=6; P_TRAV=5; P_TWIN=6; fi
quiet_terminal
boot_say "Starting. Full log: tail -f ${BOOT_LOG}$( [ "${VERBOSE}" = 1 ] || echo "   (everything on screen: --verbose)" )"
start_hub
# Until the session's own cleanup takes over: a failed check or build must not
# leave the hub running or the terminal filter open.
# shellcheck disable=SC2154  # rc is assigned inside the trap
trap 'rc=$?; [ "${rc}" = 0 ] || [ -z "${CUR_STAGE}" ] || boot_stage "${CUR_STAGE}" fail "stopped (exit ${rc}); see boot.log"; stop_hub; end_quiet_terminal' EXIT
CUR_STAGE=checks; boot_stage checks run "Docker, files, Ollama"
progress 1 "Checking Docker and the ${TWIN_IMAGE} image (a missing or stale image is built: minutes)..."
CUR_STAGE=image;  boot_stage image run "${TWIN_IMAGE}"
ensure_image
boot_stage image ok "${TWIN_IMAGE} ready"
progress 2 "Checking files, camera calibration and Ollama..."
CUR_STAGE=checks
for f in "${TWIN_DIR}/start_inside.sh" "${TWIN_DIR}/yolo_node.py" "${TWIN_DIR}/nodes/image_compressor.py" \
         "${TWIN_DIR}/nodes/room_segmentation_node.py" "${TWIN_DIR}/survey_manager.py" \
         "${NODES_DIR}/go2_click_to_goal.py" "${NODES_DIR}/go2_camera_info.py" \
         "${NODES_DIR}/battery_manager.py" "${NODES_DIR}/vlm_reasoning_node.py" \
         "${NODES_DIR}/save_location.py" "${NODES_DIR}/auto_localize.py"; do
    [ -f "${f}" ] || die "${f} not found."
done

[ "${TWIN_VLM}" = 1 ] && ensure_ollama

if [ "${TWIN_MODE}" = fusion ] || [ "${TWIN_CAMERA_OBSTACLES}" = 1 ]; then
    [[ " ${PASSTHRU[*]} " == *" --no-camera "* ]] && die "--fusion / --camera-obstacles need the camera: drop --no-camera"
    if [[ " ${PASSTHRU[*]} " == *" --sim "* ]]; then
        TWIN_CAMERA_INFO_FILE="${TWIN_CAMERA_INFO_FILE:-${REPO_DIR}/config/camera/sim_front_camera.yaml}"
    else
        TWIN_CAMERA_INFO_FILE="${TWIN_CAMERA_INFO_FILE:-${REPO_DIR}/config/camera/front_camera.yaml}"
    fi
    [ -f "${TWIN_CAMERA_INFO_FILE}" ] || die "--fusion / --camera-obstacles need a camera calibration: ${TWIN_CAMERA_INFO_FILE} not found.
       Run ./scripts/tools/calibrate_camera.sh with a session up (docs/ai_and_vision/camera_lidar_fusion.md)."
    for f in go2_fusion_camera.py go2_lidar_overlay.py go2_camera_obstacles.py; do
        [ -f "${NODES_DIR}/${f}" ] || die "${NODES_DIR}/${f} not found."
    done
fi

# --semantic: what the traversability nodes get (traversability_nodes.sh starts them
# once the session's DDS settings are known, in start_twin_when_ready).
TRAV_NODE_FILES=(low_object_clusterer.py gait_supervisor.py object_box_fusion.py vlm_heuristic_node.py
                 semantic_labeler.py sim_box_detector.py yolo_json_node.py step_over_coordinator.py)
TRAV_CAMERA_NOTE="off"
TRAV_WORLD_FILE=""
if [ "${TRAV_SEMANTIC}" = "true" ]; then
    for f in "${TRAV_NODE_FILES[@]}"; do
        [ -f "${NODES_DIR}/${f}" ] || die "--semantic: ${NODES_DIR}/${f} not found."
    done
    [ -f "${SCRIPT_DIR}/traversability_nodes.sh" ] || die "--semantic: ${SCRIPT_DIR}/traversability_nodes.sh not found."
    TRAV_CAMERA="${TRAV_CAMERA:-1}"
    TRAV_VLM="${TRAV_VLM:-1}"
    if [[ " ${PASSTHRU[*]} " == *" --no-camera "* ]] || [ "${TWIN_MODE}" = lidar ]; then
        TRAV_CAMERA=0; TRAV_CAMERA_NOTE="off (no camera this session)"
    elif [ "${TRAV_CAMERA}" = 1 ]; then
        if [ "${SIM}" = "true" ]; then
            TRAV_CAMERA_INFO="${TWIN_CAMERA_INFO_FILE:-${REPO_DIR}/config/camera/sim_front_camera.yaml}"
        else
            TRAV_CAMERA_INFO="${TWIN_CAMERA_INFO_FILE:-${REPO_DIR}/config/camera/front_camera.yaml}"
        fi
        # No calibration yet: the 110 deg lens estimate (the field of view whose LiDAR fit was
        # best on the dog) keeps the camera path running, with a warning. TWIN_CAMERA_INFO_FILE wins.
        if [ ! -f "${TRAV_CAMERA_INFO}" ] && [ -z "${TWIN_CAMERA_INFO_FILE:-}" ] && [ "${SIM}" != "true" ] \
           && [ -f "${REPO_DIR}/config/camera/front_camera_estimate_110deg.yaml" ]; then
            TRAV_CAMERA_INFO="${REPO_DIR}/config/camera/front_camera_estimate_110deg.yaml"
            echo "[3d] WARN: --semantic: no camera calibration; boxes and VLM crops use the 110 deg lens" \
                 "ESTIMATE ($(basename "${TRAV_CAMERA_INFO}")): boxes may sit off their objects." \
                 "Calibrate: ./scripts/tools/calibrate_camera.sh" >&2
        fi
        if [ ! -f "${TRAV_CAMERA_INFO}" ]; then
            TRAV_CAMERA=0
            TRAV_CAMERA_NOTE="off: no camera calibration (${TRAV_CAMERA_INFO}; ./scripts/tools/calibrate_camera.sh)"
            echo "[3d] WARN: --semantic: ${TRAV_CAMERA_INFO} not found; traversability runs LiDAR only" \
                 "(clusters + costmap backstop, no boxes or VLM labels)."
        fi
    else
        TRAV_CAMERA_NOTE="off (TRAV_CAMERA=0)"
    fi
    if [ "${TRAV_CAMERA}" = 1 ]; then
        # VLM model: the sim's trials ran qwen2.5vl (scripts/config/ollama.yaml); the robot
        # uses hardware.yaml's (llava:7b, the model pulled on the workstation).
        if [ "${SIM}" != "true" ] && [ -z "${TRAV_VLM_MODEL:-}" ]; then
            TRAV_VLM_MODEL="$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["vlm_heuristic_node"]["ros__parameters"]["model"])' "${TRAV_HW_CONFIG}" 2>/dev/null || true)"
        fi
        TRAV_CAMERA_NOTE="YOLO -> 3D boxes$( [ "${TRAV_VLM}" != 1 ] || echo " -> VLM labels (${TRAV_VLM_MODEL:-qwen2.5vl})" ) ($(basename "${TRAV_CAMERA_INFO}"))"
        # Ollama for the VLM labeller: on WSL the sim's Ollama is the Windows host (the
        # default gateway, scripts/config/ollama.yaml); elsewhere TWIN_VLM_URL's server.
        if [ -z "${TRAV_OLLAMA_URL:-}" ]; then
            if [ "${SIM}" = "true" ] && grep -qi microsoft /proc/version 2>/dev/null; then
                TRAV_OLLAMA_URL="http://$(ip route | awk '/default/ {print $3; exit}'):11434"
            else
                TRAV_OLLAMA_URL="$(sed -E 's#^(https?://[^/]+).*#\1#' <<< "${TWIN_VLM_URL:-http://localhost:11434}")"
            fi
        fi
        if [ "${TRAV_VLM}" = 1 ] && ! curl -fsS -m 5 "${TRAV_OLLAMA_URL}/api/tags" >/dev/null 2>&1; then
            echo "[3d] WARN: --semantic: Ollama not reachable at ${TRAV_OLLAMA_URL}; objects keep their LiDAR labels"
        elif [ "${TRAV_VLM}" = 1 ] && [ -n "${TRAV_VLM_MODEL:-}" ] \
             && ! curl -fsS -m 5 "${TRAV_OLLAMA_URL}/api/tags" 2>/dev/null | grep -q "\"${TRAV_VLM_MODEL}"; then
            echo "[3d] WARN: --semantic: ${TRAV_VLM_MODEL} is not pulled in Ollama (ollama pull ${TRAV_VLM_MODEL}); objects keep their LiDAR labels"
        fi
        # Sim: ground-truth stand-in for the classes YOLO lacks, from the world's truth file.
        if [ "${SIM}" = "true" ] && [ -f "${REPO_DIR}/gazebo/worlds/${SIM_WORLD:-agri_rooms}.json" ]; then
            TRAV_WORLD_FILE="${TWIN_LOG_DIR}/trav_world_objects.json"
            mkdir -p "${TWIN_LOG_DIR}"
            python3 "${REPO_DIR}/scripts/tools/world_objects.py" "${REPO_DIR}/gazebo/worlds/${SIM_WORLD:-agri_rooms}.json" \
                "${TRAV_WORLD_FILE}" >/dev/null 2>&1 || TRAV_WORLD_FILE=""
        fi
    fi
fi

boot_stage checks ok "Docker, files$( [ "${TWIN_VLM}" = 1 ] && echo ", Ollama checked" )"
CUR_STAGE=""

# A go2-3d left over from an interrupted run still holds that run's map.
stop_twin

# --ai with YOLO: make sure Nav2's costmap reads /yolo/obstacles. Idempotent
# (a no-op once applied); a failure is reported but never blocks the session.
YOLO_COSTMAP="off"
if [ "${TWIN_YOLO}" = 1 ]; then
    echo "[3d] Adding /yolo/obstacles to the Nav2 costmap config (add-yolo-costmap-source.sh)..."
    if NAV2_WIFI_DIR="${NAV2_WIFI_DIR}" GO2_CONTAINER="${CONTAINER_NAME}" \
            bash "${REPO_DIR}/scripts/tools/add-yolo-costmap-source.sh" 2>&1 | sed 's/^/    /'; then
        YOLO_COSTMAP="on (Nav2 avoids YOLO obstacles; undo: add-yolo-costmap-source.sh --undo)"
    else
        YOLO_COSTMAP="FAILED (YOLO runs, Nav2 ignores it; see the messages above)"
        echo "[3d] WARN: costmap patch failed; continuing without YOLO obstacles in Nav2"
    fi
fi

# Stray LiDAR marks clear as far as they are marked, and inflation decays
# faster (relax-costmap.sh, idempotent; obstacle heights unchanged).
if [ "${TWIN_RELAX_COSTMAP:-1}" = 1 ]; then
    echo "[3d] Costmap: clear stray marks, faster inflation decay (relax-costmap.sh)..."
    NAV2_WIFI_DIR="${NAV2_WIFI_DIR}" GO2_CONTAINER="${CONTAINER_NAME}" \
        bash "${REPO_DIR}/scripts/tools/relax-costmap.sh" 2>&1 | sed 's/^/    /' ||
        echo "[3d] WARN: relax-costmap.sh failed; continuing with the costmap as it is"
fi

# --wrist-camera: the D1 wrist camera's depth cloud also marks Nav2's costmap
# (add-wrist-costmap-source.sh, idempotent; --undo there removes it).
if [ "${TWIN_WRIST_CAMERA}" = 1 ]; then
    echo "[3d] Adding /wrist_camera/depth/points to the Nav2 costmap config (add-wrist-costmap-source.sh)..."
    NAV2_WIFI_DIR="${NAV2_WIFI_DIR}" GO2_CONTAINER="${CONTAINER_NAME}" \
        bash "${REPO_DIR}/scripts/tools/add-wrist-costmap-source.sh" 2>&1 | sed 's/^/    /' \
        || echo "[3d] WARN: wrist costmap patch failed; continuing without it"
fi

# --semantic: the traversability costmap layout (height band in the local costmap,
# semantic layer in both). add-traversability-layers.sh edits the EXTERNAL go2-nav2-wifi
# repo and rebuilds go2_nav2; without --semantic its --undo restores the standard
# layout (a no-op when it is already standard). Runs after the patches above, so its
# backup holds their result.
TRAV_ADD="${REPO_DIR}/scripts/tools/add-traversability-layers.sh"
# Step-over height for the height band and the traversability nodes: the robot's value
# is measured (hardware.yaml, ClassicWalk lifts 4-6.5 cm, 2026-11-11); the sim keeps the
# 0.12 m its trials were validated with. TRAV_STEP_OVER in the environment wins.
if [ "${SIM}" = "true" ]; then
    TRAV_STEP_OVER="${TRAV_STEP_OVER:-0.12}"
else
    TRAV_STEP_OVER="${TRAV_STEP_OVER:-$(python3 -c 'import sys, yaml; print(float(yaml.safe_load(open(sys.argv[1]))["height_band_layer"]["ros__parameters"]["step_over_height_max"]))' "${TRAV_HW_CONFIG}" 2>/dev/null || echo 0.03)}"
    # The dog's own steps are the only foot clearance there is (no FootRaiseHeight on its
    # firmware): ClassicWalk steps evenly, FreeWalk did not (mapping.sh passes this to
    # the dog-side robot_sport_bridge.py).
    [ "${TRAV_SEMANTIC}" = "true" ] && export GO2_SPORT_WALK_MODE="${GO2_SPORT_WALK_MODE:-classic}"
    # The dog-side bridge (scripts/tools/sport_bridge_features.py): fall recovery on by
    # default; --avoid walks through the firmware's obstacle avoidance.
    export GO2_SPORT_AUTO_RECOVERY="${GO2_SPORT_AUTO_RECOVERY:-1}"
    # Point-LIO's tilt held to the body IMU's gravity, and the dog's height to the floor
    # (scripts/nodes/go2_lidar3d_level.py; the dog sank under the floor at ~45 deg,
    # 2026-11-12). GO2_LIDAR3D_LEVEL=0: off. GO2_LIDAR3D_HOLD_HEIGHT=0: ramps / stairs.
    [ "${GO2_LIDAR3D_LEVEL:-1}" = 1 ] && export GO2_LIDAR3D_RAW=1
    [ "${GO2_SPORT_AVOID:-0}" = "1" ] && echo "[avoid] the dog's own obstacle avoidance is on (forward only; Nav2 still plans)"
fi
export TRAV_STEP_OVER
if [ "${TRAV_SEMANTIC}" = "true" ]; then
    # wifi_nav.sh rebuilds it when its source changed (tools/sync_ws_packages.sh);
    # the first build needs the go2-lidar3d container, which wifi_nav.sh creates.
    if [ ! -d "${NAV2_WIFI_DIR}/ws/install/semantic_traversability_layer" ]; then
        docker start "${CONTAINER_NAME}" >/dev/null 2>&1 && sleep 2 &&
            CONTAINER_NAME="${CONTAINER_NAME}" "${REPO_DIR}/scripts/tools/sync_ws_packages.sh" ||
            die "--semantic: the semantic_traversability_layer plugin is not built, and ${CONTAINER_NAME} is not there to build it in. Run one session without --semantic first (it creates the container and builds the plugin), or ./scripts/tools/sync_ws_packages.sh with the container running."
    fi
    echo "[3d] Traversability costmap layout (add-traversability-layers.sh, edits ${NAV2_WIFI_DIR})..."
    TARGET_REPO="${NAV2_WIFI_DIR}" GO2_CONTAINER="${CONTAINER_NAME}" bash "${TRAV_ADD}" 2>&1 | sed 's/^/    /' ||
        die "--semantic: add-traversability-layers.sh failed (see above); the costmap was not changed as asked."
    TRAV_COSTMAP="traversability (local: obstacle, height band ${TRAV_STEP_OVER}/0.22 m, semantic, inflation; global: obstacle, semantic, inflation)$( [ -z "${GO2_SPORT_WALK_MODE:-}" ] || echo "; dog walks ${GO2_SPORT_WALK_MODE}" )"
else
    if TARGET_REPO="${NAV2_WIFI_DIR}" GO2_CONTAINER="${CONTAINER_NAME}" bash "${TRAV_ADD}" --undo 2>&1 | sed 's/^/    /'; then
        TRAV_COSTMAP="standard (no --semantic)"
    else
        TRAV_COSTMAP="UNKNOWN: add-traversability-layers.sh --undo failed (see above)"
        echo "[3d] WARN: add-traversability-layers.sh --undo failed; continuing with the costmap as it is"
    fi
fi

T0="$(date +%s)"
if [ "${RESUME}" = "true" ]; then
    # Continue the newest map: RTAB-Map opens the existing database, adds this
    # run as a new session and links it to the old map when it recognises a
    # place. The original is copied first (.bak-*, not matched by *.db).
    PREV_DB="$(newest_db)"
    [ -n "${PREV_DB}" ] || die "--resume: no database in ${TWIN_DB_DIR} to resume."
    DB_NAME="$(basename "${PREV_DB}")"
    cp -p "${PREV_DB}" "${PREV_DB}.bak-$(date +%Y%m%d-%H%M%S)"
    DB_NOTE="resumed (backup ${DB_NAME}.bak-*)"
else
    DB_NAME="rtabmap-$(date +%Y%m%d-%H%M%S).db"
    DB_NOTE="new"
fi

echo "================================================================"
echo " Go2 3D digital twin (wifi_nav.sh + RTAB-Map + web dashboard)"
echo "================================================================"
echo "  RTAB-Map    : ${TWIN_MODE}, cloud ${TWIN_CLOUD_TOPIC}$( [ "${TWIN_MODE}" != lidar ] && echo ", camera ${TWIN_RGB_TOPIC}" )"
[ -n "${TWIN_CAMERA_INFO_FILE:-}" ] && echo "  Calibration : ${TWIN_CAMERA_INFO_FILE}"
[ "${TWIN_CAMERA_OBSTACLES}" = 1 ] && echo "  Obstacles   : camera depth (LiDAR-scaled) -> Nav2 costmap source 'camera'"
# wifi_nav.sh adds (or, without this flag, removes) the costmap camera source.
export CAMERA_OBSTACLES="${TWIN_CAMERA_OBSTACLES}"
# wifi_nav.sh switches the obstacle layer to a VoxelLayer (or, without --voxel, back).
export VOXEL_COSTMAP="${TWIN_VOXEL}"
echo "  Voxels      : $( [ "${TWIN_VOXEL}" = 1 ] && echo "3D VoxelLayer (0.1 m x 16 voxels, LiDAR /lidar3d/obstacle_points$( [ "${TWIN_CAMERA_OBSTACLES}" = 1 ] && echo " + front camera")) -> /global_costmap/voxel_grid, /local_costmap/voxel_grid" || echo "2D ObstacleLayer (default; --voxel for the 3D VoxelLayer)")"
on_if_camera() { [ "$1" = 1 ] && { [ "${TWIN_MODE}" = auto ] || [ "${TWIN_MODE}" = camera ] || [ "${TWIN_MODE}" = fusion ]; } && echo "on if the camera publishes" || echo off; }
echo "  YOLO        : $(on_if_camera "${TWIN_YOLO}")"
echo "  YOLO → Nav2 : ${YOLO_COSTMAP}"
echo "  VLM         : $(on_if_camera "${TWIN_VLM}")$( [ "${TWIN_VLM}" = 1 ] && echo " (${TWIN_VLM_MODEL:-llava:7b} at ${TWIN_VLM_URL:-http://localhost:11434/api/generate}; $( [ "${TWIN_VLM_ACT}" = 1 ] && echo "${TWIN_VLM_CONFIRM}x BLOCKED -> pause + dock" || echo "report only" ))" )"
echo "  Localize    : $( [ "${TWIN_AUTOLOCALIZE}" = 1 ] && echo "auto: /initialpose at the dock (0 0 0) on start" || echo "manual" )"
echo "  Survey      : $( [ "${TWIN_SURVEY_AUTO:-0}" = 1 ] && echo "AUTO: explore, rooms, categorize each, report, dock (no user input)" || echo "on demand (dashboard Auto Survey)" )"
echo "  Battery     : $( [ "${TWIN_BATTERY}" = 1 ] && echo "dock below ${TWIN_BATTERY_LOW} % (to ${TWIN_DOCK}), explorer blocked until ${TWIN_BATTERY_RESUME} %" || echo "monitor only" )"
echo "  Inspect     : $( [ "${TWIN_INSPECT}" = 1 ] && echo "on: dashboard Inspect -> walk to the point -> IK arm scan (inspection.log)" || echo "off (--ai)" )"
echo "  Periscope   : $( [ "${TWIN_PERISCOPE}" = 1 ] && echo "on: a /periscope_point (no dashboard button) -> table edge -> arm periscope pose (table_search.log)" || echo "off (--ai)" ); wrist camera $( [ "${TWIN_WRIST_CAMERA}" = 1 ] && echo "in the costmap" || echo "not in the costmap (--wrist-camera)" )"
echo "  Database    : ${TWIN_DB_DIR}/${DB_NAME}  [${DB_NOTE}]"
echo "  Dashboard   : $( [ "${TWIN_WEB}" = 1 ] && echo "port ${TWIN_WEB_PORT}" || echo off ), rosbridge $( [ "${TWIN_ROSBRIDGE}" = 1 ] && echo "port ${TWIN_ROSBRIDGE_PORT}" || echo off )$( [ "${TWIN_FOXGLOVE}" = 1 ] && echo ", foxglove_bridge port ${TWIN_FOXGLOVE_PORT}" )"
case "${DRIVE}" in
    hybrid) echo "  Drive       : hybrid (forward-facing like diff; steps back / sideways only to get unstuck)" ;;
    omni)   echo "  Drive       : omni (MPPI: forward, reverse and sidestep while driving)" ;;
    diff)   echo "  Drive       : diff (forward arcs; recovery only steps back)" ;;
esac
echo "  Costmap     : ${TRAV_COSTMAP}"
[ "${TRAV_CRAWL}" = "off" ] || echo "  Step over   : ${TRAV_CRAWL} (step_over_coordinator; log ws/log/3d/traversability/crawl.log)"
if [ "${TRAV_SEMANTIC}" = "true" ]; then
    if [ "${SIM}" = "true" ]; then
        TRAV_GAIT_NOTE="gazebo: the sim's legs follow /gait/command"
    elif [ "${GAIT_ENABLE_HARDWARE}" != "true" ]; then
        TRAV_GAIT_NOTE="decisions logged only (/gait/command; --hardware for the sport_client backend)"
    elif [ "${GAIT_DRY_RUN}" = "true" ]; then
        TRAV_GAIT_NOTE="sport_client, DRY RUN: logs FootRaiseHeight, sends nothing (--send-gait to send)"
    else
        TRAV_GAIT_NOTE="sport_client, ACTIVE: FootRaiseHeight sent to the dog"
    fi
    echo "  Traversal   : LiDAR clusters + costmap backstop; camera: ${TRAV_CAMERA_NOTE}"
    echo "  Gait        : ${TRAV_GAIT_NOTE}; NORMAL again on exit"
    # wifi_nav.sh runs this first in its cleanup, while go2-lidar3d still runs.
    GO2_STOP_HOOK="$(trav_stop_cmd)"
    export GO2_STOP_HOOK
else
    echo "  Gait        : off (--semantic for traversability)"
fi
echo "  wifi_nav.sh : ${PASSTHRU[*]:-(defaults)}"
echo "  The 3D stack starts once the session's ROS nodes are up."
echo

# D1 arm -> /d1_arm/joint_states and /d1_arm/command (orbit, scan, periscope), on the
# host (arm_state_bridge.py; it waits for rosbridge and the arm by itself).
# Wired DDS when the arm port has a cable link, else through the Go2's bridge.
ARM_STATE_PID=""
start_arm_state() {
    [ "${TWIN_ARM}" = 1 ] || return 0
    local robot args=()
    # shellcheck disable=SC2016
    robot="$(bash -c 'source "$1"; [ "$(cat "/sys/class/net/${ARM_IFACE}/carrier" 2>/dev/null)" = 1 ] \
        || go2_known_robot_ip' _ "${SCRIPT_DIR}/go2_net.sh" 2>/dev/null || true)"
    [ -n "${robot}" ] && args=(--robot "${robot}")
    python3 -u "${NODES_DIR}/arm_state_bridge.py" "${args[@]}" --rosbridge "localhost:${TWIN_ROSBRIDGE_PORT}" \
        --orbit-log "${TWIN_LOG_DIR}/arm_orbit.log" > "${TWIN_LOG_DIR}/arm_state.log" 2>&1 &
    ARM_STATE_PID=$!
    echo "[3d] D1 arm state: $([ -n "${robot}" ] && echo "through the Go2 at ${robot}" || echo "wired DDS") (log ${TWIN_LOG_DIR}/arm_state.log)"
}

WATCH_PID=""
CLEANED_UP="false"
cleanup() {
    [ "${CLEANED_UP}" = "true" ] && return 0
    CLEANED_UP="true"
    if [ -n "${WATCH_PID}" ]; then
        kill "${WATCH_PID}" 2>/dev/null || true
        wait "${WATCH_PID}" 2>/dev/null || true
    fi
    # Normally already done by wifi_nav.sh's GO2_STOP_HOOK; a no-op then.
    [ "${TRAV_SEMANTIC}" = "true" ] && { bash -c "$(trav_stop_cmd)" >/dev/null 2>&1 || true; }
    kill_battery_manager
    [ -n "${EXECUTOR_PID:-}" ] && { kill "${EXECUTOR_PID}" 2>/dev/null || true; }
    [ -n "${VLM_GUARD_PID:-}" ] && { kill "${VLM_GUARD_PID}" 2>/dev/null || true; }
    if [ -n "${ARM_STATE_PID}" ]; then
        kill "${ARM_STATE_PID}" 2>/dev/null || true   # stops a running orbit scan first
        wait "${ARM_STATE_PID}" 2>/dev/null || true
    fi
    stop_twin
    if [ -f "${TWIN_DB_DIR}/${DB_NAME}" ]; then
        boot_say "Map saved: ${TWIN_DB_DIR}/${DB_NAME} ($(du -h "${TWIN_DB_DIR}/${DB_NAME}" | cut -f1)). Done."
        echo "[3d] Export to PLY:  $0 --export"
    fi
    stop_hub
    end_quiet_terminal
}
trap cleanup EXIT
# Runs after wifi_nav.sh (which gets the same Ctrl+C) has finished its own teardown.
trap 'exit 130' INT
trap 'exit 143' TERM

mkdir -p "${TWIN_LOG_DIR}"
start_arm_state
# The VLM's llama-server (Ollama on this computer) grows ~1 GB of RAM a minute while it
# gets camera images; the workstation froze at ~7 GB (2026-11-17/18). The guard unloads
# the model above GO2_VLM_MAX_GB (4) or when RAM runs low; the next request reloads it (7 s).
VLM_GUARD_PID=""
vlm_url="${TWIN_VLM_URL:-${TRAV_OLLAMA_URL:-http://localhost:11434}}"
if { [ "${TWIN_VLM}" = 1 ] || [ "${TRAV_SEMANTIC}" = "true" ]; } &&
   [[ "${vlm_url}" == *://localhost* || "${vlm_url}" == *://127.0.0.1* ]] && [ "${GO2_VLM_GUARD:-1}" = 1 ]; then
    python3 -u "${REPO_DIR}/scripts/tools/ollama_mem_guard.py" --url "${vlm_url}" --parent $$ \
        > "${TWIN_LOG_DIR}/vlm_guard.log" 2>&1 &
    VLM_GUARD_PID=$!
    echo "[3d] VLM memory guard: unload above ${GO2_VLM_MAX_GB:-4} GB (log ${TWIN_LOG_DIR}/vlm_guard.log)"
fi
# --step-over-crawl crawl: the laptop runs the crawl on the dog over SSH when the
# coordinator asks (the containers have no SSH to the dog).
EXECUTOR_PID=""
if [ "${TRAV_CRAWL}" = "crawl" ]; then
    mkdir -p "${NAV2_WIFI_DIR}/ws/log/3d/step_over"
    # --sim: the crawl replays on the Gazebo legs inside go2-lidar3d instead of SSH to the dog.
    exec_args=()
    [ "${SIM}" = "true" ] && exec_args=(--sim)
    python3 -u "${REPO_DIR}/scripts/tools/step_over_executor.py" "${NAV2_WIFI_DIR}/ws/log/3d/step_over" \
        "${exec_args[@]}" > "${TWIN_LOG_DIR}/step_over_executor.log" 2>&1 &
    EXECUTOR_PID=$!
fi
# Before the watcher starts: it prints phase 4 at once.
progress 3 "Starting the navigation session (SSH to the dog, Point-LIO, relay, Nav2, RViz)..."
start_twin_when_ready &
WATCH_PID=$!

status=0
# On Ctrl+C the first cleanup to run (mapping.sh's on the robot, wifi_nav.sh's
# in the sim) starts go2-3d's map save at once, alongside the rest; this
# script's cleanup only waits for it (bash runs our own trap last).
export GO2_STOP_EARLY="${TWIN_CONTAINER}"
boot_stage session run "wifi_nav.sh: relay, Point-LIO, Nav2, RViz"
boot_say "Checks OK · image OK · starting the session (RViz opens)…"
bash "${WIFI_NAV}" "${PASSTHRU[@]}" || status=$?
exit "${status}"
