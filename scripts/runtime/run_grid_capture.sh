#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# run_grid_capture.sh: the dense grid-capture baseline (headless Gazebo, no GUI).
#
#   ./scripts/runtime/run_grid_capture.sh                  # all 60 points
#   ./scripts/runtime/run_grid_capture.sh --limit 3        # a dry run: the first 3 points
#   ./scripts/runtime/run_grid_capture.sh --resume         # retry the failed points (EXEC_FAIL etc.) and any a hang (exit 42) left out
#   ./scripts/runtime/run_grid_capture.sh --world cropking_nft46_basil   # another species' rack
#       (default out: data/grid_capture_baseline/species/basil/)
#   Options: --d M (plant distance from the arm base, 0.80) --out DIR --keep-sim
#            --world W (gazebo/worlds/W; default cropking_nft46, the lettuce baseline)
#
# 1. Brings up the simulation as the demo does (run_sim_demo.sh --health --keep: Gazebo server,
#    Nav2, MoveIt on domain 66, the D435i on the claw) unless go2-sim is already running.
# 2. Copies scripts/nodes/grid_capture.py (+ orbit_waypoints.py and the trial base classes it
#    reuses) into go2-sim and runs it there (docs in grid_capture.py's header).
# 3. Copies the result to data/grid_capture_baseline/ (PNGs are git-ignored; metadata.csv and
#    README.md are committed) and stops the simulation.
#
# No `set -u`: the ROS setup scripts it sources trip on it.
# ---------------------------------------------------------------------------
set -eo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$REPO"
OUT=""
WORLD=cropking_nft46
D=0.80 LIMIT=0 RESUME=0 KEEP_SIM=0
while [ $# -gt 0 ]; do
    case "$1" in
        --d) D="$2"; shift ;;
        --out) OUT="$2"; shift ;;
        --world) WORLD="$2"; shift ;;
        --limit) LIMIT="$2"; shift ;;
        --resume) RESUME=1 ;;
        --keep-sim) KEEP_SIM=1 ;;
        -h|--help) awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
if [ -z "$OUT" ]; then
    if [ "$WORLD" = cropking_nft46 ]; then OUT="$REPO/data/grid_capture_baseline"
    else OUT="$REPO/data/grid_capture_baseline/species/${WORLD#cropking_nft46_}"; fi
fi
SIM=go2-sim
mkdir -p "$OUT"
log() { echo "[grid $(date +%H:%M:%S)] $*"; }

down() {  # the session (wifi_nav.sh --sim, left up by --keep) and the simulation
    local p g
    p=$(pgrep -f "bash ./scripts/runtime/wifi_nav.sh --sim" | head -1 || true)
    if [ -n "$p" ]; then
        g=$(ps -o pgid= -p "$p" | tr -d ' ')
        kill -INT -- "-$g" 2>/dev/null || true
        for _ in $(seq 1 30); do kill -0 "$p" 2>/dev/null || break; sleep 2; done
        kill -0 "$p" 2>/dev/null && kill -KILL -- "-$g" 2>/dev/null || true
    fi
    ./gazebo/run_sim.sh down >/dev/null 2>&1 || true
}

if docker ps -q --filter "name=^${SIM}$" | grep -q .; then
    log "reusing the running simulation"
else
    log "starting the simulation (run_sim_demo.sh --health --keep)"
    HEALTH_DIR="$(mktemp -d)"
    DEMO_WORLD="$WORLD" ./scripts/runtime/run_sim_demo.sh --health --keep --out "$HEALTH_DIR" > "$HEALTH_DIR/stack.log" 2>&1 \
        || { log "the health check failed: $HEALTH_DIR/stack.log"; down; exit 4; }
    grep "HEALTH" "$HEALTH_DIR/stack.log" | tail -1
fi

docker exec "$SIM" mkdir -p /tmp/grid_src /tmp/grid_out
docker cp "$REPO/scripts/nodes/grid_capture.py" "$SIM:/tmp/grid_src/" >/dev/null
docker cp "$REPO/scripts/nodes/orbit_waypoints.py" "$SIM:/tmp/grid_src/" >/dev/null
docker cp "$REPO/src/d1_moveit_config/scripts/servo_demo_trials.py" "$SIM:/tmp/grid_src/" >/dev/null
docker cp "$REPO/src/d1_moveit_config/scripts/full_mission_test.py" "$SIM:/tmp/grid_src/" >/dev/null
ARGS="--d $D --out /tmp/grid_out --world-json /sim/worlds/$WORLD.json"
[ "$LIMIT" != 0 ] && ARGS="$ARGS --limit $LIMIT"
if [ "$RESUME" = 1 ]; then
    ARGS="$ARGS --resume"
    [ -f "$OUT/metadata.csv" ] && docker cp "$OUT/metadata.csv" "$SIM:/tmp/grid_out/metadata.csv" >/dev/null
else
    docker exec "$SIM" bash -c "rm -rf /tmp/grid_out && mkdir -p /tmp/grid_out"
fi

log "grid capture: $ARGS"
code=0
docker exec "$SIM" bash -c "source /opt/ros/humble/setup.bash; source /tmp/moveit_ws/install/setup.bash; \
    export ROS_DOMAIN_ID=66 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///tmp/sim-gen/cyclonedds.xml \
    GZ_PARTITION=go2sim GZ_IP=127.0.0.1 MISSION_DIR=/tmp/grid_src; \
    timeout 3600 python3 -u /tmp/grid_src/grid_capture.py $ARGS" 2>&1 | grep --line-buffered -E "^\[grid\]|Traceback|Error" || true
code=${PIPESTATUS[0]}

docker cp "$SIM:/tmp/grid_out/." "$OUT/" >/dev/null 2>&1 || true
log "copied to $OUT (exit $code)"
if [ "$code" = 42 ] || [ "$code" = 124 ]; then
    log "the simulation hung: restart it and run again with --resume"
fi
[ "$KEEP_SIM" = 1 ] || down
exit "$code"
