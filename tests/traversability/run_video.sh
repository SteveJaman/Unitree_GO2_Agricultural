#!/bin/bash
# Film one trial per mode with the chase camera, for the report's video.
# The sim must run with SIM_CHASE=1 (a camera that travels with the robot, frames saved to
# /tmp/chase). It sits beside the robot at leg height by default; add SIM_CHASE_VIEW=top for
# a third-person view from behind and above (the route and the objects ahead):
#   GO2_HOST_IP=127.0.0.1 SIM_ARM=0 SIM_WORLD=greenhouse_aisle SIM_SPAWN="0 0 0" \
#     SIM_CAMERA=1 SIM_CONTACTS=1 SIM_GAIT=1 SIM_CHASE=1 ./gazebo/run_sim.sh up
#   WORLD=greenhouse_aisle SEED=2001 TIMEOUT=150 TRAV_OLLAMA_URL=http://localhost:11434 \
#     tests/traversability/run_video.sh OUT_DIR "traversability traversability_semantic"
# Then: python3 tests/traversability/make_video_decisions.py OUT_DIR gazebo/worlds/greenhouse_aisle.json
# Each mode is an ordinary run_all.sh trial (same stack and logs) with the chase frames
# copied to OUT_DIR/<mode>1/chase/.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:?OUT_DIR}"
MODES_V="${2:-traversability traversability_semantic}"
GZ='export GZ_PARTITION=go2sim GZ_IP=127.0.0.1'
mkdir -p "$OUT"
for m in $MODES_V; do
    docker exec go2-sim bash -c 'rm -rf /tmp/chase; mkdir -p /tmp/chase'
    # A subscriber keeps the chase camera rendering for the whole trial.
    docker exec -d go2-sim bash -c "$GZ; exec timeout 1200 gz topic -e -t /chase/image > /dev/null"
    COSTMAP_PERIOD="${COSTMAP_PERIOD:-1}" MODES="$m" bash "$HERE/run_all.sh" "$OUT" "1"
    docker exec go2-sim pkill -f "gz topic -e -t /chase/image"
    [ -f "$OUT/${m}1/legs.json" ] || { echo "ERROR: $m trial did not complete; stopping" >&2; exit 1; }
    mkdir -p "$OUT/${m}1/chase"
    docker cp go2-sim:/tmp/chase/. "$OUT/${m}1/chase/" >/dev/null
    echo "$m: $(ls "$OUT/${m}1/chase" | wc -l) chase frames"
done
