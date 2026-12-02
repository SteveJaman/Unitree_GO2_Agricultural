#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# run_semantic_nbv.sh: the live next-best-view test (headless Gazebo, no GUI). The arm picks its
# own camera views with the semantic planner (scripts/nodes/semantic_nbv_node.py), against the
# fixed sweep and random views on the same candidates and budget.
#
#   ./scripts/runtime/run_semantic_nbv.sh                          # 4 policies x 3 trials, lettuce
#   ./scripts/runtime/run_semantic_nbv.sh --policies "semantic predefined" --trials 1
#   ./scripts/runtime/run_semantic_nbv.sh --world cropking_nft46_lesion --plant lettuce_0_4 \
#       --model ~/.cache/go2-yolo/lettuce_lesion_yolo11s.pt       # a diseased plant
#   ./scripts/runtime/run_semantic_nbv.sh --policies "ssl_voxel semantic predefined" --trials 5
#                                    # with SSL-Semantic-NBV's own planner and arm control (below)
#   Options: --world W --plant NAME --model PT --d M (0.40) --trials N --policies "..." --out DIR
#            --ssl-target plant|lesion (default: lesion on a *lesion* world, else plant)
#            --ssl-root DIR (their clone, default ~/files/ext/SSL-Semantic-NBV)
#
# 1. Starts the simulation as the demo does (run_sim_demo.sh --health --keep) unless go2-sim runs.
# 2. Starts the host-side detector (scripts/tools/plant_study/nbv_detector.py --container go2-sim):
#    it copies the node's frames out of the container and its replies back in. With the policy
#    ssl_voxel also SSL-Semantic-NBV's planner (scripts/tools/plant_study/ssl_nbv_bridge/, GPL-3.0,
#    which imports their clone unchanged), over the same exchange.
# 3. Copies the planner, the node and the orbit code it reuses into go2-sim and runs each
#    policy x trial (trial t uses seed t for the plant-centre guess, the same for every policy).
#    A Gazebo hang (exit 42) restarts the simulation and repeats that run (up to 3 times).
# 4. Scores every run with coverage_eval.py (the orbit study's coverage) and writes the table.
# Raw runs (frames) go to log/nbv_live/<world>/ (git-ignored); the summary to results/nbv_live/.
#
# No `set -u`: the ROS setup scripts it sources trip on it.
# ---------------------------------------------------------------------------
set -eo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$REPO"
WORLD=cropking_nft46 PLANT="" MODEL="$HOME/.cache/go2-yolo/lettuce_yolo11s.pt" D=0.40 TRIALS=3
POLICIES="semantic predefined random nocost" OUT="" KEEP_SIM=0
SSL_TARGET="" SSL_ROOT="$HOME/files/ext/SSL-Semantic-NBV"
while [ $# -gt 0 ]; do
    case "$1" in
        --world) WORLD="$2"; shift ;;
        --plant) PLANT="$2"; shift ;;
        --model) MODEL="$2"; shift ;;
        --d) D="$2"; shift ;;
        --trials) TRIALS="$2"; shift ;;
        --policies) POLICIES="$2"; shift ;;
        --out) OUT="$2"; shift ;;
        --keep-sim) KEEP_SIM=1 ;;
        --ssl-target) SSL_TARGET="$2"; shift ;;
        --ssl-root) SSL_ROOT="$2"; shift ;;
        -h|--help) awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
TAG="$WORLD${PLANT:+_$PLANT}"
case "$WORLD" in *lesion*) SSL_TARGET="${SSL_TARGET:-lesion}" ;; *) SSL_TARGET="${SSL_TARGET:-plant}" ;; esac
# an explicit --out (a smoke test) keeps its report beside it, not over results/nbv_live/
if [ -n "$OUT" ]; then RES="$OUT/report"; else RES="$REPO/results/nbv_live/$TAG"; fi
OUT="${OUT:-$REPO/log/nbv_live/$TAG}"
mkdir -p "$OUT/runs" "$RES"
SIM=go2-sim
log() { echo "[nbv $(date +%H:%M:%S)] $*"; }

down() {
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
up() {
    if docker ps -q --filter "name=^${SIM}$" | grep -q .; then return 0; fi
    log "starting the simulation ($WORLD)"
    local h; h="$(mktemp -d)"
    DEMO_WORLD="$WORLD" ./scripts/runtime/run_sim_demo.sh --health --keep --out "$h" > "$h/stack.log" 2>&1 \
        || { log "the health check failed: $h/stack.log"; down; return 4; }
    grep "HEALTH" "$h/stack.log" | tail -1
}

python3 -u scripts/tools/plant_study/nbv_detector.py --model "$MODEL" --container "$SIM" --io "$OUT/detector_io" \
    > "$OUT/detector.log" 2>&1 &
DET=$!
SSLP=""
case " $POLICIES " in *" ssl_voxel "*)
    [ -d "$SSL_ROOT/src/active_vision" ] || { echo "no SSL-Semantic-NBV clone at $SSL_ROOT (git clone https://github.com/WUR-ABE/SSL-Semantic-NBV)" >&2; exit 2; }
    python3 -u scripts/tools/plant_study/ssl_nbv_bridge/ssl_voxel_server.py --ssl-root "$SSL_ROOT" --container "$SIM" \
        --target "$SSL_TARGET" --io "$OUT/ssl_io" > "$OUT/ssl_voxel.log" 2>&1 &
    SSLP=$! ;;
esac
trap 'kill $DET $SSLP 2>/dev/null || true' EXIT

for t in $(seq 0 $((TRIALS - 1))); do
    for p in $POLICIES; do
        rid="${p}_t${t}"
        if [ -f "$OUT/runs/$rid/run.json" ]; then log "$rid: done before, skipped"; continue; fi
        for attempt in 1 2 3; do
            up
            docker exec "$SIM" mkdir -p /tmp/nbv_src /tmp/nbv_out /tmp/nbv_io
            # the candidate IK cache of this trial seed (from an earlier run, possibly before a restart)
            [ -f "$OUT/candidates_seed$t.json" ] && docker cp "$OUT/candidates_seed$t.json" "$SIM:/tmp/nbv_out/" >/dev/null
            for f in scripts/nodes/semantic_nbv.py scripts/nodes/semantic_nbv_node.py scripts/nodes/orbit_waypoints.py \
                     src/d1_moveit_config/scripts/servo_demo_trials.py src/d1_moveit_config/scripts/full_mission_test.py; do
                docker cp "$REPO/$f" "$SIM:/tmp/nbv_src/" >/dev/null
            done
            log "$rid (attempt $attempt)"
            set +e  # keep the node's exit code (a trailing `|| true` reset PIPESTATUS: crashes were not retried)
            docker exec "$SIM" bash -c "source /opt/ros/humble/setup.bash; source /tmp/moveit_ws/install/setup.bash; \
                export ROS_DOMAIN_ID=66 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///tmp/sim-gen/cyclonedds.xml \
                GZ_PARTITION=go2sim GZ_IP=127.0.0.1 MISSION_DIR=/tmp/nbv_src; \
                timeout 2400 python3 -u /tmp/nbv_src/semantic_nbv_node.py --policy $p --seed $t --d $D \
                --world-json /sim/worlds/$WORLD.json ${PLANT:+--plant $PLANT} --ssl-target $SSL_TARGET --out /tmp/nbv_out --run-id $rid" 2>&1 \
                | grep --line-buffered -E "^\[nbv\]|Traceback|Error"
            code=${PIPESTATUS[0]}
            set -e
            docker cp "$SIM:/tmp/nbv_out/$rid" "$OUT/runs/" >/dev/null 2>&1 || true
            docker cp "$SIM:/tmp/nbv_out/candidates_seed$t.json" "$OUT/" >/dev/null 2>&1 || true
            if [ "$code" = 0 ]; then break; fi
            log "$rid: exit $code; restarting the simulation"
            rm -rf "$OUT/runs/$rid"
            down
        done
    done
done
kill $DET $SSLP 2>/dev/null || true

log "scoring with coverage_eval.py"
python3 scripts/nodes/coverage_eval.py --runs "$OUT/runs" --world-json "gazebo/worlds/$WORLD.json" \
    --model "$MODEL" --csv "$OUT/nbv_waypoints.csv" > "$OUT/coverage.log" 2>&1 || log "coverage_eval failed: $OUT/coverage.log"
python3 scripts/tools/plant_study/nbv_live_report.py --runs "$OUT/runs" --coverage "$OUT/nbv_waypoints_frames.csv" \
    --out "$RES" || log "the report failed"
[ "$KEEP_SIM" = 1 ] || down
log "ALLDONE -> $RES"
