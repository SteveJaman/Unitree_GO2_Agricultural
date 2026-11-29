#!/bin/bash
# The Nov 2026 semantic campaign end to end: both worlds, every mode, the video, the reports.
#   bash tests/traversability/run_campaign.sh [RESULTS_ROOT]      (default ~/trav_results)
# Steps (skip any with SKIP="aisle video cluttered report"):
#   aisle      greenhouse_aisle, height only / VLM / true labels, seeds 2001-2010   (~2.5 h)
#   video      one chase-camera trial per mode in the aisle                          (~15 min)
#   cluttered  cluttered_items, baseline / height only / VLM / true labels, 1234-1243 (~3 h)
#   report     analyze.py, analyze_semantic.py, decisions_report.py, the videos
# Trials that already have legs.json are not re-run by run_all.sh, so a stopped
# campaign resumes where it stopped. Needs the sim image, the go2-lidar3d and go2-yolo
# containers (run_all.sh) and Ollama with qwen2.5vl. Plan: docs/simulation/greenhouse_aisle.md.
set -u
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
ROOT="${1:-$HOME/trav_results}"
SKIP="${SKIP:-}"
T="$REPO/tests/traversability"
OLLAMA="${TRAV_OLLAMA_URL:-http://localhost:11434}"
TEN="1 2 3 4 5 6 7 8 9 10"
cd "$REPO"

sim_up() {   # world, extra env
    ./gazebo/run_sim.sh down >/dev/null 2>&1
    env GO2_HOST_IP=127.0.0.1 SIM_ARM=0 SIM_WORLD="$1" SIM_SPAWN="0 0 0" SIM_CAMERA=1 SIM_CONTACTS=1 \
        SIM_GAIT=1 SIM_CHASE=1 ./gazebo/run_sim.sh up | tail -2
}
skip() { [[ " $SKIP " == *" $1 "* ]]; }
common=(env COSTMAP_PERIOD=1 TRAV_OLLAMA_URL="$OLLAMA" ORACLE_LATENCY_S="${ORACLE_LATENCY_S:-1.0}")

if ! skip aisle || ! skip video; then
    sim_up greenhouse_aisle
fi
if ! skip aisle; then
    echo "== aisle matrix"
    "${common[@]}" WORLD=greenhouse_aisle SEED=2001 TIMEOUT=150 \
        MODES="traversability traversability_semantic traversability_oracle" \
        bash "$T/run_all.sh" "$ROOT/aisle" "$TEN"
fi
if ! skip video; then
    echo "== video"
    "${common[@]}" WORLD=greenhouse_aisle SEED=2001 TIMEOUT=150 \
        bash "$T/run_video.sh" "$ROOT/video" "traversability traversability_semantic traversability_oracle"
fi
if ! skip cluttered; then
    echo "== cluttered matrix"
    sim_up cluttered_items
    "${common[@]}" WORLD=cluttered_items SEED=1234 TIMEOUT=90 \
        MODES="baseline traversability traversability_semantic traversability_oracle" \
        bash "$T/run_all.sh" "$ROOT/cluttered" "$TEN"
fi
if ! skip report; then
    echo "== reports"
    OUTR="$REPO/docs/simulation/results/rerun_2026-11"
    for w in aisle:greenhouse_aisle:lettuce_1 cluttered:cluttered_items:laptop_1; do
        IFS=: read -r name world focus <<< "$w"
        R="$ROOT/$name"; O="$OUTR/$name"; W="$REPO/gazebo/worlds/$world.json"
        [ -d "$R" ] || continue
        mkdir -p "$O"
        python3 "$T/analyze.py" "$R" "$O" "$W" > "$O/analyze.log" 2>&1
        for m in semantic oracle; do   # analyze_semantic.py scores every trial it finds: one mode per folder
            S="$ROOT/.subsets/$name/$m"; rm -rf "$S"; mkdir -p "$S"
            ln -s "$R"/traversability_"$m"[0-9]* "$S"/ 2>/dev/null
            python3 "$T/analyze_semantic.py" "$S" "$O/labels_$m" "$W" > /dev/null 2>&1
        done
        python3 "$T/decisions_report.py" "$R" "$W" "$O" --focus "$focus" > "$O/decisions.log" 2>&1
        echo "$name: $O/decisions.md"
    done
    [ -d "$ROOT/video" ] && python3 "$T/make_video_decisions.py" "$ROOT/video" gazebo/worlds/greenhouse_aisle.json
fi
