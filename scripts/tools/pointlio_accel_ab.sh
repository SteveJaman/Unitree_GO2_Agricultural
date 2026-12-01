#!/usr/bin/env bash
# pointlio_accel_ab.sh: switch Point-LIO between gyro-only (run A) and accelerometer +
# gravity (run B) for the A/B walk in docs/hardware/pointlio_accel_test.md, and check
# what a run actually loaded.
#
#   ./scripts/tools/pointlio_accel_ab.sh status         # which settings the next run gets
#   ./scripts/tools/pointlio_accel_ab.sh on             # run B settings (only the 4 lines)
#   ./scripts/tools/pointlio_accel_ab.sh restore        # back to git's file (run A / normal)
#   ./scripts/tools/pointlio_accel_ab.sh check [RUN]    # what RUN used (default: newest run)
#
# Only the config file in the go2-nav2-wifi checkout changes. mapping.sh copies go2_nav2
# to the robot on every start, so the next session picks it up; nothing to rebuild.
set -euo pipefail

NAV_REPO="${GO2_NAV_REPO:-$HOME/files/go2-nav2-wifi}"
REL="go2_nav2/config/pointlio_go2.yaml"
CFG="$NAV_REPO/$REL"
RUNS="$NAV_REPO/ws/maps/lidar3d"

die() { echo "ERROR: $*" >&2; exit 1; }
[[ -f "$CFG" ]] || die "no $CFG (set GO2_NAV_REPO)"

# The four lines and their values. Must match pointlio_go2.yaml's indentation.
mode_of() {  # file -> gyro-only | accel | mixed
    local f="$1" a g gv gi
    a=$(grep -cE '^\s+use_acceleration: true\b' "$f" || true)
    g=$(grep -cE '^\s+gravity_align: true\b' "$f" || true)
    gv=$(grep -cE '^\s+gravity: \[0\.0, 0\.0, -9\.81\]' "$f" || true)
    gi=$(grep -cE '^\s+gravity_init: \[0\.0, 0\.0, -9\.81\]' "$f" || true)
    case "$a$g$gv$gi" in
        1111) echo accel ;;
        0000) echo gyro-only ;;
        *)    echo "mixed (use_acceleration=$a gravity_align=$g gravity=$gv gravity_init=$gi)" ;;
    esac
}

git_clean() { [[ -z "$(git -C "$NAV_REPO" status --porcelain -- "$REL")" ]]; }

cmd_status() {
    local m; m=$(mode_of "$CFG")
    echo "Next session: $m   ($CFG)"
    if git_clean; then echo "File matches git (normal settings)."
    else echo "File differs from git:"; git -C "$NAV_REPO" --no-pager diff --stat -- "$REL"; fi
}

cmd_on() {
    git_clean || die "$REL already differs from git; run 'restore' first (or look at: git -C $NAV_REPO diff -- $REL)"
    [[ "$(mode_of "$CFG")" == gyro-only ]] || die "git's file isn't gyro-only; nothing to switch"
    cp "$CFG" "$CFG.gyro-only"
    sed -i -E \
        -e 's/^(\s+use_acceleration:) false\b/\1 true/' \
        -e 's/^(\s+gravity_align:) false\b/\1 true/' \
        -e 's/^(\s+gravity:) \[0\.0, 0\.0, 0\.0\]/\1 [0.0, 0.0, -9.81]/' \
        -e 's/^(\s+gravity_init:) \[0\.0, 0\.0, 0\.0\]/\1 [0.0, 0.0, -9.81]/' \
        "$CFG"
    local m; m=$(mode_of "$CFG")
    if [[ "$m" != accel ]] || [[ "$(git -C "$NAV_REPO" diff --numstat -- "$REL" | cut -f1)" != 4 ]]; then
        cp "$CFG.gyro-only" "$CFG"
        die "edit didn't give exactly the 4 lines ($m); file put back"
    fi
    git -C "$NAV_REPO" --no-pager diff -U0 -- "$REL" | grep -E '^[-+]\s'
    echo
    echo "Run B settings ON. Keep the dog completely still for 10 s after start."
    echo "Afterwards: $0 restore"
}

cmd_restore() {
    git -C "$NAV_REPO" checkout -- "$REL"
    rm -f "$CFG.gyro-only"
    git_clean || die "$REL still differs from git"
    echo "Restored: $(mode_of "$CFG"), file matches git."
}

cmd_check() {
    local run="${1:-}"
    if [[ -z "$run" ]]; then
        run=$(ls -1dt "$RUNS"/run-* 2>/dev/null | head -1) || true
        [[ -n "$run" ]] || die "no runs in $RUNS"
    elif [[ ! -d "$run" ]]; then
        run="$RUNS/$run"
    fi
    [[ -d "$run" ]] || die "no run folder $run"
    echo "Run: $(basename "$run")"
    if [[ -f "$run/pointlio.yaml" ]]; then
        echo "  loaded config : $(mode_of "$run/pointlio.yaml")"
    else
        echo "  loaded config : (no pointlio.yaml in the run folder)"
    fi
    if [[ -f "$run/input.json" ]]; then
        echo "  input.json    : $(grep -oE '"imu_acceleration_used": (true|false)' "$run/input.json" || echo 'imu_acceleration_used missing')"
    fi
    local log
    for log in "$run"/*.log "$run"/../*.log; do
        [[ -f "$log" ]] || continue
        grep -hoE 'full IMU|gyro only; acceleration input disabled' "$log" 2>/dev/null | head -1 \
            | sed "s|^|  backend said  : |;s|\$| ($(basename "$log"))|"
    done
    [[ -d "$run/sensors" ]] && echo "  sensor bag    : yes (GO2_RECORD=1)" || echo "  sensor bag    : no (run without GO2_RECORD=1?)"
}

case "${1:-status}" in
    status)  cmd_status ;;
    on)      cmd_on ;;
    restore|off) cmd_restore ;;
    check)   shift; cmd_check "${1:-}" ;;
    -h|--help) sed -n '2,12p' "$0" ;;
    *) die "unknown command '$1' (status | on | restore | check [RUN])" ;;
esac
