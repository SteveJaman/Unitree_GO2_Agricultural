#!/usr/bin/env bash
# sync_ws_packages.sh: copy this repo's ROS 2 packages into the go2-lidar3d
# container's workspace and build them, only when their source changed.
#
# The container mounts just go2_nav2 and go2_description (from go2-nav2-wifi)
# into /ws/src. These packages live in this repo, so they are copied in:
#   go2_semantic_msgs              SemanticObstacle(Array) messages
#   semantic_traversability_layer  Nav2 plugins HeightBandLayer, SemanticCostmapLayer
#   go2_explore_panel              RViz "Auto Explore" START / STOP panel
#
# A hash of each package's files is kept in /ws/build/.go2-sync/. A package is
# copied again when its hash differs or it is not installed; then the changed
# packages are built. /ws is go2-nav2-wifi/ws on the host, so the build survives
# the container being recreated.
#
# wifi_nav.sh (and so wifi_3d_nav.sh) runs this at the start of every session,
# so an edit to these packages is picked up by the next session.
#
# Usage:
#   ./scripts/tools/sync_ws_packages.sh            # copy + build what changed
#   ./scripts/tools/sync_ws_packages.sh --check    # report only; exit 1 if out of date
#   ./scripts/tools/sync_ws_packages.sh --force    # copy + build all of them
# Environment:
#   CONTAINER_NAME=go2-lidar3d   GO2_WS_PACKAGES="pkg1 pkg2"  (default: the three above)
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CONTAINER="${CONTAINER_NAME:-go2-lidar3d}"
read -r -a PACKAGES <<< "${GO2_WS_PACKAGES:-go2_semantic_msgs semantic_traversability_layer go2_explore_panel}"
STAMPS=/ws/build/.go2-sync
MODE=sync

for arg in "$@"; do
    case "${arg}" in
        --check) MODE=check ;;
        --force) MODE=force ;;
        -h|--help) awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 0 ;;
        *) echo "Unknown option: ${arg} (see --help)" >&2; exit 2 ;;
    esac
done

say() { echo "[ws-sync] $*"; }

if ! docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "${CONTAINER}"; then
    say "${CONTAINER} is not running: nothing synced (wifi_nav.sh creates and starts it)."
    exit 1
fi

src_hash() {   # $1 = package; hash of every file's path and contents
    (cd "${REPO_DIR}/src" && find "$1" -type f -not -name '*.pyc' -print0 | LC_ALL=C sort -z |
        xargs -0 sha256sum | sha256sum | cut -d' ' -f1)
}

stale=()
for pkg in "${PACKAGES[@]}"; do
    [ -d "${REPO_DIR}/src/${pkg}" ] || { say "WARN: src/${pkg} not in this repo, skipped"; continue; }
    want="$(src_hash "${pkg}")"
    have="$(docker exec "${CONTAINER}" bash -c \
        "[ -d /ws/install/${pkg} ] && cat ${STAMPS}/${pkg}.sha256 2>/dev/null" || true)"
    if [ "${MODE}" = force ] || [ "${want}" != "${have}" ]; then
        stale+=("${pkg}")
    fi
done

# The costmap plugins compile against the messages: new messages, rebuild them too.
if [[ " ${stale[*]} " == *" go2_semantic_msgs "* && " ${stale[*]} " != *" semantic_traversability_layer "* &&
      " ${PACKAGES[*]} " == *" semantic_traversability_layer "* ]]; then
    stale+=(semantic_traversability_layer)
fi

if [ "${#stale[@]}" -eq 0 ]; then
    say "up to date: ${PACKAGES[*]}"
    exit 0
fi
if [ "${MODE}" = check ]; then
    say "out of date or not built: ${stale[*]} (run ./scripts/tools/sync_ws_packages.sh)"
    exit 1
fi

for pkg in "${stale[@]}"; do
    say "copying src/${pkg} into ${CONTAINER}:/ws/src/"
    # Replace, not merge, so files deleted in the repo do not linger.
    docker exec -u root "${CONTAINER}" rm -rf "/ws/src/${pkg:?}"
    docker cp "${REPO_DIR}/src/${pkg}" "${CONTAINER}:/ws/src/${pkg}"
done

say "building ${stale[*]} (colcon, first time ~20 s)..."
log="$(mktemp)"; trap 'rm -f "${log}"' EXIT
if ! docker exec "${CONTAINER}" bash -c "source /opt/ros/humble/setup.bash && cd /ws && \
        colcon build --symlink-install --packages-select ${stale[*]}" >"${log}" 2>&1; then
    tail -n 30 "${log}" | sed 's/^/    /'
    say "ERROR: colcon build failed (output above); the old build, if any, is still installed."
    exit 1
fi

for pkg in "${stale[@]}"; do
    docker exec "${CONTAINER}" bash -c "mkdir -p ${STAMPS} && echo $(src_hash "${pkg}") > ${STAMPS}/${pkg}.sha256"
done
say "built: ${stale[*]}"
