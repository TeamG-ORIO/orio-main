#!/usr/bin/env bash
# Mark the table and the input zone on a picture of the table from above (all three cameras
# stitched). The full demo's lost-item search only looks on the table (everything outside the
# table outline is masked out) and ignores items inside the input zone.
#
#   bash mark_input_zone.sh            on the empty-table pictures (logging/table_ref/reference/)
#   bash mark_input_zone.sh --live     on a new picture from the cameras
#
# Pick Table or Input zone at the top; click to add corners, drag to move them, right-click
# to remove one, then Save. Writes src/devel_packages/orio/table_area.yaml and input_zone.yaml,
# which the next run_full_demo.sh uses. DexNet's own pick area is not changed. Needs
# orio_docker_container up (--live: the cameras too).
# Env: ORIO_CONTAINER.
set -uo pipefail

CONTAINER="${ORIO_CONTAINER:-orio_docker_container}"
case "${1:-}" in -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;; esac
if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "$CONTAINER is not running. Start the stack first (e.g. run_full_demo.sh)." >&2
    exit 1
fi

xhost +local: >/dev/null 2>&1 || true
args=""
[ $# -gt 0 ] && args="$(printf '%q ' "$@")"   # with no arguments printf would still pass ''
docker exec -e DISPLAY="${DISPLAY:-:1}" -e PYTHONUNBUFFERED=1 "$CONTAINER" bash -c \
    "source /home/ros_ws/devel/setup.bash 2>/dev/null; cd /home/ros_ws/src/devel_packages/orio && python3 input_zone_gui.py $args"
status=$?
# The container runs as root: hand the file back to you.
docker exec "$CONTAINER" bash -c "chown $(id -u):$(id -g) /home/ros_ws/src/devel_packages/orio/input_zone.yaml \
    /home/ros_ws/src/devel_packages/orio/table_area.yaml 2>/dev/null; true"
exit $status
