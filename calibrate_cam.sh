#!/usr/bin/env bash
# Calibrate a fixed camera (default: the Orbbec, colour on /dev/video0) against arm 1, with
# the ChArUco board from `board` mounted on arm 1.
#
#   bash calibrate_cam.sh board                    write the printable board (logging/calib/board/)
#   bash calibrate_cam.sh intrinsics               1. lens: hold the board in front of the camera
#   bash calibrate_cam.sh handeye                  2. board on arm 1, guide mode, auto-capture, solve
#   bash calibrate_cam.sh verify --session <dir>   3. live check, predicted vs seen board
#   bash calibrate_cam.sh solve --session <dir>    re-solve a saved session (--drop 3,17 to skip captures)
#
# Other options pass through to manipulation/src/static_cam_calib.py (--square 29.9,
# --size 1280x960, --device /dev/videoN, --name, --topic ...); `bash calibrate_cam.sh handeye -h`
# lists them. Writes manipulation/config/<name>_rgb_intrinsics.yaml, <name>_tf.yaml (arm 1 ->
# colour optical frame) and a session folder under logging/calib/<name>/.
#
# Needs orio_docker_container up. handeye and verify also need arm 1's control PC (frankapy),
# and nothing else may command arm 1 meanwhile. Env: ORIO_CONTAINER.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER="${ORIO_CONTAINER:-orio_docker_container}"
[ $# -ge 1 ] || { sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }
case "$1" in -h|--help) sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;; esac

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "$CONTAINER is not running. Start the stack first (e.g. run_pickup-only.sh)." >&2
    exit 1
fi

# The camera can only be opened by one program at a time.
CMD="$1"
if [[ "$CMD" =~ ^(intrinsics|handeye|verify)$ ]] && [[ " $* " != *" --topic "* ]]; then
    DEV=/dev/video0
    prev=""
    for a in "$@"; do [ "$prev" = "--device" ] && DEV="$a"; prev="$a"; done
    users="$(fuser "$DEV" 2>/dev/null | xargs)"
    if [ -n "$users" ]; then
        echo "$DEV is in use by: $(ps -o comm= -p "${users// /,}" | xargs). Close it first (e.g. the ffplay preview)." >&2
        exit 1
    fi
fi

xhost +local: >/dev/null 2>&1 || true
args="$(printf '%q ' "$@")"
tty_flag=-i; [ -t 0 ] && tty_flag=-it
docker exec "$tty_flag" -e DISPLAY="${DISPLAY:-:1}" -e QT_X11_NO_MITSHM=1 -e PYTHONUNBUFFERED=1 "$CONTAINER" bash -c \
    "source /home/ros_ws/devel/setup.bash 2>/dev/null; cd /home/ros_ws/src/devel_packages/manipulation/src && python3 static_cam_calib.py $args"
status=$?

# The container runs as root: hand the outputs back to you.
docker exec "$CONTAINER" bash -c "chown -R $(id -u):$(id -g) /home/ros_ws/logging/calib \
    /home/ros_ws/src/devel_packages/manipulation/config/*_rgb_intrinsics.yaml \
    /home/ros_ws/src/devel_packages/manipulation/config/*_tf.yaml* 2>/dev/null; true"
exit $status
