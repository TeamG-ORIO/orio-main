#!/usr/bin/env bash
# Save one picture (colour + registered depth) of what the Orbbec, the third camera, sees.
#
# Reuses a running stack (e.g. a run started with ORIO_ORBBEC=1). Otherwise it brings up only
# what the picture needs - the ROS1 master container, orio_docker_container and the Orbbec
# driver - takes the picture, and tears down what THIS script started.
#
#   bash snap_orbbec.sh [outdir]       default outdir: logging/orbbec/<timestamp>/
#   bash snap_orbbec.sh --keep         leave roscore/container/camera up afterwards
#
# Writes color.png, preview.png (colour and depth side by side), color.npy, depth.npy
# (metres, registered to colour), K.npy and T_arm1_cam.npy (camera in arm 1's frame).
# Env: ORIO_CONTAINER, ORIO_ROS1_CONTAINER, ORIO_PERCEPTION_IMAGE. See docs/ORBBEC.md.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_TAG=snap
STACK_DIR="$REPO/logging/orbbec/stack"
# shellcheck disable=SC1091
source "$REPO/src/devel_packages/orio_bringup/stack.sh"
IMAGE="${ORIO_PERCEPTION_IMAGE:-orio/perception:latest}"
SNAP_CONTAINER="orio_orbbec_snap"

KEEP=0
OUT=""
while [ $# -gt 0 ]; do
    case "$1" in
        --keep) KEEP=1 ;;
        -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        -*) echo "unknown option: $1" >&2; exit 2 ;;
        *) OUT="$1" ;;
    esac
    shift
done
OUT="${OUT:-$REPO/logging/orbbec/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$OUT" || exit 1
OUT="$(cd "$OUT" && pwd)"

cleanup() {
    docker rm -f "$SNAP_CONTAINER" >/dev/null 2>&1 || true
    if [ "$KEEP" -eq 1 ]; then
        log "--keep: leaving things running. To stop them later:"
        [ "$ORBBEC_STARTED" -eq 1 ]    && log "  camera:     docker exec $CONTAINER pkill -f orbbec_only.launch"
        [ "$CONTAINER_STARTED" -eq 1 ] && log "  container:  docker rm -f $CONTAINER"
        [ "$STACK_FRESH" -eq 1 ]       && log "  roscore:    docker rm -f $ROS1_CONTAINER"
    else
        if [ "$ORBBEC_STARTED" -eq 1 ] && [ "$CONTAINER_STARTED" -eq 0 ]; then
            docker exec "$CONTAINER" bash -c "pkill -f orbbec_only.launch" >/dev/null 2>&1 || true
            stop_detached orbbec
        fi
        [ "$CONTAINER_STARTED" -eq 1 ] && docker rm -f "$CONTAINER" >/dev/null 2>&1
        if [ "$STACK_FRESH" -eq 1 ]; then
            stop_detached roscore
            docker rm -f "$ROS1_CONTAINER" >/dev/null 2>&1
        fi
    fi
    kill_bg
}
install_cleanup_traps

follow roscore roscore
follow cameras orbbec

STACK_SERVICES=(roscore orbbec)
stack_bringup_roscore || exit 1
main_container_bringup || exit 1
orbbec_bringup || exit 1

docker rm -f "$SNAP_CONTAINER" >/dev/null 2>&1 || true
docker run --rm --net=host --name "$SNAP_CONTAINER" \
    --user "$(id -u):$(id -g)" \
    --env="HOME=/tmp" \
    --env="ROS_HOME=/tmp/ros" \
    --env="ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}" \
    --volume="$REPO/src/devel_packages/orio_bringup/orbbec:/capture:ro" \
    --volume="$REPO/src/devel_packages/manipulation/config:/config:ro" \
    --volume="$OUT:/out" \
    "$IMAGE" \
    bash -c 'mkdir -p /tmp/ros/log && source /opt/ros/noetic/setup.bash && python3 /capture/capture_orbbec.py /out /config/orbbec_tf.yaml'
rc=$?
if [ "$rc" -eq 0 ]; then
    log "saved: $OUT/color.png and $OUT/preview.png"
else
    log "capture FAILED (exit $rc)."
fi
exit "$rc"
