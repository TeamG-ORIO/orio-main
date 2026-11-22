#!/usr/bin/env bash
# Pick items off the table under the Orbbec and drop them in the output box. No grasp model:
# the Orbbec compares the table with a picture of it empty, and the arm picks the centroid
# of what changed, straight down. The groundwork for recovering an item the arm dropped.
#
# Same single-terminal stack as run_pickup-only.sh (roscore, the main container, the control
# PC, optional pneumatics), but with the Orbbec in place of the Xtion, planner and perception.
# The pick loop (orbbec_pick.py) runs in the FOREGROUND so its prompts own the keyboard.
# Ctrl-C stops this run only; the stack stays up for the next one. Everything off: stop_all.sh
#
#   bash run_orbbec_pick.sh                  # dry run (no vacuum), confirm each pick
#                                            #   (Enter = pick, r = rescan, Ctrl-C = abort)
#   bash run_orbbec_pick.sh --vacuum         # real suction
#   bash run_orbbec_pick.sh --new-reference  # retake the empty-table picture first
#                                            #   (first run, or the lighting/camera changed)
#   bash run_orbbec_pick.sh --auto           # no per-pick Enter; an empty table is re-checked
#                                            #   every second instead of asking
#   bash run_orbbec_pick.sh --once           # stop after one pick
#   bash run_orbbec_pick.sh --offset-x 0.00 --offset-y -0.01 --z-offset -0.005
#                                            # metres added to every grasp (calibration residual;
#                                            #   negative z presses the cup further down)
#   bash run_orbbec_pick.sh --no-logging     # skip the rerun recorder
#   bash run_orbbec_pick.sh --fresh          # stop the running stack first
#   bash run_orbbec_pick.sh -- --min-area 400 --color-thresh 30
#                                            # anything after -- goes to orbbec_pick.py
#                                            #   (detection thresholds, pick region; see its --help)
#
# The empty-table reference lives in logging/orbbec_pick/reference/ and is reused until
# --new-reference (or 'n' at the "put an item on the table" prompt). Each scan's picture
# (scene + mask + grasp, beside the change mask) and raw frames go to
# logging/orbbec_pick/<stamp>.scans/; rerun one offline with
#   python3 src/devel_packages/orio/orbbec_detect.py logging/orbbec_pick/reference <dir>
# (a dir with color.npy + depth.npy).
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_TAG=launcher
# shellcheck disable=SC1091
source "$REPO/src/devel_packages/orio_bringup/stack.sh"

export ORIO_LOGGING="${ORIO_LOGGING:-1}"
export ORIO_RUN_ID="${ORIO_RUN_ID:-$(date +%Y%m%d_%H%M%S)}"
export ORIO_RUN_DIR="${ORIO_RUN_DIR:-$REPO/logging/rerun/$ORIO_RUN_ID}"
export ORIO_RERUN_LIVE="${ORIO_RERUN_LIVE:-0}"

# ── Args ────────────────────────────────────────────────────────────────────
USE_VACUUM=0
CONFIRM=1
FRESH=0
PICK_ARGS=()
while [ $# -gt 0 ]; do
    arg="$1"; shift
    case "$arg" in
        --vacuum)        USE_VACUUM=1 ;;
        --no-vacuum)     USE_VACUUM=0 ;;
        --auto)          CONFIRM=0; PICK_ARGS+=(--auto) ;;
        --confirm)       CONFIRM=1 ;;
        --once)          PICK_ARGS+=(--once) ;;
        --new-reference) PICK_ARGS+=(--new-reference) ;;
        --offset-x|--offset-y|--z-offset)
            v="${1:?$arg needs a value in metres}"; shift
            [[ "$v" =~ ^[+-]?([0-9]+\.?[0-9]*|\.[0-9]+)$ ]] \
                || { echo "$arg must be a number in metres, got '$v'" >&2; exit 2; }
            PICK_ARGS+=("$arg" "$v") ;;
        --no-logging)    export ORIO_LOGGING=0 ;;
        --logging)       export ORIO_LOGGING=1 ;;
        --live)          export ORIO_RERUN_LIVE=1 ;;
        --fresh)         FRESH=1 ;;
        --)              PICK_ARGS+=("$@"); break ;;
        -h|--help) sed -n '2,32p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done
[ "$USE_VACUUM" -eq 0 ] && PICK_ARGS+=(--no-vacuum)
[ "$CONFIRM" -eq 1 ]    && PICK_ARGS+=(--confirm)

# ── This run's files, and the output filter ──────────────────────────────────
run_log_paths orbbec_pick
SCANS_CONT="/home/ros_ws/logging/orbbec_pick/$RUN_STAMP.scans"
PICK_ARGS+=(--out-dir "$SCANS_CONT" --reference-dir /home/ros_ws/logging/orbbec_pick/reference)
log_filter_start '\[Pick\]|\[Place\]|\[Detect\]|\[Reference\]'

# The stack shared with run_pickup-only.sh / run_full_demo.sh; stop_all.sh stops it.
STACK_SERVICES=(roscore control_pc_fi control_pc_ros planner zed xtion orbbec perception)
STACK_CONTAINERS=("$CONTAINER" "$DEXNET_CONTAINER" "$SUCTION_CONTAINER" "$PERCEPTION_CONTAINER" orio_cameras)
RUN_PAT='orbbec_pick\.py|pneumatic_control_recovery\.py'

# ── Teardown (this run only) ─────────────────────────────────────────────────
cleanup() {
    echo
    log "stopping this run… (Ctrl-C again won't interrupt this)"
    recorder_flush
    local cups=()
    [ "$USE_VACUUM" -eq 1 ] && cups=(pnp_cup)
    stop_run_in_container "$RUN_PAT" "${cups[@]}"
    kill_bg
    log "done. Full log saved to: $LOG_FILE"
    [ -d "$LOG_DIR/$RUN_STAMP.scans" ] && log "scan pictures: $LOG_DIR/$RUN_STAMP.scans"
    [ "$ORIO_LOGGING" != "0" ] && [ -f "$ORIO_RUN_DIR/recorder.rrd" ] && \
        log "rerun recording: $ORIO_RUN_DIR (view: rerun $ORIO_RUN_DIR/recorder.rrd)"
    [ -s "$CONTROL_PC_LOG" ] && log "control PC (iam-doc) log: $CONTROL_PC_LOG"
    log "the stack (Orbbec, control PC) is still running; the next run reuses it."
    log "To stop everything: bash stop_all.sh"
    sync; sleep 0.2
}
install_cleanup_traps

follow roscore roscore
follow cameras orbbec

if [ "$FRESH" -eq 1 ]; then
    log "--fresh: stopping the running stack first…"
    bash "$REPO/stop_all.sh"
fi

# ── Bring-up ─────────────────────────────────────────────────────────────────
stack_bringup_roscore || exit 1
recorder_start --robots 1
control_pc_bringup || exit 1
main_container_bringup "$RUN_PAT" || exit 1

log "pre-flight: checking robot 1 is ready…"
if ! preflight_check "python3 dexnet_pnp.py --check-only"; then
    echo
    log "ROBOT NOT READY — aborting before starting the camera."
    log "Unlock/activate robot 1, e.g.:"
    log "    python3 src/devel_packages/orio_bringup/lock_arms.py --unlock 1"
    log "then re-run this script. If the control PC itself is stuck, add --fresh."
    exit 1
fi
log "robot is ready."

orbbec_bringup || exit 1

if [ "$USE_VACUUM" -eq 1 ]; then
    log "starting pneumatics…"
    pneumatics_start
    pneumatics_wait pnp_cup || exit 1
else
    log "pneumatics DISABLED (dry-run): move the cup by hand."
fi

# ── Pick loop in the FOREGROUND so its prompts can read the keyboard ─────────
log "starting the Orbbec pick loop (Ctrl-C stops this run; the stack stays up)…"
echo "[launcher] pick flags: ${PICK_ARGS[*]}"
run_in_container "python3 -u orbbec_pick.py ${PICK_ARGS[*]}"

log "pick loop exited."
