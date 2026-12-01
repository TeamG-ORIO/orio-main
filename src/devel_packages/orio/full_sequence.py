#!/usr/bin/env python3
"""Dual-arm pick → zone → label → output sequence, driven by the new grasp planners.

The successor to state_machine.py for the single-terminal launcher
(run_full_demo.sh). Same structure — two SMACH machines running concurrently,
zones A/B managed between them, Tkinter recovery GUIs per arm, item metadata GUI
at start — with the pick path upgraded to everything dexnet_pnp.py learned:

    grasp source : /compute_grasps (Trigger) → first pose on /grasp_poses
                   (the perception node's suction/dexnet backend publishes it)
    orientation  : tilted approach along the grasp normal, refused above
                   --max-tilt-deg; --straight-down forces vertical
    correction   : --offset-x/--offset-y world-frame metres, input-bin picks only;
                   the label zones have their own: --label-offset-x/y (arm 2's
                   label placement) and --zone-pick-offset-x/y (arm 1's zone pick)
    declines     : --max-declines planner rejections in a row, then one more scan
                   with the suction planner's access score ignored = empty bin →
                   keep emptying the zones; the dashboard's ITEMS ADDED (or
                   INTERVENE → FETCH_INPUT) picks again
    missed picks : cup came out empty → cup off, home, new grasp; after
                   --pick-retries in a row the recovery window opens
    lost items   : the cup lets go of an item on the way to a zone or the output
                   → arm 1 stops, arm 2 then arm 1 home, the three cameras look
                   for it (against their saved empty-table pictures) and arm 1
                   picks it at its centroid and carries on where it was going
                   (RecoverDrop); not on the table: a label zone (ZED look) or
                   the input bin
    confirmation : --confirm = per-pick Enter / 'r' regenerate / 'q' abort
    motions      : hard-timeout _move() wrapper — a dead control PC raises a
                   clear error instead of hanging frankapy forever

Arm 2 (labelling): label from the dispenser, pose from /compute_grasps_labelling
via the ZED, collision-checked IK, RFID registration through /inventory/add_item
(degrades to a warning if absent).

Two items in one zone (arm 1 lifted two out of the bin): the label goes on the top
item perception finds, and arm 1 picks every labelled item at the centroid of the
top mask rather than at the taught zone position. Whether another item is in the
zone is decided only by the look at the zone after every zone pick
(/scan_label_zones): an item seen there sends the zone back to NEEDS_LABEL, none
leaves it EMPTY. The count from before the pick is logged, never acted on.
--no-zone-rescan turns the look off.

Runs INSIDE the main docker container (needs its ROS + frankapy + smach + X11
for the GUIs), from this directory:
    docker exec -it <container> bash -c \
      'source /home/ros_ws/devel/setup.bash \
       && cd /home/ros_ws/src/devel_packages/orio && python3 full_sequence.py'

Type 'q' + Enter at any idle moment to stop cleanly.
"""

import argparse
import contextlib
import datetime
import gc
import json
import logging
import os
import pickle
import queue
import random
import signal
import subprocess
import sys
import threading
import time
import zlib

import ikpy.chain
import numpy as np
import rospy
import smach
import smach_ros
import tkinter as tk
from threading import Lock
from tkinter import ttk, messagebox

from frankapy import FrankaArm
from autolab_core import RigidTransform
from geometry_msgs.msg import PoseArray
from scipy.spatial.transform import Rotation as R
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger, TriggerResponse
from custom_msgs.srv import AddLabeledItem
import CollisionChecker
from item_setup_gui import show_item_setup_gui
import RobotUtil as rt
from run_stats import RunStats, summary_lines

try:
    from orio_core.events import TOPIC as EVENTS_TOPIC, EventSink
except ImportError:  # orio_core not on path: run events disabled
    EVENTS_TOPIC, EventSink = None, None

# The three cameras over the table (Orbbec, Xtion, ZED-M), for finding a dropped item
# (RecoverDrop). Optional: without them a lost item opens the recovery window as before.
try:
    from table_map import TableMap, load_frames, save_frames
    from table_cameras import DEFAULT_REF_DIR, TableCameras
    _ORBBEC_IMPORT_ERROR = None
except ImportError as _exc:  # noqa: F841
    TableMap = None
    DEFAULT_REF_DIR = None
    _ORBBEC_IMPORT_ERROR = str(_exc)


# ── Constants ──────────────────────────────────────────────────────────────────
APPROACH_DISTANCE = 0.1
PICK_PUSH_DISTANCE = 0.01     # m the bin pick goes past the planner's grasp point, along the cup axis (a firmer seal)
INPUT_RETRACT_DISTANCE = 0.15  # m arm 1 backs out of the input bin after a pick (along the cup axis)
PICK_UP_ZONE_GROUND_Z = 0.09
LABEL_ZONE_GROUND_Z = 0.055
LABEL_PLACE_CORRECTION_Z = 0.00  # To prevent excessive interference with the object while placing the label
LABEL_ZONE_PARAM = "/orio/label_zone"  # the zone being labelled, read by perception's debug picture

# ── ITEMS IN A LABEL ZONE ────────────────────────────────────────────────────────
# Perception counts the items in each zone (label_seg_node.py) and gives the top item's
# pick point (its centroid, at the measured height) in the label arm's base frame. Arm 1
# always picks there, straight down; without a pick point it falls back to the taught zone
# position, except for an item a pick left behind (it was not put there by arm 1). Whether
# another item is left is decided only by the look after the pick (RetrieveFromZone).
# CELL_FILE has the label arm's base in arm 1's frame, to carry the point across.
CELL_FILE = "../orio_logging/config/cell.yaml"
# A pick point farther than this (m, XY) from the taught zone position is refused: it is
# either a wrong detection or beyond where arm 1 placed anything.
ZONE_PICK_MAX_OFFSET = 0.15
ZONE_NUMBER = {'A': 1, 'B': 2}
ZONE_TAG = {'A': "LABEL_ZONE_1", 'B': "LABEL_ZONE_2"}

POSES_FILE        = "joint_angles.json"
TARGET_POSES_FILE = "Target_Task_Poses.json"
URDF_FILE         = "panda_arm_hand.urdf"

# The ClearCore's has-item thresholds on the raw vacuum reading (0-4095). Only quoted in
# failure messages; the firmware decides. Keep in step with pneumatic_control.ino.
VAC_THRESHOLD_HIGH = 1000
VAC_THRESHOLD_LOW = 800
# The pick cup's check that it holds an item also passes on a raw reading above this
# (--pnp-vacuum-min), without the firmware's has-item. Raw readings on past runs: about 430
# with the cup off, 585-615 sucking open air (a real miss), 640-880 an item held by an
# imperfect seal, 1000-1500 a good seal.
PNP_PICK_RAW_MIN = 800
# While arm 1 carries an item, it counts as lost only at or below this raw reading: the cup
# sucking open air. Real drops (11 on 22-23 Nov) settled at 613-656 within 0.2 s; an item on
# a poor seal read a steady 740-790 all the way (zone B, 23 Nov), and calling that lost made
# the recovery turn the cup off and drop it wherever the arm was.
PNP_LOST_RAW_MAX = 700

# How long arm 1 holds still over the drop with its cup off (zone A, zone B, output) before it
# moves away (--pnp-release-s). Was 1.0 s; the label cup keeps its own 1.0 s.
DEFAULT_PNP_RELEASE_S = 0.4

# ── MOTION SPEED ─────────────────────────────────────────────────────────────────
# Every move's duration in the code is its 1x time; _move divides it by --speed. A move is
# never made shorter than its largest joint travel needs at MAX_PEAK_JOINT_SPEED (frankapy's
# goto_joints is a min-jerk move, whose peak speed is 1.875x its average), nor shorter than
# MIN_MOVE_S. Franka's own joint speed limits are 2.2-2.6 rad/s.
DEFAULT_SPEED = 1.0
MAX_PEAK_JOINT_SPEED = 1.2   # rad/s
MIN_MOVE_S = 1.0
MIN_JERK_PEAK = 1.875
HOME_JOINTS = [0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4]  # reset_joints
# Wait after each move reports done before the next command (--settle-s). frankapy reports a
# skill done while the arm can still be settling; a new move started then trips
# "Motion finished commanded, but the robot is still moving!" (velocity / acceleration
# discontinuity), which got much more frequent with shorter moves (--speed).
DEFAULT_SETTLE_S = 0.0
# A skill the control PC ends before its duration is up (see _finish_dropped_skill): how long
# past its planned end to wait. The skill starts ~0.2 s after it is sent, and the end-of-move
# fault plus franka-interface's recovery take ~0.2 s more. Then the arm must be within
# DROPPED_SKILL_TOL_RAD of the target on every joint, or the move is sent again.
DROPPED_SKILL_MARGIN_S = 0.75
DROPPED_SKILL_TOL_RAD = 0.05

# Same safe workspace box FetchInput has always enforced on the incoming grasp pose (world).
# When the arm has no safe pose for the planned grasp, the suction planner is asked again with
# that spot left out (it writes each accepted grasp's pixel to LAST_GRASP_PX_PARAM and skips
# 5 cm round every pixel in GRASP_EXCLUDE_PX_PARAM), up to --ik-alternatives times per scan.
GRASP_EXCLUDE_PX_PARAM = "/orio/grasp_exclude_px"
LAST_GRASP_PX_PARAM = "/orio/last_grasp_px"
DEFAULT_IK_ALTERNATIVES = 4
# After --max-declines scans found no grasp, one more scan with this param set before the bin
# counts as empty: the suction planner then ignores the access score (seal x hold, top of the
# pile only; see suction_grasp_planner.py). Cleared as soon as that scan is over.
GRASP_IGNORE_ACCESS_PARAM = "/orio/grasp_ignore_access"

PICK_BOUNDS = {'x_min': -0.2, 'x_max': 0.55, 'y_min': -0.8, 'y_max': -0.1,
               'z_min': 0.0, 'z_max': 0.5}

# Straight-down tool orientation, the IK default.
VERTICAL_ORI = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
IK_LIMIT_MARGIN = 0.05  # rad an IK solution keeps from every joint limit (pose_to_joints)
IK_RESEEDS = 24         # extra IK seeds tried when the first solution is unusable
# Start of the flat-arm IK (pose_to_joints flat=True): joints 3 and 5 at 0, the arm
# reaching forward with the cup down (close to the drop solutions at OUTPUT2).
FLAT_ARM_SEED = [1.2, 0.9, 0.0, -0.6, 0.0, 1.5, 0.8]
# How far short of its target a flat-arm solution may land. OUTPUT2 (and OUTPUT1 for tall
# items) is past the arm's reach: every arm shape falls 1.5-6 cm short, the flat one within
# 5 mm of the best, landing a little nearer the robot and lower.
FLAT_ARM_MAX_SHORT = 0.08
# Input pick IK (compute_flat_pick_joints): the arm shape with joints 3 and 5 nearest 0
# among solutions that keep this far (rad) from every joint limit at pick and pre-pick.
# ikpy's own solutions twist J3/J5 past 1 rad on about a third of logged picks, and a
# folded, twisted arm near the base set off Franka's self-collision reflex.
FLAT_PICK_MIN_LIMIT_GAP = 0.15
# 180 deg about the cup axis: the two cups swap places, the same grasp.
CUP_FLIP = np.diag([-1.0, -1.0, 1.0])
# Of the two cup orders, the pick IK prefers the one whose pre-pick J7 is nearer its home
# value (frankapy's reset pose, where the arm starts the pick), so the wrist turns less on
# the way to the bin. The arm shape is the same for both orders; only J7 differs by 180 deg.
PICK_J7_HOME = np.pi / 4
PICK_J7_WEIGHT = 0.1   # cost per rad^2 of pre-pick J7 away from PICK_J7_HOME, against J3^2 + J5^2
# Cost per rad^2 of the largest J1/J3/J5/J7 change from pre-pick to pick. A straight
# descent barely moves these on a good arm shape; grasp_0054 (20261111) was given an arm
# reaching round from the other side (J1 +0.94 -> +0.09) over one facing the item.
PICK_DESCENT_WEIGHT = 2.0
# Limits on the pick's arm pose: compute_flat_pick_joints never picks one past them (the
# grasp is declined if none is left), and ik_grid_test.py checks every kind of grasp the
# planner can give against the same numbers. grasp_0054 as run broke two: a 0.85 rad J1
# change on the descent, and J1 2.2 rad off the item's direction.
PICK_MAX_DESCENT_CHANGE = 0.5      # rad, largest J1/J3/J5/J7 change, pre-pick -> pick
PICK_MAX_DESCENT_OFF_LINE = 0.015  # m the cup may stray from the straight line on the descent
PICK_MAX_RETRACT_CHANGE = 0.7      # rad, the same for the INPUT_RETRACT_DISTANCE retract
PICK_MAX_RETRACT_OFF_LINE = 0.02   # m; over either, FetchInput backs out to pre-pick instead
PICK_MAX_FACING = 1.3              # rad J1 at pre-pick may point away from the item (seen from the base)

# ── LABEL PLACEMENT ──────────────────────────────────────────────────────────────
# compute_label_joints asks perception for the label pose this many times, this far apart,
# when it gets none (service failure, "ZoneN=FAIL", or no pose within 5 s) before arm 2's
# recovery window takes over.
LABEL_POSE_ATTEMPTS = 3
LABEL_POSE_RETRY_S = 1.0
# The label pose arrives from perception in panda_link0 with its z measured
# (Fast-FoundationStereo on the ZED), so nothing is carried over from arm 1's pick.

# The XY box ApplyLabel has always accepted a label pose in, plus a z band: z is the
# item's top, and items lie on the table (which the camera sees at z ~ 0.004), so a flat
# pouch comes out near 0 and a box at its height. Below the table is a depth error, and
# nothing we label is taller than ~0.35 m. Outside the box the pose is refused unmoved.
LABEL_POSE_BOUNDS = {'x_min': 0.2, 'x_max': 0.7, 'y_min': -0.6, 'y_max': 0.6,
                     'z_min': -0.01, 'z_max': 0.40}
# Label IK (_label_ik): cost per rad^2 of joint motion from where arm 2 is to pre-label
# (sum over joints), against J3^2 + J5^2 of the label pose; and the step (rad of the largest
# joint change) at which label_path_collisions checks the label moves.
LABEL_TRAVEL_WEIGHT = 0.05
LABEL_PATH_STEP = 0.03
# A label solution with the base (joint 1) or upper arm (joint 3) turned further than this
# (rad) is that from-behind configuration, whatever seed produced it: refused.
LABEL_MAX_BASE_TURN = 2.0
# A label is the same rectangle turned by 180 deg about the cup, so the published pose and
# the pose turned by this about the tool axis place it identically. Both are solved and the
# one with the smaller joint motion wins, instead of turning the wrist 120 deg one way when
# 30 deg the other way would do.
LABEL_TOOL_FLIP = np.diag([-1.0, -1.0, 1.0])

# ── LOST ITEMS (RecoverDrop) ───────────────────────────────────────────────────────
# When the pick cup loses its item between the bin and a zone, or a zone and the output,
# both arms go home and the three cameras over the table (Orbbec, Xtion, ZED-M) each compare
# their view with their own saved empty-table picture (logging/table_ref/reference/, taken
# with the arms home; new ones only with --drop-new-reference or when none are saved); the
# changes are merged on one top-down map of the table (table_map.py). Only items whose
# centroid lands in this region of arm 1's frame are picked: the table the arm reaches
# straight down, minus the input zone (as marked: mark_input_zone.sh; else PICK_BOUNDS; an item
# under three quarters in it counts, but only when it is the only item) and the label zones
# (perception's: the ZED's labelling crop halves less its buffers, none on the side away from
# arm 2; table_map.label_zone_polygons). Of several items the one nearest where arm 1 lost it
# is taken. The exception is the zone arm 1 was placing into or picking from when it lost the
# item: that zone is part of the search, and an item found in it within DROP_ZONE_KEEPOUT_M
# of the taught zone position (what RetrieveFromZone accepts) is picked the way RETRIEVE
# picks in a zone. The other zone is left alone.
# r_min: the flat-arm pick (compute_flat_pick_joints, unchanged) finds no straight-down pose
# at the table closer than 0.34 m to arm 1's base, in any direction (20261121, after a packet
# at 0.29 m was refused). No y limit on the input side (it was y >= -0.10 until the input
# zone was marked, 20261122): the marked outline keeps picks off the input zone, so the table
# beside it, towards label zone A, is searched too. An item with its centroid outside the
# region but at least a quarter of it inside is picked at the centroid of that part
# (table_map.py); with more than three quarters outside it is beyond the recovery zone and
# the panel opens.
DROP_PICK_BOUNDS = dict(x_min=0.05, x_max=0.75, y_min=-0.80, y_max=0.50, r_min=0.35, r_max=0.78)
DROP_ZONE_KEEPOUT_M = ZONE_PICK_MAX_OFFSET
DROP_SETTLE_S = 1.0          # s at home before a picture: the hose stops swinging
DROP_SCAN_FRAMES = 5         # frames averaged per look
DROP_REF_FRAMES = 15         # frames averaged for the empty-table picture
DROP_ARM2_WAIT_S = 60.0      # s arm 1 waits for arm 2 to reach a pause point
# An item further than this from where arm 1 was when it lost one (its flange, straight down)
# is not taken as the lost item: arm 1 stops within ~0.3 s, so the item lies near there.
DROP_SPOT_MAX_M = 0.6
# While arm 1 carries an item (the `carrying` blocks), its move stops the moment the pick cup
# reads empty for this long: no has-item and the raw reading at or below PNP_LOST_RAW_MAX.
# The raw reading comes every 0.1 s (pneumatic_control_recovery.py VAC_POLL_PERIOD).
DROP_WATCH_S = 0.3
# Stopping softly: a cancelled move ends at once at whatever speed the arm has (the control
# PC's franka-interface has no decelerating stop), which jolts it. So a carrying move whose
# drop is seen with this long or less still to go is finished (min-jerk: it slows smoothly to
# its end), and the lost item is looked for after it; only a longer one is cancelled. Arm 2
# is told to stop at once either way. Arm 1's carrying moves are 2-3 s.
DROP_FINISH_S = 3.0
DEFAULT_DROP_PICK_RETRIES = 1
# The dashboard's GRASP PLAN panel shows the newest picture here (orio_dashboard.py
# GRASP_DIR); each look for a lost item puts its picture there too, as drop_*.png.
DROP_PANEL_DIR = '/home/ros_ws/logging/demo/current.affordance'

# ──────────────────────────────────────────────────────────────────────────────────

def _tilt_deg(rot):
    """How far the tool axis (rot's z column) is from straight down, in degrees."""
    return float(np.degrees(np.arccos(np.clip(-np.asarray(rot)[2, 2], -1.0, 1.0))))


def _straight_down(rot):
    """rot turned the least way that points its tool axis straight down."""
    rot = np.asarray(rot, dtype=float)
    z0, z1 = rot[:, 2], np.array([0.0, 0.0, -1.0])
    axis = np.cross(z0, z1)
    s = np.linalg.norm(axis)
    if s < 1e-9:
        return rot
    return R.from_rotvec(axis / s * np.arctan2(s, z0 @ z1)).as_matrix() @ rot


# Module-level logger; records go to rospy's rosout logger (terminal + /rosout, recorded per run).
log = logging.getLogger("orio_fsm")


class _ToRosout(logging.Handler):
    def emit(self, record):
        logging.getLogger('rosout').handle(record)


def _setup_logger():
    log.setLevel(logging.DEBUG)
    log.handlers.clear()
    log.addHandler(_ToRosout())
    log.propagate = False


# Run events on /orio/events (docs/LOGGING.md). Null until _init_events() after rospy.init_node.
class _NullTimed:
    def __enter__(self):
        self.data = {}
        return self

    def __exit__(self, *exc):
        return False


class _NullSink:
    enabled = False

    def emit(self, *a, **kw):
        return False

    def timed(self, *a, **kw):
        return _NullTimed()


events = _NullSink()


def _init_events():
    global events
    if EventSink is None or os.environ.get('ORIO_LOGGING', '1') == '0':
        return
    pub = rospy.Publisher(EVENTS_TOPIC, String, queue_size=50)
    events = EventSink(lambda s: pub.publish(String(data=s)), src='full_sequence')


# ==============================================================================
# GLOBAL EVENTS & SHARED STATE
# ==============================================================================

# Set to trigger a clean shutdown from any thread
shutdown_event = threading.Event()

# Set by Ctrl-C (_install_sigint_handler). Unlike a 'q' shutdown, which lets the
# in-flight motion finish, this stops both arms mid-motion.
interrupted = threading.Event()


def _install_sigint_handler():
    """Make Ctrl-C stop BOTH arms. Call after the FrankaArm objects exist.

    Each FrankaArm() installs its own SIGINT handler, and the last one wins: it
    cancels only that arm's motion and calls sys.exit(0). That neither shuts ROS
    down nor stops the smach threads, so the other arm carries on (and switches
    its cup back on). This handler only sets flags: the motion loop of each arm
    sees them, cancels its own skill and unwinds the state. A second Ctrl-C exits
    at once, for when something is stuck.
    """
    signal.signal(signal.SIGINT, lambda sig, frame: request_estop("Ctrl-C"))


def request_estop(source):
    """Stop both arms mid-motion (Ctrl-C, or the dashboard's E-STOP). A second
    request exits at once, skipping the clean-up."""
    if interrupted.is_set():
        print("\n[ORIO] Second %s: exiting now." % source, flush=True)
        os._exit(130)
    print("\n[ORIO] %s: stopping both arms (%s again to force exit)." % (source, source),
          flush=True)
    events.emit('operator', 'estop', source=source)
    interrupted.set()
    shutdown_event.set()


# Set by the dashboard's SHUTDOWN: each arm finishes its move and ends its task at the
# next pause point (never in contact with an item), then main() sends both arms home,
# turns the cups off and exits.
stop_home = threading.Event()


def request_home_shutdown():
    if stop_home.is_set() or interrupted.is_set():
        return False
    log.warning("[Stop] Shutdown requested: each arm finishes its move, then both go home")
    events.emit('operator', 'shutdown_home')
    stop_home.set()
    shutdown_event.set()
    return True


def _stopping():
    """True once an E-stop/Ctrl-C or a SHUTDOWN is under way."""
    return interrupted.is_set() or stop_home.is_set()


def _raise_if_interrupted():
    if interrupted.is_set():
        raise KeyboardInterrupt

# Per-arm recovery events — set while that arm is in the recovery GUI.
# The other arm only waits on the opposing event when it needs zone access.
recovery_event_arm1 = threading.Event()
recovery_event_arm2 = threading.Event()

# Ensures only one Tkinter window exists at a time — Tkinter is not thread-safe
_gui_lock = Lock()


# ==============================================================================
# PAUSE (dashboard) & LIVE STATUS
# ==============================================================================

class ItemDropped(RuntimeError):
    """The pick cup lost its item while carrying it (a vacuum check failed on the way to a
    zone or the output). RecoverDrop looks for it when the table cameras are up."""


# What arm 1 was doing when it lost an item (set with ItemDropped, read by RecoverDrop):
# state = the state it was in, zone = the zone it was going to (DROP_TO_ZONE) or came from
# (RETRIEVE, PLACE_OUTPUT), n_before = that zone's item count when it was labelled
# (RETRIEVE), depth = the item's height.
_drop = {}

# Set while arm 1 recovers a lost item: arm 2 stops its move at once (or, between moves, at
# its next pause point), arm 1 moves it home for the cameras' pictures and back to where it
# stopped, then clears this and arm 2 finishes the move it was in.
arm2_hold = threading.Event()

# The pausable move arm 2 is in, or about to start, while arm2_hold holds it (set in _move).
# These carry on straight from LABELLING_SAFE, where RecoverDrop parks arm 2: it then does
# not go back to where it stopped first (the others start at an approach pose and go to
# contact: back first).
_arm2_move = {'desc': None}
ARM2_RESUME_FROM_SAFE = ("goto labelling safe", "goto dispenser pre", "goto label pre")

# What arm 1 carries during a `carrying` block (the _drop fields), else None: RobotHardware's
# moves watch the pick cup while it is set.
_carry = None

# Set by RecoverDrop after it picks a lost item up: the waypoint arm 1 took it to, the one
# nearest its destination (L1_INTER for zone A, L2_INTER for zone B or the output). The next
# transit starts after it (DropToZone to zone B from L2_INTER: straight to the zone).
_arm1_at = None


@contextlib.contextmanager
def carrying(state, zone=None, n_before=0, depth=0.0):
    """Arm 1 carries an item through this block: a move in it stops as soon as the pick cup
    loses the item, and raises ItemDropped (see RobotHardware._watch_carry)."""
    global _carry
    _carry = dict(state=state, zone=zone, n_before=int(n_before or 0), depth=float(depth))
    try:
        yield
    finally:
        _carry = None


def _item_lost(info, msg, q=None):
    """Record what arm 1 was doing and where it was (joints q, else now; for RecoverDrop)
    and return the ItemDropped to raise. With drop recovery on, arm 2 is told to head home
    now rather than when RecoverDrop starts."""
    _drop.clear()
    _drop.update(info)
    try:   # the flange, straight down: the item fell about there
        p = hardware._fk7(hardware.pick_and_place_arm.get_joints() if q is None else q)[:3, 3]
        _drop['spot'] = (float(p[0]), float(p[1]))
    except Exception as exc:  # noqa: BLE001 — the search works without it
        log.warning("[DropRecovery] could not tell where arm 1 lost the item: %s", exc)
    if drop_finder is not None:
        arm2_hold.set()
    return ItemDropped(msg)


class InterventionRequested(Exception):
    """Raised at an arm's next pause point after the dashboard's INTERVENE: the state
    ends there and the arm's recovery window opens, as after an error."""


# Set by /orio/intervene/<arm> (the dashboard's INTERVENE), cleared when that arm acts on it
intervene = {'arm1': threading.Event(), 'arm2': threading.Event()}


# Set while an INTERVENE paused both arms; the recovery window's answer resumes them
_intervention_pause = threading.Event()


def _request_intervention(arm):
    """INTERVENE on `arm`: pause BOTH arms at their next pause point, and have `arm`
    leave its pause wait for its recovery window. A run that was already paused stays
    paused afterwards; otherwise _end_intervention_pause resumes it."""
    if pause_ctl.pause():
        _intervention_pause.set()
    intervene[arm].set()


def _end_intervention_pause():
    """After a recovery window: undo the pause an INTERVENE made, if any."""
    if _intervention_pause.is_set():
        _intervention_pause.clear()
        pause_ctl.resume()


def _take_intervention(arm):
    """True (once) if the operator asked to intervene on `arm`."""
    if intervene[arm].is_set():
        intervene[arm].clear()
        return True
    return False


class PauseControl:
    """Operator pause, from the dashboard (/orio/pause, /orio/resume).

    A paused arm finishes the motion it is in and waits before its next one (gate()).
    The cups are left as they are, so a held item or label stays held. The move that
    follows a cup action at contact (retract after a pick, move away after a release)
    is never gated, so an arm does not stop touching an item.

    `epoch` counts pauses: FetchInput compares it to tell whether the input bin may have
    been changed after it planned its grasp.
    """

    def __init__(self):
        self._running = threading.Event()
        self._running.set()
        self._lock = Lock()
        self.epoch = 0
        self.held = {'arm1': False, 'arm2': False}   # True while that arm waits in gate()

    @property
    def paused(self):
        return not self._running.is_set()

    def pause(self):
        with self._lock:
            if self.paused:
                return False
            self.epoch += 1
            self._running.clear()
        log.warning("[Pause] Pause requested: each arm stops after its current motion")
        events.emit('operator', 'pause', epoch=self.epoch)
        return True

    def resume(self):
        with self._lock:
            if not self.paused:
                return False
            self._running.set()
        log.warning("[Pause] Resumed")
        events.emit('operator', 'resume', epoch=self.epoch)
        return True

    def gate(self, arm, raise_on_stop=True):
        """Wait here while paused. Returns True if it waited.

        This is also where a SHUTDOWN (stop_home) ends the arm's task, paused or not.

        A 'q' or Ctrl-C while waiting stops both arms where they are rather than
        letting them finish their task, since the operator may have hands in the
        cell: it sets `interrupted`.

        Either way it then raises KeyboardInterrupt, or returns for callers outside
        _safe_execute that check shutdown_event themselves (raise_on_stop=False).
        """
        if stop_home.is_set():
            if raise_on_stop:
                raise KeyboardInterrupt
            return False
        if raise_on_stop and _take_intervention(arm):
            raise InterventionRequested("Operator asked to intervene (dashboard)")
        if arm == 'arm2' and arm2_hold.is_set():
            if self.hold_for_recovery(raise_on_stop):
                return True
        if self._running.is_set():
            return False
        self.held[arm] = True
        log.info("[Pause] %s paused (last: %s)", arm.upper(), arm_status.get(arm, 'activity'))
        try:
            while not self._running.wait(0.2):
                if stop_home.is_set():
                    if raise_on_stop:
                        raise KeyboardInterrupt
                    return True
                if shutdown_event.is_set() or interrupted.is_set() or rospy.is_shutdown():
                    interrupted.set()
                    if raise_on_stop:
                        raise KeyboardInterrupt
                    return True
                if intervene[arm].is_set():   # INTERVENE while paused: go to it now
                    if raise_on_stop and _take_intervention(arm):
                        raise InterventionRequested("Operator asked to intervene (dashboard)")
                    return True
        finally:
            self.held[arm] = False
        log.info("[Pause] %s resuming", arm.upper())
        return True

    def hold_for_recovery(self, raise_on_stop=True):
        """Arm 2 waits here while arm 1 recovers a lost item (arm2_hold), standing still:
        arm 1 moves it home and back meanwhile. True if it was stopped on the way (then
        KeyboardInterrupt with raise_on_stop)."""
        self.held['arm2'] = True
        log.info("[Pause] ARM2 waiting while arm 1 recovers a lost item")
        try:
            while arm2_hold.is_set():
                if _stopping() or shutdown_event.is_set() or rospy.is_shutdown():
                    if raise_on_stop:
                        raise KeyboardInterrupt
                    return True
                time.sleep(0.1)
        finally:
            self.held['arm2'] = False
        log.info("[Pause] ARM2 resuming after the lost-item recovery")
        return False


class ArmStatus:
    """What each arm is doing, for the dashboard. Written by the states, read by the
    status publisher. `target` is where the arm is working: bin, A, B, output,
    dispenser, or home/safe (none)."""

    def __init__(self):
        self._lock = Lock()
        self._arms = {a: {'activity': 'Starting up', 'moving': False, 'cup': False,
                          'target': None} for a in ('arm1', 'arm2')}

    def set(self, arm, **fields):
        with self._lock:
            self._arms[arm].update(fields)

    def get(self, arm, key):
        with self._lock:
            return self._arms[arm][key]

    def snapshot(self):
        with self._lock:
            return {a: dict(v) for a, v in self._arms.items()}


pause_ctl = PauseControl()
arm_status = ArmStatus()

no_label_vacuum_check = False  # Set from --no-label-vacuum-check: skip the label cup's sensor checks
no_label_suction = False       # Set from --no-label-suction: never switch the label cup, skip its checks
no_pnp_vacuum_test = False     # Set from --no-pnp-vacuum-test: skip the pick cup's sensor checks
pnp_pick_raw_min = PNP_PICK_RAW_MIN   # Set from --pnp-vacuum-min (see PNP_PICK_RAW_MIN)
motion_speed = DEFAULT_SPEED          # Set from --speed (see DEFAULT_SPEED)
settle_s = DEFAULT_SETTLE_S           # Set from --settle-s (see DEFAULT_SETTLE_S)
pnp_release_s = DEFAULT_PNP_RELEASE_S # Set from --pnp-release-s (see DEFAULT_PNP_RELEASE_S)

# When True, vacuum service calls and sensor asserts are skipped (dry-run
# without pneumatics). Set in main() from --no-vacuum / ORIO_DISABLE_PNEUMATICS.
disable_pneumatics = False

# Valid re-entry states for each arm (used by recovery GUI radio buttons)
ARM1_STATES = ['DECIDE_HUB', 'FETCH_INPUT', 'DROP_TO_ZONE', 'RETRIEVE', 'PLACE_OUTPUT']
ARM2_STATES = ['GET_LABEL', 'APPLY']
# Resuming ARM1 into one of these leads straight to a bin scan, so it goes home first
RESCAN_STATES = ('FETCH_INPUT', 'DECIDE_HUB')


# ==============================================================================
# TERMINAL INPUT — one owner of stdin
# ==============================================================================

class Console:
    """Single owner of stdin.

    state_machine.py had one listener thread ('q' to quit); dexnet_pnp.py read
    stdin directly for its confirm/refill prompts. Here both exist, so ONE
    background thread reads lines forever and routes them: to an active prompt
    (ask()) when there is one, otherwise 'q' requests shutdown.
    """

    def __init__(self):
        self._q = queue.Queue()
        self._waiting = threading.Event()
        self._lock = Lock()   # one prompt at a time
        self.prompt = None    # the open prompt, shown on the dashboard
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        while not shutdown_event.is_set() and not rospy.is_shutdown():
            try:
                line = input()
            except EOFError:
                break
            if self._waiting.is_set():
                self._q.put(line)
            elif line.strip().lower() == 'q':
                print("[ORIO] Shutdown requested.")
                shutdown_event.set()
                break

    def ask(self, prompt):
        """Print `prompt` as its own line and return the operator's answer
        (stripped, lowercased), or None on shutdown.

        The flush ordering matters under the launcher's pipeline: rospy logs go
        to stderr and the prompt to stdout, and with neither being a tty both
        are block-buffered — flush stderr first so the lines the operator is
        answering about are visible, then the prompt as its own full line (the
        launcher's awk classifier reads line-by-line).
        """
        with self._lock:
            sys.stderr.flush()
            print(prompt)
            sys.stdout.flush()
            self.prompt = prompt
            self._waiting.set()
            try:
                while not shutdown_event.is_set() and not rospy.is_shutdown():
                    try:
                        return self._q.get(timeout=0.2).strip().lower()
                    except queue.Empty:
                        continue
                return None
            finally:
                self._waiting.clear()
                self.prompt = None


console = None  # constructed in main()


# ==============================================================================
# UTILITIES
# ==============================================================================

def call_add_item_service(item_name, expiry):
    """Call the RFID registration service to associate a freshly-applied label with the item."""
    service_name = '/inventory/add_item'
    try:
        rospy.wait_for_service(service_name, timeout=5.0)
        proxy = rospy.ServiceProxy(service_name, AddLabeledItem)
        response = proxy(item_name=item_name, expiration_date=expiry)
        events.emit('rfid', item_name, expiry=expiry, ok=bool(response.success), msg=response.message)
        if response.success:
            log.info("[RFID] Registered label — item='%s' expiry='%s' msg='%s'",
                     item_name, expiry, response.message)
        else:
            log.warning("[RFID] Registration failed — item='%s' expiry='%s' msg='%s'",
                        item_name, expiry, response.message)
        return response.success
    except Exception as e:
        log.error("[RFID] Service call failed for %s: %s", service_name, e)
    return False


def _is_vacuum_service(service_name):
    """True for the pneumatic cup services (/orio/pnp_cup/*, /orio/lbl_cup/*)."""
    return '_cup/' in service_name


_service_messages = {}   # service name -> the message of its last response (call_trigger_service)


def _label_look_miss(called, message, zone_number):
    """(miss, empty) from one /compute_grasps_labelling call for a zone: (None, False) when a
    label pose is coming. Perception's per-zone verdicts in the message are read first: it
    answers success=False whenever neither zone got a placement, so "no item in this zone"
    (empty=True) must not be mistaken for a failed service."""
    message = message or ''
    if "Zone%d=FAIL (no item)" % zone_number in message:
        return "perception found no item in zone %d" % zone_number, True
    if "Zone%d=FAIL" % zone_number in message:
        # no placement in this zone: no pose is coming, don't wait for it
        return "perception found no label placement in zone %d" % zone_number, False
    if not called:
        return "service /compute_grasps_labelling failed", False
    return None, False


def _get_param(name):
    """A ROS parameter, or None when it is not set or the master cannot be reached."""
    try:
        return rospy.get_param(name, None)
    except Exception:  # noqa: BLE001
        return None


def _delete_param(name):
    """Remove a ROS parameter if it is set (no error when it is not)."""
    try:
        if rospy.has_param(name):
            rospy.delete_param(name)
    except Exception:  # noqa: BLE001
        pass


def call_trigger_service(service_name):
    """Call a ROS Trigger service. With disable_pneumatics, vacuum cup services
    are skipped (no-op, returns True); vision services are unaffected. The response's
    message is kept in _service_messages[service_name]."""
    _service_messages.pop(service_name, None)
    if no_label_suction and service_name.startswith('/orio/lbl_cup/'):
        log.info("[Vacuum] label suction off (--no-label-suction) — skipping %s", service_name)
        return True
    for prefix, arm in (('/orio/pnp_cup/', 'arm1'), ('/orio/lbl_cup/', 'arm2')):
        if service_name.startswith(prefix):   # commanded cup state, for the dashboard
            arm_status.set(arm, cup=service_name.endswith('/on'))
    if disable_pneumatics and _is_vacuum_service(service_name):
        log.info("[Vacuum] disabled — skipping %s", service_name)
        return True
    try:
        rospy.wait_for_service(service_name, timeout=5.0)
        proxy = rospy.ServiceProxy(service_name, Trigger)
        with events.timed('service', service_name) as ev:
            response = proxy()
            ev.data['ok'] = bool(response.success)
        log.info("[Service] %s → success=%s msg='%s'",
                 service_name, response.success,
                 getattr(response, 'message', ''))
        _service_messages[service_name] = str(getattr(response, 'message', ''))
        if service_name == '/compute_grasps':
            _grasp_verdict(response.success, getattr(response, 'message', ''))
        return response.success
    except Exception as e:
        log.error("[Service] Call failed for %s: %s", service_name, e)
        if service_name == '/compute_grasps':
            _grasp_verdict(False, "grasp service call failed: %s" % e)
    return False


def _grasp_verdict(ok, msg):
    """The latest bin grasp's outcome, for the dashboard's grasp picture."""
    arm_status.set('arm1', grasp={'t': time.time(), 'ok': bool(ok), 'msg': str(msg)})


# ==============================================================================
# SECTION 1: SYSTEM SETUP & DATA MANAGEMENT
# ==============================================================================

def _rot_err(R, Rd):
    """Small rotation (axis * angle, world frame) taking R to Rd."""
    E = Rd @ R.T
    return 0.5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])


class ZoneEmpty(RuntimeError):
    """Perception saw no item at all in a zone that was to be labelled."""


class RobotHardware:
    """Wrapper holding Franka interfaces, IK, Vision, and poses."""

    def __init__(self, use_grasp_orientation=True, max_tilt_deg=45.0,
                 grasp_offset=(0.0, 0.0), label_offset=(0.0, 0.0),
                 zone_pick_offset=(0.0, 0.0), zero_item_depth=False,
                 motion_timeout_margin=8.0):
        log.info("[Hardware] Initializing Robot Hardware...")
        # Pick-behaviour settings (ported from dexnet_pnp.py)
        self.use_grasp_orientation = use_grasp_orientation
        self.max_tilt_deg = float(max_tilt_deg)
        # World-frame XY correction added to every grasp position received from
        # perception, before the bounds check and IK. The planner and the
        # published pose stay raw; only what the arm is sent to moves.
        self.grasp_offset = np.array([float(grasp_offset[0]), float(grasp_offset[1]), 0.0])
        if np.any(self.grasp_offset != 0.0):
            log.info("[Grasp] world XY offset applied after the planner: (%+.3f, %+.3f) m",
                     self.grasp_offset[0], self.grasp_offset[1])
        # The label zones' XY corrections, separate from the input bin's: added to
        # arm 2's label pose (arm 2's base frame) and to arm 1's zone pick point
        # from perception (arm 1's frame). The taught zone positions are not moved.
        self.label_offset = np.array([float(label_offset[0]), float(label_offset[1]), 0.0])
        self.zone_pick_offset = np.array([float(zone_pick_offset[0]), float(zone_pick_offset[1])])
        if np.any(self.label_offset != 0.0):
            log.info("[Label] arm 2 label pose XY offset: (%+.3f, %+.3f) m",
                     self.label_offset[0], self.label_offset[1])
        if np.any(self.zone_pick_offset != 0.0):
            log.info("[RetrieveFromZone] arm 1 zone pick XY offset: (%+.3f, %+.3f) m",
                     self.zone_pick_offset[0], self.zone_pick_offset[1])
        # When set, PlaceOutput reaches into the output box by the fixed margin
        # alone, so every item is released at the same height.
        self.zero_item_depth = bool(zero_item_depth)
        # Extra seconds beyond a motion's `duration` before _move() gives up.
        self.motion_timeout_margin = float(motion_timeout_margin)

        self.pick_and_place_arm = FrankaArm(with_gripper=False, old_gripper=False, robot_num=1, init_node=False)
        self.label_arm = FrankaArm(with_gripper=False, old_gripper=False, robot_num=2, init_node=False)
        log.info("[Hardware] Resetting both arms to home joints")
        self._move('arm1', self.pick_and_place_arm.reset_joints, desc="initial reset arm1")
        self._move('arm2', self.label_arm.reset_joints, desc="initial reset arm2")

        # IK setup
        self.ik_chain = ikpy.chain.Chain.from_urdf_file(URDF_FILE, base_elements=["panda_link0"])
        self.chain_length = len(self.ik_chain.links)
        self.ik_chain.active_links_mask = [False] + [True]*7 + [False]*(self.chain_length-8)

        # Base transforms
        self.retract = RigidTransform(translation=[0.0, 0.0, APPROACH_DISTANCE + 0.1], from_frame='world', to_frame='world')

        # Load Poses
        with open(POSES_FILE) as f:
            raw = json.load(f)
        self.fixed_poses = {
            'ppa_DROP_ZONE':      raw['pick_place_arm']['DROP_ZONE'],
            'ppa_A':              raw['pick_place_arm']['LABEL_ZONE1'],
            'ppa_B':              raw['pick_place_arm']['LABEL_ZONE2'],
            'la_LABEL_DISPENSER': raw['label_arm']['LABEL_DISPENSER'],
            'la_A':               raw['label_arm']['LABEL_ZONE1'],
            'la_B':               raw['label_arm']['LABEL_ZONE2'],
        }
        self.safe_pos = raw['SAFE_POS']
        self.label_arm_dispenser_contact = raw['label_arm']['LABEL_DISPENSER']
        self.label_arm_dispenser_pre = self._contact_to_pre_joints(self.label_arm_dispenser_contact)
        log.info("[Hardware] Poses loaded from %s", POSES_FILE)

        # Vision State
        self.latest_pose_msg = None
        self.latest_label_pose_z1 = None
        self.latest_label_pose_z2 = None
        rospy.Subscriber("/grasp_poses",              PoseArray, self._pose_callback,          queue_size=1)
        # World-frame label poses with measured z (perception's /compute_grasps_labelling)
        rospy.Subscriber("/label_pose_z1", PoseArray, self._label_pose_callback_z1, queue_size=1)
        rospy.Subscriber("/label_pose_z2", PoseArray, self._label_pose_callback_z2, queue_size=1)

        # What perception last saw in the zones (JSON, see perception's _zones_state)
        self.label_zone_items = None
        rospy.Subscriber("/label_zones/items", String, self._zone_items_callback, queue_size=1)
        self.label_zone_info = {}    # zone number -> that zone's entry at the last label pose
        # The label arm's base in arm 1's frame: (yaw rotation, translation)
        import yaml
        with open(CELL_FILE) as f:
            cell = yaml.safe_load(f)['arm2_in_arm1']
        self.arm2_in_arm1 = (R.from_euler('z', float(cell['yaw_deg']), degrees=True).as_matrix(),
                             np.asarray(cell['xyz'], dtype=float))
        log.info("[Hardware] Label arm base in arm 1's frame: xyz=%s yaw=%.1f deg (%s)",
                 cell['xyz'], float(cell['yaw_deg']), CELL_FILE)

        # Stored dynamically per cycle
        self.current_fetch_depth = 0.0
        self.label_measured_z = {}   # zone number -> item top z the label arm last measured
        self.pick_up_pre_joints = None
        self.pick_up_final_joints = None

        # Collision Checker
        self.la_collision_checker = CollisionChecker.CollisionChecker(arm_number=2)

        # Vacuum suction flags, updated by the pneumatic_control node
        self.pnp_has_item = False
        self.lbl_has_item = False
        rospy.Subscriber("orio/vacuum/pnp_has_item", Bool,
                         lambda msg: setattr(self, 'pnp_has_item', msg.data), queue_size=1)
        rospy.Subscriber("orio/vacuum/lbl_has_item", Bool,
                         lambda msg: setattr(self, 'lbl_has_item', msg.data), queue_size=1)
        # Raw sensor readings, only to explain a failed vacuum check (None = none received)
        self.pnp_raw = None
        self.lbl_raw = None
        rospy.Subscriber("orio/vacuum/pnp_raw", Int32,
                         lambda msg: setattr(self, 'pnp_raw', msg.data), queue_size=1)
        rospy.Subscriber("orio/vacuum/lbl_raw", Int32,
                         lambda msg: setattr(self, 'lbl_raw', msg.data), queue_size=1)

        log.info("[Hardware] Initialization complete")

    def _pose_callback(self, msg):
        self.latest_pose_msg = msg

    def _zone_items_callback(self, msg):
        try:
            self.label_zone_items = json.loads(msg.data)
        except ValueError as exc:
            log.warning("[Zones] unreadable /label_zones/items message: %s", exc)

    def label_to_arm1(self, xyz):
        """A point in the label arm's base frame, in arm 1's."""
        rot, t = self.arm2_in_arm1
        return [float(v) for v in rot @ np.asarray(xyz, dtype=float) + t]

    def scan_zones(self):
        """Have perception look at the label zones (no label pose). Returns its state
        ({"zones": {"1": {"n_items", "top", ...}, "2": ...}}), or None if the scan failed."""
        if not call_trigger_service('/scan_label_zones'):
            return None
        try:
            return json.loads(_service_messages.get('/scan_label_zones', ''))
        except ValueError:
            log.warning("[Zones] /scan_label_zones answered without a readable state")
            return None

    def _label_pose_callback_z1(self, msg):
        self.latest_label_pose_z1 = msg

    def _label_pose_callback_z2(self, msg):
        self.latest_label_pose_z2 = msg

    def _arm(self, name):
        return self.pick_and_place_arm if name == 'arm1' else self.label_arm

    # ── Motion with a timeout (ported from dexnet_pnp.py) ─────────────────────
    def _move(self, arm_name, motion_fn, *args, timeout=None, desc="motion",
              pausable=True, **kwargs):
        """Run a blocking FrankaArm motion (reset_joints/goto_joints) with a HARD
        timeout, so a dead control PC can't hang us forever.

        frankapy's wait_for_skill() busy-loops with no timeout: if franka-interface
        stops executing (e.g. control PC crash), a blocking motion never returns.
        We instead issue it non-blocking and poll is_skill_done() against a
        deadline, raising a clear error on expiry — which the per-arm recovery
        GUI then catches like any other state failure.

        While paused (dashboard), waits before issuing the motion. pausable=False
        for the move right after a cup action at contact (see PauseControl).
        """
        if arm_name == 'arm2':
            _arm2_move['desc'] = desc if pausable else None
        try:
            self._move_gated(arm_name, motion_fn, args, kwargs, timeout, desc, pausable)
        finally:
            if arm_name == 'arm2':
                _arm2_move['desc'] = None

    def _move_gated(self, arm_name, motion_fn, args, kwargs, timeout, desc, pausable):
        if pausable:
            pause_ctl.gate(arm_name)
        if "duration" in kwargs:
            kwargs["duration"] = self._scaled_duration(arm_name, motion_fn, args,
                                                       kwargs["duration"])
        arm_status.set(arm_name, activity=desc, moving=True)
        try:
            self._move_timed(arm_name, motion_fn, args, kwargs, timeout, desc, pausable)
        finally:
            arm_status.set(arm_name, moving=False)

    def _scaled_duration(self, arm_name, motion_fn, args, duration):
        """duration / --speed, but no shorter than the joint travel allows (see
        MAX_PEAK_JOINT_SPEED) or MIN_MOVE_S. Unscaled if the arm's joints can't be read."""
        if motion_speed <= 1.0:
            return duration / motion_speed   # slower than base: no floor needed
        arm = self._arm(arm_name)
        if getattr(motion_fn, '__name__', '') == 'reset_joints':
            target = HOME_JOINTS
        elif args and np.ndim(args[0]) == 1 and len(args[0]) == 7:
            target = args[0]
        else:
            return duration
        try:
            travel = float(np.max(np.abs(np.asarray(target, dtype=float)
                                         - np.asarray(arm.get_joints(), dtype=float))))
        except Exception as exc:
            log.warning("[Move] %s: could not read joints (%s); not speeding this move up",
                        arm_name, exc)
            return duration
        floor = max(MIN_MOVE_S, MIN_JERK_PEAK * travel / MAX_PEAK_JOINT_SPEED)
        return float(min(duration, max(duration / motion_speed, floor)))

    def _move_timed(self, arm_name, motion_fn, args, kwargs, timeout, desc, pausable=True):
        duration = kwargs.get("duration", 5)
        if timeout is None:
            timeout = float(duration) + self.motion_timeout_margin
        kwargs["block"] = False
        # One timed 'cmd' event per motion (docs/LOGGING.md). name=arm1/arm2: the
        # recorder uses a cmd event's NAME as an entity prefix, so it must be the
        # arm, with the motion described in the data.
        with events.timed('cmd', arm_name) as ev:
            ev.data.update(desc=desc, duration=float(duration), timeout=float(timeout))
            if args and np.ndim(args[0]) == 1:
                ev.data['joints'] = [float(j) for j in args[0]]
            faults = self._run_motion(arm_name, motion_fn, args, kwargs, timeout, desc,
                                      pausable)
            ev.data['faults'] = faults

    def _run_motion(self, arm_name, motion_fn, args, kwargs, timeout, desc, pausable=True):
        """Issue the motion and poll it to completion; returns the recovered fault count.

        Lost items: arm 1 carrying one (a `carrying` block) stops the move the moment its
        cup reads empty (_watch_carry), and arm 2 stops a pausable move the moment arm 1
        starts recovering (arm2_hold), waits while arm 1 moves it home and back, then
        finishes the move.

        is_skill_done(ignore_errors=False) RAISES on a controller fault rather
        than silently swallowing it. Most of what it raises is RECOVERABLE
        (acceleration-discontinuity reflexes that franka-interface self-heals),
        so faults are logged and polling continues; only a fault the controller
        never recovers from hits the deadline and aborts the state.
        """
        arm = self._arm(arm_name)
        _raise_if_interrupted()      # Ctrl-C: issue no new motion
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        # Every _move is a fixed-duration goto_joints / reset_joints, so its skill cannot
        # really finish before its duration has passed (frankapy's default is 5 s).
        duration = float(kwargs.get("duration", 5))
        self._wait_controller_ready(arm_name, deadline, desc)
        motion_fn(*args, **kwargs)   # issue asynchronously
        issued = time.monotonic()
        reissued = False
        rate = rospy.Rate(20)
        faults = 0
        empty_since = None
        lost = None          # ItemDropped seen during this move, raised when it has finished
        while True:
            if arm_name == 'arm1' and _carry is not None and lost is None:
                empty_since, lost = self._watch_carry(empty_since, desc, issued, duration)
            elif arm_name == 'arm2' and pausable and arm2_hold.is_set():
                self._stop_for_recovery(desc)
                deadline = rospy.Time.now() + rospy.Duration(timeout)
                self._wait_controller_ready(arm_name, deadline, desc)
                log.info("[Move] %s (arm2): finishing the move from where it stopped", desc)
                motion_fn(*args, **kwargs)
                issued = time.monotonic()
                reissued = False
                continue
            try:
                done = arm.is_skill_done(ignore_errors=False)
            except Exception as exc:   # FrankaArmException / ...NotReadyException
                done = False
                faults += 1
                if faults == 1:        # once per motion; the fault repeats while recovering
                    log.warning("[Move] %s (%s): controller fault (recovering): %s",
                                desc, arm_name, str(exc).split('\n')[0])
                try:
                    arm.wait_for_franka_interface()
                except Exception:
                    pass
            if done:
                _raise_if_interrupted()   # done because Ctrl-C cancelled it
                if time.monotonic() < issued + duration:
                    # The control PC ended the skill before its trajectory could have
                    # finished (its status read glitched, or it was not ready). The arm
                    # may still be moving it, and sending the next skill now is what
                    # crashed franka-interface (std::bad_cast): the fault at the end of
                    # this move wiped the next skill's params from shared memory.
                    if not self._finish_dropped_skill(arm_name, args, motion_fn,
                                                      issued, duration, deadline,
                                                      desc, reissued, faults > 0):
                        motion_fn(*args, **kwargs)   # never ran: send it again, once
                        issued = time.monotonic()
                        reissued = True
                        deadline = max(deadline, rospy.Time.now() + rospy.Duration(
                            duration + self.motion_timeout_margin))
                        continue
                if lost is not None:
                    raise lost      # the move ended smoothly; now look for the item
                if settle_s > 0:
                    rospy.sleep(settle_s)   # let the arm settle (see DEFAULT_SETTLE_S)
                return faults
            if rospy.Time.now() > deadline:
                # Cancel the stuck skill before raising, or frankapy keeps it
                # marked active and the recovery GUI's Reset Joints then dies
                # with "Cannot send another command when the previous skill is
                # active!".
                self._abort_skill(arm_name)
                raise RuntimeError(
                    "%s (%s) did not complete in %.1fs%s — the robot is not executing "
                    "(control PC crashed / FCI not active / e-stop, or it never recovered "
                    "from a fault)."
                    % (desc, arm_name, timeout,
                       "" if not faults else " after %d controller fault(s)" % faults))
            # On a 'q' shutdown the in-flight motion is allowed to FINISH (as in
            # state_machine.py); the states exit at their loop points. Ctrl-C (or a
            # ROS shutdown) aborts mid-motion.
            if interrupted.is_set() or rospy.is_shutdown():
                self._abort_skill(arm_name)
                raise KeyboardInterrupt
            rate.sleep()

    def pnp_lost(self):
        """True when the pick cup reads empty: no has-item and the raw reading down at open
        air (PNP_LOST_RAW_MAX, or --pnp-vacuum-min if lower). A weak seal that still holds the
        item is not lost. Never while its checks are off."""
        if disable_pneumatics or no_pnp_vacuum_test or self.pnp_has_item:
            return False
        return self.pnp_raw is None or self.pnp_raw <= min(pnp_pick_raw_min, PNP_LOST_RAW_MAX)

    def _watch_carry(self, empty_since, desc, issued, duration):
        """Arm 1 carries an item (_carry): once the cup has read empty for DROP_WATCH_S, the
        item is lost. Returns (when the cup started reading empty or None, the ItemDropped to
        raise when this move has finished or None). With more than DROP_FINISH_S of the
        move to go it is cancelled where the arm is and ItemDropped raised now."""
        if not self.pnp_lost():
            return None, None
        now = time.monotonic()
        if empty_since is None:
            try:   # where the item fell: the confirmation comes DROP_WATCH_S later
                self._empty_q = list(self.pick_and_place_arm.get_joints())
            except Exception:  # noqa: BLE001
                self._empty_q = None
            return now, None
        if now - empty_since < DROP_WATCH_S:
            return empty_since, None
        left = issued + duration - now
        finish = left <= DROP_FINISH_S
        exc = _item_lost(_carry, "PNP lost the item during '%s' (has-item off, raw %s, needs "
                                 "> %d): arm 1 %s" % (desc, self.pnp_raw,
                                 min(pnp_pick_raw_min, PNP_LOST_RAW_MAX),
                                 "finished that move and stopped" if finish else "stopped there"),
                         q=getattr(self, '_empty_q', None))
        if finish:
            log.error("[Move] PNP lost the item during '%s' (raw %s): finishing this move "
                      "(%.1f s left), then looking for it", desc, self.pnp_raw, max(left, 0.0))
            return empty_since, exc
        log.error("[Move] %s", exc)
        self._abort_skill('arm1')
        raise exc

    def _stop_for_recovery(self, desc):
        """Arm 1 lost its item: arm 2 stops this move where it is and holds still while arm
        1 moves it home and back (RecoverDrop._park_arm2)."""
        log.warning("[Move] %s (arm2): stopping here, arm 1 lost its item", desc)
        self._abort_skill('arm2')
        self._wait_controller_ready('arm2', rospy.Time.now() + rospy.Duration(10.0), desc)
        pause_ctl.hold_for_recovery()

    def _wait_controller_ready(self, arm_name, deadline, desc):
        """Block until franka-interface reports ready, so no skill is sent mid-recovery.

        A skill sent while it is not ready is aborted at once, so the move
        looks done but never ran. Raises the usual 'did not complete' error if it
        is still not ready at the move's deadline.
        """
        arm = self._arm(arm_name)
        remaining = (deadline - rospy.Time.now()).to_sec()
        try:
            arm.wait_for_franka_interface(timeout=max(0.1, remaining))
        except Exception as exc:  # noqa: BLE001 — FrankaArmCommException, service errors
            self._abort_skill(arm_name)
            raise RuntimeError(
                "%s (%s) did not complete: franka-interface not ready (%s) — the robot is "
                "not executing (control PC crashed / FCI not active / e-stop, or it never "
                "recovered from a fault)." % (desc, arm_name, exc))

    def _finish_dropped_skill(self, arm_name, args, motion_fn, issued, duration,
                              deadline, desc, reissued, faulted):
        """Handle a skill that ended before its duration was up.

        Waits until its trajectory would have ended (plus the controller's
        end-of-move fault and recovery), then until franka-interface is ready.
        Returns True if the arm is at the target (or it cannot be checked), and
        False if the move never ran and should be sent again. Raises if that
        already happened once. After a controller fault (e.g. a collision
        reflex) the move is not sent again; it carries on as before.
        """
        log.warning("[Move] %s (%s): control PC ended the skill after %.1fs of %.1fs; "
                    "waiting for the arm to finish before the next command",
                    desc, arm_name, time.monotonic() - issued, duration)
        rate = rospy.Rate(20)
        while time.monotonic() < issued + duration + DROPPED_SKILL_MARGIN_S:
            if interrupted.is_set() or rospy.is_shutdown():
                raise KeyboardInterrupt
            rate.sleep()
        self._wait_controller_ready(arm_name, deadline, desc)

        if getattr(motion_fn, '__name__', '') == 'reset_joints':
            target = HOME_JOINTS
        elif args and np.ndim(args[0]) == 1 and len(args[0]) == 7:
            target = args[0]
        else:
            return True
        try:
            err = float(np.max(np.abs(np.asarray(target, dtype=float)
                                      - np.asarray(self._arm(arm_name).get_joints(),
                                                   dtype=float))))
        except Exception as exc:  # noqa: BLE001
            log.warning("[Move] %s (%s): could not read joints to check the move (%s)",
                        desc, arm_name, exc)
            return True
        if err <= DROPPED_SKILL_TOL_RAD:
            return True
        if faulted:
            log.warning("[Move] %s (%s): stopped %.3f rad from the target after a controller "
                        "fault; carrying on from there", desc, arm_name, err)
            return True
        if reissued:
            raise RuntimeError(
                "%s (%s) did not complete: the control PC ended it twice with the arm "
                "%.3f rad from the target." % (desc, arm_name, err))
        log.warning("[Move] %s (%s): arm is %.3f rad from the target; sending the move again",
                    desc, arm_name, err)
        return False

    def _abort_skill(self, arm_name):
        """Best-effort cancel of an in-flight skill so the next command is accepted.

        Deliberately NOT frankapy's stop_skill(): it ends with an unbounded
        wait_for_skill() busy-loop, which hangs forever on exactly the
        dead-control-PC case this abort exists for.
        """
        arm = self._arm(arm_name)
        try:
            if getattr(arm, '_connected', False) and getattr(arm, '_in_skill', False):
                arm._client.cancel_goal()
        except Exception as exc:  # noqa: BLE001 — never mask the original failure
            log.warning("[Move] cancel_goal during abort failed (%s): %s", arm_name, exc)
        try:
            arm._in_skill = False
        except Exception:
            pass
        rospy.sleep(0.5)          # let franka-interface settle before the next command

    # ── Vacuum verification ──────────────────────────────────────────────────

    def assert_vacuum(self, cup, expected_state, timeout=1.0):
        """Poll the vacuum sensor for `cup` ('pnp'|'lbl') until it matches
        `expected_state`; raise RuntimeError if it doesn't within `timeout` s."""
        global disable_pneumatics, no_label_vacuum_check, no_label_suction, no_pnp_vacuum_test, pnp_pick_raw_min
        if disable_pneumatics:
            return
        if cup == 'lbl' and (no_label_vacuum_check or no_label_suction):
            return
        if cup == 'pnp' and no_pnp_vacuum_test:
            return
        attr = 'pnp_has_item' if cup == 'pnp' else 'lbl_has_item'
        raw_attr = 'pnp_raw' if cup == 'pnp' else 'lbl_raw'
        readings = []
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        # The pick cup counts as holding an item on a weaker seal than the firmware's
        # has-item asks for (see PNP_PICK_RAW_MIN).
        weak_ok = cup == 'pnp' and expected_state
        while rospy.Time.now() < deadline:
            if getattr(self, attr) == expected_state:
                return
            raw_now = getattr(self, raw_attr)
            if raw_now is not None:
                readings.append(raw_now)
                if weak_ok and raw_now > pnp_pick_raw_min:
                    log.info("[Vacuum] PNP holds the item on a weak seal (raw %d; firmware "
                             "has-item needs > %d)", raw_now, VAC_THRESHOLD_HIGH)
                    return
            rospy.sleep(0.05)
        actual = getattr(self, attr)
        action = "pick up" if expected_state else "release"
        if not readings:
            raw = "no raw readings received"
        elif expected_state:
            need = pnp_pick_raw_min if cup == 'pnp' else VAC_THRESHOLD_HIGH
            raw = f"peak raw {max(readings)}, needs > {need}"
        else:
            raw = f"lowest raw {min(readings)}, needs < {VAC_THRESHOLD_LOW}"
        raise RuntimeError(
            f"{cup.upper()} vacuum failed to {action} item "
            f"(expected={expected_state}, actual={actual}; {raw})"
        )

    def _get_obs_file(self, arm_number, label_zone):
        """Return the obstacle file path for the given arm and label zone.

        label_zone=1|2   →  obstacles_files/obs_arm{n}_zone{k}.p
        other            →  obstacles_files/obs_arm{n}_free.p
        """
        script_dir = os.path.dirname(os.path.abspath(__file__))
        if label_zone in (1, 2):
            fname = f"obs_arm{arm_number}_zone{label_zone}.p"
        else:
            fname = f"obs_arm{arm_number}_free.p"
        return os.path.join(script_dir, "obstacles_files", fname)

    def _obstacles(self, arm_number, label_zone=None):
        """(obs_points, obs_axes) from the obstacle file for the given arm / label_zone,
        cached after the first call so subsequent checks are fast."""
        cache_key = (arm_number, label_zone)
        if not hasattr(self, '_obs_cache'):
            self._obs_cache = {}
        if cache_key not in self._obs_cache:
            obs_file = self._get_obs_file(arm_number, label_zone)
            with open(obs_file, 'rb') as f:
                obs_points = pickle.load(f)
                obs_axes = pickle.load(f)
            self._obs_cache[cache_key] = (obs_points, obs_axes)
            log.info("Arm%d: cached %d obstacles from '%s'",
                     arm_number, len(obs_points), obs_file)
        return self._obs_cache[cache_key]

    def check_collision(self, q7, arm_number, label_zone=None):
        """Return True if the 7-DOF config q7 is in collision with scene obstacles."""
        obs_points, obs_axes = self._obstacles(arm_number, label_zone)
        return self.la_collision_checker.DetectCollision(q7, obs_points, obs_axes)

    def _label_collisions(self, q7, allow_tool_on_table=False):
        """(block, obstacle) pairs of the arm-2 configuration q7 that collide.

        With allow_tool_on_table the cup's block may touch a table-level obstacle: the
        table is modelled with its top at z = 0 and the block reaches ~1 cm past the cup,
        so a label on a flat pouch (z ~ 0.005) would otherwise always count as a table
        collision, though touching there is the point of the placement."""
        obs_points, obs_axes = self._obstacles(2)
        cc = self.la_collision_checker
        cc.CompCollisionBlockPoints(q7)
        tool_block = len(cc.Cidx) - 1
        hits = []
        for i in range(len(cc.Cpoints)):
            for j in range(len(obs_points)):
                if (allow_tool_on_table and i == tool_block
                        and np.asarray(obs_points[j])[:, 2].max() <= 0.001):
                    continue
                if rt.CheckBoxBoxCollision(cc.Cpoints[i], cc.Caxes[i], obs_points[j], obs_axes[j]):
                    hits.append((i, j))
        return hits

    def compute_pick_joints(self, task_pos, target_ori=None,
                            label_zone=None, max_attempts=10,
                            check_collisions=False, arm_number=None, obstacle_zone_check=False):
        """(pre_joints, final_joints) for a pick at task_pos with orientation
        target_ori (defaults straight down).

        The pre waypoint is offset along the TOOL APPROACH AXIS (ported from
        dexnet_pnp.py), so a tilted cup travels down its own axis instead of
        diagonally; for the vertical default this is the world +Z offset the
        old code used. Collision checks and random IK re-seeding are kept from
        state_machine.py (the label arm needs them)."""
        target_ori = VERTICAL_ORI if target_ori is None else np.asarray(target_ori)
        log.info("[IK] compute_pick_joints called — task_pos=%s label_zone=%s max_attempts=%d check_collisions=%s arm_number=%s",
                 np.round(task_pos, 4), label_zone, max_attempts, check_collisions, arm_number)
        # Tool Z is the approach direction; retreat backs off along its negation.
        retreat = -target_ori[:, 2]
        task_pos = np.asarray(task_pos, dtype=float)
        pre_pos = list(task_pos + retreat * APPROACH_DISTANCE)
        final_pos = list(task_pos)

        for attempt in range(max_attempts):
            initial_guess = [0.0] * self.chain_length
            # joint[4] always set to -1.5 (gripper pointing down); all others randomized on retries
            initial_guess[4] = -1.5
            if attempt > 0:
                for i in range(self.chain_length):
                    if i == 4:
                        continue
                    lo, hi = self.ik_chain.links[i].bounds
                    initial_guess[i] = random.uniform(lo, hi)

            pre_angles = self.ik_chain.inverse_kinematics(
                target_position=pre_pos, target_orientation=target_ori,
                orientation_mode="all", initial_position=initial_guess)
            final_angles = self.ik_chain.inverse_kinematics(
                target_position=final_pos, target_orientation=target_ori,
                orientation_mode="all", initial_position=pre_angles)

            if check_collisions:
                if not obstacle_zone_check:
                    pre_collision   = self.check_collision(pre_angles[1:8],   arm_number, label_zone=None)
                    final_collision = self.check_collision(final_angles[1:8], arm_number, label_zone=None)
                else:
                    pre_collision   = self.check_collision(pre_angles[1:8],   arm_number, label_zone=label_zone)
                    final_collision = self.check_collision(final_angles[1:8], arm_number, label_zone=label_zone)
                if pre_collision or final_collision:
                    log.warning("[IK] attempt %d/%d in collision (pre=%s final=%s), retrying with new seed",
                                attempt + 1, max_attempts, pre_collision, final_collision)
                    continue

            # FK residual validation — reject solutions where IK converged poorly
            IK_RESIDUAL_THRESHOLD = 0.02  # metres
            fk_pre   = self.ik_chain.forward_kinematics(list(pre_angles))
            fk_final = self.ik_chain.forward_kinematics(list(final_angles))
            pre_err   = np.linalg.norm(fk_pre[:3, 3]   - np.array(pre_pos))
            final_err = np.linalg.norm(fk_final[:3, 3] - np.array(final_pos))
            if pre_err > IK_RESIDUAL_THRESHOLD or final_err > IK_RESIDUAL_THRESHOLD:
                log.warning("[IK] attempt %d/%d large FK residual (pre=%.4f m, final=%.4f m > %.3f m threshold) — retrying",
                            attempt + 1, max_attempts, pre_err, final_err, IK_RESIDUAL_THRESHOLD)
                continue

            log.info("[IK] Arm%s compute_pick_joints attempt %d/%d OK — target=(%s) pre=%s final=%s (FK err pre=%.4f m final=%.4f m)",
                     arm_number if arm_number is not None else "?", attempt + 1, max_attempts,
                     np.round(task_pos, 4),
                     np.round(pre_angles[1:8], 4),
                     np.round(final_angles[1:8], 4),
                     pre_err, final_err)
            events.emit('ik', f'arm{arm_number or 1}', target=list(task_pos), pre=pre_angles[1:8],
                        final=final_angles[1:8], attempt=attempt + 1, err_pre=pre_err, err_final=final_err,
                        label_zone=label_zone)

            return pre_angles[1:8], final_angles[1:8]

        raise RuntimeError(
            f"[IK] Failed to find a collision-free configuration for target={np.round(task_pos, 4)} "
            f"after {max_attempts} attempts"
        )

    # ── Grasp acquisition (ported from dexnet_pnp.py) ─────────────────────────
    def request_grasp(self, wait_s=5.0):
        """Trigger vision and return (task_pos, target_ori) for the best grasp,
        or None if the bin is empty / no valid grasp (a 'decline'). target_ori
        is None when approaching straight down."""
        self.latest_pose_msg = None
        if not call_trigger_service('/compute_grasps'):
            log.warning("[Grasp] /compute_grasps failed")
            events.emit('grasp', 'declined', reason='compute_grasps_failed', ok=False)
            return None

        deadline = rospy.Time.now() + rospy.Duration(wait_s)
        while self.latest_pose_msg is None and rospy.Time.now() < deadline:
            rospy.sleep(0.1)

        if self.latest_pose_msg is None or not self.latest_pose_msg.poses:
            log.info("[Grasp] No grasp pose returned (bin empty?)")
            _grasp_verdict(False, "no grasp pose returned")
            events.emit('grasp', 'declined',
                        reason='timeout' if self.latest_pose_msg is None else 'no_poses',
                        wait_s=float(wait_s), ok=False)
            return None

        p = self.latest_pose_msg.poses[0]
        raw_pos = [p.position.x, p.position.y, p.position.z]
        if any(np.isnan(v) for v in raw_pos):
            log.warning("[Grasp] NaN in grasp pose %s", raw_pos)
            _grasp_verdict(False, "NaN in the grasp pose")
            events.emit('grasp', 'declined', reason='nan_pose', ok=False)
            return None
        # Calibration residual, applied AFTER the planner: the published pose
        # stays raw; only what the arm is sent to moves.
        task_pos = [float(v) for v in np.asarray(raw_pos) + self.grasp_offset]
        if np.any(self.grasp_offset != 0.0):
            log.info("[Grasp] planner pose (%.3f, %.3f, %.3f) + offset (%+.3f, %+.3f) "
                     "-> (%.3f, %.3f, %.3f)", *raw_pos, self.grasp_offset[0],
                     self.grasp_offset[1], *task_pos)

        x, y, z = task_pos
        if not (PICK_BOUNDS['x_min'] <= x <= PICK_BOUNDS['x_max'] and
                PICK_BOUNDS['y_min'] <= y <= PICK_BOUNDS['y_max'] and
                PICK_BOUNDS['z_min'] <= z <= PICK_BOUNDS['z_max']):
            log.warning("[Grasp] pose (%.3f, %.3f, %.3f) outside safe bounds %s",
                        x, y, z, PICK_BOUNDS)
            _grasp_verdict(False, "outside the safe pick area")
            events.emit('grasp', 'declined', reason='out_of_bounds',
                        pos=[x, y, z], ok=False)
            return None

        target_ori = None
        tilt_deg = None          # stays None when approaching straight down
        if self.use_grasp_orientation:
            q = [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
            if abs(np.linalg.norm(q) - 1.0) > 1e-3:
                log.warning("[Grasp] quaternion not unit (%.4f); approaching "
                            "vertically instead", np.linalg.norm(q))
            else:
                ori = R.from_quat(q).as_matrix()
                tilt = np.degrees(np.arccos(np.clip(-ori[2, 2], -1.0, 1.0)))
                if tilt > self.max_tilt_deg:
                    log.warning("[Grasp] tilt %.1f deg > max_tilt_deg %.1f; "
                                "refusing pick", tilt, self.max_tilt_deg)
                    _grasp_verdict(False, "tilt %.1f deg > max %.1f" % (tilt, self.max_tilt_deg))
                    events.emit('grasp', 'declined', reason='tilt_exceeded',
                                pos=[x, y, z], tilt_deg=float(tilt),
                                max_tilt_deg=self.max_tilt_deg, ok=False)
                    return None
                log.info("[Grasp] using grasp orientation, tilt %.1f deg", tilt)
                target_ori = ori
                tilt_deg = float(tilt)
        log.info("[Grasp] pick at (%.3f, %.3f, %.3f)", x, y, z)
        events.emit('grasp', 'accepted', pos=[x, y, z], raw_pos=list(raw_pos),
                    offset=self.grasp_offset[:2].tolist(), tilt_deg=tilt_deg,
                    straight_down=target_ori is None,
                    n_poses=len(self.latest_pose_msg.poses), ok=True)
        return task_pos, target_ori

    def compute_label_joints(self, zone_number, arm1_depth=None, max_attempts=10):
        """Call /compute_grasps_labelling, wait for the world-frame label pose on the
        matching topic, and return (pre_joints, final_joints) via the label IK.

        The pose's z is the item's top measured by Fast-FoundationStereo. arm1_depth, the
        pick height arm 1 carried over (what this used to place at), is only logged next
        to it for comparison."""
        log.info("[compute_label_joints] Requesting label pose for zone %d", zone_number)

        misses = 0   # service failures / no pose for this zone, up to LABEL_POSE_ATTEMPTS
        for attempt in range(1, max_attempts + 1):
            if zone_number == 1:
                self.latest_label_pose_z1 = None
            else:
                self.latest_label_pose_z2 = None

            miss = None
            empty = False
            self.label_zone_items = None
            # Tell perception which zone this is, so its debug picture draws only this
            # zone's masks and label placement (arm 1's pick is drawn in both).
            rospy.set_param(LABEL_ZONE_PARAM, int(zone_number))
            try:
                called = call_trigger_service('/compute_grasps_labelling')
            finally:
                try:
                    rospy.delete_param(LABEL_ZONE_PARAM)
                except KeyError:
                    pass
            miss, empty = _label_look_miss(called, _service_messages.get('/compute_grasps_labelling', ''),
                                           zone_number)
            if miss is None:
                deadline = rospy.Time.now() + rospy.Duration(5.0)
                while rospy.Time.now() < deadline:
                    msg = self.latest_label_pose_z1 if zone_number == 1 else self.latest_label_pose_z2
                    if msg is not None and msg.poses:
                        break
                    rospy.sleep(0.1)
                else:
                    miss = "no labelling pose received for zone %d within 5 s" % zone_number
            if miss:
                # Often the zone was looked at too soon (arm 1 still above it right after the
                # drop, or the item settling): look again a moment later.
                misses += 1
                if misses >= LABEL_POSE_ATTEMPTS:
                    raise (ZoneEmpty if empty else RuntimeError)(
                        "%s (%d attempts, %.0f s apart)"
                        % (miss[0].upper() + miss[1:], misses, LABEL_POSE_RETRY_S))
                log.warning("[compute_label_joints] %s (attempt %d/%d); looking again in %.0f s",
                            miss, misses, LABEL_POSE_ATTEMPTS, LABEL_POSE_RETRY_S)
                rospy.sleep(LABEL_POSE_RETRY_S)
                continue

            p = msg.poses[0]
            raw_pos = [p.position.x, p.position.y, p.position.z + LABEL_PLACE_CORRECTION_Z]
            task_pos = [float(v) for v in np.asarray(raw_pos) + self.label_offset]
            if np.any(self.label_offset != 0.0):
                log.info("[compute_label_joints] Zone %d label pose (%.3f, %.3f) + offset "
                         "(%+.3f, %+.3f) -> (%.3f, %.3f)", zone_number, raw_pos[0], raw_pos[1],
                         self.label_offset[0], self.label_offset[1], task_pos[0], task_pos[1])
            task_ori = [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]

            if any(np.isnan(v) for v in task_pos + task_ori):
                log.warning("[compute_label_joints] Attempt %d/%d: NaN values in pose for zone %d "
                            "(pos=%s ori=%s), retrying...",
                            attempt, max_attempts, zone_number, task_pos, task_ori)
                continue

            if arm1_depth is not None:
                log.info("[compute_label_joints] Zone %d measured z=%.4f m (arm 1 carried over "
                         "%.4f m, difference %+.4f m)", zone_number, task_pos[2], arm1_depth,
                         task_pos[2] - arm1_depth)

            x, y, z = task_pos
            b = LABEL_POSE_BOUNDS
            if not (b['x_min'] <= x <= b['x_max'] and b['y_min'] <= y <= b['y_max']):
                err_msg = (f"[compute_label_joints] Zone {zone_number} pose (x={x:.4f}, y={y:.4f}) "
                           f"is outside bounds {b}")
                log.error(err_msg)
                raise RuntimeError(err_msg)
            if not (b['z_min'] <= z <= b['z_max']):
                err_msg = (f"[compute_label_joints] Zone {zone_number} z={z:.4f} m is outside "
                           f"[{b['z_min']}, {b['z_max']}]: the measured depth looks wrong "
                           f"(the table is at z ~ 0)")
                log.error(err_msg)
                raise RuntimeError(err_msg)

            self.label_measured_z[zone_number] = float(p.position.z)   # item top, for arm 1's retrieve
            # The zone's items in the same look (published just before the service answered)
            deadline = time.time() + 1.0
            while self.label_zone_items is None and time.time() < deadline:
                rospy.sleep(0.05)
            state = self.label_zone_items or {}
            self.label_zone_info[zone_number] = (state.get('zones') or {}).get(str(zone_number))
            task_ori_Mat = R.from_quat(task_ori).as_matrix()
            rpy = R.from_quat(task_ori).as_euler('xyz', degrees=True)
            log.info("[compute_label_joints] Zone %d received pose: x=%.4f y=%.4f z=%.4f  RPY r=%.2f p=%.2f y=%.2f deg",
                     zone_number,
                     task_pos[0], task_pos[1], task_pos[2],
                     rpy[0], rpy[1], rpy[2])

            pre, final, _tilted = self.label_ik_or_straight(task_pos, task_ori_Mat, zone_number)
            return pre, final

        raise RuntimeError(f"NaN values in labelling pose for zone {zone_number} after {max_attempts} attempts")

    def _label_ik(self, task_pos, target_ori, zone_number, q_now=None, q_safe=None, wide=True):
        """(pre_joints, final_joints) for the label pose, solved like arm 1's input pick
        (compute_flat_pick_joints): the label joints from _flat_ik (joints 3 and 5 pulled
        to 0, the arm untwisted) from a few starts, and the pre-label joints backed
        APPROACH_DISTANCE out along the tool axis (compute_retract_joints), so pre-label
        and label have the same arm shape and the press is a straight line along the press
        direction, tilted or not.

        A candidate is kept only if it stays FLAT_PICK_MIN_LIMIT_GAP inside the joint
        limits, does not reach round from behind (LABEL_MAX_BASE_TURN), presses in a
        straight line (PICK_MAX_DESCENT_*), and every move arm 2 makes with it (now ->
        pre-label -> label -> pre-label -> LABELLING_SAFE) is clear of the arm-2 obstacles
        all the way (label_path_collisions). Of those, the lowest J3^2 + J5^2 +
        LABEL_TRAVEL_WEIGHT x (joint motion from now to pre-label, sum of squares) wins.
        Both label orientations (LABEL_TOOL_FLIP: the same label turned 180 deg) are tried,
        and each solution's twin with J7 half a turn round.

        q_now: arm 2's joints now (default: read from the arm, else LABELLING_SAFE);
        q_safe: LABELLING_SAFE's joints (default: pose_to_joints); wide: also try the wide
        starts when the usual ones find nothing usable (label_ik_or_straight leaves them
        out for a tilted press, so its straight-down fallback comes sooner)."""
        if q_safe is None:
            q_safe = np.asarray(self.pose_to_joints("LABELLING_SAFE"), dtype=float)
        if q_now is None:
            try:
                q_now = np.asarray(self.label_arm.get_joints(), dtype=float)
            except Exception as exc:  # noqa: BLE001 — LABELLING_SAFE is where APPLY starts from
                log.warning("[IK] arm2 get_joints failed (%s); using LABELLING_SAFE", exc)
                q_now = q_safe
        q_now, q_safe = np.asarray(q_now, dtype=float), np.asarray(q_safe, dtype=float)
        task_pos = np.asarray(task_pos, dtype=float)
        best, cands, tried, why = None, [], 0, {}
        stages = [(target_ori, False), (target_ori @ LABEL_TOOL_FLIP, False)]
        if wide:
            stages += [(target_ori, True), (target_ori @ LABEL_TOOL_FLIP, True)]
        for ori, wide in stages:
            if wide:
                best = best or self._first_clear_label(cands, q_now, q_safe, why)
                if best is not None:
                    break   # the wide starts only when the usual ones found nothing usable
            for seed in self.flat_pick_starts(task_pos, wide):
                tried += 1
                final, _ = self._flat_ik(task_pos, ori, seed=seed, quiet=True)
                if final is None:
                    why["no flat IK"] = why.get("no flat IK", 0) + 1
                    continue
                pre = self.compute_retract_joints(final, APPROACH_DISTANCE, quiet=True)
                if pre is None:
                    why["no pre-label along the tool axis"] = why.get("no pre-label along the tool axis", 0) + 1
                    continue
                good = False
                for turn in (0.0, -np.pi, np.pi):   # J7 half a turn round: the label turned 180 deg
                    p, f = pre.copy(), final.copy()
                    p[6] += turn
                    f[6] += turn
                    cand = self.score_label_joints(p, f, q_now)
                    if isinstance(cand, str):
                        why[cand] = why.get(cand, 0) + 1
                        continue
                    good = good or f[2] ** 2 + f[4] ** 2 < 0.05
                    cands.append((cand[0], p, f, cand[1], cand[2]))
                if good:
                    break   # this orientation: an untwisted arm found, more starts add nothing
        best = best or self._first_clear_label(cands, q_now, q_safe, why)
        if best is None:
            raise RuntimeError("[IK] no label solution for %s (%d starts: %s)" % (
                np.round(task_pos, 4), tried, ", ".join("%s %d" % kv for kv in sorted(why.items()))))
        cost, pre, final, gap, travel = best
        log.info("[IK] label: J3/J5 %+.2f/%+.2f, %.2f rad from the nearest joint limit, joint "
                 "motion to pre-label %.2f rad (largest %.2f rad), press along the tool axis — "
                 "pre=%s final=%s", final[2], final[4], gap, float(np.abs(pre - q_now).sum()),
                 float(np.abs(pre - q_now).max()), np.round(pre, 4), np.round(final, 4))
        events.emit('ik', 'arm2', target=list(task_pos), pre=list(pre), final=list(final),
                    label_zone=zone_number, limit_gap=gap)
        return pre, final

    def _first_clear_label(self, cands, q_now, q_safe, why):
        """The cheapest of the label candidates (cost, pre, final, gap, travel) whose moves
        are clear of the obstacles (label_path_collisions), or None. Candidates checked are
        taken out of `cands`; refusals are counted in `why`. Collisions are the slow check,
        so they are checked last and only until one candidate passes."""
        cands.sort(key=lambda c: c[0])
        while cands:
            cand = cands.pop(0)
            hit = self.label_path_collisions(q_now, cand[1], cand[2], q_safe)
            if hit is None:
                return cand
            key = "collides (%s)" % hit[0]
            why[key] = why.get(key, 0) + 1
        return None

    def label_ik_or_straight(self, task_pos, target_ori, zone_number, q_now=None, q_safe=None):
        """(pre_joints, final_joints, tilted): _label_ik for the label pose; when that finds
        nothing for a tilted press (perception tilts it toward a sloped surface), the same
        label pressed straight down (the tool axis turned back to vertical, the label's
        direction kept) instead, as before the press tilt. A tilted press is tried from the
        usual starts only (no wide starts), so the fallback comes after ~2 s, not 8-30 s."""
        tilt = _tilt_deg(target_ori)
        try:
            pre, final = self._label_ik(task_pos, target_ori, zone_number, q_now=q_now, q_safe=q_safe,
                                        wide=tilt <= 0.5)
            return pre, final, tilt > 0.5
        except RuntimeError as exc:
            if tilt <= 0.5:
                raise
            log.warning("[IK] %s; pressing straight down instead of tilted %.0f deg", exc, tilt)
            pre, final = self._label_ik(task_pos, _straight_down(target_ori), zone_number,
                                        q_now=q_now, q_safe=q_safe)
            return pre, final, False

    def score_label_joints(self, pre, final, q_now):
        """(cost, limit gap, travel) for these label joints (see _label_ik) before the
        collision check, or a short reason they are refused."""
        lims = np.array([self.ik_chain.links[i].bounds for i in range(1, 8)], dtype=float)
        gap = float(min(np.min(np.minimum(q - lims[:, 0], lims[:, 1] - q)) for q in (pre, final)))
        if gap < FLAT_PICK_MIN_LIMIT_GAP:
            return "near a joint limit"
        if max(abs(pre[0]), abs(pre[2]), abs(final[0]), abs(final[2])) > LABEL_MAX_BASE_TURN:
            return "reaches from behind"
        if not self.straight_move_ok(pre, final, PICK_MAX_DESCENT_CHANGE, PICK_MAX_DESCENT_OFF_LINE):
            return "press not straight"
        travel = float(np.sum((pre - q_now) ** 2))
        return final[2] ** 2 + final[4] ** 2 + LABEL_TRAVEL_WEIGHT * travel, gap, travel

    def label_path_collisions(self, q_now, pre, final, q_safe, step=LABEL_PATH_STEP):
        """The first collision with the arm-2 obstacles along the moves APPLY makes with
        these joints, as (move, fraction along it, (block, obstacle) pairs), or None. The
        goto_joints moves are checked every `step` rad of the largest joint change: now ->
        pre-label, the press (pre-label -> label, where the cup may meet the table, as in
        _label_collisions) and its retract (the same path back), pre-label ->
        LABELLING_SAFE."""
        for name, a, b, table_ok in (("to pre-label", q_now, pre, False),
                                     ("press", pre, final, True),
                                     ("to labelling safe", pre, q_safe, False)):
            a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
            n = max(2, int(np.ceil(np.abs(b - a).max() / step)) + 1)
            for t in np.linspace(0.0, 1.0, n):
                hits = self._label_collisions(a + t * (b - a), allow_tool_on_table=table_ok)
                if hits:
                    return name, float(t), hits
        return None

    def pose_to_joints(self, location_tag, depth_offset=0.0, flat=False, xy=None):
        """Resolve a location tag to joint angles via IK.

        Args:
            location_tag (str): Key in Target_Task_Poses.json, e.g. 'LABEL_ZONE_1'.
            depth_offset (float): Offset added to the z-translation before IK (default 0.0).
            flat (bool): prefer the solution with joints 3 and 5 at 0 (see _flat_ik), so
                the same pose always gets the same untwisted arm; falls back to ikpy.
            xy: (x, y) to use instead of the tag's, keeping its height and orientation
                (a pick point inside a label zone).

        Returns:
            np.ndarray: 7-element joint angle array compatible with goto_joints().
        """
        with open(TARGET_POSES_FILE) as f:
            task_poses = json.load(f)

        if location_tag not in task_poses:
            raise KeyError(f"Location tag '{location_tag}' not found in {TARGET_POSES_FILE}. "
                           f"Available: {list(task_poses.keys())}")

        entry = task_poses[location_tag]
        tx, ty, tz = entry["translation"]
        if xy is not None:
            tx, ty = float(xy[0]), float(xy[1])
        tz += depth_offset
        target_pos = [tx, ty, tz]
        target_rot = np.array(entry["rotation"])

        if flat:
            q, err = self._flat_ik(target_pos, target_rot, max_err=FLAT_ARM_MAX_SHORT)
            if q is not None:
                log.info("[IK] pose_to_joints '%s' depth_offset=%.4f (flat arm%s) → joints=%s",
                         location_tag, depth_offset,
                         "" if err < 0.002 else ", %.0f mm short: out of reach" % (1000 * err),
                         np.round(q, 4))
                return q
            log.warning("[IK] pose_to_joints '%s': no flat-arm solution, using ikpy's", location_tag)

        initial_guess = [0.0] * self.chain_length
        if 4 < self.chain_length:
            initial_guess[4] = -1.5

        angles = self.ik_chain.inverse_kinematics(
            target_position=target_pos,
            target_orientation=target_rot,
            orientation_mode="all",
            initial_position=initial_guess,
        )
        problem, first_err = self._ik_check(angles, target_pos, target_rot)
        if problem:
            # e.g. OUTPUT1 from a tall item: this seed gives a twisted arm with joint 3
            # past franka-interface's limit, which then refuses every motion. Other seeds,
            # keeping the valid solution nearest to this one (similar arm shape) that is
            # no less accurate.
            log.warning("[IK] pose_to_joints '%s': first solution rejected (%s); trying "
                        "other seeds", location_tag, problem)
            rng = np.random.default_rng(zlib.crc32(location_tag.encode()))   # repeatable
            best = None
            for _ in range(IK_RESEEDS):
                guess = [0.0] * self.chain_length
                for i in range(1, 8):
                    lo, hi = self.ik_chain.links[i].bounds
                    guess[i] = rng.uniform(lo + IK_LIMIT_MARGIN, hi - IK_LIMIT_MARGIN)
                cand = self.ik_chain.inverse_kinematics(
                    target_position=target_pos, target_orientation=target_rot,
                    orientation_mode="all", initial_position=guess)
                bad, err = self._ik_check(cand, target_pos, target_rot)
                if bad or err > max(first_err, 0.005) + 0.002:
                    continue
                dist = np.abs(np.asarray(cand[1:8]) - np.asarray(angles[1:8])).sum()
                if best is None or dist < best[0]:
                    best = (dist, cand)
            if best is None:
                raise RuntimeError(
                    "[IK] no joint solution for '%s' (depth offset %.3f m) at least %.2f rad "
                    "inside the joint limits: %s" % (location_tag, depth_offset,
                                                     IK_LIMIT_MARGIN, problem))
            angles = best[1]
        log.info("[IK] pose_to_joints '%s' depth_offset=%.4f → joints=%s",
                 location_tag, depth_offset, np.round(angles[1:8], 4))
        return angles[1:8]

    def _ik_check(self, angles, target_pos, target_rot):
        """(problem, position error in m) for an IK result. problem is None, or why it is
        unusable: a joint within IK_LIMIT_MARGIN of its limit (franka-interface stops
        ~0.017 rad short of the hardware limit and then refuses every motion)."""
        fk = self.ik_chain.forward_kinematics(list(angles))
        pos_err = float(np.linalg.norm(fk[:3, 3] - np.asarray(target_pos)))
        for i in range(1, 8):
            lo, hi = self.ik_chain.links[i].bounds
            if not (lo + IK_LIMIT_MARGIN <= angles[i] <= hi - IK_LIMIT_MARGIN):
                return "joint %d at %.3f rad, limits %.3f..%.3f" % (i, angles[i], lo, hi), pos_err
        return None, pos_err

    def compute_retract_joints(self, start_joints, distance, step=0.005, quiet=False):
        """Joints `distance` m further back along the tool axis from the pose at
        start_joints, keeping the orientation; None if there is no usable solution.

        Solved by small steps along that line with the Jacobian pseudo-inverse (the
        least joint motion each step) rather than ikpy, whose solution can change the
        arm's shape: one goto_joints move then curves well off the line (up to 70 mm on
        logged picks for 20 cm, vs 39 mm max / 5 mm median this way)."""
        fk, rot_err = self._fk7, _rot_err
        q = np.array(start_joints, dtype=float)
        T0 = fk(q)
        ori, start = T0[:3, :3], T0[:3, 3]
        n = max(1, int(np.ceil(distance / step)))
        for k in range(1, n + 1):
            target = start - ori[:, 2] * distance * k / n
            for _ in range(5):
                T, J = self._fk_jacobian7(q)
                e = np.r_[target - T[:3, 3], rot_err(T[:3, :3], ori)]
                if np.linalg.norm(e) < 1e-6:
                    break
                q = q + np.linalg.pinv(J) @ e
        full = [0.0] * self.chain_length
        full[1:8] = q
        problem, err = self._ik_check(full, target, ori)
        if problem or err > 0.005:
            if not quiet:
                log.warning("[IK] no %.2f m retract solution (%s, FK err %.4f m)", distance,
                            problem or "inaccurate", err)
            return None
        return q

    def _fk7(self, q):
        """Flange pose (4x4) for the 7 arm joints q."""
        full = [0.0] * self.chain_length
        full[1:8] = q
        return self.ik_chain.forward_kinematics(full)

    def _fk_jacobian7(self, q, h=1e-6):
        """(pose, 6x7 Jacobian: position rows, then rotation rows) at q, numerically."""
        T = self._fk7(q)
        J = np.zeros((6, 7))
        for j in range(7):
            dq = np.zeros(7)
            dq[j] = h
            T2 = self._fk7(q + dq)
            J[:3, j] = (T2[:3, 3] - T[:3, 3]) / h
            J[3:, j] = _rot_err(T[:3, :3], T2[:3, :3]) / h
        return T, J

    def _flat_ik(self, target_pos, target_rot, max_err=0.002, iters=300, seed=None,
                 quiet=False):
        """Joints reaching the pose with the arm as flat as it allows: joints 3 and 5
        pulled to 0 (the arm in one vertical plane, upper arm not twisted), which for a
        cup pointing down is an exact solution wherever it can reach. Gauss-Newton on the
        pose, with that pull in the Jacobian's null space so it never costs accuracy, kept
        IK_LIMIT_MARGIN inside the joint limits. Where the pose is out of reach it ends
        at the nearest it can get. Returns (joints, position error in m), or (None, err)
        if that error is over max_err or a joint ends near its limit. seed: the start
        (default FLAT_ARM_SEED turned to face the target); quiet: no warning on failure."""
        target_pos = np.asarray(target_pos, dtype=float)
        lims = np.array([self.ik_chain.links[i].bounds for i in range(1, 8)], dtype=float)
        lo, hi = lims[:, 0] + IK_LIMIT_MARGIN, lims[:, 1] - IK_LIMIT_MARGIN
        if seed is None:
            q = np.array(FLAT_ARM_SEED, dtype=float)
            q[0] = np.arctan2(target_pos[1], target_pos[0])   # face the target
        else:
            q = np.clip(np.array(seed, dtype=float), lo, hi)
        pull = np.diag([0, 0, 1, 0, 1, 0, 0]).astype(float)
        for _ in range(iters):
            T, J = self._fk_jacobian7(q)
            e = np.r_[target_pos - T[:3, 3], _rot_err(T[:3, :3], target_rot)]
            Jp = np.linalg.pinv(J)
            dq = Jp @ e + (np.eye(7) - Jp @ J) @ (pull @ -q)
            n = np.linalg.norm(dq)
            if n < 1e-9:
                break
            q = np.clip(q + (dq * (0.3 / n) if n > 0.3 else dq), lo, hi)
        full = [0.0] * self.chain_length
        full[1:8] = q
        problem, err = self._ik_check(full, target_pos, target_rot)
        if problem or err > max_err:
            if not quiet:
                log.warning("[IK] no flat-arm solution (%s, FK err %.4f m)",
                            problem or "inaccurate", err)
            return None, err
        return q, err

    @staticmethod
    def flat_pick_starts(task_pos, wide=False):
        """The _flat_ik starts compute_flat_pick_joints tries for each cup order; wide: the
        ones it tries when those give nothing usable, with J1 turned away from the item."""
        yaw = np.arctan2(task_pos[1], task_pos[0])
        if wide:
            return [[yaw + d1, 0.3, 0.0, -2.2, 0.0, 2.5, j7]
                    for d1 in (-0.75, 0.75, -1.5, 1.5) for j7 in (-2.0, 0.4, 2.6)]
        starts = [[yaw, 0.3, 0.0, -2.2, 0.0, 2.5, j7] for j7 in (-2.0, -0.8, 0.4, 1.6, 2.6)]
        starts += [[yaw, -0.3, 0.0, -2.6, 0.0, 2.3, j7] for j7 in (-0.8, 0.4, 1.6)]
        return starts

    def straight_move_ok(self, q0, q1, max_change, max_off_line):
        """True if a goto_joints move q0 -> q1 meant to be a straight line is one: no
        J1/J3/J5/J7 change over max_change (rad), and the cup within max_off_line (m) of
        the straight line between its ends all the way (goto_joints interpolates joints)."""
        q0, q1 = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float)
        if np.abs(q1 - q0)[[0, 2, 4, 6]].max() > max_change:
            return False
        a, b = self._fk7(q0)[:3, 3], self._fk7(q1)[:3, 3]
        ab = b - a
        for s in np.linspace(0.1, 0.9, 9):
            p = self._fk7(q0 + s * (q1 - q0))[:3, 3]
            t = np.clip((p - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0)
            if np.linalg.norm(p - (a + t * ab)) > max_off_line:
                return False
        return True

    def input_retract_joints(self, final_joints, quiet=True):
        """Joints INPUT_RETRACT_DISTANCE back up the cup axis from the pick, or None if
        there are none or the move would not be straight (PICK_MAX_RETRACT_*)."""
        back = self.compute_retract_joints(final_joints, INPUT_RETRACT_DISTANCE, quiet=quiet)
        if back is None or not self.straight_move_ok(final_joints, back, PICK_MAX_RETRACT_CHANGE,
                                                     PICK_MAX_RETRACT_OFF_LINE):
            return None
        return back

    def flat_pick_candidate(self, task_pos, ori, seed):
        """One compute_flat_pick_joints candidate from one _flat_ik start: see
        score_flat_pick, or None if there is no solution or no straight pre-pick."""
        final, _ = self._flat_ik(task_pos, ori, seed=seed, quiet=True)
        if final is None:
            return None
        pre = self.compute_retract_joints(final, APPROACH_DISTANCE, quiet=True)
        if pre is None:
            return None
        return self.score_flat_pick(task_pos, pre, final)

    def score_flat_pick(self, task_pos, pre, final):
        """(cost, pre, final, limit gap, retract_ok) for these pick joints, or None if they
        are under FLAT_PICK_MIN_LIMIT_GAP from a joint limit, the descent is not straight
        (PICK_MAX_DESCENT_*), or J1 points over PICK_MAX_FACING away from the item."""
        lims = np.array([self.ik_chain.links[i].bounds for i in range(1, 8)], dtype=float)

        def limit_gap(q):
            return float(np.min(np.minimum(q - lims[:, 0], lims[:, 1] - q)))

        gap = min(limit_gap(pre), limit_gap(final))
        if gap < FLAT_PICK_MIN_LIMIT_GAP:
            return None
        facing = (pre[0] - np.arctan2(task_pos[1], task_pos[0]) + np.pi) % (2 * np.pi) - np.pi
        if abs(facing) > PICK_MAX_FACING:
            return None
        if not self.straight_move_ok(pre, final, PICK_MAX_DESCENT_CHANGE, PICK_MAX_DESCENT_OFF_LINE):
            return None
        retract_ok = self.input_retract_joints(final) is not None
        descent = float(np.abs(final - pre)[[0, 2, 4, 6]].max())
        cost = (final[2] ** 2 + final[4] ** 2
                + PICK_J7_WEIGHT * (pre[6] - PICK_J7_HOME) ** 2
                + PICK_DESCENT_WEIGHT * descent ** 2
                + (0.0 if retract_ok else 10.0))
        return cost, pre, final, gap, retract_ok

    def compute_flat_pick_joints(self, task_pos, target_ori=None):
        """(pre_joints, final_joints) for the input pick with joints 3 and 5 as near 0 as
        the grasp allows, or None if no solution keeps FLAT_PICK_MIN_LIMIT_GAP from every
        joint limit and within the PICK_MAX_* limits (score_flat_pick): FetchInput then
        declines the grasp.

        The grasp is kept exactly: position, cup axis and cup line, or the cup line turned
        180 deg (CUP_FLIP), which only swaps the two identical cups. The final joints come
        from _flat_ik from a few starts; the pre joints from backing straight up the cup
        axis by APPROACH_DISTANCE (compute_retract_joints), so pre-pick and pick have the
        same arm shape and the descent is a straight line. Of the valid solutions the one
        with the smallest J3^2 + J5^2 wins, plus PICK_J7_WEIGHT x (pre-pick J7 - PICK_J7_HOME)^2
        (picks the cup order with less wrist turn from home) and PICK_DESCENT_WEIGHT x the
        largest J1/J3/J5/J7 change on the descent, squared (avoids arms reaching round from
        the other side), preferring one that also allows the INPUT_RETRACT_DISTANCE retract.
        Each solution's twin with the cups swapped (J7 half a turn round) is weighed too."""
        target_ori = VERTICAL_ORI if target_ori is None else np.asarray(target_ori)
        task_pos = np.asarray(task_pos, dtype=float)
        best = None
        tried = 0
        for ori, wide in ((target_ori, False), (target_ori @ CUP_FLIP, False),
                          (target_ori, True), (target_ori @ CUP_FLIP, True)):
            if wide and best is not None:
                break   # the wide starts only when the usual ones found nothing usable
            for seed in self.flat_pick_starts(task_pos, wide):
                tried += 1
                cand = self.flat_pick_candidate(task_pos, ori, seed)
                if cand is None:
                    continue
                cost, pre, final, gap, retract_ok = cand
                flipped = ori is not target_ori
                if best is None or cost < best[0]:
                    best = (cost, pre, final, flipped, gap)
                # The same arm with the cups swapped: J7 half a turn round (the starts may
                # not find it), so the cup order with less wrist turn is always weighed.
                for turn in (-np.pi, np.pi):
                    twin_pre, twin_final = pre.copy(), final.copy()
                    twin_pre[6] += turn
                    twin_final[6] += turn
                    twin = self.score_flat_pick(task_pos, twin_pre, twin_final)
                    if twin is not None and twin[0] < best[0]:
                        best = (twin[0], twin_pre, twin_final, not flipped, twin[3])
                if final[2] ** 2 + final[4] ** 2 < 0.05 and retract_ok:
                    break   # this cup order: J3/J5 within ~0.2 rad, more starts add nothing
        if best is None:
            log.warning("[IK] no flat-arm pick solution %.2f rad inside the joint limits "
                        "with a straight descent and J1 facing the item (%d starts) for "
                        "target %s", FLAT_PICK_MIN_LIMIT_GAP, tried, np.round(task_pos, 4))
            return None
        _, pre, final, flipped, gap = best
        log.info("[IK] flat-arm pick: J3/J5 %+.2f/%+.2f, %.2f rad from the nearest joint "
                 "limit%s — pre=%s final=%s", final[2], final[4], gap,
                 ", cups swapped (180 deg)" if flipped else "",
                 np.round(pre, 4), np.round(final, 4))
        events.emit('ik', 'arm1', target=list(task_pos), pre=pre, final=final,
                    flat=True, cups_swapped=bool(flipped), limit_gap=gap)
        return pre, final

    def _contact_to_pre_joints(self, contact_joints):
        full = [0.0] * self.chain_length
        full[1:8] = contact_joints
        tf = self.ik_chain.forward_kinematics(full)
        pre_pos = tf[:3, 3] + np.array([0.0, 0.0, APPROACH_DISTANCE])
        initial_guess = [0.0] * self.chain_length
        if 4 < self.chain_length:
            initial_guess[4] = -1.5
        pre_angles = self.ik_chain.inverse_kinematics(
            target_position=pre_pos, target_orientation=tf[:3, :3], orientation_mode="all", initial_position=initial_guess)
        return pre_angles[1:8]


class ZoneManager:
    def __init__(self):
        self.lock = Lock()
        self.states = {'A': 'EMPTY', 'B': 'EMPTY'}  # Initial states: EMPTY, NEEDS_LABEL, READY_FOR_PICKUP
        self.busy = {'A': False, 'B': False}        # False, or the arm using it ('arm1'/'arm2')
        self.depths = {'A': 0.0, 'B': 0.0}          # Tracks object depth per zone
        self.measured_z = {'A': None, 'B': None}    # item top z measured by the ZED before labelling
        self.items = {'A': None, 'B': None}         # (name, expiry) of the item in the zone
        # From perception's look at the zone before labelling (ApplyLabel):
        self.n_items = {'A': 0, 'B': 0}             # items seen in the zone (0 = not looked at yet)
        self.top_pick = {'A': None, 'B': None}      # the top item's pick point [x, y, z], arm 1's frame
        # True when the zone's item was left behind by a pick (it came in under or beside
        # another one): arm 1 did not put it where it lies.
        self.leftover = {'A': False, 'B': False}

    def reset_items(self, zone):
        """Forget what was seen in a zone (a new drop, the zone emptied, or its state set
        by hand): the next pick is at the taught position unless a look says otherwise."""
        self.n_items[zone] = 0
        self.top_pick[zone] = None
        self.leftover[zone] = False

    def set_state(self, zone, new_state):
        """Set zone state and log the transition."""
        old_state = self.states[zone]
        self.states[zone] = new_state
        log.info("[ZoneManager] Zone %s: %s → %s", zone, old_state, new_state)
        events.emit('zone', zone, old=old_state, new=new_state)


# Globals
manager = ZoneManager()
hardware = None  # Will be initialized in main()

# Operator settings from argparse (set in main())
opts = None

# Item metadata provided by the operator at startup; CHANGE ITEM / ITEMS ADDED on the
# dashboard change it mid-run (_item_dialog). An item keeps the details it was picked with:
# _held_item while arm 1 carries it, then manager.items[zone] until it is labelled.
_item_name = ""
_item_expiry = ""
_held_item = None

# Used instead of the setup GUI with --skip-item-setup
DEFAULT_ITEM_NAME = "test_item"
DEFAULT_EXPIRY_DAYS = 7

# Cycle counter for output tracking
_items_placed_output = 0
# Pick counter: the 'pick' timeline in the run recording
_pick_n = 0
# Consecutive planner declines (module level: FetchInput is re-entered per attempt)
_declines = 0
# Consecutive missed picks (cup came out empty), retried up to --pick-retries times
_pick_misses = 0
# Set after --max-declines empty scans: arm 1 loads nothing until the operator resumes it
# into FETCH_INPUT or DECIDE_HUB from its recovery window (INTERVENE on the dashboard)
_bin_empty = threading.Event()
BIN_EMPTY_ACTIVITY = "Input bin empty: add items, then click ITEMS ADDED"
# Labels applied (dashboard)
_labels_applied = 0
# Grasp and labelling success per item name, and time per labelled item (dashboard)
run_stats = RunStats(emit=lambda *a, **kw: events.emit(*a, **kw))
# The two arm state machines and the run's start time (dashboard), set in main()
_machines = {}
_run_started = None

# ==============================================================================
# SECTION 2: HUMAN RECOVERY GUI & HELPERS
# ==============================================================================

def _show_recovery_gui(arm_name, failed_state, error_msg, valid_states,
                       fa, vacuum_on_service, vacuum_off_service):
    """Show a blocking Tkinter recovery dialog for the failed arm only.

    Returns:
        The chosen state name (str), or 'shutdown'.
    """
    result = {'choice': 'shutdown'}

    def _run():
        root = tk.Tk()
        root.title(f"[ORIO] Human Recovery — {arm_name}")
        root.configure(bg='#1e1e2e')
        root.resizable(False, False)

        # ── Header ──────────────────────────────────────────────────────────
        header = tk.Frame(root, bg='#e55', pady=8)
        header.pack(fill='x')
        tk.Label(header, text="  HUMAN INTERVENTION REQUIRED",
                 font=('Helvetica', 14, 'bold'), fg='white', bg='#e55').pack()

        # ── Failure info ─────────────────────────────────────────────────────
        info = tk.Frame(root, bg='#1e1e2e', padx=16, pady=10)
        info.pack(fill='x')
        tk.Label(info, text=f"Arm:          {arm_name}",
                 font=('Courier', 11), fg='#cdd6f4', bg='#1e1e2e', anchor='w').pack(fill='x')
        tk.Label(info, text=f"Failed state: {failed_state}",
                 font=('Courier', 11), fg='#f38ba8', bg='#1e1e2e', anchor='w').pack(fill='x')
        tk.Label(info, text=f"Error:        {str(error_msg)[:120]}",
                 font=('Courier', 10), fg='#fab387', bg='#1e1e2e', anchor='w',
                 wraplength=480, justify='left').pack(fill='x', pady=(0, 6))

        # ── Arm controls ─────────────────────────────────────────────────────
        ctrl_frame = tk.LabelFrame(root, text=f" Arm Controls — {arm_name} ",
                                   bg='#1e1e2e', fg='#89b4fa',
                                   font=('Helvetica', 10, 'bold'), padx=12, pady=8)
        ctrl_frame.pack(fill='x', padx=16, pady=(0, 6))

        status_var = tk.StringVar(value="")
        status_lbl = tk.Label(ctrl_frame, textvariable=status_var, font=('Courier', 10),
                              fg='#a6e3a1', bg='#1e1e2e', anchor='w')
        status_lbl.pack(fill='x', pady=(0, 6))

        def _call_vacuum(service_name):
            """Call a vacuum service, with a single reconnect attempt on failure."""
            if disable_pneumatics:
                log.info("[Recovery GUI] vacuum disabled — skipping %s", service_name)
                return
            if no_label_suction and service_name.startswith('/orio/lbl_cup/'):
                log.info("[Recovery GUI] label suction off (--no-label-suction) — skipping %s", service_name)
                return
            try:
                rospy.wait_for_service(service_name, timeout=5.0)
                proxy = rospy.ServiceProxy(service_name, Trigger)
                proxy()
            except Exception as exc:
                raise RuntimeError(f"Vacuum service {service_name} failed: {exc}")

        btn_row1 = tk.Frame(ctrl_frame, bg='#1e1e2e')
        btn_row1.pack(fill='x', pady=(0, 4))
        btn_row2 = tk.Frame(ctrl_frame, bg='#1e1e2e')
        btn_row2.pack(fill='x')

        _BTN = dict(relief='flat', padx=10, pady=4, font=('Courier', 10))

        # Button actions run in background threads, which must not touch Tk: the window
        # may be closed (E-Stop, Ctrl-C) before they finish, and Tk objects freed from
        # another thread abort the whole process ("Tcl_AsyncDelete"). They post their
        # result here instead; show_results() shows it from this window's thread.
        results = queue.Queue()
        running = [0]   # actions still running; Resume stays disabled until 0

        def _run_in_thread_guarded(fn, label):
            """Run fn() in a background thread; buttons stay enabled so multiple
            actions can be queued while a previous one is executing."""
            status_var.set(f"Running: {label}…")
            running[0] += 1
            resume_btn.config(state='disabled', text="Wait: action running…")

            def _task():   # no Tk objects in here (see above)
                try:
                    fn()
                    results.put(f"Done: {label}")
                except Exception as exc:
                    log.error("[Recovery GUI] %s failed: %s", label, exc)
                    results.put(f"Error: {label} — {exc}")
            threading.Thread(target=_task, daemon=True).start()

        def show_results():
            while True:
                try:
                    msg = results.get_nowait()
                except queue.Empty:
                    break
                running[0] -= 1
                status_var.set(msg)
            if running[0] == 0:
                resume_btn.config(state='normal', text="Resume →")
            root.after(100, show_results)

        b_stop = tk.Button(btn_row1, text="Stop Skill", bg='#f38ba8', fg='#1e1e2e',
                           command=lambda: _run_in_thread_guarded(fa.stop_skill, "Stop Skill"),
                           **_BTN)
        b_stop.pack(side='left', padx=(0, 6))

        b_reset = tk.Button(btn_row1, text="Reset Joints", bg='#89b4fa', fg='#1e1e2e',
                            command=lambda: _run_in_thread_guarded(fa.reset_joints, "Reset Joints"),
                            **_BTN)
        b_reset.pack(side='left', padx=(0, 6))

        b_von = tk.Button(btn_row2, text="Vacuum ON", bg='#a6e3a1', fg='#1e1e2e',
                          command=lambda: _run_in_thread_guarded(
                              lambda: _call_vacuum(vacuum_on_service), "Vacuum ON"),
                          **_BTN)
        b_von.pack(side='left', padx=(0, 6))

        b_voff = tk.Button(btn_row2, text="Vacuum OFF", bg='#fab387', fg='#1e1e2e',
                           command=lambda: _run_in_thread_guarded(
                               lambda: _call_vacuum(vacuum_off_service), "Vacuum OFF"),
                           **_BTN)
        b_voff.pack(side='left')

        # ── Zone state editor ────────────────────────────────────────────────
        zone_frame = tk.LabelFrame(root, text=" Zone Manager State ",
                                   bg='#1e1e2e', fg='#89b4fa',
                                   font=('Helvetica', 10, 'bold'), padx=12, pady=8)
        zone_frame.pack(fill='x', padx=16, pady=(0, 6))

        zone_options = ['EMPTY', 'NEEDS_LABEL', 'READY_FOR_PICKUP']
        zone_vars = {}
        for zone in ['A', 'B']:
            row = tk.Frame(zone_frame, bg='#1e1e2e')
            row.pack(fill='x', pady=2)
            tk.Label(row, text=f"Zone {zone}:", width=8,
                     font=('Courier', 11), fg='#cdd6f4', bg='#1e1e2e').pack(side='left')
            var = tk.StringVar(value=manager.states[zone])
            zone_vars[zone] = var
            ttk.Combobox(row, textvariable=var, values=zone_options,
                         state='readonly', width=22).pack(side='left', padx=6)

        def apply_zone_changes():
            with manager.lock:
                for zone in ['A', 'B']:
                    if manager.states[zone] != zone_vars[zone].get():
                        manager.reset_items(zone)
                        run_stats.zone_set(zone, manager.states[zone], zone_vars[zone].get())
                    manager.states[zone] = zone_vars[zone].get()
                    manager.busy[zone] = False
            log.info("[Recovery] Zones updated: %s  busy: %s", manager.states, manager.busy)

        tk.Button(zone_frame, text="Apply Zone Changes", command=apply_zone_changes,
                  bg='#313244', fg='#cdd6f4', relief='flat', padx=8).pack(pady=(6, 0))

        # ── State selector ───────────────────────────────────────────────────
        sel_frame = tk.LabelFrame(root, text=f" Jump to State — {arm_name} ",
                                  bg='#1e1e2e', fg='#89b4fa',
                                  font=('Helvetica', 10, 'bold'), padx=12, pady=8)
        sel_frame.pack(fill='x', padx=16, pady=(0, 8))
        tk.Label(sel_frame, text="Choose the state to run next:",
                 font=('Courier', 11), fg='#cdd6f4', bg='#1e1e2e').pack(anchor='w')
        choice_var = tk.StringVar(value=valid_states[0])
        for s in valid_states:
            tk.Radiobutton(sel_frame, text=s, variable=choice_var, value=s,
                           font=('Courier', 11), fg='#a6e3a1', bg='#1e1e2e',
                           selectcolor='#313244', activebackground='#1e1e2e').pack(anchor='w')

        # ── Action buttons ───────────────────────────────────────────────────
        btn_frame = tk.Frame(root, bg='#1e1e2e', pady=10)
        btn_frame.pack(fill='x', padx=16)

        def on_resume():
            if running[0]:   # an arm action is still running: arm 1 would get two commands
                return
            apply_zone_changes()
            result['choice'] = choice_var.get()
            root.destroy()

        def on_estop():
            if messagebox.askyesno("E-Stop", "Emergency stop — shut down everything?", parent=root):
                result['choice'] = 'shutdown'
                root.destroy()

        resume_btn = tk.Button(btn_frame, text="Resume →", command=on_resume,
                               bg='#a6e3a1', fg='#1e1e2e', font=('Helvetica', 12, 'bold'),
                               relief='flat', padx=16, pady=6, disabledforeground='#585b70')
        resume_btn.pack(side='left', padx=(0, 12))
        tk.Button(btn_frame, text="E-Stop / Shutdown", command=on_estop,
                  bg='#f38ba8', fg='#1e1e2e', font=('Helvetica', 12, 'bold'),
                  relief='flat', padx=16, pady=6).pack(side='left')

        root.protocol("WM_DELETE_WINDOW", on_estop)

        def poll_stop():   # E-STOP/Ctrl-C or SHUTDOWN from elsewhere: close and end this arm
            if _stopping():
                result['choice'] = 'shutdown'
                root.destroy()
                return
            root.after(300, poll_stop)
        root.after(300, poll_stop)
        root.after(100, show_results)
        root.lift()
        root.focus_force()
        root.mainloop()

    def _run_and_free():
        _run()
        # The window's Tk objects sit in reference cycles (poll_stop reschedules itself),
        # so they are not freed when _run returns. Free them HERE, in the thread that made
        # them: left to the garbage collector, they are freed later from whichever thread
        # it runs in, and Tcl aborts the whole process ("Tcl_AsyncDelete: async handler
        # deleted by the wrong thread").
        gc.collect()

    with _gui_lock:  # only one Tkinter window at a time — Tk is not thread-safe
        gui_thread = threading.Thread(target=_run_and_free, daemon=True)
        gui_thread.start()
        gui_thread.join()  # block the smach thread until the operator responds
    return result['choice']


# ── Recovery from the dashboard ──────────────────────────────────────────────
# An arm that needs help posts a request (what failed, which steps it can resume from)
# in the dashboard status; the dashboard's recovery panel answers on CMD_TOPIC with JSON
# commands. The Tk window above is the fallback when no dashboard is connected.

CMD_TOPIC = '/orio/dashboard/cmd'   # {"cmd": "hello" | "action" | "zone" | "resume", ...}
DASHBOARD_ALIVE_S = 3.0             # a dashboard heard from this recently is connected
DASHBOARD_LOST_S = 6.0              # silent this long while an arm waits: Tk window instead
ZONE_STATES = ('EMPTY', 'NEEDS_LABEL', 'READY_FOR_PICKUP')


class RecoveryBoard:
    """The open recovery request per arm, and the arm actions run for it. Commands come
    from the ROS callback thread; the arm's state machine thread waits in ask()."""

    ACTIONS = ('stop_skill', 'reset_joints', 'vacuum_on', 'vacuum_off')
    ACTION_NAME = {'stop_skill': "Stop motion", 'reset_joints': "Send home",
                   'vacuum_on': "Suction on", 'vacuum_off': "Suction off"}

    def __init__(self):
        self.lock = Lock()
        self.heard = 0.0     # last command from a dashboard
        self.req = {}        # arm -> the open request (dict, published in the status)
        self.ctx = {}        # arm -> (FrankaArm, vacuum on service, vacuum off service)
        self.answer = {}     # arm -> chosen state
        self.running = {'arm1': 0, 'arm2': 0}
        self._ids = 0

    def dashboard_alive(self):
        return time.time() - self.heard < DASHBOARD_ALIVE_S

    def snapshot(self, arm):
        with self.lock:
            req = self.req.get(arm)
            return dict(req, busy=self.running[arm] > 0) if req else None

    def ask(self, arm, failed, err_msg, choices, fa, vacuum_on, vacuum_off, reason):
        """Post a request and block until the dashboard answers. Returns the chosen state,
        'shutdown' on E-stop / SHUTDOWN, or None if the dashboard went away."""
        with self.lock:
            self._ids += 1
            self.req[arm] = {'id': self._ids, 'failed_state': failed, 'error': str(err_msg),
                             'choices': list(choices), 'reason': reason,
                             'since': time.time(), 'action': None}
            self.ctx[arm] = (fa, vacuum_on, vacuum_off)
            self.answer.pop(arm, None)
        lost = None
        try:
            while True:
                with self.lock:
                    choice = self.answer.pop(arm, None)
                if choice:
                    return choice
                if _stopping():
                    return 'shutdown'
                if self.dashboard_alive():
                    lost = None
                elif lost is None:
                    lost = time.time()
                elif time.time() - lost > DASHBOARD_LOST_S:
                    return None
                rospy.sleep(0.2)
        finally:
            with self.lock:
                self.req.pop(arm, None)

    def on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        self.heard = time.time()
        arm = cmd.get('arm')
        with self.lock:
            req = self.req.get(arm)
            if req is None or cmd.get('id') != req['id']:
                return   # a hello, or for a request that is already closed
            kind = cmd.get('cmd')
            if kind == 'resume':
                if self.running[arm]:
                    log.warning("[%s Recovery] resume ignored: an arm action is still running",
                                arm.upper())
                elif cmd.get('state') in req['choices']:
                    self.answer[arm] = cmd['state']
                return
            if kind == 'action' and cmd.get('action') in self.ACTIONS:
                self.running[arm] += 1
                req['action'] = {'name': self.ACTION_NAME[cmd['action']], 'state': 'running',
                                 'msg': '', 't': time.time()}
                threading.Thread(target=self._run_action, args=(arm, cmd['action']),
                                 daemon=True).start()
                return
        if kind == 'zone' and cmd.get('zone') in ('A', 'B') and cmd.get('state') in ZONE_STATES:
            log.info("[%s Recovery] zone %s set from the dashboard", arm.upper(), cmd['zone'])
            with manager.lock:
                run_stats.zone_set(cmd['zone'], manager.states[cmd['zone']], cmd['state'])
                manager.set_state(cmd['zone'], cmd['state'])
                manager.reset_items(cmd['zone'])

    def _run_action(self, arm, action):
        fa, vacuum_on, vacuum_off = self.ctx[arm]
        name = self.ACTION_NAME[action]
        log.info("[%s Recovery] %s (dashboard)", arm.upper(), name)
        try:
            if action == 'stop_skill':
                fa.stop_skill()
            elif action == 'reset_joints':
                hardware._move(arm, fa.reset_joints, duration=5, desc="go home (recovery)",
                               pausable=False)
                arm_status.set(arm, target=None)
            elif not call_trigger_service(vacuum_on if action == 'vacuum_on' else vacuum_off):
                raise RuntimeError("the vacuum service did not answer")
            result = {'state': 'done', 'msg': ''}
        except Exception as exc:  # noqa: BLE001 — shown on the dashboard
            log.error("[%s Recovery] %s failed: %s", arm.upper(), name, exc)
            result = {'state': 'error', 'msg': str(exc)}
        with self.lock:
            self.running[arm] -= 1
            req = self.req.get(arm)
            if req is not None:
                req['action'] = dict(result, name=name, t=time.time())


recovery_board = RecoveryBoard()


def _ask_recovery(arm, title, failed, err_msg, choices, fa, vacuum_on, vacuum_off):
    """The operator's choice for a stopped arm: from the dashboard's recovery panel when
    a dashboard is connected, otherwise (or if it goes away) from the Tk window."""
    reason = 'intervene' if 'intervene' in str(err_msg).lower() else 'error'
    if recovery_board.dashboard_alive():
        log.warning("[%s Recovery] waiting for the operator on the dashboard", arm.upper())
        choice = recovery_board.ask(arm, failed, err_msg, choices, fa, vacuum_on, vacuum_off,
                                    reason)
        if choice is not None:
            return choice
        log.warning("[%s Recovery] the dashboard stopped answering: opening the recovery "
                    "window instead", arm.upper())
    return _show_recovery_gui(title, failed, err_msg, choices, fa, vacuum_on, vacuum_off)


# ── Item change from the dashboard ───────────────────────────────────────────

_item_dialog = {'kind': None}   # 'change' (CHANGE ITEM) or 'refill' (ITEMS ADDED) while open
_item_dialog_lock = Lock()


def _open_item_dialog(kind):
    """The dashboard's CHANGE ITEM ('change') or ITEMS ADDED ('refill'): show the item
    setup window, the current item prefilled. 'change' pauses both arms while it is open
    and resumes them after (unless the run was paused already); 'refill' leaves them
    running, and arm 1 picks again once an item is confirmed. False if one is open."""
    with _item_dialog_lock:
        if _item_dialog['kind']:
            return False
        _item_dialog['kind'] = kind
    threading.Thread(target=_item_dialog_run, args=(kind,), daemon=True,
                     name='item-dialog').start()
    return True


def _item_dialog_run(kind):
    global _item_name, _item_expiry, _declines
    paused_here = kind == 'change' and pause_ctl.pause()
    try:
        log.info("[Item] %s: item window open", "CHANGE ITEM" if kind == 'change' else "ITEMS ADDED")
        with _gui_lock:   # one Tk window at a time
            name, expiry = show_item_setup_gui(
                initial=(_item_name, _item_expiry),
                title="Change Item" if kind == 'change' else "Items Added",
                submit_text="Use this item →" if kind == 'change' else "Start picking →",
                cancel_text="Keep current item" if kind == 'change' else "Cancel",
                cancel_question=None, should_close=_stopping)
            gc.collect()   # free its Tk objects in this thread (see _show_recovery_gui)
        if not name:
            log.info("[Item] item window closed, item unchanged")
            return
        if (name, expiry) != (_item_name, _item_expiry):
            log.info("[Item] Next picks are '%s' (expiry %s); was '%s' (%s). Items already "
                     "picked keep theirs.", name, expiry, _item_name, _item_expiry)
            events.emit('operator', 'item_change', item=name, expiry=expiry, old=_item_name)
        _item_name, _item_expiry = name, expiry
        if kind == 'refill' and _bin_empty.is_set():
            _bin_empty.clear()
            _declines = 0
            log.info("[Main] Operator: items added to the input bin, arm 1 picks again")
            events.emit('operator', 'refilled', pick=_pick_n)
    except Exception as exc:  # noqa: BLE001 — a failed window must not end the run
        log.error("[Item] item window failed: %s", exc)
    finally:
        _item_dialog['kind'] = None
        if paused_here and not _stopping():
            pause_ctl.resume()


def _safe_execute(state_name, fn, userdata):
    """Run fn(userdata); catch any exception, store diagnostics, and return 'failed'.

    After an E-stop/Ctrl-C or SHUTDOWN the state was stopped on purpose: return
    'failed' without the error report, and the recovery state ends this arm instead
    of opening its GUI.
    """
    try:
        return fn(userdata)
    except (Exception, KeyboardInterrupt) as exc:
        if _stopping():
            log.warning("[%s] stopped (%s)", state_name,
                        "E-stop" if interrupted.is_set() else "shutdown")
            return 'failed'
        if isinstance(exc, KeyboardInterrupt):
            raise
        if isinstance(exc, ItemDropped) and drop_finder is not None:
            log.error("[%s] Lost the item: %s — looking for it (table cameras)", state_name, exc)
            events.emit('error', state_name, msg=str(exc), lost_item=True, ok=False)
            userdata.recovery_failed_state = state_name
            userdata.recovery_error_msg = str(exc)
            return 'item_lost'
        if isinstance(exc, InterventionRequested):
            log.warning("[%s] operator intervention: opening the recovery window", state_name)
            events.emit('operator', 'intervene', state=state_name)
        else:
            log.error("[%s] Unhandled exception: %s", state_name, exc)
            events.emit('error', state_name, msg=str(exc), ok=False)
        userdata.recovery_failed_state = state_name
        userdata.recovery_error_msg = str(exc)
        return 'failed'


def _assert_carrying(state, zone=None, n_before=0, depth=0.0, timeout=1.0):
    """The pick cup's check that it still holds the item it carries: lost only when it reads
    open air (RobotHardware.pnp_lost) for all of `timeout`, so a weak seal that holds it
    passes. A failure raises ItemDropped, with what arm 1 was doing recorded in _drop for
    RecoverDrop."""
    deadline = time.monotonic() + timeout
    while hardware.pnp_lost():
        if time.monotonic() >= deadline:
            raise _item_lost(dict(state=state, zone=zone, n_before=int(n_before or 0),
                                  depth=float(depth)),
                             "PNP vacuum lost the item (has-item off, raw %s, needs > %d)"
                             % (hardware.pnp_raw, min(pnp_pick_raw_min, PNP_LOST_RAW_MAX)))
        rospy.sleep(0.05)


class HumanRecoveryArm1(smach.State):
    """Entered whenever an ARM1 state raises an exception.
    Only ARM1 is paused; ARM2 keeps running independently."""

    def __init__(self):
        smach.State.__init__(self,
                             outcomes=ARM1_STATES + ['shutdown'],
                             input_keys=['recovery_failed_state', 'recovery_error_msg'])

    def execute(self, userdata):
        global _declines
        if _stopping():
            return 'shutdown'
        log.warning("[ARM1 Recovery] Pausing ARM1 — showing GUI (ARM2 continues)")
        recovery_event_arm1.set()
        failed = getattr(userdata, 'recovery_failed_state', 'UNKNOWN')
        err_msg = getattr(userdata, 'recovery_error_msg', 'No details available.')
        with manager.lock:  # release any zone locks held by the failed state
            claimed = [z for z in ['A', 'B'] if manager.busy[z] == 'arm1']
            for z in ['A', 'B']:
                manager.busy[z] = False
        run_stats.recovery('arm1', failed, claimed)
        while True:
            choice = _ask_recovery(
                'arm1', "ARM1 (Pick-and-Place)", failed, err_msg, ARM1_STATES,
                hardware.pick_and_place_arm, '/orio/pnp_cup/on', '/orio/pnp_cup/off')
            log.info("[ARM1 Recovery] choice=%s", choice)
            events.emit('recovery', 'arm1', failed_state=failed, error=err_msg, choice=choice)
            recovery_event_arm1.clear()
            _end_intervention_pause()
            if choice == 'shutdown':
                shutdown_event.set()
                return choice
            if choice not in RESCAN_STATES:
                break
            if _bin_empty.is_set():   # the operator says the bin has items again
                log.info("[ARM1 Recovery] resuming picking: the input bin no longer counts "
                         "as empty")
                events.emit('operator', 'refilled', pick=_pick_n)
                _bin_empty.clear()
                _declines = 0
            # The next state photographs the bin: go home first, so the arm is not in
            # the picture the grasp is planned from.
            try:
                log.info("[ARM1 Recovery] going home before re-scanning the bin")
                hardware._move('arm1', hardware.pick_and_place_arm.reset_joints, duration=5,
                               desc="go home before re-scanning the bin")
                arm_status.set('arm1', target=None)
                break
            except Exception as exc:  # noqa: BLE001 — back to the operator, not a crash
                if _stopping():
                    return 'shutdown'
                log.error("[ARM1 Recovery] could not go home: %s", exc)
                recovery_event_arm1.set()
                failed, err_msg = 'GO HOME', "Could not go home before re-scanning: %s" % exc
        log.info("[ARM1 Recovery] resuming")
        return choice


class HumanRecoveryArm2(smach.State):
    """Entered whenever an ARM2 state raises an exception.
    Only ARM2 is paused; ARM1 keeps running independently."""

    def __init__(self):
        smach.State.__init__(self,
                             outcomes=ARM2_STATES + ['shutdown'],
                             input_keys=['recovery_failed_state', 'recovery_error_msg'])

    def execute(self, userdata):
        if _stopping():
            return 'shutdown'
        log.warning("[ARM2 Recovery] Pausing ARM2 — showing GUI (ARM1 continues)")
        recovery_event_arm2.set()
        failed = getattr(userdata, 'recovery_failed_state', 'UNKNOWN')
        err_msg = getattr(userdata, 'recovery_error_msg', 'No details available.')
        with manager.lock:  # release any zone locks held by the failed state
            claimed = [z for z in ['A', 'B'] if manager.busy[z] == 'arm2']
            for z in ['A', 'B']:
                manager.busy[z] = False
        run_stats.recovery('arm2', failed, claimed)
        choice = _ask_recovery(
            'arm2', "ARM2 (Labeling)", failed, err_msg, ARM2_STATES,
            hardware.label_arm, '/orio/lbl_cup/on', '/orio/lbl_cup/off')
        log.info("[ARM2 Recovery] choice=%s", choice)
        _end_intervention_pause()
        events.emit('recovery', 'arm2', failed_state=failed, error=err_msg, choice=choice)
        recovery_event_arm2.clear()
        log.info("[ARM2 Recovery] resuming")

        if choice == 'shutdown':
            shutdown_event.set()
        return choice


# ==============================================================================
# SECTION 3: ARM 1 (LOGISTICS SM) STATES
# ==============================================================================

class TaskSelector(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['do_load', 'do_unload', 'wait', 'shutdown',
                                             'intervene'],
                             output_keys=['recovery_failed_state', 'recovery_error_msg'])

    def execute(self, userdata):
        if shutdown_event.is_set():
            return 'shutdown'
        # Spin-wait while ARM2 is in human recovery (it may be accessing zones)
        while recovery_event_arm2.is_set():
            if shutdown_event.is_set():
                return 'shutdown'
            rospy.sleep(0.2)
        bin_empty = _bin_empty.is_set()
        arm_status.set('arm1', activity=BIN_EMPTY_ACTIVITY if bin_empty
                       else "Choosing the next task")
        pause_ctl.gate('arm1', raise_on_stop=False)
        if shutdown_event.is_set():
            return 'shutdown'
        if _take_intervention('arm1'):
            log.warning("[TaskSelector] operator intervention: opening the recovery window")
            events.emit('operator', 'intervene', state='DECIDE_HUB')
            userdata.recovery_failed_state = 'DECIDE_HUB'
            userdata.recovery_error_msg = "Operator asked to intervene (dashboard)"
            return 'intervene'

        log.debug("[TaskSelector] Evaluating zone states: %s  busy: %s",
                  manager.states, manager.busy)
        with manager.lock:
            has_empty = any(manager.states[z] == 'EMPTY' and not manager.busy[z]
                            for z in ['A', 'B'])
            has_ready = any(manager.states[z] == 'READY_FOR_PICKUP' and not manager.busy[z]
                            for z in ['A', 'B'])

            # Prioritise loading: fetch and drop into any empty zone unless both zones
            # are occupied (no EMPTY slot available), in which case unload a ready zone.
            # With the bin empty there is nothing to load: keep emptying the zones until
            # the operator resumes picking (INTERVENE → FETCH_INPUT).
            if has_empty and not bin_empty:
                log.info("[TaskSelector] → do_load (empty zone available)")
                return 'do_load'
            if has_ready:
                log.info("[TaskSelector] → do_unload (%s, ready zone exists)",
                         "bin empty" if bin_empty else "both zones occupied")
                return 'do_unload'
        log.debug("[TaskSelector] → wait (no actionable zones)")
        rospy.sleep(0.5)
        return 'wait'


class FetchInput(smach.State):
    """Scan the bin, plan a grasp with the new planner, confirm (optionally),
    pick. Declines (low score / no pose / out of bounds / too tilted) loop back
    through DECIDE_HUB; after --max-declines in a row the bin counts as empty
    (_bin_empty): arm 1 keeps emptying the zones, and picks again once the operator
    resumes it into FETCH_INPUT or DECIDE_HUB (dashboard INTERVENE)."""

    def __init__(self):
        smach.State.__init__(self, outcomes=['succeeded', 'no_grasp', 'failed'],
                             output_keys=['item_depth',
                                          'recovery_failed_state', 'recovery_error_msg'])

    def _decline(self, what):
        """A scan that gave no pickable grasp: count it, and after --max-declines in a
        row treat the bin as empty (see the class docstring). Returns 'no_grasp'."""
        global _declines
        _declines += 1
        arm_status.set('arm1', activity="%s (%d in a row), scanning again" % (what, _declines),
                       target=None)
        if _declines == opts.max_declines:
            # Last try: often seal and hold are fine and only access (nothing resting on
            # the item) reads ~0 on every packet of a loose pile.
            log.warning("[FetchInput] Grasp declined: %s (%d/%d) — one more scan with the "
                        "access score ignored", what, _declines, opts.max_declines)
            rospy.set_param(GRASP_IGNORE_ACCESS_PARAM, True)
            events.emit('grasp', 'ignore_access', declines=_declines)
            arm_status.set('arm1', activity="No grasp in %d scans: one more, ignoring access"
                           % _declines, target=None)
            rospy.sleep(0.5)
            return 'no_grasp'
        _delete_param(GRASP_IGNORE_ACCESS_PARAM)
        if _declines > opts.max_declines:
            log.info("[FetchInput] %d declined grasps in a row, the last with access ignored "
                     "(last: %s): input bin counts "
                     "as empty. Arm 1 keeps emptying the zones; add items (or move the "
                     "item), then click ITEMS ADDED on the dashboard's input bin.",
                     _declines, what)
            events.emit('operator', 'bin_empty', declines=_declines,
                        picks=_pick_n, placed=_items_placed_output)
            _bin_empty.set()
            arm_status.set('arm1', activity=BIN_EMPTY_ACTIVITY)
            return 'no_grasp'
        log.warning("[FetchInput] Grasp declined: %s (%d/%d) — re-scanning…",
                    what, _declines, opts.max_declines)
        rospy.sleep(0.5)
        return 'no_grasp'

    def _confirm_pick(self, task_pos):
        """Ask the operator what to do with the planned grasp.
        Returns 'execute' (Enter), 'regenerate' (r), or 'abort' ('q' / shutdown)."""
        while True:
            answer = console.ask(
                "[Loop] Press Enter to execute this pick, "
                "'r' to regenerate the grasp ('q' to abort)...")
            if answer is None or answer in ('q', 'quit', 'abort'):
                return 'abort'
            if answer == '':
                return 'execute'
            if answer in ('r', 'regen', 'regenerate'):
                return 'regenerate'
            print("[Loop] Unrecognised input %r — Enter to execute, 'r' to regenerate, "
                  "'q' to abort." % answer)

    def _bin_changed(self, epoch, above_bin):
        """Pause point before the cup reaches the bin. True if there was a pause after
        the grasp was planned (the operator may have swapped the bin's items): the grasp
        is dropped and planned again. An arm above the bin goes home first, out of the
        camera's view."""
        pause_ctl.gate('arm1')
        if pause_ctl.epoch == epoch:
            return False
        log.info("[FetchInput] Paused after the grasp was planned: the bin may have "
                 "changed, so planning a new grasp")
        events.emit('operator', 'regrasp_after_pause', pick=_pick_n, above_bin=above_bin)
        if above_bin:
            hardware._move('arm1', hardware.pick_and_place_arm.reset_joints, duration=3,
                           desc="clear the bin to re-scan", pausable=False)
        arm_status.set('arm1', target=None)
        return True

    def _run(self, userdata):
        global _pick_n, _declines, _pick_misses, _held_item
        if shutdown_event.is_set():
            return 'no_grasp'   # DECIDE_HUB turns this into a clean shutdown
        pause_ctl.gate('arm1')
        _pick_n += 1
        events.emit('pick', n=_pick_n)
        log.info("[FetchInput] Entering state")
        arm_status.set('arm1', activity="Planning a grasp", target='bin')

        epoch = pause_ctl.epoch   # a pause after this point invalidates the grasp
        excluded = []   # pixels of grasps the arm had no safe pose for; the planner skips them
        try:
            while True:
                _delete_param(LAST_GRASP_PX_PARAM)   # so a stale pixel is never excluded
                grasp = hardware.request_grasp()
                if grasp is None:
                    if excluded:
                        return self._decline("No safe arm pose for %d grasp(s) and no other "
                                             "grasp" % len(excluded))
                    return self._decline("No grasp found")
                task_pos, target_ori = grasp

                if opts.confirm:
                    choice = self._confirm_pick(task_pos)
                    events.emit('operator', choice, pick=_pick_n, pos=list(task_pos))
                    if choice == 'abort':
                        log.info("[FetchInput] Aborted by operator")
                        events.emit('shutdown', 'operator_abort', picks=_pick_n,
                                    placed=_items_placed_output)
                        shutdown_event.set()
                        return 'no_grasp'
                    if choice == 'regenerate':
                        log.info("[FetchInput] Regenerating grasp — re-scanning…")
                        return 'no_grasp'

                hardware.current_fetch_depth = float(task_pos[2])   # the item's surface, not the push
                userdata.item_depth = hardware.current_fetch_depth
                # Go PICK_PUSH_DISTANCE past the grasp point, along the cup axis (tool Z, into the item).
                approach = (VERTICAL_ORI if target_ori is None else np.asarray(target_ori))[:, 2]
                task_pos = list(np.asarray(task_pos, dtype=float) + PICK_PUSH_DISTANCE * approach)

                if not opts.flat_pick:
                    joints = hardware.compute_pick_joints(task_pos, target_ori=target_ori)
                    break
                joints = hardware.compute_flat_pick_joints(task_pos, target_ori=target_ori)
                if joints is not None:
                    break
                # No arm shape reaches this grasp safely (e.g. a steep tilt close to the
                # base folds the arm onto a joint limit): reject it, as ikpy's twisted
                # fallback set off the self-collision reflex. Then plan again without that
                # spot, so the next best grasp in the bin gets its chance.
                _grasp_verdict(False, "no safe arm pose for this grasp")
                events.emit('grasp', 'declined', reason='no_safe_ik', pos=list(task_pos),
                            ok=False)
                px = _get_param(LAST_GRASP_PX_PARAM)
                if (len(excluded) >= opts.ik_alternatives or not px
                        or any(np.hypot(px[0] - e[0], px[1] - e[1]) < 2.0 for e in excluded)):
                    if px and excluded and len(excluded) < opts.ik_alternatives:
                        log.warning("[FetchInput] The planner gave an excluded spot again "
                                    "(is the suction planner up to date?)")
                    return self._decline("No safe arm pose for the grasp" + (
                        " or %d next best" % len(excluded) if excluded else ""))
                excluded.append([float(px[0]), float(px[1])])
                rospy.set_param(GRASP_EXCLUDE_PX_PARAM, excluded)
                log.warning("[FetchInput] No safe arm pose for the grasp at px (%.0f, %.0f): "
                            "planning the next best grasp (%d/%d)", px[0], px[1],
                            len(excluded), opts.ik_alternatives)
                arm_status.set('arm1', activity="No safe arm pose: trying the next best grasp "
                               "(%d/%d)" % (len(excluded), opts.ik_alternatives), target='bin')
                events.emit('grasp', 'next_best', n=len(excluded), px=list(px))
        finally:
            if excluded:
                _delete_param(GRASP_EXCLUDE_PX_PARAM)
        if _declines >= opts.max_declines:
            log.info("[FetchInput] Picking the grasp found with the access score ignored")
            _delete_param(GRASP_IGNORE_ACCESS_PARAM)
        _declines = 0  # a grasp the arm can reach; reset the streak
        hardware.pick_up_pre_joints, hardware.pick_up_final_joints = joints
        log.info("[FetchInput] IK pre_joints:   %s", np.round(hardware.pick_up_pre_joints, 4))
        log.info("[FetchInput] IK final_joints: %s", np.round(hardware.pick_up_final_joints, 4))

        if self._bin_changed(epoch, above_bin=False):
            return 'no_grasp'
        log.info("[FetchInput] Moving to pre-pick")
        hardware._move('arm1', hardware.pick_and_place_arm.goto_joints,
                       hardware.pick_up_pre_joints, duration=3, desc="goto pre-pick",
                       pausable=False)

        if self._bin_changed(epoch, above_bin=True):
            return 'no_grasp'
        run_stats.grasp_try(_item_name)
        log.info("[FetchInput] Descending to pick")
        hardware._move('arm1', hardware.pick_and_place_arm.goto_joints,
                       hardware.pick_up_final_joints, duration=2, desc="descend to contact",
                       pausable=False)

        call_trigger_service('/orio/pnp_cup/on')
        rospy.sleep(1.0)

        # One move straight back out of the bin, INPUT_RETRACT_DISTANCE along the cup axis.
        retract_joints = hardware.input_retract_joints(hardware.pick_up_final_joints,
                                                       quiet=False)
        if retract_joints is None:
            log.warning("[FetchInput] No straight %.2f m retract; retracting to pre-pick "
                        "height (%.2f m) instead", INPUT_RETRACT_DISTANCE, APPROACH_DISTANCE)
            retract_joints = hardware.pick_up_pre_joints
        else:
            log.info("[FetchInput] Retracting %.2f m out of the bin", INPUT_RETRACT_DISTANCE)
        hardware._move('arm1', hardware.pick_and_place_arm.goto_joints,
                       retract_joints, duration=2, desc="retract",
                       pausable=False)

        try:
            hardware.assert_vacuum('pnp', True)
        except RuntimeError as exc:
            return self._missed_pick(exc)
        _pick_misses = 0
        run_stats.grasp_held()
        _held_item = (_item_name, _item_expiry)
        log.info("[FetchInput] Exiting: succeeded (item_depth=%.4f)", hardware.current_fetch_depth)
        return 'succeeded'

    def _missed_pick(self, exc):
        """The cup came out of the bin without the item. Up to --pick-retries times in a
        row: cup off (anything half-held falls back into the bin), go home out of the
        camera's view, and plan a new grasp. One more miss opens the recovery window."""
        global _pick_misses
        _pick_misses += 1
        if _pick_misses > opts.pick_retries:
            log.error("[FetchInput] Missed %d picks in a row: opening the recovery window",
                      _pick_misses)
            _pick_misses = 0
            raise exc   # the recovery window: run_stats.recovery counts this try as failed
        run_stats.grasp_missed()
        log.warning("[FetchInput] Missed the pick (%s). Retry %d/%d: cup off, going home, "
                    "re-scanning", exc, _pick_misses, opts.pick_retries)
        events.emit('pick', 'missed', n=_pick_n, retry=_pick_misses, msg=str(exc), ok=False)
        arm_status.set('arm1', activity="Missed the pick, trying again (%d/%d)"
                       % (_pick_misses, opts.pick_retries), target=None)
        call_trigger_service('/orio/pnp_cup/off')
        hardware._move('arm1', hardware.pick_and_place_arm.reset_joints, duration=5,
                       desc="go home before re-scanning the bin")
        return 'no_grasp'

    def execute(self, userdata):
        return _safe_execute('FETCH_INPUT', self._run, userdata)


class DropToZone(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['dropped', 'wait', 'failed', 'item_lost'],
                             input_keys=['item_depth'],
                             output_keys=['recovery_failed_state', 'recovery_error_msg'])

    def _run(self, userdata):
        global _arm1_at
        log.info("[DropToZone] Entering state (item_depth=%.4f)", userdata.item_depth)
        pause_ctl.gate('arm1')
        target_zone = None
        with manager.lock:
            for z in ['A', 'B']:
                if manager.states[z] == 'EMPTY' and not manager.busy[z]:
                    target_zone = z
                    manager.busy[z] = 'arm1'
                    break

        if not target_zone:
            _raise_if_interrupted()   # this loop has no other way out on Ctrl-C
            log.debug("[DropToZone] No empty zone available → wait")
            arm_status.set('arm1', activity="Holding the item, waiting for a free zone")
            rospy.sleep(0.5)
            return 'wait'

        log.info("[DropToZone] Targeting zone %s", target_zone)
        arm_status.set('arm1', target=target_zone)
        manager.depths[target_zone] = userdata.item_depth
        manager.measured_z[target_zone] = None
        manager.reset_items(target_zone)

        try:
            arm1 = hardware.pick_and_place_arm
            depth = manager.depths[target_zone]
            tag = "LABEL_ZONE_1" if target_zone == 'A' else "LABEL_ZONE_2"
            route = ["L1_INTER"] if target_zone == 'A' else ["L1_INTER", "L2_INTER"]
            if _arm1_at in route:
                # A recovered item, already at a waypoint on the way: carry on after it.
                route = route[route.index(_arm1_at) + 1:]
            _arm1_at = None
            # Transit times: 3 s for a single leg out of the bin or home, 2 s each for two.
            leg_s = 3 if len(route) <= 1 else 2
            route_joints = [hardware.pose_to_joints(wp, depth_offset=depth) for wp in route]
            place_joints = hardware.pose_to_joints(tag, depth_offset=depth + 0.01)
            log.info("[DropToZone] place_joints for %s: %s (via %s)", tag,
                     np.round(place_joints, 4), " -> ".join(route))
            with carrying('DROP_TO_ZONE', zone=target_zone, depth=userdata.item_depth):
                for wp, q in zip(route, route_joints):
                    hardware._move('arm1', arm1.goto_joints, q, duration=leg_s,
                                   desc="transit %s" % wp)
                hardware._move('arm1', arm1.goto_joints, place_joints, duration=3,
                               desc="place in zone %s" % target_zone)
                _assert_carrying('DROP_TO_ZONE', zone=target_zone, depth=userdata.item_depth)
            call_trigger_service('/orio/pnp_cup/off')
            rospy.sleep(pnp_release_s)
            hardware._move('arm1', arm1.reset_joints, duration=2,
                           desc="reset after drop %s" % target_zone, pausable=False)
            arm_status.set('arm1', target=None)


            hardware.assert_vacuum('pnp', False)

            with manager.lock:
                manager.set_state(target_zone, 'NEEDS_LABEL')
                manager.items[target_zone] = _held_item or (_item_name, _item_expiry)
                manager.busy[target_zone] = False
            run_stats.dropped(target_zone)
            log.info("[DropToZone] Exiting: dropped (zone %s)", target_zone)
            return 'dropped'
        except Exception:
            with manager.lock:
                manager.busy[target_zone] = False
            raise

    def execute(self, userdata):
        return _safe_execute('DROP_TO_ZONE', self._run, userdata)


class RetrieveFromZone(smach.State):
    """Pick the labelled item out of a zone, then look at the zone again.

    Where: the top item's centroid as perception measured it, straight down, so the cup
    lands in the middle of the item it labelled. Without a pick point from perception (no
    depth there, or no look at the zone) it is the taught zone position, except for an
    item a pick left behind, which arm 1 did not put there: that stops for help.

    After the pick the zone is scanned (unless --no-zone-rescan), and only that look
    decides whether another item is there: one seen sends the zone back to NEEDS_LABEL,
    none leaves it EMPTY. The item count from before the pick (perception's look when
    the label was placed) is logged but never acted on."""

    def __init__(self):
        smach.State.__init__(self, outcomes=['picked', 'no_items', 'failed', 'item_lost'],
                             output_keys=['retrieved_depth', 'retrieved_zone',
                                          'recovery_failed_state', 'recovery_error_msg'])

    def _pick_point(self, zone, depth_taught):
        """(xy or None for the taught position, pick height) for this zone's pick."""
        n_items, top = manager.n_items[zone], manager.top_pick[zone]
        why = "an item left by the last pick" if manager.leftover[zone] else "the labelled item"
        if top is None:
            if manager.leftover[zone]:
                raise RuntimeError("Zone %s has %s, but perception gave no pick point for it (no "
                                   "depth there?), and arm 1 did not put it there" % (zone, why))
            log.warning("[RetrieveFromZone] Zone %s: no pick point from perception, picking at "
                        "the taught zone position", zone)
            return None, depth_taught
        if np.any(hardware.zone_pick_offset != 0.0):
            shifted = [top[0] + hardware.zone_pick_offset[0], top[1] + hardware.zone_pick_offset[1], top[2]]
            log.info("[RetrieveFromZone] Zone %s pick point (%.3f, %.3f) + offset (%+.3f, %+.3f) "
                     "-> (%.3f, %.3f)", zone, top[0], top[1], hardware.zone_pick_offset[0],
                     hardware.zone_pick_offset[1], shifted[0], shifted[1])
            top = shifted
        with open(TARGET_POSES_FILE) as f:
            tx, ty, _ = json.load(f)[ZONE_TAG[zone]]["translation"]
        off = float(np.hypot(top[0] - tx, top[1] - ty))
        if off > ZONE_PICK_MAX_OFFSET:
            raise RuntimeError("Zone %s: the top item's pick point (%.3f, %.3f) is %.0f mm from the "
                               "zone position (%.3f, %.3f), over the %.0f mm allowed"
                               % (zone, top[0], top[1], 1000 * off, tx, ty, 1000 * ZONE_PICK_MAX_OFFSET))
        log.info("[RetrieveFromZone] Zone %s: %s, picking the top item at its centroid "
                 "(%.3f, %.3f, z %.4f), %.0f mm from the zone position", zone, why,
                 top[0], top[1], top[2], 1000 * off)
        events.emit('zone_pick', zone, n_items=n_items, leftover=manager.leftover[zone],
                    pos=list(top), offset_m=off)
        return (top[0], top[1]), top[2]

    @staticmethod
    def _after_pick(zone, n_before):
        """Scan the zone arm 1 just picked from and set its state from that look alone:
        an item seen goes back to be labelled, none leaves the zone EMPTY. n_before (the
        count when the label was placed) is only logged."""
        left = 0
        if opts.no_zone_rescan:
            log.info("[RetrieveFromZone] Zone %s not looked at after the pick (--no-zone-rescan)", zone)
        else:
            arm_status.set('arm1', activity="Checking zone %s for another item (ZED)" % zone)
            scan = hardware.scan_zones()
            entry = ((scan or {}).get('zones') or {}).get(str(ZONE_NUMBER[zone]))
            if entry is None:
                log.warning("[RetrieveFromZone] Zone %s could not be looked at after the pick "
                            "(the scan failed); taking it as empty", zone)
            else:
                left = int(entry['n_items'])
        events.emit('zone_rescan', zone, n_before=n_before, n_left=left,
                    rescan=not opts.no_zone_rescan)
        with manager.lock:
            manager.items[zone] = None     # a label for an item left here uses the current item setting
            manager.measured_z[zone] = None
            manager.reset_items(zone)
            if left >= 1:
                log.warning("[RetrieveFromZone] Zone %s still holds %d item(s) after the pick: "
                            "it goes back to be labelled", zone, left)
                manager.leftover[zone] = True
                manager.set_state(zone, 'NEEDS_LABEL')
                run_stats.leftover(zone, _item_name)
            else:
                manager.set_state(zone, 'EMPTY')
            manager.busy[zone] = False
        if left == 0 and n_before >= 2:
            log.info("[RetrieveFromZone] Zone %s is empty after the pick (%d items were counted "
                     "when the label was placed; only the look after the pick counts)", zone, n_before)

    def _run(self, userdata):
        log.info("[RetrieveFromZone] Entering state")
        target_zone = None
        with manager.lock:
            for z in ['A', 'B']:
                if manager.states[z] == 'READY_FOR_PICKUP' and not manager.busy[z]:
                    target_zone = z
                    manager.busy[z] = 'arm1'
                    break

        if not target_zone:
            log.debug("[RetrieveFromZone] No ready zones → no_items")
            return 'no_items'
        arm_status.set('arm1', target=target_zone)

        # The pick height is the item's top as the label arm's ZED measured it in the zone;
        # the height arm 1 grasped it at in the bin is often wrong there (the item settles
        # lower, or was resting on other items). Only without a measurement (e.g. the zone
        # was set ready by hand) does it fall back to that.
        carried = manager.depths[target_zone]
        measured = manager.measured_z[target_zone]
        if measured is None:
            depth = carried
            log.warning("[RetrieveFromZone] Zone %s: no ZED height measured; using arm 1's "
                        "carried-over depth %.4f m", target_zone, carried)
        else:
            depth = measured
        userdata.retrieved_depth = carried   # the output drop height stays as before
        userdata.retrieved_zone = target_zone
        n_before = manager.n_items[target_zone]

        try:
            xy, depth = self._pick_point(target_zone, depth)
            log.info("[RetrieveFromZone] Picking from zone %s (depth=%.4f, %s; carried over %.4f)",
                     target_zone, depth,
                     'top item centroid' if xy is not None else
                     ('ZED' if measured is not None else 'carried over'), carried)
            arm1 = hardware.pick_and_place_arm
            tag = ZONE_TAG[target_zone]
            int_joints = hardware.pose_to_joints("L1_INTER" if target_zone == 'A' else "L2_INTER",
                                                 depth_offset=depth)
            pre_pick_joints = hardware.pose_to_joints(tag, depth_offset=depth + APPROACH_DISTANCE, xy=xy)
            pick_joints = hardware.pose_to_joints(tag, depth_offset=depth - 0.01, xy=xy)
            log.info("[RetrieveFromZone] %s pre_pick=%s pick=%s", target_zone,
                     np.round(pre_pick_joints, 4), np.round(pick_joints, 4))
            hardware._move('arm1', arm1.goto_joints, int_joints, duration=3, desc="transit to zone")
            hardware._move('arm1', arm1.goto_joints, pre_pick_joints, duration=3, desc="pre-pick at zone")
            hardware._move('arm1', arm1.goto_joints, pick_joints, duration=2, desc="descend at zone")

            call_trigger_service('/orio/pnp_cup/on')
            rospy.sleep(1.0)

            log.info("[RetrieveFromZone] Retracting to pre-pick height")
            hardware._move('arm1', arm1.goto_joints, pre_pick_joints, duration=2, desc="retract at zone",
                           pausable=False)
            with carrying('RETRIEVE', zone=target_zone, n_before=n_before, depth=carried):
                hardware._move('arm1', arm1.goto_joints, int_joints, duration=2,
                               desc="transit from zone")
                _assert_carrying('RETRIEVE', zone=target_zone, n_before=n_before, depth=carried)
        except Exception:
            with manager.lock:
                manager.busy[target_zone] = False
            raise
        run_stats.retrieved(target_zone)

        # Arm 1 is clear of the zone here, holding the item: look at what is left.
        self._after_pick(target_zone, n_before)
        log.info("[RetrieveFromZone] Exiting: picked (zone %s)", target_zone)
        return 'picked'

    def execute(self, userdata):
        return _safe_execute('RETRIEVE', self._run, userdata)


class PlaceOutput(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['succeeded', 'failed', 'item_lost'],
                             input_keys=['retrieved_depth', 'retrieved_zone'],
                             output_keys=['recovery_failed_state', 'recovery_error_msg'])

    def _run(self, userdata):
        global _items_placed_output, _arm1_at
        log.info("[PlaceOutput] Entering state (retrieved_depth=%.4f)", userdata.retrieved_depth)
        # --zero-item-depth: drop every item at the same height, reaching into
        # the output box by the fixed margin alone (ported from dexnet_pnp.py).
        item_depth = 0.0 if hardware.zero_item_depth else userdata.retrieved_depth
        if (_items_placed_output % 2) == 0:
            drop_joints = hardware.pose_to_joints("OUTPUT1", depth_offset=item_depth + 0.15, flat=True)
        else:
            drop_joints = hardware.pose_to_joints("OUTPUT2", depth_offset=item_depth + 0.15, flat=True)
        int_joints = hardware.pose_to_joints("L2_INTER", depth_offset=item_depth)
        log.info("[PlaceOutput] drop_joints: %s", np.round(drop_joints, 4))

        arm1 = hardware.pick_and_place_arm
        arm_status.set('arm1', target='output')
        # From zone B arm 1 is at L2_INTER already, and so is an item RecoverDrop picked up
        # (_arm1_at); from zone A it goes through it.
        at_l2 = userdata.retrieved_zone == 'B' or _arm1_at == 'L2_INTER'
        _arm1_at = None
        with carrying('PLACE_OUTPUT', zone=userdata.retrieved_zone, depth=userdata.retrieved_depth):
            if not at_l2:
                hardware._move('arm1', arm1.goto_joints, int_joints, duration=3,
                               desc="transit L2_INTER")
            hardware._move('arm1', arm1.goto_joints, drop_joints, duration=3, desc="goto output")
            _assert_carrying('PLACE_OUTPUT', zone=userdata.retrieved_zone,
                             depth=userdata.retrieved_depth)
        call_trigger_service('/orio/pnp_cup/off')
        rospy.sleep(pnp_release_s)

        hardware._move('arm1', arm1.reset_joints, duration=3, desc="reset after output",
                       pausable=False)
        arm_status.set('arm1', target=None)

        hardware.assert_vacuum('pnp', False)

        _items_placed_output += 1
        run_stats.placed()
        log.info("[PlaceOutput] Exiting: succeeded (total items placed: %d)", _items_placed_output)
        return 'succeeded'

    def execute(self, userdata):
        return _safe_execute('PLACE_OUTPUT', self._run, userdata)


class DropFinder:
    """The three cameras over the table, and where a lost item lies (table_map.py): each
    compares its view with its own picture of the table taken with both arms home and no
    stray items, and the changes are merged on one top-down map in arm 1's frame."""

    def __init__(self, ref_dir, fresh, out_dir):
        if TableMap is None:
            raise RuntimeError("cannot import the table camera code: %s" % _ORBBEC_IMPORT_ERROR)
        self.ref_dir = ref_dir
        self.out_dir = out_dir
        self.n = 0
        self.cams = TableCameras(log=lambda m: log.warning("[DropRecovery] %s", m))
        if not self.cams.src:
            raise RuntimeError("none of the table cameras is up")
        ref = None if fresh else load_frames(ref_dir, names=list(self.cams.src))
        if not ref:
            self.take_reference()
        else:
            self._map(ref)
            log.info("[DropRecovery] Using the saved empty-table pictures from %s (%s; %s)",
                     ref_dir, ", ".join(ref),
                     next(iter(ref.values()))[2].get("taken", "time unknown"))

    def _map(self, refs):
        # Label zones: perception's (the ZED's labelling crop and its buffers, none on the
        # side away from arm 2); zone picks within DROP_ZONE_KEEPOUT_M of the taught position.
        self.detector = TableMap(refs, bounds=DROP_PICK_BOUNDS, zone_pick_radius=DROP_ZONE_KEEPOUT_M,
                                 spot_max_m=DROP_SPOT_MAX_M)   # input zone: input_zone.yaml

    def take_reference(self):
        """The empty-table pictures. Both arms must be home and the table clear of stray items."""
        rospy.sleep(DROP_SETTLE_S)
        frames, err = self.cams.grab(DROP_REF_FRAMES, ffs_frames=3)
        for n, e in err.items():
            log.warning("[DropRecovery] %s: no empty-table picture (%s)", n, e)
        if not frames:
            raise RuntimeError("no camera gave an empty-table picture")
        save_frames(self.ref_dir, frames, by="full_sequence.py")
        self._map(frames)
        log.info("[DropRecovery] Empty-table pictures taken (%s; both arms home; table at z %.4f m): %s",
                 ", ".join(frames), self.detector.table_z, self.ref_dir)
        events.emit('operator', 'drop_reference', table_z=self.detector.table_z, cameras=list(frames))

    def look(self, zone=None, spot=None):
        """One look at the table (arms home). The detection dict, with its picture saved.
        zone: the label zone ('A'/'B') the item was lost at, searched too; the other zone
        (both, with None) is left alone. det['zone'] is set when the item lies in a zone.
        spot: (x, y) where arm 1 was when it lost the item; the nearest item is taken."""
        rospy.sleep(DROP_SETTLE_S)
        frames, err = self.cams.grab(DROP_SCAN_FRAMES)
        for n, e in err.items():
            log.warning("[DropRecovery] %s gave no picture (%s): looking without it", n, e)
        if not frames:
            raise RuntimeError("no table camera gave a picture")
        det = self.detector.detect(frames, zone=zone, spot=spot)
        self.n += 1
        try:
            import cv2
            os.makedirs(self.out_dir, exist_ok=True)
            base = os.path.join(self.out_dir, "look_%03d" % self.n)
            cv2.imwrite(base + ".png", self.detector.draw(det))
            save_frames(base, frames, zone=zone, spot=list(spot) if spot is not None else None)
            det["image"] = base + ".png"
        except Exception as exc:  # noqa: BLE001 — a picture must never stop the recovery
            log.warning("[DropRecovery] could not save the picture: %s", exc)
        self._to_dashboard(det)
        return det

    def _to_dashboard(self, det):
        """The look in the dashboard's GRASP PLAN panel: the reachable zone, the item and
        the grasp. Its red bar (the grasp verdict) says when the item cannot be picked."""
        if not os.path.isdir(DROP_PANEL_DIR):
            return   # grasp panels off (--no-affordance / --no-logging)
        try:
            import cv2
            name = "drop_%s_%03d.png" % (time.strftime("%H%M%S"), self.n)
            tmp = os.path.join(DROP_PANEL_DIR, "." + name)   # the dashboard skips it until renamed
            cv2.imwrite(tmp, self.detector.draw_view(det), [cv2.IMWRITE_PNG_COMPRESSION, 1])
            os.replace(tmp, os.path.join(DROP_PANEL_DIR, name))
        except Exception as exc:  # noqa: BLE001
            log.warning("[DropRecovery] could not show the look on the dashboard: %s", exc)
            return
        if det.get("beyond"):
            _grasp_verdict(False, "lost item beyond the reachable zone (%.0f%% outside)"
                           % (100 * (1 - det.get("inside", 0))))
        elif not det.get("ok"):
            _grasp_verdict(False, "lost item not found on the table")
        else:
            _grasp_verdict(True, "lost item found")


drop_finder = None   # a DropFinder when the table cameras are up (main()); None = no lost-item recovery


class RecoverDrop(smach.State):
    """Arm 1 lost the item it carried (ItemDropped in DROP_TO_ZONE, RETRIEVE or
    PLACE_OUTPUT). Arm 1 stopped where it was the moment its cup read empty (_watch_carry)
    and arm 2 stopped its move too (arm2_hold). Cup off; at the same time arm 1 goes straight
    home and arm 2 to LABELLING_SAFE (no move when it waits there already; else later back to
    where it stopped, unless its move starts there anyway); then the three cameras look at
    the table (DropFinder; of several items the one nearest where arm 1 lost it):

    - on the table (the pick region, outside the label zones): arm 1 picks it at its
      centroid, straight down, takes it straight to the waypoint nearest where it goes
      (L1_INTER for zone A, L2_INTER for zone B or the output; _arm1_at) and carries on
      from there: DROP_TO_ZONE, or PLACE_OUTPUT for an item already labelled;
    - lost while placing into a label zone (DROP_TO_ZONE) or picking from one (RETRIEVE):
      that zone is searched as well, and an item found in it is picked the way RETRIEVE
      picks in a zone (through the zone's waypoint). The other zone is left alone;
    - otherwise the label zones are looked at (ZED): an item from the bin that fell into
      an empty zone is labelled there; a labelled item that fell back into its zone is
      picked from it again (RETRIEVE);
    - otherwise an item from the bin is taken to be back in the input bin (picked again
      from there); a labelled one opens the recovery window (it may be in the output box).

    A pick off the table that comes up empty is tried again --drop-pick-retries times.
    Anything that fails opens the recovery window as for the state that lost the item."""

    def __init__(self):
        smach.State.__init__(self, outcomes=['drop_to_zone', 'place_output', 'rescan', 'failed'],
                             input_keys=['recovery_failed_state', 'recovery_error_msg'],
                             output_keys=['item_depth', 'retrieved_depth', 'retrieved_zone',
                                          'recovery_failed_state', 'recovery_error_msg'])

    # ── both arms out of the picture ──────────────────────────────────────────
    def _clear_both(self):
        """Arm 1 straight home while arm 2 goes to labelling safe, at the same time (both
        leave the table). Returns _park_arm2's joints to send arm 2 back to."""
        err = []

        def arm1_home():
            try:
                hardware._move('arm1', hardware.pick_and_place_arm.reset_joints, duration=4,
                               desc="straight home to look for the lost item", pausable=False)
            except BaseException as exc:  # noqa: BLE001 — raised in this thread below
                err.append(exc)
        t = threading.Thread(target=arm1_home, name="arm1-home", daemon=True)
        t.start()
        try:
            q2 = self._park_arm2()
        finally:
            t.join()
        if err:
            raise err[0]
        return q2

    def _park_arm2(self):
        """Stop arm 2 (mid-move, or between moves at its next pause point; a move at
        contact is finished first) and send it home. Returns the joints to send it back to,
        or None when it was not moved (it is in its recovery window, or its machine has
        ended)."""
        arm2_hold.set()
        deadline = time.time() + DROP_ARM2_WAIT_S
        arm_status.set('arm1', activity="Lost the item: waiting for arm 2 to stop")
        while not pause_ctl.held['arm2']:
            if recovery_event_arm2.is_set():
                log.warning("[DropRecovery] arm 2 is in its recovery window: not moving it "
                            "(the cameras' pictures may show it)")
                return None
            if _active_state(_machines.get('arm2')) is None:
                return None
            if _stopping():
                raise KeyboardInterrupt
            if time.time() > deadline:
                raise RuntimeError("arm 2 did not reach a pause point within %.0f s"
                                   % DROP_ARM2_WAIT_S)
            rospy.sleep(0.1)
        arm2 = hardware.label_arm
        q = np.asarray(arm2.get_joints(), dtype=float)
        # LABELLING_SAFE (where arm 2 waits for a zone, clear of arm 1 and of the cameras'
        # view of the table) rather than home: it usually is there already, and then neither
        # goes nor comes back.
        safe = np.asarray(hardware.pose_to_joints("LABELLING_SAFE"), dtype=float)
        if np.max(np.abs(q - safe)) < 0.02 or np.max(np.abs(q - HOME_JOINTS)) < 0.02:
            return None   # already out of the way
        resume = _arm2_move['desc'] in ARM2_RESUME_FROM_SAFE
        log.info("[DropRecovery] arm 2 going to labelling safe (%s)",
                 "it carries on with '%s' from there" % _arm2_move['desc'] if resume
                 else "it comes back here afterwards")
        hardware._move('arm2', arm2.goto_joints, list(safe), duration=5,
                       desc="labelling safe (arm 1 is looking for a lost item)", pausable=False)
        return None if resume else q

    def _unpark_arm2(self, q):
        try:
            if q is not None and not _stopping():
                log.info("[DropRecovery] arm 2 going back to where it stopped")
                hardware._move('arm2', hardware.label_arm.goto_joints, list(q), duration=5,
                               desc="back to where it stopped", pausable=False)
        finally:
            arm2_hold.clear()

    # ── the pick off the table ────────────────────────────────────────────────
    def _pick(self, det):
        """Pick the item at det's centroid. True if the cup holds it (arm 1 at pre-pick)."""
        arm1 = hardware.pick_and_place_arm
        pos = np.asarray(det['grasp'], dtype=float) + [opts.drop_offset_x, opts.drop_offset_y, 0.0]
        task = pos + PICK_PUSH_DISTANCE * VERTICAL_ORI[:, 2]   # a firmer seal, as in the bin
        if det.get('shifted_m'):
            log.info("[DropRecovery] item on the table: %.0f cm², ~%.0f mm tall, %.0f%% of it in "
                     "the pick zone; its centroid is outside, so picking the centroid of the "
                     "part inside, %.0f mm from it, at (%.3f, %.3f, %.3f), straight down "
                     "(picture: %s)", 1e4 * det['area_m2'],
                     1000 * det['item_height'], 100 * det['inside'], 1000 * det['shifted_m'],
                     pos[0], pos[1], pos[2], det.get('image'))
        else:
            log.info("[DropRecovery] item on the table: %.0f cm², ~%.0f mm tall; picking at its "
                     "centroid (%.3f, %.3f, %.3f), straight down (picture: %s)", 1e4 * det['area_m2'],
                     1000 * det['item_height'], pos[0], pos[1], pos[2], det.get('image'))
        in_zone, via = det.get('zone'), None
        if in_zone:
            # In the label zone it was lost at: the zone's own pick (RetrieveFromZone), at
            # the cameras' point, in and out through the zone's waypoint.
            log.info("[DropRecovery] it lies in label zone %s: picking it there", in_zone)
            xy = (float(pos[0]), float(pos[1]))
            via = hardware.pose_to_joints("L1_INTER" if in_zone == 'A' else "L2_INTER",
                                          depth_offset=float(pos[2]))
            pre = hardware.pose_to_joints(ZONE_TAG[in_zone], xy=xy,
                                          depth_offset=float(pos[2]) + APPROACH_DISTANCE)
            final = hardware.pose_to_joints(ZONE_TAG[in_zone], xy=xy,
                                            depth_offset=float(pos[2]) - 0.01)
        elif opts.flat_pick:
            joints = hardware.compute_flat_pick_joints(list(task))
            if joints is None:
                _grasp_verdict(False, "no safe arm pose for the lost item")
                raise RuntimeError("no safe arm pose to pick the item at (%.3f, %.3f)"
                                   % (pos[0], pos[1]))
            pre, final = joints
        else:
            pre, final = hardware.compute_pick_joints(list(task))
        events.emit('drop', 'pick', pos=pos.tolist(), area=det['area'], pixel=list(det['grasp_px']),
                    zone=in_zone)
        arm_status.set('arm1', activity="Picking up the lost item", target=in_zone or 'table')
        if via is not None:
            hardware._move('arm1', arm1.goto_joints, via, duration=3, desc="transit to zone %s" % in_zone)
        hardware._move('arm1', arm1.goto_joints, pre, duration=3, desc="pre-pick lost item")
        hardware._move('arm1', arm1.goto_joints, final, duration=2, desc="descend to lost item",
                       pausable=False)
        call_trigger_service('/orio/pnp_cup/on')
        rospy.sleep(1.0)
        hardware._move('arm1', arm1.goto_joints, pre, duration=2, desc="lift lost item",
                       pausable=False)
        if via is not None:
            hardware._move('arm1', arm1.goto_joints, via, duration=2,
                           desc="transit from zone %s" % in_zone, pausable=False)
        try:
            hardware.assert_vacuum('pnp', True)
        except RuntimeError as exc:
            log.warning("[DropRecovery] the cup came up empty: %s", exc)
            _grasp_verdict(False, "the cup came up empty on the lost item")
            call_trigger_service('/orio/pnp_cup/off')
            return False
        hardware.current_fetch_depth = float(pos[2])
        return True

    # ── not on the table ──────────────────────────────────────────────────────
    def _in_zones(self, origin, zone, n_before):
        """The label zones' share of the search. Returns an outcome, or None if the item is
        not in a zone either."""
        if opts.no_zone_rescan:
            return None
        arm_status.set('arm1', activity="Lost item: looking in the label zones (ZED)")
        scan = hardware.scan_zones()
        zones = (scan or {}).get('zones') or {}
        if not zones:
            log.warning("[DropRecovery] could not look at the label zones")
            return None
        counts = {z: int((zones.get(str(ZONE_NUMBER[z])) or {}).get('n_items') or 0) for z in 'AB'}
        log.info("[DropRecovery] label zones now hold A=%d B=%d item(s)", counts['A'], counts['B'])
        if origin == 'RETRIEVE':
            if zone in counts and counts[zone] >= max(n_before, 1):
                entry = zones[str(ZONE_NUMBER[zone])]
                top = (entry.get('top') or {}).get('world')
                with manager.lock:
                    manager.top_pick[zone] = hardware.label_to_arm1(top) if top else None
                    manager.n_items[zone] = counts[zone]
                    manager.leftover[zone] = False
                    manager.busy[zone] = False
                    manager.set_state(zone, 'READY_FOR_PICKUP')
                log.warning("[DropRecovery] the labelled item is back in zone %s: picking it "
                            "from there again", zone)
                events.emit('drop', 'found', where='zone %s' % zone, origin=origin)
                return 'rescan'
            return None
        # From the bin: it counts as in a zone when a zone that was empty now holds one.
        with manager.lock:
            for z in ('A', 'B'):
                if manager.states[z] == 'EMPTY' and not manager.busy[z] and counts[z] >= 1:
                    manager.reset_items(z)
                    manager.leftover[z] = True      # arm 1 did not place it: label where it lies
                    manager.items[z] = _held_item or (_item_name, _item_expiry)
                    manager.depths[z] = float(_drop.get('depth') or 0.0)
                    manager.measured_z[z] = None
                    manager.set_state(z, 'NEEDS_LABEL')
                    log.warning("[DropRecovery] the item fell into zone %s: it is labelled there", z)
                    events.emit('drop', 'found', where='zone %s' % z, origin=origin)
                    run_stats.dropped(z)
                    return 'rescan'
        return None

    def _search(self, userdata, origin, zone, n_before):
        """Look, pick, decide. Returns the outcome; raises when it has to stop for help."""
        global _held_item, _arm1_at
        for attempt in range(opts.drop_pick_retries + 1):
            arm_status.set('arm1', activity="Lost item: looking for it on the table (cameras)",
                           target=None)
            # The zone arm 1 was placing into or picking from is part of the search, unless
            # it held other items before the pick: then what the cameras see there may be
            # one of those (unlabelled), so it is left alone and only the ZED's count after
            # the table search (_in_zones) can say the item fell back in.
            search_zone = zone if (origin == 'DROP_TO_ZONE'
                                   or (origin == 'RETRIEVE' and n_before <= 1)) else None
            if origin == 'RETRIEVE' and search_zone is None and attempt == 0:
                log.info("[DropRecovery] zone %s held %d items before the pick: the cameras "
                         "leave it alone", zone, n_before)
            det = drop_finder.look(search_zone, spot=_drop.get('spot'))
            log.info("[DropRecovery] cameras: %s (picture: %s)", det['reason'], det.get('image'))
            if not det['ok']:
                if det.get('changed_frac', 0) > drop_finder.detector.stale_frac:
                    raise RuntimeError("the cameras' empty-table pictures no longer match the "
                                       "table (%s)" % det['reason'])
                if det.get('beyond'):
                    it = det
                    events.emit('drop', 'beyond_zone', origin=origin, pos=it['grasp'],
                                inside=it['inside'], ok=False)
                    raise RuntimeError(
                        "the dropped item was beyond the recovery zone: it lies at (%.3f, %.3f) "
                        "with %.0f%% of it outside the area arm 1 can pick from (more than "
                        "three quarters). Move it by hand (picture: %s)" % (it['grasp'][0], it['grasp'][1],
                        100 * (1 - it['inside']), det.get('image')))
                break
            if self._pick(det):
                depth = float(det['grasp'][2])
                # Not home: straight to the waypoint nearest where the item goes (zone A:
                # L1_INTER; zone B or the output: L2_INTER), before arm 2 moves back.
                wp = ('L1_INTER' if origin == 'DROP_TO_ZONE' and zone == 'A' else 'L2_INTER')
                arm1 = hardware.pick_and_place_arm
                q_wp = hardware.pose_to_joints(wp, depth_offset=depth)
                if np.max(np.abs(np.asarray(arm1.get_joints()) - np.asarray(q_wp))) > 0.02:
                    hardware._move('arm1', arm1.goto_joints, q_wp, duration=3,
                                   desc="transit %s with the recovered item" % wp, pausable=False)
                _arm1_at = wp
                events.emit('drop', 'recovered', origin=origin, attempt=attempt + 1, ok=True)
                if origin == 'DROP_TO_ZONE':
                    userdata.item_depth = depth
                    log.info("[DropRecovery] Recovered the item: taking it to a label zone")
                    return 'drop_to_zone'
                if origin == 'RETRIEVE':
                    RetrieveFromZone._after_pick(zone, n_before)   # it left the zone
                userdata.retrieved_depth = depth
                userdata.retrieved_zone = 'TABLE'
                log.info("[DropRecovery] Recovered the item: taking it to the output")
                return 'place_output'
            if attempt < opts.drop_pick_retries:
                log.warning("[DropRecovery] missed it: home, look again (%d/%d)",
                            attempt + 1, opts.drop_pick_retries)
                hardware._move('arm1', hardware.pick_and_place_arm.reset_joints, duration=3,
                               desc="home to look again", pausable=False)
        else:
            hardware._move('arm1', hardware.pick_and_place_arm.reset_joints, duration=3,
                           desc="home after missing the lost item", pausable=False)
            raise RuntimeError("could not pick the item up off the table (%d tries)"
                               % (opts.drop_pick_retries + 1))

        out = self._in_zones(origin, zone, n_before)
        if out is not None:
            _held_item = None
            return out
        if origin == 'DROP_TO_ZONE':
            log.warning("[DropRecovery] the item is not on the table%s: taking it to be back "
                        "in the input bin, which is picked from again",
                        "" if opts.no_zone_rescan else " or in a label zone")
            events.emit('drop', 'found', where='input bin (assumed)', origin=origin)
            _held_item = None
            return 'rescan'
        raise RuntimeError("the item was not found on the table%s%s (cameras: %s)"
                           % ("" if opts.no_zone_rescan else " or in a label zone",
                              "; it may be in the output box" if origin == 'PLACE_OUTPUT' else "",
                              det['reason']))

    def execute(self, userdata):
        origin = _drop.get('state') or getattr(userdata, 'recovery_failed_state', 'UNKNOWN')
        zone, n_before = _drop.get('zone'), int(_drop.get('n_before') or 0)
        err = getattr(userdata, 'recovery_error_msg', '')
        log.warning("[DropRecovery] %s lost the item (%s): arm 1 home and arm 2 to labelling "
                    "safe at the same time, then the cameras look for it", origin, err)
        events.emit('drop', 'lost', origin=origin, zone=zone, msg=err)
        call_trigger_service('/orio/pnp_cup/off')
        fail_state = origin if origin in ARM1_STATES else 'DECIDE_HUB'
        q2 = None
        try:
            try:
                q2 = self._clear_both()
                out = self._search(userdata, origin, zone, n_before)
            except (Exception, KeyboardInterrupt) as exc:
                if _stopping():
                    log.warning("[DropRecovery] stopped")
                    return 'failed'   # HUMAN_RECOVERY_ARM1 then ends arm 1
                if isinstance(exc, KeyboardInterrupt):
                    raise
                log.error("[DropRecovery] could not recover the item: %s", exc)
                events.emit('drop', 'failed', origin=origin, msg=str(exc), ok=False)
                call_trigger_service('/orio/pnp_cup/off')
                userdata.recovery_failed_state = fail_state
                userdata.recovery_error_msg = "%s. Automatic recovery failed: %s" % (err, exc)
                out = 'failed'
            try:
                self._unpark_arm2(q2)
            except Exception as exc:  # noqa: BLE001 — the operator takes over
                log.error("[DropRecovery] arm 2 could not go back: %s", exc)
                userdata.recovery_failed_state = fail_state
                userdata.recovery_error_msg = "Arm 2 could not go back after the recovery: %s" % exc
                out = 'failed'
        finally:
            arm2_hold.clear()   # never leave arm 2 waiting
            _drop.clear()
        arm_status.set('arm1', target=None)
        return out


# ==============================================================================
# SECTION 4: ARM 2 (LABELING SM) STATES
# ==============================================================================

class GetLabel(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['succeeded', 'failed'],
                             output_keys=['recovery_failed_state', 'recovery_error_msg'])

    def _run(self, userdata):
        log.info("[GetLabel] Entering state")
        pause_ctl.gate('arm2')
        arm_status.set('arm2', target='dispenser')
        arm2 = hardware.label_arm
        hardware._move('arm2', arm2.goto_joints, hardware.label_arm_dispenser_pre,
                       duration=5, desc="goto dispenser pre")
        hardware._move('arm2', arm2.goto_joints, hardware.label_arm_dispenser_contact,
                       duration=5, desc="goto dispenser contact")
        call_trigger_service('/orio/lbl_cup/on')
        rospy.sleep(1.0)

        hardware._move('arm2', arm2.goto_joints, hardware.label_arm_dispenser_pre,
                       duration=2, desc="retract from dispenser", pausable=False)
        safe_joints = hardware.pose_to_joints("LABELLING_SAFE")
        hardware._move('arm2', arm2.goto_joints, safe_joints, duration=3, desc="goto labelling safe")
        arm_status.set('arm2', target=None)

        hardware.assert_vacuum('lbl', True)
        log.info("[GetLabel] Exiting: succeeded")
        return 'succeeded'

    def execute(self, userdata):
        return _safe_execute('GET_LABEL', self._run, userdata)


class ApplyLabel(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['labeled', 'wait', 'failed', 'shutdown'],
                             output_keys=['recovery_failed_state', 'recovery_error_msg'])

    def _run(self, userdata):
        global _labels_applied
        if shutdown_event.is_set():
            return 'shutdown'
        # Spin-wait while ARM1 is in human recovery (it may be accessing zones)
        while recovery_event_arm1.is_set():
            if shutdown_event.is_set():
                return 'shutdown'
            rospy.sleep(0.2)
        pause_ctl.gate('arm2')

        log.info("[ApplyLabel] Entering state (zones: %s  busy: %s)",
                 manager.states, manager.busy)
        target_zone = None
        with manager.lock:
            for z in ['A', 'B']:
                if manager.states[z] == 'NEEDS_LABEL' and not manager.busy[z]:
                    target_zone = z
                    manager.busy[z] = 'arm2'
                    break

        if not target_zone:
            log.debug("[ApplyLabel] No zone needs label → wait")
            arm_status.set('arm2', activity="Holding a label, waiting for an item")
            rospy.sleep(0.5)
            return 'wait'

        arm_status.set('arm2', target=target_zone, activity="Finding where the label goes (ZED)")
        try:
            zone_number = 1 if target_zone == 'A' else 2
            log.info("[ApplyLabel] Applying label to zone %s (zone_number=%d)",
                     target_zone, zone_number)
            hardware.label_measured_z.pop(zone_number, None)
            hardware.label_zone_info.pop(zone_number, None)
            try:
                pre_joints, final_joints = hardware.compute_label_joints(
                    zone_number, arm1_depth=manager.depths[target_zone])
            except ZoneEmpty as exc:
                if not manager.leftover[target_zone]:
                    raise
                # The item seen after arm 1's pick is not there now (it was the arm, or the
                # item was taken out by hand): nothing to label.
                log.warning("[ApplyLabel] Zone %s was to be labelled again but is empty (%s): "
                            "setting it EMPTY", target_zone, exc)
                with manager.lock:
                    manager.reset_items(target_zone)
                    manager.set_state(target_zone, 'EMPTY')
                    manager.busy[target_zone] = False
                run_stats.vanished(target_zone)
                arm_status.set('arm2', target=None)
                return 'wait'
            manager.measured_z[target_zone] = hardware.label_measured_z.get(zone_number)
            # What the same look found in the zone: the label goes on the top item, and
            # arm 1 picks that one (RetrieveFromZone).
            info = hardware.label_zone_info.get(zone_number) or {}
            top_world = (info.get('top') or {}).get('world')
            manager.n_items[target_zone] = int(info.get('n_items') or 1)
            manager.top_pick[target_zone] = hardware.label_to_arm1(top_world) if top_world else None
            if manager.n_items[target_zone] >= 2:
                log.warning("[ApplyLabel] Zone %s holds %d items: labelling the top one",
                            target_zone, manager.n_items[target_zone])
            events.emit('zone_items', target_zone, n_items=manager.n_items[target_zone],
                        leftover=manager.leftover[target_zone], top_pick=manager.top_pick[target_zone])
            log.info("[ApplyLabel] IK pre_joints=%s  final_joints=%s",
                     np.round(pre_joints, 4), np.round(final_joints, 4))

            if opts.no_rfid:
                log.info("[ApplyLabel] RFID off (--no-rfid): label not registered")
            else:
                # the details the item was picked with, not a later CHANGE ITEM's
                name, expiry = manager.items.get(target_zone) or (_item_name, _item_expiry)
                log.info("[ApplyLabel] Registering label — item='%s' expiry='%s'", name, expiry)
                call_add_item_service(name, expiry)

            arm2 = hardware.label_arm
            hardware._move('arm2', arm2.goto_joints, pre_joints, duration=5, desc="goto label pre")
            hardware._move('arm2', arm2.goto_joints, final_joints, duration=5, desc="press label")
            hardware.assert_vacuum('lbl', True)
            call_trigger_service('/orio/lbl_cup/off')
            rospy.sleep(1.0)

            hardware._move('arm2', arm2.goto_joints, pre_joints, duration=2, desc="retract from label",
                           pausable=False)

            safe_joints = hardware.pose_to_joints("LABELLING_SAFE")
            hardware._move('arm2', arm2.goto_joints, safe_joints, duration=3, desc="goto labelling safe")
            arm_status.set('arm2', target=None)

            hardware.assert_vacuum('lbl', False)

            _labels_applied += 1
            with manager.lock:
                manager.set_state(target_zone, 'READY_FOR_PICKUP')
                manager.busy[target_zone] = False
            run_stats.labelled(target_zone)
            log.info("[ApplyLabel] Exiting: labeled (zone %s)", target_zone)
            return 'labeled'
        except Exception:
            with manager.lock:
                manager.busy[target_zone] = False
            raise

    def execute(self, userdata):
        return _safe_execute('APPLY_LABEL', self._run, userdata)


# ==============================================================================
# SECTION 5: MAIN EXECUTION FUNCTION
# ==============================================================================

def _parse_args():
    parser = argparse.ArgumentParser(
        description="ORIO dual-arm pick/place/label sequence (new grasp planners).")
    parser.add_argument('--no-vacuum', '--disable-pneumatics', dest='no_vacuum',
                        action='store_true',
                        help="Dry-run without pneumatics (skip vacuum commands + sensor checks).")
    parser.add_argument('--straight-down', action='store_true',
                        help="Ignore the planner's grasp orientation and always "
                             "approach vertically.")
    parser.add_argument('--max-tilt-deg', type=float, default=45.0,
                        help="Refuse grasps whose approach tilt exceeds this "
                             "(only when honouring grasp orientation).")
    parser.add_argument('--confirm', action='store_true',
                        help="Before each bin pick, wait for Enter (execute), 'r' "
                             "(regenerate the grasp), or 'q' (abort). Safe for bring-up.")
    parser.add_argument('--zero-item-depth', action='store_true',
                        help="Ignore the grasp z when computing the output drop height: "
                             "reach into the output box by the fixed margin alone.")
    parser.add_argument('--max-declines', type=int, default=5,
                        help="Consecutive planner declines (low q / no grasp) before the "
                             "input bin counts as empty (picking resumes from the dashboard: "
                             "INTERVENE on arm 1 → FETCH_INPUT).")
    parser.add_argument('--pick-retries', type=int, default=2, metavar='N',
                        help="When the cup comes out of the bin without the item, turn it "
                             "off, go home and try a new grasp, up to N times in a row "
                             "before opening the recovery window (0 = open it at once).")
    parser.add_argument('--offset-x', type=float, default=0.0, metavar='M',
                        help="World-frame X correction (metres) added to every grasp "
                             "position after the planner returns it, before the arm moves.")
    parser.add_argument('--offset-y', type=float, default=0.0, metavar='M',
                        help="World-frame Y correction (metres), as --offset-x.")
    parser.add_argument('--label-offset-x', type=float, default=0.0, metavar='M',
                        help="X correction (metres, arm 2's base frame) added to arm 2's "
                             "label placement pose. Input-bin picks are not affected.")
    parser.add_argument('--label-offset-y', type=float, default=0.0, metavar='M',
                        help="Y correction (metres), as --label-offset-x.")
    parser.add_argument('--zone-pick-offset-x', type=float, default=0.0, metavar='M',
                        help="X correction (metres, arm 1's frame) added to arm 1's pick "
                             "point in a label zone (the top item from perception; the "
                             "taught zone position is not moved).")
    parser.add_argument('--zone-pick-offset-y', type=float, default=0.0, metavar='M',
                        help="Y correction (metres), as --zone-pick-offset-x.")
    parser.add_argument('--no-label-vacuum-check', action='store_true',
                        help="Testing without labels: skip the label cup's vacuum checks, "
                             "so the run carries on as if a label had been picked up.")
    parser.add_argument('--no-label-suction', action='store_true',
                        help="Never switch the label cup on or off and skip its vacuum checks; "
                             "arm 2 still makes every move (dispenser, label pose, press).")
    parser.add_argument('--no-pnp-vacuum-test', action='store_true',
                        help="Skip the pick cup's vacuum checks (e.g. while its sensor is "
                             "broken), so the run carries on as if the item had been picked up.")
    parser.add_argument('--pnp-vacuum-min', type=int, default=PNP_PICK_RAW_MIN,
                        help="Raw vacuum reading above which the pick cup counts as holding "
                             "an item, even on a seal too weak for the firmware's has-item "
                             "(> %d). Open air reads about 600. Default %d." % (VAC_THRESHOLD_HIGH, PNP_PICK_RAW_MIN))
    parser.add_argument('--speed', type=float, default=DEFAULT_SPEED, metavar='X',
                        help="Run every arm move X times faster than its base time (default "
                             "%.1f; 1 = the old speeds). Long moves stay slow enough that no "
                             "joint peaks above %.1f rad/s." % (DEFAULT_SPEED, MAX_PEAK_JOINT_SPEED))
    parser.add_argument('--ik-alternatives', type=int, default=DEFAULT_IK_ALTERNATIVES, metavar='N',
                        help="When the arm has no safe pose for the planned grasp, plan again "
                             "without that spot up to N times per scan before it counts as a "
                             "decline (default %d; 0 = decline at once)." % DEFAULT_IK_ALTERNATIVES)
    parser.add_argument('--pnp-release-s', type=float, default=DEFAULT_PNP_RELEASE_S, metavar='S',
                        help="Seconds arm 1 holds still with its cup off when it drops an item "
                             "(label zones, output) before moving away (default %.1f). The label "
                             "cup is not affected." % DEFAULT_PNP_RELEASE_S)
    parser.add_argument('--settle-s', type=float, default=DEFAULT_SETTLE_S, metavar='S',
                        help="Seconds to wait after each arm move finishes before the next "
                             "command, so the arm has stopped (default %.1f; 0 = no wait)."
                             % DEFAULT_SETTLE_S)
    parser.add_argument('--no-flat-pick', dest='flat_pick', action='store_false',
                        help="Input pick: use ikpy's solution as before, not the arm shape "
                             "with joints 3 and 5 nearest 0 and the least wrist turn "
                             "(compute_flat_pick_joints), which skips grasps it cannot "
                             "reach safely.")
    parser.add_argument('--skip-item-setup', action='store_true',
                        help="Skip the item setup GUI and use a default item name and "
                             "expiry (%s, today + %d days)." % (DEFAULT_ITEM_NAME, DEFAULT_EXPIRY_DAYS))
    parser.add_argument('--no-rfid', action='store_true',
                        help="Do not register labels with the RFID inventory node "
                             "(skips the 5 s wait for /inventory/add_item on each label).")
    parser.add_argument('--no-zone-rescan', action='store_true',
                        help="Do not look at a label zone again after arm 1 picks from it "
                             "(the zone then always counts as empty, as before).")
    parser.add_argument('--no-dashboard', action='store_true',
                        help="Do not open the live dashboard window (status + Pause). "
                             "The status topic and pause services stay up.")
    parser.add_argument('--no-drop-recovery', action='store_true',
                        help="Do not look for an item the pick cup lost on the way (table cameras): "
                             "open the recovery window as before.")
    parser.add_argument('--drop-new-reference', action='store_true',
                        help="Take new empty-table pictures at start-up (all three cameras; "
                             "both arms home, table clear) instead of using the saved ones. "
                             "They are taken anyway when none are saved.")
    parser.add_argument('--drop-reference-dir', default=DEFAULT_REF_DIR,
                        help="Where the empty-table pictures are kept (orbbec/, xtion/, zed/).")
    parser.add_argument('--drop-dir', default=None,
                        help="Where each look for a lost item is saved (default: "
                             "logging/table_ref/drops_<time>).")
    parser.add_argument('--drop-pick-retries', type=int, default=DEFAULT_DROP_PICK_RETRIES,
                        metavar='N', help="A pick off the table that comes up empty is tried "
                        "again up to N times (default %d)." % DEFAULT_DROP_PICK_RETRIES)
    parser.add_argument('--drop-offset-x', type=float, default=0.0, metavar='M',
                        help="X correction (metres, arm 1's frame) added to a pick off the table.")
    parser.add_argument('--drop-offset-y', type=float, default=0.0, metavar='M',
                        help="Y correction (metres), as --drop-offset-x.")
    parser.add_argument('--check-only', action='store_true',
                        help="Only check that BOTH robots (franka-interface 1 and 2) are "
                             "ready, then exit 0 if ready / non-zero if not. No motion. "
                             "Used as the launcher's pre-flight.")
    args, _ = parser.parse_known_args(rospy.myargv(argv=sys.argv)[1:])
    return args


def _resolve_disable_pneumatics(args):
    """True if any of: --no-vacuum flag, ORIO_DISABLE_PNEUMATICS env,
    ~disable_pneumatics rosparam."""
    env = os.environ.get('ORIO_DISABLE_PNEUMATICS', '').strip().lower() in ('1', 'true', 'yes', 'on')
    param = bool(rospy.get_param('~disable_pneumatics', False))
    return args.no_vacuum or env or param


STATUS_TOPIC = '/orio/dashboard/status'
STATUS_HZ = 5
DASHBOARD_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'orio_dashboard.py')


def _active_state(sm):
    try:
        label = sm.get_active_states()[0] if sm is not None and sm.is_running() else None
    except Exception:  # noqa: BLE001 — a status read must never break the run
        label = None
    return None if label in (None, 'None') else label


def _stats_counting():
    """Whether the clock behind the time per labelled item runs: from the start of the
    run to its end, except while the robot waits on a person: paused, a recovery window
    or INTERVENE open, the item window open, a terminal prompt, or the bin empty with
    nothing left in the cell (waiting for ITEMS ADDED)."""
    if _run_started is None or _stopping() or shutdown_event.is_set():
        return False
    if (pause_ctl.paused or recovery_event_arm1.is_set() or recovery_event_arm2.is_set()
            or any(e.is_set() for e in intervene.values()) or _item_dialog['kind']
            or (console is not None and console.prompt)):
        return False
    if _bin_empty.is_set():
        with manager.lock:
            zones_empty = all(manager.states[z] == 'EMPTY' for z in ('A', 'B'))
        if zones_empty and _active_state(_machines.get('arm1')) == 'DECIDE_HUB':
            return False
    return True


def _status_snapshot():
    """Everything the dashboard shows, as one JSON-able dict."""
    with manager.lock:
        zones = {z: {'state': manager.states[z], 'busy': manager.busy[z] or None,
                     'depth': float(manager.depths[z]), 'items': manager.n_items[z],
                     'leftover': manager.leftover[z]} for z in ('A', 'B')}
    arms = arm_status.snapshot()
    for arm, rec in (('arm1', recovery_event_arm1), ('arm2', recovery_event_arm2)):
        arms[arm].update(state=_active_state(_machines.get(arm)),
                         held=pause_ctl.held[arm], recovery=rec.is_set(),
                         intervene=intervene[arm].is_set(),
                         help=recovery_board.snapshot(arm))
    if hardware is not None:
        arms['arm1'].update(has_item=bool(hardware.pnp_has_item), raw=hardware.pnp_raw)
        arms['arm2'].update(has_item=bool(hardware.lbl_has_item), raw=hardware.lbl_raw)
    return {
        't': time.time(), 'started': _run_started,
        'paused': pause_ctl.paused, 'shutdown': shutdown_event.is_set(),
        'stopping': 'estop' if interrupted.is_set() else ('home' if stop_home.is_set() else None),
        'prompt': console.prompt if console is not None else None,
        'arms': arms, 'zones': zones,
        'counts': {'scans': _pick_n, 'placed': _items_placed_output,
                   'labels': _labels_applied, 'declines': _declines},
        'item': {'name': _item_name, 'expiry': _item_expiry},
        'vacuum': not disable_pneumatics,
        'bin_empty': _bin_empty.is_set(),
        'item_dialog': _item_dialog['kind'],
        'stats': run_stats.snapshot(),
    }


def _start_status_server():
    """Publish _status_snapshot() on STATUS_TOPIC and serve /orio/pause, /orio/resume,
    /orio/estop (as Ctrl-C) and /orio/shutdown (arms home, then exit)."""
    pub = rospy.Publisher(STATUS_TOPIC, String, queue_size=1, latch=True)

    def on_pause(_req):
        changed = pause_ctl.pause()
        return TriggerResponse(success=True, message="paused" if changed else "already paused")

    def on_resume(_req):
        changed = pause_ctl.resume()
        return TriggerResponse(success=True, message="resumed" if changed else "not paused")

    def on_estop(_req):
        request_estop("E-STOP")   # a second call exits the process
        return TriggerResponse(success=True, message="stopping both arms")

    def on_shutdown(_req):
        started = request_home_shutdown()
        return TriggerResponse(success=started,
                               message="arms going home, then exit" if started else "already stopping")

    rospy.Service('/orio/pause', Trigger, on_pause)
    rospy.Subscriber(CMD_TOPIC, String, recovery_board.on_command, queue_size=20)
    rospy.Service('/orio/resume', Trigger, on_resume)
    rospy.Service('/orio/estop', Trigger, on_estop)
    rospy.Service('/orio/shutdown', Trigger, on_shutdown)

    def on_intervene(arm):
        def handler(_req):
            rec = recovery_event_arm1 if arm == 'arm1' else recovery_event_arm2
            if rec.is_set():
                return TriggerResponse(success=False, message="%s is already in recovery" % arm)
            if _stopping():
                return TriggerResponse(success=False, message="the run is stopping")
            _request_intervention(arm)
            log.warning("[Main] Operator intervention for %s: both arms stop at their next "
                        "pause point, then %s's recovery window opens", arm.upper(), arm.upper())
            return TriggerResponse(success=True, message="both arms stopping; %s recovery next" % arm)
        return handler

    rospy.Service('/orio/intervene/arm1', Trigger, on_intervene('arm1'))
    rospy.Service('/orio/intervene/arm2', Trigger, on_intervene('arm2'))

    def on_bin_refilled(_req):
        """The dashboard's ITEMS ADDED: the item window opens; once an item is confirmed
        the input bin counts as full again and arm 1 picks (_item_dialog_run)."""
        if not _bin_empty.is_set():
            return TriggerResponse(success=False, message="the input bin is not marked empty")
        if _stopping() or not _open_item_dialog('refill'):
            return TriggerResponse(success=False, message="the item window is already open")
        return TriggerResponse(success=True, message="item window open")

    def on_change_item(_req):
        """The dashboard's CHANGE ITEM: pause both arms and open the item window."""
        if _stopping() or not _open_item_dialog('change'):
            return TriggerResponse(success=False, message="the item window is already open")
        return TriggerResponse(success=True, message="item window open")

    rospy.Service('/orio/bin_refilled', Trigger, on_bin_refilled)
    rospy.Service('/orio/change_item', Trigger, on_change_item)

    def loop():
        rate = rospy.Rate(STATUS_HZ)
        while not rospy.is_shutdown():
            try:
                run_stats.tick(time.time(), _stats_counting())
            except Exception as exc:  # noqa: BLE001 — the stats must never stop the status
                log.debug("[Dashboard] stats clock failed: %s", exc)
            try:
                pub.publish(String(data=json.dumps(_status_snapshot(), default=str)))
            except Exception as exc:  # noqa: BLE001
                log.debug("[Dashboard] status publish failed: %s", exc)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                return
    threading.Thread(target=loop, daemon=True, name='status').start()


def _start_dashboard():
    """Open the dashboard window as its own process (Tk here is used from several
    threads already). It gets no stdin (the Console owns it), its own session (so the
    terminal's Ctrl-C is ours to handle), and our pid, so it closes if we die."""
    try:
        return subprocess.Popen([sys.executable, '-u', DASHBOARD_SCRIPT,
                                 '--parent-pid', str(os.getpid())],
                                stdin=subprocess.DEVNULL, start_new_session=True)
    except OSError as exc:
        log.warning("[Dashboard] could not start %s: %s", DASHBOARD_SCRIPT, exc)
        return None


def _home_both_arms():
    """SHUTDOWN: both state machines have ended at a pause point (no arm touching an
    item), so send each arm home in turn, as at start-up. A held item stays held until
    main() turns the cups off at home. An arm that cannot get home is logged and left."""
    for arm_name, arm in (('arm1', hardware.pick_and_place_arm), ('arm2', hardware.label_arm)):
        log.warning("[Stop] %s going home", arm_name.upper())
        try:
            hardware._move(arm_name, arm.reset_joints, duration=5,
                           desc="go home (shutdown)", pausable=False)
        except Exception as exc:  # noqa: BLE001 — still try the other arm
            log.error("[Stop] %s could not go home: %s", arm_name.upper(), exc)


def _check_only():
    """Pre-flight: constructing FrankaArm runs wait_for_franka_interface(), which
    raises after ~10s if that robot is not ready. No reset, no motion."""
    ok = True
    for n in (1, 2):
        try:
            FrankaArm(with_gripper=False, old_gripper=False, robot_num=n, init_node=False)
            rospy.loginfo("[Check] Robot %d franka-interface is READY.", n)
        except Exception as exc:  # noqa: BLE001 — report cleanly for the pre-flight
            rospy.logerr("[Check] Robot %d NOT ready: %s", n, exc)
            ok = False
    return 0 if ok else 1


def main():
    global hardware, _item_name, _item_expiry, disable_pneumatics, no_label_vacuum_check, no_label_suction, no_pnp_vacuum_test, pnp_pick_raw_min, motion_speed, settle_s, pnp_release_s, opts, console
    global _run_started, drop_finder
    opts = _parse_args()
    rospy.init_node('full_sequence_fsm')
    _delete_param(GRASP_EXCLUDE_PX_PARAM)   # a run that died mid-pick may have left one
    _delete_param(GRASP_IGNORE_ACCESS_PARAM)

    if opts.check_only:
        return _check_only()

    _setup_logger()
    _init_events()
    log.info("[Main] Node started (run events %s)", "on" if events.enabled else "off")

    disable_pneumatics = _resolve_disable_pneumatics(opts)
    if disable_pneumatics:
        log.warning("[Main] PNEUMATICS DISABLED — vacuum commands and sensor "
                    "checks are no-ops (dry-run mode). Move the cups by hand.")
    no_label_vacuum_check = opts.no_label_vacuum_check
    if no_label_vacuum_check:
        log.warning("[Main] NO LABEL VACUUM CHECK — the label cup's vacuum checks are skipped.")
    no_label_suction = opts.no_label_suction
    if no_label_suction:
        log.warning("[Main] NO LABEL SUCTION — the label cup is never switched and its vacuum "
                    "checks are skipped; arm 2 still makes every move.")
    no_pnp_vacuum_test = opts.no_pnp_vacuum_test
    if no_pnp_vacuum_test:
        log.warning("[Main] NO PNP VACUUM TEST — the pick cup's vacuum checks are skipped.")
    pnp_pick_raw_min = opts.pnp_vacuum_min
    motion_speed = max(0.25, min(float(opts.speed), 3.0))
    settle_s = max(0.0, float(opts.settle_s))
    pnp_release_s = max(0.0, float(opts.pnp_release_s))
    log.info("[Main] Arm 1 holds %.1f s with its cup off at each drop", pnp_release_s)
    log.info("[Main] Motion speed %.2fx (moves no shorter than %.1f s, joints peak <= %.1f rad/s), "
             "%.2f s settle after each move", motion_speed, MIN_MOVE_S, MAX_PEAK_JOINT_SPEED, settle_s)

    random.seed(1)

    # Collect item metadata via GUI before any motion starts.
    if opts.skip_item_setup:
        _item_name = DEFAULT_ITEM_NAME
        _item_expiry = (datetime.date.today()
                        + datetime.timedelta(days=DEFAULT_EXPIRY_DAYS)).isoformat()
    else:
        _item_name, _item_expiry = show_item_setup_gui()
        gc.collect()   # free its Tk objects in this thread, before the arm threads start
    if _item_name is None:
        log.warning("[Main] Setup cancelled by operator — exiting cleanly.")
        events.emit('shutdown', 'operator_cancel')
        return
    log.info("[Main] Operator input — item='%s'  expiry='%s'", _item_name, _item_expiry)
    events.emit('operator', 'setup', item=_item_name, expiry=_item_expiry,
                no_vacuum=disable_pneumatics, straight_down=opts.straight_down,
                confirm=opts.confirm, max_tilt_deg=opts.max_tilt_deg,
                max_declines=opts.max_declines,
                no_label_vacuum_check=no_label_vacuum_check, no_label_suction=no_label_suction,
                no_pnp_vacuum_test=no_pnp_vacuum_test, skip_item_setup=opts.skip_item_setup,
                zero_item_depth=opts.zero_item_depth,
                offset_x=opts.offset_x, offset_y=opts.offset_y,
                label_offset_x=opts.label_offset_x, label_offset_y=opts.label_offset_y,
                zone_pick_offset_x=opts.zone_pick_offset_x,
                zone_pick_offset_y=opts.zone_pick_offset_y)

    console = Console()
    print("\n[ORIO] Type 'q' + Enter to stop cleanly.")

    _start_status_server()
    dashboard = None if opts.no_dashboard else _start_dashboard()
    if dashboard is not None:
        log.info("[Main] Dashboard opened (Pause/Resume there, or "
                 "rosservice call /orio/pause | /orio/resume)")

    # Initialize hardware once node is running
    hardware = RobotHardware(
        use_grasp_orientation=not opts.straight_down,
        max_tilt_deg=opts.max_tilt_deg,
        grasp_offset=(opts.offset_x, opts.offset_y),
        label_offset=(opts.label_offset_x, opts.label_offset_y),
        zone_pick_offset=(opts.zone_pick_offset_x, opts.zone_pick_offset_y),
        zero_item_depth=opts.zero_item_depth)
    _install_sigint_handler()   # after the FrankaArms: they install their own

    # Lost-item recovery: the saved empty-table picture, or a new one (--drop-new-reference,
    # or none saved yet): both arms are home now (RobotHardware), as the picture needs.
    if opts.no_drop_recovery:
        log.info("[DropRecovery] OFF (--no-drop-recovery): a lost item opens the recovery window")
    else:
        drop_dir = opts.drop_dir or os.path.join(os.path.dirname(opts.drop_reference_dir or "."),
                                                 time.strftime("drops_%Y%m%d_%H%M%S"))
        try:
            drop_finder = DropFinder(opts.drop_reference_dir, opts.drop_new_reference, drop_dir)
            log.info("[DropRecovery] ON: a lost item is looked for with %s (looks: %s)",
                     ", ".join(drop_finder.detector.names), drop_dir)
        except Exception as exc:  # noqa: BLE001 — run without it, as before
            log.warning("[DropRecovery] OFF: %s. A lost item opens the recovery window.", exc)

    # Map each ARM1 recovery outcome back to the corresponding state (or finish on shutdown)
    arm1_recovery_transitions = {s: s for s in ARM1_STATES}
    arm1_recovery_transitions['shutdown'] = 'finished'

    sm_logistics = smach.StateMachine(outcomes=['finished'])
    with sm_logistics:
        smach.StateMachine.add('DECIDE_HUB', TaskSelector(),
                               transitions={'do_load': 'FETCH_INPUT', 'do_unload': 'RETRIEVE',
                                            'wait': 'DECIDE_HUB', 'shutdown': 'finished',
                                            'intervene': 'HUMAN_RECOVERY_ARM1'})
        smach.StateMachine.add('FETCH_INPUT', FetchInput(),
                               transitions={'succeeded': 'DROP_TO_ZONE',
                                            'no_grasp':  'DECIDE_HUB',
                                            'failed':    'HUMAN_RECOVERY_ARM1'})
        smach.StateMachine.add('DROP_TO_ZONE', DropToZone(),
                               transitions={'dropped': 'DECIDE_HUB', 'wait': 'DROP_TO_ZONE',
                                            'failed':  'HUMAN_RECOVERY_ARM1',
                                            'item_lost': 'RECOVER_DROP'})
        smach.StateMachine.add('RETRIEVE', RetrieveFromZone(),
                               transitions={'picked': 'PLACE_OUTPUT', 'no_items': 'DECIDE_HUB',
                                            'failed': 'HUMAN_RECOVERY_ARM1',
                                            'item_lost': 'RECOVER_DROP'})
        smach.StateMachine.add('PLACE_OUTPUT', PlaceOutput(),
                               transitions={'succeeded': 'DECIDE_HUB',
                                            'failed':    'HUMAN_RECOVERY_ARM1',
                                            'item_lost': 'RECOVER_DROP'})
        # A lost item (above): found and picked up again, it goes on where it was going.
        smach.StateMachine.add('RECOVER_DROP', RecoverDrop(),
                               transitions={'drop_to_zone': 'DROP_TO_ZONE',
                                            'place_output': 'PLACE_OUTPUT',
                                            'rescan': 'DECIDE_HUB',
                                            'failed': 'HUMAN_RECOVERY_ARM1'})
        smach.StateMachine.add('HUMAN_RECOVERY_ARM1', HumanRecoveryArm1(),
                               transitions=arm1_recovery_transitions)

    # Map each ARM2 recovery outcome back to the corresponding state (or finish on shutdown)
    arm2_recovery_transitions = {s: s for s in ARM2_STATES}
    arm2_recovery_transitions['shutdown'] = 'finished'

    sm_labeling = smach.StateMachine(outcomes=['finished'])
    with sm_labeling:
        smach.StateMachine.add('GET_LABEL', GetLabel(),
                               transitions={'succeeded': 'APPLY',
                                            'failed':    'HUMAN_RECOVERY_ARM2'})
        smach.StateMachine.add('APPLY', ApplyLabel(),
                               transitions={'labeled': 'GET_LABEL', 'wait': 'APPLY',
                                            'failed':  'HUMAN_RECOVERY_ARM2',
                                            'shutdown': 'finished'})
        smach.StateMachine.add('HUMAN_RECOVERY_ARM2', HumanRecoveryArm2(),
                               transitions=arm2_recovery_transitions)

    top_sm = smach.Concurrence(
        outcomes=['done', 'error'],
        default_outcome='error',
        outcome_map={'done': {'ARM1': 'finished', 'ARM2': 'finished'}}
    )
    with top_sm:
        smach.Concurrence.add('ARM1', sm_logistics)
        smach.Concurrence.add('ARM2', sm_labeling)
    _machines.update(arm1=sm_logistics, arm2=sm_labeling)
    _run_started = time.time()

    try:
        sis = smach_ros.IntrospectionServer('orio_visualiser', top_sm, '/ORIO_ROOT')
        sis.start()
        log.info("[Main] Starting state machine execution")
        outcome = top_sm.execute()
        if stop_home.is_set() and not interrupted.is_set():
            _home_both_arms()
            log.warning("[Main] Shutdown from the dashboard: arms sent home")
            events.emit('shutdown', 'operator_home', outcome=outcome)
        elif interrupted.is_set():
            log.warning("[Main] Stopped by E-STOP, Ctrl-C or 'q' while paused: both arms stopped")
            events.emit('shutdown', 'interrupt')
        else:
            log.info("[Main] State machine finished with outcome: %s", outcome)
            events.emit('shutdown', 'finished', outcome=outcome)
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        log.warning("[Main] Interrupt received — requesting clean shutdown")
        events.emit('shutdown', 'interrupt')
        shutdown_event.set()
    finally:
        log.warning("[Main] Shutting down: turning off both vacuums")
        log.info("[Main] Total items placed at output: %d", _items_placed_output)
        events.emit('summary', 'run', items_placed=_items_placed_output, picks=_pick_n)
        stats = run_stats.snapshot()
        events.emit('summary', 'stats', **stats)
        for line in summary_lines(stats):
            log.info("[Stats] %s", line)
        call_trigger_service('/orio/pnp_cup/off')
        call_trigger_service('/orio/lbl_cup/off')
        if 'sis' in locals():
            sis.stop()
        if dashboard is not None and dashboard.poll() is None:
            dashboard.terminate()


if __name__ == '__main__':
    sys.exit(main() or 0)
