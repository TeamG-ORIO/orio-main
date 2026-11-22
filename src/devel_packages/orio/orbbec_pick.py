#!/usr/bin/env python3
"""Pick an item off the table under the Orbbec and drop it in the output box. No grasp model.

The groundwork for recovering a dropped item: the arm goes home, the Orbbec compares the
table with a reference picture of it empty (orbbec_detect.py), the grasp is the centroid
of what changed, approached straight down, and the item goes to the output box the same
way dexnet_pnp.py drops it (via L2_INTER to OUTPUT2). The motion, IK, vacuum and drop code
is dexnet_pnp.py's.

The reference is taken with the arm at home (every scan is too, so the arm and hose cancel
out) and kept in <reference-dir>/ until --new-reference, or 'n' at the empty-table prompt.

Runs INSIDE the main container (run_orbbec_pick.sh starts everything it needs):
    python3 orbbec_pick.py [--confirm] [--no-vacuum] [--new-reference] [--once] ...
Each scan that finds something (and each one you are asked about) is saved to --out-dir:
scan_NNN.png (the scene with the mask and the grasp, beside the change mask) and
scan_NNN_{color,depth}.npy, so orbbec_detect.py can rerun it offline.
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rospy
from std_msgs.msg import String

import dexnet_pnp as pnp
from orbbec_detect import DEFAULT_BOUNDS, TableDetector
from orbbec_frames import (DEFAULT_REF_DIR, LOGGING, OrbbecFrames, load_reference,
                           save_reference)


def ask(prompt, choices):
    """One terminal question (the launcher's filter needs the prompt on its own line).
    Returns one of choices' values; Enter = the '' key; EOF / Ctrl-C = 'quit'."""
    while True:
        try:
            sys.stderr.flush()
            print(prompt)
            sys.stdout.flush()
            a = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            return "quit"
        if a in choices:
            return choices[a]
        print("[Loop] Unrecognised input %r." % a)


class OrbbecPick:
    def __init__(self, args):
        self.args = args
        self.cam = OrbbecFrames()
        self.ref_dir = args.reference_dir
        self.out_dir = args.out_dir
        os.makedirs(self.out_dir, exist_ok=True)
        self.offset = np.array([args.offset_x, args.offset_y, args.z_offset])
        self.bounds = {k: getattr(args, k) for k in DEFAULT_BOUNDS}
        self.scan_n = 0
        self.detector = None

        # Make sure the camera is up before the arm moves.
        rospy.loginfo("[Main] Waiting for the Orbbec…")
        self.cam.grab(1, timeout=30.0)
        if not self.cam.registered():
            rospy.logwarn("[Main] Orbbec depth is in %s, not registered to colour "
                          "(depth_registration off?): grasps will be wrong.",
                          self.cam.depth_frame)

        # Moves the arm home (reset_joints) and loads IK + the output poses.
        self.ctl = pnp.DexnetPickPlace(use_grasp_orientation=False, zero_item_depth=True)

    # ── reference ──────────────────────────────────────────────────────────────
    def go_home(self, desc):
        self.ctl._move(self.ctl.arm.reset_joints, desc=desc)
        rospy.sleep(self.args.settle)   # let the hose stop swinging before a picture

    def load_reference(self):
        ref = load_reference(self.ref_dir)
        if ref is None:
            return False
        self._make_detector(ref[0], ref[1])
        rospy.loginfo("[Reference] Using the empty-table reference from %s (%s)",
                      self.ref_dir, ref[2].get("taken", "time unknown"))
        return True

    def capture_reference(self):
        self.go_home("home for the reference")
        if ask("[Reference] Clear the table under the Orbbec (leave the arm home), then press "
               "Enter to take the empty-table reference ('q' to quit)...",
               {"": "go", "q": "quit"}) == "quit":
            return False
        rospy.sleep(self.args.settle)
        color, depth = self.cam.grab(self.args.ref_frames)
        save_reference(self.ref_dir, color, depth, frames=self.args.ref_frames,
                       by="orbbec_pick.py")
        self._make_detector(color, depth)
        rospy.loginfo("[Reference] Saved to %s (table at z = %.4f m in arm 1's frame)",
                      self.ref_dir, self.detector.table_z)
        pnp.events.emit('operator', 'reference', table_z=self.detector.table_z)
        return True

    def _make_detector(self, color, depth):
        a = self.args
        self.detector = TableDetector(
            color, depth, bounds=self.bounds, color_thresh=a.color_thresh,
            height_thresh=a.height_thresh, max_height=a.max_height, min_area=a.min_area,
            shadow_filter=not a.no_shadow_filter)

    # ── scanning ───────────────────────────────────────────────────────────────
    def scan(self, save=True):
        color, depth = self.cam.grab(self.args.frames)
        det = self.detector.detect(color, depth)
        if save or det["ok"]:
            self.scan_n += 1
            base = os.path.join(self.out_dir, "scan_%03d" % self.scan_n)
            cv2.imwrite(base + ".png", self.detector.draw(det))
            np.save(base + "_color.npy", color)
            np.save(base + "_depth.npy", depth)
            det["image"] = base + ".png"
        return det

    def grasp_from(self, det):
        """Detection -> task position for the arm, with the calibration offsets, or None."""
        raw = np.asarray(det["grasp"])
        pos = raw + self.offset
        rospy.loginfo("[Detect] item %d px, ~%.0f mm tall, centroid pixel (%.0f, %.0f)%s; "
                      "z from %s", det["area"], 1000 * det["item_height"], *det["grasp_px"],
                      " (moved onto the item)" if det.get("snapped") else "", det["z_source"])
        if np.any(self.offset != 0):
            rospy.loginfo("[Grasp] raw (%.3f, %.3f, %.3f) + offset (%+.3f, %+.3f, %+.3f)",
                          *raw, *self.offset)
        tz = self.detector.table_z
        if not (tz - 0.02 <= pos[2] <= tz + self.args.max_height):
            rospy.logwarn("[Grasp] z %.3f is outside %.3f..%.3f — refusing", pos[2], tz - 0.02,
                          tz + self.args.max_height)
            return None
        rospy.loginfo("[Grasp] pick at (%.3f, %.3f, %.3f), straight down", *pos)
        if "image" in det:
            rospy.loginfo("[Grasp] picture: %s", det["image"])
        pnp.events.emit('grasp', 'accepted', pos=pos.tolist(), raw_pos=raw.tolist(),
                        source='orbbec_centroid', area=det["area"],
                        pixel=list(det["grasp_px"]), straight_down=True, ok=True)
        return [float(v) for v in pos]

    # ── loop ───────────────────────────────────────────────────────────────────
    def run(self):
        a = self.args
        if a.new_reference or not self.load_reference():
            if not a.new_reference:
                rospy.loginfo("[Reference] No empty-table reference in %s yet.", self.ref_dir)
            if not self.capture_reference():
                return 0
        placed = attempt = 0
        waiting_logged = False
        while not rospy.is_shutdown():
            try:
                self.go_home("home before scan")
            except KeyboardInterrupt:
                raise
            except Exception as exc:  # noqa: BLE001
                rospy.logerr("[Loop] Cannot reset to home: %s — stopping. Total placed: %d",
                             exc, placed)
                pnp.events.emit('shutdown', 'robot_unusable', placed=placed)
                break

            det = self.scan(save=not (a.auto and waiting_logged))
            if not det["ok"]:
                if a.auto:
                    if not waiting_logged:
                        rospy.loginfo("[Detect] %s — waiting for an item (checking every "
                                      "%.0f s)…", det["reason"], a.poll)
                        waiting_logged = True
                    rospy.sleep(a.poll)
                    continue
                rospy.loginfo("[Detect] %s (picture: %s)", det["reason"], det.get("image"))
                choice = ask("[Loop] Put an item on the table, then press Enter to scan again "
                             "('n' = new empty-table reference, 'q' to quit)...",
                             {"": "scan", "n": "ref", "q": "quit"})
                if choice == "quit":
                    break
                if choice == "ref" and not self.capture_reference():
                    break
                continue
            waiting_logged = False

            task_pos = self.grasp_from(det)
            if task_pos is None:
                if not a.auto and ask("[Loop] Press Enter to scan again ('q' to quit)...",
                                      {"": "scan", "q": "quit"}) == "quit":
                    break
                continue
            attempt += 1
            pnp.events.emit('pick', n=attempt, placed=placed)

            if a.confirm:
                choice = self.ctl._confirm_pick()
                pnp.events.emit('operator', choice, pick=attempt, pos=task_pos)
                if choice == 'abort':
                    break
                if choice == 'regenerate':
                    continue

            try:
                self.ctl.pick_and_place(task_pos, None)
                placed += 1
                pnp.events.emit('pick', 'placed', n=attempt, placed=placed, ok=True)
                rospy.loginfo("[Loop] Placed item #%d", placed)
            except Exception as exc:  # noqa: BLE001 — log, drop the cup, keep going
                pnp.events.emit('error', 'pick_and_place', pick=attempt, msg=str(exc), ok=False)
                rospy.logerr("[Loop] Pick/place failed: %s", exc)
                pnp.call_trigger_service('/orio/pnp_cup/off')
            if a.once:
                break
        rospy.loginfo("[Main] Finished. Total items placed: %d. Pictures: %s", placed,
                      self.out_dir)
        pnp.events.emit('summary', 'run', picks=attempt, placed=placed)
        return 0


def main():
    p = argparse.ArgumentParser(description="Pick items off the table under the Orbbec by "
                                "background subtraction (no grasp model).")
    p.add_argument('--no-vacuum', action='store_true', help="Dry run: no vacuum calls.")
    p.add_argument('--check-vacuum', action='store_true',
                   help="Fail the pick if the vacuum sensor disagrees after grasp/release.")
    p.add_argument('--confirm', action='store_true',
                   help="Wait for Enter before each pick ('r' rescans, Ctrl-C aborts).")
    p.add_argument('--auto', action='store_true',
                   help="With nothing on the table, keep checking instead of asking.")
    p.add_argument('--once', action='store_true', help="Stop after one pick.")
    p.add_argument('--new-reference', action='store_true',
                   help="Take a new empty-table reference before the first scan.")
    p.add_argument('--reference-dir', default=DEFAULT_REF_DIR)
    p.add_argument('--out-dir', default=os.path.join(LOGGING, "orbbec_pick",
                                                     time.strftime("%Y%m%d_%H%M%S")))
    p.add_argument('--offset-x', type=float, default=0.0, metavar='M',
                   help="World X correction (m) added to every grasp.")
    p.add_argument('--offset-y', type=float, default=0.0, metavar='M')
    p.add_argument('--z-offset', type=float, default=0.0, metavar='M',
                   help="Added to the grasp height (negative = press the cup further down).")
    p.add_argument('--frames', type=int, default=5, help="Frames averaged per scan.")
    p.add_argument('--ref-frames', type=int, default=15, help="Frames averaged for the reference.")
    p.add_argument('--settle', type=float, default=1.0,
                   help="Seconds to wait at home before a picture.")
    p.add_argument('--poll', type=float, default=1.0, help="--auto: seconds between checks.")
    p.add_argument('--color-thresh', type=float, default=25.0,
                   help="Colour change (Lab distance) that counts as an item.")
    p.add_argument('--height-thresh', type=float, default=0.008, metavar='M',
                   help="Height above the reference table that counts as an item.")
    p.add_argument('--max-height', type=float, default=0.15, metavar='M',
                   help="Ignore anything taller than this (the arm, the hose, a hand).")
    p.add_argument('--min-area', type=int, default=200, help="Smallest item, in pixels.")
    p.add_argument('--no-shadow-filter', action='store_true')
    for k, v in DEFAULT_BOUNDS.items():
        p.add_argument('--' + k.replace('_', '-'), dest=k, type=float, default=v, metavar='M',
                       help="Pick region, arm 1's frame (r = distance from the base).")
    args, _ = p.parse_known_args(rospy.myargv(argv=sys.argv)[1:])

    rospy.init_node('orbbec_pick')
    if pnp.EventSink is not None and os.environ.get('ORIO_LOGGING', '1') != '0':
        pub = rospy.Publisher(pnp.EVENTS_TOPIC, String, queue_size=50)
        pnp.events = pnp.EventSink(lambda s: pub.publish(String(data=s)), src='orbbec_pick')
    pnp.disable_pneumatics = args.no_vacuum or os.environ.get(
        'ORIO_DISABLE_PNEUMATICS', '').strip().lower() in ('1', 'true', 'yes', 'on')
    pnp.test_vacuum = args.check_vacuum and not pnp.disable_pneumatics
    if pnp.disable_pneumatics:
        rospy.logwarn("[Main] PNEUMATICS DISABLED — vacuum is a no-op (dry run).")
    pnp.events.emit('operator', 'setup', no_vacuum=pnp.disable_pneumatics,
                    confirm=args.confirm, auto=args.auto, offset_x=args.offset_x,
                    offset_y=args.offset_y, z_offset=args.z_offset)

    try:
        return OrbbecPick(args).run()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        rospy.logwarn("[Main] Interrupt — stopping")
        return 0
    finally:
        pnp.call_trigger_service('/orio/pnp_cup/off')


if __name__ == '__main__':
    sys.exit(main() or 0)
