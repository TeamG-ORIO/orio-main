#!/usr/bin/env python3
"""The Orbbec's frames over ROS, and the empty-table reference on disk.

Shared by orbbec_pick.py (the stand-alone pick test) and full_sequence.py (dropped-item
recovery). The detection itself is in orbbec_detect.py, which has no ROS.
"""
import json
import os
import time

import cv2
import message_filters
import numpy as np
import rospy
from sensor_msgs.msg import Image

from orbbec_detect import average_frames

HERE = os.path.dirname(os.path.abspath(__file__))
LOGGING = os.path.normpath(os.path.join(HERE, "..", "..", "..", "logging"))
DEFAULT_REF_DIR = os.path.join(LOGGING, "orbbec_pick", "reference")


class OrbbecFrames:
    """Time-synced colour + registered depth from the Orbbec driver."""

    def __init__(self, color_topic="/orbbec/color/image_raw",
                 depth_topic="/orbbec/depth/image_raw"):
        self._want = 0
        self._got = []
        self.depth_frame = None
        cs = message_filters.Subscriber(color_topic, Image, queue_size=2, buff_size=2 ** 24)
        ds = message_filters.Subscriber(depth_topic, Image, queue_size=2, buff_size=2 ** 24)
        sync = message_filters.ApproximateTimeSynchronizer([cs, ds], 10, 0.05)
        sync.registerCallback(self._cb)

    def _cb(self, rgb, dep):
        if len(self._got) >= self._want:
            return
        c = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.width, -1)[:, :, :3]
        if "bgr" in rgb.encoding:
            c = c[:, :, ::-1]
        if dep.encoding == "16UC1":
            d = np.frombuffer(dep.data, np.uint16).reshape(dep.height, dep.width) / 1000.0
        else:
            d = np.frombuffer(dep.data, np.float32).reshape(dep.height, dep.width)
        self.depth_frame = dep.header.frame_id
        self._got.append((np.ascontiguousarray(c), d.astype(np.float32)))

    def grab(self, n, timeout=10.0):
        """n new frame pairs (received after this call), averaged: (colour RGB, depth m)."""
        self._got = []
        self._want = n
        deadline = time.time() + timeout
        try:
            while len(self._got) < n:
                if rospy.is_shutdown():
                    raise KeyboardInterrupt
                if time.time() > deadline:
                    raise RuntimeError("got %d/%d Orbbec frames in %.0f s — is the Orbbec "
                                       "publishing (/orbbec/color/image_raw, "
                                       "/orbbec/depth/image_raw)?" % (len(self._got), n, timeout))
                rospy.sleep(0.02)
        finally:
            self._want = 0
        got = self._got[:n]
        return average_frames([g[0] for g in got], [g[1] for g in got])

    def registered(self):
        """False when depth is not in the colour frame (then grasps would be wrong)."""
        return self.depth_frame == "orbbec_color_optical_frame"


def load_reference(ref_dir):
    """(colour, depth, meta) of the saved empty-table reference, or None."""
    c, d = (os.path.join(ref_dir, f) for f in ("color.npy", "depth.npy"))
    if not (os.path.exists(c) and os.path.exists(d)):
        return None
    meta = {}
    try:
        with open(os.path.join(ref_dir, "meta.json")) as f:
            meta = json.load(f)
    except (OSError, ValueError):
        pass
    return np.load(c), np.load(d), meta


def save_reference(ref_dir, color, depth, **meta):
    os.makedirs(ref_dir, exist_ok=True)
    np.save(os.path.join(ref_dir, "color.npy"), color)
    np.save(os.path.join(ref_dir, "depth.npy"), depth)
    cv2.imwrite(os.path.join(ref_dir, "color.png"), color[:, :, ::-1])
    meta.update(taken=time.strftime("%Y-%m-%d %H:%M:%S"),
                valid_depth=float((depth > 0).mean()))
    with open(os.path.join(ref_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=1)
