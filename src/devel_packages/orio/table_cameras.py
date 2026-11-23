#!/usr/bin/env python3
"""The three cameras over the table, over ROS, for table_map.py (finding a lost item).

    Orbbec  /orbbec/color/image_raw + /orbbec/depth/image_raw (registered, 30 Hz)
    Xtion   /camera/rgb/image_raw + /camera/depth_registered/image_raw (colour ~8 Hz)
    ZED-M   /ffs/left + /ffs/depth: FFS stereo depth, computed on demand (/ffs/compute)

grab() returns {camera: (colour RGB, depth m, meta)} in table_map's format; the Xtion's and
ZED's meta carry their camera_info as "info". The empty-table pictures are saved the same
way (table_map.save_frames / load_frames), by default in logging/table_ref/reference/.

Run as a script (both arms home, the table clear) to take new empty-table pictures:

    python3 table_cameras.py [dir]
"""
import os
import sys
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from orbbec_detect import average_frames
from orbbec_frames import LOGGING, OrbbecFrames
from table_map import CAMERAS, save_frames

DEFAULT_REF_DIR = os.path.join(LOGGING, "table_ref", "reference")
XTION = ("/camera/rgb/image_raw", "/camera/depth_registered/image_raw", "/camera/rgb/camera_info")


def _info(m):
    return dict(K=list(m.K), D=list(m.D), width=m.width, height=m.height, frame=m.header.frame_id)


def _decode(m):
    if m.encoding in ("rgb8", "bgr8", "rgba8", "bgra8"):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        return np.ascontiguousarray(a[:, :, 2::-1] if m.encoding.startswith("bgr") else a[:, :, :3])
    if m.encoding == "16UC1":
        return np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000.0
    d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy()
    d[~np.isfinite(d)] = 0.0
    return d


class FfsFrames:
    """The ZED-M's left image and FFS's depth for it, one /ffs/compute at a time."""

    def __init__(self):
        self._got = {}
        self._ev = threading.Event()
        self.info = None
        rospy.Subscriber("/ffs/depth", Image, self._cb, "depth", queue_size=1, buff_size=2 ** 25)
        rospy.Subscriber("/ffs/left", Image, self._cb, "left", queue_size=1, buff_size=2 ** 25)
        rospy.Subscriber("/ffs/camera_info", CameraInfo,
                         lambda m: setattr(self, "info", _info(m)), queue_size=1)
        self._compute = rospy.ServiceProxy("/ffs/compute", Trigger)

    def _cb(self, m, key):
        self._got[key] = m
        d, l = self._got.get("depth"), self._got.get("left")
        if d is not None and l is not None and d.header.stamp == l.header.stamp:
            self._ev.set()

    def grab(self, n, timeout=30.0):
        colors, depths = [], []
        for _ in range(n):
            self._got, self._ev = {}, threading.Event()
            try:
                self._compute.wait_for_service(timeout=5.0)
                r = self._compute()
            except (rospy.ROSException, rospy.ServiceException) as exc:
                raise RuntimeError("FFS (/ffs/compute) is not answering: %s" % exc)
            if not self._ev.wait(timeout):
                raise RuntimeError("FFS gave no depth in %.0f s (%s)" % (timeout, r.message))
            colors.append(_decode(self._got["left"]))
            depths.append(_decode(self._got["depth"]))
        return average_frames(colors, depths)


class TableCameras:
    """grab() from every camera at once. Cameras that fail at the start are left out."""

    def __init__(self, names=CAMERAS, log=print):
        self.log = log
        self.src = {}
        self.info = {}
        for n in names:
            try:
                if n == "orbbec":
                    self.src[n] = OrbbecFrames()
                elif n == "xtion":
                    self.src[n] = OrbbecFrames(XTION[0], XTION[1])
                    self.info[n] = _info(rospy.wait_for_message(XTION[2], CameraInfo, timeout=10))
                elif n == "zed":
                    self.src[n] = FfsFrames()
            except Exception as exc:  # noqa: BLE001
                self.log("[TableCameras] %s left out: %s" % (n, exc))

    def grab(self, frames, ffs_frames=1, timeout=20.0):
        """({camera: (colour, depth, meta)}, {camera: error}) from every camera, in parallel."""
        out, err = {}, {}

        def one(n):
            try:
                if n == "zed":
                    c, d = self.src[n].grab(ffs_frames, timeout=max(timeout, 30.0))
                    info = self.src[n].info
                else:
                    c, d = self.src[n].grab(frames, timeout=timeout)
                    info = self.info.get(n)
                meta = dict(frames=ffs_frames if n == "zed" else frames,
                            taken=time.strftime("%Y-%m-%d %H:%M:%S"))
                if info:
                    meta["info"] = info
                out[n] = (c, d, meta)
            except Exception as exc:  # noqa: BLE001 — the other cameras still count
                err[n] = str(exc)

        threads = [threading.Thread(target=one, args=(n,), daemon=True) for n in self.src]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        if "zed" in out and "info" not in out["zed"][2]:
            err["zed"] = "no /ffs/camera_info"
            del out["zed"]
        return out, err


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_REF_DIR
    rospy.init_node("table_reference", anonymous=True)
    cams = TableCameras()
    frames, err = cams.grab(15, ffs_frames=3)
    for n, e in err.items():
        print("%s: %s" % (n, e))
    if not frames:
        return 1
    save_frames(d, frames, by="table_cameras.py")
    print("saved %s to %s" % (", ".join(frames), d))
    return 0 if not err else 1


if __name__ == "__main__":
    sys.exit(main())
