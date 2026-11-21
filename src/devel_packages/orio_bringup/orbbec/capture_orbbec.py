#!/usr/bin/env python3
"""Grab one time-synced colour + registered-depth frame from the Orbbec (third camera).

Writes, like capture_xtion.py: color.png, preview.png (colour and colourised depth side by
side), color.npy (RGB uint8, 640x480), depth.npy (float32 metres, registered to the colour
image, 0 = no reading) and K.npy (the colour camera matrix, our own calibration). Also
T_arm1_cam.npy: the colour optical frame in arm 1's panda_link0 (from orbbec_tf.yaml), so
a pixel (u, v) with depth z maps to arm 1 as T @ [z (u - cx) / fx, z (v - cy) / fy, z, 1].

Run by snap_orbbec.sh inside the perception container (it has rospy):
    python3 capture_orbbec.py <outdir> [orbbec_tf.yaml]
"""
import os
import sys

import cv2
import message_filters
import numpy as np
import rosgraph
import rospy
import yaml
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo, Image

if len(sys.argv) < 2:
    sys.exit(__doc__)
OUT = sys.argv[1]
TF_YAML = sys.argv[2] if len(sys.argv) > 2 else None
os.makedirs(OUT, exist_ok=True)
if not rosgraph.is_master_online():
    sys.exit("no ROS master at %s - start the stack first (or use snap_orbbec.sh)" % rosgraph.get_master_uri())
rospy.init_node("capture_orbbec", anonymous=True)
got = {}


def cb(rgb, dep):
    if got:
        return
    c = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.width, -1)
    if "bgr" in rgb.encoding:
        c = c[:, :, ::-1]
    d = np.frombuffer(dep.data, np.uint16 if dep.encoding == "16UC1" else np.float32)
    d = d.reshape(dep.height, dep.width).astype(np.float32)
    if dep.encoding == "16UC1":
        d /= 1000.0
    got.update(c=np.ascontiguousarray(c), d=d, frame=dep.header.frame_id)


rs = message_filters.Subscriber("/orbbec/color/image_raw", Image)
ds = message_filters.Subscriber("/orbbec/depth/image_raw", Image)
message_filters.ApproximateTimeSynchronizer([rs, ds], 10, 0.05).registerCallback(cb)
try:
    info = rospy.wait_for_message("/orbbec/color/camera_info", CameraInfo, timeout=30)
except rospy.ROSException:
    sys.exit("no /orbbec/color/camera_info within 30 s - is the Orbbec running?")
t0 = rospy.Time.now()
while not got and (rospy.Time.now() - t0).to_sec() < 30:
    rospy.sleep(0.1)
if not got:
    sys.exit("failed to sync colour and depth")
if got["frame"] != "orbbec_color_optical_frame":
    print(f"WARNING: depth is in {got['frame']}, not registered to colour (depth_registration off?)")

K = np.array(info.K, dtype=np.float64).reshape(3, 3)
cv2.imwrite(os.path.join(OUT, "color.png"), got["c"][:, :, ::-1])
np.save(os.path.join(OUT, "color.npy"), got["c"])
np.save(os.path.join(OUT, "depth.npy"), got["d"])
np.save(os.path.join(OUT, "K.npy"), K)
if TF_YAML and os.path.exists(TF_YAML):
    p = yaml.safe_load(open(TF_YAML))["pose"]
    T = np.eye(4)
    T[:3, :3] = R.from_quat([p["rotation"][k] for k in "xyzw"]).as_matrix()
    T[:3, 3] = [p["translation"][k] for k in "xyz"]
    np.save(os.path.join(OUT, "T_arm1_cam.npy"), T)

d = got["d"]
valid = d > 0
vis = np.zeros_like(got["c"])
if valid.any():
    lo, hi = np.percentile(d[valid], [2, 98])
    norm = np.clip((d - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)
    vis = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    vis[~valid] = 0
cv2.imwrite(os.path.join(OUT, "preview.png"), np.hstack([got["c"][:, :, ::-1], vis]))
print(f"valid depth {valid.mean():.0%}, median {np.median(d[valid]) if valid.any() else 0:.3f} m, "
      f"fx {K[0, 0]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}")
