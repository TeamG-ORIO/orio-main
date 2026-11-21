#!/usr/bin/env python3
"""Put the Orbbec (third camera) into the TF tree: a static panda_link0 -> orbbec_link.

The hand-eye result (manipulation/config/orbbec_tf.yaml, written by static_cam_calib.py) is
panda_link0 -> orbbec_color_optical_frame. The driver already publishes its own
orbbec_link -> ... -> orbbec_color_optical_frame chain, and a frame can have only one parent,
so this looks up the driver's optical -> link transform and publishes the link under
panda_link0 instead. Started by orbbec_only.launch (publish_arm1_tf:=true).

Params: ~yaml (default ../config/orbbec_tf.yaml), ~parent (panda_link0), ~camera (orbbec).
"""
import os

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation as R

HERE = os.path.dirname(os.path.abspath(__file__))


def pose_yaml_to_T(path):
    with open(path) as f:
        p = yaml.safe_load(f)["pose"]
    q, t = p["rotation"], p["translation"]
    T = np.eye(4)
    T[:3, :3] = R.from_quat([q["x"], q["y"], q["z"], q["w"]]).as_matrix()
    T[:3, 3] = [t["x"], t["y"], t["z"]]
    return T


def tf_to_T(tr):
    q, t = tr.transform.rotation, tr.transform.translation
    T = np.eye(4)
    T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def main():
    rospy.init_node("orbbec_tf_publisher")
    path = rospy.get_param("~yaml", os.path.join(HERE, "..", "config", "orbbec_tf.yaml"))
    parent = rospy.get_param("~parent", "panda_link0")
    cam = rospy.get_param("~camera", "orbbec")
    link, optical = f"{cam}_link", f"{cam}_color_optical_frame"

    T_base_opt = pose_yaml_to_T(path)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)
    rospy.loginfo(f"[orbbec_tf] waiting for the driver's {optical} -> {link}…")
    T_opt_link = None
    while not rospy.is_shutdown() and T_opt_link is None:
        try:
            T_opt_link = tf_to_T(buf.lookup_transform(optical, link, rospy.Time(0), rospy.Duration(5.0)))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            rospy.logwarn_throttle(30, f"[orbbec_tf] still no {optical} -> {link}: is the Orbbec driver up?")
    if T_opt_link is None:
        return
    T = T_base_opt @ T_opt_link

    msg = TransformStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id, msg.child_frame_id = parent, link
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = T[:3, 3]
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = R.from_matrix(T[:3, :3]).as_quat()
    tf2_ros.StaticTransformBroadcaster().sendTransform(msg)
    rospy.loginfo(f"[orbbec_tf] published {parent} -> {link} from {os.path.basename(path)} "
                  f"(xyz {np.round(T[:3, 3], 4).tolist()})")
    rospy.spin()


if __name__ == "__main__":
    main()
