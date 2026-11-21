#!/usr/bin/env python3
"""Orbbec (third camera) pixels and depth -> points in arm 1's or arm 2's base frame.

The camera's pose comes from the hand-eye calibration (manipulation/config/orbbec_tf.yaml:
panda_link0 of arm 1 -> orbbec_color_optical_frame), its lens from
orbbec_rgb_intrinsics_640x480.yaml (the size the ROS driver streams), and arm 2's base from
orio_logging/config/cell.yaml, the same way full_sequence.py converts label points.

    from orbbec_geometry import OrbbecGeometry
    g = OrbbecGeometry()
    p = g.pixel_to_arm1(u, v, depth_m)            # (3,) in metres
    P = g.depth_to_arm1(depth_m_image)            # (N, 3) for every valid pixel
    q = g.arm1_to_arm2(p)

Depth must be the registered depth (/orbbec/depth/image_raw with depth_registration on, i.e.
in orbbec_color_optical_frame), in metres. Pixels are undistorted with the calibrated lens
model (plumb_bob): at 640x480 the distortion is ~3 px at mid-radius and ~8 px in the corners.
"""
import os

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "..", "config")
CELL_YAML = os.path.join(HERE, "..", "..", "orio_logging", "config", "cell.yaml")


class OrbbecGeometry:
    def __init__(self, tf_yaml=None, intrinsics_yaml=None, cell_yaml=CELL_YAML):
        with open(tf_yaml or os.path.join(CONFIG, "orbbec_tf.yaml")) as f:
            p = yaml.safe_load(f)["pose"]
        self.T_arm1_cam = np.eye(4)
        self.T_arm1_cam[:3, :3] = R.from_quat([p["rotation"][k] for k in "xyzw"]).as_matrix()
        self.T_arm1_cam[:3, 3] = [p["translation"][k] for k in "xyz"]
        with open(intrinsics_yaml or os.path.join(CONFIG, "orbbec_rgb_intrinsics_640x480.yaml")) as f:
            intr = yaml.safe_load(f)
        self.K = np.array(intr["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        self.dist = np.array(intr["distortion_coefficients"]["data"], dtype=np.float64)
        with open(cell_yaml) as f:
            c = yaml.safe_load(f)["arm2_in_arm1"]
        self.T_arm1_arm2 = np.eye(4)
        self.T_arm1_arm2[:3, :3] = R.from_euler("z", float(c["yaw_deg"]), degrees=True).as_matrix()
        self.T_arm1_arm2[:3, 3] = c["xyz"]

    def _distort(self, x, y):
        k1, k2, p1, p2, k3 = self.dist[:5]
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
        return (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)

    def undistort(self, u, v):
        """Pixels -> undistorted normalised coordinates (x, y), by fixed-point iteration."""
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        xd = (np.asarray(u, dtype=np.float64) - cx) / fx
        yd = (np.asarray(v, dtype=np.float64) - cy) / fy
        x, y = xd.copy(), yd.copy()
        for _ in range(20):
            xx, yy = self._distort(x, y)
            x, y = x - (xx - xd), y - (yy - yd)
        return x, y

    def pixel_to_camera(self, u, v, z):
        x, y = self.undistort(u, v)
        z = np.asarray(z, dtype=np.float64)
        return np.stack([x * z, y * z, z], axis=-1)

    def camera_to_arm1(self, p_cam):
        p = np.asarray(p_cam, dtype=np.float64)
        return p @ self.T_arm1_cam[:3, :3].T + self.T_arm1_cam[:3, 3]

    def pixel_to_arm1(self, u, v, z):
        return self.camera_to_arm1(self.pixel_to_camera(u, v, z))

    def depth_to_arm1(self, depth):
        """Every pixel with depth > 0 of a registered depth image (metres) -> (N, 3) in arm 1."""
        v, u = np.nonzero(depth > 0)
        return self.pixel_to_arm1(u, v, depth[v, u])

    def arm1_to_arm2(self, p_arm1):
        T = np.linalg.inv(self.T_arm1_arm2)
        return np.asarray(p_arm1, dtype=np.float64) @ T[:3, :3].T + T[:3, 3]

    def arm1_to_pixel(self, p_arm1):
        """Project arm-1 points into the colour image: (u, v, depth)."""
        T = np.linalg.inv(self.T_arm1_cam)
        p = np.asarray(p_arm1, dtype=np.float64) @ T[:3, :3].T + T[:3, 3]
        x, y = self._distort(p[..., 0] / p[..., 2], p[..., 1] / p[..., 2])
        return np.stack([self.K[0, 0] * x + self.K[0, 2], self.K[1, 1] * y + self.K[1, 2], p[..., 2]], axis=-1)
