#!/usr/bin/env python3
"""Calibrate a fixed camera against arm 1, using a ChArUco board mounted on the arm.

    board       write the printable board (PDF at exact scale, plus a PNG preview)
    intrinsics  hold the board in front of the camera; collects views and solves the lens
    handeye     board on arm 1, arm in guide mode; collects views and solves arm 1 base -> camera
    solve       re-run the hand-eye solve on a saved session (e.g. after dropping samples)
    verify      live overlay: where the robot says the board is vs where the camera sees it

Run inside orio_docker_container (has frankapy, OpenCV 5 and the X display); the wrapper
`calibrate_cam.sh` at the repo root does that for you.

Frames. Results are written in the same convention as the other camera yamls in
manipulation/config: `pose` = the camera's colour *optical* frame in arm 1's panda_link0
(x right, y down, z out of the lens). Derived transforms to arm 2, the Xtion and the ZED go
through orio_logging/config/cell.yaml, realsense_tf.yaml and zed_to_label_tf.yaml.

Method. Every capture stores the board corners (pixels) and arm 1's flange pose. The solve
starts from a closed-form AX=XB solve (Park-Martin; plus OpenCV's solvers where available, best
one kept) and then refines camera-in-base and board-on-flange together by minimising the
reprojection error of every corner in every image (robust loss), which is more accurate than
the closed form alone. Outlier captures are dropped, and a bootstrap gives the uncertainty.
"""
import argparse
import datetime
import glob
import json
import os
import shutil
import sys
import time
from collections import deque

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                                   # .../manipulation
CONFIG = os.path.join(PKG, "config")
DEVEL = os.path.dirname(PKG)                                  # .../devel_packages
ROOT = os.path.dirname(os.path.dirname(DEVEL))                # repo root (or /home/ros_ws)
CELL_YAML = os.path.join(DEVEL, "orio_logging", "config", "cell.yaml")
XTION_YAML = os.path.join(CONFIG, "realsense_tf.yaml")        # arm 1 -> Xtion rgb optical
ZED_YAML = os.path.join(CONFIG, "zed_to_label_tf.yaml")       # arm 2 -> ZED left optical

# The printed board. Square size is the one thing printing can change: measure it.
# 150 x 150 mm, sized to fit on arm 1's tool.
BOARD_COLS, BOARD_ROWS = 5, 5
BOARD_SQUARE_MM = 30.0
BOARD_MARKER_MM = 22.0
BOARD_DICT = "DICT_4X4_50"
BOARD_NAME = "orio-charuco-5x5-30mm-4x4"

WIN = "static_cam_calib"


# ── small transform helpers ────────────────────────────────────────────────────

def mat(rot, t):
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3] = np.ravel(t)
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def to_vec(T):
    return np.concatenate([R.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


def from_vec(v):
    return mat(R.from_rotvec(v[:3]).as_matrix(), v[3:6])


def rot_angle_deg(Ra, Rb):
    return np.degrees(np.linalg.norm(R.from_matrix(Ra.T @ Rb).as_rotvec()))


def pose_yaml_to_T(path):
    with open(path) as f:
        p = yaml.safe_load(f)["pose"]
    q = p["rotation"]
    t = p["translation"]
    return mat(R.from_quat([q["x"], q["y"], q["z"], q["w"]]).as_matrix(), [t["x"], t["y"], t["z"]])


def T_to_dict(T):
    q = R.from_matrix(T[:3, :3]).as_quat()
    rpy = R.from_matrix(T[:3, :3]).as_euler("xyz", degrees=True)
    return {
        "translation": {"x": float(T[0, 3]), "y": float(T[1, 3]), "z": float(T[2, 3])},
        "rotation": {"x": float(q[0]), "y": float(q[1]), "z": float(q[2]), "w": float(q[3])},
        "rpy_deg_xyz": [round(float(a), 3) for a in rpy],
        "matrix": [[float(v) for v in row] for row in T],
    }


def arm2_in_arm1():
    with open(CELL_YAML) as f:
        c = yaml.safe_load(f)["arm2_in_arm1"]
    return mat(R.from_euler("z", float(c["yaw_deg"]), degrees=True).as_matrix(), c["xyz"])


# ── board ──────────────────────────────────────────────────────────────────────

class Board:
    """shape: measured corner positions in units of one square (from the lens step), or None
    for the ideal flat grid. A bent print is handled as long as it bends the same way throughout."""

    def __init__(self, square_mm=BOARD_SQUARE_MM, shape=None):
        self.square = square_mm / 1000.0
        self.marker = self.square * BOARD_MARKER_MM / BOARD_SQUARE_MM
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, BOARD_DICT))
        self.board = cv2.aruco.CharucoBoard((BOARD_COLS, BOARD_ROWS), self.square, self.marker,
                                            self.dictionary)
        cp = cv2.aruco.CharucoParameters()
        cp.tryRefineMarkers = True
        dp = cv2.aruco.DetectorParameters()
        dp.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE   # charuco corners get cornerSubPix
        self.detector = cv2.aruco.CharucoDetector(self.board, cp, dp)
        self.obj = np.asarray(self.board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
        self.obj_flat = self.obj.copy()
        self.n = len(self.obj)
        self.shape = None
        if shape is not None:
            self.shape = np.asarray(shape, dtype=np.float64).reshape(self.n, 3)
            self.obj = self.shape * self.square
        w, h = (BOARD_COLS * self.square, BOARD_ROWS * self.square)
        self.outline = np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0]], dtype=np.float64)
        self.center = np.array([w / 2, h / 2, 0.0])

    def detect(self, gray):
        """-> (ids (M,), uv (M,2)) of the chessboard corners found, or None."""
        cc, ci, _, _ = self.detector.detectBoard(gray)
        if ci is None or len(ci) < 4:
            return None
        return ci.ravel().astype(int), cc.reshape(-1, 2).astype(np.float64)


def _write_gray_pdf(path, gray, dpi):
    """One-page US-letter PDF with `gray` (uint8 HxW) placed at exactly `dpi`, lossless.
    (PIL 9's PDF writer garbles large bilevel images, so this writes the PDF directly.)"""
    import zlib
    h, w = gray.shape
    wpt, hpt = w / dpi * 72, h / dpi * 72
    data = zlib.compress(np.ascontiguousarray(gray).tobytes(), 9)
    content = f"q {wpt:.4f} 0 0 {hpt:.4f} {(612 - wpt) / 2:.4f} {(792 - hpt) / 2:.4f} cm /Im0 Do Q".encode()
    objs = [b"<< /Type /Catalog /Pages 2 0 R >>",
            b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
            b"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] "
            b"/Resources << /XObject << /Im0 4 0 R >> >> /Contents 5 0 R >>",
            (f"<< /Type /XObject /Subtype /Image /Width {w} /Height {h} /ColorSpace /DeviceGray "
             f"/BitsPerComponent 8 /Interpolate false /Filter /FlateDecode /Length {len(data)} >>\nstream\n"
             ).encode() + data + b"\nendstream",
            f"<< /Length {len(content)} >>\nstream\n".encode() + content + b"\nendstream"]
    out = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offs = []
    for i, o in enumerate(objs, 1):
        offs.append(len(out))
        out += f"{i} 0 obj\n".encode() + o + b"\nendobj\n"
    xref = len(out)
    out += f"xref\n0 {len(objs) + 1}\n0000000000 65535 f \n".encode()
    out += b"".join(f"{o:010d} 00000 n \n".encode() for o in offs)
    out += f"trailer\n<< /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode()
    with open(path, "wb") as f:
        f.write(out)


def write_board(out_dir):
    """Printable US-letter PDF at exact scale (508 dpi = 20 px/mm) and a PNG preview."""
    from PIL import Image, ImageDraw, ImageFont
    os.makedirs(out_dir, exist_ok=True)
    pxmm = 20
    b = Board()
    bw, bh = BOARD_COLS * int(BOARD_SQUARE_MM * pxmm), BOARD_ROWS * int(BOARD_SQUARE_MM * pxmm)
    img = b.board.generateImage((bw, bh), marginSize=0, borderBits=1)
    page_w, page_h = int(215.9 * pxmm), int(279.4 * pxmm)
    page = Image.new("L", (page_w, page_h), 255)
    x0, y0 = (page_w - bw) // 2, (page_h - bh) // 2
    page.paste(Image.fromarray(img), (x0, y0))
    d = ImageDraw.Draw(page)
    fdir = "/usr/share/fonts/truetype/dejavu/"
    try:
        f_big = ImageFont.truetype(fdir + "DejaVuSans-Bold.ttf", int(3.6 * pxmm))
        f_small = ImageFont.truetype(fdir + "DejaVuSans.ttf", int(2.6 * pxmm))
    except OSError:
        f_big = f_small = ImageFont.load_default()
    d.text((x0, y0 - int(16 * pxmm)),
           f"ChArUco {BOARD_COLS}x{BOARD_ROWS}  {BOARD_DICT}  square {BOARD_SQUARE_MM:g} mm  "
           f"marker {BOARD_MARKER_MM:g} mm", font=f_big, fill=0)
    d.text((x0, y0 - int(10 * pxmm)),
           "Print at 100% / Actual size (not 'fit to page'). Glue flat to stiff board. "
           "Measure one square and pass it as --square.", font=f_small, fill=0)
    # 100 mm scale bar with 1 mm ticks under the board
    yb = y0 + bh + int(5 * pxmm)
    d.line([(x0, yb), (x0 + 100 * pxmm, yb)], fill=0, width=4)
    for mm in range(101):
        ln = 3.0 if mm % 10 == 0 else (2.0 if mm % 5 == 0 else 1.2)
        d.line([(x0 + mm * pxmm, yb), (x0 + mm * pxmm, yb - int(ln * pxmm))], fill=0, width=3)
    d.text((x0 + 100 * pxmm + int(2 * pxmm), yb - int(3 * pxmm)), "100 mm", font=f_small, fill=0)
    d.text((x0, yb + int(3 * pxmm)), f"{BOARD_NAME}  (board {bw // pxmm} x {bh // pxmm} mm)", font=f_small, fill=0)
    page = page.point(lambda v: 255 if v > 127 else 0)
    pdf = os.path.join(out_dir, f"{BOARD_NAME}_letter.pdf")
    _write_gray_pdf(pdf, np.asarray(page, dtype=np.uint8), pxmm * 25.4)
    Image.fromarray(img).save(os.path.join(out_dir, f"{BOARD_NAME}.png"))
    print(f"wrote {pdf}\n  board area {bw / pxmm:.0f} x {bh / pxmm:.0f} mm on US letter, "
          f"{b.n} inner corners, markers {BOARD_DICT} ids 0-{len(b.board.getIds()) - 1}")
    return pdf


# ── image sources ──────────────────────────────────────────────────────────────

# V4L2 control ids and ioctls (linux/videodev2.h); OpenCV has no handle for power-line frequency
CID_AUTO_EXPOSURE, CID_POWER_LINE, CID_GAMMA, CID_BACKLIGHT = 0x009A0901, 0x00980918, 0x00980910, 0x0098091C
VIDIOC_G_CTRL, VIDIOC_S_CTRL = 0xC008561B, 0xC008561C


class V4L2Source:
    """UVC colour stream.

    Exposure on the Orbbec colour camera: auto, or "fixed" (V4L2 manual mode). It ignores the
    exposure-time value (checked on 2026-11-20: every value gives the same image), and fixed
    mode only applies when the stream is opened by a new process (switching inside a running
    one keeps the auto level), so it is a launch option. Fixed stops white packaging from
    blowing out. Brighten with gamma, which the camera does
    apply live. Settings stay in the camera after exit (until replug), so later steps keep them.
    """

    def __init__(self, dev, width, height, exposure="keep", gamma=None, mains_hz=60):
        self.dev, self.req = dev, (width, height)
        # Controls go in BEFORE the stream starts: switching to fixed exposure mid-stream only
        # freezes whatever auto exposure was active, so it changes nothing.
        try:
            self.fd = os.open(dev, os.O_RDWR)
        except OSError as e:
            print(f"[cam] no control access ({e}): exposure keys disabled")
            self.fd = None
        if mains_hz in (50, 60):
            self._ctrl(CID_POWER_LINE, 1 if mains_hz == 50 else 2)   # stops light flicker banding
        if exposure in ("auto", "fixed"):
            self._ctrl(CID_AUTO_EXPOSURE, 1 if exposure == "fixed" else 3)
            if exposure == "fixed":
                self._ctrl(CID_BACKLIGHT, 0)
        if gamma:
            self.set_gamma(gamma)
        self.cap = None
        self._open()
        print(f"[cam] {self.exposure_label()}")

    def _open(self):
        if self.cap is not None:
            self.cap.release()
        self.cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            sys.exit(f"cannot open {self.dev}. Is something else using it (ffplay, a camera driver)? "
                     f"Check with: fuser -v {self.dev}")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.req[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.req[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        ok, f = self.cap.read()
        if not ok:
            sys.exit(f"{self.dev} opened but returned no frame")
        self.size = (f.shape[1], f.shape[0])
        if self.size != self.req:
            print(f"[cam] asked for {self.req[0]}x{self.req[1]}, camera gives {self.size[0]}x{self.size[1]}")

    def _ctrl(self, cid, value=None):
        if self.fd is None:
            return None
        import fcntl
        import struct
        buf = bytearray(struct.pack("Ii", cid, 0 if value is None else int(value)))
        try:
            fcntl.ioctl(self.fd, VIDIOC_G_CTRL if value is None else VIDIOC_S_CTRL, buf)
        except OSError as e:
            print(f"[cam] control {cid:#x}: {e}")
            return None
        return struct.unpack("Ii", buf)[1]

    def set_gamma(self, g):
        self._ctrl(CID_GAMMA, int(np.clip(g, 72, 500)))

    def step_brightness(self, factor):
        g = self._ctrl(CID_GAMMA) or 100
        new = int(round(g * factor))
        self.set_gamma(new if new != g else g + (1 if factor > 1 else -1))

    def exposure_label(self):
        mode = self._ctrl(CID_AUTO_EXPOSURE)
        if mode is None:
            return "exposure ?"
        return f"exposure {'fixed' if mode == 1 else 'auto'}  gamma {self._ctrl(CID_GAMMA)}"

    def read(self):
        ok, f = self.cap.read()
        return f if ok else None

    def read_fresh(self):
        """A frame exposed after this call (drains the driver's queue first)."""
        for _ in range(3):
            self.cap.grab()
        ok, f = self.cap.read()
        return f if ok else None

    def close(self):
        self.cap.release()
        if self.fd is not None:
            os.close(self.fd)


class TopicSource:
    """sensor_msgs/Image (bgr8/rgb8/mono8) or CompressedImage (topic ending in /compressed)."""

    def __init__(self, topic):
        import rospy
        from sensor_msgs.msg import CompressedImage, Image
        self.rospy = rospy
        if not rospy.core.is_initialized():
            rospy.init_node("static_cam_calib", anonymous=True, disable_signals=True)
        self.frame, self.stamp = None, 0.0
        cls = CompressedImage if topic.endswith("/compressed") else Image
        rospy.Subscriber(topic, cls, self._cb, queue_size=1, buff_size=2 ** 26)
        t0 = time.time()
        while self.frame is None and time.time() - t0 < 10:
            time.sleep(0.05)
        if self.frame is None:
            sys.exit(f"no image on {topic} within 10 s")
        self.size = (self.frame.shape[1], self.frame.shape[0])

    def _cb(self, m):
        if hasattr(m, "format"):
            f = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            a = np.frombuffer(m.data, np.uint8)
            if m.encoding in ("bgr8", "rgb8"):
                f = a.reshape(m.height, m.step // 3, 3)[:, :m.width]
                if m.encoding == "rgb8":
                    f = f[:, :, ::-1]
            elif m.encoding == "mono8":
                f = cv2.cvtColor(a.reshape(m.height, m.step)[:, :m.width], cv2.COLOR_GRAY2BGR)
            else:
                return
        self.frame, self.stamp = np.ascontiguousarray(f), time.time()

    def read(self):
        return self.frame

    def read_fresh(self):
        t = time.time()
        while self.stamp <= t + 0.05 and time.time() - t < 2:
            time.sleep(0.01)
        return self.frame

    def close(self):
        pass


def open_source(args):
    if args.topic:
        return TopicSource(args.topic)
    w, h = (int(v) for v in args.size.lower().split("x"))
    return V4L2Source(args.device, w, h, args.exposure, args.gamma, args.mains)


# ── intrinsics files ───────────────────────────────────────────────────────────

def save_intrinsics(path, K, dist, size, name, rms, n_views):
    data = {
        "image_width": int(size[0]), "image_height": int(size[1]), "camera_name": name,
        "camera_matrix": {"rows": 3, "cols": 3, "data": [float(v) for v in K.ravel()]},
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {"rows": 1, "cols": 5, "data": [float(v) for v in np.ravel(dist)[:5]]},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": [float(v) for v in np.eye(3).ravel()]},
        "projection_matrix": {"rows": 3, "cols": 4,
                              "data": [float(v) for v in np.hstack([K, np.zeros((3, 1))]).ravel()]},
    }
    with open(path, "w") as f:
        f.write(f"# {name} colour intrinsics, static_cam_calib.py intrinsics, "
                f"{datetime.datetime.now():%Y-%m-%d %H:%M}\n"
                f"# {n_views} views, reprojection RMS {rms:.3f} px. ROS camera_info format.\n")
        yaml.safe_dump(data, f, sort_keys=False)


def load_intrinsics(path, frame_size=None):
    with open(path) as f:
        d = yaml.safe_load(f)
    K = np.array(d["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    dist = np.array(d["distortion_coefficients"]["data"], dtype=np.float64)
    size = (d["image_width"], d["image_height"])
    if frame_size and tuple(frame_size) != tuple(size):
        sx, sy = frame_size[0] / size[0], frame_size[1] / size[1]
        if abs(sx - sy) > 1e-3:
            sys.exit(f"intrinsics are for {size[0]}x{size[1]} but the camera gives "
                     f"{frame_size[0]}x{frame_size[1]} (different aspect). Use --size "
                     f"{size[0]}x{size[1]} or redo intrinsics.")
        print(f"[cam] scaling intrinsics {size} -> {tuple(frame_size)}")
        K = scale_K(K, sx, sy)
    return K, dist


def scale_K(K, sx, sy):
    """K for the same view resampled by (sx, sy), with pixel centres at +0.5. Checked on the
    Orbbec: its 640x480 mode is the 2048x1536 view scaled by 1/3.2 (scale 1.0009, 0.5 px)."""
    K = np.array(K, dtype=np.float64)
    K[0, 0] *= sx
    K[1, 1] *= sy
    K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    return K


def run_export_intrinsics(args):
    """Write the lens calibration at another capture size (same aspect), e.g. the 640x480
    the Orbbec ROS driver streams, for its color_info_uri."""
    src = args.intrinsics or default_intrinsics_path(args.name)
    with open(src) as f:
        d = yaml.safe_load(f)
    w, h = (int(v) for v in args.size.lower().split("x"))
    K, dist = load_intrinsics(src, (w, h))
    out = args.out or os.path.join(CONFIG, f"{args.name}_rgb_intrinsics_{w}x{h}.yaml")
    save_intrinsics(out, K, dist, (w, h), args.camera_name or args.name, float("nan"), 0)
    with open(out) as f:
        body = f.read().split("\n", 2)[2]
    with open(out, "w") as f:
        f.write(f"# {args.name} colour intrinsics at {w}x{h}, rescaled from {os.path.basename(src)} "
                f"({d['image_width']}x{d['image_height']}) by static_cam_calib.py export-intrinsics.\n"
                "# ROS camera_info format.\n" + body)
    print(f"wrote {out}\n  fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} cx {K[0, 2]:.2f} cy {K[1, 2]:.2f}")


def default_intrinsics_path(name):
    return os.path.join(CONFIG, f"{name}_rgb_intrinsics.yaml")


BOARD_SHAPE_YAML = os.path.join(CONFIG, "charuco_board_shape.yaml")


def load_board_shape(flat=False):
    """The board's measured shape from the last lens step, unless --flat-board."""
    if flat or not os.path.exists(BOARD_SHAPE_YAML):
        return None
    with open(BOARD_SHAPE_YAML) as f:
        d = yaml.safe_load(f)
    if d.get("board") != BOARD_NAME:
        return None
    print(f"[board] using the measured board shape from {os.path.basename(BOARD_SHAPE_YAML)} "
          f"({d['out_of_plane_mm']:.1f} mm out of flat, measured {d['date']})")
    return np.array(d["shape_in_squares"], dtype=np.float64)


# ── geometry on detections ─────────────────────────────────────────────────────

def board_pose(board, ids, uv, K, dist):
    """Board pose in the camera (T_cam_board) from one detection, or None."""
    if len(ids) < 6:
        return None
    obj = board.obj[ids]
    # IPPE needs exactly planar points, and a measured (slightly bent) board is not, so start
    # from the ideal flat grid and refine on the real shape.
    flat = board.obj_flat[ids]
    try:
        ok, rvec, tvec = cv2.solvePnP(flat, uv, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return None
        ok, rvec, tvec = cv2.solvePnP(obj, uv, K, dist, rvec, tvec, useExtrinsicGuess=True,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
    except cv2.error:
        return None
    return mat(cv2.Rodrigues(rvec)[0], tvec) if ok else None


def project(K, dist, T_cam_pts, pts):
    rvec = cv2.Rodrigues(T_cam_pts[:3, :3])[0]
    uv, _ = cv2.projectPoints(pts, rvec, T_cam_pts[:3, 3], K, dist)
    return uv.reshape(-1, 2)


# ── hand-eye solver (pure numpy/scipy; also used offline by `solve`) ───────────

def _park_martin(T_be, T_cb, pairs):
    """Closed-form AX=XB (Park & Martin 1994) for eye-to-hand.

    T_be_i Y = X T_cb_i for every capture (Y = board on flange, X = camera in base), so for a
    pair (i, j): A X = X B with A = T_be_j T_be_i^-1 and B = T_cb_j T_cb_i^-1.
    Rotation: log(R_A) = R_X log(R_B), solved by Kabsch; translation: (R_A - I) t_X = R_X t_B - t_A.
    """
    al, be, AB = [], [], []
    for i, j in pairs:
        A = T_be[j] @ inv(T_be[i])
        B = T_cb[j] @ inv(T_cb[i])
        a, b = R.from_matrix(A[:3, :3]).as_rotvec(), R.from_matrix(B[:3, :3]).as_rotvec()
        if np.linalg.norm(a) < np.radians(2) or np.linalg.norm(b) < np.radians(2):
            continue                                    # tiny rotations carry no information
        al.append(a)
        be.append(b)
        AB.append((A, B))
    if len(al) < 2:
        return None
    H = np.array(be).T @ np.array(al)
    U, _, Vt = np.linalg.svd(H)
    Rx = Vt.T @ np.diag([1, 1, np.linalg.det(Vt.T @ U.T)]) @ U.T
    C = np.vstack([A[:3, :3] - np.eye(3) for A, _ in AB])
    d = np.concatenate([Rx @ B[:3, 3] - A[:3, 3] for A, B in AB])
    tx = np.linalg.lstsq(C, d, rcond=None)[0]
    return mat(Rx, tx)


def _closed_form_inits(T_be, T_cb):
    """Candidate T_base_cam starts. Park-Martin on all pairs and on consecutive pairs, plus
    OpenCV's solvers when this OpenCV build has calibrateHandEye (5.0's Python build does not)."""
    n = len(T_be)
    out = {}
    for name, pairs in (("PARK_ALL_PAIRS", [(i, j) for i in range(n) for j in range(i + 1, n)]),
                        ("PARK_CONSECUTIVE", [(i, i + 1) for i in range(n - 1)])):
        X = _park_martin(T_be, T_cb, pairs)
        if X is not None and np.all(np.isfinite(X)):
            out[name] = X
    if hasattr(cv2, "calibrateHandEye"):
        T_eb = [inv(T) for T in T_be]                   # eye-to-hand: feed base->gripper
        for name in ("TSAI", "PARK", "HORAUD", "ANDREFF", "DANIILIDIS"):
            try:
                Rx, tx = cv2.calibrateHandEye([T[:3, :3] for T in T_eb], [T[:3, 3] for T in T_eb],
                                              [T[:3, :3] for T in T_cb], [T[:3, 3] for T in T_cb],
                                              method=getattr(cv2, "CALIB_HAND_EYE_" + name))
                X = mat(Rx, tx)
                if np.all(np.isfinite(X)):
                    out["OPENCV_" + name] = X
            except cv2.error:
                pass
    return out


def _board_on_flange(X, T_be, T_cb):
    """Average T_ee_board implied by X over all samples."""
    Ys = [inv(Tb) @ X @ Tc for Tb, Tc in zip(T_be, T_cb)]
    Rm = R.from_matrix(np.array([Y[:3, :3] for Y in Ys])).mean().as_matrix()
    return mat(Rm, np.median([Y[:3, 3] for Y in Ys], axis=0))


def _residuals(p, T_be, obs, obj, K, dist, fit_scale):
    X, Y = from_vec(p[:6]), from_vec(p[6:12])
    s = p[12] if fit_scale else 1.0
    Xi = inv(X)
    res = []
    for Tb, (ids, uv) in zip(T_be, obs):
        res.append((project(K, dist, Xi @ Tb @ Y, obj[ids] * s) - uv).ravel())
    return np.concatenate(res)


def _refine(X, Y, T_be, obs, obj, K, dist, fit_scale=False, scale0=1.0, robust=True):
    p0 = np.concatenate([to_vec(X), to_vec(Y)] + ([[scale0]] if fit_scale else []))
    r = least_squares(_residuals, p0, args=(T_be, obs, obj, K, dist, fit_scale),
                      loss="soft_l1" if robust else "linear", f_scale=1.0, x_scale="jac",
                      method="trf", max_nfev=200)
    return from_vec(r.x[:6]), from_vec(r.x[6:12]), (r.x[12] if fit_scale else 1.0)


def _per_sample_rms(X, Y, T_be, obs, obj, K, dist, scale=1.0):
    out = []
    for Tb, (ids, uv) in zip(T_be, obs):
        e = project(K, dist, inv(X) @ Tb @ Y, obj[ids] * scale) - uv
        out.append(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))))
    return np.array(out)


def _per_sample_mm(X, Y, T_be, T_cb, obj):
    """3D gap (mm) between the board corners via the robot chain and via that image's PnP."""
    out = []
    for Tb, Tc in zip(T_be, T_cb):
        a = (Tb @ Y @ np.c_[obj, np.ones(len(obj))].T)[:3]
        b = (X @ Tc @ np.c_[obj, np.ones(len(obj))].T)[:3]
        out.append(float(np.mean(np.linalg.norm(a - b, axis=0)) * 1000))
    return np.array(out)


def rotation_spread(T_be):
    """Principal spreads (deg) of the flange orientations, and the weakest axis in the tool frame."""
    Rs = R.from_matrix(np.array([T[:3, :3] for T in T_be]))
    Rm = Rs.mean()
    v = (Rs * Rm.inv()).as_rotvec()                      # base-frame deviations
    if len(v) < 3:
        return np.zeros(3), None
    _, s, Vt = np.linalg.svd(v - v.mean(0), full_matrices=False)
    spreads = np.degrees(s / np.sqrt(len(v)))
    weak_base = Vt[-1]
    weak_tool = Rm.as_matrix().T @ weak_base
    names = ["tool X (tilt)", "tool Y (tilt)", "tool Z (twist about the tool axis)"]
    return spreads, names[int(np.argmax(np.abs(weak_tool)))]


def solve(samples, board, K, dist, bootstrap=100, drop_outliers=True, quiet=False):
    """samples: list of dicts with T_base_ee (4x4), ids, uv. Returns a result dict."""
    T_be_all = [np.asarray(s["T_base_ee"], dtype=np.float64) for s in samples]
    obs_all = [(np.asarray(s["ids"], dtype=int), np.asarray(s["uv"], dtype=np.float64)) for s in samples]
    T_cb_all = [board_pose(board, ids, uv, K, dist) for ids, uv in obs_all]
    keep = [i for i, T in enumerate(T_cb_all) if T is not None]
    if len(keep) < 4:
        raise ValueError(f"need at least 4 usable captures, have {len(keep)}")
    obj = board.obj

    def run(idx):
        T_be = [T_be_all[i] for i in idx]
        T_cb = [T_cb_all[i] for i in idx]
        obs = [obs_all[i] for i in idx]
        best = None
        inits = _closed_form_inits(T_be, T_cb)
        for name, X0 in inits.items():
            Y0 = _board_on_flange(X0, T_be, T_cb)
            rms = float(np.sqrt(np.mean(_per_sample_rms(X0, Y0, T_be, obs, obj, K, dist) ** 2)))
            if best is None or rms < best[0]:
                best = (rms, name, X0, Y0)
        if best is None:
            raise ValueError("all closed-form solvers failed (too little rotation between captures?)")
        X, Y, _ = _refine(best[2], best[3], T_be, obs, obj, K, dist)
        return X, Y, best[1], best[0], {k: v for k, v in inits.items()}

    used = list(keep)
    X, Y, init_name, init_rms, inits = run(used)
    dropped = []
    if drop_outliers and len(used) >= 8:
        rms = _per_sample_rms(X, Y, [T_be_all[i] for i in used], [obs_all[i] for i in used], obj, K, dist)
        thr = max(3.0 * float(np.median(rms)), 1.5)
        bad = [used[j] for j in np.where(rms > thr)[0]]
        if bad and len(used) - len(bad) >= 6:
            dropped = bad
            used = [i for i in used if i not in bad]
            X, Y, init_name, init_rms, inits = run(used)

    T_be = [T_be_all[i] for i in used]
    T_cb = [T_cb_all[i] for i in used]
    obs = [obs_all[i] for i in used]
    rms = _per_sample_rms(X, Y, T_be, obs, obj, K, dist)
    mm = _per_sample_mm(X, Y, T_be, T_cb, obj)

    # board scale check: robot motion is metric, so the printed square size is observable
    _, _, scale = _refine(X, Y, T_be, obs, obj, K, dist, fit_scale=True)

    # closed-form spread: how far the closed-form starts are from the refined answer (a quick conditioning check)
    cf_spread_mm = float(max(np.linalg.norm(Xc[:3, 3] - X[:3, 3]) for Xc in inits.values()) * 1000)

    boot_t, boot_r = [], []
    rng = np.random.default_rng(0)
    for _ in range(bootstrap if len(used) >= 6 else 0):
        idx = rng.integers(0, len(used), len(used))
        if len(set(idx)) < 4:
            continue
        Xb, _, _ = _refine(X, Y, [T_be[i] for i in idx], [obs[i] for i in idx], obj, K, dist)
        boot_t.append(Xb[:3, 3])
        boot_r.append(rot_angle_deg(X[:3, :3], Xb[:3, :3]))
    spreads, weak = rotation_spread(T_be)
    res = {
        "T_base_cam": X, "T_ee_board": Y,
        "n_samples": len(samples), "used": used, "dropped": dropped,
        "init_method": init_name, "init_rms_px": init_rms,
        "rms_px": float(np.sqrt(np.mean(rms ** 2))), "per_sample_rms_px": rms.tolist(),
        "median_3d_gap_mm": float(np.median(mm)), "per_sample_3d_gap_mm": mm.tolist(),
        "closed_form_spread_mm": cf_spread_mm,
        "board_scale_fit": float(scale),
        "boot_std_mm": (np.std(boot_t, axis=0) * 1000).tolist() if boot_t else None,
        "boot_rot_deg_95": float(np.percentile(boot_r, 95)) if boot_r else None,
        "rotation_spread_deg": spreads.tolist(), "weakest_rotation": weak,
    }
    if not quiet:
        print_result(res, board)
    return res


def quality_verdict(res):
    issues = []
    if res["rms_px"] > 2.5:      # a real Franka's own pose error is ~1-2 mm, i.e. ~1-3 px at 1 m
        issues.append(f"reprojection RMS {res['rms_px']:.2f} px (want < 2.5 on a real arm): blur, "
                      "creeping during captures, or the board slipped")
    if min(res["rotation_spread_deg"]) < 8:
        issues.append(f"little rotation about {res['weakest_rotation']} "
                      f"({min(res['rotation_spread_deg']):.0f} deg spread, want > 12)")
    if res["boot_std_mm"] and max(res["boot_std_mm"]) > 2.0:
        issues.append(f"translation uncertainty up to {max(res['boot_std_mm']):.1f} mm (want < 1.5): add more varied captures")
    if abs(res["board_scale_fit"] - 1) > 0.01:
        issues.append(f"board looks {100 * (res['board_scale_fit'] - 1):+.1f}% off its stated square size: "
                      f"re-measure and pass --square")
    if len(res["used"]) < 12:
        issues.append(f"only {len(res['used'])} captures (want 15-25)")
    return issues


def print_result(res, board):
    X = res["T_base_cam"]
    q = R.from_matrix(X[:3, :3]).as_quat()
    print("\n── hand-eye result " + "─" * 50)
    print(f"captures: {len(res['used'])} used of {res['n_samples']}"
          + (f", dropped {res['dropped']}" if res["dropped"] else ""))
    print(f"start: {res['init_method']} ({res['init_rms_px']:.2f} px) -> refined {res['rms_px']:.3f} px RMS")
    print(f"3D gap robot chain vs camera (median per capture): {res['median_3d_gap_mm']:.2f} mm")
    if res["boot_std_mm"]:
        s = res["boot_std_mm"]
        print(f"uncertainty (bootstrap 1 sigma): x {s[0]:.2f}  y {s[1]:.2f}  z {s[2]:.2f} mm, "
              f"rotation 95% < {res['boot_rot_deg_95']:.3f} deg")
    sp = res["rotation_spread_deg"]
    print(f"rotation spread: {sp[0]:.0f} / {sp[1]:.0f} / {sp[2]:.0f} deg")
    print(f"board scale fit: {res['board_scale_fit']:.4f} "
          f"(square ~ {board.square * res['board_scale_fit'] * 1000:.2f} mm)")
    print(f"camera optical frame in panda_link0: xyz [{X[0, 3]:.4f}, {X[1, 3]:.4f}, {X[2, 3]:.4f}] m, "
          f"quat xyzw [{q[0]:.5f}, {q[1]:.5f}, {q[2]:.5f}, {q[3]:.5f}]")
    issues = quality_verdict(res)
    print("verdict: " + ("GOOD" if not issues else "CHECK:\n  - " + "\n  - ".join(issues)))


def derived_transforms(X):
    """The new camera relative to arm 2, the Xtion and the ZED (via the existing yamls)."""
    out = {}
    try:
        A2 = arm2_in_arm1()
        out["arm2_base__cam"] = inv(A2) @ X
    except Exception as e:                                       # noqa: BLE001
        print(f"[derived] arm 2: {e}")
        A2 = None
    try:
        out["cam__xtion_rgb_optical"] = inv(X) @ pose_yaml_to_T(XTION_YAML)
    except Exception as e:                                       # noqa: BLE001
        print(f"[derived] Xtion: {e}")
    try:
        if A2 is not None:
            out["cam__zed_left_optical"] = inv(X) @ A2 @ pose_yaml_to_T(ZED_YAML)
    except Exception as e:                                       # noqa: BLE001
        print(f"[derived] ZED: {e}")
    return out


def write_outputs(res, session, name, square_mm, intr_path, write_config=True, board_shape=None):
    X, Y = res["T_base_cam"], res["T_ee_board"]
    der = derived_transforms(X)
    out = {
        "camera": name, "date": f"{datetime.datetime.now():%Y-%m-%d %H:%M}",
        "session": os.path.relpath(session, ROOT), "intrinsics": os.path.relpath(intr_path, ROOT),
        "board": {"name": BOARD_NAME, "square_mm": square_mm,
                  "shape": None if board_shape is None else np.asarray(board_shape).tolist()},
        "parent": "panda_link0 (arm 1)", "child": f"{name}_color_optical_frame",
        "T_base_cam": T_to_dict(X), "T_ee_board": T_to_dict(Y),
        "quality": {k: res[k] for k in ("rms_px", "median_3d_gap_mm", "boot_std_mm", "boot_rot_deg_95",
                                         "rotation_spread_deg", "board_scale_fit", "closed_form_spread_mm",
                                         "init_method")},
        "used": res["used"], "dropped": res["dropped"],
        "verdict": quality_verdict(res) or "good",
        "derived": {k: T_to_dict(v) for k, v in der.items()},
    }
    with open(os.path.join(session, "result.yaml"), "w") as f:
        yaml.safe_dump(out, f, sort_keys=False)
    print("\n── other frames (through cell.yaml / realsense_tf.yaml / zed_to_label_tf.yaml) " + "─" * 5)
    for k, T in der.items():
        print(f"{k:28s} xyz [{T[0, 3]:+.4f}, {T[1, 3]:+.4f}, {T[2, 3]:+.4f}] m  "
              f"rpy {np.round(R.from_matrix(T[:3, :3]).as_euler('xyz', degrees=True), 2).tolist()} deg")
    print(f"\nsession result: {os.path.join(session, 'result.yaml')}")
    if write_config:
        cfg = os.path.join(CONFIG, f"{name}_tf.yaml")
        if os.path.exists(cfg):
            bak = cfg + f".bak-{datetime.datetime.now():%Y%m%d_%H%M%S}"
            shutil.copy(cfg, bak)
            print(f"backed up the previous {os.path.basename(cfg)} to {os.path.basename(bak)}")
        q = R.from_matrix(X[:3, :3]).as_quat()
        bs = res["boot_std_mm"] or [float("nan")] * 3
        with open(cfg, "w") as f:
            f.write(f"# panda_link0 (arm 1) -> {name} colour optical frame. static_cam_calib.py handeye, "
                    f"{out['date']}\n# {len(res['used'])} captures, {res['rms_px']:.2f} px RMS, "
                    f"1 sigma {bs[0]:.1f}/{bs[1]:.1f}/{bs[2]:.1f} mm. Session: {out['session']}\n")
            yaml.safe_dump({"pose": {
                "rotation": {"w": float(q[3]), "x": float(q[0]), "y": float(q[1]), "z": float(q[2])},
                "translation": {"x": float(X[0, 3]), "y": float(X[1, 3]), "z": float(X[2, 3])}}},
                f, sort_keys=False)
        print(f"wrote {cfg}")


# ── drawing ────────────────────────────────────────────────────────────────────

class View:
    def __init__(self, size, src=None, max_w=1400):
        self.s = min(1.0, max_w / size[0])
        self.src = src
        # GUI_NORMAL: no Qt toolbar (its tooltips render blank in the container)
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(WIN, int(size[0] * self.s), int(size[1] * self.s))

    def small(self, frame):
        if self.s == 1.0:
            return frame.copy()
        return cv2.resize(frame, None, fx=self.s, fy=self.s, interpolation=cv2.INTER_AREA)

    def pts(self, uv):
        return [(int(round(u * self.s)), int(round(v * self.s))) for u, v in uv]

    def text(self, img, lines, color=(255, 255, 255), y0=10):
        if hasattr(self.src, "exposure_label"):
            clipped = float(np.mean(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) >= 250)) * 100
            lines = list(lines) + [(f"{self.src.exposure_label()}  overexposed {clipped:.1f}%"
                                    "   [ darker   ] brighter",
                                    YELLOW if clipped > 2 else GREY)]
        font, scale, lh = cv2.FONT_HERSHEY_DUPLEX, 0.6, 26
        wmax = max(cv2.getTextSize(ln, font, scale, 1)[0][0] for ln, _ in lines)
        x1, y1 = min(img.shape[1], wmax + 24), min(img.shape[0], y0 + lh * len(lines) + 8)
        band = img[0:y1, 0:x1]
        band[:] = (band * 0.3).astype(np.uint8)                 # dark translucent backing
        for i, (ln, c) in enumerate(lines):
            cv2.putText(img, ln, (12, y0 + 18 + lh * i), font, scale, c or color, 1, cv2.LINE_AA)

    def show(self, img):
        cv2.imshow(WIN, img)
        k = cv2.waitKey(1) & 0xFF
        if hasattr(self.src, "step_brightness") and k in (ord("["), ord("]")):
            self.src.step_brightness(0.87 if k == ord("[") else 1.15)
            print(f"[cam] {self.src.exposure_label()}")
            return 255
        return k


GREEN, RED, YELLOW, CYAN, GREY = (80, 220, 80), (60, 60, 255), (0, 220, 255), (255, 220, 0), (150, 150, 150)


def draw_detection(view, img, ids, uv, color=GREEN):
    for p in view.pts(uv):
        cv2.circle(img, p, 3, color, -1, cv2.LINE_AA)


def corner_motion(prev, cur):
    if prev is None or cur is None:
        return 1e9
    common, ia, ib = np.intersect1d(prev[0], cur[0], return_indices=True)
    if len(common) < 4:
        return 1e9
    return float(np.max(np.linalg.norm(prev[1][ia] - cur[1][ib], axis=1)))


# ── intrinsics mode ────────────────────────────────────────────────────────────

def intrinsics_from_session(args):
    """Recompute the lens calibration from the view_*.jpg images an earlier run saved."""
    sess = args.from_session if os.path.isabs(args.from_session) else os.path.join(ROOT, args.from_session)
    board = Board(args.square)
    samples, size = [], None
    for path in sorted(glob.glob(os.path.join(sess, "view_*.jpg"))):
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        size = (img.shape[1], img.shape[0])
        d = board.detect(img)
        if d is None or len(d[0]) < 6:
            print(f"{os.path.basename(path)}: board not found, skipped")
            continue
        samples.append({"ids": d[0].tolist(), "uv": d[1].tolist()})
    print(f"{len(samples)} usable views in {sess}")
    if len(samples) < 12:
        sys.exit("need at least 12 views")
    calibrate_intrinsics(samples, board, size, args.out or default_intrinsics_path(args.name), args.name, sess)


def run_intrinsics(args):
    if getattr(args, "from_session", None):
        return intrinsics_from_session(args)
    board = Board(args.square)
    src = open_source(args)
    w, h = src.size
    view = View(src.size, src)
    Kg = np.array([[0.8 * w, 0, w / 2], [0, 0.8 * w, h / 2], [0, 0, 1]])   # rough, only for novelty
    out_path = args.out or default_intrinsics_path(args.name)
    sess = os.path.join(ROOT, "logging", "calib", args.name, f"intrinsics_{datetime.datetime.now():%Y%m%d_%H%M%S}")
    os.makedirs(sess, exist_ok=True)
    samples, feats = [], []
    prev, still, last_cap = None, 0, 0.0
    auto, result = True, None
    garm = getattr(args, "guide_arm", 0)
    arm = Arm(garm, True, 3600) if garm else None   # board mounted on an arm
    min_corners = max(8, board.n // 2)
    motion_thr = max(1.0, 0.0006 * w)
    print(__doc__.split("\n\n")[0])
    print("Hold the board in front of the camera and pause briefly in each new position.\n"
          "Cover the whole image incl. corners/edges, near and far, tilted ~20-40 deg each way.\n"
          "keys: SPACE capture  a auto on/off  u undo  c calibrate  q quit (calibrates if >= 12 views)")
    try:
        while True:
            frame = src.read()
            if frame is None:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            det = board.detect(gray)
            img = view.small(frame)
            for s in samples:
                for p in view.pts(s["uv"]):
                    cv2.circle(img, p, 2, GREY, -1)
            status, col = "no board", RED
            novel, f = False, None
            if det is not None:
                ids, uv = det
                draw_detection(view, img, ids, uv, GREEN if len(ids) >= min_corners else YELLOW)
                mv = corner_motion(prev, det)
                still = still + 1 if mv < motion_thr else 0
                T = board_pose(board, ids, uv, Kg, np.zeros(5))
                if T is not None:
                    c = uv.mean(0) / [w, h]
                    nrm = T[:3, 2]
                    ls = np.log(cv2.contourArea(cv2.convexHull(uv.astype(np.float32))) / (w * h) + 1e-9)
                    f = (c, nrm, ls)
                    dmin = min([max(np.linalg.norm(c - g[0]) / 0.10,
                                    np.degrees(np.arccos(np.clip(nrm @ g[1], -1, 1))) / 12.0,
                                    abs(ls - g[2]) / 0.25) for g in feats] or [9.0])
                    novel = dmin > 1.0
                status, col = (f"{len(ids)} corners  " + ("still" if still >= 3 else "moving")
                               + ("  new view" if novel else "  (similar to a captured view)")), \
                    (GREEN if novel and still >= 3 else YELLOW)
                if (auto and novel and still >= 3 and len(ids) >= min_corners
                        and time.time() - last_cap > 0.8 and T is not None):
                    samples.append({"ids": ids.tolist(), "uv": uv.tolist()})
                    feats.append(f)
                    cv2.imwrite(os.path.join(sess, f"view_{len(samples):03d}.jpg"), frame)
                    last_cap = time.time()
                    print(f"captured view {len(samples)} ({len(ids)} corners)")
            else:
                still = 0
            prev = det
            cov = coverage(samples, w, h)
            lines = [(f"INTRINSICS  views {len(samples)} (aim 25-40)  coverage {cov:.0%}  "
                      f"auto {'ON' if auto else 'off'}", None),
                     (status, col)]
            if result:
                lines.append((f"last calibration: {result:.3f} px RMS -> saved", CYAN))
            lines.append(("SPACE capture  a auto  u undo  c calibrate  q quit", GREY))
            view.text(img, lines)
            k = view.show(img)
            if k == ord(" ") and det is not None and len(det[0]) >= 6:
                samples.append({"ids": det[0].tolist(), "uv": det[1].tolist()})
                feats.append(f if f is not None else (np.full(2, -9.0), np.array([0, 0, 1.0]), 0.0))
                cv2.imwrite(os.path.join(sess, f"view_{len(samples):03d}.jpg"), frame)
                print(f"captured view {len(samples)} (manual)")
            elif k == ord("a"):
                auto = not auto
            elif k == ord("u") and samples:
                samples.pop()
                feats.pop()
                print(f"removed last view, {len(samples)} left")
            elif k == ord("c") and len(samples) >= 12:
                result = calibrate_intrinsics(samples, board, (w, h), out_path, args.name, sess)
            elif k in (ord("q"), 27):
                if len(samples) >= 12 and result is None:
                    calibrate_intrinsics(samples, board, (w, h), out_path, args.name, sess)
                break
    finally:
        with open(os.path.join(sess, "views.json"), "w") as f:
            json.dump({"size": [w, h], "square_mm": args.square, "views": samples}, f)
        if arm is not None:
            arm.close()
        src.close()
        cv2.destroyAllWindows()


def coverage(samples, w, h, gx=8, gy=6):
    grid = np.zeros((gy, gx), bool)
    for s in samples:
        for u, v in s["uv"]:
            grid[min(gy - 1, int(v / h * gy)), min(gx - 1, int(u / w * gx))] = True
    return grid.mean()


def cal_with(board, ss, size, K0=None):
    """calibrateCamera of views `ss` against `board`. A measured (non-flat) board needs a
    starting K, K0. Returns rms, K, dist, rvecs, tvecs."""
    objp = [board.obj[np.asarray(s["ids"])].astype(np.float32) for s in ss]
    imgp = [np.asarray(s["uv"], np.float32) for s in ss]
    if K0 is None:
        return cv2.calibrateCamera(objp, imgp, size, None, None)
    return cv2.calibrateCamera(objp, imgp, size, K0.copy(), np.zeros(5), flags=cv2.CALIB_USE_INTRINSIC_GUESS)


def calibrate_intrinsics(samples, board, size, out_path, name, sess):
    K0 = None

    def cal(ss):
        objp = [board.obj[np.asarray(s["ids"])].astype(np.float32) for s in ss]
        imgp = [np.asarray(s["uv"], np.float32) for s in ss]
        rms, K, dist, rv, tv = cal_with(board, ss, size, K0)
        per = []
        for o, i, r_, t_ in zip(objp, imgp, rv, tv):
            p, _ = cv2.projectPoints(o, r_, t_, K, dist)
            per.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i) ** 2, axis=1)))))
        return rms, K, dist, np.array(per)

    rms_flat, _, _, _ = cal(samples)
    full = [s for s in samples if len(s["ids"]) == board.n]
    if len(full) >= 8 and board.shape is None:
        op = [board.obj.astype(np.float32) for _ in full]
        ip = [np.asarray(s["uv"], np.float32)[np.argsort(s["ids"])] for s in full]
        out = cv2.calibrateCameraRO(op, ip, size, BOARD_COLS - 2, None, None)
        if isinstance(out[5], np.ndarray):
            shape = out[5].reshape(-1, 3).astype(np.float64) / board.square
            dev = float(np.ptp(shape[:, 2]) * board.square * 1000)
            trial = Board(board.square * 1000, shape)
            rms_shape = cal_with(trial, samples, size, out[1])[0]
            print(f"board shape: flat-board fit {rms_flat:.3f} px, measured-shape fit {rms_shape:.3f} px, "
                  f"board is {dev:.1f} mm out of flat")
            if rms_shape < 0.8 * rms_flat:
                board, K0 = trial, out[1]
                with open(BOARD_SHAPE_YAML, "w") as f:
                    f.write("# Measured shape of the printed ChArUco board (static_cam_calib.py intrinsics).\n"
                            "# Corner positions in units of one square. Delete this file after flattening or\n"
                            "# reprinting the board, or pass --flat-board.\n")
                    yaml.safe_dump({"board": BOARD_NAME, "date": f"{datetime.datetime.now():%Y-%m-%d %H:%M}",
                                    "session": os.path.relpath(sess, ROOT), "out_of_plane_mm": round(dev, 2),
                                    "shape_in_squares": [[round(float(v), 6) for v in r] for r in shape]},
                                   f, sort_keys=False)
                print(f"  using the measured shape; saved {BOARD_SHAPE_YAML}")
    rms, K, dist, per = cal(samples)
    thr = max(3 * np.median(per), 1.0)
    bad = np.where(per > thr)[0]
    if len(bad) and len(samples) - len(bad) >= 10:
        print(f"dropping {len(bad)} views with high error: {[int(i) + 1 for i in bad]}")
        samples = [s for i, s in enumerate(samples) if i not in set(bad)]
        rms, K, dist, per = cal(samples)
    save_intrinsics(out_path, K, dist, size, name, rms, len(samples))
    if os.path.abspath(os.path.dirname(out_path)) != os.path.abspath(sess):
        shutil.copy(out_path, os.path.join(sess, os.path.basename(out_path)))
    fov = np.degrees(2 * np.arctan(np.array(size) / (2 * np.array([K[0, 0], K[1, 1]]))))
    print(f"\nintrinsics: {len(samples)} views, RMS {rms:.3f} px (good < 0.5)\n"
          f"  fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}  FOV {fov[0]:.1f} x {fov[1]:.1f} deg\n"
          f"  dist {np.round(np.ravel(dist), 4).tolist()}\n  wrote {out_path}")
    return rms


# ── robot ──────────────────────────────────────────────────────────────────────

class Arm:
    def __init__(self, robot_num, guide, guide_s):
        sys.path.append(os.path.join(os.path.dirname(DEVEL), "git_packages", "frankapy"))
        from frankapy import FrankaArm
        self.fa = FrankaArm(robot_num=robot_num, with_gripper=False, old_gripper=False)
        self.guiding = False
        if guide:
            print(f"[arm] starting guide mode on arm {robot_num}: the arm is now free to move by hand")
            self.fa.run_guide_mode(guide_s, block=False)
            self.guiding = True

    def T(self):
        p = self.fa.get_pose()
        return mat(p.rotation, p.translation)

    def joints(self):
        return [float(v) for v in self.fa.get_joints()]

    def close(self):
        if self.guiding:
            try:
                self.fa.stop_skill()
                print("[arm] guide mode stopped, arm holds position")
            except Exception as e:                               # noqa: BLE001
                print(f"[arm] stop_skill failed: {e}")


# franka-interface stops any skill (guide mode included) past these joint limits; they are a
# little tighter than Franka's own (termination_handler.h). Warn shortly before them.
JOINT_MIN = np.array([-2.88, -1.75, -2.88, -3.06, -2.88, -0.0025, -2.88])
JOINT_MAX = np.array([2.88, 1.75, 2.88, -0.06, 2.88, 3.74, 2.88])


class StillDetector:
    """'Still' for capture purposes. In guide mode the arm creeps a little (hoses, residual
    load error), so this allows ~4 mm/s: the image and the pose are read within ~0.1 s of
    each other, which keeps the pairing error well under a millimetre."""

    def __init__(self, window_s=0.5, t_mm=2.0, r_deg=0.5):
        self.h = deque()
        self.window_s, self.t, self.r = window_s, t_mm / 1000, r_deg

    def push(self, T):
        now = time.time()
        self.h.append((now, T))
        while self.h and now - self.h[0][0] > self.window_s * 1.5:
            self.h.popleft()

    def speed(self):
        """(mm/s, deg/s) over the window: largest drift from the newest pose."""
        if len(self.h) < 2:
            return 0.0, 0.0
        T0, dt = self.h[-1][1], max(self.h[-1][0] - self.h[0][0], 1e-3)
        dmax = max(np.linalg.norm(T[:3, 3] - T0[:3, 3]) for _, T in self.h)
        rmax = max(rot_angle_deg(T[:3, :3], T0[:3, :3]) for _, T in self.h)
        return dmax * 1000 / dt, rmax / dt

    def still(self):
        if len(self.h) < 3 or self.h[-1][0] - self.h[0][0] < self.window_s:
            return False
        T0 = self.h[-1][1]
        return all(np.linalg.norm(T[:3, 3] - T0[:3, 3]) < self.t and rot_angle_deg(T[:3, :3], T0[:3, :3]) < self.r
                   for _, T in self.h)


# ── hand-eye mode ──────────────────────────────────────────────────────────────

def run_handeye(args):
    board = Board(args.square, load_board_shape(args.flat_board))
    src = open_source(args)
    w, h = src.size
    intr = args.intrinsics or default_intrinsics_path(args.name)
    if not os.path.exists(intr):
        sys.exit(f"no intrinsics at {intr}. Run the intrinsics step first.")
    K, dist = load_intrinsics(intr, src.size)
    if args.session and not os.path.isabs(args.session):
        args.session = os.path.join(ROOT, args.session)          # relative to the repo root
    sess = args.session or os.path.join(ROOT, "logging", "calib", args.name,
                                        f"handeye_{datetime.datetime.now():%Y%m%d_%H%M%S}")
    os.makedirs(sess, exist_ok=True)
    samples = load_session(sess) if os.path.exists(os.path.join(sess, "samples.json")) else []
    if samples:
        print(f"continuing session {sess} with {len(samples)} captures")
    arm = Arm(args.robot, not args.no_guide, args.guide_s)
    stillr = StillDetector()
    view = View(src.size, src)
    prev, bstill, last_cap, auto, quick = None, 0, 0.0, True, None
    # A stale robot state (e.g. the stop button pressed) repeats the same pose bit for bit,
    # while the board visibly moves. Captures are blocked until the pose updates again.
    last_T, ref_cb, frozen = None, None, False
    motion_thr = max(1.5, 0.0008 * w)
    print("Move arm 1 by hand so the board faces the camera, let go, and hold still: the tool\n"
          "captures automatically when the arm and the board are still and the pose is new.\n"
          "Vary orientation a lot (tilt 20-40 deg both ways, twist about the tool axis), not just position.\n"
          "keys: SPACE capture  a auto on/off  u undo  s solve+save  q quit (solves+saves)")

    def save():
        with open(os.path.join(sess, "samples.json"), "w") as f:
            json.dump({"camera": args.name, "size": [w, h], "square_mm": args.square, "intrinsics": intr,
                       "robot": args.robot,
                       "board_shape": None if board.shape is None else board.shape.tolist(),
                       "samples": samples}, f, indent=1)

    def capture(manual):
        nonlocal last_cap, quick
        T1 = arm.T()
        fr = src.read_fresh()
        if fr is None:
            fr = src.read()
        if fr is None:
            print("capture skipped: no frame from the camera")
            return
        d = board.detect(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY))
        T2 = arm.T()
        if d is None or len(d[0]) < 6:
            print("capture skipped: board not found in the fresh frame")
            return
        if np.linalg.norm(T1[:3, 3] - T2[:3, 3]) > 0.002 or rot_angle_deg(T1[:3, :3], T2[:3, :3]) > 0.5:
            print("capture skipped: arm moved during the grab")
            return
        n = len(samples) + 1
        cv2.imwrite(os.path.join(sess, f"cap_{n:03d}.jpg"), fr)
        samples.append({"T_base_ee": T2.tolist(), "joints": arm.joints(), "ids": d[0].tolist(),
                        "uv": d[1].tolist(), "image": f"cap_{n:03d}.jpg", "manual": manual})
        save()
        last_cap = time.time()
        print(f"captured {n} ({len(d[0])} corners)")
        if len(samples) >= 5:
            try:
                quick = solve(samples, board, K, dist, bootstrap=0, drop_outliers=False, quiet=True)
            except Exception as e:                               # noqa: BLE001
                quick = None
                print(f"(quick solve: {e})")

    try:
        while True:
            frame = src.read()
            if frame is None:
                continue
            T = arm.T()
            stillr.push(T)
            det = board.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            img = view.small(frame)
            rstill = stillr.still()
            dmin = min([max(rot_angle_deg(T[:3, :3], np.asarray(s["T_base_ee"])[:3, :3]) / args.min_rot,
                            np.linalg.norm(T[:3, 3] - np.asarray(s["T_base_ee"])[:3, 3]) / args.min_trans)
                        for s in samples] or [9.0])
            novel = dmin > 1.0
            status, col = "no board", RED
            if det is not None:
                ids, uv = det
                bstill = bstill + 1 if corner_motion(prev, det) < motion_thr else 0
                ok_n = len(ids) >= args.min_corners
                draw_detection(view, img, ids, uv, GREEN if ok_n else YELLOW)
                Tcb = board_pose(board, ids, uv, K, dist)
                if last_T is None or not np.array_equal(T, last_T):
                    last_T, ref_cb, frozen = T, Tcb, False
                elif Tcb is not None and ref_cb is None:
                    ref_cb = Tcb
                elif Tcb is not None and (np.linalg.norm(Tcb[:3, 3] - ref_cb[:3, 3]) > 0.03
                                          or rot_angle_deg(Tcb[:3, :3], ref_cb[:3, :3]) > 5):
                    if not frozen:
                        print("robot pose is not updating while the board moves: captures blocked")
                    frozen = True
                if Tcb is not None:
                    small_K = K.copy()
                    small_K[:2] *= view.s
                    cv2.drawFrameAxes(img, small_K, dist, cv2.Rodrigues(Tcb[:3, :3])[0], Tcb[:3, 3], 0.06, 2)
                    if quick:      # where the current solution says the board should be
                        pred = project(K, dist, inv(quick["T_base_cam"]) @ T @ quick["T_ee_board"], board.obj)
                        for p in view.pts(pred):
                            cv2.circle(img, p, 6, CYAN, 1, cv2.LINE_AA)
                why = []
                if not ok_n:
                    why.append(f"only {len(ids)} corners (need {args.min_corners})")
                if not rstill:
                    why.append("arm moving %.1f mm/s" % stillr.speed()[0])
                elif bstill < 3:
                    why.append("board moving in the image")
                if not novel:
                    why.append("too close to an earlier capture: tilt/twist more")
                if not auto:
                    why.append("auto is off (a)")
                if Tcb is None:
                    why.append("board pose not solved (show more of the board)")
                status = (f"{len(ids)} corners  " + ("capturing..." if not why else "waiting: " + ", ".join(why)))
                col = GREEN if not why else YELLOW
                if frozen:
                    status, col = "ROBOT POSE NOT UPDATING (stop pressed?): release it, captures blocked", RED
                if (auto and not frozen and novel and rstill and bstill >= 3 and ok_n and Tcb is not None
                        and time.time() - last_cap > 1.0):
                    capture(False)
            else:
                bstill = 0
            prev = det
            lines = [(f"HAND-EYE arm {args.robot}  captures {len(samples)} (aim 15-25)  auto {'ON' if auto else 'off'}",
                      None), (status, col)]
            try:
                q = np.asarray(arm.joints())
                margin = np.minimum(q - JOINT_MIN, JOINT_MAX - q)
                j = int(np.argmin(margin))
                if margin[j] < 0.10:          # ~6 deg before franka-interface stops the arm
                    lines.append((f"JOINT {j + 1} IS {np.degrees(margin[j]):.0f} deg FROM ITS LIMIT: move back "
                                  "(the arm stops at the limit)", RED))
            except Exception:                                    # noqa: BLE001
                pass
            if len(samples) >= 3:
                sp, weak = rotation_spread([np.asarray(s["T_base_ee"]) for s in samples])
                lines.append((f"rotation spread {sp[0]:.0f}/{sp[1]:.0f}/{sp[2]:.0f} deg (want all > 12)"
                              + (f"  -> rotate more about {weak}" if sp[2] < 12 else ""),
                              GREEN if sp[2] >= 12 else YELLOW))
            if quick:
                worst = int(np.argmax(quick["per_sample_rms_px"]))
                lines.append((f"solution: {quick['rms_px']:.2f} px RMS, 3D gap {quick['median_3d_gap_mm']:.1f} mm, "
                              f"worst capture {worst + 1} ({quick['per_sample_rms_px'][worst]:.2f} px)",
                              GREEN if quick["rms_px"] < 0.8 else YELLOW))
                lines.append(("cyan rings = where the solution predicts the corners", CYAN))
            lines.append(("SPACE capture  a auto  u undo  s solve+save  q quit", GREY))
            view.text(img, lines)
            k = view.show(img)
            if k == ord(" ") and det is not None and not frozen:
                capture(True)
            elif k == ord("a"):
                auto = not auto
            elif k == ord("u") and samples:
                samples.pop()
                save()
                print(f"removed last capture, {len(samples)} left")
                quick = None
            elif k == ord("s") and len(samples) >= 6:
                finish(samples, board, K, dist, sess, args, intr)
            elif k in (ord("q"), 27):
                break
    finally:
        arm.close()
        src.close()
        cv2.destroyAllWindows()
        save()
    if len(samples) >= 6:
        finish(samples, board, K, dist, sess, args, intr)
    print(f"\nsession saved in {sess}\nre-solve any time:  calibrate_cam.sh solve --session {os.path.relpath(sess, ROOT)}")


def finish(samples, board, K, dist, sess, args, intr):
    res = solve(samples, board, K, dist, bootstrap=args.bootstrap)
    write_outputs(res, sess, args.name, board.square * 1000, intr, write_config=not args.no_write,
                  board_shape=board.shape)
    return res


def load_session(sess):
    with open(os.path.join(sess, "samples.json")) as f:
        return json.load(f)["samples"]


def run_solve(args):
    sess = args.session if os.path.isabs(args.session) else os.path.join(ROOT, args.session)
    with open(os.path.join(sess, "samples.json")) as f:
        d = json.load(f)
    square = args.square if args.square_given else d.get("square_mm", BOARD_SQUARE_MM)
    board = Board(square, None if args.flat_board else d.get("board_shape"))
    intr = args.intrinsics or d["intrinsics"]
    if not os.path.exists(intr):
        intr = default_intrinsics_path(d.get("camera", args.name))
    K, dist = load_intrinsics(intr, tuple(d["size"]))
    samples = d["samples"]
    if args.drop:
        drop = {int(v) - 1 for v in args.drop.split(",")}
        samples = [s for i, s in enumerate(samples) if i not in drop]
        print(f"dropping captures {sorted(v + 1 for v in drop)}")
    res = solve(samples, board, K, dist, bootstrap=args.bootstrap)
    write_outputs(res, sess, d.get("camera", args.name), square, intr, write_config=not args.no_write,
                  board_shape=board.shape)


# ── verify mode ────────────────────────────────────────────────────────────────

def run_verify(args):
    sess = args.session if os.path.isabs(args.session) else os.path.join(ROOT, args.session)
    with open(os.path.join(sess, "result.yaml")) as f:
        r = yaml.safe_load(f)
    X = np.array(r["T_base_cam"]["matrix"])
    Y = np.array(r["T_ee_board"]["matrix"])
    board = Board(r["board"]["square_mm"], r["board"].get("shape"))
    src = open_source(args)
    w, h = src.size
    intr = os.path.join(ROOT, r["intrinsics"])
    K, dist = load_intrinsics(intr, src.size)
    arm = Arm(args.robot, not args.no_guide, args.guide_s)
    view = View(src.size, src)
    small_K = K.copy()
    small_K[:2] *= view.s
    print("Move the arm anywhere (also poses you did not capture). Green = detected, cyan = predicted "
          "from the robot + calibration. The numbers are the live disagreement. q to quit.")
    errs = deque(maxlen=30)
    try:
        while True:
            frame = src.read()
            if frame is None:
                continue
            T = arm.T()
            img = view.small(frame)
            Tpred = inv(X) @ T @ Y
            pred = project(K, dist, Tpred, board.obj)
            for p in view.pts(pred):
                cv2.circle(img, p, 6, CYAN, 1, cv2.LINE_AA)
            # arm 1's flange origin and base origin, if in view
            for P, lbl in ((T[:3, 3], "flange"), (np.zeros(3), "panda_link0")):
                pc = inv(X) @ np.r_[P, 1]
                if pc[2] > 0.05:
                    u = project(K, dist, np.eye(4), pc[:3].reshape(1, 3))[0]
                    if 0 <= u[0] < w and 0 <= u[1] < h:
                        q = view.pts([u])[0]
                        cv2.drawMarker(img, q, YELLOW, cv2.MARKER_CROSS, 22, 2)
                        cv2.putText(img, lbl, (q[0] + 8, q[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, YELLOW, 1)
            cv2.drawFrameAxes(img, small_K, dist, cv2.Rodrigues(X[:3, :3].T)[0], -X[:3, :3].T @ X[:3, 3], 0.1, 2)
            det = board.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            lines = [("VERIFY  cyan = predicted from robot pose, green = detected", None)]
            if det is not None:
                ids, uv = det
                draw_detection(view, img, ids, uv)
                e = np.linalg.norm(pred[ids] - uv, axis=1)
                Tcb = board_pose(board, ids, uv, K, dist)
                if Tcb is not None:
                    dc = np.linalg.norm(Tcb[:3, :3] @ board.center + Tcb[:3, 3]
                                        - Tpred[:3, :3] @ board.center - Tpred[:3, 3]) * 1000
                    errs.append((float(np.median(e)), dc, rot_angle_deg(Tcb[:3, :3], Tpred[:3, :3])))
                    a = np.array(errs)
                    col = GREEN if a[:, 0].mean() < 2 else (YELLOW if a[:, 0].mean() < 5 else RED)
                    lines.append((f"pixel error median {a[:, 0].mean():.2f} px   board centre gap {a[:, 1].mean():.1f} mm"
                                  f"   rotation {a[:, 2].mean():.2f} deg", col))
                    lines.append(("(the mm gap includes the camera's own depth noise along its axis)", GREY))
            else:
                lines.append(("board not detected", RED))
            view.text(img, lines)
            if view.show(img) in (ord("q"), 27):
                break
    finally:
        arm.close()
        src.close()
        cv2.destroyAllWindows()


# ── cli ────────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p, camera=True):
        p.add_argument("--name", default="orbbec", help="camera name used for file names (default orbbec)")
        p.add_argument("--square", type=float, default=BOARD_SQUARE_MM,
                       help=f"measured square size in mm on your print (default {BOARD_SQUARE_MM})")
        if camera:
            p.add_argument("--device", default="/dev/video0", help="V4L2 colour device (default /dev/video0)")
            p.add_argument("--size", default="2048x1536", help="capture size (default 2048x1536, full sensor)")
            p.add_argument("--topic", default=None, help="read a ROS image topic instead of the V4L2 device")
            p.add_argument("--exposure", choices=["keep", "auto", "fixed"], default="keep",
                           help="auto, or fixed (stops white packaging blowing out). Default: keep current")
            p.add_argument("--gamma", type=int, default=None, help="camera gamma 72-500 (brightens a fixed exposure)")
            p.add_argument("--mains", type=int, default=60, help="mains frequency for anti-flicker (50/60, 0 = leave)")

    def robot(p):
        p.add_argument("--robot", type=int, default=1, help="arm number (default 1)")
        p.add_argument("--no-guide", action="store_true", help="don't start guide mode (move the arm yourself)")
        p.add_argument("--guide-s", type=float, default=3600, help="guide mode duration in s")

    p = sub.add_parser("board", help="write the printable ChArUco board")
    p.add_argument("--out", default=os.path.join(ROOT, "logging", "calib", "board"))

    p = sub.add_parser("intrinsics", help="calibrate the lens with the board held by hand")
    common(p)
    p.add_argument("--out", default=None, help="intrinsics yaml (default manipulation/config/<name>_rgb_intrinsics.yaml)")
    p.add_argument("--from-session", default=None,
                   help="recompute from the images a previous intrinsics run saved (no camera needed)")
    p.add_argument("--guide-arm", type=int, default=0,
                   help="board already mounted on this arm: put it in guide mode while collecting views")

    p = sub.add_parser("export-intrinsics", help="write the lens calibration at another capture size")
    p.add_argument("--name", default="orbbec")
    p.add_argument("--size", required=True, help="e.g. 640x480 (same aspect as the calibration)")
    p.add_argument("--intrinsics", default=None, help="source yaml (default <name>_rgb_intrinsics.yaml)")
    p.add_argument("--camera-name", default=None, help="camera_name in the file (the driver checks it)")
    p.add_argument("--out", default=None)

    p = sub.add_parser("handeye", help="collect captures with the board on the arm and solve")
    common(p)
    robot(p)
    p.add_argument("--flat-board", action="store_true", help="ignore the measured board shape")
    p.add_argument("--intrinsics", default=None)
    p.add_argument("--session", default=None, help="continue an existing session dir")
    p.add_argument("--min-rot", type=float, default=8.0, help="deg between captures (auto mode)")
    p.add_argument("--min-trans", type=float, default=0.05, help="m between captures (auto mode)")
    p.add_argument("--min-corners", type=int, default=10)
    p.add_argument("--bootstrap", type=int, default=200)
    p.add_argument("--no-write", action="store_true", help="don't write manipulation/config/<name>_tf.yaml")

    p = sub.add_parser("solve", help="re-solve a saved hand-eye session")
    common(p, camera=False)
    p.add_argument("--session", required=True)
    p.add_argument("--intrinsics", default=None)
    p.add_argument("--flat-board", action="store_true", help="ignore the measured board shape")
    p.add_argument("--drop", default="", help="comma-separated capture numbers to leave out, e.g. 3,17")
    p.add_argument("--bootstrap", type=int, default=200)
    p.add_argument("--no-write", action="store_true")

    p = sub.add_parser("verify", help="live check of a hand-eye result")
    common(p)
    robot(p)
    p.add_argument("--session", required=True, help="hand-eye session dir with result.yaml")

    args = ap.parse_args()
    args.square_given = "--square" in sys.argv
    {"board": lambda a: write_board(a.out), "intrinsics": run_intrinsics, "handeye": run_handeye,
     "solve": run_solve, "verify": run_verify, "export-intrinsics": run_export_intrinsics}[args.cmd](args)


if __name__ == "__main__":
    main()
