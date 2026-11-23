#!/usr/bin/env python3
"""Where a lost item lies, from all three cameras over the table (Orbbec, Xtion, ZED-M).

Each camera compares its view with its own empty-table picture (orbbec_detect.TableDetector:
colour change, height above the reference, the blue tube and shadows left out), so a
picture is only ever compared with one from the same camera, exposure and pose. The
changes are then put on one top-down map of the table in arm 1's frame (5 mm cells), where
each cell belongs to the camera that looks down on it most directly (and sees the table
there, not the robot), and merged into items. The rules (input zone, label zones, the reach
of arm 1, the spot the item was lost at) all work on that map.

No ROS here, so it runs offline on saved frames:

    python3 table_map.py <reference_dir> <scene_dir> [out.png] [--zone A|B] [--spot X,Y]

Each dir holds orbbec/, xtion/, zed/ (color.npy, depth.npy, meta.json; the Xtion's and
ZED's meta.json carry their camera_info as "info"), as table_cameras.save_frames writes.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

from orbbec_detect import TableDetector

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.normpath(os.path.join(HERE, "..", "manipulation", "config"))
CELL_YAML = os.path.normpath(os.path.join(HERE, "..", "orio_logging", "config", "cell.yaml"))
POSES_FILE = os.path.join(HERE, "Target_Task_Poses.json")
# Small per-camera corrections that line the cameras up with the Orbbec on the map, measured
# with boxes (see the file). Missing file or camera: no correction.
ALIGN_YAML = os.path.join(HERE, "table_map_align.yaml")

CAMERAS = ("orbbec", "xtion", "zed")
# The ZED's frames (1920x1080, f ~1510 px) are scaled to about the others' pixel size
# (f ~570), so the pixel sizes in TableDetector (tube width, morphology) mean the same.
ZED_SCALE = 1.0 / 3.0
# Height above the reference that counts as an item, per camera: the Orbbec's depth is the
# steadiest; the Xtion's and FFS's (ZED) vary ~7-9 mm between cameras' views of the table.
HEIGHT_THRESH = dict(orbbec=0.008, xtion=0.012, zed=0.012)
# Depth drift is measured and taken off in blocks of this many pixels (orbbec_detect.py
# TableDetector.drift_block): ~5 cm on the table, wider than a block an item fills.
DRIFT_BLOCK_PX = 32
# An item's extent is its colour change; a height-only change joins it only within this many
# map cells (5 mm each) of it, so raised bare table (depth drift) cannot swell an item.
HEIGHT_JOIN_CELLS = 2
# An item at the input zone's edge is grasped at its true centroid, on the input zone or not,
# when nothing else that changed (the bin's items) lies within this many map cells of it;
# otherwise at the centroid of its part outside the input zone.
SEPARATE_CELLS = 4
# ... and its outline is convex (area / convex hull area at least this): one item, not a
# dropped item touching a bin item, which would come out as one shape.
SEPARATE_SOLIDITY = 0.9
# A cell goes to the camera whose spot under it is nearest, minus this preference (m): the
# Orbbec has the best calibration (hand-eye, 2.6 px RMS), so it keeps the middle of the table.
PREFER_M = dict(orbbec=0.10, xtion=0.0, zed=0.0)

# The map: arm 1's frame, metres. The table arm 1 works on, with the label zones whole.
EXTENT = dict(x_min=-0.30, x_max=1.00, y_min=-0.80, y_max=0.65)
RES = 0.005
# Where each camera's changes are looked for: all of the map.
MAP_BOUNDS = dict(x_min=EXTENT["x_min"], x_max=EXTENT["x_max"], y_min=EXTENT["y_min"],
                  y_max=EXTENT["y_max"], r_min=0.0, r_max=10.0)
# The input zone: its items change all the time, so changes in it are ignored (see
# TableMap.detect for an item only partly in it). Its outline as marked on the table
# (mark_input_zone.sh -> input_zone.yaml); without one, DexNet's PICK_BOUNDS rectangle.
INPUT_ZONE = dict(x_min=-0.2, x_max=0.55, y_min=-0.8, y_max=-0.1)
INPUT_ZONE_YAML = os.path.join(HERE, "input_zone.yaml")
# The table's outline, as marked (mark_input_zone.sh -> table_area.yaml): everything outside
# it (floor, the bench beside the table, things lying there) is masked out. None marked: all
# of the map counts.
TABLE_AREA_YAML = os.path.join(HERE, "table_area.yaml")


def rect_polygon(b):
    return [[b["x_min"], b["y_min"]], [b["x_max"], b["y_min"]],
            [b["x_max"], b["y_max"]], [b["x_min"], b["y_max"]]]


def load_polygon(path):
    """A marked outline ([[x, y], ...], arm 1's frame) from its yaml, or None."""
    try:
        with open(path) as f:
            poly = (yaml.safe_load(f) or {}).get("polygon")
        if poly and len(poly) >= 3:
            return [[float(x), float(y)] for x, y in poly]
    except (OSError, ValueError, TypeError):
        pass
    return None


def load_input_zone(path=INPUT_ZONE_YAML):
    """The input zone's outline, [[x, y], ...] in arm 1's frame: the marked one, else the
    PICK_BOUNDS rectangle."""
    return load_polygon(path) or rect_polygon(INPUT_ZONE)


def _T(rot, trans):
    T = np.eye(4)
    T[:3, :3] = R.from_quat(rot).as_matrix()
    T[:3, 3] = trans
    return T


def _yaml_T(path):
    with open(path) as f:
        p = yaml.safe_load(f)["pose"]
    return _T([p["rotation"][k] for k in "xyzw"], [p["translation"][k] for k in "xyz"])


def _arm2_in_arm1():
    with open(CELL_YAML) as f:
        c = yaml.safe_load(f)["arm2_in_arm1"]
    T = np.eye(4)
    T[:3, :3] = R.from_euler("z", float(c["yaw_deg"]), degrees=True).as_matrix()
    T[:3, 3] = c["xyz"]
    return T


class PinholeGeometry:
    """Rectified pinhole camera at T_arm1_cam: the parts of OrbbecGeometry's interface that
    TableDetector uses."""

    def __init__(self, K, T_arm1_cam, scale=1.0):
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3).copy()
        self.K[:2] *= scale
        self.T_arm1_cam = np.asarray(T_arm1_cam, dtype=np.float64)

    def undistort(self, u, v):
        return ((np.asarray(u, dtype=np.float64) - self.K[0, 2]) / self.K[0, 0],
                (np.asarray(v, dtype=np.float64) - self.K[1, 2]) / self.K[1, 1])

    def pixel_to_arm1(self, u, v, z):
        x, y = self.undistort(u, v)
        z = np.asarray(z, dtype=np.float64)
        p = np.stack([x * z, y * z, z], axis=-1)
        return p @ self.T_arm1_cam[:3, :3].T + self.T_arm1_cam[:3, 3]

    def arm1_to_pixel(self, p_arm1):
        T = np.linalg.inv(self.T_arm1_cam)
        p = np.asarray(p_arm1, dtype=np.float64) @ T[:3, :3].T + T[:3, 3]
        return np.stack([self.K[0, 0] * p[..., 0] / p[..., 2] + self.K[0, 2],
                         self.K[1, 1] * p[..., 1] / p[..., 2] + self.K[1, 2], p[..., 2]], axis=-1)


def alignment(name, path=ALIGN_YAML):
    """4x4 correction (arm 1's frame) for this camera from table_map_align.yaml: a turn about
    the vertical through `pivot`, then a shift. Identity when there is none."""
    try:
        with open(path) as f:
            a = (yaml.safe_load(f) or {}).get(name) or {}
    except OSError:
        a = {}
    px, py = (a.get("pivot") or [0.0, 0.0])[:2]
    T = np.eye(4)
    T[:3, :3] = R.from_euler("z", float(a.get("yaw_deg", 0.0)), degrees=True).as_matrix()
    T[:2, 3] = np.array([px, py]) - T[:2, :2] @ [px, py] + [float(a.get("dx", 0.0)), float(a.get("dy", 0.0))]
    return T


def geometry(name, meta):
    """The camera's model in arm 1's frame: Orbbec from its hand-eye calibration, Xtion from
    realsense_tf.yaml (arm 1 -> Xtion RGB optical), ZED from zed_to_label_tf.yaml (arm 2 ->
    ZED left optical) through cell.yaml; each with its table_map_align.yaml correction."""
    g = _geometry(name, meta)
    g.T_arm1_cam = alignment(name) @ g.T_arm1_cam
    return g


def _geometry(name, meta):
    if name == "orbbec":
        sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "manipulation", "src")))
        from orbbec_geometry import OrbbecGeometry
        return OrbbecGeometry()
    K = (meta.get("info") or {}).get("K")
    if K is None:
        raise ValueError("%s: no camera_info (K) saved with the frames" % name)
    if name == "xtion":
        return PinholeGeometry(K, _yaml_T(os.path.join(CONFIG, "realsense_tf.yaml")))
    if name == "zed":
        return PinholeGeometry(K, _arm2_in_arm1() @ _yaml_T(os.path.join(CONFIG, "zed_to_label_tf.yaml")),
                               scale=ZED_SCALE)
    raise ValueError("unknown camera %r" % name)


def prepare(name, color, depth):
    """Frames as the detector takes them (the ZED's scaled down)."""
    if name == "zed" and ZED_SCALE != 1.0:
        h, w = depth.shape
        size = (int(round(w * ZED_SCALE)), int(round(h * ZED_SCALE)))
        color = cv2.resize(color, size, interpolation=cv2.INTER_AREA)
        depth = cv2.resize(depth, size, interpolation=cv2.INTER_NEAREST)
    return color, depth.astype(np.float32)


def load_frames(d, names=CAMERAS):
    """{camera: (colour, depth, meta)} for the cameras saved in dir d."""
    out = {}
    for n in names:
        c, z = os.path.join(d, n, "color.npy"), os.path.join(d, n, "depth.npy")
        if os.path.exists(c) and os.path.exists(z):
            meta = {}
            try:
                with open(os.path.join(d, n, "meta.json")) as f:
                    meta = json.load(f)
            except (OSError, ValueError):
                pass
            out[n] = (np.load(c), np.load(z), meta)
    return out


def save_frames(d, frames, **extra):
    """Write {camera: (colour, depth, meta)} the way load_frames reads it."""
    for n, (c, z, meta) in frames.items():
        cd = os.path.join(d, n)
        os.makedirs(cd, exist_ok=True)
        np.save(os.path.join(cd, "color.npy"), c)
        np.save(os.path.join(cd, "depth.npy"), z)
        cv2.imwrite(os.path.join(cd, "color.png"), c[:, :, ::-1])
        m = dict(meta or {}, **extra)
        m["valid_depth"] = float((z > 0).mean())
        with open(os.path.join(cd, "meta.json"), "w") as f:
            json.dump(m, f, indent=1)


PERCEPTION = os.path.normpath(os.path.join(HERE, "..", "orio_perception", "scripts"))


def label_zones(radius):
    """{'A': ('label zone A', x, y, r), 'B': ...}: circles round the taught zone positions
    (the pick limit inside a zone; the zones themselves when there is no ZED)."""
    with open(POSES_FILE) as f:
        poses = json.load(f)
    return {z: ("label zone %s" % z, poses[tag]["translation"][0], poses[tag]["translation"][1],
                float(radius)) for z, tag in (("A", "LABEL_ZONE_1"), ("B", "LABEL_ZONE_2"))}


def label_zone_polygons(zed, top_buffer=False):
    """{'A': ('label zone A', [[x, y] x 4]), 'B': ...}: the label zones as perception sees
    them (label_zone_seg.zone_boxes: the ZED's labelling crop, zone 1 = A its left half, 2 = B
    its right), less perception's buffers (BORDER_M at the outer edges, MIDDLE_BORDER_M on the
    line between the zones), on the table in arm 1's frame. No buffer along the crop's top
    edge, the side away from arm 2 (top_buffer=True keeps it). zed: the ZED's TableDetector."""
    if PERCEPTION not in sys.path:
        sys.path.insert(0, PERCEPTION)
    import label_zone_seg as lz
    s = ZED_SCALE
    px = zed.geo.K[0, 0] / s / (zed.geo.T_arm1_cam[2, 3] - zed.table_z)   # full-frame px per metre
    out = {}
    for n, (x1, y1, x2, y2) in lz.zone_boxes((int(round(zed.H / s)), int(round(zed.W / s)))).items():
        b = {side: lz.BORDER_M * px for side in ("left", "right", "top", "bottom")}
        b[lz.SHARED_EDGE[n]] = lz.MIDDLE_BORDER_M * px
        if not top_buffer:
            b["top"] = 0.0
        u = np.array([x1 + b["left"], x2 - b["right"], x2 - b["right"], x1 + b["left"]]) * s
        v = np.array([y1 + b["top"], y1 + b["top"], y2 - b["bottom"], y2 - b["bottom"]]) * s
        P = zed.ray_to_plane(u, v, zed.table_z)
        z = "A" if n == 1 else "B"
        out[z] = ("label zone %s" % z, [[float(p[0]), float(p[1])] for p in P])
    return out


def _poly_has(poly, x, y):
    return cv2.pointPolygonTest(np.asarray(poly, np.float32), (float(x), float(y)), False) >= 0


class TableMap:
    """The empty-table pictures of the cameras, and detect() for a new set of pictures."""

    def __init__(self, refs, bounds, zones=None, zone_pick_radius=0.15, input_zone=None,
                 table_area=None, min_inside=0.25,
                 min_item_m2=0.003, min_blob_m2=0.0005, min_color_frac=0.2, stale_frac=0.25,
                 spot_max_m=0.6, edge_min=0.02, edge_max=0.75, top_radius_m=0.02):
        """refs: {camera: (colour, depth, meta)} with both arms home and no stray items.
        bounds: where arm 1 can pick straight down (x/y/r limits, arm 1's frame). zones:
        the label zones, {'A': (name, [[x, y], ...]) or (name, x, y, r), ...}, left alone
        except the one an item was lost at; None: perception's zones (label_zone_polygons).
        In that zone arm 1 picks within zone_pick_radius of the taught zone position (as
        RetrieveFromZone) or within bounds. An item at least edge_min but under edge_max in
        the input zone is at its edge (picked only when it is the only item); more is in it
        (ignored)."""
        self.bounds = dict(bounds)
        self._zones_arg = zones
        self.zone_pick_radius = float(zone_pick_radius)
        # The input zone's outline ([[x, y], ...]; a dict is taken as a rectangle).
        if input_zone is None:
            input_zone = load_input_zone()
        elif isinstance(input_zone, dict):
            input_zone = rect_polygon(input_zone)
        self.input_zone = [[float(x), float(y)] for x, y in input_zone]
        self.min_inside = float(min_inside)
        self.min_item_cells = int(round(min_item_m2 / RES ** 2))
        self.min_blob_cells = int(round(min_blob_m2 / RES ** 2))
        self.min_color_frac = float(min_color_frac)
        self.stale_frac = float(stale_frac)
        self.spot_max_m = float(spot_max_m)
        self.edge_min, self.edge_max = float(edge_min), float(edge_max)
        self.top_radius_m = float(top_radius_m)

        self.nx = int(round((EXTENT["x_max"] - EXTENT["x_min"]) / RES))
        self.ny = int(round((EXTENT["y_max"] - EXTENT["y_min"]) / RES))
        ix, iy = np.meshgrid(np.arange(self.nx), np.arange(self.ny))
        self.X = EXTENT["x_min"] + (ix + 0.5) * RES
        self.Y = EXTENT["y_min"] + (iy + 0.5) * RES

        self.cams = {}
        for name in CAMERAS:
            if name not in refs:
                continue
            c, d, meta = refs[name]
            c, d = prepare(name, c, d)
            self.cams[name] = TableDetector(c, d, geo=geometry(name, meta), bounds=MAP_BOUNDS,
                                            view_bounds=MAP_BOUNDS,
                                            height_thresh=HEIGHT_THRESH[name],
                                            drift_block=DRIFT_BLOCK_PX)
        if not self.cams:
            raise ValueError("no camera in the empty-table pictures")
        self.table_z = float(np.median([t.table_z for t in self.cams.values()]))
        self._ownership()
        self._set_zones(self._zones_arg)
        self.input_cells = self.in_polygon(self.input_zone)
        # The table (table_area: [[x, y], ...]; None: the marked one, else all of the map).
        # Changes off it are masked out before any item is looked for.
        if table_area is None:
            table_area = load_polygon(TABLE_AREA_YAML)
        self.table_area = [[float(x), float(y)] for x, y in table_area] if table_area else None
        self.on_table = (self.in_polygon(self.table_area) if self.table_area
                         else np.ones((self.ny, self.nx), bool))

    # ── the map ───────────────────────────────────────────────────────────────
    def _ownership(self):
        """owner[cell]: index into self.names of the camera that judges it, -1 for none; and
        each cell's pixel in that camera (for the picture of the table)."""
        self.names = list(self.cams)
        best = np.full((self.ny, self.nx), np.inf)
        self.owner = np.full((self.ny, self.nx), -1, np.int8)
        self.pix = np.zeros((self.ny, self.nx, 2), np.int32)
        P = np.stack([self.X, self.Y, np.zeros_like(self.X)], axis=-1)
        for k, name in enumerate(self.names):
            t = self.cams[name]
            P[..., 2] = t.table_z
            uvz = t.geo.arm1_to_pixel(P)
            u, v = np.round(uvz[..., 0]).astype(int), np.round(uvz[..., 1]).astype(int)
            sees = (uvz[..., 2] > 0) & (u >= 0) & (u < t.W) & (v >= 0) & (v < t.H)
            uc, vc = np.clip(u, 0, t.W - 1), np.clip(v, 0, t.H - 1)
            # It must see the table there, not the robot over it: the reference's point at
            # that pixel is at the table (or has no depth: black or shiny table).
            rz = t.ref_z[vc, uc]
            sees &= ~(np.abs(rz - t.table_z) > 0.03)
            o = t.geo.T_arm1_cam[:3, 3]
            dist = np.hypot(self.X - o[0], self.Y - o[1]) - PREFER_M.get(name, 0.0)
            take = sees & (dist < best)
            best[take] = dist[take]
            self.owner[take] = k
            self.pix[take] = np.stack([uc, vc], axis=-1)[take]
        self.covered = self.owner >= 0

    def cell_of(self, x, y):
        return (int(np.clip((y - EXTENT["y_min"]) / RES, 0, self.ny - 1)),
                int(np.clip((x - EXTENT["x_min"]) / RES, 0, self.nx - 1)))

    def in_polygon(self, poly):
        """Cells whose centre is inside the outline poly ([[x, y], ...], arm 1's frame)."""
        pts = np.array([[(x - EXTENT["x_min"]) / RES - 0.5, (y - EXTENT["y_min"]) / RES - 0.5]
                        for x, y in poly])
        m = np.zeros((self.ny, self.nx), np.uint8)
        cv2.fillPoly(m, [np.round(pts * 16).astype(np.int32)], 1, shift=4)
        return m.astype(bool)

    @staticmethod
    def in_rect(x, y, b):
        return (x >= b["x_min"]) & (x <= b["x_max"]) & (y >= b["y_min"]) & (y <= b["y_max"])

    def in_bounds(self, x, y):
        b = self.bounds
        r = np.hypot(x, y)
        return self.in_rect(x, y, b) & (r >= b.get("r_min", 0.0)) & (r <= b.get("r_max", 10.0))

    def _set_zones(self, zones):
        """self.zones = {z: (name, outline)}, their cells, and where arm 1 picks in each."""
        if zones is None:
            zones = (label_zone_polygons(self.cams["zed"]) if "zed" in self.cams
                     else label_zones(self.zone_pick_radius))
        self.zones = {}
        for z, v in zones.items():
            if len(v) == 4 and np.isscalar(v[1]):      # (name, x, y, r): a circle
                name, kx, ky, r = v
                a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
                v = (name, [[kx + r * np.cos(t), ky + r * np.sin(t)] for t in a])
            self.zones[z] = (str(v[0]), [[float(x), float(y)] for x, y in v[1]])
        self.zone_cells = {z: self.in_polygon(p) for z, (_n, p) in self.zones.items()}
        centres = label_zones(self.zone_pick_radius)
        self.zone_reach = {z: np.hypot(self.X - centres[z][1], self.Y - centres[z][2])
                           <= self.zone_pick_radius for z in self.zones if z in centres}

    def zone_at(self, x, y):
        """The label zone (x, y) lies in, or None."""
        return next((z for z, (_n, p) in self.zones.items() if _poly_has(p, x, y)), None)

    def pickable(self, zone=None, allow_input=False):
        """Cells arm 1 may pick at: its reach (bounds), minus the label zones and the input
        zone; plus the label zone the item was lost at, where arm 1 picks as in a zone pick
        (within zone_pick_radius of the taught position) or within its reach."""
        ok = self.in_bounds(self.X, self.Y)
        for z in self.zones:
            ok &= ~self.zone_cells[z]
        if zone in self.zones:
            reach = self.zone_reach.get(zone, np.zeros_like(ok)) | self.in_bounds(self.X, self.Y)
            ok |= self.zone_cells[zone] & reach
        if not allow_input:
            ok &= ~self.input_cells
        return ok & self.covered & self.on_table

    # ── detection ─────────────────────────────────────────────────────────────
    def _changes(self, frames):
        """Every camera's changes on the map: changed / colour-changed cells and the mean
        height above the reference there; plus each camera's own result for the pictures."""
        n = self.ny * self.nx
        cnt, col, dzs, dzn = (np.zeros(n) for _ in range(4))
        scene = np.zeros((self.ny, self.nx, 3), np.uint8)
        per = {}
        for k, name in enumerate(self.names):
            if name not in frames:
                continue
            t = self.cams[name]
            c, d = prepare(name, *frames[name][:2])
            raw, z, parts = t.change_mask(c, d)
            raw = cv2.morphologyEx(raw.astype(np.uint8), cv2.MORPH_OPEN,
                                   np.ones((3, 3), np.uint8)).astype(bool)
            per[name] = dict(raw=raw, tube=parts["tube"], color=c)
            own = self.owner == k
            scene[own] = c[self.pix[own][:, 1], self.pix[own][:, 0]]
            v, u = np.nonzero(raw)
            if not len(v):
                continue
            # Where it is on the table: its 3D point, or with no depth, where its ray meets
            # the table.
            zz = z[v, u]
            P = t.ray_to_plane(u.astype(float), v.astype(float), t.table_z)
            good = np.isfinite(zz)
            P[good] = t.geo.pixel_to_arm1(u[good], v[good], d[v[good], u[good]])
            iy = ((P[:, 1] - EXTENT["y_min"]) / RES).astype(int)
            ix = ((P[:, 0] - EXTENT["x_min"]) / RES).astype(int)
            inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
            iy, ix, v, u, zz = iy[inside], ix[inside], v[inside], u[inside], zz[inside]
            mine = self.owner[iy, ix] == k            # only the cells this camera judges
            iy, ix, v, u, zz = iy[mine], ix[mine], v[mine], u[mine], zz[mine]
            flat = iy * self.nx + ix
            cnt += np.bincount(flat, minlength=n)
            col += np.bincount(flat, parts["col"][v, u].astype(float), minlength=n)
            dz = parts["dz"][v, u]          # height above the reference, drift taken off
            ok = np.isfinite(dz)
            dzs += np.bincount(flat[ok], dz[ok], minlength=n)
            dzn += np.bincount(flat[ok], minlength=n)
            per[name]["changed_cells"] = int(np.count_nonzero(np.bincount(flat, minlength=n)))
        shape = (self.ny, self.nx)
        with np.errstate(invalid="ignore", divide="ignore"):
            dz = np.where(dzn > 0, dzs / np.maximum(dzn, 1), np.nan)
        return (cnt > 0).reshape(shape), (col > 0).reshape(shape), dz.reshape(shape), scene, per

    def detect(self, frames, zone=None, spot=None):
        """frames: {camera: (colour, depth[, meta])}, both arms home. zone: the label zone
        ('A'/'B') the item was lost at (searched; the other is left alone). spot: (x, y)
        where arm 1 was when it lost the item.

        Items: changes of at least min_item_m2 that changed in colour (a height-only change
        is the table mat). One in the input zone (edge_max of it or more) is ignored; one
        partly in it (edge_min..edge_max) is "at the input zone's edge" and taken only when
        it is the only item. Of the others, the one nearest the spot (the largest without
        one); one further than spot_max_m from the spot is not taken.

        Returns a dict: ok, reason, and for the item: grasp (arm 1, m), cell, area_m2,
        item_height, inside (its share arm 1 can pick at), shifted_m (grasp moved into the
        pickable part), zone (the label zone it lies in), spot_m; beyond=True when less
        than min_inside of it is pickable; plus the masks for the pictures."""
        changed, colch, dz, scene, per = self._changes(frames)
        changed &= self.on_table          # off the table: never looked at
        colch &= self.on_table
        # Items are what changed colour; a height-only change counts only right next to one
        # (a box side the table's colour), never as a sheet of its own joined to an item.
        k = 2 * HEIGHT_JOIN_CELLS + 1
        near = cv2.dilate(colch.astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)
        height_only = changed & ~near
        changed = changed & near
        missing = [n for n in self.names if n not in frames]
        pick = self.pickable(zone)
        out = dict(ok=False, scene=scene, changed=changed, per=per, pickable=pick, zone_arg=zone,
                   spot=tuple(spot) if spot is not None else None, missing=missing,
                   cameras=[n for n in self.names if n in frames],
                   height_only_m2=float(height_only.sum()) * RES ** 2)
        # Stale: the free table (not the input zone, not a label zone) changed a lot.
        free = self.covered & ~self.input_cells & self.on_table
        for z in self.zones:
            free &= ~self.zone_cells[z]
        stale = {}
        for k, name in enumerate(self.names):
            fk = free & (self.owner == k)
            if name in frames and fk.sum() > 400:
                stale[name] = float((changed & fk).sum()) / float(fk.sum())
        out["changed_frac"] = max(stale.values()) if stale else 0.0
        out["stale_by_camera"] = stale
        if out["changed_frac"] > self.stale_frac:
            worst = max(stale, key=stale.get)
            out["reason"] = ("%.0f%% of the free table changed in the %s's view: lighting changed "
                             "or the camera moved since the empty-table pictures. Take new ones."
                             % (100 * out["changed_frac"], worst))
            return out

        m = cv2.morphologyEx(changed.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        n, labels, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        blobs = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= self.min_blob_cells]
        items, edge, info = [], [], []
        for lab in blobs:
            it = self._blob(labels == lab, colch, zone, spot)
            info.append(it)
            if it["kind"] == "item":
                items.append(it)
            elif it["kind"] == "edge":
                edge.append(it)
        # Where arm 1 lost it decides first: what lies further than spot_max_m from there
        # (clutter off the table, something moved since the reference) is not the lost item,
        # and does not count as "another item" against one at the input zone's edge.
        far = []
        if spot is not None:
            far = [it for it in items + edge if it["spot_m"] > self.spot_max_m]
            for it in far:
                it["where"] += " (%.2f m from where it was lost: not it)" % it["spot_m"]
            items = [it for it in items if it["spot_m"] <= self.spot_max_m]
            edge = [it for it in edge if it["spot_m"] <= self.spot_max_m]
        out["items"] = [{k: it[k] for k in ("where", "centroid", "area_m2", "color_frac",
                                            "in_input", "spot_m")} for it in info]
        out["blobs"] = info
        summary = "; ".join("%.0f cm² %s" % (1e4 * it["area_m2"], it["where"]) for it in info) or "none"

        chosen = None
        if items:
            if spot is not None:
                chosen = min(items, key=lambda it: it["spot_m"])
            else:
                chosen = max(items, key=lambda it: it["area_m2"])
        elif len(edge) == 1:
            chosen = edge[0]
        elif len(edge) > 1:
            out["reason"] = ("%d items at the input zone's edge and none elsewhere: cannot tell "
                             "which one was lost (all changes: %s)" % (len(edge), summary))
            return out
        if chosen is None:
            if far:
                out["far"] = min(far, key=lambda it: it["spot_m"])
                out["reason"] = ("nothing within %.2f m of where arm 1 lost it; the nearest item is "
                                 "%.2f m away: not taken as the lost item (all changes: %s)"
                                 % (self.spot_max_m, out["far"]["spot_m"], summary))
            else:
                out["reason"] = "no item on the table (%s)" % summary
            return out

        chosen["chosen"] = True
        if chosen["kind"] == "edge":
            # Clear of the bin's items: its outline is its own, so its true centroid is
            # trusted, on the input zone or not. Else only its part off the input zone is.
            k = 2 * SEPARATE_CELLS + 1
            ring = cv2.dilate(chosen["mask"].astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)
            cs, _ = cv2.findContours(chosen["mask"].astype(np.uint8), cv2.RETR_EXTERNAL,
                                     cv2.CHAIN_APPROX_NONE)
            hull = cv2.contourArea(cv2.convexHull(np.vstack(cs))) if cs else 0.0
            chosen["solidity"] = float(chosen["mask"].sum()) / max(hull, 1.0)
            chosen["separate"] = (not (ring & ~chosen["mask"] & changed).any()
                                  and chosen["solidity"] >= SEPARATE_SOLIDITY)
            out["solidity"] = chosen["solidity"]
            if chosen["separate"]:
                pick = self.pickable(zone, allow_input=True)
                chosen["where"] += ", clear of the bin's items"
            out["separate"] = chosen["separate"]
        g = self._grasp(chosen, pick, dz)
        out.update(g)
        out["mask"] = chosen["mask"]
        out["centroid"] = chosen["centroid"]
        out["spot_m"] = chosen["spot_m"]
        out["where"] = chosen["where"]
        out["area_m2"] = chosen["area_m2"]
        out["area"] = int(chosen["mask"].sum())
        if g.get("beyond"):
            out["reason"] = "the item %s is beyond the recovery zone (%.0f%% of it outside; all changes: %s)" % (
                chosen["where"], 100 * (1 - g["inside"]), summary)
        else:
            out["ok"] = True
            out["reason"] = "ok: %s (all changes: %s)" % (chosen["where"], summary)
        return out

    def _blob(self, blob, colch, zone, spot):
        """One change on the map: what it is (kind: item / edge / ignored) and where."""
        contours, _ = cv2.findContours(blob.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        filled = np.zeros(blob.shape, np.uint8)
        cv2.drawContours(filled, contours, -1, 1, thickness=cv2.FILLED)
        mask = filled.astype(bool)
        cells = int(mask.sum())
        M = cv2.moments(filled, binaryImage=True)
        ci, cj = M["m01"] / M["m00"], M["m10"] / M["m00"]   # row, column
        cx = EXTENT["x_min"] + (cj + 0.5) * RES
        cy = EXTENT["y_min"] + (ci + 0.5) * RES
        it = dict(mask=mask, area_m2=cells * RES ** 2, centroid=(float(cx), float(cy)),
                  centroid_cell=(float(ci), float(cj)),
                  color_frac=float((colch & blob).sum()) / max(int(blob.sum()), 1),
                  in_input=float(self.input_cells[mask].mean()),
                  spot_m=float(np.hypot(cx - spot[0], cy - spot[1])) if spot is not None else float("nan"))
        in_z = self.zone_at(cx, cy)
        in_other = in_z if in_z is not None and in_z != zone else None
        if it["color_frac"] < self.min_color_frac:
            it["kind"], it["where"] = "ignored", "height-only change (the table surface, not an item)"
        elif cells < self.min_item_cells:
            it["kind"], it["where"] = "ignored", "too small for an item"
        elif it["in_input"] >= self.edge_max:
            it["kind"], it["where"] = "ignored", "in the input zone (ignored)"
        elif in_other:
            it["kind"], it["where"] = "ignored", "in %s (left alone)" % self.zones[in_other][0]
        elif it["in_input"] >= self.edge_min:
            it["kind"] = "edge"
            it["where"] = "at the input zone's edge (%.0f%% outside it)" % (100 * (1 - it["in_input"]))
        else:
            it["kind"] = "item"
            it["where"] = "on the table at (%.2f, %.2f)" % (cx, cy)
            if in_z is not None and in_z == zone:
                it["where"] = "in %s" % self.zones[zone][0]
        return it

    def _grasp(self, it, pick, dz):
        """Grasp for the chosen item: its centroid when arm 1 can pick there, else the
        centroid of the part it can pick at (min_inside of it or more), else beyond."""
        mask = it["mask"]
        inside_m = mask & pick
        inside = float(inside_m.sum()) / max(int(mask.sum()), 1)
        out = dict(inside=inside)
        ci, cj = it["centroid_cell"]
        r, c = int(round(ci)), int(round(cj))
        ys, xs = np.nonzero(mask)
        if not mask[r, c]:   # a concave item: the nearest cell on it
            k = int(np.argmin((ys - ci) ** 2 + (xs - cj) ** 2))
            r, c = int(ys[k]), int(xs[k])
        if not pick[r, c]:
            if inside < self.min_inside or not inside_m.any():
                out["beyond"] = True
                out["grasp"] = [float(self.X[r, c]), float(self.Y[r, c]), self.table_z]
                out["cell"] = (r, c)
                return out
            ys2, xs2 = np.nonzero(inside_m)
            mi, mj = ys2.mean(), xs2.mean()
            k = int(np.argmin((ys2 - mi) ** 2 + (xs2 - mj) ** 2))
            r2, c2 = int(ys2[k]), int(xs2[k])
            out["shifted_m"] = float(np.hypot(self.X[r2, c2] - self.X[r, c], self.Y[r2, c2] - self.Y[r, c]))
            out["in_zone_mask"] = inside_m
            r, c = r2, c2
        # Top: the item's height above the table round the grasp (the cup's footprint),
        # else over the whole item, else 5 mm (no depth on it).
        near = mask & (np.hypot(self.X - self.X[r, c], self.Y - self.Y[r, c]) <= self.top_radius_m)
        h_near, h_all = dz[near & np.isfinite(dz)], dz[mask & np.isfinite(dz)]
        if h_near.size >= 5:
            h, src = float(np.median(h_near)), "depth at the grasp point"
        elif h_all.size >= 5:
            h, src = float(np.median(h_all)), "depth over the whole item"
        else:
            h, src = 0.005, "no depth on the item: table + 5 mm"
        out["z_source"] = src
        out["item_height"] = float(np.percentile(h_all, 95)) if h_all.size else float("nan")
        out["grasp"] = [float(self.X[r, c]), float(self.Y[r, c]), self.table_z + max(h, 0.0)]
        out["cell"] = (r, c)
        out["grasp_px"] = (c, r)
        # Picked the zone's way (DropRecovery: the zone pick through its waypoint) only where
        # a zone pick reaches; elsewhere in the zone it is a table pick like any other.
        z = self.zone_at(self.X[r, c], self.Y[r, c])
        reach = self.zone_reach.get(z)
        out["zone"] = z if reach is not None and reach[r, c] else None
        return out

    # ── pictures ──────────────────────────────────────────────────────────────
    def stitched(self, frames, res=0.002):
        """RGB picture of the table from above, every point from the camera that judges it,
        res metres per pixel, drawn like the dashboard's (x to the left, y down). Pixel
        (u, v) is at x = EXTENT x_max - (u + 0.5) res, y = EXTENT y_min + (v + 0.5) res.
        Points not seen by any camera are black."""
        nx = int(round((EXTENT["x_max"] - EXTENT["x_min"]) / res))
        ny = int(round((EXTENT["y_max"] - EXTENT["y_min"]) / res))
        u, v = np.meshgrid(np.arange(nx), np.arange(ny))
        X = EXTENT["x_max"] - (u + 0.5) * res
        Y = EXTENT["y_min"] + (v + 0.5) * res
        ci = np.clip(((Y - EXTENT["y_min"]) / RES).astype(int), 0, self.ny - 1)
        cj = np.clip(((X - EXTENT["x_min"]) / RES).astype(int), 0, self.nx - 1)
        owner = self.owner[ci, cj]
        out = np.zeros((ny, nx, 3), np.uint8)
        for k, name in enumerate(self.names):
            if name not in frames:
                continue
            t = self.cams[name]
            c, _d = prepare(name, *frames[name][:2])
            uvz = t.geo.arm1_to_pixel(np.stack([X, Y, np.full_like(X, t.table_z)], -1))
            img = cv2.remap(c, uvz[..., 0].astype(np.float32), uvz[..., 1].astype(np.float32),
                            cv2.INTER_LINEAR)
            own = owner == k
            out[own] = img[own]
        return out


    SCALE = 2   # display pixels per cell

    def _xy_px(self, x, y):
        """Arm-1 metres -> display pixel. The map is drawn as seen from above with the
        Orbbec's orientation: x to the left, y down."""
        return (int(round((EXTENT["x_max"] - x) / RES * self.SCALE)),
                int(round((y - EXTENT["y_min"]) / RES * self.SCALE)))

    def _up(self, a):
        """A map-shaped array at display size and orientation."""
        a = a[:, ::-1]
        return np.repeat(np.repeat(a, self.SCALE, axis=0), self.SCALE, axis=1)

    def _contours(self, img, mask, colour, thick):
        cs, _ = cv2.findContours(self._up(mask.astype(np.uint8)), cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cs, -1, colour, thick)

    def draw_view(self, det, title="LOST ITEM"):
        """BGR picture for the dashboard: the table from above (all cameras), where arm 1
        can pick (green), the input zone (ignored), the label zones, the items, the spot
        arm 1 lost it at and the grasp, with a banner."""
        img = self._up(det["scene"])[:, :, ::-1].copy()
        img[~self._up(self.covered)] = (30, 30, 30)
        if self.table_area:   # off the table: dimmed, never looked at
            off = self._up(~self.on_table)
            img[off] = (img[off] * 0.3).astype(np.uint8)
            self._contours(img, self.on_table, (230, 210, 80), 1)
        pick = det["pickable"]
        ov = img.copy()
        ov[self._up(pick)] = (70, 190, 70)
        img = cv2.addWeighted(ov, 0.25, img, 0.75, 0)
        self._contours(img, pick, (90, 230, 90), 2)
        poly = np.array([self._xy_px(x, y) for x, y in self.input_zone], np.int32)
        cv2.polylines(img, [poly.reshape(-1, 1, 2)], True, (0, 200, 230), 2)
        self._text(img, "input zone (ignored)", (int(poly[:, 0].min()) + 8, int(poly[:, 1].max()) - 10),
                   (0, 210, 240), 0.5)
        for z, (name, poly) in self.zones.items():
            searched = z == det.get("zone_arg")
            colour = (90, 230, 90) if searched else (230, 80, 230)
            pts = np.array([self._xy_px(x, y) for x, y in poly], np.int32)
            cv2.polylines(img, [pts.reshape(-1, 1, 2)], True, colour, 2)
            self._text(img, name + (" (searched)" if searched else " (left alone)"),
                       (int(pts[:, 0].min()) + 6, int(pts[:, 1].max()) - 8), colour, 0.45)
        for it in det.get("blobs", []):
            if not it.get("chosen"):
                self._contours(img, it["mask"], (170, 170, 170), 1)
        mask = det.get("mask")
        if mask is not None:
            ov = img.copy()
            ov[self._up(mask)] = (255, 220, 80)
            if det.get("in_zone_mask") is not None:
                ov[self._up(det["in_zone_mask"])] = (0, 230, 255)
            img = cv2.addWeighted(ov, 0.4, img, 0.6, 0)
            self._contours(img, mask, (255, 230, 120), 2)
        if det.get("spot") is not None:
            sx, sy = self._xy_px(*det["spot"])
            cv2.drawMarker(img, (sx, sy), (0, 140, 255), cv2.MARKER_DIAMOND, 18, 2)
            self._text(img, "lost here", (sx + 10, sy - 8), (0, 160, 255), 0.45)
        if det.get("shifted_m") and "centroid" in det:
            cv2.drawMarker(img, self._xy_px(*det["centroid"]), (255, 255, 255),
                           cv2.MARKER_TILTED_CROSS, 14, 2)
        if det.get("ok"):
            gx, gy = self._xy_px(*det["grasp"][:2])
            cv2.circle(img, (gx, gy), int(0.015 / RES * self.SCALE), (40, 40, 255), 2)
            cv2.drawMarker(img, (gx, gy), (40, 40, 255), cv2.MARKER_CROSS, 26, 2)

        if det.get("ok"):
            colour = (90, 230, 90)
            msg = "%s: picking at (%.2f, %.2f) m" % (title, det["grasp"][0], det["grasp"][1])
            if det.get("zone"):
                msg += " in label zone %s" % det["zone"]
            elif det.get("shifted_m"):
                msg += ", inside the reachable part"
        elif det.get("beyond"):
            colour = (60, 60, 255)
            msg = "%s BEYOND THE REACHABLE ZONE (%.0f%% outside)" % (title, 100 * (1 - det.get("inside", 0)))
        elif det.get("far"):
            colour = (60, 200, 255)
            msg = "%s: nothing near where it was lost" % title
        elif det.get("changed_frac", 0) > self.stale_frac:
            colour = (60, 200, 255)
            msg = "%s: the empty-table pictures no longer match" % title
        else:
            colour = (60, 200, 255)
            msg = "%s: not found on the table" % title
        h, w = img.shape[:2]
        cv2.rectangle(img, (0, 0), (w, 30), (25, 25, 25), -1)
        self._text(img, msg, (8, 21), colour, 0.6, 2)
        cv2.rectangle(img, (0, h - 24), (w, h), (25, 25, 25), -1)
        legend = "green: arm 1 can pick   pink: left alone   orange: lost here   red: grasp"
        if det.get("missing"):
            legend += "   (no %s)" % ", ".join(det["missing"])
        self._text(img, legend, (8, h - 8), (225, 225, 225), 0.42)
        return img

    @staticmethod
    def _text(img, text, org, colour, scale, thick=1):
        TableDetector._text(img, text, org, colour, scale, thick)

    def draw(self, det):
        """The dashboard picture beside a map of the changes: each camera's cells tinted
        (Orbbec blue, Xtion red, ZED green), changed cells white, the item green."""
        view = self.draw_view(det)
        ch = np.zeros((self.ny, self.nx, 3), np.uint8)
        tint = {"orbbec": (90, 40, 0), "xtion": (0, 0, 90), "zed": (0, 70, 0)}
        for k, name in enumerate(self.names):
            ch[self.owner == k] = tint.get(name, (60, 60, 60))
        ch[det.get("changed", np.zeros_like(self.covered))] = (200, 200, 200)
        if det.get("mask") is not None:
            ch[det["mask"] & det["changed"]] = (0, 220, 0)
        ch = self._up(ch).copy()
        poly = np.array([self._xy_px(x, y) for x, y in self.input_zone], np.int32)
        cv2.polylines(ch, [poly.reshape(-1, 1, 2)], True, (0, 200, 230), 1)
        lines = [det.get("reason", "")[i:i + 95] for i in range(0, len(det.get("reason", "")), 95)][:6]
        if det.get("grasp"):
            lines.insert(0, "grasp (%.3f, %.3f, %.3f) m  %s" % (*det["grasp"], det.get("z_source", "")))
        for i, t in enumerate(lines):
            self._text(ch, t, (6, 18 + 18 * i), (255, 255, 255), 0.42)
        self._text(ch, "Orbbec blue / Xtion red / ZED green: whose cells; white: changed",
                   (6, ch.shape[0] - 8), (225, 225, 225), 0.42)
        return np.hstack([view, ch])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("reference")
    ap.add_argument("scene")
    ap.add_argument("out", nargs="?")
    ap.add_argument("--zone", choices=["A", "B"])
    ap.add_argument("--spot", help="x,y where arm 1 lost the item (arm 1, m)")
    a = ap.parse_args()
    bounds = dict(x_min=0.05, x_max=0.75, y_min=-0.80, y_max=0.50, r_min=0.35, r_max=0.78)
    tm = TableMap(load_frames(a.reference), bounds=bounds)
    spot = tuple(float(v) for v in a.spot.split(",")) if a.spot else None
    det = tm.detect(load_frames(a.scene), zone=a.zone, spot=spot)
    print("cameras %s; table z %.4f m; %s" % (", ".join(tm.names), tm.table_z, det["reason"]))
    if det.get("grasp"):
        print("grasp (%.3f, %.3f, %.3f) m, zone %s" % (*det["grasp"], det.get("zone")))
    if a.out:
        cv2.imwrite(a.out, tm.draw(det))
        print("wrote", a.out)
    return 0 if det["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
