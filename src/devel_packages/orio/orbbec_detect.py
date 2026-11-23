#!/usr/bin/env python3
"""Find an item on the table under the Orbbec by comparing against an empty-table reference.

No grasp model: an item is whatever changed since the reference, by colour or by height,
and the grasp point is the centroid of its mask, straight down. Used by orbbec_pick.py.
No ROS here, so it runs offline on saved frames too:

    python3 orbbec_detect.py <reference_dir> <scene_dir> [out.png]

(both dirs hold color.npy + depth.npy, e.g. from snap_orbbec.sh).

Inputs are the Orbbec's 640x480 colour (RGB uint8) and registered depth (metres, 0 = none).
The reference must be taken with the arm at home, like every scan, so the arm and hose in
view cancel out.
"""
import os
import sys
import warnings

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "manipulation", "src"))
from orbbec_geometry import OrbbecGeometry  # noqa: E402

# Where a grasp may be, arm 1's frame (metres): the table the arm reaches straight down. The
# camera also sees the robot base, the output box (y > ~0.55) and the floor.
DEFAULT_BOUNDS = dict(x_min=0.05, x_max=0.75, y_min=-0.15, y_max=0.50,
                      r_min=0.25, r_max=0.78)
# The blue pneumatic tube hanging from arm 1 lies differently every time, so it shows up as a
# change. Its colour (OpenCV HSV, measured 20261121: H 106-116, S 84-152) and its width
# (~5-8 px from the camera) separate it from items: thin blue is the tube; blue wider than
# TUBE_MAX_WIDTH_PX (an item in blue packaging) is not.
TUBE_HUE = (95, 130)
TUBE_MIN_SAT = 70
TUBE_MIN_VAL = 40
TUBE_MAX_WIDTH_PX = 15
TUBE_GROW_PX = 4        # also its blurred, less saturated edge

# Where items are segmented: wider, so an item that sticks out of the pick region keeps its
# whole mask (and its centroid). Only the grasp point has to be inside DEFAULT_BOUNDS.
VIEW_BOUNDS = dict(x_min=-0.15, x_max=0.90, y_min=-0.20, y_max=0.54,
                   r_min=0.12, r_max=1.0)


def _nanmedian(a, axis=None):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        return np.nanmedian(a, axis=axis)


def average_frames(colors, depths):
    """Several frames of a still scene -> one colour (mean) and one depth (median of valid)."""
    color = np.mean(np.stack(colors).astype(np.float32), axis=0).round().astype(np.uint8)
    d = np.stack(depths).astype(np.float32)
    d[d <= 0] = np.nan
    depth = _nanmedian(d, axis=0)
    return color, np.nan_to_num(depth, nan=0.0).astype(np.float32)


class TableDetector:
    def __init__(self, ref_color, ref_depth, geo=None, bounds=None,
                 color_thresh=25.0, height_thresh=0.008, max_height=0.15,
                 min_area=200, open_px=3, close_px=7, shadow_filter=True,
                 stale_frac=0.25, top_radius_px=12, keepouts=(), includes=(), min_inside=0.25,
                 min_item_area=1000, min_color_frac=0.2, view_bounds=None, drift_block=0):
        self.geo = geo or OrbbecGeometry()
        self.bounds = dict(DEFAULT_BOUNDS, **(bounds or {}))
        self.color_thresh = float(color_thresh)
        self.height_thresh = float(height_thresh)
        self.max_height = float(max_height)
        self.min_area = int(min_area)
        self.open_px, self.close_px = int(open_px), int(close_px)
        self.shadow_filter = bool(shadow_filter)
        self.stale_frac = float(stale_frac)
        self.top_radius_px = int(top_radius_px)
        # Areas where an item is expected and not this detector's business (the label
        # zones): [(name, x, y, radius)], arm 1's frame. A blob centred in one is reported
        # as being there, never picked.
        self.keepouts = [(str(n), float(x), float(y), float(r)) for n, x, y, r in keepouts]
        # Areas that are pickable even where they lie outside the bounds (a label zone the
        # item was lost at): same form. Both lists can be changed per look with set_areas().
        self.includes = [(str(n), float(x), float(y), float(r)) for n, x, y, r in includes]
        # An item whose centroid is outside the pick region but at least min_inside of it
        # inside is picked at the centroid of the part of it inside the region; with less
        # inside it is beyond the recovery zone.
        self.min_inside = float(min_inside)
        # What counts as an item: at least min_item_area pixels (~33 cm² on the table; a
        # few hundred are depth noise or the hose), and at least min_color_frac of them
        # changed in colour. A change in height alone is the table mat (a wrinkle, depth
        # drift since the reference), not an item.
        self.min_item_area = int(min_item_area)
        self.min_color_frac = float(min_color_frac)
        # Depth drift: with drift_block > 0 the bare table's height change is measured in
        # blocks of that many pixels (median over pixels that did not change colour and are
        # within 3 cm of the reference) and taken off before the height test, so a part of
        # the view whose depth jumped since the reference (the Orbbec's did by ~1 cm over a
        # fifth of the table after a restart, 20261122) does not read as raised.
        self.drift_block = int(drift_block)

        self.H, self.W = ref_depth.shape
        if ref_color.shape[:2] != (self.H, self.W):
            raise ValueError("reference colour %s and depth %s differ in size"
                             % (ref_color.shape, ref_depth.shape))
        self.ref_color = ref_color
        self.ref_lab = self._lab(ref_color)
        self.ref_tube = self.tube_mask(ref_color)
        self.ref_z = self.arm_points(ref_depth)[..., 2]

        # The pick region, from where each pixel's ray meets the table (z = 0): a pixel
        # belongs to it if the table under it is inside the bounds. Elevated things (the
        # hose, the arm) hit the table plane well outside the region and drop out too.
        v, u = np.mgrid[0:self.H, 0:self.W]
        plane = self.ray_to_plane(u, v, 0.0)
        self._plane = plane
        self.roi = self.in_bounds(plane[..., 0], plane[..., 1])
        # Where changes are looked for (table_map.py widens it for every camera).
        self.view = self.in_bounds(plane[..., 0], plane[..., 1], view_bounds or VIEW_BOUNDS)
        # Where arm 1 can pick (bounds plus includes, minus keep-outs), per pixel at the
        # table, for drawing.
        self.zone_px = self.in_zone(plane[..., 0], plane[..., 1])
        self.table_z = float(_nanmedian(self.ref_z[self.roi]))
        if not np.isfinite(self.table_z):
            raise ValueError("the reference has no valid depth in the pick region")
        self.roi_u8 = self.roi.astype(np.uint8)

    # ── geometry ───────────────────────────────────────────────────────────────
    def arm_points(self, depth):
        """Registered depth (m) -> HxWx3 points in arm 1's frame, NaN where no depth."""
        v, u = np.mgrid[0:self.H, 0:self.W]
        P = self.geo.pixel_to_arm1(u.ravel(), v.ravel(), depth.ravel()).reshape(self.H, self.W, 3)
        P[~(depth > 0)] = np.nan
        return P

    def ray_to_plane(self, u, v, z0):
        """Where the camera ray through pixel(s) (u, v) meets the plane z = z0 (arm 1)."""
        x, y = self.geo.undistort(u, v)
        d = np.stack([x, y, np.ones_like(x)], axis=-1) @ self.geo.T_arm1_cam[:3, :3].T
        o = self.geo.T_arm1_cam[:3, 3]
        t = (z0 - o[2]) / d[..., 2]
        return o + d * t[..., None]

    def set_areas(self, keepouts=(), includes=()):
        """Change the keep-outs and the included areas for the next looks."""
        self.keepouts = [(str(n), float(x), float(y), float(r)) for n, x, y, r in keepouts]
        self.includes = [(str(n), float(x), float(y), float(r)) for n, x, y, r in includes]
        self.zone_px = self.in_zone(self._plane[..., 0], self._plane[..., 1])

    @staticmethod
    def _area_at(areas, x, y):
        for name, kx, ky, r in areas:
            if np.hypot(x - kx, y - ky) <= r:
                return name
        return None

    def keepout(self, x, y):
        """Name of the keep-out area (x, y) is in, or None."""
        return self._area_at(self.keepouts, x, y)

    def included(self, x, y):
        """Name of the included area (x, y) is in, or None."""
        return self._area_at(self.includes, x, y)

    def in_zone(self, x, y, margin=0.0):
        """Pickable: inside the bounds (by margin, m) or an included area, and outside
        every keep-out."""
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        ok = self.in_bounds(x, y, margin=margin)
        for _name, kx, ky, r in self.includes:
            ok = ok | (np.hypot(x - kx, y - ky) <= r)
        for _name, kx, ky, r in self.keepouts:
            ok = ok & (np.hypot(x - kx, y - ky) > r)
        return ok

    def in_bounds(self, x, y, b=None, margin=0.0):
        b = b or self.bounds
        r = np.hypot(x, y)
        m = margin
        return ((x >= b["x_min"] + m) & (x <= b["x_max"] - m) & (y >= b["y_min"] + m)
                & (y <= b["y_max"] - m) & (r >= b["r_min"] + m) & (r <= b["r_max"] - m))

    @staticmethod
    def tube_mask(rgb):
        """Pixels of the blue pneumatic tube: thin blue structures, grown by their edge."""
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        h, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        blue = ((h >= TUBE_HUE[0]) & (h <= TUBE_HUE[1]) & (sat >= TUBE_MIN_SAT)
                & (val >= TUBE_MIN_VAL)).astype(np.uint8)
        wide = cv2.morphologyEx(blue, cv2.MORPH_OPEN,
                                np.ones((TUBE_MAX_WIDTH_PX, TUBE_MAX_WIDTH_PX), np.uint8))
        thin = blue & (1 - wide)
        k = 2 * TUBE_GROW_PX + 1
        return cv2.dilate(thin, np.ones((k, k), np.uint8)).astype(bool)

    @staticmethod
    def _lab(rgb):
        return cv2.cvtColor(cv2.GaussianBlur(rgb, (5, 5), 0), cv2.COLOR_RGB2LAB).astype(np.float32)

    # ── detection ──────────────────────────────────────────────────────────────
    def change_mask(self, color, depth):
        """Per-pixel "something is here that wasn't" mask, before picking a component."""
        d = self._lab(color) - self.ref_lab
        dL, chroma = d[..., 0], np.hypot(d[..., 1], d[..., 2])
        # Lightness counts half: small global brightness drifts should not light up the table.
        col_change = np.hypot(0.5 * dL, chroma) > self.color_thresh

        z = self.arm_points(depth)[..., 2]
        base = np.where(np.isfinite(self.ref_z), self.ref_z, self.table_z)
        with np.errstate(invalid="ignore"):
            dz = z - base
            if self.drift_block > 0:
                dz = dz - self._drift(dz, col_change)
            above = dz > self.height_thresh
            too_high = (z - self.table_z) > self.max_height   # arm, hose, a hand
            at_table = np.abs(dz) < self.height_thresh
        if self.shadow_filter:
            # Darker, same hue, and the depth says bare table: a shadow, not an item.
            shadow = (dL < -10) & (chroma < 10) & at_table
            col_change &= ~shadow
        # The tube where it is now, and where it was in the reference (the table it uncovered).
        tube = self.tube_mask(color) | self.ref_tube
        raw = (col_change | above) & self.view & ~too_high & ~tube
        return raw, z, dict(col=col_change, above=above, tube=tube, dz=dz)

    def _drift(self, dz, col_change):
        """The bare table's height change per drift_block x drift_block block (0 where a
        block has too little bare table), smoothly upsampled to every pixel."""
        b = self.drift_block
        H, W = dz.shape
        hb, wb = -(-H // b), -(-W // b)
        with np.errstate(invalid="ignore"):
            bare = np.where(np.isfinite(dz) & (np.abs(dz) < 0.03) & ~col_change, dz, np.nan)
        pad = np.full((hb * b, wb * b), np.nan, np.float32)
        pad[:H, :W] = bare
        blocks = pad.reshape(hb, b, wb, b).transpose(0, 2, 1, 3).reshape(hb, wb, b * b)
        n = np.isfinite(blocks).sum(axis=2)
        med = _nanmedian(blocks, axis=2)
        med = np.where(n >= b * b // 8, med, 0.0).astype(np.float32)
        return cv2.resize(med, (W, H), interpolation=cv2.INTER_LINEAR)[:H, :W]

    def detect(self, color, depth):
        """Returns a dict: ok, reason, and on success the grasp (arm 1, metres) and the
        pixel it came from, plus the masks for drawing.

        The item is the LARGEST change outside the keep-outs that looks like an item
        (item-sized, changed in colour). Nothing smaller is ever picked instead: when that
        item is beyond the recovery zone the result says so (beyond=True) and is not ok."""
        raw, z, parts = self.change_mask(color, depth)
        out = dict(ok=False, raw=raw, mask=None, z=z, color=color, tube=parts["tube"])
        frac = raw.sum() / max(self.view.sum(), 1)
        out["changed_frac"] = float(frac)
        if frac > self.stale_frac:
            out["reason"] = ("%.0f%% of the table changed: lighting changed or the camera moved "
                             "since the reference. Take a new reference." % (100 * frac))
            return out

        m = raw.astype(np.uint8)
        if self.open_px > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((self.open_px,) * 2, np.uint8))
        if self.close_px > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((self.close_px,) * 2, np.uint8))
        n, labels, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        areas = stats[1:, cv2.CC_STAT_AREA]
        order = [1 + int(i) for i in np.argsort(-areas) if areas[i] >= self.min_area]
        out["n_blobs"] = len(order)
        if not order:
            out["reason"] = ("nothing on the table" if n <= 1 else
                             "largest change is %d px, below --min-area %d"
                             % (int(areas.max()), self.min_area))
            return out

        keepout_names = {k[0] for k in self.keepouts}
        item_found = None
        out["items"] = []          # every blob: what it is and where, for the log
        for lab in order:
            blob = labels == lab
            item = self._item(blob, z)
            item["color_frac"] = float((parts["col"] & blob).sum()) / max(int(blob.sum()), 1)
            if item["where"] not in keepout_names:
                if item["color_frac"] < self.min_color_frac:
                    item["where"] = "height-only change (the table surface, not an item)"
                elif item["area"] < self.min_item_area:
                    item["where"] = "too small for an item"
                elif item_found is None:
                    item_found = item
            out["items"].append({k: item[k] for k in ("grasp", "area", "where", "inside",
                                                       "color_frac")})
        summary = ", ".join("%d px: %s" % (it["area"], it["where"]) for it in out["items"])
        if item_found is None:
            out["reason"] = "no item on the table (%s)" % summary
            return out
        out.update(item_found)
        if item_found["where"] == "pick region":
            out["ok"] = True
            out["reason"] = "ok" if len(order) == 1 else "ok (the largest item; all changes: %s)" % summary
        else:
            out["beyond"] = True
            out["reason"] = "the item is %s (all changes: %s)" % (item_found["where"], summary)
        return out

    def _item(self, comp, z):
        """One blob -> its filled mask, centroid pixel and grasp point (arm 1)."""
        # Fill holes (printed text, a window in the packet) so the centroid is the item's.
        contours, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_NONE)
        filled = np.zeros(comp.shape, np.uint8)
        cv2.drawContours(filled, contours, -1, 1, thickness=cv2.FILLED)
        mask = filled.astype(bool)
        it = dict(mask=mask, area=int(mask.sum()))

        M = cv2.moments(filled, binaryImage=True)
        cu, cv_ = M["m10"] / M["m00"], M["m01"] / M["m00"]
        it["centroid_px"] = (float(cu), float(cv_))
        vs, us = np.nonzero(mask)
        if not mask[int(round(cv_)), int(round(cu))]:
            # A concave item (an L, a ring) can have its centroid off the item; use the
            # nearest pixel that is on it.
            k = int(np.argmin((us - cu) ** 2 + (vs - cv_) ** 2))
            cu, cv_ = float(us[k]), float(vs[k])
            it["snapped"] = True

        # The item on the table: every mask pixel at the item's height, in arm 1's frame.
        zs = z[vs, us]
        valid = np.isfinite(zs)
        z_item = max(float(np.median(zs[valid])) if valid.sum() >= 10 else self.table_z + 0.005,
                     self.table_z)
        P = self.ray_to_plane(us, vs, z_item)
        inside = self.in_zone(P[:, 0], P[:, 1])
        it["inside"] = float(inside.mean())
        c = self.ray_to_plane(np.array(cu), np.array(cv_), z_item)
        it["where"] = self.keepout(c[0], c[1])
        if it["where"] is None:
            if self.in_zone(c[0], c[1]):
                it["where"] = "pick region"
            elif it["inside"] < self.min_inside:
                it["where"] = ("beyond the recovery zone (%.0f%% of it outside)"
                               % (100 * (1 - it["inside"])))
            else:
                g = self._inside_centroid(us[inside], vs[inside], z_item)
                if g is None:
                    it["where"] = "beyond the recovery zone (no pickable point on it)"
                else:
                    cu, cv_ = g
                    gp = self.ray_to_plane(np.array(cu), np.array(cv_), z_item)
                    it["shifted_m"] = float(np.hypot(gp[0] - c[0], gp[1] - c[1]))
                    it["in_zone_mask"] = np.zeros_like(mask)
                    it["in_zone_mask"][vs[inside], us[inside]] = True
                    it["where"] = "pick region"
        it["grasp_px"] = (float(cu), float(cv_))

        # Top surface
        # Top surface: the median height of the item around the grasp pixel (the cup's
        # footprint), else of the whole item, else the table (depth often drops out on
        # glossy or black packaging).
        near = valid & ((us - cu) ** 2 + (vs - cv_) ** 2 <= self.top_radius_px ** 2)
        if near.sum() >= 10:
            z_top, src = float(np.median(zs[near])), "depth at the grasp point"
        elif valid.sum() >= 10:
            z_top, src = float(np.median(zs[valid])), "depth over the whole item"
        else:
            z_top, src = self.table_z + 0.005, "no depth on the item: table + 5 mm"
        it["z_source"] = src
        it["item_height"] = (float(np.percentile(zs[valid], 95) - self.table_z)
                             if valid.any() else float("nan"))
        p = self.ray_to_plane(np.array(cu), np.array(cv_), max(z_top, self.table_z))
        it["grasp"] = [float(p[0]), float(p[1]), float(p[2])]
        it["included"] = self.included(float(p[0]), float(p[1]))   # e.g. "label zone B", or None
        return it

    def _inside_centroid(self, us, vs, z_item):
        """Centroid pixel of the part of an item inside the pick zone (its pixels us, vs).
        If that centroid is off the part (a crescent round the base) or outside the zone,
        the part's pixel nearest it. None for an empty part."""
        if len(us) == 0:
            return None
        cu, cv_ = float(us.mean()), float(vs.mean())
        on_part = np.any((us == int(round(cu))) & (vs == int(round(cv_))))
        p = self.ray_to_plane(np.array(cu), np.array(cv_), z_item)
        if not (on_part and self.in_zone(p[0], p[1])):
            k = int(np.argmin((us - cu) ** 2 + (vs - cv_) ** 2))
            cu, cv_ = float(us[k]), float(vs[k])
        return cu, cv_

    # ── drawing ────────────────────────────────────────────────────────────────
    def draw_view(self, det, title="LOST ITEM"):
        """One BGR picture for the dashboard: the camera view with the zone arm 1 can reach
        shaded green, the label zones, the item and the grasp point, and a banner."""
        img = cv2.cvtColor(det["color"], cv2.COLOR_RGB2BGR).copy()
        ov = img.copy()
        ov[self.zone_px] = (70, 190, 70)
        img = cv2.addWeighted(ov, 0.28, img, 0.72, 0)
        zc, _ = cv2.findContours(self.zone_px.astype(np.uint8), cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, zc, -1, (90, 230, 90), 2)
        ang = np.linspace(0, 2 * np.pi, 64)
        for areas, colour in ((self.keepouts, (230, 80, 230)), (self.includes, (90, 230, 90))):
            for name, kx, ky, r in areas:
                pts = np.stack([kx + r * np.cos(ang), ky + r * np.sin(ang),
                                np.full_like(ang, self.table_z)], axis=-1)
                uv = self.geo.arm1_to_pixel(pts)[:, :2].round().astype(np.int32)
                cv2.polylines(img, [uv.reshape(-1, 1, 2)], True, colour, 2)
                cu, cv_ = self.geo.arm1_to_pixel(np.array([kx, ky, self.table_z]))[:2]
                self._text(img, name, (int(cu) - 40, int(cv_)), colour, 0.45)
        mask = det.get("mask")
        if mask is not None:
            ov = img.copy()
            ov[mask] = (255, 220, 80)
            if det.get("in_zone_mask") is not None:   # the part the grasp was taken from
                ov[det["in_zone_mask"]] = (0, 230, 255)
            img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)
            mc, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                     cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, mc, -1, (255, 230, 120), 2)
        if det.get("shifted_m") and "centroid_px" in det:
            cu, cv_ = (int(round(c)) for c in det["centroid_px"])
            cv2.drawMarker(img, (cu, cv_), (255, 255, 255), cv2.MARKER_TILTED_CROSS, 14, 2)
        if det.get("ok") and "grasp_px" in det:
            gu, gv = (int(round(c)) for c in det["grasp_px"])
            ring = self.geo.arm1_to_pixel(np.array(det["grasp"]) + [0.015, 0, 0])[0] - gu
            cv2.circle(img, (gu, gv), max(6, int(abs(ring))), (40, 40, 255), 2)
            cv2.drawMarker(img, (gu, gv), (40, 40, 255), cv2.MARKER_CROSS, 26, 2)

        # Banner: what the recovery does with this look.
        if det.get("ok"):
            colour = (90, 230, 90)
            msg = "%s: picking at (%.2f, %.2f) m" % (title, det["grasp"][0], det["grasp"][1])
            if det.get("shifted_m"):
                msg += ", inside the reachable part"
        elif det.get("beyond"):
            colour = (60, 60, 255)
            msg = "%s BEYOND THE REACHABLE ZONE (%.0f%% outside)" % (
                title, 100 * (1 - det.get("inside", 0)))
        else:
            colour = (60, 200, 255)
            msg = "%s: not found on the table" % title
        cv2.rectangle(img, (0, 0), (img.shape[1], 30), (25, 25, 25), -1)
        self._text(img, msg, (8, 21), colour, 0.6, 2)
        cv2.rectangle(img, (0, img.shape[0] - 24), (img.shape[1], img.shape[0]), (25, 25, 25), -1)
        self._text(img, "green: arm 1 can pick here   pink: label zones left alone   red: grasp",
                   (8, img.shape[0] - 8), (225, 225, 225), 0.45)
        return img

    @staticmethod
    def _text(img, text, org, colour, scale, thick=1):
        """Text with a dark outline. The outline is the same text shifted a pixel each way
        (a thicker stroke comes out wider than the text with this OpenCV's font)."""
        x, y = org
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, 1), (-1, 1), (1, -1)):
            cv2.putText(img, text, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0),
                        thick, cv2.LINE_AA)
        cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thick, cv2.LINE_AA)

    def draw(self, det):
        """BGR panel: the scene with the item mask, the pick region and the grasp point, and
        beside it the change mask (dark grey = table, lighter = pick region, white =
        changed, green = the item picked)."""
        img = cv2.cvtColor(det["color"], cv2.COLOR_RGB2BGR).copy()
        roi_c, _ = cv2.findContours(self.roi_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, roi_c, -1, (0, 220, 255), 1)
        # Keep-outs in magenta and included areas in green, at table height.
        for areas, colour in ((self.keepouts, (255, 0, 255)), (self.includes, (0, 255, 0))):
            for name, kx, ky, r in areas:
                ang = np.linspace(0, 2 * np.pi, 48)
                pts = np.stack([kx + r * np.cos(ang), ky + r * np.sin(ang),
                                np.full_like(ang, self.table_z)], axis=-1)
                uv = self.geo.arm1_to_pixel(pts)[:, :2].round().astype(np.int32)
                cv2.polylines(img, [uv.reshape(-1, 1, 2)], True, colour, 1)
        if det.get("mask") is not None:
            ov = img.copy()
            ov[det["mask"]] = (0, 200, 0)
            img = cv2.addWeighted(ov, 0.4, img, 0.6, 0)
            if det.get("in_zone_mask") is not None:   # the part the grasp was taken from
                ov = img.copy()
                ov[det["in_zone_mask"]] = (0, 255, 255)
                img = cv2.addWeighted(ov, 0.3, img, 0.7, 0)
            mc, _ = cv2.findContours(det["mask"].astype(np.uint8), cv2.RETR_EXTERNAL,
                                     cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, mc, -1, (0, 255, 0), 1)
        if "centroid_px" in det:
            cu, cv_ = (int(round(c)) for c in det["centroid_px"])
            cv2.drawMarker(img, (cu, cv_), (255, 255, 255), cv2.MARKER_TILTED_CROSS, 12, 1)
        if "grasp_px" in det:
            gu, gv = (int(round(c)) for c in det["grasp_px"])
            cv2.drawMarker(img, (gu, gv), (0, 0, 255), cv2.MARKER_CROSS, 22, 2)
        lines = [det.get("reason", "")]
        if "grasp" in det:
            lines.insert(0, "grasp (%.3f, %.3f, %.3f) m  area %d px  %s%s"
                         % (*det["grasp"], det.get("area", 0), det.get("z_source", ""),
                            "  centroid of the part in the zone, %.0f mm from the item's"
                            % (1000 * det["shifted_m"])
                            if det.get("shifted_m") else ""))
        for i, t in enumerate(lines):
            cv2.putText(img, t, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, t, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 255, 255), 1, cv2.LINE_AA)
        ch = np.zeros_like(img)
        ch[self.view] = (40, 40, 40)
        ch[self.roi] = (70, 70, 70)
        if det.get("tube") is not None:
            ch[det["tube"]] = (120, 40, 0)     # the tube, left out (dark blue)
        if det.get("raw") is not None:
            ch[det["raw"]] = (200, 200, 200)
        if det.get("mask") is not None:
            ch[det["mask"] & det["raw"]] = (0, 220, 0)
        return np.hstack([img, ch])


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    ref, scene = sys.argv[1], sys.argv[2]
    det = TableDetector(np.load(os.path.join(ref, "color.npy")),
                        np.load(os.path.join(ref, "depth.npy")))
    res = det.detect(np.load(os.path.join(scene, "color.npy")),
                     np.load(os.path.join(scene, "depth.npy")))
    print("table z %.4f m; %s" % (det.table_z, res["reason"]))
    if res.get("grasp"):
        print("grasp (%.3f, %.3f, %.3f) m at pixel (%.0f, %.0f), area %d px, item height "
              "%.3f m, z from %s" % (*res["grasp"], *res["grasp_px"], res["area"],
                                     res["item_height"], res["z_source"]))
    if len(sys.argv) > 3:
        cv2.imwrite(sys.argv[3], det.draw(res))
        print("wrote", sys.argv[3])
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
