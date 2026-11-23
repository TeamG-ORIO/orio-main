#!/usr/bin/env python3
"""Mark the table and the input zone on a picture of the table from above (all three cameras).

The lost-item search (table_map.py) looks only on the table: everything outside the TABLE
outline (the floor, the bench beside it, things lying there) is masked out. Inside it, items
in the INPUT ZONE are ignored. This window shows the table as the dashboard draws it (x to
the left, y down, arm 1's frame) and lets you outline both; Save writes table_area.yaml and
input_zone.yaml next to this file, which the next full demo run uses. DexNet's own pick area
(PICK_BOUNDS) is not changed.

    python3 input_zone_gui.py                  the empty-table reference pictures
    python3 input_zone_gui.py --live           a new picture from the cameras (ROS)
    python3 input_zone_gui.py --scene <dir>    saved frames (orbbec/, xtion/, zed/)

Pick which outline to edit at the top. Mouse: click to add a corner (on an edge: inserted
there), drag a corner to move it, right-click a corner to remove it. Keys: Ctrl+Z undo,
Ctrl+S save, Esc close.
"""
import argparse
import base64
import os
import sys
import time
import tkinter as tk
from tkinter import messagebox

import cv2
import numpy as np
import yaml

from table_map import (EXTENT, INPUT_ZONE, INPUT_ZONE_YAML, TABLE_AREA_YAML, TableMap,
                       load_frames, load_polygon, rect_polygon)

HERE = os.path.dirname(os.path.abspath(__file__))
REF_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "..", "logging", "table_ref", "reference"))
# Only for drawing: what arm 1 picks from, as in full_sequence.DROP_PICK_BOUNDS.
REACH = dict(x_min=0.05, x_max=0.75, y_min=-0.80, y_max=0.50, r_min=0.35, r_max=0.78)
RES = 0.002          # metres per picture pixel
GRAB_R = 10          # px: how near a corner or edge a click must be
MAP_RECT = rect_polygon(EXTENT)

AREAS = {
    "table": dict(
        title="Table", colour="#4dd0e1", default=MAP_RECT, start_empty=True,
        default_label="Start from the whole picture",
        header="# The table, as marked with mark_input_zone.sh (input_zone_gui.py). The lost-item\n"
               "# search (table_map.py) masks out everything outside it (floor, bench, things\n"
               "# lying there). Corners in order, arm 1's frame, metres.\n",
        help="Click the table top's corners one after another, going round it. Everything "
             "outside it (the floor, the bench beside the table and anything lying there) is "
             "never looked at."),
    "input": dict(
        title="Input zone", colour="#ffeb3b", default=rect_polygon(INPUT_ZONE),
        default_label="Start from DexNet's pick area",
        header="# The input zone, as marked with mark_input_zone.sh (input_zone_gui.py).\n"
               "# The lost-item search (table_map.py) ignores items inside it. Corners in\n"
               "# order, arm 1's frame, metres. DexNet's pick area (PICK_BOUNDS) is separate.\n",
        help="Outline the area the input items lie in: items inside it are ignored; one "
             "sticking a quarter or more out of it can still be picked."),
}


class ZoneEditor:
    def __init__(self, root, picture, paths, zones=()):
        """paths: {'table': yaml path, 'input': yaml path}."""
        self.root = root
        self.paths = dict(paths)
        self.polys, self.saved = {}, {}
        for k, a in AREAS.items():
            start = load_polygon(self.paths[k]) or ([] if a.get("start_empty") else a["default"])
            self.polys[k] = [list(p) for p in start]
            self.saved[k] = [list(p) for p in start] if load_polygon(self.paths[k]) else None
        self.mode = "table"
        self.history = []
        self.drag = None
        self.h, self.w = picture.shape[:2]
        self.zones = zones   # [(name, [[x, y], ...]), ...] for drawing

        root.title("Mark the table and the input zone")
        frame = tk.Frame(root, bg="#1e1e1e")
        frame.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(frame, width=self.w, height=self.h, bg="black",
                                highlightthickness=0, cursor="crosshair")
        self.canvas.pack(side="left")
        ok, png = cv2.imencode(".png", cv2.cvtColor(picture, cv2.COLOR_RGB2BGR))
        self.photo = tk.PhotoImage(data=base64.b64encode(png.tobytes()))
        self.canvas.create_image(0, 0, image=self.photo, anchor="nw")
        self._draw_guides()

        side = tk.Frame(frame, bg="#1e1e1e", padx=12, pady=12)
        side.pack(side="left", fill="y")
        txt = dict(bg="#1e1e1e", fg="#e8e8e8", justify="left", anchor="w")
        tk.Label(side, text="Mark the table and input zone", font=("Helvetica", 14, "bold"),
                 **txt).pack(fill="x")
        tk.Label(side, text="Editing:", font=("Helvetica", 11), **txt).pack(fill="x", pady=(8, 0))
        self.mode_var = tk.StringVar(value=self.mode)
        for k in ("table", "input"):
            tk.Radiobutton(side, text=AREAS[k]["title"], value=k, variable=self.mode_var,
                           command=self.set_mode, font=("Helvetica", 12, "bold"),
                           fg=AREAS[k]["colour"], bg="#1e1e1e", selectcolor="#333333",
                           activebackground="#1e1e1e", activeforeground=AREAS[k]["colour"],
                           anchor="w").pack(fill="x")
        self.help = tk.Label(side, wraplength=290, font=("Helvetica", 11), **txt)
        self.help.pack(fill="x", pady=(6, 4))
        tk.Label(side, wraplength=290, font=("Helvetica", 10), **txt, text=(
            "• Click the corners in order; the dashed line shows the next edge.\n"
            "• Click on an edge to add a corner there.\n"
            "• Drag a corner to move it.\n"
            "• Right-click a corner to remove it.\n"
            "Green: where arm 1 can pick up a lost item. Pink: the label zones. "
            "Dashed: DexNet's pick area. Lines every 10 cm.")).pack(fill="x", pady=(0, 8))
        self.pos = tk.Label(side, font=("Courier", 11), **txt, text="x  -     y  -")
        self.pos.pack(fill="x")
        self.info = tk.Label(side, font=("Courier", 10), wraplength=290, **txt)
        self.info.pack(fill="x", pady=(8, 8))
        bt = dict(width=26, font=("Helvetica", 11))
        tk.Button(side, text="Undo  (Ctrl+Z)", command=self.undo, **bt).pack(pady=2)
        tk.Button(side, text="Clear all corners", command=self.clear, **bt).pack(pady=2)
        self.default_btn = tk.Button(side, command=self.from_default, **bt)
        self.default_btn.pack(pady=2)
        tk.Button(side, text="Back to the saved outline", command=self.revert, **bt).pack(pady=2)
        tk.Button(side, text="Save both  (Ctrl+S)", command=self.save, bg="#2e7d32", fg="white",
                  activebackground="#388e3c", **bt).pack(pady=(14, 2))
        tk.Button(side, text="Close", command=self.close, **bt).pack(pady=2)
        self.status = tk.Label(side, font=("Helvetica", 11), wraplength=290, **txt)
        self.status.pack(fill="x", pady=(10, 0))

        c = self.canvas
        c.bind("<Button-1>", self.press)
        c.bind("<B1-Motion>", self.move)
        c.bind("<ButtonRelease-1>", self.release)
        c.bind("<Button-3>", self.remove)
        c.bind("<Motion>", self.hover)
        root.bind("<Control-z>", lambda e: self.undo())
        root.bind("<Control-s>", lambda e: self.save())
        root.bind("<Escape>", lambda e: self.close())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.set_mode()

    # ── the outline being edited ──────────────────────────────────────────────
    @property
    def poly(self):
        return self.polys[self.mode]

    @poly.setter
    def poly(self, value):
        self.polys[self.mode] = value

    def set_mode(self):
        self.mode = self.mode_var.get()
        self.help.config(text=AREAS[self.mode]["help"])
        self.default_btn.config(text=AREAS[self.mode]["default_label"])
        self.redraw()

    # ── coordinates ───────────────────────────────────────────────────────────
    @staticmethod
    def to_px(x, y):
        return (EXTENT["x_max"] - x) / RES - 0.5, (y - EXTENT["y_min"]) / RES - 0.5

    @staticmethod
    def to_xy(u, v):
        return EXTENT["x_max"] - (u + 0.5) * RES, EXTENT["y_min"] + (v + 0.5) * RES

    # ── fixed drawing ─────────────────────────────────────────────────────────
    def _draw_guides(self):
        c = self.canvas
        for x in np.arange(np.ceil(EXTENT["x_min"] * 10) / 10, EXTENT["x_max"] + 1e-9, 0.1):
            u, _ = self.to_px(x, 0)
            c.create_line(u, 0, u, self.h, fill="#5a5a5a", dash=(2, 4))
            c.create_text(u + 3, 4, text="x %.1f" % x, fill="#bdbdbd", anchor="nw", font=("Helvetica", 8))
        for y in np.arange(np.ceil(EXTENT["y_min"] * 10) / 10, EXTENT["y_max"] + 1e-9, 0.1):
            _, v = self.to_px(0, y)
            c.create_line(0, v, self.w, v, fill="#5a5a5a", dash=(2, 4))
            c.create_text(self.w - 3, v - 2, text="y %.1f" % y, fill="#bdbdbd", anchor="se", font=("Helvetica", 8))
        # where arm 1 can pick up a lost item (its reach), outlined
        u, v = np.meshgrid(np.arange(self.w), np.arange(self.h))
        X, Y = self.to_xy(u, v)
        r = np.hypot(X, Y)
        reach = ((X >= REACH["x_min"]) & (X <= REACH["x_max"]) & (Y >= REACH["y_min"])
                 & (Y <= REACH["y_max"]) & (r >= REACH["r_min"]) & (r <= REACH["r_max"]))
        cs, _ = cv2.findContours(reach.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for ct in cs:
            c.create_polygon(*ct.reshape(-1).tolist(), outline="#66bb6a", fill="", width=2)
        for name, poly in self.zones:
            pts = [self.to_px(*p) for p in poly]
            c.create_polygon(*[q for p in pts for q in p], outline="#e040fb", fill="", width=2)
            c.create_text(sum(p[0] for p in pts) / len(pts), max(p[1] for p in pts) - 10,
                          text=name, fill="#e040fb", font=("Helvetica", 9))
        u, v = self.to_px(0, 0)
        c.create_oval(u - 7, v - 7, u + 7, v + 7, fill="white", outline="")
        c.create_text(u, v + 16, text="arm 1", fill="white", font=("Helvetica", 9, "bold"))
        rect = [q for p in rect_polygon(INPUT_ZONE) for q in self.to_px(*p)]
        c.create_polygon(*rect, outline="#ffd54f", fill="", dash=(6, 4), width=1)

    # ── the outlines ──────────────────────────────────────────────────────────
    def redraw(self):
        c = self.canvas
        c.delete("zone")
        c.delete("rubber")
        for k, poly in self.polys.items():
            col = AREAS[k]["colour"]
            active = k == self.mode
            pts = [q for p in poly for q in self.to_px(*p)]
            if len(poly) >= 3:
                kw = dict(fill=col, stipple="gray12") if active and k == "input" else dict(fill="")
                c.create_polygon(*pts, outline=col, width=3 if active else 1,
                                 dash=() if active else (4, 3), tags="zone", **kw)
            elif len(poly) == 2:
                c.create_line(*pts, fill=col, width=2, tags="zone")
            if active:
                for i, p in enumerate(poly):
                    u, v = self.to_px(*p)
                    c.create_rectangle(u - 5, v - 5, u + 5, v + 5, fill=col, outline="black", tags="zone")
                    c.create_text(u + 9, v - 9, text=str(i + 1), fill=col,
                                  font=("Helvetica", 9, "bold"), tags="zone")
        lines = ["%s: %d corners" % (AREAS[self.mode]["title"], len(self.poly))]
        if len(self.poly) >= 3:
            a = 0.5 * abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1)
                              in zip(self.poly, self.poly[1:] + self.poly[:1])))
            xs, ys = [p[0] for p in self.poly], [p[1] for p in self.poly]
            lines.append("area %.3f m²" % a)
            lines.append("x %.3f … %.3f" % (min(xs), max(xs)))
            lines.append("y %.3f … %.3f" % (min(ys), max(ys)))
            if self._crosses(self.poly):
                lines.append("! edges cross: reorder the corners")
        for k in AREAS:
            state = ("not saved yet" if self.saved[k] is None else
                     "unsaved changes" if self.polys[k] != self.saved[k] else "saved")
            lines.append("%s: %s" % (AREAS[k]["title"], state))
        self.info.config(text="\n".join(lines))

    @staticmethod
    def _crosses(poly):
        n = len(poly)
        segs = [(poly[i], poly[(i + 1) % n]) for i in range(n)]

        def ccw(a, b, c):
            return (c[1] - a[1]) * (b[0] - a[0]) > (b[1] - a[1]) * (c[0] - a[0])
        for i in range(n):
            for j in range(i + 1, n):
                if abs(i - j) in (1, n - 1):
                    continue
                (a, b), (c, d) = segs[i], segs[j]
                if ccw(a, c, d) != ccw(b, c, d) and ccw(a, b, c) != ccw(a, b, d):
                    return True
        return False

    def _remember(self):
        self.history.append((self.mode, [list(p) for p in self.poly]))
        self.history = self.history[-200:]

    def _corner_at(self, u, v):
        for i, p in enumerate(self.poly):
            pu, pv = self.to_px(*p)
            if (pu - u) ** 2 + (pv - v) ** 2 <= GRAB_R ** 2:
                return i
        return None

    def _edge_at(self, u, v):
        n = len(self.poly)
        if n < 2:
            return None
        best = None
        for i in range(n if n >= 3 else 1):
            a, b = np.array(self.to_px(*self.poly[i])), np.array(self.to_px(*self.poly[(i + 1) % n]))
            ab = b - a
            t = np.clip(np.dot([u, v] - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
            d = np.hypot(*(a + t * ab - [u, v]))
            if d <= GRAB_R and (best is None or d < best[0]):
                best = (d, i + 1)
        return best[1] if best else None

    # ── mouse ─────────────────────────────────────────────────────────────────
    def press(self, e):
        i = self._corner_at(e.x, e.y)
        self._remember()
        if i is None:
            xy = list(self.to_xy(e.x, e.y))
            k = self._edge_at(e.x, e.y)
            if k is None:
                self.poly.append(xy)
                i = len(self.poly) - 1
            else:
                self.poly.insert(k, xy)
                i = k
        self.drag = i
        self.redraw()

    def move(self, e):
        if self.drag is not None:
            u, v = min(max(e.x, 0), self.w - 1), min(max(e.y, 0), self.h - 1)
            self.poly[self.drag] = list(self.to_xy(u, v))
            self.redraw()
        self.hover(e)

    def release(self, _e):
        self.drag = None

    def remove(self, e):
        i = self._corner_at(e.x, e.y)
        if i is not None:
            self._remember()
            del self.poly[i]
            self.redraw()

    def hover(self, e):
        x, y = self.to_xy(e.x, e.y)
        self.pos.config(text="x %+.3f   y %+.3f m" % (x, y))
        # Where the next click's corner would join the outline: from the last corner to the
        # mouse, and on to the first (the outline closes itself).
        c = self.canvas
        c.delete("rubber")
        if self.drag is not None or not self.poly or self._corner_at(e.x, e.y) is not None \
                or self._edge_at(e.x, e.y) is not None:
            return
        col = AREAS[self.mode]["colour"]
        u0, v0 = self.to_px(*self.poly[-1])
        c.create_line(u0, v0, e.x, e.y, fill=col, dash=(4, 3), width=2, tags="rubber")
        if len(self.poly) >= 2:
            u1, v1 = self.to_px(*self.poly[0])
            c.create_line(e.x, e.y, u1, v1, fill=col, dash=(2, 4), width=1, tags="rubber")

    # ── buttons ───────────────────────────────────────────────────────────────
    def undo(self):
        """Undo the last change to the outline being edited."""
        for i in range(len(self.history) - 1, -1, -1):
            if self.history[i][0] == self.mode:
                self.polys[self.mode] = self.history.pop(i)[1]
                self.redraw()
                return

    def clear(self):
        self._remember()
        self.poly = []
        self.redraw()

    def from_default(self):
        self._remember()
        self.poly = [list(p) for p in AREAS[self.mode]["default"]]
        self.redraw()

    def revert(self):
        if self.saved[self.mode] is None:
            self.status.config(text="%s has not been saved yet." % AREAS[self.mode]["title"],
                               fg="#ff8a80")
            return
        self._remember()
        self.poly = [list(p) for p in self.saved[self.mode]]
        self.redraw()

    def save(self):
        for k in AREAS:
            if len(self.polys[k]) < 3:
                self.status.config(text="%s needs at least 3 corners." % AREAS[k]["title"],
                                   fg="#ff8a80")
                return
            if self._crosses(self.polys[k]) and not messagebox.askyesno(
                    "Edges cross", "The %s outline's edges cross each other. Save anyway?"
                    % AREAS[k]["title"].lower()):
                return
        done = []
        for k in AREAS:
            doc = dict(marked=time.strftime("%Y-%m-%d %H:%M:%S"),
                       polygon=[[round(float(x), 4), round(float(y), 4)] for x, y in self.polys[k]])
            try:
                with open(self.paths[k], "w") as f:
                    f.write(AREAS[k]["header"])
                    yaml.safe_dump(doc, f, default_flow_style=None, sort_keys=False)
            except OSError as exc:
                self.status.config(text="Could not save %s: %s" % (self.paths[k], exc), fg="#ff8a80")
                return
            self.saved[k] = [list(p) for p in self.polys[k]]
            done.append(os.path.basename(self.paths[k]))
        self.status.config(text="Saved %s. The next full demo run uses them." % " and ".join(done),
                           fg="#a5d6a7")
        self.redraw()

    def close(self):
        if any(self.polys[k] != self.saved[k] for k in AREAS) and not messagebox.askyesno(
                "Unsaved changes", "Close without saving?"):
            return
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--live", action="store_true", help="take a new picture with the cameras (ROS)")
    ap.add_argument("--scene", help="saved frames to show (default: the empty-table reference)")
    ap.add_argument("--reference", default=REF_DIR, help="the empty-table reference pictures")
    ap.add_argument("--out", default=INPUT_ZONE_YAML, help="where to save the input zone")
    ap.add_argument("--table-out", default=TABLE_AREA_YAML, help="where to save the table outline")
    a = ap.parse_args()

    refs = load_frames(a.reference)
    if not refs:
        sys.exit("no empty-table pictures in %s" % a.reference)
    tm = TableMap(refs, bounds=REACH, table_area=MAP_RECT)
    frames = refs
    if a.live:
        import rospy
        from table_cameras import TableCameras
        rospy.init_node("input_zone_gui", anonymous=True, disable_signals=True)
        frames, err = TableCameras().grab(5)
        for n, e in err.items():
            print("%s: %s" % (n, e))
        if not frames:
            sys.exit("no camera gave a picture")
    elif a.scene:
        frames = load_frames(a.scene)
    picture = tm.stitched(frames, res=RES)

    root = tk.Tk()
    ZoneEditor(root, picture, dict(table=a.table_out, input=a.out), zones=list(tm.zones.values()))
    root.mainloop()


if __name__ == "__main__":
    main()
