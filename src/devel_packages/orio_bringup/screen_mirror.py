#!/usr/bin/env python3
"""View-only web mirror of this PC's screen, for showing the demo GUI on another PC.

It only reads the X display (screenshots) and streams them as MJPEG over HTTP. It sends
no input, touches no window and talks to no part of the robot stack, so running or
stopping it cannot affect the demo. Open http://<this-pc-ip>:8090 on the other PC.

    python3 screen_mirror.py                 # port 8090, 8 fps
    python3 screen_mirror.py --port 9000 --fps 5

The page offers the full screen or one window (ORIO Dashboard, ORIO Inventory, ...).
A window view crops the screen to where that window is, so whatever covers it on this
PC also shows in the mirror.
"""
import argparse
import io
import re
import socketserver
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

from PIL import ImageGrab

VIEWS = [
    ("screen", "Full screen", None),
    ("dashboard", "Dashboard", "ORIO Dashboard"),
    ("inventory", "Inventory", "ORIO Inventory"),
    ("recovery", "Recovery", "Human Recovery"),
]

# xwininfo -root -tree line: 0x3a00007 "ORIO Dashboard": ("tk" "Tk")  1200x800+0+0  +60+40
TREE_LINE = re.compile(r'0x[0-9a-f]+ "(.*)":.*?\s(\d+)x(\d+)[+-]-?\d+[+-]-?\d+\s+\+?(-?\d+)\+?(-?\d+)')

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ORIO Live</title>
<style>
  html,body{margin:0;height:100%%;background:#000;color:#ddd;font:14px system-ui,sans-serif}
  nav{position:fixed;top:0;left:0;right:0;display:flex;gap:6px;padding:6px;background:rgba(0,0,0,.6);
      opacity:0;transition:opacity .3s;z-index:2}
  body:hover nav{opacity:1}
  nav a{color:#ddd;text-decoration:none;padding:4px 10px;border:1px solid #444;border-radius:4px}
  nav a.on{background:#ddd;color:#000}
  img{display:block;width:100vw;height:100vh;object-fit:contain}
</style></head>
<body><nav>%s<a href="#" onclick="document.documentElement.requestFullscreen();return false">Fullscreen</a></nav>
<img src="/stream?view=%s" alt="live mirror"></body></html>"""


def find_window(title_part, display):
    """(x, y, w, h) of the largest visible window whose title contains title_part."""
    try:
        out = subprocess.run(["xwininfo", "-root", "-tree", "-display", display],
                             capture_output=True, text=True, timeout=2).stdout
    except Exception:
        return None
    best = None
    for m in TREE_LINE.finditer(out):
        title, w, h, x, y = m.group(1), *map(int, m.groups()[1:])
        if title_part.lower() in title.lower() and w > 50 and h > 50:
            if best is None or w * h > best[2] * best[3]:
                best = (x, y, w, h)
    return best


class Capturer:
    """One capture loop per view, shared by every viewer of that view."""

    def __init__(self, display, fps, quality, max_width):
        self.display, self.period = display, 1.0 / fps
        self.quality, self.max_width = quality, max_width
        self.frames, self.conds, self.users = {}, {}, {}
        self.lock = threading.Lock()

    def subscribe(self, key):
        with self.lock:
            self.users[key] = self.users.get(key, 0) + 1
            if key not in self.conds:
                self.conds[key] = threading.Condition()
                threading.Thread(target=self._loop, args=(key,), daemon=True).start()
            return self.conds[key]

    def unsubscribe(self, key):
        with self.lock:
            self.users[key] -= 1

    def _loop(self, key):
        title = dict((k, t) for k, _, t in VIEWS)[key]
        bbox, bbox_at = None, 0.0
        while True:
            with self.lock:
                if self.users[key] <= 0:
                    del self.conds[key], self.users[key]
                    self.frames.pop(key, None)
                    return
            t0 = time.time()
            if title and t0 - bbox_at > 1.0:          # follow the window as it moves
                win = find_window(title, self.display)
                bbox = (win[0], win[1], win[0] + win[2], win[1] + win[3]) if win else None
                bbox_at = t0
            try:
                img = ImageGrab.grab(bbox=bbox, xdisplay=self.display)
                if self.max_width and img.width > self.max_width:
                    img = img.resize((self.max_width, img.height * self.max_width // img.width))
                buf = io.BytesIO()
                img.convert("RGB").save(buf, "JPEG", quality=self.quality)
                cond = self.conds[key]
                with cond:
                    self.frames[key] = buf.getvalue()
                    cond.notify_all()
            except Exception as e:
                print("capture failed: %s" % e, flush=True)
            time.sleep(max(0.0, self.period - (time.time() - t0)))


def make_handler(cap):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            url = urlparse(self.path)
            view = parse_qs(url.query).get("view", ["screen"])[0]
            if view not in {k for k, _, _ in VIEWS}:
                view = "screen"
            if url.path == "/":
                nav = "".join('<a href="/?view=%s"%s>%s</a>' % (k, ' class="on"' if k == view else "", n)
                              for k, n, _ in VIEWS)
                body = (PAGE % (nav, view)).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif url.path == "/stream":
                self._stream(view)
            else:
                self.send_error(404)

        def _stream(self, view):
            self.send_response(200)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            cond = cap.subscribe(view)
            last = None
            try:
                while True:
                    with cond:
                        cond.wait_for(lambda: cap.frames.get(view) not in (None, last), timeout=5)
                    frame = cap.frames.get(view)
                    if frame is None or frame is last:
                        continue
                    last = frame
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                     % len(frame) + frame + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                cap.unsubscribe(view)

    return Handler


class Server(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--fps", type=float, default=8)
    ap.add_argument("--quality", type=int, default=80, help="JPEG quality (1-95)")
    ap.add_argument("--max-width", type=int, default=1920, help="downscale wider frames to this")
    ap.add_argument("--display", default=":1")
    a = ap.parse_args()
    cap = Capturer(a.display, a.fps, a.quality, a.max_width)
    srv = Server(("0.0.0.0", a.port), make_handler(cap))
    ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
    print("Mirroring display %s (view only). Open one of:" % a.display)
    for ip in ips:
        if ":" not in ip and not ip.startswith("172.17."):
            print("  http://%s:%d" % (ip, a.port))
    print("Ctrl-C to stop.", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
