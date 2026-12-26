#!/usr/bin/env python3
"""The bridge: the machine that has the camera and the network to the arm.

    python3 robotBridge.py --camera /dev/video0 --arm http://192.168.4.1 --port 8090

It answers to an agent running somewhere the camera and the arm cannot be reached, which is what lets the agent
be developed in one place while it drives a robot in another.  Three things it does:

    GET  /frame          the most recent camera frame, as jpeg, in memory
    GET  /status         what the bridge can see right now
    ANY  /arm/<path>     the same request, forwarded to the arm

WHAT IS NOT HERE.  **No image ever touches the disk.**  The frame is held in memory and served from memory, and
the log records the size and the age of a frame and never the frame -- a log of requests is a log of what was
asked, and a directory of photographs is a different thing that nobody asked for.

WHY THE LAST FRAME IS CACHED.  The camera is read on its own clock, continuously, and a request takes the newest
frame that exists.  Reading the camera inside the request would mean every caller waits for a sensor that has
already decided what it saw, and two callers asking at once would fight over one device.  The frame carries its
own age, so a caller can see whether what it is looking at is now or a second ago -- a stale picture presented
as a live one is the same mistake twice, and the age is what tells them apart.
"""

import argparse
import collections
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

try:
    import cv2
except Exception:
    cv2 = None

try:
    import numpy as np
except Exception:
    np = None

try:
    import requests
except Exception:
    requests = None

JPEG_QUALITY = 90
ARM_TIMEOUT = 20


class FrameStore:
    """The newest frame, and the clock that says how old it is."""

    def __init__(self, width=640, height=480, fps=15.0):
        self.lock = threading.Lock()
        self.jpeg = None
        self.seq = 0
        self.at = 0.0
        self.dropped = 0
        self.frames = 0
        self.errors = 0
        self.width = width
        self.height = height
        self.period = 1.0 / fps if fps > 0 else 0.05
        self.times = collections.deque(maxlen=30)      # when the last frames arrived, for a rate that is now

    def rate(self):
        """Frames per second over the last few, not over the whole run -- a camera that starts fast and stops is
           reported honestly by the recent rate and flatteringly by the average."""
        with self.lock:
            t = list(self.times)
        if len(t) < 2:
            return 0.0
        span = t[-1] - t[0]
        return (len(t) - 1) / span if span > 0 else 0.0

    def put(self, image):
        ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
        if not ok:
            self.errors += 1
            return
        with self.lock:
            self.jpeg = buf.tobytes()
            self.seq += 1
            self.frames += 1
            self.at = time.time()
            self.times.append(self.at)

    def take(self):
        """Returns (jpeg bytes, sequence, age in seconds).  Age is measured here so the answer is honest even
        when the camera has died and the last frame is a minute old."""
        with self.lock:
            if self.jpeg is None:
                return None, self.seq, None
            return self.jpeg, self.seq, time.time() - self.at


class Bridge:
    def __init__(self, camera, arm, log, width=640, height=480, fps=15.0):
        self.store = FrameStore(width, height, fps)
        self.arm = arm.rstrip("/") if arm else ""
        self.log = log
        self.t0 = time.time()
        self.stopper = threading.Event()
        self.requests = 0
        self.proxied = 0
        self.camera_wanted = camera
        self.camera_ok = False
        self.probe_every = 0.0
        self.ui_last_draw = 0.0        # when the window was last drawn, so "is a window open" is answerable
        self.ui_gap = UI_HZ           # the interval between draws, so the first report is a real rate
        self.arm_probe = None          # {"note": ..., "at": ...}
        self.arm_lock = threading.Lock()

    # ── the camera ──
    def camera_thread(self):
        cap = None
        if self.camera_wanted:
            try:
                cap = cv2.VideoCapture(self.camera_wanted)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.store.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.store.height)
                self.camera_ok = cap.isOpened()
                if not self.camera_ok:
                    self.log("CAMERA", "%s will not open -- the bridge serves without a picture"
                             % self.camera_wanted)
            except Exception as e:
                self.camera_ok = False
                self.log("CAMERA", "%s: %s" % (self.camera_wanted, e))
        else:
            self.log("CAMERA", "no --camera given -- /frame will answer that there is none")
        if cap is None or not self.camera_ok:
            return
        self.log("CAMERA", "reading %s at %dx%d" % (self.camera_wanted, self.store.width, self.store.height))
        next_at = time.time()
        while not self.stopper.is_set():
            try:
                ok, frame = cap.read()
            except Exception as e:
                self.store.errors += 1
                self.log("CAMERA", "read failed: %s" % e)
                ok = False
            if ok:
                self.store.put(frame)
            else:
                self.store.dropped += 1
            now = time.time()
            next_at += self.store.period
            wait = next_at - now
            if wait < 0:
                # Behind schedule.  Falling behind by sleeping would compound, so the clock is reset to now:
                # the camera is read as fast as it can go and the store holds whatever the newest read gave.
                next_at = now
            elif wait > 0:
                self.stopper.wait(wait)
        try:
            cap.release()
        except Exception:
            pass

    # ── the arm ──
    def proxy(self, path, method, body, ctype):
        if not self.arm:
            return 502, "application/json", b'{"error":"the bridge was not given an --arm"}'
        url = self.arm + path
        self.proxied += 1
        if requests is None:
            return 502, "application/json", b'{"error":"requests is not installed on the bridge"}'
        try:
            r = requests.request(method, url, data=body, timeout=ARM_TIMEOUT,
                                 headers={"Content-Type": ctype} if body else None)
            return r.status_code, r.headers.get("Content-Type", "application/json"), r.content
        except Exception as e:
            return 502, "application/json", json.dumps(
                {"error": "cannot reach the arm at %s: %s" % (url, e)}).encode("utf-8")

    def probe_thread(self):
        """Ask the arm where it is, every so often, so the picture window can say whether the chain is up.

           Off unless asked for: a poll of a moving arm is a request the arm did not expect, and this one is
           light but it is not free."""
        if not self.probe_every or not self.arm or requests is None:
            return
        while not self.stopper.is_set():
            try:
                r = requests.get(self.arm + "/moveStatus", timeout=5)
                d = r.json()
                note = "up, %s" % ("moving" if d.get("moving") else "idle")
            except Exception as e:
                note = "unreachable: %s" % e
            with self.arm_lock:
                # The note and the moment it was taken, so the age is computed when it is read rather than
                # written as a number that is already old by the time anyone looks at it.
                self.arm_probe = {"note": note, "at": time.time()}
            self.stopper.wait(self.probe_every)

    def probe_text(self):
        with self.arm_lock:
            p = self.arm_probe
            if not p:
                return "not checked" if self.probe_every else "not asked"
            return "%s (%.0fs ago)" % (p["note"], time.time() - p["at"])

    def health(self):
        jpeg, seq, age = self.store.take()
        return {
            "bridge": "robotBridge",
            "uptime_s": round(time.time() - self.t0, 1),
            "camera": self.camera_wanted or None,
            "camera_ok": self.camera_ok,
            "frame_seq": seq,
            "frame_age_s": round(age, 2) if age is not None else None,
            "frame_bytes": len(jpeg) if jpeg else 0,
            "frames_read": self.store.frames,
            "frames_per_s": round(self.store.rate(), 1),
            "arm_last_check": self.probe_text(),
            # Whether a window is open cannot be told from the picture it serves -- the picture is clean either
            # way, which is the point.  So the bridge says, and the question "was the annotation on when I
            # looked?" stops being a guess.
            "ui_window": ("drawing (%.1f/s)" % (1.0 / max(1e-6, self.ui_gap))
                          if self.ui_last_draw and time.time() - self.ui_last_draw < 2.0 else "not open"),
            "read_errors": self.store.errors + self.store.dropped,
            "arm": self.arm or None,
            "requests": self.requests,
        }

    def start(self, host, port):
        server = ThreadingHTTPServer((host, port), _Handler)
        server.bridge = self
        threading.Thread(target=server.serve_forever, name="http", daemon=True).start()
        self.log("LISTEN", "http://%s:%d -- /frame, /status, /arm/*" % (host, port))
        return server


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        pass                      # the bridge keeps its own log, and this one is not shaped for it

    def _send(self, code, ctype, body, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        for k, v in (extra or {}).items():
            self.send_header(k, str(v))
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _note(self, code, note, extra_bytes=0):
        b = self.server.bridge
        b.requests += 1
        b.log("HTTP", "%s %s -> %d %s%s" % (self.command, self.path, code, note,
                                            "" if not extra_bytes else " (%d B)" % extra_bytes))

    def do_GET(self):
        self._handle(None)

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        self._handle(self.rfile.read(n) if n else b"")

    def do_HEAD(self):
        self._handle(None)

    def _handle(self, body):
        b = self.server.bridge
        t0 = time.time()
        parsed = urlparse(self.path)
        path = parsed.path.rstrip("/") or "/"

        if path in ("/", "/status", "/health"):
            payload = json.dumps(b.health(), indent=2).encode("utf-8")
            self._send(200, "application/json", payload)
            self._note(200, "status")
            return

        if path == "/frame":
            jpeg, seq, age = b.store.take()
            if jpeg is None:
                self._send(503, "application/json",
                           json.dumps({"error": "no frame yet -- the camera is not running or not open"}).encode())
                self._note(503, "frame: no frame yet")
                return
            # The age is in the answer.  A caller that cannot tell a live picture from one taken a minute ago
            # will treat a dead camera as a scene that has not changed.
            self._send(200, "image/jpeg", jpeg, {"X-Frame-Seq": seq, "X-Age-Ms": int(age * 1000)})
            self._note(200, "frame seq %d age %.2fs" % (seq, age), len(jpeg))
            return

        if path.startswith("/arm"):
            sub = parsed.path[len("/arm"):] or "/"
            code, ctype, payload = b.proxy(sub, self.command, body,
                                          self.headers.get("Content-Type") or "text/plain")
            self._send(code, ctype, payload)
            self._note(code, "proxy /arm%s" % sub, len(payload))
            return

        self._send(404, "application/json",
                   json.dumps({"error": "no such path: %s" % path,
                               "routes": ["GET /frame", "GET /status", "ANY /arm/<path>"]}).encode())
        self._note(404, "unknown path")


class Ui:
    """The live picture, on the machine that has the camera -- which is the only place a camera can be checked.

       The capture runs on its own thread and this runs on the main one, because OpenCV pumps a window only from
       the thread that created it: drawn from a background thread it appears once and then never again, which
       looks exactly like a camera that has stopped and is the wrong thing to conclude while positioning one.

       The window is annotated and the stored frame is not.  What the model is shown has no text burned across
       it, because a label over the scene is a thing the model then has to look past."""

    WINDOW = "robotBridge -- the camera"

    def __init__(self, bridge):
        self.bridge = bridge
        self.shown = False

    def run(self):
        b = self.bridge
        if cv2 is None or np is None:
            print("[ui] OpenCV is not installed -- the bridge serves without a picture")
            while not b.stopper.is_set():
                b.stopper.wait(1.0)
            return
        next_at = time.time()
        try:
            while not b.stopper.is_set():
                jpeg, seq, age = b.store.take()
                if jpeg is None:
                    b.stopper.wait(0.2)
                    continue
                img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    b.stopper.wait(0.2)
                    continue
                self.draw(img, seq, age)
                # The annotation lands on the decoded copy.  The bytes the store holds are what /frame serves and
                # what the model is shown, and nothing here writes to them -- a person positioning the camera and
                # a model reading the scene are looking at the same picture, one of them with a strip under it.
                now = time.time()
                b.ui_gap = now - b.ui_last_draw if b.ui_last_draw else b.ui_gap
                b.ui_last_draw = now
                cv2.imshow(self.WINDOW, img)
                # Escape closes the window and the bridge carries on serving: the picture is for the person
                # positioning the camera, and the agent may well be mid-task.
                if cv2.waitKey(1) == 27:
                    print("[ui] the window was closed -- the bridge keeps serving; run it again with --show-ui "
                          "to see it")
                    return
                now = time.time()
                next_at += UI_HZ
                if next_at < now:
                    next_at = now
                else:
                    b.stopper.wait(next_at - now)
        except Exception as e:
            print("[ui] the window stopped: %s" % e)
        finally:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass

    def draw(self, img, seq, age):
        """A strip along the bottom: what the camera is doing and whether the arm is answering."""
        b = self.bridge
        h, w = img.shape[:2]
        bar = max(24, h // 20)
        cv2.rectangle(img, (0, h - bar), (w, h), (0, 0, 0), -1)
        probe = b.probe_text()
        text = "seq %d   age %s   %.1f/s   errors %d   %s   arm %s" % (
            seq, ("%.0f ms" % (age * 1000)) if age is not None else "?", b.store.rate(),
            b.store.errors + b.store.dropped, probe, b.arm.split("//")[-1] or "?")
        cv2.putText(img, text, (8, h - bar // 2 + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


UI_HZ = 1.0 / 30.0


def main():
    ap = argparse.ArgumentParser(description="Camera and arm bridge, for an agent that cannot reach either")
    ap.add_argument("--camera", default=os.environ.get("BRIDGE_CAMERA", ""),
                    help="video device, e.g. /dev/video0; empty means serve no picture")
    ap.add_argument("--arm", default=os.environ.get("BRIDGE_ARM", ""),
                    help="the arm's base, e.g. http://192.168.4.1")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=int(os.environ.get("BRIDGE_PORT", "8090")))
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--log", default=None, help="request log; default bridgeLog-<timestamp>.txt")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--show-ui", action="store_true",
                    help="show the live camera, so the camera can be positioned while it is being positioned")
    ap.add_argument("--probe-arm", type=float, default=0.0, metavar="SECONDS",
                    help="ask the arm where it is this often, and say so in the window; 0 means never")
    args = ap.parse_args()

    stamp = time.strftime("%Y%m%d-%H%M%S")
    logpath = args.log or "bridgeLog-%s.txt" % stamp
    try:
        logf = open(logpath, "a", encoding="utf-8", buffering=1)
    except OSError as e:
        print("cannot open %s: %s" % (logpath, e))
        return 1

    t0 = time.time()

    def log(tag, text):
        if not args.quiet:
            print("[%s] %s" % (tag.lower(), text), flush=True)
        logf.write("%8.3fs  %-9s %s\n" % (time.time() - t0, tag, text))

    if cv2 is None:
        print("OpenCV is not installed: the bridge can proxy to the arm but /frame will have nothing to serve")
    log("START", "bridge on port %d, camera %r, arm %r" % (args.port, args.camera, args.arm))
    log("START", "images are held in memory and never written; this file records requests only")

    bridge = Bridge(args.camera, args.arm, log, args.width, args.height, args.fps)
    if cv2 is not None and args.camera:
        threading.Thread(target=bridge.camera_thread, name="camera", daemon=True).start()
    if args.probe_arm > 0:
        bridge.probe_every = args.probe_arm
        threading.Thread(target=bridge.probe_thread, name="probe", daemon=True).start()
        log("PROBE", "asking the arm every %.0f s" % args.probe_arm)
    server = bridge.start(args.host, args.port)

    print()
    print("bridge  http://%s:%d" % (args.host, args.port))
    print("        GET  /frame      the newest camera frame")
    print("        GET  /status     what the bridge sees")
    print("        ANY  /arm/<path>  forwarded to %s" % (bridge.arm or "no arm configured"))
    print()
    print("log     %s" % logpath)
    print()
    ui = Ui(bridge) if args.show_ui else None
    try:
        if ui is not None:
            # The window is drawn here, on the main thread.  Ctrl-C still stops the bridge.
            ui.run()
        else:
            while not bridge.stopper.is_set():
                bridge.stopper.wait(1.0)
    except KeyboardInterrupt:
        pass
    print("shutting down")
    bridge.stopper.set()
    server.shutdown()
    logf.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())