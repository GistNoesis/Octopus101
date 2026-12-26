#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""robotArmAgent.py -- ask a llama.cpp server to drive an SO-101 arm, from the terminal.

    ./robotArmAgent.py --camera /dev/video0 --robotarm-ip 192.168.4.1 --show-ui

The arm is reached over its own web interface: POST /goto walks it to a pose and GET /moveStatus says where it
is.  The tools are registered with the server rather than spelled out in the prompt, so the answer comes back
as a tool call and not as a sentence to be parsed -- a model asked to print a protocol prints prose, and a
harness that has to guess which of its own rules the model ignored is a harness that fails quietly.

Three threads, and the split is the point:
  - capture reads the camera continuously, so the picture is the picture and not whatever the last request
    happened to catch;
  - the viewer redraws on its own clock, so --show-ui is live rather than one frame per turn;
  - the terminal drives the conversation and blocks on nothing.
"""

import argparse
import base64
import json
import os
import threading
import time
import urllib.error
import urllib.request

DEFAULT_LLM = "http://megabeast:8080"
DEFAULT_ROBOT_IP = "192.168.4.1"      # the arm's own address when it is the access point
DEFAULT_MODEL = "model"
SHOT_DIR = "shots"
MAX_TOOL_ROUNDS = 8                   # a turn that keeps calling tools is a turn that is not answering
VIEW_HZ = 30.0

# ═══════════════════════════════════════════════════════════════════════════════════════════════════════
#  The tools, as the server registers them
# ═══════════════════════════════════════════════════════════════════════════════════════════════════════

POS_PROPERTIES = {
    "x": {"type": "number", "description": "position along x, in metres"},
    "y": {"type": "number", "description": "position along y, in metres"},
    "z": {"type": "number", "description": "position along z, in metres"},
}
JOINT_PROPERTIES = {("_%d" % i): {"type": "number", "description": "joint %d in radians" % i}
                    for i in range(6)}

TOOLS = [
    {"type": "function", "function": {
        "name": "goto",
        "description": ("Walk the arm to a pose. Either six joints in radians (_0 to _5), or a position with "
                        "the two wrist angles: x, y, z with _3 and _4. Leave _3 and _4 out and they are taken "
                        "from where the arm is. The arm refuses a pose it cannot reach rather than bending it."),
        "parameters": {"type": "object",
                       "properties": {**POS_PROPERTIES, **JOINT_PROPERTIES},
                       "required": []},
    }},
    {"type": "function", "function": {
        "name": "moveStatus",
        "description": ("Where the arm is: the joints in radians and in servo counts, the tip position, the "
                        "speed of each joint, and whether it is still travelling to the last pose."),
        "parameters": {"type": "object", "properties": {}, "required": []},
    }},
    {"type": "function", "function": {
        "name": "camera",
        "description": "Take a picture from the webcam and look at it.",
        "parameters": {"type": "object",
                       "properties": {"note": {"type": "string", "description": "what you are looking for"}},
                       "required": []},
    }},
]


# ═══════════════════════════════════════════════════════════════════════════════════════════════════════
#  The arm
# ═══════════════════════════════════════════════════════════════════════════════════════════════════════

class RobotArm:
    """The arm's three verbs.  Nothing else is exposed and nothing else is wanted."""

    def __init__(self, ip, timeout=15.0):
        self.base = "http://" + ip.strip().rstrip("/")
        self.timeout = timeout

    @staticmethod
    def pose_body(pose):
        """The pose, spelled the way the arm's scanner reads it: bare keys, no quotes.

           A json library puts quotes round the keys and the arm reads a quoted key as a name that starts with
           a quote.  The translation lives here, at the edge that knows both spellings, rather than in the
           firmware: the arm has clients other than this one."""
        parts = []
        for k, v in pose.items():
            parts.append("%s:%s" % (k, repr(float(v)) if isinstance(v, float) else str(v)))
        return "{" + ",".join(parts) + "}"

    def _request(self, path, body=None, raw=False, ctype="application/json"):
        data = body.encode("utf-8") if body is not None else None
        req = urllib.request.Request(self.base + path, data=data,
                                     headers={"Content-Type": ctype} if data else {})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            raw_body = e.read().decode("utf-8", "replace")
            try:
                return json.loads(raw_body)
            except ValueError:
                return {"error": "the arm answered %d with something that is not json: %s" % (e.code, raw_body[:200])}
        except (urllib.error.URLError, OSError) as e:
            return {"error": "cannot reach the arm at %s: %s" % (self.base, e)}

    def goto(self, pose):
        return self._request("/goto", self.pose_body(pose), raw=True, ctype="text/plain")

    def move_status(self):
        return self._request("/moveStatus")


# ═══════════════════════════════════════════════════════════════════════════════════════════════════════
#  The camera: one thread reading, everybody taking the latest frame
# ═══════════════════════════════════════════════════════════════════════════════════════════════════════

class Camera:
    def __init__(self, source, shots_dir=SHOT_DIR, max_side=512):
        self.source = source
        self.shots_dir = shots_dir
        self.max_side = max_side
        self.cap = None
        self.error = None
        self.lock = threading.Lock()
        self.latest = None
        self.last_sent = None
        self.frames = 0
        self.running = False
        if not source:
            self.error = "no --camera given"
            return
        try:
            import cv2
        except ImportError:
            self.error = "OpenCV is not installed, and it is what reads the camera"
            return
        self.cv2 = cv2
        # A bare number is a device index rather than a name, and cv2 tells the two apart by type.
        src = int(source) if str(source).isdigit() else source
        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            self.error = "cannot open the camera %r" % (source,)
            self.cap = None
            return
        self.running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        """Read continuously.  A camera that is read on demand gives whatever the last request caught, and a
           grab that blocks in the middle of a move is the wrong time to block."""
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.lock:
                self.latest = frame
                self.frames += 1

    def peek(self):
        with self.lock:
            return None if self.latest is None else self.latest.copy()

    def note(self):
        return self.error

    def snapshot(self, note=""):
        """Take the frame, write it down, and encode it for the model.

           The picture goes back to the server as an image, because the endpoint takes them and the model this
           is pointed at can see.  The file is still written, for the person at the terminal rather than for
           the model."""
        if self.cap is None:
            return {"error": self.error or "the camera is not available"}
        cv2 = self.cv2
        frame = self.peek()
        if frame is None:
            return {"error": "the camera has not produced a frame yet"}
        os.makedirs(self.shots_dir, exist_ok=True)
        path = os.path.join(self.shots_dir, time.strftime("shot_%Y%m%d_%H%M%S.jpg"))
        cv2.imwrite(path, frame)
        with self.lock:
            self.last_sent = frame.copy()
        h, w = frame.shape[:2]
        small = frame
        if max(h, w) > self.max_side:
            k = self.max_side / float(max(h, w))
            small = cv2.resize(frame, (int(w * k), int(h * k)))
        ok, buf = cv2.imencode(".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok:
            return {"error": "the frame could not be encoded"}
        return {
            "file": path,
            "width": w,
            "height": h,
            "sent_to_model_as": "jpeg %dx%d" % (small.shape[1], small.shape[0]),
            "note": note,
            "_image_b64": base64.b64encode(buf).decode("ascii"),
        }

    def stop(self):
        self.running = False
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass


class Viewer:
    """The windows, drawn from the thread that owns them.

       Putting imshow in its own thread is what was tried first and it does not work: OpenCV's highgui keeps
       one event loop per process and a window is only pumped from the thread that created it, so a window
       drawn from a background thread appears -- once, then never again.  A picture that updates once is not
       a live picture and looks exactly like a camera that has stopped.

       So the drawing is here and the loop is in the main thread, and the conversation moved to a worker
       instead.  Escape closes the windows."""

    def __init__(self, camera):
        self.camera = camera
        self.on = False
        self.running = True
        try:
            import cv2
        except ImportError:
            print("[ui] OpenCV is not installed -- the agent runs without the picture")
            return
        self.cv2 = cv2
        try:
            cv2.namedWindow("arm: live")
            cv2.namedWindow("arm: last sent")
        except Exception as e:
            print("[ui] cannot open a window: %s -- the agent runs without the picture" % e)
            return
        self.on = True

    def tick(self):
        """One refresh.  Called from the main thread, as often as it can be."""
        if not self.on:
            return False
        cv2 = self.cv2
        live = self.camera.peek()
        with self.camera.lock:
            sent = None if self.camera.last_sent is None else self.camera.last_sent.copy()
        if live is not None:
            cv2.imshow("arm: live", live)
        if sent is not None:
            cv2.imshow("arm: last sent", sent)
        key = cv2.waitKey(1) & 0xFF
        if key == 27:                       # escape
            self.on = False
            return False
        return self.running

    def stop(self):
        self.running = False
        if self.on:
            try:
                self.cv2.destroyAllWindows()
            except Exception:
                pass


# ═══════════════════════════════════════════════════════════════════════════════════════════════════════
#  The server
# ═══════════════════════════════════════════════════════════════════════════════════════════════════════

# The frame, in the terms the operator uses.  Everything here that is not marked as an inference was read off
# the arm or stated by the person who runs it; the two that are inferences say so, because a prompt that
# states a guess as a fact teaches the model to guess too.
SYSTEM = """You drive a six-joint robot arm called SO-101 from a terminal.

Use the tools: goto walks the arm to a pose, moveStatus says where it is and whether it is still moving,
camera lets you look at the workspace.

THE JOINTS.  Six of them, all in radians, numbered _0 to _5.  These are the limits the arm enforces; a value
outside is pulled back to the limit rather than refused.

  _0  base, swings the arm left and right       -1.920 .. +1.920
  _1  shoulder                                   -1.745 .. +1.745
  _2  elbow                                      -1.690 .. +1.690
  _3  wrist pitch                                -1.658 .. +1.658
  _4  wrist roll (the long one)                  -2.744 .. +2.841
  _5  the gripper                                -0.175 .. +1.745

_5 IS THE GRIPPER, and it is part of goto: the last number in the pose opens and closes it.  0.5 rad is open
-- the operator confirmed that.  Smaller closes it.  The exact closed value has not been confirmed, so if a
grasp needs it, ask rather than assume.

ZERO IS HOME.  All six at 0 is the arm's home pose, and it is where the arm starts: the tip is at about
x 0.395, y -0.001, z 0.219 there.

THE POSITION, for the other spelling of goto.  x, y and z are in metres and describe the tip -- the end of the
fixed finger, taken as the end of the jaw.  The table is the plane z = 0, so z is the height of the tip above
the table, and it cannot go below 0 to reach something on it: the tip stops above the table, and grasping an
object means coming down to it and closing _5, not putting the tip on the table.

  _3 and _4 may be left out of a position and they are then taken from where the arm is.

WHAT THE CAMERA CANNOT TELL YOU.  The webcam is a separate camera, mounted somewhere in the room, and it is
NOT calibrated against the arm's frame.  You cannot turn a position in the picture into an x, y, z.  You can
see whether a grasp looks right, and you can see the arm move -- that is what it is for.  Do not invent a
conversion, and do not claim to have aimed by looking.

HOW A MOVE BEHAVES.  goto is accepted immediately and the arm walks toward the pose in steps, so a pose further
than a short reach takes several seconds.  moveStatus after a goto tells you whether it is still travelling or
has stopped, how far it stopped from the pose, and whether that was inside the 0.2 rad tolerance.

RULES
  - A pose the arm cannot reach is refused with a reason.  Do not nudge it toward what you wanted; report it.
  - Never invent a joint angle you have not been given.  If you need the arm's position, ask for moveStatus.
  - Keep going only while each step is adding information.  A turn that calls eight tools is not answering.
  - Answer in words when there is nothing left to do, and reply in the language the person writes in."""


class Llm:
    """The OpenAI-compatible endpoint llama.cpp serves.  Tools are registered here, so the answer comes back
       as a tool call with arguments and an id, rather than as a sentence the harness has to interpret."""

    def __init__(self, address, model=DEFAULT_MODEL, timeout=180.0):
        self.address = address.rstrip("/")
        self.model = model
        self.timeout = timeout
        self.requests = 0

    def chat(self, messages):
        payload = json.dumps({
            "model": self.model,
            "messages": messages,
            "tools": TOOLS,
            "tool_choice": "auto",
            "stream": False,
            "temperature": 0.2,
            "max_tokens": 1024,
        }).encode("utf-8")
        req = urllib.request.Request(self.address + "/v1/chat/completions", data=payload,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                data = json.loads(r.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            return {"error": "the server answered %d: %s" % (e.code, e.read().decode("utf-8", "replace")[:300])}
        except (urllib.error.URLError, OSError) as e:
            return {"error": "cannot reach the server at %s: %s" % (self.address, e)}
        self.requests += 1
        choices = data.get("choices") or []
        if not choices:
            return {"error": "the server sent no choices: %s" % json.dumps(data)[:300]}
        return choices[0].get("message") or {}


def parse_text_reply(text):
    """The fallback, for a server or a model that answers in prose instead of calling a tool.

       It exists because a harness that only understands one shape of answer stops working the moment the model
       changes, and the failure looks like the arm being broken rather than the model being chatty."""
    for raw in (text or "").splitlines():
        line = raw.strip()
        up = line.upper()
        if up.startswith("TOOL"):
            name, _, argtext = line[4:].strip().partition(" ")
            argtext = argtext.strip().strip("`").strip() or "{}"
            try:
                return {"name": name.strip().lower(), "args": json.loads(argtext), "id": "text"}
            except ValueError:
                return {"bad": name, "text": argtext}
        if up.startswith("FINAL"):
            return {"final": line[5:].strip() or text.strip()}
    return {"final": (text or "").strip()}


# ═══════════════════════════════════════════════════════════════════════════════════════════════════════
#  The agent
# ═══════════════════════════════════════════════════════════════════════════════════════════════════════

class Agent:
    def __init__(self, arm, camera, llm, confirm=False, verbose=True, history_limit=40):
        self.arm = arm
        self.camera = camera
        self.llm = llm
        self.confirm = confirm
        self.verbose = verbose
        self.history = [{"role": "system", "content": SYSTEM}]
        self.history_limit = history_limit
        self.turns = 0

    def say(self, *a):
        if self.verbose:
            print(*a)

    # ── the tools ─────────────────────────────────────────────────────────────────────────────────
    def run_tool(self, name, args):
        # The name is lowercased before it is matched.  The tool is registered as moveStatus and the model
        # sends it back that way, so a test written against the lowercase spelling passes and the arm refuses
        # the real one -- the fault is in the match, not in the tool.
        name = (name or "").strip().lower()
        if name in ("goto", "go_to"):
            return self.tool_goto(args)
        if name in ("movestatus", "move_status", "status"):
            self.say("[agent] moveStatus")
            return self.arm.move_status()
        if name == "camera":
            note = args.get("note", "") if isinstance(args, dict) else ""
            self.say("[agent] camera %s" % (note or ""))
            return self.camera.snapshot(note)
        return {"error": "there is no tool called %s -- the tools are goto, moveStatus and camera" % name}

    def tool_goto(self, args):
        if not isinstance(args, dict):
            return {"error": "goto takes a json object, got %s" % type(args).__name__}
        allowed = set(POS_PROPERTIES) | set(JOINT_PROPERTIES)
        extra = [k for k in args if k not in allowed]
        if extra:
            return {"error": "goto does not understand %s -- it takes x, y, z and _0 to _5" % ", ".join(extra)}
        if not args:
            return {"error": "goto was given no pose"}
        if self.confirm:
            ans = input("[agent] the arm will move to %s -- go? [y/N] " % json.dumps(args))
            if ans.strip().lower() not in ("y", "yes"):
                return {"refused": "the person said no", "pose": args}
        self.say("[agent] goto %s" % json.dumps(args))
        return self.arm.goto(args)

    # ── one turn ──────────────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _sendable(history):
        """A transcript the server can replay.

           A tool call whose arguments are cut short is a message the server itself cannot parse, so putting it
           back makes every later request fail with the same error forever -- and the person watching sees the
           conversation break rather than one bad call.  The arguments are replaced with an empty object and the
           call id is left alone, because the id is what pairs a call with its result, and changing it orphans
           the result that follows it."""
        out = []
        for m in history:
            calls = m.get("tool_calls")
            if not calls:
                out.append(m)
                continue
            fixed = []
            for c in calls:
                fn = dict(c.get("function") or {})
                args = fn.get("arguments") or ""
                try:
                    json.loads(args) if args.strip() else {}
                except ValueError:
                    fn["arguments"] = "{}"
                    c = {**c, "function": fn}
                fixed.append(c)
            out.append({**m, "tool_calls": fixed})
        return out

    def _prune(self):
        """Keep the system message and the tail.  An unbounded history is a request that grows until the
           server refuses it, and the refusal arrives long after the mistake."""
        if len(self.history) > self.history_limit:
            self.history = [self.history[0]] + self.history[-(self.history_limit - 1):]

    def turn(self, task):
        self.turns += 1
        self.history.append({"role": "user", "content": task})
        rounds = 0
        for _ in range(MAX_TOOL_ROUNDS):
            rounds += 1
            self._prune()
            msg = self.llm.chat(self._sendable(self.history))
            if "error" in msg:
                return msg["error"], rounds
            self.history.append(msg)
            # The reasoning is printed and then dropped.  Keeping it in the transcript would send the model
            # its own thinking back as though it had said it, and a server that fills that field is telling
            # you what it was weighing -- which is exactly what a person debugging a bad move wants to see.
            why = msg.get("reasoning_content")
            if why:
                self.say("[reasoning] %s" % " ".join(why.split())[:600])
            calls = msg.get("tool_calls")
            if not calls:
                # No tool call.  It may still be a tool spelled out in prose, so that is checked before
                # accepting words as an answer.
                text = msg.get("content") or ""
                alt = parse_text_reply(text)
                if "name" in alt:
                    result = self.run_tool(alt["name"], alt["args"])
                    self.say("[agent]   -> %s" % json.dumps(result, ensure_ascii=False)[:400])
                    self.history.append({"role": "user",
                                         "content": "tool %s returned: %s" % (alt["name"],
                                         json.dumps(result, ensure_ascii=False))})
                    continue
                if "bad" in alt:
                    return ("the model asked for %s with %s, which is not json -- answering with what it said: %s"
                            % (alt["bad"], alt["text"], text.strip())), rounds
                # An answer with nothing in it is worth saying is nothing.  Returning "" made the terminal look
                # as though the agent had agreed and said nothing, which is the one failure a person cannot act on.
                if not text.strip():
                    return ("the model said nothing -- no text and no tool call", rounds)
                # Words, then.  Falling through to the loop below with no calls to walk is how this answered a
                # plain sentence by trying to iterate over nothing.
                return text.strip(), rounds
            for call in calls:
                fn = call.get("function") or {}
                name = (fn.get("name") or "").strip()
                argtext = fn.get("arguments") or "{}"
                try:
                    args = json.loads(argtext) if argtext.strip() else {}
                except ValueError:
                    args = {}
                    result = {"error": "the tool arguments were not json: %s" % argtext[:200]}
                else:
                    result = self.run_tool(name, args)
                shown = {k: v for k, v in result.items() if not k.startswith("_")} if isinstance(result, dict) else result
                self.say("[agent]   -> %s" % json.dumps(shown, ensure_ascii=False)[:400])
                self._attach_image(result)
                self.history.append({"role": "tool", "tool_call_id": call.get("id", name),
                                     "content": json.dumps(shown, ensure_ascii=False)})
        return ("stopped after %d tool calls without an answer" % MAX_TOOL_ROUNDS), rounds

    def _attach_image(self, result):
        """A picture is worth more than its file name, and the endpoint takes images -- so the frame goes back
           as one.  It is kept out of the tool result because that result is also printed at the terminal, and
           a hundred thousand characters of base64 is not a status line."""
        if not isinstance(result, dict):
            return
        b64 = result.pop("_image_b64", None)
        if not b64:
            return
        self.history.append({"role": "user", "content": [
            {"type": "text", "text": "The picture the camera just took. %s" % (result.get("note") or "")},
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + b64}},
        ]})


# ═══════════════════════════════════════════════════════════════════════════════════════════════════════

def main():
    ap = argparse.ArgumentParser(description="Drive an SO-101 arm through a llama.cpp server, from the terminal.",
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--camera", default=None, help="the camera: a device name such as /dev/video0, or an index")
    ap.add_argument("--robotarm-ip", default=DEFAULT_ROBOT_IP, help="the address of the arm")
    ap.add_argument("--llm-address", default=DEFAULT_LLM, help="the llama.cpp server")
    ap.add_argument("--model", default=DEFAULT_MODEL, help="the model name the server serves")
    ap.add_argument("--show-ui", action="store_true", help="show the live picture and the last frame sent")
    ap.add_argument("--confirm", action="store_true", help="ask before every move")
    ap.add_argument("--quiet", action="store_true", help="only the answers")
    args = ap.parse_args()

    stopper = threading.Event()
    arm = RobotArm(args.robotarm_ip)
    camera = Camera(args.camera)
    if camera.note():
        print("[camera] %s -- the arm and the server still work" % camera.note())
    viewer = Viewer(camera) if args.show_ui else None
    llm = Llm(args.llm_address, model=args.model)
    agent = Agent(arm, camera, llm, confirm=args.confirm, verbose=not args.quiet)

    print("arm     %s" % arm.base)
    print("server  %s   model %s" % (llm.address, llm.model))
    print("camera  %s" % (args.camera if args.camera else "not given"))
    print("ui      %s" % ("on" if args.show_ui else "off"))
    print("tools   %s" % ", ".join(t["function"]["name"] for t in TOOLS))
    print()
    print("Give it a task.  status shows the arm without asking the model.  quit to leave.")
    print()

    def converse():
        """The conversation, on a thread when there are windows to draw.  The two cannot share a thread: the
           windows need the main one and pumping them is what makes the picture move."""
        while not stopper.is_set():
            try:
                task = input("you: ").strip()
            except (EOFError, KeyboardInterrupt):
                stopper.set()
                break
            if not task:
                continue
            low = task.lower()
            if low in ("quit", "exit", "q"):
                stopper.set()
                break
            if low in ("status", "/status"):
                print(json.dumps(arm.move_status(), indent=2))
                continue
            t0 = time.time()
            answer, rounds = agent.turn(task)
            print("\nagent: %s\n" % answer)
            print("(%d request(s), %.1f s)" % (rounds, time.time() - t0))
            if viewer and viewer.on:
                print("[ui] escape in the picture window to leave")

    if viewer and viewer.on:
        # The main thread draws.  Reading the terminal here would freeze the windows between tasks, which is
        # the same fault as drawing them from a thread, seen from the other side.
        th = threading.Thread(target=converse, daemon=True)
        th.start()
        while viewer.running and viewer.on and not stopper.is_set():
            if not viewer.tick():
                break
            time.sleep(1.0 / VIEW_HZ)
        stopper.set()
    else:
        converse()

    if viewer:
        viewer.stop()
    camera.stop()
    print("bye")


if __name__ == "__main__":
    main()
