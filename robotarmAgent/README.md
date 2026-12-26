# robotarmAgent

Ask a llama.cpp server to drive an SO-101 arm, from the terminal.

```
pip install opencv-python          # only for the camera and --show-ui
./robotArmAgent.py --camera /dev/video0 --robotarm-ip 192.168.4.1 --llm-address http://megabeast:8080 --show-ui
```

## Arguments

| | | default |
|---|---|---|
| `--camera` | a device name (`/dev/video0`) or an index | none — the arm still works |
| `--robotarm-ip` | the arm's address | `192.168.4.1`, its address as the access point |
| `--llm-address` | the llama.cpp server | `http://megabeast:8080` |
| `--show-ui` | two windows: the live picture, and the last frame sent | off |
| `--confirm` | ask before every move | off |

`192.168.4.1` is the arm's own address **when it is the access point**. On the station network it is whatever
address it took there, and the status page says which.

## How the tools are registered

The server is asked through its OpenAI-compatible endpoint, `/v1/chat/completions`, and the three tools are
declared in the request:

```
goto        {x, y, z} or {_0.._5} in radians
moveStatus  no arguments
camera      {note}
```

The answer comes back as a tool call -- a name, arguments, and an id -- the tool runs, and the result goes back
as a `tool` message with that id. **The model is not asked to print a protocol.** A model asked to print one
prints prose, and a harness that has to guess which of its own rules was ignored fails quietly.

`TOOL goto {...}` in prose is still understood, as a fallback: a harness that only knows one shape of answer
stops working the moment the model changes, and the failure looks like the arm being broken rather than the
model being chatty.

**The camera goes back to the model as an image**, not as a file name. The endpoint takes images and the model
this is pointed at reports itself as multimodal, so the frame is resized and sent. The copy in `shots/` is for
the person at the terminal. The base64 is kept out of the tool result because that result is also printed, and
a hundred thousand characters is not a status line.

## The bridge: the agent is developed where the arm cannot be reached

`robotBridge.py` runs on the machine that has the camera and the route to the arm.  The agent runs anywhere.

```
# beside the arm and the camera
python3 robotBridge.py --camera /dev/video0 --arm http://192.168.4.1 --port 8090

# wherever the agent is developed
python3 robotArmAgent.py --bridge http://192.168.1.20:8090 --llm-address http://megabeast:8080
```

| route | |
|---|---|
| `GET /frame` | the newest camera frame, jpeg, with `X-Frame-Seq` and `X-Age-Ms` |
| `GET /status` | what the bridge can see: camera, frames read, errors, arm, request count |
| `ANY /arm/<path>` | the same request forwarded to the arm, body and content type included |

Two flags worth knowing:

```
--show-ui          the live camera, so it can be positioned while it is being positioned
--probe-arm 5      ask the arm where it is every 5 s and say so in the window
```

`--show-ui` draws on the machine that has the camera, **which is the only place a camera can be checked**, and
the strip along the bottom carries the frame number, its age, the rate, the error count and whether the arm is
answering.  The window is annotated and **the stored frame is not** — a label over the scene is something the
model then has to look past.  Escape closes the window and the bridge carries on serving, because the agent may
well be mid-task.

**No image is ever written.**  The frame is held in memory and served from memory, and the log records the size
and the age of a frame and never the frame.  A log of requests says what was asked; a folder of photographs is a
different thing that nobody asked for.

**The camera is read on its own clock and the request takes the newest frame that exists.**  Reading the camera
inside the request makes every caller wait on a sensor that has already decided what it saw, and two callers ask
at once would fight over one device.  The frame answers with its own age, because a picture from a camera that
stopped is still a picture — it is just not the scene, and a model told only that it is looking at the arm will
move toward where the arm used to be.

With `--bridge` the agent needs **neither OpenCV nor a route to the arm**: the picture arrives as jpeg bytes and
goes to the model as they are, and every arm request is forwarded.  Every request the bridge serves is logged to
`bridgeLog-<timestamp>.txt`.

## A task, and no person in the loop

```
python3 robotArmAgent.py --prompt-taskfile tasks/03_pick_red_ball.txt
python3 robotArmAgent.py --prompt "ouvre le gripper, ferme-le, rouvre-le"
python3 robotArmAgent.py --prompt-taskfile tasks/01_gripper.txt --max-tool-calls 12 --home "{_5:0.5}"
```

`--prompt` or `--prompt-taskfile` runs the task once and leaves.  `--max-tool-calls N` is the budget, 50 by
default.  `--bridge` defaults to the machine that has the camera and the route to the arm, so the agent needs
neither: pass `--bridge ""` to go back to a local camera and a direct address.

**The arm goes home first and the program waits for it.**  A goto is accepted the moment it is read and the arm
walks after it, so a task begun on acceptance would have the model reasoning about a pose the arm is passing
through.  `--no-home` skips it, `--home` says where home is — all six at zero is the arm's own home, and `_5 = 0`
is mid-travel, being neither the confirmed open nor the confirmed closed.

In task mode **`--confirm` is ignored**, because it asks a question and a task runs with nobody watching.

`tasks/` holds three, from simplest to the real one: exercise the gripper, sweep the arm to learn where it goes,
pick up the red ball and hold it at home.

## Three threads, and which one owns the windows

| | |
|---|---|
| capture | reads the camera continuously, so the picture is the picture and not whatever the last request caught |
| terminal + agent | a worker thread when `--show-ui` is on |
| main | draws the two windows and pumps their events |

**OpenCV's highgui keeps one event loop per process and a window is only pumped from the thread that created
it**, so a window drawn from a background thread appears once and then never again. A picture that updates once
is not a live picture, and it looks exactly like a camera that has stopped. Drawing them in their own thread is
what was tried first; the drawing moved to the main thread and the conversation moved to a worker instead.
Escape in either window leaves.

## The reasoning is in the log

The server fills `reasoning_content` and it is printed as `[reasoning] …` before the answer, then dropped.
Keeping it in the transcript would send the model its own thinking back as though it had said it — and a server
that fills that field is telling you what it was weighing, which is what a person debugging a bad move wants.

## Testing it without the arm or the model

`fake_servers.py` serves a fake arm and a fake llama.cpp with canned replies in a fixed order:

```
python3 fake_servers.py 8092 8091        # server on 8092, arm on 8091
./robotArmAgent.py --robotarm-ip 127.0.0.1:8091 --llm-address http://127.0.0.1:8092
```

Canned replies in a fixed order are the point: a real model may say anything, and a test that waits for it to
say the right thing is not a test. It drives four tool calls and then an answer, so a harness that hangs,
mis-counts, or hands back the wrong shape fails here rather than at the arm.

In the terminal, `status` prints the arm's `/moveStatus` without going through the model, and `quit` leaves.
