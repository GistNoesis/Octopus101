# SO-101 arm — user manual

The PS3 controller drives the arm. This manual describes every control, the three driving modes, the two
ways of recording a movement, and the radio link between two arms.

Everything here is written from the firmware that ships, in `arduino/esp32robot/`.

---

## 1. Before you move anything

| | |
|---|---|
| Power | the arm and the controller are separate |
| Controller | press **PS** to wake it; the four lights say which controller is in hand |
| Torque | **□** turns it on and off. With torque off the arm is limp and can be moved by hand |

**Start with torque off** if you are about to move the arm by hand. Turn it on with **□** and the servos
hold where the arm is *at that moment* — the firmware adopts the current pose in both control layers, so the
arm does not snap back to wherever it was last told to be.

---

## 2. The three modes

**SELECT** cycles through them. The mode is printed in the serial log every time it changes.

### Mode 1 — Direct (`012345`)

Every joint is driven by one control, and nothing is solved. This is the mode for calibration and for
moving one joint at a time.

| Control | Joint | Direction |
|---|---|---|
| Left stick **X** | joint 1 | + |
| Left stick **Y** | joint 2 | + |
| Right stick **X** | joint 3 | + |
| Right stick **Y** | joint 4 | + |
| **L1 / L2** | joint 5 | L2 raises, L1 lowers |
| **R1 / R2** | gripper | R1 closes, R2 opens |

Joint 5 is three times as fast as it was. The scaling is on the *speed* and not on the *input*, so the force
limit is unchanged — multiplying the input would have raised the torque ceiling along with the speed.

### Mode 2 — IK XYZ34

The sticks and triggers move the **tip** in Cartesian coordinates. The firmware solves for the joints every
tick, so you command a position and the arm works out how to get there.

| Control | What moves |
|---|---|
| Left stick **X** | tip in **x** |
| Left stick **Y** | tip in **y** (pushing forward moves it one way) |
| **L1 / L2** | tip **height** — L1 up, L2 down |
| Right stick **Y** | wrist angle **a3** |
| Right stick **X** | wrist angle **a4** |
| **R1 / R2** | gripper |

### Mode 3 — IK ThetaRZ34

The same, but the reach is described **polarly**: azimuth and radius instead of x and y. This is the mode
for sweeping the arm around the base.

| Control | What moves |
|---|---|
| Left stick **X** | **azimuth** (inverted) |
| Left stick **Y** | **reach** — pushing forward *decreases* it |
| **L1 / L2** | tip **height** |
| Right stick **Y** | wrist angle **a3** |
| Right stick **X** | wrist angle **a4** |
| **R1 / R2** | gripper |

**Every proposed position is checked against the reachable hemisphere.** A move that would put the tip
behind the base, or below the table, is refused rather than solved for a joint set that cannot reach it.

---

## 3. Every button

| Button | What it does |
|---|---|
| **SELECT** | cycle the driving mode |
| **△** (triangle) | **homing** — the arm walks back to its home pose, one safety radius per tick |
| **□** (square) | **torque** on / off |
| **✗** (cross) | **reset the target** — the desired tip becomes wherever the tip is now. Use this after moving the arm by hand, or after switching into an IK mode |
| **○** (circle) | **record** — see below |
| **START** | **play** — see below |
| **dpad ↑** | the radio: **this arm sends** its pose to another arm |
| **dpad ↓** | the radio: **this arm listens** and follows what arrives |

The two IK-mode buttons are worth knowing together: **✗** re-bases the target where the arm is, and **△**
sends it home.

---

## 4. Recording a movement — "the video"

One movement is held in RAM. There is no file, and nothing survives a power cycle.

| Step | Control | What happens |
|---|---|---|
| 1 | **○** | recording starts. The log says whether it is capturing *the commanded* pose (torque on) or *the measured* pose (torque off) |
| 2 | move the arm | up to **750 poses**, taken **twenty-five times a second** — **thirty seconds** |
| 3 | **○** | recording stops; the log gives the count and the length |

Pressing **○** while a playback is running is refused and the pad buzzes.

### Playing it

| Press | What happens |
|---|---|
| **START** (1st) | the arm walks to the **first pose** and waits there |
| — | if it cannot get there — **more than 0.3 rad off** — it gives up, buzzes, and the pad takes over again |
| **START** (2nd) | playback begins |
| **START** during playback | playback stops and **the pad has the arm back**, from where the arm is. The place in the movement is remembered |
| **START** again, pad untouched | playback **resumes from where it stopped** |
| **START** after moving the pad | the movement is **dropped**; the next **START** goes back to its first pose |
| **hold START 1 s** | **looping toggles** — on if it was off, off if it was on |
| end of the movement | the pad takes control, from where the arm is |

The pose is recorded as a **servo count**, which is the precision the hardware actually accepts — the same
conversion every command goes through. Storing it that way is what makes thirty seconds fit in the memory
the board has.

---

## 5. A sequence of poses

A different way of teaching the arm, and the one suited to slow work: instead of recording the movement you
record **places and pauses**.

### Entering the mode

**Press and hold ○, then press START before letting go of ○.**

The chord is the only way to say this, because START on its own already means *play*. Entering the mode
cancels any video recording in progress.

### Recording

| Action | Effect |
|---|---|
| move the arm somewhere | |
| **press ○** | the pose where the arm is now is captured |
| **hold ○** | the length of the hold is the **pause** the arm will keep this pose for |
| **release ○** | the pose is closed and counted |
| repeat | up to **fifty poses**, each held up to **sixty seconds** |
| **START** | leaves the mode; the log says how many poses were kept |

### Playing it

**START** plays the sequence. For each pose the arm **goes to it first**, and only once it has stopped making
progress does the pause begin. A pose it cannot reach — **more than 0.2 rad off** — is refused: the pad
buzzes and the arm is handed back, because playing on from somewhere else would run the rest of the sequence
from a place nobody recorded.

**START** during playback hands the arm back. **Hold START for one second** toggles looping, and looping
applies here too — the sequence starts again from its first pose.

---

## 6. Two arms over wifi

One arm **emits**, the other **mirrors**. The same firmware runs on both; the dpad chooses.

| | |
|---|---|
| **dpad ↑** | this arm **sends**. It joins the network and begins sending as soon as a listening arm appears. Pressing it when a network is up but no arm is listening is **refused**, and the pad buzzes |
| **dpad ↓** | this arm **listens**. Torque is turned on and the arm is held at its current pose until something arrives to move it |

- **The radio is not created at boot.** The first press of ↑ or ↓ brings it up, and that press is the only
  thing that does. (A `StartWifiOnBoot` flag in the source restores the old behaviour.)
- The link runs at **100 Hz**, with **no retry and no acknowledgement**: a pose that misses is simply
  replaced by the next one a tenth of a second later.
- What is sent is the **commanded** pose when torque is on and the **measured** pose when it is off.
- A pose that stops arriving is **held**, not dropped — falling back to the pad would start a teleoperated
  arm obeying an operator who has handed control away.
- The role is remembered in flash, so restarting an arm comes back as it was.

### Turn the controllers off — the link gets three times better

**The controller and the wifi share one radio.** They are not two radios on the board; they are one radio
taking turns, which is why the link and the pad compete.

Measured on the two arms, same room, same distance:

| What is on | Time between two poses arriving |
|---|---|
| both controllers on | 60 ms |
| both controllers off | **20 ms** |

So when you are teleoperating — one arm emitting, one mirroring — **switch the controllers off**. The arm
that is listening does not need one; the arm that is emitting can be driven by the air instead. The firmware
already puts the controller to sleep by itself when no pad is in hand, but a controller that is switched on
and idle is still in the room, and so is its radio.

This is also why the network is not created at boot: a radio that is doing nothing is a radio that is still
being shared.

---

## 7. Safety

**Joint limits** (radians, from where the arm is zeroed):

| Joint | Minimum | Maximum |
|---|---|---|
| 1 | −1.920 | +1.920 |
| 2 | −1.745 | +1.745 |
| 3 | −1.690 | +1.690 |
| 4 | −1.658 | +1.658 |
| 5 | −2.744 | +2.841 |
| gripper | −0.175 | +1.745 |

**The safety sphere.** Every command passes through one place before it reaches the servos. The five joints
are treated as a single vector and shortened **radially** — the direction of the move is kept and only its
length is cut — to a radius of **0.5 rad**; the gripper to **0.1 rad**. Scaling the whole vector rather than
clamping each joint keeps the movement's shape instead of bending it corner by corner.

**Homing is not one command.** The arm is walked home one radius per tick, so a board that stops mid-way has
moved at most one radius rather than swinging all six joints at once.

---

## 8. What the log says

| Line | Meaning |
|---|---|
| `[SELECT] → Direct mode (012345)` | the mode changed |
| `[X] Desired target reset to current tip` | the target was re-based where the arm is |
| `[□] Torque ON / OFF` | the servos are holding, or free |
| `[△] Homing` | walking home |
| `[O] recording — the commanded pose…` | the video is being captured |
| `[O] recorded 750 poses (30.0 s)` | the capture finished |
| `[O] at the first pose — pressing START plays it` | the arm arrived |
| `[O] cannot reach the first pose — 0.42 rad off` | it did not; the pad takes over |
| `[START] stopped at 50 of 750 — the pad has the arm` | playback was interrupted |
| `[START] held — looping on / off` | the loop was toggled |
| `[SEQ] pose 3 taken` | a sequence pose was captured |
| `[SEQ] pose 3 kept — 800 ms in it` | the pause was recorded with it |
| `[SEQ] pose 2 not reached — 2.86 rad off` | the sequence aborted |
| `[link] UP: joining…` / `[link] DOWN: receptive` | the radio changed role |

---

## 9. Numbers worth knowing

| | |
|---|---|
| control loop | 100 Hz |
| radio loop | 100 Hz, no retry, no acknowledgement |
| deadband on every control | 20 raw units — a stick left alone commands nothing |
| video | 750 poses, 25 per second, 30 s, held in RAM |
| sequence | 50 poses, up to 60 s each, held in RAM |
| first pose of a video | must be reached within 0.3 rad |
| each pose of a sequence | must be reached within 0.2 rad |
| safety radius | 0.5 rad on the five joints, 0.1 rad on the gripper |

Nothing recorded survives a power cycle. If a movement is worth keeping, keep it somewhere that does.
## Capturing both arms at once

`~/serialLogger/collectBothSerial.py` reads two boards on two serial ports, resets both before reading so both
logs contain the boot, and prints every line to the console as it writes it:

```
USB0 14:49:17.165  [link] sent 99/s (0 resends, 0 endPacket failures)
USB1 14:49:17.168  [link] 84/s used (0 stale), gap 60 ms
```

```bash
python3 ~/serialLogger/collectBothSerial.py                    # /dev/ttyUSB0 and /dev/ttyUSB1, reset both
python3 ~/serialLogger/collectBothSerial.py --reset none       # watch boards that are already paired
python3 ~/serialLogger/collectBothSerial.py --list             # which ports exist
```

Every line is stamped with the capturing program's clock. That is the only clock the two boards share: the
bracketed number the sketch prints is the tick counter since reset, which restarts on every reboot, so two
boards' counters can never be lined up.

Resetting drops the Bluetooth pairing, because pairing is not held in flash. Use `--reset none` to watch a board
that is already running and already connected to its pad.

This program lives outside the repository, at `~/serialLogger`, because it runs on the machine the boards are
plugged into rather than in the tree of firmware it describes.
