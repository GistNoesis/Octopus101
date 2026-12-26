#include <Bluepad32.h>
#include <SCServo.h>
#include <math.h>
#include <esp_mac.h>

/* L1 and R1 pressure, from the copy of BluePad32's DS3 parser that lives beside this sketch.
   See bluepad32_l1r1/README.md: BluePad32 reads those two bytes out of the report and drops them, so
   the stock library cannot give analog L1 and R1 however the sketch is written.  The copy in this
   folder keeps them, and because it defines all six symbols the archive exports, the linker never
   pulls the archive's copy -- which is why this needs no change to the installed package. */
extern "C" {
    /* L1 and R1 pressure, which BluePad32's own parser reads and drops. */
    extern int32_t ds3_shoulder_l1;
    extern int32_t ds3_shoulder_r1;

    /* Whether this pad has pressure sensors behind the four buttons, or whether they are on or off.
       The parser copy measures both out of the bytes; see padReportsPressure() below. */
    extern uint8_t ds3_pressure_seen_mid;
    extern uint8_t ds3_pressure_seen_step;
}

#include <esp_log.h>      /* the sketch silences the wifi log once, at startup; the rest is the transport's */
#include "so101KinematicsInverse.h"
#include "configuration.h"   /* the operator's knobs: wifi, link, pad feel, limits */
#include "setpoint_mover.h"
#include "xyz34_controller.h"
#include "ctrl_tuning.h"
#include "fixed_jaw_proj_ik.h"

// ═══════════════════════════════════════════════════════════════════════════
//  What kind of pad is in hand, decided once per connection.
//
//  Two pads have been measured.  The genuine Sixaxis answers PLAYSTATION(R)3 Controller, the DS3 parser
//  decodes it, and L1 R1 L2 R2 carry a pressure byte that ramps.  The other answers "Pro Controller",
//  BluePad32 decodes it with the Switch parser, and the four are on or off: that parser never assigns
//  brake or throttle at all, and its 12-byte 0x3f report has no pressure field.
//
//  The verdict is per connection, and that is a bug this had.  It used to be latched for the life of the
//  program, so starting with the clone and connecting the genuine afterwards kept the clone's speeds --
//  the second pad was judged against the first pad's evidence.  It is now forgotten on every connect and
//  every disconnect, together with the two measurements the parser copy keeps.
// ═══════════════════════════════════════════════════════════════════════════
enum { PAD_PRESSURE_UNKNOWN = 0, PAD_PRESSURE_ANALOG = 1, PAD_PRESSURE_DIGITAL = 2 };
static uint8_t padPressure = PAD_PRESSURE_UNKNOWN;

/* How far one full press travels on a pad with no pressure, and how slow the sticks are.

   The four buttons are set BY PAIR, because a pair is what moves together: L1 and L2 drive Z, R1 and R2
   drive the grip.  Dividing only one member of a pair is what made both axes asymmetric -- on the clone
   L1 gave 51 while L2 gave 255, so the arm rose five times slower than it fell, and the gripper opened
   five times slower than it closed.

     Z, L1 and L2:  102, which is 153 over 1.5.  153 was the mean of the 51 a divided press gave and the
                    255 a full one gave -- the mean is what made the axis symmetric -- and it is then
                    slowed by a factor of 1.5 on request.  102 is exact, not rounded.
     Grip, R1 R2:   255, because R2's closing speed is the right one and R1 has to match it -- not the
                    other way round, which would have made the grip close slower than it opens.

   A pad with pressure ignores all of this and reports what it measures. */

/* ── Turning an on or off into a ramp ──────────────────────────────────────────────────
   A pad with no pressure gives 0 or a full value and nothing between, and the mover takes that as a step.
   So each of the four is pulled toward its target with a half-life: after t_half the remaining distance
   is halved.

   The coefficient is computed from the time since the last update and never counted per call, which is
   what makes it independent of how often the pad is read.  Update twice as often and the ramp is the same
   ramp over the same wall-clock time; read it once a second and it still halves once a second.  Counting
   calls instead would have quietly changed the feel with every change to the tick rate.

   The Z pair and the grip pair get their own constants, so one can be tuned without touching the other. */

struct PadSmoother {
    float    value;         /* where the ramp has got to */
    uint32_t lastUs;        /* when it was last advanced */
    float    halfLifeUs;

    /* Pull value toward target by the fraction of the remaining distance that half a life removes. */
    float step(float target) {
        uint32_t now = micros();
        uint32_t dt  = now - lastUs;        /* unsigned, so a wrap of the microsecond counter is correct */
        lastUs = now;
        if (dt) value += (target - value) * (1.0f - expf(-PAD_LN2 * (float)dt / halfLifeUs));
        return value;
    }
    void reset(float v = 0.0f) { value = v; lastUs = micros(); }
};

/* ── One button, judged on its own ───────────────────────────────────────────────────
   A pad is not necessarily uniform.  A DS3 has pressure behind all four; a PS4 has L1 and R1 on or off
   and L2 and R2 with pressure; the clone has all four on or off.  So the verdict cannot live on the pad,
   it has to live on the button, and each button is judged from what it reports:

     pressed, and nothing behind it (0)   -> on or off.  There is no analog value to smooth.
     pressed, and a value between the ends -> analog.  An intermediate can only come from a sensor.
     either, before there is evidence     -> the pad's own verdict, which is what was there before.

   The smoother runs on the on or off buttons only.  An analog button is passed through untouched, so a
   pad that ramps is never made to lag -- and a pad that mixes the two gets each button treated as it is. */
enum { PAD_BTN_UNKNOWN = 0, PAD_BTN_ANALOG = 1, PAD_BTN_DIGITAL = 2 };


struct PadButton {
    uint8_t     kind;
    uint8_t     held;            /* whether the held-at-zero clock is running */
    uint32_t    zeroSinceUs;     /* since when it has been held at zero */
    PadSmoother sm;
};

static PadButton padBtnL1 = { PAD_BTN_UNKNOWN, 0, 0, { 0.0f, 0, (float)PAD_HALF_LIFE_Z_MS    * 1000.0f } };
static PadButton padBtnL2 = { PAD_BTN_UNKNOWN, 0, 0, { 0.0f, 0, (float)PAD_HALF_LIFE_Z_MS    * 1000.0f } };
static PadButton padBtnR1 = { PAD_BTN_UNKNOWN, 0, 0, { 0.0f, 0, (float)PAD_HALF_LIFE_GRIP_MS * 1000.0f } };
static PadButton padBtnR2 = { PAD_BTN_UNKNOWN, 0, 0, { 0.0f, 0, (float)PAD_HALF_LIFE_GRIP_MS * 1000.0f } };

static void padButtonsForget() {
    padBtnL1.kind = PAD_BTN_UNKNOWN; padBtnL1.held = 0; padBtnL1.sm.reset();
    padBtnL2.kind = PAD_BTN_UNKNOWN; padBtnL2.held = 0; padBtnL2.sm.reset();
    padBtnR1.kind = PAD_BTN_UNKNOWN; padBtnR1.held = 0; padBtnR1.sm.reset();
    padBtnR2.kind = PAD_BTN_UNKNOWN; padBtnR2.held = 0; padBtnR2.sm.reset();
}

static void padVerdictForget() {
    padPressure = PAD_PRESSURE_UNKNOWN;
    ds3_pressure_seen_mid  = 0;
    ds3_pressure_seen_step = 0;
    /* A new pad is new evidence: keeping the old verdict would judge the next pad by the last one. */
    padButtonsForget();
}

static bool padReportsPressure() {
    if (padPressure != PAD_PRESSURE_UNKNOWN) return padPressure == PAD_PRESSURE_ANALOG;

    ControllerPtr c = pad();
    if (!c) return true;                    /* nothing judged yet: behave as the genuine pad does */

    /* BluePad32 reports what it decoded the pad as -- "DualShock 3" and "Switch Pro", both read out of
       the logs -- and only a DualShock report has pressure bytes to fill in. */
    if (!c->getModelName().startsWith("DualShock")) {
        padPressure = PAD_PRESSURE_DIGITAL;
        return false;
    }
    /* A DS3, so the bytes are readable and the pad decides: one value strictly between the two ends
       proves a sensor, and a jump straight from 0 to 255 proves there is none.  Until either happens it
       behaves as the genuine pad does. */
    if (ds3_pressure_seen_mid)  { padPressure = PAD_PRESSURE_ANALOG;  return true; }
    if (ds3_pressure_seen_step) { padPressure = PAD_PRESSURE_DIGITAL; return false; }
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  The pad: BluePad32, mapped onto the values the PS3 library reported.
//
//  Every command the sketch issues is unchanged.  The mapping below reproduces the PS3 library's
//  ranges exactly, because the tuning constants -- the deadbands, inputMax = 128 for the sticks and
//  255 for the triggers -- were calibrated against those numbers.  A silent factor of 4 on the sticks
//  would have doubled nothing and halved everything, and the arm would simply have felt different.
// ═══════════════════════════════════════════════════════════════════════════
bool     gBtAwake   = true;       /* is the Bluetooth controller running -- declared here because pad() asks */

static ControllerPtr gPads[BP32_MAX_GAMECONTROLLERS];

/* A pad that comes and goes, counted.  Nothing is printed from these callbacks: they run in the Bluetooth
   task, and printing from there is what the log 1 crash followed.

   So the events are recorded and said from the control loop instead.  Without them the only evidence of a
   pad failing to connect is the library's own lines -- "Failed to inquiry name", "Unknown GAP connection
   type" -- which say that something happened without saying how long the pad stayed up, and that is the whole
   difference between a pad that refuses and a pad that connects and falls straight away. */
static volatile uint32_t gPadJoinCount = 0;
static volatile uint32_t gPadLeaveCount = 0;
/* One arrival time PER SLOT, not one for the arm.

   It was a single variable, "when the last pad joined", and with two pads up it gave the wrong number for
   whichever one left first.  Your log 10:10:52 shows it: the clone joined at 10:10:55 and left at 10:13:15,
   and the line read "left after 36776 ms" -- measured from the arrival of the pad that joined second, and
   107 seconds too short.  A number that is wrong in a way nobody can notice is worse than no number. */
static volatile uint32_t gPadJoinAt[BP32_MAX_GAMECONTROLLERS] = {0};
static volatile uint32_t gPadSlotGone[BP32_MAX_GAMECONTROLLERS] = {0};
static uint32_t gPadJoinSeen = 0, gPadLeaveSeen = 0;   /* what the control loop has already reported */

/* A pad that leaves faster than this did not refuse the arm; it never finished pairing.  IT IS A THRESHOLD,
   NOT A MEASUREMENT -- nothing here has timed a successful pairing, because no log so far recorded one.  The
   duration is printed whatever it is; the threshold only decides whether a line of advice is added.  Replace
   it with a measured number the first time a good connection is timed. */

/* Who this arm answers to, and how long it has been waiting.  PAD_GONE_REPORT_MS is an interval for saying
   it, not a fault threshold: a board with no pad is the normal state of a board nobody has switched on, so
   the waiting line only starts after this board has had a pad at least once.  A board that never had one has
   nothing to have lost. */
static char     gThisBtAddress[18] = "unknown";
/* When a pad was last CONNECTED, which is not the same as when the last one LEFT.  The line below used to
   say "none connected for 218 s" while counting up from the last arrival, so the number grew even though a
   pad had been in hand for most of it.  It is now set when the count of connected pads falls to zero, and
   read as "none connected since". */
static uint32_t gPadLastLiveAt = 0;     /* when the last pad stopped being connected */
static uint32_t gPadGoneSaidAt = 0;     /* when the waiting line was last printed */

static void padOnConnect(ControllerPtr ctl) {
    /* A new pad in hand is a new pad to judge.  Without this the previous pad's verdict survives into the
       next connection, which is how the genuine pad came up with the clone's speeds. */
    padVerdictForget();
    gPadJoinCount++;
    /* The timestamp goes on the SLOT that took the pad, so that when that slot empties again the report says
       how long THIS pad was up and not how long the last one to arrive was up. */
    for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
        if (gPads[i] == nullptr) { gPads[i] = ctl; gPadJoinAt[i] = millis(); return; }
    }
}

static void padOnDisconnect(ControllerPtr ctl) {
    padVerdictForget();
    gPadLeaveCount++;
    for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
        if (gPads[i] != ctl) continue;
        /* Remembered before the slot is cleared, because the report below needs the arrival time of the pad
           that just went -- and the slot is what holds it. */
        gPadSlotGone[i] = millis() - gPadJoinAt[i];
        gPads[i] = nullptr;
        return;
    }
}

/// The pad this sketch drives, or null.  A connected non-gamepad counts as absent, exactly as
/// Ps3.isConnected() did.
static ControllerPtr pad() {
    /* No controller, no pad.  With the Bluetooth controller put away there are no events to clear a slot, so
       a pad that was connected when the radio went quiet would stay listed -- and a listed pad is a reason to
       bring the controller back, which would put it away again on the next pass.  That is a flap, and the
       flap is invisible in the log because both halves are quiet. */
    if (!gBtAwake) return nullptr;
    for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
        ControllerPtr c = gPads[i];
        if (c && c->isConnected() && c->isGamepad()) return c;
    }
    return nullptr;
}

/// One stick, in exactly the range the PS3 library reported: -128..127.
///
/// BluePad32's DS3 parser scales the report byte by four -- axis_x = (raw - 127) * 4 -- while the PS3
/// library centred on 128 and reported raw - 128.  So the value it reported is axis/4 - 1.  The
/// division is exact because the parser multiplies by 4, and the axis is a multiple of 4.
/* On a pad with no pressure the sticks are slower -- 1.5 on the left, 1.3 on the right.  A stick is analog
   on both pads, so this is not a missing sensor; it is what those two pads feel like to drive with, and
   the genuine pad keeps its speed exactly. */
static int padStickScaled(int raw, float divisor) {
    return padReportsPressure() ? raw : (int)(raw / divisor);
}

static int padStickLx() { ControllerPtr p = pad(); return p ? padStickScaled((int)(p->axisX()  / 4) - 1, STICK_DIVIDE_LEFT)  : 0; }
static int padStickLy() { ControllerPtr p = pad(); return p ? padStickScaled((int)(p->axisY()  / 4) - 1, STICK_DIVIDE_LEFT)  : 0; }
static int padStickRx() { ControllerPtr p = pad(); return p ? padStickScaled((int)(p->axisRX() / 4) - 1, STICK_DIVIDE_RIGHT) : 0; }
static int padStickRy() { ControllerPtr p = pad(); return p ? padStickScaled((int)(p->axisRY() / 4) - 1, STICK_DIVIDE_RIGHT) : 0; }

/// L2 and R2, pressure 0..255, exactly as reported before.  BluePad32 calls them brake and throttle
/// and scales them by four the same way: brake = raw * 4, throttle = raw * 4.
/// L2 and R2 again, and here is the one repair this port needed.
///
/// BluePad32 reports their pressure as brake() and throttle(), scaled by four, and that is the same
/// byte the PS3 library read -- offset 18 and 19 of the report BluePad32 receives, which is index 28
/// and 29 of the packet the PS3 library parses, the ten bytes being the header BluePad32 does not
/// hand over.  The arithmetic was checked over all 256 bytes and matches.
///
/// So when a trigger does nothing, the pressure is not arriving, and the arithmetic cannot be the
/// cause.  Rather than leave the trigger silently dead, a pressed trigger with a zero pressure value
/// falls back to full scale, and the first time that happens it is printed -- so the log says which
/// side was at fault instead of the arm simply not responding.
/* L2 and R2 are used at full scale on every pad, including one with no pressure: a grip that closes at
   one fifth speed is still a grip, and the alternative is a trigger that cannot reach the bottom. */
/* v is the reading, 0..255, with a press that reports nothing counted as full.  On a pad with pressure the
   reading is what moves the arm; on one without it, both members of the pair get the same full value, so
   the two directions of the axis travel alike. */
/* raw is what the pad reported for this button, 0 when it reported nothing; pressed is the button flag.
   An analog button returns raw and nothing else.  An on or off button returns a ramp toward the full
   value of its pair, or toward nothing when it is released -- and returning the full value while
   released is the bug this had, where all four read as held down at every moment. */
static int padButton(PadButton& b, int raw, bool pressed, int digitalFull) {
    uint32_t now = micros();

    /* A value strictly between the two ends is positive proof of a sensor, and it outranks everything
       inferred -- including a verdict drawn from the pad's name. */
    if (raw > 0 && raw < 255) { b.kind = PAD_BTN_ANALOG; b.held = 0; }
    else if (b.kind != PAD_BTN_ANALOG && pressed && raw == 0) {
        /* Held at zero.  That is what an analog button looks like for its first report too, so it is not
           evidence on its own: a genuine pad pressed firmly reports 0 before it ramps.  It becomes
           evidence when the zero PERSISTS, which a sensor does not do while a finger is on it. */
        if (!b.held) { b.held = 1; b.zeroSinceUs = now; }   /* a flag, not a sentinel: micros() is 0 at boot */
        else if (now - b.zeroSinceUs >= (uint32_t)PAD_DECIDE_US) b.kind = PAD_BTN_DIGITAL;
    } else b.held = 0;

    /* UNKNOWN is deliberately not latched to the pad's word: a PS4 answers DualShock 4, its name says
       DualShock, and its L1 and R1 have no sensor behind them.  Reading the name as a verdict there would
       hold those two buttons at zero forever. */
    bool analog = (b.kind == PAD_BTN_ANALOG)
               || (b.kind == PAD_BTN_UNKNOWN && padReportsPressure());
    /* The held clock is not touched here.  Clearing it on the analog path is a bug this had: the PS4's
       name makes padReportsPressure() true, so every call cleared the clock the 100 ms proof depends on,
       it never reached the threshold, and L1 and R1 -- which report nothing at all -- stayed at zero. */
    if (analog) return raw;

    float target = pressed ? (float)digitalFull : 0.0f;
    return (int)(b.sm.step(target) + 0.5f);       /* the ramp, rounded back to the scale it came from */
}

/* The raw reading, with no fallback: whether a press that reports nothing counts as full is the button's
   verdict to make, not the reader's. */
static int padTriggerRaw(int32_t scaled) { return (int)(scaled / 4); }        /* BluePad32 scales by 4 */

static int padL2() {
    ControllerPtr p = pad();
    if (!p) return 0;
    return padButton(padBtnL2, padTriggerRaw(p->brake()), p->l2(), PAD_DIGITAL_Z_FULL);
}

static int padR2() {
    ControllerPtr p = pad();
    if (!p) return 0;
    return padButton(padBtnR2, padTriggerRaw(p->throttle()), p->r2(), PAD_DIGITAL_GRIP_FULL);
}

/* L1 and R1.  BluePad32's DS3 parser reads their pressure bytes out of the report and does not pass them
   on -- uni_gamepad_t carries brake and throttle but no L1 or R1 -- so the parser copy keeps them and
   these read them from there. */
static int padShoulderRaw(int32_t scaled) { return (int)(scaled / 4); }   /* 0..1020 down to 0..255 */

static int padL1() {
    ControllerPtr p = pad();
    if (!p) return 0;
    return padButton(padBtnL1, padShoulderRaw(ds3_shoulder_l1), p->l1(), PAD_DIGITAL_Z_FULL);
}

static int padR1() {
    ControllerPtr p = pad();
    if (!p) return 0;
    return padButton(padBtnR1, padShoulderRaw(ds3_shoulder_r1), p->r1(), PAD_DIGITAL_GRIP_FULL);
}

/// The face buttons.  BluePad32 names them A, B, X, Y after the Xbox positions; the DS3 parser maps
/// the PlayStation bits onto them as 0x10 -> Y, 0x20 -> B, 0x40 -> A, 0x80 -> X, and its report layout
/// is north = triangle, east = circle, south = cross, west = square.  So:
///
///     y() = triangle,  b() = circle,  a() = cross,  x() = square
///
/// This mapping is correct, and it is worth writing down why it survived a doubt.  The parser comments
/// 0x10 "West" and 0x80 "North", which reads as square and triangle and would have the two accessors
/// the wrong way round -- but both pads were tried by hand and the accessors above are what the buttons
/// do.  The comment in the library is the thing that was wrong, not the code.
///
/// The PS3 library reported those as pressure bytes and the sketch tested "> 128"; these are the same
/// buttons as booleans, so every command is the same.
static bool padTriangle() { ControllerPtr p = pad(); return p && p->y(); }
static bool padSquare()   { ControllerPtr p = pad(); return p && p->x(); }
static bool padCross()    { ControllerPtr p = pad(); return p && p->a(); }
/* The digital directions, as distinct from the sticks: UP and DOWN carry the link commands. */
static bool padDpadUp()   { ControllerPtr p = pad(); return p && (p->dpad() & DPAD_UP); }
static bool padDpadDown() { ControllerPtr p = pad(); return p && (p->dpad() & DPAD_DOWN); }
/* Left and right, which the speed factor uses.  UP and DOWN carry the link commands and are left alone. */
static bool padDpadLeft()  { ControllerPtr p = pad(); return p && (p->dpad() & DPAD_LEFT); }
static bool padDpadRight() { ControllerPtr p = pad(); return p && (p->dpad() & DPAD_RIGHT); }


static bool padSelect()   { ControllerPtr p = pad(); return p && p->miscSelect(); }
/* Circle and Start, which the trajectory is driven by.  Both answer for themselves when no pad is in hand,
   the same as every other accessor here. */
static bool padCircle()   { ControllerPtr p = pad(); return p && p->b(); }
static bool padStart()    { ControllerPtr p = pad(); return p && p->miscStart(); }


/* The vibration belongs to the pad rather than to the transport, so it lives here even though the two are
   usually used together: the pad answers a refused press, and the transport asks it to. */

/// Once, on both motors: the pad's answer to "there is nobody listening over there".
static void padBuzz() {
    ControllerPtr p = pad();
    if (p) p->playDualRumble(0, LINK_BUZZ_MS, LINK_BUZZ_STRONG / 2, LINK_BUZZ_STRONG);
}
// The policy. The mover owns what the sticks are asking for; the controller owns how to reach it.
// Nothing else in this sketch touches the setpoint, and neither of these knows about the pad, the
// servos or the bus -- which is why the same two headers compile into the desktop test.
static ctrl::SetpointMover   gMover;
static ctrl::Xyz34Controller gCtrl;


// ═══════════════════════════════════════════════════
//  URT-2
// ═══════════════════════════════════════════════════
/* The servo bus pins live in configuration.h, section 19. */
SMS_STS sms_sts;

uint8_t ids[NUM_SERVOS] = {1, 2, 3, 4, 5, 6};   /* the servo bus, not a setting */





// ═══════════════════════════════════════════════════
//  Driving modes
// ═══════════════════════════════════════════════════
enum DrivingMode {
    DRIVING_MODE_012345        = 0,
    DRIVING_MODE_IK_XYZ34      = 1,
    DRIVING_MODE_IK_THETA_RZ34 = 2,
    DRIVING_MODE_COUNT         = 3,
};

// ═══════════════════════════════════════════════════
//  State
// ═══════════════════════════════════════════════════
// ── Which solver ─────────────────────────────────────────────────────────
// true  : closed form for the PROJECTION of the fixed-jaw tip onto the wrist_roll axis.
//         Eight trig calls, no iteration, and no fallback: when it reports that there is no
//         solution inside the joint limits, that is the answer.
// false : the iterative solver, as before.
//
// The robot behaves the same either way. What changes is what is being aimed at -- the
// projection point sits about a centimetre from the jaw tip -- and, because the closed form
// either lands or refuses, the desired position is kept somewhere solvable instead of drifting
// into a request the arm can never satisfy.

float    desiredPos[NUM_SERVOS] = {};
uint16_t rawPos[NUM_SERVOS]    = {};
bool     torqueOn    = false;
bool     homing      = false;
uint32_t homingStart = 0;
bool     triPrev     = false;
bool     sqPrev      = false;
bool     crossPrev   = false;
bool     selPrev     = false;
bool     upPrev      = false;
bool     leftPrev    = false;   /* the speed factor steps once per press, so each edge needs its own memory */
bool     rightPrev   = false;
bool     downPrev    = false;
bool     cirPrev     = false;
bool     stPrev      = false;
uint32_t lastTick    = 0;
int      drivingMode = DRIVING_MODE_012345;

/* ── The speed factor, one per mode ───────────────────────────────────────────────────────────────────────
   Stored as an INDEX, not as a float that gets added to.  Ten steps of 0.2f do not make 2.0f in binary
   floating point -- they make 1.9999995 or 2.0000005, and a factor that drifts by a millionth every press
   is a factor that is no longer the number printed on the page.  An index runs 1..12 and the factor is
   index * 0.2f, so the set of values is exactly the twelve that were asked for and nothing in between,
   the clamp is a comparison against two integers rather than a comparison against 2.4f, and 1.0 is on the
   grid because it is five steps.

   The factor multiplies every `speed` in the tuning that enters the mover -- axes, polar, and the grip.
   That is the one place all of them pass through, so one number covers the sticks, L1/L2, R1/R2 and both
   rotations without a single call site being touched. */
static int         gSpeedIdx[DRIVING_MODE_COUNT] = { SPEED_IDX_STEP, SPEED_IDX_STEP, SPEED_IDX_STEP };

static float speedFactor(int mode) {
    if (mode < 0 || mode >= DRIVING_MODE_COUNT) return 1.0f;
    return (float)gSpeedIdx[mode] * SPEED_IDX_WIDTH;
}

/// The tuning with every speed scaled.  Copied, not edited in place: ctrl::tune_xyz() returns a
/// constant, and scaling it where it lives would scale it for every mode at once.
static ctrl::MoverTune tuneScaled(int mode) {
    ctrl::MoverTune t = (mode == DRIVING_MODE_IK_THETA_RZ34) ? ctrl::tune_polar() : ctrl::tune_xyz();
    const float f = speedFactor(mode);
    for (int i = 0; i < 5; i++) {
        t.ax[i].speed  *= f;
        t.pol[i].speed *= f;
    }
    t.grip.speed *= f;
    return t;
}

/// One step of the speed factor, in the mode named.  Returns what the factor is now, so the caller can say
/// it without computing it a second time.  The button must be released before the next step, which is what
/// the caller's edge detection guarantees -- and the clamp lives here rather than at the call sites, so
/// there is one place that knows what the ends are.
static float speedStep(int mode, int direction) {
    int& idx = gSpeedIdx[mode];
    idx += direction;
    if (idx < SPEED_IDX_MIN) idx = SPEED_IDX_MIN;
    if (idx > SPEED_IDX_MAX) idx = SPEED_IDX_MAX;
    return speedFactor(mode);
}

static const char* speedLabel(int mode) {
    static char buf[16];
    snprintf(buf, sizeof(buf), "%.1f", speedFactor(mode));
    return buf;
}

// ── IK mode state ───────────────────────────────────
float ik_desired_x     = 0.0f;   // XYZ mode
float ik_desired_y     = 0.0f;
float ik_desired_z     = 0.0f;
float ik_desired_a3    = 0.0f;
float ik_desired_a4    = 0.0f;
float ik_desired_theta = 0.0f;  // Theta-R-Z mode
float ik_desired_r     = 0.0f;

// ═══════════════════════════════════════════════════
//  Helpers
// ═══════════════════════════════════════════════════
uint16_t radToServo(float rad) {
    float t = (rad + PI) / (2.0f * PI);
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    return (uint16_t)(t * 4095.0f);
}

float servoToRad(uint16_t servo) {
    return (servo / 4095.0f) * 2.0f * PI - PI;
}

float fClamp(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

float deadband(float val, float threshold) {
    if (fabsf(val) <= threshold) return 0.0f;
    return val - copysignf(threshold, val);
}

// ═══════════════════════════════════════════════════════════════════════════
//  The command safety sphere.  Every joint command in this sketch passes through here.
//
//  A command is a position the servos are asked to reach, and the distance between what is asked and
//  where the arm is what the PID has to absorb.  Left unbounded, one press can ask for a metre of travel
//  and the servos are asked to cover it at once.  So the command is kept inside a sphere around the
//  pose the arm is actually in, and the target is re-aimed every tick instead.
//
//  Two spheres, because the two things are not the same kind of motion:
//
//     the five axes   radius SAFE_RADIUS_AXES, projected RADIALY.  Scaling the whole vector keeps the
//                      pose the arm is heading for and shortens the trip; clamping each coordinate
//                      separately would bend the direction and ask for a pose nothing intended.
//     the gripper     radius SAFE_RADIUS_GRIP.  A sphere in one dimension is an interval, so this is
//                      the same rule with one coordinate.
//
//  What this buys is a bound that holds under a crash.  The arm cannot have travelled further than the
//  radius by the time the board stops, whatever the board was in the middle of -- which is the whole
//  point once moves arrive from the wifi interface or from a pre-planned trajectory, where a target can
//  be arbitrarily far from where the arm is.
//
//  The joint limits are applied after the projection, which cannot undo it: the current pose is inside
//  the limits, and clamping a point to a convex set that contains it can only bring it closer.
// ═══════════════════════════════════════════════════════════════════════════
/* 0.2 rad felt sluggish: changing the wrist orientation in place moved the tip, because a short radius
   spends most of the sphere on the rotation and the projection drags the position with it.  0.5 is what
   was tried and kept -- more reactive, and the position holds when the arm turns on the spot. */
enum { SAFE_N_AXES = NUM_SERVOS - 1 };        /* everything that is not the gripper */

/// Where the arm is, in radians, from the measurements rather than from any setpoint.
void currentPoseRad(float q[6]) {
    for (int i = 0; i < SAFE_N_AXES; i++) q[i] = servoToRad(rawPos[i]);
    q[SAFE_N_AXES] = servoToRad(rawPos[SAFE_N_AXES]);
}

/// qCmd in, the command that may be sent out.  Nothing reaches the bus without passing through here.
void clampJointCommand(const float qCmd[NUM_SERVOS], float qOut[NUM_SERVOS]) {
    float qNow[NUM_SERVOS];
    currentPoseRad(qNow);

    // The five axes: one vector, projected onto the sphere rather than clamped coordinate by coordinate.
    float d[SAFE_N_AXES];
    float n2 = 0.0f;
    for (int i = 0; i < SAFE_N_AXES; i++) { d[i] = qCmd[i] - qNow[i]; n2 += d[i] * d[i]; }
    float n = sqrtf(n2);
    if (n > SAFE_RADIUS_AXES && n > 1e-9f) {
        float k = SAFE_RADIUS_AXES / n;              /* shorten the trip, keep its direction */
        for (int i = 0; i < SAFE_N_AXES; i++) d[i] *= k;
    }
    for (int i = 0; i < SAFE_N_AXES; i++)
        qOut[i] = fClamp(qNow[i] + d[i], JOINT_RANGES[i].min, JOINT_RANGES[i].max);

    // The gripper: its own sphere, which in one dimension is an interval.
    float dg = qCmd[SAFE_N_AXES] - qNow[SAFE_N_AXES];
    if (dg >  SAFE_RADIUS_GRIP) dg =  SAFE_RADIUS_GRIP;
    if (dg < -SAFE_RADIUS_GRIP) dg = -SAFE_RADIUS_GRIP;
    qOut[SAFE_N_AXES] = fClamp(qNow[SAFE_N_AXES] + dg,
                               JOINT_RANGES[SAFE_N_AXES].min, JOINT_RANGES[SAFE_N_AXES].max);
}

void enableTorqueAtCurrentPos() {
    /* The command is the pose the arm is in, so the sphere cannot shorten it -- but it goes through the
       same point as everything else, so the rule holds everywhere rather than everywhere but here. */
    float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
    currentPoseRad(qCmd);
    clampJointCommand(qCmd, qOut);
    s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) {
        pos[i] = (s16)radToServo(qOut[i]);
        spd[i] = CMD_SPEED;
        a[i]   = CMD_ACC;
    }
    sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
    for (int i = 0; i < NUM_SERVOS; i++)
        sms_sts.EnableTorque(ids[i], 1);
}



void readAllPositions() {
    uint8_t rxData[2];
    sms_sts.syncReadPacketTx(ids, NUM_SERVOS, SMS_STS_PRESENT_POSITION_L, 2);
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (sms_sts.syncReadPacketRx(ids[i], rxData) > 0)
            rawPos[i] = (uint16_t)sms_sts.syncReadRxPacketToWrod(0);
    }
}

// ═══════════════════════════════════════════════════
//  A move toward a target, and how it is judged
// ═══════════════════════════════════════════════════
/* A move ends when it stops making progress, not when a clock runs out.

   The clock was the bug: home was given a fixed time to arrive, so a move that needed longer than that
   was declared finished while the arm was still short of its target -- which is what was seen, home
   sometimes not reached.  A clock cannot know whether the arm is getting there.

   Progress can.  Every tick the distance to the target goes into a circular buffer, and the move is over
   when the distance has not improved by more than GOTO_EPS over the last GOTO_STALL seconds.  An arm that
   has arrived stops improving, so arriving ends the move on its own; an arm that is stuck against a limit
   or against itself ends it the same way, and neither case needs a duration to be guessed at.

   The distance is in radians over all six joints, so it is a joint-space number and not a metres one --
   the gripper is included, and a gripper that is half open reads as a third of a radian.  The window is
   held by TIME, not by a count of samples, so changing the tick rate changes nothing about it. */
/* Where the arm counts as having arrived, in radians over the six joints -- a joint-space number, the square
   root of the sum of the squares, not the largest single error.

   GOTO_SUCCESS was 0.02 for every move.  It was written before any homing had been measured, and measuring
   afterwards showed what it meant: across 79 homings in the logs, 0.02 rad was passed ZERO times.  The arm
   stopped between 0.0241 and 0.1100 rad, with a median of 0.0560 and a mean of 0.0562.

   So the thresholds below are read off that distribution and the fraction they pass is written down with
   them.  A tolerance is a claim about the arm; it should say how often the arm backs it up.

     0.06 rad   50 of 79   63%   -- the median; the typical case passes
     0.08 rad   71 of 79   90%   -- about the 90th percentile (0.0817); what is used
     0.10 rad   76 of 79   96%
     0.12 rad   79 of 79  100%

   HOME_SUCCESS is 0.08.  It is not a claim that the arm is that accurate: the per-joint line prints whatever
   the verdict is, and _2 has fallen short by 0.02 to 0.046 on every arm and in every log.  Raising the number
   makes the log quieter, not the arm better.

   Separately, 20 homings in the logs report began == stopped: the arm never moved at all.  A tolerance
   cannot tell that case from a good one -- one of them stopped at 0.0691 rad, comfortably inside 0.08 -- so
   the verdict asks two questions and prints both answers: did the arm get closer, and is it close enough.

   A trajectory is asked to arrive at a pose it was given, which is a different question, and it keeps 0.02
   until it has been measured the same way. */
/* How much closer the arm must have got for the move to count as having happened at all.  Half a
   milliradian: the joint readout is four decimals, so this is one digit of the number the log prints. */

struct GotoProgress {
    float    d[GOTO_WINDOW];       /* distance to the target */
    uint32_t t[GOTO_WINDOW];       /* when each was taken */
    uint16_t n;                    /* samples held, up to GOTO_WINDOW */
    uint16_t head;                 /* where the next one goes */
    uint32_t t0;                   /* when the move began */
    bool     active;
    float    start;                /* where the move began, for the report */

    /* How THIS instance judges, and not how the file judges in general.  The defaults are the ones every
       move here uses; the sequence of poses passes its own, because "this pose could not be reached" is a
       different failure from a goto that stops short, and it deserves its own numbers rather than a
       compromise between the two. */
    float    stallS;               /* seconds of no progress */
    float    epsR;                 /* rad; less improvement than this is not progress */

    GotoProgress(float stallS_ = GOTO_STALL, float epsR_ = GOTO_EPS)
        : stallS(stallS_), epsR(epsR_) {}

    void begin(float dist0) {
        n = 0; head = 0; active = true; start = dist0; t0 = micros();
        push(dist0);
    }
    void push(float dist) {
        d[head] = dist; t[head] = micros();
        head = (head + 1) % GOTO_WINDOW;
        if (n < GOTO_WINDOW) n++;
    }
    float now() const { return d[(head + GOTO_WINDOW - 1) % GOTO_WINDOW]; }

    /* Has the distance improved by more than GOTO_EPS over the last GOTO_STALL seconds?

       Two things this has to get right, and the first version got them both wrong.  Once the buffer
       wraps, its indices stop being chronological, so the reference sample is found by comparing its
       timestamp rather than by taking the first index in the window.  And a move is not judged before it
       has run for a whole window: early on, the reference is only milliseconds old, the improvement over
       those milliseconds is naturally below GOTO_EPS, and a slow move would be declared stalled at once. */
    bool stalled(uint32_t nowUs) const {
        if (!active || n < 2) return false;
        if (nowUs - t0 < (uint32_t)(stallS * 1e6f)) return false;
        int oldest = -1;
        for (uint16_t i = 0; i < n; i++) {
            if (nowUs - t[i] > (uint32_t)(stallS * 1e6f)) continue;
            if (oldest < 0 || t[i] < t[oldest]) oldest = i;
        }
        if (oldest < 0) return false;
        return (d[oldest] - now()) < epsR;
    }
};

static GotoProgress gGoto;
static float        gotoTarget[NUM_SERVOS];
static bool         gotoActive = false;

/// How far the arm is from the target it is being walked toward, in radians over the six joints.
float gotoDistance() {
    float q[NUM_SERVOS];
    currentPoseRad(q);
    float s = 0.0f;
    for (int i = 0; i < NUM_SERVOS; i++) { float e = gotoTarget[i] - q[i]; s += e * e; }
    return sqrtf(s);
}

void gotoBegin(const float target[NUM_SERVOS]) {
    for (int i = 0; i < NUM_SERVOS; i++) gotoTarget[i] = target[i];
    gGoto.begin(gotoDistance());
    gotoActive = true;
}

/// The move is over.  It is judged on where the arm actually stopped, and the two numbers that decide it
/// are printed: the distance at the stop and the threshold it was measured against.
void gotoEnd(const char* what, float tol) {
    if (!gotoActive) return;
    float dist = gGoto.now();
    /* Two questions, not one.  Did the arm get closer, and is it close enough?  A loose tolerance answers the
       second and says nothing about the first, and the logs hold the case that shows why: twenty homings
       report began == stopped, the arm never moved at all -- and one of them stopped at 0.0691 rad, which a
       tolerance of 0.08 would have called a success.  It did not move; it cannot be a success. */
    bool moved = (dist < gGoto.start - GOTO_MOVED_EPS);
    bool ok = moved && (dist <= tol);
    Serial.printf("[%s] stopped at %.4f rad (began %.4f, success <= %.4f, %s) -> %s\n",
                  what, dist, gGoto.start, tol,
                  moved ? "moved" : "NEVER MOVED", ok ? "SUCCESS" : "FAILURE");
    /* One number for six joints says how far off the arm was and nothing about where.  The log asked exactly
       that and could not be answered: "stopped at 0.0691 rad (began 0.0691)" is an arm that did not move at
       all, and "stopped at 0.0599 (began 0.0688)" is one that moved 9 milliradians and stopped -- the same
       word, FAILURE, for two different faults.  So the joints that are off are named, biggest first, and a
       joint that never moved is distinguishable from one that moved and fell short. */
    /* Printed whether the move passed or failed.  Raising the tolerance turns a FAILURE into a SUCCESS and
       the old code printed the joints only on a failure, so the change would have hidden the one joint that
       is always short instead of tolerating it. */
    {
        float q[NUM_SERVOS];
        currentPoseRad(q);
        int order[NUM_SERVOS];
        float err[NUM_SERVOS];
        for (int i = 0; i < NUM_SERVOS; i++) {
            err[i]   = gotoTarget[i] - q[i];
            order[i] = i;
        }
        for (int a = 0; a < NUM_SERVOS; a++)          /* selection, not a library sort: six slots */
            for (int b = a + 1; b < NUM_SERVOS; b++)
                if (fabsf(err[order[b]]) > fabsf(err[order[a]])) {
                    int t = order[a]; order[a] = order[b]; order[b] = t;
                }
        Serial.print("["); Serial.print(what); Serial.print("]   off by: ");
        for (int a = 0; a < NUM_SERVOS && fabsf(err[order[a]]) > 0.0005f; a++)
            Serial.printf("_%d %+.4f  ", order[a], err[order[a]]);
        Serial.println();
    }
    gotoActive = false;
}

/* ───────────────────────── record and replay ─────────────────────────

   One trajectory, in RAM, and nothing in flash: the point is to record what a hand does and play it back,
   and a hand does not want to wait for a filesystem.

   Thirty seconds, then, and getting there cost a change of units.

   The poses used to be stored as radians in floats.  They are stored now as servo counts in unsigned
   sixteen-bit values, which is not a lossy trade: every command in this sketch reaches the bus as
   (s16)radToServo(q), so the servo count IS the precision that exists.  A float held twenty-four bits of
   resolution about a number the hardware can only take in twelve.

   Twelve bytes a pose instead of twenty-four is what buys the length.  Seventy-five hundred poses at twenty-five
   poses a second is thirty seconds in nine kilobytes, where fifteen hundred poses at fifty a second would have
   been thirty-six and did not fit -- the linker had already refused a thousand floats with "region dram0_0_seg
   overflowed by 8024 bytes", and the heap the linker reports as free is not the same thing as room in the DRAM
   segment, which also holds the stack.

   Twenty-five poses a second is a quarter of a rotation per step at the fastest joint, which is visible if
   you look for it and is what the arm was going to do anyway: a servo command is quantised to 0.0015 rad and
   the servos themselves are slower than the tick.

   What is recorded depends on whether the arm is holding itself.  With torque on, the recorded pose is the
   one that was commanded: the arm's own sag is not part of what the operator asked for, and replaying the
   sag would replay a mistake.  With torque off the arm is not being commanded at all, so what there is to
   record is where it actually was. */

enum { TRAJ_IDLE = 0, TRAJ_TO_FIRST, TRAJ_ARMED, TRAJ_PLAY, TRAJ_PAUSE };

static int gPadSnap[12];      /* what the pad was doing when playback was stopped */

static u16    gTraj[TRAJ_CAPACITY][NUM_SERVOS];   /* servo counts, not radians */
static int    gTrajLen      = 0;     /* poses recorded */
static bool   gTrajStored   = false; /* is there anything to play */
static bool   gTrajRecord   = false; /* are we recording now */
static int    gTrajState    = TRAJ_IDLE;
static int    gTrajIdx      = 0;     /* the pose being played */
static bool   gTrajLoop     = false;
static uint32_t gTrajHoldSince = 0;   /* when START was last released, for the long press */
static bool     gLongLatch = false;   /* has this hold already toggled looping */
static uint32_t gTrajLastUs    = 0;   /* when the last pose was taken, for the twenty-five a second */
static uint32_t gTrajStepUs    = 0;   /* when the last pose was PLAYED, which is a different clock */

/* Declared here because the sequence of poses below commands through it, and it is defined further down
   with the rest of the trajectory.  The sketch's own prototype insertion does not cover a call from a
   function defined above the definition in a header that is included in the middle of the file. */
static void trajCommand(const float q[NUM_SERVOS]);

/* The pose this arm last asked its servos for.  It is tracked here rather than read from desiredPos
   because desiredPos is only the setpoint in direct mode: in the IK modes the mover owns the target and
   the solver answers each tick, so sending desiredPos there would send wherever the arm was last in
   direct mode.  Every site that writes to the bus records what it asked for. */
float gCmdPose[NUM_SERVOS] = {};

/* The wifi transport.  Included here and not at the top of the sketch because it reads everything above
   this line -- NUM_SERVOS, servoToRad, padBuzz, rawPos, gCmdPose, torqueOn -- and nothing below it. */
#include "bt_gates.h"          /* the two bluetooth gates, read from flash */
#include "link_transport.h"

/// Create the network, or join one that already exists.  Both arms run this, so whoever arrives first
/// makes the network and the other joins it; started together they would both make one, and restarting
/// the second resolves it.
/* The link is one role or the other, and the role is remembered.

   Doing both at once is what broke it, and the log said so with addresses: the station came up at
   192.168.4.2 behind gateway 192.168.4.1, which is where this board's own access point lives.  It had
   joined its own network, so two interfaces sat on one subnet behind one gateway and the stack could not
   choose which one a broadcast leaves by.  The thousands of failed endPacket() calls were that collision.

   The other failure was the guest.  NO_AP_FOUND, over and over: it scanned for a network that did not
   exist yet, gave up, and left it at that.  Both roles now sit on one fixed channel, and a guest that is
   not in makes a fresh attempt every few seconds -- so the network appearing later, or an arm being
   restarted, is absorbed without anybody touching anything.

   A host runs no station interface at all, which removes the self-join and the collision by construction
   rather than by detection.  A guest runs no access point, so it cannot join itself either.

   The role is kept in flash so that restarting either arm comes back as it was: that is what "transparent"
   has to mean here, since an arm that forgets its role after a reboot needs a hand on the dpad. */
// ═══════════════════════════════════════════════════
//  IK: current joints as REAL[5]
// ═══════════════════════════════════════════════════
void getCurrentJoints(REAL q[5]) {
    for (int i = 0; i < 5; i++)
        q[i] = (REAL)servoToRad(rawPos[i]);
}

// ═══════════════════════════════════════════════════
//  IK: hemisphere guard helpers
// ═══════════════════════════════════════════════════

// Is a candidate point inside the z >= 0 hemisphere of radius R?
bool inHemisphere(float x, float y, float z, float R) {
    return z >= 0.0f && (x*x + y*y + z*z) <= R*R;
}

// Hard clamp (used only on reset / mode entry, so the IK state always
// starts inside the hemisphere). This is the only place we scale onto
// the sphere surface; the per-axis guard never reprojects.
void hardClampToHemisphere(float& x, float& y, float& z, float R) {
    if (z < 0.0f) z = 0.0f;
    float d = sqrtf(x*x + y*y + z*z);
    if (d > R && d > 1e-9f) {
        float s = R / d;
        x *= s; y *= s; z *= s;
    }
}

// Clamp the solve target into a sphere of IK_STEP_RADIUS centered on
// the current tip. If the desired point is already inside the step
// sphere, it is used as-is.
void projectSolverTarget(const REAL tip[3], float tx, float ty, float tz,
                         float& ox, float& oy, float& oz) {
    float dx = tx - (float)tip[0];
    float dy = ty - (float)tip[1];
    float dz = tz - (float)tip[2];
    float d  = sqrtf(dx*dx + dy*dy + dz*dz);
    if (d > IK_STEP_RADIUS) {
        if (d < 1e-9f) { dx = IK_STEP_RADIUS; dy = 0.0f; dz = 0.0f; }
        else {
            float s = IK_STEP_RADIUS / d;
            dx *= s; dy *= s; dz *= s;
        }
    }
    ox = (float)tip[0] + dx;
    oy = (float)tip[1] + dy;
    oz = (float)tip[2] + dz;
}

// Reset desired tip position to the current FK tip (X button / mode entry)
/// Put the setpoint on the arm where it ACTUALLY is. The X button and mode entry want this: the
/// accumulated target stops meaning anything the moment the arm is moved by hand or by homing.
/// The mover keeps the wrist angles and the gripper setpoint with the rest of its state, so one
/// call covers all of it where the old version had to sync three things by hand.
void ctrl_reset_to(float const qWant[6]) {
    REAL tip[3];
    ik_fk_tip_pos(qWant, tip);
    gMover.reset(qWant, tip);
}

void resetDesiredFromFK() {
    REAL q[6];
    getCurrentJoints(q);              // fills 0..4
    q[5] = servoToRad(rawPos[5]);     // measured gripper, so the rate clamp has its anchor
    ctrl_reset_to(q);
}

// ═══════════════════════════════════════════════════
//  IK: init desired from current FK (both IK modes)
// ═══════════════════════════════════════════════════
void ik_init_desired() {
    // One reset covers the tip, the wrist and the gripper, so there is nothing left to sync.
    resetDesiredFromFK();
}

// ═══════════════════════════════════════════════════
//  IK: direct-mode-style rate clamp for an accumulated
//  desired angle: confined to actual ± limRange (scaled
//  by input magnitude), then clamped to the joint's
//  global soft limits (same as direct_drive_tick)
// ═══════════════════════════════════════════════════
float directLikeAngleClamp(float desired, float actual,
                           float input, float inputMax, int jointIdx) {
    float mag      = fabsf(input) / inputMax;
    float limRange = MIN_FORCE + (MAX_FORCE - MIN_FORCE) * mag;

    float v = fClamp(desired, actual - limRange, actual + limRange);
    return fClamp(v, JOINT_RANGES[jointIdx].min, JOINT_RANGES[jointIdx].max);
}

// ═══════════════════════════════════════════════════
//  IK: residual norm of a candidate solution (same
//  weighting as the LM solver) — used to compare
//  attempts whose solver-returned residual isn't valid






// ═══════════════════════════════════════════════════
//  Mode 1 tick: IK XYZ34
// ═══════════════════════════════════════════════════
// ═══════════════════════════════════════════════════
//  Policy plumbing: tune once, tick through both classes
// ═══════════════════════════════════════════════════
// ── Adapters for the closed form ────────────────────────────────────────
// The controller speaks floats and the kinematics speaks REAL, and the closed form needs the joint
// box, which lives in this sketch rather than in the kinematics.
static bool projClosedForm(const float tgt[3], const float ang[2],
                           const float qCur[5], float qOut[5]) {
    REAL t[3] = { (REAL)tgt[0], (REAL)tgt[1], (REAL)tgt[2] };
    REAL lo[5], hi[5];
    for (int i = 0; i < 5; i++) {
        lo[i] = (REAL)JOINT_RANGES[i].min;
        hi[i] = (REAL)JOINT_RANGES[i].max;
    }
    REAL q[5];
    REAL cur[5];
    for (int i = 0; i < 5; i++) cur[i] = (REAL)qCur[i];
    if (!proj_ik_solve(q, t, (REAL)ang[0], (REAL)ang[1], lo, hi, cur)) return false;
    for (int i = 0; i < 5; i++) qOut[i] = (float)q[i];
    return true;
}

/// The mover's oracle: does this point have a solution at this wrist angle?  The pose passed is the
/// arm's own, so the oracle asks about the solution the arm would actually take.
static bool projReachable(const float tgt[3], float a3, float a4) {
    float ang[2] = { a3, a4 };
    REAL cur[5];
    REAL q[5];
    getCurrentJoints(cur);
    return projClosedForm(tgt, ang, cur, q);
}

static void ctrl_init() {
    if (UseFixedJawProjectionIK) {
        proj_ik_init();                                  ///< derive the constants from the chain
        gMover.reachability(projReachable);              ///< keep the desired position solvable
    }
    gMover.tune(tuneScaled(drivingMode));
    gCtrl.tune(ctrl::tune_ctl());
    ctrl::SolverHooks hk = { ik_fk_tip_pos, ik_residual_norm, ik_solve_lm, ik_table_seed, nullptr };
    if (UseFixedJawProjectionIK) hk.proj = projClosedForm;   ///< installed: the ONLY solver used
    gCtrl.hooks(hk);
    // This sketch keeps its own constants for the modes that do not go through the classes (direct
    // joint control), so the tuning file can drift away from them. Report it instead of letting
    // the offline test quietly measure numbers the robot does not use.
    ctrl::SketchConsts sk = {};
    sk.lam = IK_LAM; sk.weight = IK_WEIGHT; sk.tol = IK_TOL; sk.retryRes = IK_RETRY_RES;
    sk.sphereR = IK_SPHERE_R; sk.stepRadius = IK_STEP_RADIUS;
    sk.minForce = MIN_FORCE; sk.maxForce = MAX_FORCE;
    sk.polarMin = IKTRZ_R_MIN; sk.polarMax = IKTRZ_R_MAX;
    sk.maxIter = IK_MAX_ITER;
    sk.xyzSpeed[0] = IKXYZ_X.speed; sk.xyzSpeed[1] = IKXYZ_Y.speed;
    sk.xyzSpeed[2] = IKXYZ_Z.speed; sk.xyzSpeed[3] = IKXYZ_A3.speed;
    sk.xyzSpeed[4] = IKXYZ_A4.speed;
    sk.polSpeed[0] = IKTRZ_THETA.speed; sk.polSpeed[1] = IKTRZ_R.speed;
    sk.polSpeed[2] = IKTRZ_Z.speed;     sk.polSpeed[3] = IKTRZ_A3.speed;
    sk.polSpeed[4] = IKTRZ_A4.speed;
    sk.gripSpeed = IKXYZ_GRIP.speed;
    const char* bad = ctrl::tune_check(sk);
    if (bad) Serial.printf("POLICY TUNING MISMATCH: %s\n", bad);
}

/// One 50 Hz tick. `in` is the deadbanded pad. The servo write stays here because the classes must
/// not know about the bus.
static void ctrl_tick(const ctrl::MoverInput& in) {
    REAL q[6];
    getCurrentJoints(q);                 // fills 0..4
    q[5] = servoToRad(rawPos[5]);        // measured gripper, for the rate clamp
    REAL tip[3];
    ik_fk_tip_pos(q, tip);
    if (!gMover.live()) gMover.reset(q, tip);
    gMover.step(in, q, tip);
    REAL tgt[3];
    gMover.target(tip, tgt);
    REAL ang[2] = { gMover.a3(), gMover.a4() };
    REAL qc[5];
    gCtrl.solve(q, tgt, ang, qc, NULL);

    /* The solver's answer is a command, and it goes through the sphere like any other.  What it asks for
       can be arbitrarily far -- a wifi move or a planned trajectory can name a pose metres away -- and
       the sphere is what turns that into a walk. */
    float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
    for (int i = 0; i < SAFE_N_AXES; i++) qCmd[i] = qc[i];
    qCmd[SAFE_N_AXES] = gMover.grip();
    clampJointCommand(qCmd, qOut);
    for (int i = 0; i < NUM_SERVOS; i++) gCmdPose[i] = qOut[i];

    s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) { pos[i] = (s16)radToServo(qOut[i]); spd[i] = CMD_SPEED; a[i] = CMD_ACC; }
    sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
}

void ik_control_tick() {
    const float D = IKXYZ_X.deadband, D2 = IKXYZ_Z.deadband, DG = IKXYZ_GRIP.deadband;
    ctrl::MoverInput in = {};
    in.lx = deadband((float)padStickLx(), D);
    in.ly = deadband((float)padStickLy(), D);
    in.rx = deadband((float)padStickRx(), D);
    in.ry = deadband((float)padStickRy(), D);
    in.l1 = deadband((float)padL1(), D2);
    in.l2 = deadband((float)padL2(), D2);
    in.r1 = deadband((float)padR1(), DG);
    in.r2 = deadband((float)padR2(), DG);
    gMover.tune(tuneScaled(drivingMode));
    ctrl_tick(in);
}

// ═══════════════════════════════════════════════════
//  Mode 2 tick: IK Theta-R-Z34
// ═══════════════════════════════════════════════════
void ik_thetarz_control_tick() {
    const float D = IKTRZ_THETA.deadband, D2 = IKTRZ_Z.deadband, DG = IKTRZ_GRIP.deadband;
    ctrl::MoverInput in = {};
    in.lx = deadband((float)padStickLx(), D);
    in.ly = deadband((float)padStickLy(), D);
    in.rx = deadband((float)padStickRx(), D);
    in.ry = deadband((float)padStickRy(), D);
    in.l1 = deadband((float)padL1(), D2);
    in.l2 = deadband((float)padL2(), D2);
    in.r1 = deadband((float)padR1(), DG);
    in.r2 = deadband((float)padR2(), DG);
    gMover.tune(tuneScaled(drivingMode));
    ctrl_tick(in);
}

// ═══════════════════════════════════════════════════
//  Mode 0 tick: direct drive (original mode)
// ═══════════════════════════════════════════════════
void direct_drive_tick() {
    float inputs[NUM_SERVOS];

    inputs[0] = deadband((float)padStickLx(), DIRECT_AXES[0].deadband);
    inputs[1] = deadband((float)padStickLy(), DIRECT_AXES[1].deadband);
    inputs[2] = deadband((float)padStickRx(), DIRECT_AXES[2].deadband);
    inputs[3] = deadband((float)padStickRy(), DIRECT_AXES[3].deadband);

    float l1 = deadband((float)padL1(), DIRECT_AXES[4].deadband);
    float l2 = deadband((float)padL2(), DIRECT_AXES[4].deadband);
    inputs[4] = l2 - l1;

    float r1 = deadband((float)padR1(), DIRECT_AXES[5].deadband);
    float r2 = deadband((float)padR2(), DIRECT_AXES[5].deadband);
    inputs[5] = r1 - r2;

    for (int i = 0; i < NUM_SERVOS; i++) {
        float currentPos = servoToRad(rawPos[i]);

        desiredPos[i] += DIRECT_AXES[i].sign * DIRECT_AXES[i].speed * inputs[i];

        float mag      = fabsf(inputs[i]) / DIRECT_AXES[i].inputMax;
        float limRange = MIN_FORCE + (MAX_FORCE - MIN_FORCE) * mag;

        desiredPos[i] = fClamp(desiredPos[i],
                                currentPos - limRange,
                                currentPos + limRange);
        desiredPos[i] = fClamp(desiredPos[i],
                                JOINT_RANGES[i].min,
                                JOINT_RANGES[i].max);
    }

    /* The clamped command is written back into the setpoint.  Clamping only what is sent would let the
       setpoint run away while the arm creeps after it, and the moment the input stopped the arm would
       carry on toward a place the pad never asked for. */
    float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) qCmd[i] = desiredPos[i];
    clampJointCommand(qCmd, qOut);
    for (int i = 0; i < NUM_SERVOS; i++) { desiredPos[i] = qOut[i]; gCmdPose[i] = qOut[i]; }

    s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) {
        pos[i] = (s16)radToServo(desiredPos[i]);
        spd[i] = CMD_SPEED;
        a[i]   = CMD_ACC;
    }
    sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
}

// ═══════════════════════════════════════════════════
void setup() {
    ctrl_init();

    /* The wifi library logs every radio event at DEBUG, and those events are handled on the system event
       task -- the one whose stack canary tripped.  Formatting a line there costs that task's stack, so the
       debug lines are not only noise in the log, they are work done on the smallest stack in the system.
       Everything we print goes to Serial and is unaffected. */
    esp_log_level_set("*", ESP_LOG_WARN);

    Serial.begin(921600);

    /* One line, and it is here rather than anywhere later because the flag is read further down this same
       function: a setting whose stored value is read after the code that uses it is a setting that is always
       one boot behind.  Read-only, no radio touched, nothing on the boot path changed around it. */
    linkWifiBootLoad();

    /* BluePad32 owns the connection now.  It needs update() called every pass of loop(), which the
       tick gate below would otherwise skip, so update() goes at the very top of loop(). */
    padButtonsForget();                 /* nothing judged yet, and every ramp starts at rest */
    BP32.enableVirtualDevice(false);
    BP32.setup(&padOnConnect, &padOnDisconnect);
    /* Neither gate is decided here.  Both are read from flash -- the same preferences that hold the saved
       remotes -- and both have a button on the page.  A hard-coded true here would have meant the arm
       welcomed any pad that could pair, whatever the operator had asked for. */
    btGatesLoad();
    btRemotesPushToStack();
    BP32.enableNewBluetoothConnections(gEnableNewBluetoothConnections);
    btGateApply();

    /* BluePad32 has no getAddress().  The address to write into the pad is read from the MAC instead,
       which is the same six bytes and does not depend on which stack owns the controller. */
    uint8_t mac[6] = {0};
    esp_err_t mac_rc = esp_read_mac(mac, ESP_MAC_BT);

    /* Seeded from the six bytes of this board's own bluetooth address, before anything else can ask for a
       random number.  Two boards switched on together would otherwise draw the same waiting time from the
       same starting point and collide again -- which is the whole point of waiting.

       All six bytes go into it, not the last one: the last byte differs, but a seed made of one byte takes
       256 values and two boards drawn from 256 collide often enough to matter.  Folded six ways the seed has
       the full 48 bits, so two boards are as unlikely to draw the same wait as they are to share an address.

       Not millis(), and not an unseeded rand(): millis() at power-on is near zero on both boards, and an
       unseeded rand() returns the same first value on both.  Either would reproduce the collision exactly. */
    uint32_t seed = 0;
    for (int i = 0; i < 6; i++) seed = (seed << 8) | mac[i];
    if (seed == 0) {
        /* The read failed, so mac[] is all zeros -- and folding six zero bytes gives zero, which would give
           both boards the same seed and put them back at the same decision at the same moment.  The sketch
           prints that it could not read the address, so this is a case that happens rather than one that
           cannot.  ESP.getEfuseMac() reads the same identity from the efuse through a different path; if even
           that is zero, the board has no identity to seed from and the best left is the time it woke up. */
        seed = (uint32_t)ESP.getEfuseMac();
        if (seed == 0) {
            seed = (uint32_t)(micros() & 0xFFFFFFFF);
            ::printf("[link] WARNING: no identity to seed from -- using the time this board woke up\n");
        }
    }
    randomSeed(seed);
    /* Kept, because the interesting question later is which remote belongs to which arm.  A pad paired to
       one board does not come back to the other, and the log of 15:39:26 showed both pads leaving together
       and neither arm ever hearing one again.  Naming this board is what makes that visible. */
    if (mac_rc == ESP_OK) {
        snprintf(gThisBtAddress, sizeof(gThisBtAddress), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    Serial.println("ESP32 bluetooth address : ");
    if (mac_rc == ESP_OK) {
        char macs[18];
        snprintf(macs, sizeof(macs), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        Serial.println(macs);
    } else {
        Serial.printf("(could not read it, esp_read_mac returned %d)\n", (int)mac_rc);
    }
    Serial.println("Set this address in the remote controller using sixaxispair tool");
    Serial.println("Then hold the pad's PS button to connect it; the first pairing may need Home + X.");
    Serial.println();
    /* The radio is not brought up here unless the flag asks for it, or unless there is no way in without it.

       There are three ways to be locked out of a board, and every one of them ends at a reflash unless the
       radio comes up on its own:

         1. no paired pad, new connections refused  -- nothing can ever connect, so nothing can press the
            dpad that would bring the network up
         2. the list enforced and empty             -- the stack admits nobody, not even a pad already paired
         3. StartWifiOnBoot false                   -- and the only other way up is that dpad press

       Each of those is a reasonable thing to want on its own.  Together they leave no path to the page that
       changes them, and a board with no path to its own settings is a board with one setting: the one it was
       flashed with.  So a board that cannot be reached asks for the radio anyway.

       It is the last resort and not the default -- a board that CAN be reached keeps its own choice, because
       a radio that comes up on its own is a radio that is on when the operator did not ask for it. */
    if (areWeInALockedOutOfWifiConfiguration()) {
        ::printf("[link] no way in without the radio -- starting it anyway so the settings can still be "
                 "reached\n");
    }
    if (StartWifiOnBoot) {
        /* The same rule the dpad uses, so a board switched on and a board told to send end up on the same
           network.  One rule for both is the point: two rules are two ways to disagree about which network the
           pair is on, and that is how the pair ended up with two networks and no bridge between them. */
        linkRelaunchNetwork();
    }

    Serial2.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
    sms_sts.pSerial = &Serial2;
    delay(1000);

    readAllPositions();
    for (int i = 0; i < NUM_SERVOS; i++)
        desiredPos[i] = servoToRad(rawPos[i]);

    // ── IK smoke test with timing ────────────────────
    {
        Serial.println();
        Serial.println("[IK] Running LM solve smoke test with timing...");
        REAL q[5] = { REAL(0.0), REAL(0.0), REAL(0.0), REAL(0.0), REAL(0.0) };
        REAL fk_pos[3];
        ik_fk_tip_pos(q, fk_pos);
        REAL target[3] = { fk_pos[0] + REAL(0.01), fk_pos[1] + REAL(0.005), fk_pos[2] - REAL(0.005) };
        REAL t_ang[2] = { REAL(0.0), REAL(0.0) };
        REAL lo[5] = { REAL(-1.91986), REAL(-1.74533), REAL(-1.69), REAL(-1.65806), REAL(-2.74385) };
        REAL hi[5] = { REAL(1.91986),  REAL(1.74533),  REAL(1.69),  REAL(1.65806),  REAL(2.84121) };
        REAL q_sol[5]; int n_iter; REAL res;

        const int N_RUNS = 20;
        uint32_t t0 = micros();
        for (int i = 0; i < N_RUNS; i++) {
            ik_solve_lm(q, target, t_ang, REAL(1e-4), REAL(1.0), 20, REAL(1e-8), lo, hi, q_sol, &n_iter, &res);
        }
        uint32_t total_us = micros() - t0;
        float per_solve_us = (float)total_us / N_RUNS;
        float per_iter_us  = n_iter > 0 ? per_solve_us / (float)n_iter : per_solve_us;

        REAL fk_sol[3]; ik_fk_tip_pos(q_sol, fk_sol);
        REAL dx = fk_sol[0]-target[0], dy = fk_sol[1]-target[1], dz = fk_sol[2]-target[2];
        REAL pos_err = sqrt(dx*dx+dy*dy+dz*dz);

        Serial.print("[IK] pos_err="); Serial.print(pos_err, 8);
        Serial.print("  n_iter="); Serial.print(n_iter);
        Serial.print("  res="); Serial.println(res, 8);
        Serial.print("[IK] runs="); Serial.print(N_RUNS);
        Serial.print("  avg per solve="); Serial.print(per_solve_us, 1); Serial.print(" us");
        Serial.print("  avg per iter="); Serial.print(per_iter_us, 1); Serial.println(" us");
        Serial.print("[IK] control tick budget="); Serial.print(TICK_US); Serial.println(" us");
        Serial.println("[IK] Smoke test done.");
        Serial.println();
    }

    Serial.println("lx,ly,rx,ry,l1,l2,r1,r2,raw1,raw2,raw3,raw4,raw5,raw6,des1,des2,des3,des4,des5,des6,mode");
    Serial.println("PS3 + URT-2 | Modes: SELECT cycles [0]=Direct [1]=IK-XYZ34 [2]=IK-ThetaRZ34 | X=reset target");
    /* The factor belongs to a mode and starts at 1.0 in all three, so saying it once at boot is saying
       something an operator can check against the page. */
    Serial.println("LEFT/RIGHT arrows step the speed factor: 0.2 to 2.4 by 0.2, one per mode.");
    Serial.println("O = record a trajectory (press again to stop) | START = to the first pose, then play,");
    Serial.println("then hold; hold START over a second to play it in a loop.  One trajectory, in RAM.");
    Serial.println("Waiting for controller...");
    Serial.println();
    Serial.println("Serial is 921600.");
}

/* ───────────────────────── a sequence of poses ─────────────────────────

   A different way of teaching the arm, and it is the one that suits slow work.  Instead of recording the
   movement, you move the arm somewhere, hold circle for as long as you want it to stay there, and let go:
   the pose is what you recorded and the length of the press is how long the arm keeps it.  Fifty of those.

   Entered with circle and start together -- circle first, then start before letting circle go -- because
   start on its own means "play", and the chord is the only way to say "not that". */

/* How a pose is judged as reached.  The same reasoning as every other move here -- a distance that stops
   improving is a move that is over -- with numbers of its own, because a pose the arm cannot get to is a
   different failure from a goto that stops short and deserves its own thresholds. */
/* Measured by hand, not chosen: 0.05 was refused on a real arm, and 0.2 is what the arm actually reaches.
   The tolerance is a statement about the hardware, so the number belongs to whoever watched it move. */

enum { SEQ_MOVING = 0, SEQ_HOLDING = 1 };

static u16    gSeqPoses[SEQ_CAPACITY][NUM_SERVOS];
static u16    gSeqDwell[SEQ_CAPACITY];        /* milliseconds to stay in the pose */
static int    gSeqLen       = 0;
static bool   gSeqStored    = false;
static bool   gSeqMode      = false;          /* circle records poses rather than a video */
static bool   gSeqHolding   = false;          /* circle is down: its length is being timed */
static uint32_t gSeqPressUs = 0;
static bool   gSeqPlaying   = false;
static int    gSeqIdx       = 0;
static uint32_t gSeqUntilUs = 0;   /* when the pause ends, in the holding phase */
static int    gSeqPhase     = SEQ_MOVING;
static GotoProgress gSeqGoto(SEQ_GOTO_STALL, SEQ_GOTO_EPS);

static void seqBegin() {
    gSeqMode      = true;
    gSeqLen       = 0;
    gSeqStored    = false;
    gSeqPlaying   = false;
    gSeqIdx       = 0;
    gSeqHolding   = false;
    gTrajRecord   = false;                    /* not a video recording at the same time */
    gTrajState    = TRAJ_IDLE;
    Serial.println("[SEQ] pose recording -- press CIRCLE to take a pose, hold it for the pause you want");
}

/// Circle went down: take the pose, and start timing how long the arm is to keep it.
static void seqTakePose() {
    if (gSeqLen >= SEQ_CAPACITY) {
        Serial.printf("[SEQ] full -- %d poses is the limit\n", SEQ_CAPACITY);
        return;
    }
    if (torqueOn) { for (int i = 0; i < NUM_SERVOS; i++) gSeqPoses[gSeqLen][i] = (u16)radToServo(gCmdPose[i]); }
    else          { for (int i = 0; i < NUM_SERVOS; i++) gSeqPoses[gSeqLen][i] = (u16)radToServo(servoToRad(rawPos[i])); }
    gSeqHolding   = true;
    gSeqPressUs   = micros();
    Serial.printf("[SEQ] pose %d taken\n", gSeqLen + 1);
}

/// Circle came up: the length of the press is the pause, and the pose is finished.
static void seqEndPose() {
    if (!gSeqHolding) return;
    uint32_t ms = (micros() - gSeqPressUs) / 1000;
    if (ms > SEQ_MAX_DWELL_MS) ms = SEQ_MAX_DWELL_MS;
    gSeqDwell[gSeqLen] = (u16)ms;
    gSeqLen++;
    gSeqStored = true;
    gSeqHolding = false;
    Serial.printf("[SEQ] pose %d kept -- %lu ms in it\n", gSeqLen, (unsigned long)ms);
}

/// One pose, in two phases: get there, and then stay.
///
/// The pause used to start the moment the pose was commanded, which meant it started while the arm was
/// still travelling.  A pose held for one second was reached after one second of travel and let go of
/// immediately, so the arm appeared to skip poses.  The clock now starts when the arm has arrived, and
/// arrival is judged the way every move here is judged -- a distance that stops improving -- rather than on
/// a timer that runs out.
static void seqPlayTick() {
    float q[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) q[i] = servoToRad((int)gSeqPoses[gSeqIdx][i]);

    if (gSeqPhase == SEQ_MOVING) {
        trajCommand(q);
        /* gotoBegin sets what the distance is measured against; gSeqGoto is a SEPARATE progress window, and
           it has to be started as well.  Starting only the first is how the first version of this failed:
           the window was never active, so it never reported a stall, and the arm travelled forever. */
        if (!gotoActive) { gotoBegin(q); gSeqGoto.begin(gotoDistance()); }
        gSeqGoto.push(gotoDistance());
        if (!gSeqGoto.stalled(micros())) return;

        float d = gSeqGoto.now();
        gotoActive = false;
        if (d > SEQ_GOTO_TOL) {
            /* The pose could not be reached.  Playing on from where the arm is would run the rest of the
               sequence from a place nobody recorded, so the arm is handed back. */
            Serial.printf("[SEQ] pose %d not reached -- %.4f rad off, more than %.2f allowed\n",
                          gSeqIdx + 1, d, SEQ_GOTO_TOL);
            padBuzz();
            gSeqPlaying = false;
            gSeqPhase   = SEQ_MOVING;
            trajHandBack("a pose could not be reached");
            return;
        }
        /* Arrived.  Now, and only now, the pause begins. */
        gSeqPhase    = SEQ_HOLDING;
        gSeqUntilUs  = micros() + (uint32_t)gSeqDwell[gSeqIdx] * 1000;
        return;
    }

    /* Holding: the pose is commanded again every pass, so the arm keeps it rather than coasting. */
    trajCommand(q);
    if (micros() < gSeqUntilUs) return;

    if (gSeqIdx + 1 >= gSeqLen) {
        /* The same looping flag as the video, and it has to be: a gesture that toggles looping while a video
           is playing and does nothing while a sequence is would be a gesture that works in one mode and
           silently does nothing in the other. */
        if (gTrajLoop) {
            gSeqIdx   = 0;
            gSeqPhase = SEQ_MOVING;
            gotoActive = false;
            gSeqGoto.active = false;
            Serial.println("[SEQ] looping on -- back to the first pose");
            return;
        }
        gSeqPlaying = false;
        gSeqPhase   = SEQ_MOVING;
        trajHandBack("the sequence ended");
        return;
    }
    gSeqIdx  = gSeqIdx + 1;
    gSeqPhase = SEQ_MOVING;
}

/* ───────────────────────── the trajectory, tick by tick ───────────────────────── */

/// Command one pose through the same sphere every other command goes through, and write it to the bus.
/// Command a stored pose.  A stored pose is a servo count, so it goes back through the same conversion the
/// command went through when it was stored -- and that is why storing counts lost nothing.
static void trajCommandCounts(const u16 counts[NUM_SERVOS]) {
    float q[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) q[i] = servoToRad((int)counts[i]);
    trajCommand(q);
}

static void trajCommand(const float q[NUM_SERVOS]) {
    float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) qCmd[i] = q[i];
    clampJointCommand(qCmd, qOut);
    for (int i = 0; i < NUM_SERVOS; i++) { desiredPos[i] = qOut[i]; gCmdPose[i] = qOut[i]; }
    s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) { pos[i] = (s16)radToServo(qOut[i]); spd[i] = CMD_SPEED; a[i] = CMD_ACC; }
    sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
}

/// Record where the arm is, from whichever of the two places is meaningful right now.
static void trajRecordTick() {
    if (gTrajLen >= TRAJ_CAPACITY) {          /* full: the recording stops rather than wraps, because a
                                                 trajectory that loops back over itself is not the one that
                                                 was recorded */
        gTrajRecord = false;
        gTrajStored = (gTrajLen > 0);
        gTrajLastUs = 0;
        Serial.printf("[O] full -- %d poses kept, the rest is not recorded\n", gTrajLen);
        return;
    }
    /* The control tick now runs at a hundred a second and a pose is wanted twenty-five times in it, so the
       recording is decimated rather than run at the tick's rate. */
    uint32_t now = micros();
    if (gTrajLastUs && now - gTrajLastUs < TRAJ_STEP_US) return;
    gTrajLastUs = now;

    if (torqueOn) {
        for (int i = 0; i < NUM_SERVOS; i++) gTraj[gTrajLen][i] = (u16)radToServo(gCmdPose[i]);
    } else {
        for (int i = 0; i < NUM_SERVOS; i++) gTraj[gTrajLen][i] = (u16)radToServo(servoToRad(rawPos[i]));
    }
    gTrajLen++;
}

/// What the pad is doing, so that a change can be told from a pause.  Start is not in it: pressing start is
/// how playback is resumed, and counting the press as a movement would make resuming impossible.
static void trajSnapshot() {
    gPadSnap[0]  = padStickLx(); gPadSnap[1] = padStickLy();
    gPadSnap[2]  = padStickRx(); gPadSnap[3] = padStickRy();
    gPadSnap[4]  = padL1();      gPadSnap[5] = padL2();
    gPadSnap[6]  = padR1();      gPadSnap[7] = padR2();
    gPadSnap[8]  = padTriangle(); gPadSnap[9] = padSquare();
    gPadSnap[10] = padCross();   gPadSnap[11] = padCircle();
}

/// Has the pad done anything since playback stopped?  The sticks and triggers by value, the buttons by
/// press: any of them means the operator has taken the arm, and a trajectory resumed under a hand that is
/// moving it is two things pulling at once.
static bool trajPadMoved() {
    if (gPadSnap[0]  != padStickLx() || gPadSnap[1]  != padStickLy() ||
        gPadSnap[2]  != padStickRx() || gPadSnap[3]  != padStickRy() ||
        gPadSnap[4]  != padL1()      || gPadSnap[5]  != padL2()      ||
        gPadSnap[6]  != padR1()      || gPadSnap[7]  != padR2()      ||
        gPadSnap[8]  != padTriangle()|| gPadSnap[9]  != padSquare()  ||
        gPadSnap[10] != padCross()   || gPadSnap[11] != padCircle()  ||
        padDpadUp()  || padDpadDown()|| padSelect()) return true;
    return false;
}

/// Stop playback and give the arm to the pad, keeping the place.  A later press of start plays on from here.
static void trajPause() {
    gTrajState = TRAJ_PAUSE;
    readAllPositions();
    for (int i = 0; i < NUM_SERVOS; i++) desiredPos[i] = servoToRad(rawPos[i]);
    REAL q[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) q[i] = servoToRad(rawPos[i]);
    ctrl_reset_to(q);
    gotoActive = false;
    trajSnapshot();
    Serial.printf("[START] stopped at %d of %d -- the pad has the arm; START plays on from here\n",
                  gTrajIdx, gTrajLen);
}

/// The pad moved, so the trajectory is finished with.  A later press of start goes back to its first pose,
/// which is a different answer from resuming and is the one that matches an operator who has taken over.
static void trajDrop() {
    gTrajState = TRAJ_IDLE;
    gTrajIdx   = 0;
    gTrajLoop  = false;
    Serial.println("[START] the pad took the arm -- the trajectory is dropped, START returns to its first pose");
}

/// Give the arm back to the pad, from where the arm is rather than from where the trajectory left it.
/// Without this the setpoint is the last played pose and the first pad tick commands it again -- which is
/// the same jump the link handover had, and the same cure.
static void trajHandBack(const char* why) {
    gTrajState = TRAJ_IDLE;
    gTrajIdx   = 0;
    readAllPositions();
    for (int i = 0; i < NUM_SERVOS; i++) desiredPos[i] = servoToRad(rawPos[i]);
    REAL q[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) q[i] = servoToRad(rawPos[i]);
    ctrl_reset_to(q);
    gotoActive = false;
    Serial.printf("[O] %s -- the pad has control again, from where the arm is\n", why);
}

static void trajTick() {
    switch (gTrajState) {

    case TRAJ_TO_FIRST:
        /* Walked to the first pose, and judged on its progress the way every other move is: not on a clock
           that runs out, but on a distance that stops improving. */
        trajCommandCounts(gTraj[0]);
        if (gotoActive) {
            gGoto.push(gotoDistance());
            if (gGoto.stalled(micros())) {
                float d = gGoto.now();
                gotoEnd("traj", GOTO_SUCCESS);
                if (d > TRAJ_TOL) {
                    /* The arm could not get to where the trajectory begins.  Playing a trajectory from
                       somewhere else would move it through poses nobody recorded, so the arm is handed back
                       rather than played from the wrong place. */
                    Serial.printf("[O] cannot reach the first pose -- %.4f rad off, more than %.2f allowed\n",
                                  d, TRAJ_TOL);
                    padBuzz();
                    trajHandBack("gave up on the first pose");
                } else {
                    gTrajState = TRAJ_ARMED;
                    Serial.println("[O] at the first pose -- pressing START plays it");
                }
            }
        }
        break;

    case TRAJ_ARMED:
        /* Holding the first pose, waiting for the second press. */
        trajCommandCounts(gTraj[0]);
        break;

    case TRAJ_PLAY:
        /* Commanded on every tick, advanced once every TRAJ_STEP_US -- and those are two different clocks,
           which is the bug this replaced.  The recording is taken at twenty-five a second and the control
           loop now runs at a hundred, so advancing on every tick played thirty seconds in seven and a half.
           The arm was fed the same pose four times and then thrown at the next one. */
        trajCommandCounts(gTraj[gTrajIdx]);
        if (micros() - gTrajStepUs < TRAJ_STEP_US) return;
        gTrajStepUs = micros();
        gTrajIdx++;
        if (gTrajIdx >= gTrajLen) {
            if (gTrajLoop) gTrajIdx = 0;                       /* the loop the long press asked for */
            else trajHandBack("the trajectory ended");         /* and the pad takes it back */
        }
        break;

    default:
        /* Nothing.  A switch whose default performs an action is how an unlisted state comes to move the arm,
           and this one has five states and four of them are listed here on purpose. */
        break;
    }
}

/* The HTTP window.  Included here rather than at the top because it reads what the whole sketch knows -- the
   position, the mode, the radio, the trajectory, the sequence -- and everything it reads is defined above. */
#include "web_interface.h"

// ═══════════════════════════════════════════════════
void loop() {
    /* Before the tick gate: BluePad32 refreshes its controller state inside update(), and skipping it
       for the ticks between would hand the sketch stale data. */
    BP32.update();
    /* The radio gets its own rate, three times the control tick, and that is what the three attempts fit
       inside.  Servicing it on every pass was how a failed send became thousands a second. */
    if (micros() - gLinkLastLinkUs >= LINK_LINK_US) { gLinkLastLinkUs = micros(); linkTask(); }
    /* The web window is served between the control ticks: it never commands the arm and it never needs to
       keep up with anything, so it takes whatever time is left. */
    webTask();

    uint32_t now = micros();
    if (now - lastTick < TICK_US) return;
    lastTick = now;
    gTickSerial++;

    /* No early return here.  Every pad accessor answers for itself when no controller is connected -- p ?
       ... : 0 -- so the tick is safe to run without one, and returning here stopped the mirror: the pad
       switched off, the arm it was driving stopped moving, and the radio had nothing to do with it.  The
       controller is the thing an operator lets go of; the link is not. */

    // ── SELECT: cycle mode ──────────────────────────
    bool sel = padSelect();
    if (sel && !selPrev) {
        drivingMode = (drivingMode + 1) % DRIVING_MODE_COUNT;

        if (drivingMode == DRIVING_MODE_012345) {
            // Switch to direct: sync desiredPos from current
            readAllPositions();
            for (int i = 0; i < NUM_SERVOS; i++)
                desiredPos[i] = servoToRad(rawPos[i]);
            Serial.println("[SELECT] → Direct mode (012345)");
        } else {
            // Entering an IK mode: init desired from FK
            readAllPositions();
            ik_init_desired();
            if (drivingMode == DRIVING_MODE_IK_XYZ34)
                Serial.println("[SELECT] → IK mode (XYZ34)");
            else
                Serial.println("[SELECT] → IK mode (ThetaRZ34)");
        }
    }
    selPrev = sel;

    // ── Buttons ─────────────────────────────────────
    bool tri = padTriangle();
    bool sq  = padSquare();

    if (tri && !triPrev) {
        Serial.println("[△] Homing");
        readAllPositions();
        enableTorqueAtCurrentPos();
        /* Home used to be one command: every servo asked for HOME at once, however far it was.  It is a
           target now, walked one sphere per tick -- see the homing branch below -- so the arm arrives the
           same way and a board that stops mid-way has moved at most one radius. */
        torqueOn    = true;
        homing      = true;
        homingStart = micros();
        float tHome[NUM_SERVOS];
        for (int i = 0; i < NUM_SERVOS; i++) tHome[i] = servoToRad(HOME_SERVO);
        gotoBegin(tHome);          /* the move is judged on its progress now, not on a clock */
    }
    triPrev = tri;

    if (sq && !sqPrev) {
        if (!torqueOn) {
            Serial.println("[□] Torque ON");
            readAllPositions();
            enableTorqueAtCurrentPos();
            // The arm may have been moved by hand while torque was off. The servos are told to hold
            // where they are, but the SETPOINT is not, and the setpoint is what the next tick
            // commands -- so without this the arm snaps back to wherever it was left. Adopt the
            // current pose in both layers: the mover for the IK modes, desiredPos for direct control.
            for (int i = 0; i < NUM_SERVOS; i++)
                desiredPos[i] = servoToRad(rawPos[i]);
            resetDesiredFromFK();
            torqueOn = true;
        } else {
            Serial.println("[□] Torque OFF");
            for (int i = 0; i < NUM_SERVOS; i++)
                sms_sts.EnableTorque(ids[i], 0);
            torqueOn = false;
        }
    }
    /* Said here, not from the Bluetooth task.  The interesting number is how long a pad stayed connected
       before it left: a pad that falls away in under a second has not been refused, it has failed to finish
       pairing, and the remedy is to try again -- which is what happened, and which no line in the log said. */
    if (gPadJoinCount != gPadJoinSeen || gPadLeaveCount != gPadLeaveSeen) {
        if (gPadJoinCount != gPadJoinSeen) {
            gPadJoinSeen = gPadJoinCount;
            int live = 0;
            for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
                ControllerPtr c = gPads[i];
                if (c && c->isConnected() && c->isGamepad()) live++;
            }
            Serial.printf("[pad] joined -- %d pad(s) connected\n", live);
        }
        if (gPadLeaveCount != gPadLeaveSeen) {
            gPadLeaveSeen = gPadLeaveCount;
            /* The most recent departure, and its own duration -- read from what padOnDisconnect stored, not
               from a shared clock.  And "still connected" counts pads the stack says are up, not slots that
               happen to hold an object: a slot can keep a controller object after the pad has gone, and
               counting it said one pad was still there when none was. */
            int newest = -1;
            uint32_t stayed = 0;
            for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
                if (gPadSlotGone[i] == 0) continue;
                if (newest < 0 || gPadJoinAt[i] >= gPadJoinAt[newest]) { newest = i; stayed = gPadSlotGone[i]; }
                gPadSlotGone[i] = 0;
            }
            int live = 0;
            for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
                ControllerPtr c = gPads[i];
                if (c && c->isConnected() && c->isGamepad()) live++;
            }
            Serial.printf("[pad] left after %lu ms -- %d pad(s) still connected\n",
                          (unsigned long)stayed, live);
            if (stayed < PAD_PAIR_SUSPECT_MS) {
                Serial.println("[pad]   under two seconds: it did not finish pairing.  Hold PS again; a clone"
                               " may need Home + X, and repeating it is the remedy, not a fault.");
            }
        }
    }

    /* Said from here, and only after this board has had a pad once.  It names this board, because a remote
       paired to the other arm will never come back to this one -- and "the remotes will not connect" without
       an address is not something anybody can act on. */
    if (gPadJoinCount > 0 && millis() - gPadGoneSaidAt >= PAD_GONE_REPORT_MS) {
        bool any = false;
        for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) if (gPads[i]) any = true;
        if (!any) {
            gPadGoneSaidAt = millis();
            Serial.printf("[pad] none connected for %lu s -- this arm answers to %s\n",
                          (unsigned long)((millis() - gPadLastLiveAt) / 1000), gThisBtAddress);
            Serial.println("[pad]   a remote paired to the other arm does not come back here.  Switch this pad off and on"
                           " with this board on; if that fails, reset this board and pair again.");
        }
    }

    sqPrev = sq;

    /* The first press of up or down is what brings the radio up, and it is the only thing that does.

       It asks the air which role to take, exactly as StartWifiOnBoot does.  It used to apply the role from
       flash here, and that was the other half of the two-hosts log: a board that had never been configured
       reads HOST, so two boards switched on together both made an access point, both on channel 6, both at
       192.168.4.1, and a pad could not tell them apart.  First-serve is the rule -- the board that finds no
       network makes one, the board that finds one joins it -- and one rule for both paths is the point. */
    bool up = padDpadUp();
    if ((up || padDpadDown()) && !gLinkStarted) {
        gLinkStarted = true;
        linkRelaunchNetwork();
    }

    // ── dpad UP: send this arm's pose, or refuse and buzz ──
    if (up && !upPrev) {
        if (!gLinkSending) {
            /* Rebuild the radio when there is nothing to talk on -- which is not the same question as whether
               there is a network.  An access point of one's own is a network, and an arm that hosts and is asked
               to send used to conclude from that that it had somewhere to send to.  It had an audience of nobody.

               This is what broke the pair.  Testing the web page leaves an arm hosting, because the page lives at
               the host's own address; both arms end up hosting, each with an access point and no station on it,
               and no pose can cross between them.  Every press of up answered "a network is up but no arm is
               listening", which was true and said nothing useful: the network was the arm's own, and the only
               way onto it is to join, which is the one thing a sender does not do.

               So an access point with nobody on it is not somewhere to send from.  Join instead. */
            /* Sending and receiving are DIRECTIONS, and the network is a separate thing that happens to be
               there.  Which of the two an arm is -- host or guest -- says nothing about which direction it
               sends in, and tying them together is what made switching roles destructive: a direction change
               rebuilt the radio, and a rebuilt radio drops the arm that was on it.

               So the question asked here is whether the network WORKS, and the radio is only touched when it
               does not.  A network that works is left alone whatever the direction becomes. */
            if (!linkNetworkFunctional()) linkRelaunchNetwork();
            gLinkSending = true;
            gLinkLastSend = 0;
            if (gLinkReceptive) {
                gLinkReceptive = false;
                gLinkPoseValid = false;
                Serial.println("[link] receptive off -- this arm is now the one that sends");
            }
            /* A network can work and still have nobody listening on it: the other arm has not been put into
               reception.  That is not a fault of the network and it is not refused either -- sending is armed
               and stays armed, and it begins the moment a listener is heard.  Refusing here is what made a
               switch take several presses, because the check and the rebuild happened in the same instant. */
            if (!linkPeerPresent()) {
                Serial.println("[link] UP: sending armed -- it begins when a listening arm is heard");
            } else {
                Serial.printf("[link] UP: sending %lu Hz (%lu Hz control, one pose in %d), %s\n",
                              (unsigned long)(1000000UL / TICK_US / LINK_DECIMATE),
                              (unsigned long)(1000000UL / TICK_US), LINK_DECIMATE,
                              torqueOn ? "commanded pose" : "measured pose");
            }
        } else {
            gLinkSending = false;
            Serial.println("[link] UP: sending stopped");
        }
    }
    upPrev = up;

    /* ── dpad LEFT and RIGHT: one step of the speed factor, and only on the press ──────────────────────────
       Each button remembers its own previous state, so a held button is one step and not a ramp.  That is
       what "released before another step" means in code, and it is why there are two variables here rather
       than one shared flag: a player rocking left then right must get two steps, and a shared flag would
       make the second one look like a release of the first.

       The step is printed with the mode it landed on, because the factor belongs to a mode and a log line
       that says only "speed 1.4" does not say which of the three it changed. */
    bool left = padDpadLeft();
    if (left && !leftPrev) {
        float f = speedStep(drivingMode, -1);
        Serial.printf("[speed] mode %d -- %.1f\n", drivingMode, f);
    }
    leftPrev = left;

    bool right = padDpadRight();
    if (right && !rightPrev) {
        float f = speedStep(drivingMode, +1);
        Serial.printf("[speed] mode %d -- %.1f\n", drivingMode, f);
    }
    rightPrev = right;

    // ── dpad DOWN: listen for another arm's pose ──
    bool down = padDpadDown();
    if (down && !downPrev) {
        gLinkReceptive = !gLinkReceptive;
        /* The two roles are mutually exclusive.  An arm that both sends and receives mirrors the arm it is
           mirroring: it echoes back what it was sent, which comes back as a new command, and the pair chase
           each other's echo.  Switching a role is therefore a switch, not an addition -- the other one goes
           off, and the log says so rather than leaving two flags set. */
        if (gLinkReceptive && gLinkSending) {
            gLinkSending = false;
            Serial.println("[link] sending stopped -- this arm is now the one that listens");
        }
        if (!gLinkReceptive && gLinkSending) {
            gLinkSending = false;
            Serial.println("[link] sending stopped -- reception is off");
        }
        if (gLinkReceptive) {
            /* The same rule as sending, for the same reason: the radio is rebuilt only when the network does
               not work.  An arm that is already on the network it needs keeps it whatever it does next. */
            if (!linkNetworkFunctional()) linkRelaunchNetwork();
            /* Torque on, and the position this arm is to be held at, fixed at where it is now.  Without
               the first, nothing holds the arm; without the second, the hold is re-measured every tick and
               the arm follows its own sag. */
            /* Torque on without commanding a position, and no pose treated as arrived.  The servos hold
               what they were last told, so the arm stays where it is until something arrives to move it. */
            for (int i = 0; i < NUM_SERVOS; i++) sms_sts.EnableTorque(ids[i], 1);
            torqueOn = true;
            readAllPositions();
            for (int i = 0; i < NUM_SERVOS; i++) { gLinkHold[i] = servoToRad(rawPos[i]); gCmdPose[i] = gLinkHold[i]; }
            gLinkPoseValid = false;
            gLinkRxCount = 0; gLinkRxGapUs = 0; gLinkRxLastUs = 0;
            gLinkRxMarkMs = millis();
            gLinkReceptiveAt = millis();      /* when reception began, so silence can be timed from it */
            Serial.println("[link] DOWN: receptive -- targets come from the air, the pad is set aside");
            /* Said every time, because the arm that listens is the one the other arm must be able to reach, and
               until this was printed there was no way to tell from the log whether it was hosting something or
               sitting on somebody else's network waiting for a sender that was not sending. */
            linkSayState("listening");
        } else {
            gLinkPoseValid = false;
            /* The pad takes over from where the arm is, not from where it was before reception.  The pad
               integrates its own setpoint, and that setpoint was not touched while the air was driving the
               joints -- so handing back without moving it commands the pose from before reception and the arm
               makes a sudden move to get there.  Carrying the held pose across is what makes the handover
               quiet. */
            for (int i = 0; i < NUM_SERVOS; i++) desiredPos[i] = gLinkHold[i];
            Serial.println("[link] DOWN: receptive off -- back to the pad, from where the arm is");
        }
    }
    downPrev = down;

    // ── X: reset desired tip position to current FK tip ──
    bool cross = padCross();
    if (cross && !crossPrev) {
        readAllPositions();
        resetDesiredFromFK();
        Serial.println("[X] Desired target reset to current tip");
    }
    crossPrev = cross;

    // ── O: record, then stop recording ──────────────
    bool cir = padCircle();
    if (gSeqMode) {
        /* In sequence mode circle does something else entirely: down takes a pose, up closes it with the
           length of the press as the pause. */
        if (cir && !cirPrev) seqTakePose();
        if (!cir && cirPrev) seqEndPose();
        cirPrev = cir;
    } else if (cir && !cirPrev) {
        if (!gTrajRecord) {
            if (gTrajState != TRAJ_IDLE) {
                /* The trajectory owns the arm while it is playing, and recording what it is doing is not
                   what was asked for. */
                padBuzz();
                Serial.println("[O] refused -- the arm is being played a trajectory");
            } else {
                gTrajLen  = 0;
                gTrajRecord = true;
                Serial.printf("[O] recording -- %s pose, up to %d poses at %lu Hz\n",
                              torqueOn ? "the commanded" : "the measured",
                              TRAJ_CAPACITY, (unsigned long)(1000000UL / TICK_US));
            }
        } else {
            gTrajRecord = false;
            gTrajStored = (gTrajLen > 0);
            Serial.printf("[O] recorded %d poses (%.1f s)\n", gTrajLen, gTrajLen * (TICK_US / 1e6f));
            if (gTrajLen == 0) padBuzz();
        }
    }
    cirPrev = cir;

    // ── START: to the first pose, play, hold, and the loop ──
    bool st = padStart();
    if (st && !stPrev) {
        if (padCircle() && !gSeqMode) {
            /* Circle first, then start before letting circle go: that chord means pose recording rather than
               a video, and it is the only way to say so, because start on its own already means play. */
            seqBegin();
        } else if (gSeqMode) {
            /* Start leaves pose recording. */
            gSeqMode = false;
            gSeqHolding = false;
            Serial.printf("[SEQ] recording ended -- %d pose%s kept\n", gSeqLen, gSeqLen == 1 ? "" : "s");
            if (!gSeqLen) padBuzz();
        } else if (gSeqPlaying) {
            /* A press during playback hands the arm back, the same as it does during the video: the operator
               who presses while something is playing wants the arm, not a restart. */
            gSeqPlaying = false;
            trajHandBack("the sequence was stopped");
        } else if (gSeqStored && !gTrajStored) {
            /* The next press of start plays the sequence. */
            if (!torqueOn) { readAllPositions(); enableTorqueAtCurrentPos(); torqueOn = true; }
            gSeqPlaying = true;
            gSeqIdx     = 0;
            gSeqPhase   = SEQ_MOVING;
            gotoActive  = false;
            gSeqGoto.active = false;
            Serial.printf("[SEQ] playing %d poses\n", gSeqLen);
        } else if (gTrajState == TRAJ_IDLE) {
            if (!gTrajStored) {
                padBuzz();
                Serial.println("[START] nothing recorded -- press O first");
            } else {
                /* Torque on, or the arm goes to the first pose with nothing holding it. */
                if (!torqueOn) { readAllPositions(); enableTorqueAtCurrentPos(); torqueOn = true; }
                gTrajLoop = false;
                gTrajLastUs = 0;
                float q0[NUM_SERVOS];
                for (int i = 0; i < NUM_SERVOS; i++) q0[i] = servoToRad((int)gTraj[0][i]);
                gotoBegin(q0);
                gTrajState = TRAJ_TO_FIRST;
                Serial.printf("[START] going to the first of %d poses\n", gTrajLen);
            }
        } else if (gTrajState == TRAJ_ARMED) {
            gTrajIdx = 0;
            gTrajStepUs = micros();
            gTrajState = TRAJ_PLAY;
            Serial.printf("[START] playing %d poses%s\n", gTrajLen, gTrajLoop ? " in a loop" : "");
        } else if (gTrajState == TRAJ_TO_FIRST) {
            /* It is walking there; a press now would interrupt the walk mid-way. */
            Serial.println("[START] already walking to the first pose");
        } else if (gTrajState == TRAJ_PLAY) {
            /* A press while playing stops playback and hands the arm to the pad.  It used to put the arm in
               a held pose with the pad still out of the loop, which had no way out: the only other thing
               start did was start again, so an operator who wanted the arm back could not get it. */
            trajPause();
        } else {
            /* Paused and untouched: play on from where it stopped. */
            gTrajState = TRAJ_PLAY;
            Serial.printf("[START] playing on from pose %d of %d%s\n",
                          gTrajIdx, gTrajLen, gTrajLoop ? " in a loop" : "");
        }
    }
    /* Held longer than a second, looping toggles -- on if it was off, off if it was on.  It was one-way
       before, which meant a loop could only be got into by holding and never got out of by holding, and the
       only way out was to finish the trajectory or start a new run.

       The latch is what makes it one toggle per press rather than one per tick: without it the condition
       stays true for as long as the button is held and the flag would flip fifty times a second. */
    if (st) {
        if (!gLongLatch && micros() - gTrajHoldSince >= TRAJ_LONG_US) {
            gLongLatch = true;
            gTrajLoop  = !gTrajLoop;
            Serial.println(gTrajLoop ? "[START] held -- looping on"
                                     : "[START] held -- looping off");
        }
    } else {
        gTrajHoldSince = micros();
        gLongLatch     = false;
    }
    stPrev = st;

    /* A paused trajectory remembers its place and watches the pad.  A movement or a press means the operator
       has taken the arm, and the trajectory is dropped rather than resumed under them. */
    if (gTrajState == TRAJ_PAUSE && trajPadMoved()) trajDrop();

    // ── Read positions ──────────────────────────────
    readAllPositions();
    wifiGotoRates();          /* how fast the joints are actually moving, from these very samples */

    /* A wifi move owns the arm while it walks, and it is ahead of everything else that could: a pose asked
       for over the network is answered by walking to it, and a pad, a trajectory or a sequence moving the arm
       at the same time is how an arm ends up somewhere nobody asked for. */
    if (gWmoveState == WMOVE_WALKING) {
        wifiGotoTick();
        return;
    }

    /* A trajectory owns the arm while it is running, and the pad is out of the loop for as long as it does.
       It is ahead of homing and ahead of reception as well: an arm playing a recorded movement is not
       mirroring somebody else's and is not going home. */
    if (gTrajRecord) trajRecordTick();

    if (gSeqPlaying) {
        seqPlayTick();
    }
    else if (gTrajState != TRAJ_IDLE && gTrajState != TRAJ_PAUSE) {
        trajTick();
    }
    // ── Homing timeout ──────────────────────────────
    else if (homing) {
        /* One step toward home per tick, through the sphere.  The walk replaces the single command that
           used to ask for HOME outright, and the timeout below only ends the homing state -- by then the
           target is home and the arm is close to it, so control resumes without a jump. */
        uint32_t now = micros();
        if (gotoActive && gGoto.stalled(now)) {
            /* Nothing improved over the last GOTO_STALL seconds.  Judge the move on where it stopped. */
            gotoEnd("home", HOME_SUCCESS);
            homing = false;
            for (int i = 0; i < NUM_SERVOS; i++)
                desiredPos[i] = servoToRad(rawPos[i]);
            // The setpoint becomes HOME, not the measured pose: the servos may still be settling toward
            // it, so the measured pose is an intermediate one and adopting it is what pulled the arm
            // back off home.
            REAL qHome[6];
            for (int i = 0; i < NUM_SERVOS; i++) qHome[i] = servoToRad(HOME_SERVO);
            ctrl_reset_to(qHome);
        }
        if (homing) {
            float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
            currentPoseRad(qCmd);
            for (int i = 0; i < NUM_SERVOS; i++) qCmd[i] = servoToRad(HOME_SERVO);
            clampJointCommand(qCmd, qOut);
            for (int i = 0; i < NUM_SERVOS; i++) gCmdPose[i] = qOut[i];
            s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
            for (int i = 0; i < NUM_SERVOS; i++) { pos[i] = (s16)radToServo(qOut[i]); spd[i] = CMD_SPEED; a[i] = CMD_ACC; }
            sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
            readAllPositions();
            gGoto.push(gotoDistance());
        }
    }
    // ── Axis control ────────────────────────────────
    else if (torqueOn && gLinkReceptive) {
        /* This arm is a mirror, and being one means the pad is out of the loop entirely.  The first
           version asked for a pose to have arrived before taking over, and with no pose -- which is the
           normal state when the link is down -- it fell through to the pad and the arm kept answering the
           controller.  That is the one thing reception exists to prevent.

           So with no pose the arm HOLDS where it is: commanded to the pose it is in, which cannot move
           it, rather than handed back to a pad nobody is using. */
        /* A desired position, held, not the measured one.  Commanding where the arm happens to be is what
           made it sag: gravity pulls it off the commanded pose, the next tick commands the new measured
           pose, and the arm follows itself down -- slowly, because every step is small.  gLinkHold is a
           position that does not move unless a pose arrives to replace it. */
        /* Nothing has arrived yet, so nothing is commanded.  Entering reception used to write a position --
           the one measured at the moment of the press, through the sphere and the joint limits -- and that
           write moved the arm into a pose nobody asked for.  With torque on and no command, the servos hold
           the position they were last given, which is where the arm already is: no movement, and no sag. */
        if (!gLinkPoseValid) {
            static uint32_t lastWait = 0;
            if (millis() - lastWait >= 1000) {
                lastWait = millis();
                /* Forty seconds of "nothing commanded until a pose arrives" says nothing about which of three
                   faults is present: nothing sent, sent to the wrong place, or lost in the air.  After a
                   second the line says what this arm has and has not heard, which is the difference between
                   "the other arm is not sending" and "the network is not the one I am on". */
                Serial.println("[link] listening -- nothing commanded until a pose arrives");
                if (millis() - gLinkReceptiveAt >= 2000) {
                    Serial.printf("[link]   %lu s without a pose of any kind -- this arm is %s, on %s, "
                                  "and has heard %s\n",
                                  (unsigned long)((millis() - gLinkReceptiveAt) / 1000),
                                  gLinkIsAp ? "hosting" : (gLinkJoined ? "a guest, joined" : "neither host nor guest"),
                                  gLinkJoined ? WiFi.localIP().toString().c_str() : "its own access point",
                                  gLinkPeerSeen ? "a pose or a heartbeat" : "nothing at all");
                    Serial.println("[link]   the arm that emits must have reception off and sending on -- press UP on it");
                }
            }
        } else {
        float arrived[NUM_SERVOS];
        if (linkQueuePop(arrived)) {
            for (int i = 0; i < NUM_SERVOS; i++) { gLinkPose[i] = arrived[i]; gLinkHold[i] = arrived[i]; }
            gLinkPoseValid = true;
        }
        float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
        for (int i = 0; i < NUM_SERVOS; i++) qCmd[i] = gLinkPose[i];
        clampJointCommand(qCmd, qOut);
        for (int i = 0; i < NUM_SERVOS; i++) { desiredPos[i] = qOut[i]; gCmdPose[i] = qOut[i]; }

        s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
        for (int i = 0; i < NUM_SERVOS; i++) { pos[i] = (s16)radToServo(desiredPos[i]); spd[i] = CMD_SPEED; a[i] = CMD_ACC; }
        sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
        }

        static uint32_t lastHold = 0;
        if (millis() - gLinkRxMarkMs >= 1000) {
            gLinkRxMarkMs = millis();
            uint32_t quietIn  = gLinkLastAnyUs ? (micros() - gLinkLastAnyUs) : 0;
            uint32_t quietOut = gLinkLastTxUs  ? (micros() - gLinkLastTxUs)  : 0;
            Serial.printf("[link] %lu/s used (%lu stale), gap %lu ms, quiet in %.1f s, out %.1f s\n",
                          gLinkRxCount, gLinkStale, gLinkRxGapUs / 1000, quietIn / 1e6f, quietOut / 1e6f);
            gLinkStale = 0;
            gLinkRxCount = 0; gLinkRxGapUs = 0;
        }
        if (gLinkPoseValid && micros() - lastHold > 1000000 && micros() - gLinkLastRx > LINK_PEER_TIMEOUT) {
            lastHold = micros();
            Serial.println("[link] poses have stopped arriving; the last one is being held");
        }
    }
    else if (torqueOn) {
        if (drivingMode == DRIVING_MODE_012345) {
            direct_drive_tick();
        } else if (drivingMode == DRIVING_MODE_IK_XYZ34) {
            ik_control_tick();
        } else {
            ik_thetarz_control_tick();
        }
    }
}
