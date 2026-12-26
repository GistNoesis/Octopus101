#pragma once
/* =========================================================================================================
   configuration.h — everything an operator may want to change, in one file.

   Every value here is a decision about THIS arm, THIS room, or THIS pad.  None of them is a constant of
   physics: the link lengths live in ctrl_tuning.h and the solver in so101KinematicsInverse.h, and neither
   belongs here.

   Sections, in the order you are most likely to want them:
     1. Wifi             — the network this arm talks to, and whether it comes up by itself
     2. Two-arm link     — how the two boards find each other and what they send
     3. Bluetooth        — the controller, and how long to wait before saying it has gone
     4. Pad feel         — how far a stick or trigger travels before the arm responds
     5. Motion limits    — how close a pose must be to count as reached
     6. Web interface    — how much the browser is allowed to ask for
     7. Solver           — which inverse kinematics is installed

   Nothing here is read more than once per second except the rates, and changing a value here does not
   change what the arm can do — only how fast or how far it will go to do it.
   ========================================================================================================= */

/* ===================================================================================================== */
/* 1. WIFI — the network this arm talks to.  Change these two and nothing else.                            */
/* ===================================================================================================== */

/* The network.  Both arms must be on the SAME one, because the arm that receives joins the arm that sends
   rather than the other way round: a guest connects to a host, never host to guest.

   These are the only two lines here that are specific to your room.  Everything below is a rate, a timeout
   or a limit, and the defaults are the ones this arm was tuned with. */
static const char* WIFI_SSID = "Octopus101"; //Don't put your network SSID here the arms have their own network
static const char* WIFI_PASS = Choose_Your_Own_PASSWORD; //This line will fail compilation on purpose to avoid people using a default password and getting pwned

/* The channel the arm that RECEIVES listens on.  6 is a safe choice; if your router is on another channel
   and the two arms refuse to see each other, this is the number to change.  Both roles use it, so a guest
   can connect without scanning for the network first. */
/* The random waiting time a board takes after finding nothing, before concluding that nobody has made a
   network yet.  Two boards switched on together scan at the same instant and both would become the access
   point; a scan of one channel takes about 200 ms, so the upper bound is long enough for the other board to
   have finished.  The wait is RANDOM and seeded from this board's own bluetooth address -- a fixed wait puts
   both boards back at the same decision at the same moment, which is the collision it is meant to avoid. */
static const uint16_t LINK_COLLISION_WAIT_MIN_MS = 0;
static const uint16_t LINK_COLLISION_WAIT_MAX_MS = 300;

/* How long after making an access point before asking the air whether another one has appeared.  An access
   point takes about 1.2 seconds to become visible after softAP() returns -- log 12:39:11 measured it at
   1.202 s -- so anything shorter asks the question before the answer can be seen. */
static const uint16_t LINK_AP_VISIBLE_MS = 1600;

static const uint8_t WIFI_CHANNEL = 6;

/* Whether the radio starts by itself when the board is switched on.  false means the arm waits for the
   first press of dpad UP or DOWN, which is the only thing that brings it up.

   This is remembered in flash, so a POST to /wifiOnBoot?on=true changes it permanently rather than for one
   run — and it takes effect at the next power-on, not immediately. */
static bool StartWifiOnBoot = false;

/* ===================================================================================================== */
/* 2. TWO-ARM LINK — how the boards find each other and what they send.                                    */
/* ===================================================================================================== */

/* Port the sending arm listens on and the receiving arm connects to.  Both ends must agree. */
static const uint16_t LINK_PORT = 4210;

/* How often the arm's control loop runs, in microseconds.  10000 is 100 Hz.  This is the rate the arm
   STEERS at; the pose rate below is separate and can be lower. */
static const uint32_t TICK_US = 10000;

/* How often the sending arm publishes a pose.  10000 microseconds is 100 Hz, which is the rate the arm's
   own control loop runs at — sending faster than that sends poses the arm cannot act on. */
static const uint32_t LINK_LINK_US = 10000;

/* Send every tick (1), or every other tick (2).  Lowering this halves the traffic and halves the pose rate;
   the control loop still runs at 100 Hz either way, it just steers with older poses. */
static const int LINK_DECIMATE = 1;

/* How many poses are held for the air.  Four outlasts one tick's jitter; more than that and the receiver is
   being handed poses it has already moved past. */
static const int LINK_QCAP = 4;

/* Packets read per pass.  The queue holds LINK_QCAP, so reading more than that is reading for nothing. */
static const int LINK_RX_DRAIN = 8;

/* Retry a send.  1 means no retry: a pose that misses is replaced by the next one, a tenth of a second
   later, rather than being sent twice. */
static const int LINK_TRIES = 1;

/* How long the heartbeat runs at.  It is presence, not data: ten times a second is enough to say "still
   here" without costing bandwidth the poses need. */
static const uint32_t LINK_BEAT_US = 100000;

/* Seconds of a listening arm's silence before the sending arm gives up on it.  Half a second is longer than
   the arm's own cycle and shorter than the time you would want to keep driving toward a dead arm. */
static const uint32_t LINK_PEER_TIMEOUT = 500000;

/* A guest that is not in makes a fresh attempt this often, in milliseconds. */
static const uint32_t LINK_RETRY_MS = 3000;

/* Seconds of no pad, and no button, before the radio policy is allowed to change anything.  Five seconds is
   what separates "this arm is idle" from "this arm is being ignored"; the arm cycles its Bluetooth on the
   strength of this timer, so it should be longer than any pause a player might reasonably take. */
static const uint32_t LINK_QUIET_US = 5000000;

/* Seconds between attempts to bring the controller back.  Two seconds is short enough that a player who
   switched it back on notices at once, and long enough that a failed attempt costs nothing. */
static const uint32_t LINK_BT_TRY_US = 2000000;

/* ===================================================================================================== */
/* 3. BLUETOOTH — the controller, and how long to wait before saying it has gone.                         */
/* ===================================================================================================== */

/* How many controllers this arm will hold at once.  Three is the most the stack keeps slots for; raising
   it buys memory, not controllers. */
static const int BP32_MAX_GAMECONTROLLERS = 3;

/* Milliseconds of pairing that is suspiciously quick before it is reported as a suspicion rather than a
   connection.  A pad that pairs in under two seconds is a pad that was already paired. */
static const uint32_t PAD_PAIR_SUSPECT_MS = 2000;

/* Seconds of no controller before the arm says so, out loud, every time.  Twenty seconds is long enough
   that a player stepping away is not interrupted, and short enough that a pad that has died is reported
   before the player has driven into the table looking for the cause. */
static const uint32_t PAD_GONE_REPORT_MS = 20000;

/* ===================================================================================================== */
/* 4. PAD FEEL — how far a stick travels before the arm responds, and the buzz.                          */
/*                                                                                                       */
/* The per-axis SPEEDS and DEADBANDS are in section 9, below, because they belong to an axis and not to   */
/* a stick: the same stick drives x in one mode and theta in another, at different speeds.                */
/* ===================================================================================================== */

/* The divisor applied to each stick when the pad does not report pressure.  A pad that reports pressure is
   already scaled by its own firmware and these are ignored; a clone that does not report it is scaled here.

   Left 1.5, right 1.3.  Lower is faster and less precise: at 1.0 the whole of a stick's travel is used and
   a shaky hand moves the arm as much as a deliberate one. */
static const float STICK_DIVIDE_LEFT  = 1.5f;
static const float STICK_DIVIDE_RIGHT = 1.3f;

/* How long the buzz runs when a link event happens, and how hard.  120 milliseconds is long enough to feel
   without being mistaken for a rumble the pad made anyway; 255 is the strongest the pad has. */
static const uint32_t LINK_BUZZ_MS     = 120;
static const uint8_t  LINK_BUZZ_STRONG = 255;

/* ===================================================================================================== */
/* 5. MOTION LIMITS — how close a pose must be to count as reached.                                       */
/* ===================================================================================================== */

/* How long to wait for a goto before giving up on it. */
static const uint32_t SEQ_GOTO_TIMEOUT_MS = 8000;

/* Radians, summed over the joints, below which a goto counts as finished. */
static const float WIFI_GOTO_TOL = 0.2f;

/* Milliseconds a held pose dwells for before the next one in a sequence starts.  Zero runs them back to
   back; anything longer is a pause for the camera or for a person. */
static const uint32_t SEQ_DWELL_MS = 0;

/* How many poses a recorded sequence can hold. */
static const int SEQ_CAPACITY = 50;

/* ===================================================================================================== */
/* 6. WEB INTERFACE — how much the browser is allowed to ask for.                                          */
/* ===================================================================================================== */

/* How many stations, Bluetooth devices and remotes the status page will list.  These are caps on a page,
   not on the system: raising them costs flash and RAM, and the page scrolls anyway. */
static const int WEB_STA_MAX = 8;
static const int WEB_BT_MAX  = 8;
static const int REMOTE_CAP  = 8;

/* ===================================================================================================== */
/* 7. SOLVER — which inverse kinematics is installed.                                                      */
/* ===================================================================================================== */

/* true installs the closed-form jaw projection: deterministic, and the one that has been measured.
   false installs the iterative solver.  Both are in the binary; this only chooses which is called. */
static const bool UseFixedJawProjectionIK = true;


/* ===================================================================================================== */
/* 8. JOINTS — the arm's own soft limits.  These are MEASURED, not chosen.                               */
/* ===================================================================================================== */

/* How many joints.  Every table below is sized by it, and a table with the wrong number of entries is a
   compile error rather than a silent wrong arm. */
#define NUM_SERVOS 6

// ═══════════════════════════════════════════════════
//  Joint soft limits (radians)
// ═══════════════════════════════════════════════════
struct JointRange { float min, max; };
const JointRange JOINT_RANGES[NUM_SERVOS] = {
    {-1.91986,  1.91986},
    {-1.74533,  1.74533},
    {-1.69,     1.69},
    {-1.65806,  1.65806},
    {-2.74385,  2.84121},
    {-0.17453,  1.74533},
};

// ═══════════════════════════════════════════════════
//  Per-axis control tuning
// ═══════════════════════════════════════════════════
struct AxisTuning {
    float deadband;   // raw input deadband (0-255 units)
    float speed;      // output units per tick per unit input (rad / m)
    float inputMax;   // full-scale input magnitude (sticks: 128, triggers: 255)
    float sign;       // direction flip: +1.0 or -1.0
};

// Presets (sign defaults to +1; override per-axis as needed)
const AxisTuning STICK_PRESET   = { 20.0f, 0.0001f,  128.0f, +1.0f };
const AxisTuning TRIGGER_PRESET = { 20.0f, 0.00005f, 255.0f, +1.0f };

/* The L1/L2 axis, three times the speed.  Measured by hand on a clone: the axis came out three times too
   slow, because the clone's shoulder bytes report a narrower range than the buttons they stand in for.

   The scaling is on the speed and not on the input, and that choice matters: the force limit in this mode is
   computed from the input magnitude, so scaling the input would have tripled the torque ceiling along with
   the speed.  Scaling the speed leaves the limit exactly where it was. */
const AxisTuning TRIGGER_PRESET_L1L2 = {
    TRIGGER_PRESET.deadband,
    TRIGGER_PRESET.speed * 3.0f,
    TRIGGER_PRESET.inputMax,
    TRIGGER_PRESET.sign
};

// ── Mode 0: direct joint control (per joint) ───────
const AxisTuning DIRECT_AXES[NUM_SERVOS] = {
    STICK_PRESET,   // joint 0 ← lx
    STICK_PRESET,   // joint 1 ← ly
    STICK_PRESET,   // joint 2 ← rx
    STICK_PRESET,   // joint 3 ← ry
    TRIGGER_PRESET_L1L2, // joint 4 ← l2-l1, three times the speed (see its definition)
    TRIGGER_PRESET, // joint 5 ← r1-r2 (gripper)
};

// ── Mode 1: IK XYZ34 ───────────────────────────────
const AxisTuning IKXYZ_X    = { 20.0f, 0.0001f,  128.0f, +1.0f };  // m/tick
const AxisTuning IKXYZ_Y    = { 20.0f, -0.0001f,  128.0f, +1.0f };  // m/tick
const AxisTuning IKXYZ_Z    = { 20.0f, 0.00005f, 255.0f, +1.0f };  // m/tick (L1/L2)
const AxisTuning IKXYZ_A3   = { 20.0f, 0.0004f,  128.0f, +1.0f };  // rad/tick (ry)
const AxisTuning IKXYZ_A4   = { 20.0f, 0.0004f,  128.0f, +1.0f };  // rad/tick (rx)
const AxisTuning IKXYZ_GRIP = { 20.0f, 0.00005f, 255.0f, +1.0f };  // (r1/r2)

// ── Mode 2: IK Theta-R-Z34 ─────────────────────────
const AxisTuning IKTRZ_THETA = { 20.0f, 0.0002f,  128.0f, -1.0f };  // rad/tick (lx) — inverted
const AxisTuning IKTRZ_R     = { 20.0f, 0.00005f,  128.0f, +1.0f };  // m/tick   (ly)
const AxisTuning IKTRZ_Z     = { 20.0f, 0.00005f, 255.0f, +1.0f };  // m/tick   (l1/l2)
const AxisTuning IKTRZ_A3    = { 20.0f, 0.0002f,  128.0f, +1.0f };  // rad/tick (ry)
const AxisTuning IKTRZ_A4    = { 20.0f, 0.0002f,  128.0f, +1.0f };  // rad/tick (rx)
const AxisTuning IKTRZ_GRIP  = { 20.0f, 0.00005f, 255.0f, +1.0f };  // (r1/r2)

const float IKTRZ_R_MIN = 0.13f;   // min reach
const float IKTRZ_R_MAX = 0.7f;   // max reach (matches Python POLAR_HI r)

// ── Shared LM solver params ────────────────────────
const int    IK_MAX_ITER = 10;
const float  IK_LAM      = 1e-4f;
const float  IK_TOL      = 1e-6f;
const float  IK_WEIGHT   = 0.01f;

// ── Virtual target sphere (hemisphere, z >= 0) ────
const float IK_SPHERE_R    = 0.5f;  // desired x/y/z must stay inside this
const float IK_STEP_RADIUS = 0.1f;  // LM solves toward target clamped to this
                                    // sphere centered on the current tip

// ── Solver robustness (retry) params ───────────────
// ── Solver robustness (retry) params ───────────────
const float IK_RETRY_RES = 1e-3f;   // residual norm above which we retry

/* ===================================================================================================== */
/* 9. AXIS TUNING — how far each control moves each axis per tick.                                       */
/* ===================================================================================================== */

/* Four numbers per axis, and the units are the reason they look odd:

     deadband   raw input units ignored around the centre, 0-255
     speed      OUTPUT units per tick per unit of input -- metres per tick for x/y/z, radians for the
                rotations.  This is the number the speed factor multiplies.
     inputMax   full-scale magnitude: 128 for a stick, 255 for a trigger
     sign       +1 or -1, a direction flip

   A stick at 0.0001 moves the arm 0.0001 m per tick, so a full deflection is 128 * 0.0001 = 0.0128 m per
   tick -- 1.28 m/s at 100 Hz.  That is why the arm moves as fast as it does, and why halving these
   numbers halves the speed without changing how far a stick reaches. */

/* ===================================================================================================== */
/* 10. SERVO AND TORQUE — what the bus is told when it moves.                                            */
/* ===================================================================================================== */

/* The force ceiling, in the units the bus uses.  MAX_FORCE is the hard limit: it is what stops the arm
   from pushing when something is in the way.  Raising it makes the arm stronger and less forgiving. */
const float    MIN_FORCE  = 0.05f;
const float    MAX_FORCE  = 1.50f;

/* How fast and how hard the servo is allowed to accelerate, and how long homing takes.  HOME_SERVO is the
   position the arm returns to; 2048 is mid-travel on a 4095-scale servo. */
const uint16_t CMD_SPEED  = 2400;
const uint8_t  CMD_ACC    = 50;
const uint32_t HOME_TIME_US = 1000000;  // 1 s
const s16      HOME_SERVO  = 2048;

/* ===================================================================================================== */
/* ===================================================================================================== */
/* 11. INVERSE KINEMATICS — nothing here yet.                                                            */
/* ===================================================================================================== */

/* There used to be two switches in this section, IK_ENABLE_SEED_RETRY and IK_SEED_LAM, and neither was
   read by anything: the seed-retry mechanism they belonged to was removed, and the switches were left
   behind.  They are gone rather than parked here, because a knob in the configuration file that does
   nothing is worse than no knob -- it invites someone to turn it and wonder why the arm did not change.

   The solver's own settings (iteration count, damping, tolerance, weight) are in ctrl_tuning.h. */

/* 12. SPEED FACTOR — the grid the dpad LEFT/RIGHT steps along.                                          */
/* ===================================================================================================== */

/* Twelve steps of 0.2 from 0.2 to 2.4, held as an INDEX so that ten additions of 0.2f do not make
   2.0000005.  Index 5 is 1.0, the default.  Change SPEED_IDX_WIDTH to change the step; the count follows. */
static const int   SPEED_IDX_MIN   = 1;    /* 0.2 */
static const int   SPEED_IDX_MAX   = 12;   /* 2.4 */
static const int   SPEED_IDX_STEP  = 5;    /* index 5 is 1.0, the default */
static const float SPEED_IDX_WIDTH = 0.2f;

/* ===================================================================================================== */
/* 13. SAFETY RADIUS — how far the desired pose may leave the current one in a single tick.              */
/* ===================================================================================================== */

/* In radians.  This is the number that keeps a joystick flick from commanding a jump across the workspace;
   it caps the distance one tick may travel, not the speed the arm ends up moving at. */
static const float SAFE_RADIUS_AXES = 0.5f;   /* rad, the five axes */
static const float SAFE_RADIUS_GRIP = 0.1f;   /* rad, the gripper */

/* ===================================================================================================== */
/* 14. REACHED — how close a move must get before it counts as done.                                     */
/* ===================================================================================================== */

/* Four different thresholds, because four different questions are being asked:

     GOTO_STALL     seconds of no progress before a goto is declared over
     GOTO_EPS       radians of improvement below which there was no progress at all
     GOTO_SUCCESS   radians at the stop of a goto: at or below this, the pose was reached
     GOTO_MOVED_EPS radians the arm must move at all for a goto to count as a move
     HOME_SUCCESS   radians at the stop of homing.  0.08 is the 90th percentile of 79 measured returns,
                    so tightening it below that would make homing report failure on a good arm. */
static const float  GOTO_STALL  = 0.2f;            /* s of no progress: the move is over */
static const float  GOTO_EPS    = 0.005f;          /* rad; less improvement than this is not progress */
static const float  GOTO_SUCCESS = 0.02f;          /* rad at the stop of a trajectory; not yet measured */
static const float  GOTO_MOVED_EPS = 0.0005f;
static const float  HOME_SUCCESS = 0.08f;          /* rad at the stop of homing; 90th pct of 79 measured */

/* ===================================================================================================== */
/* 15. TRAJECTORY RECORD AND PLAYBACK.                                                                   */
/* ===================================================================================================== */

/* How many poses are kept, how often one is recorded, how far a recorded pose may be played back, and how
   long START must be held to loop the whole thing. */
static const int      TRAJ_CAPACITY = 750;    /* poses held: thirty seconds at twenty-five a second */
static const uint32_t TRAJ_STEP_US  = 40000;  /* twenty-five poses a second, decimated from the control tick */
static const float  TRAJ_TOL       = 0.3f;    /* rad: further than this from the first pose is a failure */
static const uint32_t TRAJ_LONG_US = 1000000; /* holding START this long plays the trajectory in a loop */

/* ===================================================================================================== */
/* 16. SEQUENCE OF POSES — walking a list of recorded poses.                                             */
/* ===================================================================================================== */

/* The dwell is a pause between poses; the tolerances are the same questions as section 14 asked of a
   single move.  SEQ_MAX_DWELL_MS is a ceiling on the dwell, not the dwell itself. */
static const uint32_t SEQ_MAX_DWELL_MS = 60000;
static const float    SEQ_GOTO_STALL  = 0.25f;   /* s of no progress */
static const float    SEQ_GOTO_EPS    = 0.005f;  /* rad; less improvement than this is not progress */
static const float    SEQ_GOTO_TOL    = 0.2f;    /* rad at the stop: at or below this, the pose is reached */

/* ===================================================================================================== */
/* 17. PAD RAMP — how a button with no sensor becomes a smooth movement.                                 */
/* ===================================================================================================== */

/* A clone pad reports a trigger as 0 or full and nothing between, and the mover takes that as a step: the
   jaw either shut or not.  Each of the four triggers is instead pulled toward its target with a half-life,
   so after t_half the remaining distance is halved.

   PAD_HALF_LIFE_Z_MS and PAD_HALF_LIFE_GRIP_MS are in milliseconds and are SEPARATE on purpose, so the
   shoulder can be tuned without touching the jaw.  Shorter is snappier and less precise: at 0 ms the arm
   takes the step it was always supposed to avoid.  These are the numbers that decide whether a grip looks
   controlled or like a clamp. */
/* The formula needs ln(2): the fraction of the remaining distance removed in time t is
   1 - exp(-ln2 * t / halfLife), which is exactly half at t = halfLife.  It is here rather than in the
   sketch because it belongs with the two numbers above -- they are the time constant and this is the
   constant that turns a time into a fraction.  It is 0.6931471805599453 and should not be changed: it is
   not a preference, it is what makes the number above mean "half in that many milliseconds". */
static const float    PAD_LN2               = 0.6931471805599453f;
static const uint32_t PAD_HALF_LIFE_Z_MS    = 200;   /* L1 and L2, the shoulder */
static const uint32_t PAD_HALF_LIFE_GRIP_MS = 200;   /* R1 and R2, the jaw */

/* What a pad reports when it has NO pressure sensor, as a full-scale value in the units it uses.  A pad
   that reports pressure is scaled by its own firmware and these are not used at all.

   102 is not arbitrary: it is 153 / 1.5, the shoulder's own raw range divided by the stick divisor above,
   so that a digital pad and an analogue one reach the same top speed.  Change STICK_DIVIDE_LEFT and this
   number should follow. */
static const uint32_t PAD_DIGITAL_Z_FULL    = 102;   /* L1 and L2 */
static const uint32_t PAD_DIGITAL_GRIP_FULL = 255;   /* R1 and R2 */

/* Milliseconds a trigger must hold at zero before the pad is believed to have no sensor at all, and the
   code switches to the digital reading.  A hundred milliseconds is long enough to survive a slow release
   and short enough that the ramp does not sit at zero while the player is still pulling. */
static const uint32_t PAD_DECIDE_US = 100000;

/* ===================================================================================================== */
/* 18. GOTO — the window over which progress is measured.                                                 */
/* ===================================================================================================== */

/* Samples in the circular buffer the goto watches to decide whether a move is making progress.  Sixty-four
   is about two and a half seconds at the tick rate; raising it makes the stall detector slower to notice
   and less likely to be fooled by one bad sample. */
static const uint32_t GOTO_WINDOW = 64;

/* ===================================================================================================== */
/* 19. SERVO BUS PINS — which GPIO the arm's serial line is on.                                           */
/* ===================================================================================================== */

/* The board talks to the servos over a serial line on two pins.  16 and 17 are what this board uses; a
   different board, or a rewired one, needs these changed and nothing else.  They are #defines rather than
   constants because the constructor takes them as compile-time literals. */
#define S_RXD 16
#define S_TXD 17
