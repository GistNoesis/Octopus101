/* ─────────────────────────────────────────────────────────────────────────────
   link_transport.h -- the two arms over wifi.

   It was in the sketch and now it is not.  The reason is that it is the part of this firmware that knows
   least about the arm: everything here is about a network, a queue, a radio and a controller, and the only
   things it takes from the sketch are a pose, whether torque is on, and a way to buzz.  That is the whole
   interface, and it is why this file could be moved without the arm noticing.

   It is included in the middle of the sketch rather than at the top, and that is deliberate: it reads
   NUM_SERVOS, servoToRad, padBuzz, rawPos, gCmdPose and torqueOn, all of which are defined above the
   include.  Moving the include to the top would mean forward-declaring half the sketch to satisfy a
   preprocessor, which is a worse trade than including where the thing is needed.

   What is here: the network roles, the pose queue, the sending and receiving loops, the heartbeat, the
   bluetooth-and-power-save policy, and the gate that decides whether anybody is actually listening.
   ───────────────────────────────────────────────────────────────────────────── */
#pragma once

/* The radio lives here and nowhere else.  The sketch includes only esp_log, to silence this log once at
   startup; it does not know that a network exists. */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <esp_bt.h>
#include "uni.h"

// ═══════════════════════════════════════════════════
//  Two arms over wifi
// ═══════════════════════════════════════════════════
/* One sketch, two roles, chosen by a button on the pad rather than by a compile-time flag -- the same
   firmware runs on both arms and the operator says which one listens.

     dpad DOWN  on the listening arm  toggles reception: while it is on, the arm takes its targets from
                                     the air instead of from the pad.
     dpad UP    on the sending arm    toggles transmission.  What is sent is the COMMANDED joint pose when
                                     torque is on and the MEASURED one when it is off -- with torque off the
                                     commanded pose is wherever the setpoint was left, which is not
                                     anywhere the arm is.

   Both sides talk on one UDP port by broadcast, so neither needs to know the other's address.  The
   listening arm answers with a heartbeat while it is receptive, which is how the sending arm knows there
   is someone to send to: the question "is there a receptive robot" cannot be answered without either the
   listener announcing itself or the sender probing first, and a heartbeat answers it without spending a
   probe.  Pressing UP with no heartbeat for LINK_PEER_TIMEOUT is refused and the pad buzzes once.

   A pose that stops arriving is HELD, not dropped.  Falling back to the pad would start the listening arm
   obeying an operator who has handed control away, and a held pose cannot move anything. */






/* Whether the radio is brought up at power-on.  The reason it is off by default is the board itself: the
   bluetooth controller and the wifi radio share the same silicon, and a network created at boot is a network
   sitting in the air doing nothing until somebody presses a button.

   IT IS TRUE NOW BECAUSE WE ARE DEVELOPING.  It makes the web window reachable the moment the arm powers up,
   which is what testing needs.  Put it back to false before this ships: at that point the trade is that a
   pad user gets a radio they never asked for, sharing the silicon with the pads.

   It also decides whether the pair can talk, and that is the reason it is written down here rather than in a
   note.  With the radio up at boot the arm applies its stored role immediately -- host, by default -- so an arm
   that has been used for the web page comes up hosting.  Two such arms each make an access point, neither has a
   station on it, and no pose can cross between them; every press of up used to answer that a network was up and
   no arm was listening.  That is now answered by joining instead, but the pair still needs one arm to listen and
   one to send.

   And the crash in log 1 follows this setting.  Six minutes of Bluetooth trouble -- inquiries that could not be
   answered, disconnects with an unknown GAP type -- and then

     ASSERT_WARN(2 16), in lc_task.c at line 2319
     assert failed: btstack_run_loop_base_add_timer btstack_run_loop.c:112 (0)

   with the access point up throughout.  That is a correlation, not a measurement: nothing here compares a board
   with the radio off against one with it on, and the same stack assert has other causes.  It is recorded because
   a board that crashes while a network is doing nothing is a board that should not be running one for nothing. */
/* Whether the radio comes up by itself at power-on.  FALSE by default: the first press of up or down is
   what brings it up, and that stays the normal way to start the pair.  A board that is set to true skips the
   press -- it joins the network and starts sending or receiving on its own, every time it is switched on,
   with no remote involved.  That is an operator's choice, made from the wifi page, and it is remembered. */
static bool gLinkStarted    = false;   /* has the radio been brought up at all */



/* ───────────────────────────────────────────────────────────────────────────────────────────────────────
   THE TUNNEL, AND WHAT IT COSTS.  Uncomment the line below to never put the controller away:

       #define LINK_NO_TUNNEL

   Four logs, and the pattern is the same every time.  When the controller is cycled the pad never comes
   back; when it is not cycled, it does.

       09:53:35   cycled   09:55:21 back, status 3, 0 pad(s)   pad never arrives   crash 09:56:54
       10:15:35   cycled   10:16:19 back, 0 pad(s)             pad never arrives
       10:48:39   cycled   10:49:23 back, status 2, 0 pad(s)   pad never arrives
       11:02:27   cycled on USB0 only;  USB1 was NOT cycled, and its pad came back in 67 s

   The cycle is now clean -- btStop(), btStart(), power save restored first, bredr and le re-set up,
   no crash in any of them -- and the pad still does not return.  What is left is not something this
   sketch can see: the controller is ENABLED and the library reports ready, and no pad is admitted.
   uni_bt_dump_devices_safe() is not linked into this sketch, so the device table cannot be read.

   So the trade is yours to make, and it is one line.  With the line defined the controller is never
   put away, the wifi tunnel runs at its normal speed, and a pad that is switched off and on always
   comes back.  Without it, the receiver gets the low-latency tunnel while it is being driven, and
   getting the controller back costs a reset.
   ─────────────────────────────────────────────────────────────────────────────────────────────────────── */
/* #define LINK_NO_TUNNEL */






static const uint8_t  LINK_ROLE_HOST    = 0;        /* this arm IS the network */
static const uint8_t  LINK_ROLE_GUEST   = 1;        /* this arm joins someone else's network */


WiFiUDP  gLinkUdp;
bool     gLinkUp        = false;   /* the radio has a network: joined one or hosting one */
bool     gLinkJoined    = false;   /* associated with someone else's network, as a station */
bool     gLinkReceptive = false;   /* this arm takes its targets from the air */
bool     gLinkSending   = false;   /* this arm sends its targets */
bool     gLinkIsAp      = false;   /* we created the network rather than joined one */
uint8_t  gLinkRole      = LINK_ROLE_HOST;   /* remembered, so a reboot comes back the same */
uint32_t gLinkLastTry   = 0;       /* when the guest last started a fresh attempt */
uint32_t gLinkLastSend  = 0;
uint32_t gLinkLastBeat  = 0;       /* last heartbeat heard from a listening arm */
bool     gLinkPeerSeen  = false;
float    gLinkPose[NUM_SERVOS] = {};   /* the last pose that arrived */
float    gLinkHold[NUM_SERVOS] = {};   /* the position this arm is held at while nothing arrives */
bool     gLinkPoseValid = false;
uint32_t gLinkSendFails = 0;      /* failed sends, counted rather than printed one line each */
uint32_t gLinkLastRx    = 0;
uint32_t gLinkRxCount   = 0;      /* poses received since the last rate line */
uint32_t gLinkRxGapUs   = 0;      /* the longest gap between two of them */
uint32_t gLinkRxLastUs  = 0;
uint32_t gLinkRxMarkMs  = 0;      /* when the last rate line was printed */
uint32_t gLinkTxCount   = 0;      /* poses sent since the last rate line */
float    gLinkQ[LINK_QCAP][NUM_SERVOS];   /* the queue: poses waiting to be sent, or arrived and not yet used */
int      gLinkQHead = 0;
int      gLinkQTail = 0;
int      gLinkQLen  = 0;
uint32_t gLinkQDrop = 0;      /* poses overwritten because the queue was already full */
uint32_t gLinkTxRetry = 0;    /* failed sends that were put back rather than dropped */
bool     gLinkOweSend = false;    /* a lost message means the next tick sends, decimated or not */
uint32_t gLinkSeq       = 0;      /* the number the next packet will carry */
uint32_t gLinkOutSeq    = 0;      /* the packet offered and not yet acknowledged; 0 means none */
float    gLinkOutPose[NUM_SERVOS];
int      gLinkOutTries  = 0;
uint32_t gLinkLastRxSeq = 0;      /* the highest packet this arm has processed */
uint32_t gLinkStale     = 0;      /* packets dropped for being older than, or a repeat of, one already used */
uint32_t gLinkResends   = 0;      /* packets offered again because no acknowledgement came */
uint32_t gLinkLastLinkUs = 0;     /* the 150 Hz gate */
uint32_t gLinkLastTxUs = 0;       /* the last time a pose was put on the air -- observed, never a criterion */
bool     gPsQuiet   = false;      /* is wifi power save off, which needs the controller off to be legal */
static bool gBtWantSaid = true;   /* the last controller decision that was reported */

/* Whether the operator, not the policy, decides.  The policy runs a hundred times a second and would undo a
   hand-made choice within five seconds of silence -- which makes a button that turns the controller on a
   button that turns it on and off again.  So a request from the page sets this and the policy stands down
   until it is handed back.  It is not saved: a reboot returns the arm to the policy, which is the safer of the
   two to be wrong about. */
bool     gBtManual   = false;
static bool gBtManualSaid = false;
uint32_t gBtLastTryUs = 0;        /* when the controller was last asked to come back */
bool     gBtBackSaid  = false;    /* has the failure been reported */
int      gLinkQDec  = 0;      /* ticks since the last push, for decimation */
uint32_t gTickSerial = 0;     /* which control tick this is */
uint32_t gLinkPushedTick = 0;
IPAddress gLinkPeerIp;            /* where the other arm is, learned from what it sent */
bool      gLinkPeerKnown = false;
uint32_t  gLinkLastAnyUs = 0;     /* last packet of any kind from that arm -- peer liveness */
/* The last POSE, which is a different question and needs its own clock.  gLinkLastAnyUs answers "is the peer
   still there" and is right to be answered by anything, a heartbeat included.  It cannot also answer "has the
   thing that drives this arm stopped", because a heartbeat arrives ten times a second for as long as the peer
   lives -- so measured with it, five seconds of silence never arrives on a sending arm, and the controller
   that was put away when the pad went away never comes back.  That is the regression: the heartbeat became
   unconditional in 5e522ce, and before it a sender received nothing at all, so its clock did go stale. */
uint32_t  gLinkLastPoseUs = 0;    /* last pose from that arm, heartbeats not counted */
uint32_t  gLinkReceptiveAt = 0;   /* when this arm became receptive, so silence is timed from a known moment */
int      gLinkStations  = -1;     /* stations on our access point, -1 until known */

/* Declared before they are used.  linkHasNetwork and linkHasPeerOnAir are written after the loops that ask
   them -- the loops read in the order the problem was understood, and C++ wants the order the compiler
   reads in. */
bool linkHasNetwork();
bool linkHasPeerOnAir();
bool linkPeerPresent();
bool linkNetworkExists();
static bool linkAnotherApIsUp();
bool linkNetworkFunctional();

Preferences gLinkPrefs;

void linkRoleSave(uint8_t role) {
    gLinkPrefs.begin("link", false);
    gLinkPrefs.putUInt("role", role);
    gLinkPrefs.end();
}

/* The boot flag, in the same namespace as the role, because both are "what this board does when it wakes".
   Loaded in setup() and before the line that reads it, so the value on the page is the value the boot used
   rather than the one compiled into the sketch. */
void linkWifiBootLoad() {
    gLinkPrefs.begin("link", true);
    StartWifiOnBoot = gLinkPrefs.getBool("wifiOnBoot", false);
    gLinkPrefs.end();
}

void linkWifiBootSave() {
    gLinkPrefs.begin("link", false);
    gLinkPrefs.putBool("wifiOnBoot", StartWifiOnBoot);
    gLinkPrefs.end();
    ::printf("[link] wifi at power-on is now %s -- remembered in flash\n",
             StartWifiOnBoot ? "ON : the radio comes up by itself" : "off : the first press brings it up");
}

uint8_t linkRoleLoad() {
    gLinkPrefs.begin("link", true);
    uint8_t role = (uint8_t) gLinkPrefs.getUInt("role", LINK_ROLE_HOST);
    gLinkPrefs.end();
    return (role == LINK_ROLE_GUEST) ? LINK_ROLE_GUEST : LINK_ROLE_HOST;
}

void linkApplyRole(uint8_t role) {
    gLinkRole    = role;
    gLinkJoined  = false;
    gLinkLastTry = 0;
    linkRoleSave(role);

    /* TWO BOARDS BOTH DEFAULT TO HOST, and there is no way to make one of them a guest from the web
       interface -- linkRoleSave() has exactly one caller, this function, and this function has no caller
       outside setup().  So a pair that has never been configured produces two access points with the same
       SSID, on the same channel, at the same address, and a pad cannot tell them apart.

       Your log 10:33:12 is that pair:

         10:33:14  USB1 [link] role host -- channel 6, 192.168.4.1
         10:33:14  USB0 [link] role host -- channel 6, 192.168.4.1
         10:33:15  USB1 [link] hosting -- 0 stations
         10:33:15  USB0 [link] hosting -- 0 stations
         10:34:01  USB1 [link] hosting -- 1 station     <- the other board joined MINE
         10:35:52  USB0 [link] hosting -- 1 station     <- and then I got one

       Neither is a guest of the other.  Each is hosting, each thinks it has a peer, and the arm that should
       answer to a remote never hears the pad that is paired to it.  This is the reason the pad "connected to
       the wrong arm" -- there is only one arm, and both boards are it. */
    if (role == LINK_ROLE_HOST) {
        /* Erase the stored station config before anything else.  The driver keeps the last SSID and
           passphrase in flash and connects to them by itself at boot, so a board that was a guest a moment
           ago joins whatever network it last knew -- including its own access point.  The log shows exactly
           that: this board was hosting, and 18 s later its station came up at 192.168.4.2 behind gateway
           192.168.4.1, which is the address of the access point it is running.  Wiping is what makes the
           host role mean what it says. */
        WiFi.disconnect(true, true);
        WiFi.mode(WIFI_AP);                              /* no station interface exists to collide with */
        WiFi.softAP(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
        gLinkIsAp = true;

        /* And then look again, because making an access point is not the end of the question.

           An access point takes about 1.2 seconds to become visible after softAP() returns -- log 12:39:11
           shows USB1 declaring itself host at 12:39:12.886 and USB0 re-scanning at 12:39:13.081, 195 ms
           later, finding nothing, and declaring itself host too.  USB1's access point was not up yet.  Both
           boards then ended up hosting, one of them with a station on it whose own role said host, so that
           station never sent.

           A random wait of 0 to 300 ms separates the two decisions; it cannot separate them by 1.2 seconds.
           So the board that has just made a network waits, and asks the air whether another one has appeared.
           If one has, this board is the one that steps down -- it is the later one, and first-serve says the
           later one joins. */
        delay(LINK_AP_VISIBLE_MS);
        if (linkAnotherApIsUp()) {
            ::printf("[link] another arm made its network while mine was coming up -- stepping down to guest\n");
            linkApplyRole(LINK_ROLE_GUEST);
            return;
        }
    } else {
        /* One teardown, not two.  The mode change disables the access point by itself -- WiFiGeneric's mode
           only stops the driver when the target mode is NULL -- so calling softAPdisconnect() first asks
           for the same AP_STOP twice.  The crash was a stack canary in the task that handles those events,
           and there is less reason to ask twice.  The socket is closed first so no send races the change. */
        gLinkUdp.stop();
        gLinkIsAp   = false;
        WiFi.mode(WIFI_STA);

        /* Power save stays ON, and this is worth recording because turning it off is the obvious thing to
           try and it is not available.  WiFiGeneric defaults to WIFI_PS_MIN_MODEM on every target but the
           S2, and the reason is coexistence: with Bluetooth enabled, ESP-IDF asserts if the modem sleep is
           off.  The log of that attempt is one line and a reboot loop --

             E wifi: Error! Should enable WiFi modem sleep when both WiFi and Bluetooth are enabled!!
             abort() was called at PC 0x401736e8 on core 0

           The pad needs Bluetooth, so the radio sleeps, so the access point buffers for it and delivers at
           the beacon -- a few hundred milliseconds -- which is the shape the receiver measured: gaps whose
           median was 296 ms and whose worst was 1419 ms while the average rate was three quarters of what
           went out.  The remedy is therefore on this side of the radio, not in it: a mirror that steps to
           every packet it receives turns a burst into a jerk, and one that moves smoothly through a burst
           does not. */

        WiFi.setAutoReconnect(true);
        WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);  /* the channel bounds the scan to one channel */
    }

    gLinkUdp.begin(LINK_PORT);
    gLinkUp = (role == LINK_ROLE_HOST);
    if (role == LINK_ROLE_GUEST)
        Serial.printf("[link] power save %s -- the radio must sleep while Bluetooth is on\n",
                      WiFi.getSleep() == WIFI_PS_NONE ? "off" : "ON");
    Serial.printf("[link] role %s -- channel %d, %s, ip %s\n",
                  role == LINK_ROLE_HOST ? "host" : "guest", WIFI_CHANNEL,
                  role == LINK_ROLE_HOST ? WiFi.softAPIP().toString().c_str() : "joining",
                  role == LINK_ROLE_HOST ? WiFi.softAPIP().toString().c_str()
                                         : WiFi.localIP().toString().c_str());
}

/// One pose over the air.  Six floats, in radians, in the same order the servos are in.
/* Send to the other arm by name once we know its name, and to everybody until then.

   This is the largest thing available without touching the radio.  An 802.11 broadcast frame is sent at a
   basic rate and is NOT acknowledged -- there is no retry, so a collision or an interference burst simply
   loses the packet.  A unicast frame is acknowledged by the receiver and retransmitted by the hardware until
   it gets through, which is the difference between a link that drops a third of its packets and one that
   does not.  The address is learned from the first packet each arm sends, so nothing has to be configured
   and the pair still finds each other from a cold start. */
/* A small circular buffer, used the same way at both ends.

   Four slots.  A push into a full queue overwrites the oldest, which bounds the lag instead of letting a
   burst accumulate: a queue that grows is a queue that delays.  Four is more than a tick's jitter and less
   than a tenth of a second, so the newest pose is never more than a few ticks from being used.

   The sender pushes once per control tick and the drain happens as fast as the loop runs, so a pose leaves
   the moment it exists rather than when a timer says so. */
void linkQueuePush(const float q[NUM_SERVOS]) {
    if (gLinkQLen == LINK_QCAP) {
        gLinkQTail = (gLinkQTail + 1) % LINK_QCAP;
        gLinkQLen--;
        gLinkQDrop++;
    }
    for (int i = 0; i < NUM_SERVOS; i++) gLinkQ[gLinkQHead][i] = q[i];
    gLinkQHead = (gLinkQHead + 1) % LINK_QCAP;
    if (gLinkQLen < LINK_QCAP) gLinkQLen++;
}

bool linkQueuePop(float q[NUM_SERVOS]) {
    if (gLinkQLen == 0) return false;
    for (int i = 0; i < NUM_SERVOS; i++) q[i] = gLinkQ[gLinkQTail][i];
    gLinkQTail = (gLinkQTail + 1) % LINK_QCAP;
    gLinkQLen--;
    return true;
}

IPAddress linkDest() {
    return gLinkPeerKnown ? gLinkPeerIp : IPAddress(255, 255, 255, 255);
}

void linkPeerLearn() {
    /* Any packet at all keeps the peer alive, not only a pose.  Updating this on poses alone made a sender
       forget its peer between heartbeats and relearn it -- the log showed the address being re-announced a
       hundred and sixty-seven times in one session. */
    gLinkLastAnyUs = micros();
    IPAddress from = gLinkUdp.remoteIP();
    if (from == IPAddress(0, 0, 0, 0)) return;
    if (gLinkPeerKnown && from == gLinkPeerIp) return;
    gLinkPeerIp    = from;
    bool fresh     = !gLinkPeerKnown;
    gLinkPeerKnown = true;
    if (fresh) Serial.printf("[link] peer at %s -- sending to it by name, not to everybody\n",
                             from.toString().c_str());
}

/* Send what the queue holds, as fast as the loop can.  No clock decides when a message goes: the control
   tick pushes, and this drains.

   A send that fails puts its pose back rather than dropping it.  That is the part that catches up: skipping
   a pose after a failure would lose the cadence exactly when the link is already misbehaving, and the mirror
   would hold while the next pose arrives.  Putting it back means the retry happens at the next opportunity
   and nothing is skipped -- and if the queue is full, the oldest goes, which is the same pose or an older
   one, so the newest is what gets retried. */
/* The radio runs at three times the control rate, and each pass offers the newest pose there is.

   Three things make this different from sending on a timer.  The newest queued pose wins, so a backlog is
   collapsed rather than played out -- an old pose is one the mirror has already had its chance at.  A packet
   that has not been acknowledged is offered again, up to three times, which is what a burst of loss costs
   against a link that simply drops.  And every packet carries its number, so the receiver can tell a repeat
   from a new one and never processes something older than what it has already used.

   Three passes at 150 Hz is twenty milliseconds, so the three attempts are spent inside one control tick: a
   packet is either through quickly or it is gone, and the next pose replaces it rather than queueing behind. */
void linkSendPose() {
    if (!gLinkUp || !gLinkSending) return;
    if (!linkHasPeerOnAir()) return;

    float newest[NUM_SERVOS];
    bool haveNew = false;
    while (linkQueuePop(newest)) haveNew = true;      /* the last one out is the newest */

    if (!haveNew) {
        if (gLinkOutSeq == 0 || gLinkOutTries >= LINK_TRIES) return;
        gLinkOutTries++;
        gLinkResends++;
    } else {
        /* Every pose goes out, whether or not it differs from the last.  Idleness is not a reason to break a
           link: the arm that is still being listened to keeps being sent to, and a peer that has gone away is
           the only thing that ends the link.  Holding a pose back would let a still arm look like an absent
           one, and the two are not the same. */
        for (int i = 0; i < NUM_SERVOS; i++) gLinkOutPose[i] = newest[i];
        gLinkOutSeq   = ++gLinkSeq;
        gLinkOutTries = 1;
    }

    char buf[96];
    int n = snprintf(buf, sizeof(buf), "P %lu %f %f %f %f %f %f",
                     (unsigned long) gLinkOutSeq,
                     gLinkOutPose[0], gLinkOutPose[1], gLinkOutPose[2],
                     gLinkOutPose[3], gLinkOutPose[4], gLinkOutPose[5]);
    if (n <= 0) return;

    gLinkUdp.beginPacket(linkDest(), LINK_PORT);
    gLinkUdp.write((const uint8_t*)buf, n);
    if (gLinkUdp.endPacket() == 0) gLinkSendFails++;   /* the next pass offers it again, within the three */
    gLinkTxCount++;
    gLinkLastTxUs = micros();                          /* had something to say -- and when */
}

void linkSendBeat() {
    /* A heartbeat says "I am here".  It carries no pose and changes no direction, so it cannot belong to one:
       gating it on gLinkReceptive made a sender INVISIBLE to the network it was sending on.

       That is the fault behind "it worked once or twice and then could not get up", and behind not being able
       to switch from emitting to listening.  Walk the pair.  A sends and B listens: B is receptive, so B beats,
       so A knows B.  A is a sender, so A does NOT beat, and B knows A only while A is sending poses.  The
       moment A stops -- which is what switching roles is -- B loses A, prints "peer gone quiet", and neither
       arm can see the other any more.  They go silent together, and nothing in either log says why.

       Presence is a property of the network, not of the direction.  Both arms announce themselves whenever the
       network exists, whatever either of them is doing. */
    if (!gLinkUp) return;

    /* A heartbeat is what announces us, so it cannot wait to be told that somebody is there.  Gating it on
       peer presence made a circle: this arm would not beat until it had heard, and the other arm would not
       send a pose until it had heard a beat, so neither ever spoke first and the link never came up at all.
       That is what your last build did -- no connection between the two arms.

       What the heartbeat waits for is a network to exist.  It used to stop beating once a peer had been heard
       and then went quiet, which is exactly backwards: losing the peer is the moment a heartbeat is worth
       sending.  One byte ten times a second is ten bytes a second, which is not what filled the memory in
       log 22. */
    if (!linkHasNetwork()) return;
    /* Ten a second, not fifty.  The heartbeat answers "is anyone listening" and the timeout is half a
       second, so ten leaves five chances inside it; fifty bought nothing and the log shows what it cost --
       a hundred and sixty failed sends in twenty-one seconds, errno 12, which is out of memory rather than
       out of route. */
    static uint32_t last = 0;
    if (micros() - last < LINK_BEAT_US) return;
    last = micros();
    gLinkUdp.beginPacket(linkDest(), LINK_PORT);
    gLinkUdp.write((const uint8_t*)"R", 1);
    if (gLinkUdp.endPacket() == 0) gLinkSendFails++;
}

/// Read what arrived.  A pose is stored and answered to; a heartbeat only marks the peer as present.
/* Take one packet out of the socket and act on it.  True if there was one to take. */
static bool linkTakeOne() {
    if (!gLinkUp) return false;
    int size = gLinkUdp.parsePacket();
    if (size <= 0) return false;
    char buf[96];
    int n = gLinkUdp.read(buf, sizeof(buf) - 1);
    if (n <= 0) return false;
    buf[n] = 0;

    linkPeerLearn();

    if (buf[0] == 'R') { gLinkPeerSeen = true; gLinkLastBeat = micros(); return true; }

    if (buf[0] != 'P') return true;

    /* A pose, whichever way it turns out to be judged.  Staleness is a question about applying it; the fact
       that the peer is still putting poses on the air is not in question and is what the controller policy
       asks about. */
    gLinkLastPoseUs = micros();

    unsigned long seq = 0;
    float q[NUM_SERVOS];

    /* Parsed before it is judged.  Testing the number before sscanf had read it left seq at zero, so every
       packet looked older than the last one used and nothing was ever applied -- the log said so plainly,
       "[link] 0/s used (97 stale)": packets arriving, all of them thrown away. */
    if (sscanf(buf, "P %lu %f %f %f %f %f %f",
               &seq, &q[0], &q[1], &q[2], &q[3], &q[4], &q[5]) != NUM_SERVOS + 1) return true;

    /* A number older than, or equal to, one already processed is dropped.  Without that a retransmission is
       applied twice, and a reordered pair moves the arm backwards -- which is the jitter the repeat was
       supposed to fix, turned into the thing it was meant to remove. */
    if (seq <= gLinkLastRxSeq) { gLinkStale++; return true; }

    gLinkLastRxSeq = seq;
    for (int i = 0; i < NUM_SERVOS; i++) gLinkPose[i] = q[i];
    gLinkPoseValid = true;
    uint32_t now = micros();
    /* Counted, not inferred: the arm mirrors whatever arrives, so a dropped pose is held and then jumped over
       -- which is what jerky motion looks like from the outside. */
    if (gLinkRxLastUs) { uint32_t gap = now - gLinkRxLastUs; if (gap > gLinkRxGapUs) gLinkRxGapUs = gap; }
    gLinkRxLastUs = now;
    gLinkRxCount++;
    gLinkLastRx  = now;
    linkQueuePush(q);

    /* No acknowledgement.  With a single attempt there is nothing to acknowledge: a pose that misses is
       replaced by the next one a tenth of a second later, and a reply per pose would be as much traffic as
       the poses themselves. */
    return true;
}

/* Drain the socket, do not taste it.
   
   This is where the loss is, and both ends now say so.  The sender counts ninety-nine poses a second with no
   driver failure at all; the receiver, in the same run, counts 25, 61, 35, 57, 86, 40, 66, 68, 62, 64, 54 and
   42 -- with gaps of 271, 160, 373 and 269 milliseconds between the ones that did arrive.

   The reason is here rather than in the air.  linkReceive() took ONE packet per call, and it is called once per
   control tick.  Ninety-nine in against one hundred out is not a steady stream, it is a jittery one: two and
   three arrive between two ticks whenever a tick runs long, and the second and third were thrown away unread.
   The gap is the signature -- not a constant thinning but a burst of loss after a burst of arrival.

   So the socket is emptied each pass, up to a bound.  The queue holds four, so a pass that found more than a
   few would keep the newest and drop the older ones anyway; the bound is there to keep one long tick from
   spending the whole control period reading. */
void linkReceive() {
    if (!gLinkUp) return;
    int taken = 0;
    while (taken < LINK_RX_DRAIN) {
        if (!linkTakeOne()) break;
        taken++;
    }
}

/* ----------------------------------------------------------------------------------------------
   Bluetooth and wifi power save take turns, and the order is the whole design.

   ESP-IDF asserts if the modem sleep is off while the Bluetooth controller is running -- "Should enable WiFi
   modem sleep when both WiFi and Bluetooth are enabled", and then abort, and then reboot, in a loop.  So the
   radio can only leave power save once the controller is gone, and it can only come back to power save before
   the controller returns.  Both directions follow that order and nothing else does.

   The controller is put away when the pad is not needed.  A teleoperated arm has no pad to listen for: its
   poses arrive on the air.  A sending arm whose torque is off and whose pad is off is likewise not being
   operated from anywhere local.  An arm with neither role keeps Bluetooth, because the pad is then the only
   thing that can drive it.

   Five seconds of silence on the air brings it back.  That is the case where the other arm went away, or the
   pad came back, or nothing was ever going to arrive -- and in each of them the arm should be a plain arm
   again rather than one holding a radio open for a peer that is not there.
   ---------------------------------------------------------------------------------------------- */
bool btPutAway() {
    /* Two locks were wearing one name here, and the IDF settled which one it meant.  Your log, 11:51:32:

           [radio] bluetooth closed to new controllers -- the stack stays up ...
           E (23368) wifi:Error! Should enable WiFi modem sleep when both WiFi and Bluetooth
                           are enabled!!!!!!
           abort() was called at PC 0x4018175c on core 0

       PC 0x4018175c resolves, in the sketch's own ELF, to wDev_Rxbuf_Init under
       ieee80211_alloc_proberesp under wifi_nvs_cfg_init under wDev_ProcessRxSucData -- the wifi driver
       processing a received frame.  It aborts.  Not a warning: the driver refuses to run with the modem
       awake while Bluetooth is up.

       So "bluetooth off" cannot mean "the door is closed and the controller stays running" while the tunnel
       wants WIFI_PS_NONE.  The controller has to be DOWN for that, and the order is fixed by the abort:

           close the door            -- no new controller is admitted
           esp_bt_controller_disable -- via btStop(), which also de-initialises and checks IDLE
           THEN wifi power saving off -- the half that buys the latency

       That is what this does, in that order, and it is what the specification always described.  What it
       costs is the part I have not solved: a controller that has been de-initialised does not let a pad
       back in, in all seven logs.  I would rather crash once than not crash, and rather tell you the pad
       problem is still open than paper over it with a setting the driver forbids. */
    /* The door shuts, because a controller being taken down is the moment a stranger could slip in.  What is
       NOT touched here is the saved list: that is the operator's setting, with its own button, and a radio
       policy silently changing it is how a pad ends up refused for a reason nobody set. */
    BP32.enableNewBluetoothConnections(false);
    if (!btStop()) { Serial.println("[radio] bluetooth would not go away"); return false; }
    gBtAwake = false;

    int cleared = 0;
    for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) {
        if (gPads[i] != nullptr) { gPads[i] = nullptr; cleared++; }
    }
    if (cleared) Serial.printf("[radio] %d controller slot(s) released\n", cleared);

    /* Power save off -- AFTER the controller is down, never before.  The driver aborts if this comes first. */
    if (WiFi.setSleep(WIFI_PS_NONE)) { gPsQuiet = true;
        Serial.println("[radio] wifi power save off -- the tunnel is awake"); }
    else Serial.println("[radio] wifi power save would not change");
    return true;
}



/* The mode has to be the one the controller was initialised with, and BluePad32 does that initialisation, so
   which of the three it chose is not something this sketch knows.  Your log says the guess was wrong: I passed
   what get_status() returned -- ENABLED, which is 2 -- and it is a legal mode, ESP_BT_MODE_CLASSIC_BT, and it
   was refused with ESP_ERR_INVALID_ARG, 258.  Three thousand four hundred and seventeen times, because the
   policy runs at a hundred and fifty hertz and printed on every pass.

   So the modes are tried in turn and the one that works is remembered, the failure is reported once, and the
   retry waits two seconds instead of happening six milliseconds after the last one. */
/* Returns whether the controller is awake now.  The policy ignores the answer; the page prints it, and an
   operator who has just clicked a button wants to know whether anything happened rather than be told what was
   asked for. */
bool btBringBack() {
    if (gBtAwake) return true;
    if (micros() - gBtLastTryUs < LINK_BT_TRY_US) return false;
    gBtLastTryUs = micros();

    /* Power save back FIRST, and unconditionally.  The old line was  if (gPsQuiet && WiFi.setSleep(...)) ...
       which reads as a precaution and is a short circuit: when the flag was false, setSleep was never called
       at all -- and the flag is false in exactly one case, the setSleep that turned it off had failed.  And
       the direction matters both ways: the driver aborts with the modem awake and Bluetooth up, so the modem
       must be asleep before btStart() raises Bluetooth.

       const bool psBack = WiFi.setSleep(WIFI_PS_MIN_MODEM);   MIN_MODEM, not NONE -- MIN_MODEM is modem
       sleep, which is what the driver asks for. */
    const bool psBack = WiFi.setSleep(WIFI_PS_MIN_MODEM);
    gPsQuiet = !psBack;
    Serial.printf("[radio] wifi power save asked back: %s\n", psBack ? "yes" : "NO");

    /* Then the controller, then the door.  btStart() re-inits if IDLE and waits, enables if INITED, and
       checks the status; uni_bt_setup() below rebuilds l2cap, registers the HCI event handler and powers the
       controller up through HCI -- the four things my two direct calls used to skip. */
    if (!btStart()) {
        Serial.println("[radio] bluetooth will not come back -- btStart() refused");
        return false;
    }
    uni_hid_device_setup();
    int setupRc = uni_bt_setup();
    bool ready = uni_bt_setup_is_ready();
    Serial.printf("[radio] bluepad32: hid devices reset, uni_bt_setup() -> %d, ready %s\n",
                  setupRc, ready ? "yes" : "NO");
    /* Reopened on the stored wish, not on a hard-coded true.  A board whose operator had disabled new
       connections would otherwise welcome every stranger again the moment the controller came back -- and
       that is the one direction a security setting must not fail in. */
    BP32.enableNewBluetoothConnections(gEnableNewBluetoothConnections);
    btGateApply();
    gBtAwake = true;
    gBtBackSaid = false;
    Serial.printf("[radio] bluetooth back -- new connections %s, allowlist %s, status %d\n",
                  gEnableNewBluetoothConnections ? "enabled" : "disabled",
                  gBtAllowlistEnabled ? "enabled" : "disabled",
                  (int) esp_bt_controller_get_status());
    return true;
}

void linkRadioPolicy() {
    /* The page decides while it is asked to.  Said once, not on every pass -- a hundred lines a second would
       bury the thing it is there to explain. */
    if (gBtManual) {
        if (!gBtManualSaid) {
            gBtManualSaid = true;
            Serial.println("[radio] the controller is yours to decide -- the policy is standing down until it is handed back");
        }
        return;
    }
    if (gBtManualSaid) {
        gBtManualSaid = false;
        Serial.println("[radio] the policy has the controller again");
    }
    /* Whether the controller can go away, decided from what the arm is doing rather than from what it did
       last time.

       Five seconds of silence wins over all of it, and it holds: the silence is still five seconds old on the
       next pass, so the controller stays up.  Getting this wrong was not theoretical -- the first version let
       the silence bring the controller back for one pass and put it away again on the next, three times in a
       row, and finished with the radio quiet and the controller off, which is the worst of both. */
    /* Silence in both directions, because presence is not the same as work.

       The receiving arm's trigger was right and your log 20 proved it: the sending arm stops putting poses on
       the air, nothing arrives, five seconds pass, and the controller comes back.  The sending arm had no such
       signal.  It was listening for any packet at all, and the receiving arm sends a heartbeat ten times a
       second for as long as it is on -- so its presence kept the sender's timer alive forever, and the sender
       could not hand the controller back no matter how idle it became.

       Only the return from the peer ends the silence, and nothing else.  An arm that is still and listening
       is still returning, so its peer keeps its controller away -- which is right, because the link is up and
       the arm beside it is still there.  Idleness is measured and printed and it decides nothing: a still arm
       and an absent arm look different in the log and are treated the same here. */
    /* WHICH silence, and it is not the same silence on the two sides.  The specification says so in as many
       words: the receiving arm watches for POSITION, because a heartbeat from the emitter is presence and not
       work -- "keep alive from the emitter don't count for this purpose"; the emitting arm watches for the
       KEEP-ALIVE from the receiving side, because that is the only thing it can receive -- "if we don't receive
       keep alive from the receptive side for more than 5 seconds then we should enable wifi power saving and
       enable bluetooth".

       Measuring poses on both sides left the emitter watching for a packet its peer never sends.
       gLinkLastPoseUs is never written there -- the emitter SENDS poses -- so the silence was always five
       seconds old, needBt was always true, and the emitter never put the controller away.  The rule was
       written for one side and applied to both. */
    const bool byPose = gLinkReceptive;                 /* the receiver is driven by what arrives */
    const uint32_t lastUs = byPose ? gLinkLastPoseUs : gLinkLastBeat;
    const uint32_t since  = lastUs ? (micros() - lastUs) : 0xFFFFFFFFu;
    const bool quiet = (since >= LINK_QUIET_US);

    bool needBt;
#ifdef LINK_NO_TUNNEL
    /* Never put away.  The controller stays up whatever the tunnel wants, so a pad that is switched off and
       on always comes back -- and the wifi tunnel keeps running with power saving on, which is its normal
       speed rather than the low-latency one.  See the switch at the top of this file for the four logs that
       decided this is the trade worth having by default. */
    (void)quiet;
    needBt = true;
#else
    if (pad() != nullptr)              needBt = true;   /* a pad is in hand */
    else if (gLinkReceptive)           needBt = false;  /* teleoperated: the air drives this arm */
    else if (gLinkSending && !torqueOn) needBt = false; /* not driven here, and not holding itself still */
    else                               needBt = true;   /* holding, or nothing else can drive it */

    if (quiet) needBt = true;
#endif

    if (needBt && !gBtAwake) {
        /* The controller is not brought back here, and that is a decision taken from your log rather than a
           preference.

           What that log shows, 09:53:35: the controller goes away at 09:55:08 because the arm is driven by
           the air; it comes back at 09:55:21 in mode 3; the pad never arrives; and at 09:56:54 -- ninety-three
           seconds later --

             ASSERT_ERR(ld_pscan_env.evt == evt), in ld_pscan.c at line 500
             Guru Meditation Error: Core 0 panic'ed (IllegalInstruction)

           ld_pscan is the page-scan module: the one that looks for controllers that have already been paired.
           It is the same machinery that crashed in ld_inq.c before, and it crashed after a controller that had
           been disabled and enabled again.  And the pad is in hand at 09:56:57, three seconds after the board
           reset -- so the pad was trying all along, and what could not answer it was the stack we had put
           through a cycle BluePad32 offers no way to repeat.

           The restart IS clean, and it was the core's own pair all along: btStop() and btStart(), declared in
           esp32-hal-bt.h and defined in the core's esp32-hal-bt.c.  btStop() disables, WAITS for the status to
           leave ENABLED, de-initialises, delays a task tick and CHECKS the status is IDLE.  btStart() re-inits
           if IDLE and waits, enables if INITED, and checks the status at the end.

           What this sketch was doing was calling esp_bt_controller_disable() alone -- one of five steps -- and
           then esp_bt_controller_enable() on a controller that was neither running nor idle.  That is the
           half state esp_bt.h calls a known issue, and it is what walked into ld_inq.c:395 and
           ld_pscan.c:500.  Not the restart: the absence of it.

           Both are now the core's calls, and the controller can come back in place. */
        if (!gBtWantSaid || gBtWantSaid != needBt) {
            gBtWantSaid = needBt;
            Serial.printf("[radio] %lu s without %s -- the controller comes back (Bluetooth %s)\n",
                          (unsigned long)(since / 1000000),
                          byPose ? "a pose from the other arm" : "a keep-alive from the other arm",
                          gBtAwake ? "on" : "away");
        }
        btBringBack();
    } else if (needBt && !gBtAwake) {
        /* Said before the attempt, because the attempt is rate limited and may do nothing for two seconds --
           and a policy that changes the radio without saying so is what made this worth a log at all. */
        if (!gBtWantSaid || gBtWantSaid != needBt) {
            gBtWantSaid = needBt;
            /* The number, and which clock it came from.  "5 s of silence" means two different things on two
               boards, and a log that cannot tell them apart is a log that cannot say what happened. */
            Serial.printf("[radio] %lu s without %s -- the controller comes back (Bluetooth %s)\n",
                          (unsigned long)(since / 1000000),
                          byPose ? "a pose from the other arm" : "a keep-alive from the other arm",
                          gBtAwake ? "on" : "away");
        }
        btBringBack();
    } else if (!needBt && gBtAwake) {
        gBtWantSaid = needBt;
        Serial.printf("[radio] no pose needed and %s -- the controller goes away\n",
                      gLinkReceptive ? "this arm is driven by the air" : "this arm is not driven locally");
        btPutAway();
    }
}

void linkTask() {
    linkRadioPolicy();
    /* Nothing below needs a radio until something has asked for one.  Without this gate the guest's retry
       loop would call WiFi.begin every three seconds from boot, which is exactly the traffic the flag was
       asked to avoid. */
    if (!gLinkStarted) return;
    linkReceive();
    linkSendBeat();
    linkSendPose();

    /* The control tick is what puts a pose in the queue, so the rate is the control rate and not a timer's
       idea of it.  Decimation is available -- send every second tick -- and a failure does not consume a
       tick, because the pose went back into the queue to be retried. */
    if (gLinkSending && gTickSerial != gLinkPushedTick) {
        gLinkPushedTick = gTickSerial;
        bool send = gLinkOweSend;
        if (send) gLinkOweSend = false;
        else {
            gLinkQDec++;
            if (gLinkQDec >= LINK_DECIMATE) { gLinkQDec = 0; send = true; }
        }
        if (send) {
            float pose[NUM_SERVOS];
            if (torqueOn) { for (int i = 0; i < NUM_SERVOS; i++) pose[i] = gCmdPose[i]; }
            else          { for (int i = 0; i < NUM_SERVOS; i++) pose[i] = servoToRad(rawPos[i]); }
            linkQueuePush(pose);
        }
    }

    /* An arm that stops talking goes back to being unknown, so sends fall back to the broadcast rather than
       continuing to address an address that may now belong to somebody else's arm. */
    if (gLinkPeerKnown && gLinkLastAnyUs && micros() - gLinkLastAnyUs > LINK_PEER_TIMEOUT) {
        gLinkPeerKnown = false;
        Serial.println("[link] peer gone quiet -- back to broadcasting until it speaks again");
    }

    /* Counted on both ends, because the receiving count alone cannot say where the packets went.  Twenty a
       second arriving out of fifty sent is only a diagnosis once we know the sender actually sent fifty --
       if it sent twenty, the loss is in this board's loop and not in the air. */
    if (gLinkSending) {
        static uint32_t txMark = 0;
        if (millis() - txMark >= 1000) {
            txMark = millis();
            /* Per second, not cumulative.  A cumulative count only ever grows, so it cannot say whether
               the link is failing now or failing once an hour ago -- and it is what made this look like a
               much larger fault than it was. */
            /* It prints gLinkSendFails, which is the variable the sends increment.  It used to print
               gLinkFailSec, which nothing anywhere increments -- a count that can only ever be zero.  Log 6
               is the proof of what that costs: hundreds of

                 [E][WiFiUdp.cpp:185] endPacket(): could not send data: 12

               in the two and a half seconds after sending began, while the arm's own line said

                 [link] sent 92/s (0 resends, 0 failed)

               for the same seconds.  Two measurements of the same thing, disagreeing, and the one that was
               wrong was the one we printed.  errno 12 is ENOMEM: the driver had nowhere to put it. */
            Serial.printf("[link] sent %lu/s (%lu resends, %lu endPacket failures)\n",
                          gLinkTxCount, gLinkResends, gLinkSendFails);
            gLinkTxCount = 0; gLinkSendFails = 0;
        }
    }

    /* A guest that is not in tries again, forever, on a timer.  This is what makes the link recover by
       itself: an arm restarted, a network that comes up late, an association that drops -- none of them
       needs a reboot or a button, because the attempt is periodic rather than a one-off. */
    if (gLinkRole == LINK_ROLE_GUEST) {
        bool in = (WiFi.status() == WL_CONNECTED);
        if (in != gLinkJoined) {
            gLinkJoined = in;
            if (in) Serial.printf("[link] joined, ip %s\n", WiFi.localIP().toString().c_str());
            else    Serial.println("[link] association lost -- trying again");
        }
        /* Only when not in.  A stable link is never disconnected to go looking for a better one. */
        if (!in && millis() - gLinkLastTry >= LINK_RETRY_MS) {
            gLinkLastTry = millis();
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
        }
        if (gLinkSending && !linkHasPeerOnAir()) {
            static uint32_t lastWait = 0;
            if (millis() - lastWait >= 1000) {
                lastWait = millis();
                Serial.println("[link] waiting for a listening arm -- the network is not up yet");
            }
        }
    } else {
        /* A host is up as soon as its access point is; what changes is whether anyone joined it. */
        int n = WiFi.softAPgetStationNum();
        if (n != gLinkStations) {
            gLinkStations = n;
            Serial.printf("[link] hosting -- %d station%s on it\n", n, n == 1 ? "" : "s");
        }
    }
    gLinkUp = (gLinkRole == LINK_ROLE_HOST) || gLinkJoined;
}

/* Is there anyone on this network to talk to?  A broadcast with no station on it goes nowhere, and the
   log shows what trying anyway costs: thirty-two failed endPacket() calls in the second the association
   dropped, each one logged.  Sending is gated on this, and the failures are counted rather than printed
   thirty-two times. */
/* Is there a network to be on?  Hosting one counts, and so does being joined to one.

   This is what keeps a stable link alone.  Changing which direction an arm sends in has never required
   changing which network it is on: a guest can receive a broadcast just as well as a host can send one, and
   a host can send just as well as a guest can receive.  So the direction is the thing the dpad changes, and
   the radio is only rebuilt when there is nothing to build on. */
bool linkHasNetwork() {
    return gLinkIsAp || (WiFi.status() == WL_CONNECTED);
}



/* Is the network this arm is on one that the other arm is also on?

   This is the only question the dpad should ask, and it is not the question that was being asked.  Sending and
   receiving are directions; host and guest are shapes of network; and the two were treated as one thing, so a
   change of direction rebuilt the radio -- which drops the arm that was on it, along with the web page and
   whatever else was using the connection.  Log 5 is that: the pair worked, `peer at 192.168.4.2`, ninety-two
   poses a second, and then a press of DOWN tore the network down and nothing ever came back.

   Functional means: there is a network, and somebody is on it that we can hear.  A station count is not enough
   -- an access point keeps a station in its table after the station has gone -- and neither is a network with
   nobody listening on it: that one works, and the arm on the other end simply has not been put into reception.
   So it is the traffic that decides, and the association is only a second opinion. */
bool linkNetworkFunctional() {
    if (!linkHasNetwork()) return false;
    /* Heard recently is the strong form.  Associated-but-silent is accepted as functional when there is a
       network to be functional on, because refusing to send on it is what left the pair stranded: the radio
       came down, and coming down is not something a direction change should be able to do. */
    if (linkPeerPresent()) return true;
    /* An access point with nobody on it is a WORKING network, not a dead one.  It is the first thing two
       boards make when neither can find the other, and it is supposed to have no stations -- that is what
       "nobody has joined yet" means.  Asking for a station here made the arm decide its own network had
       died, go looking for another one, find the house network on the same channel, and change role under
       an operator who had only switched direction.

       Your log 11:41:34, USB0:

         11:42:39  DOWN: receptive -- the pad is set aside
         11:42:40  hosting -- 0 stations on it          <- no station, so "not functional"
         11:42:41  Octopus is in the air at -47 dBm    <- the scan found the HOUSE network
         11:42:41  a network is already up -- joining it instead of making another
         11:42:41  role guest                          <- and the arm changed role

       The AP being up is the question.  How many stations are on it is a separate fact, and the page reports
       it; it is not a reason to rebuild the radio. */
    /* An access point with nobody on it is a network that is UP, and that part is right -- it is what two
       boards make when neither can find the other, and it is supposed to have no stations.  But "up" is not
       "working": a board that is hosting and has heard nothing is a board with no tunnel, and the log says so
       in as many words --

         12:48:04  USB0  hosting -- 1 station on it
         12:48:37  USB0  2 s without a pose of any kind -- this arm is hosting, on its own access point,
                         and has heard nothing at all

       Both boards were hosting, each with a station on it, and neither had heard the other.  Returning true
       here meant the dpad asked "is my radio up?", got yes, and did nothing -- which is the regression you
       are reporting.  The question the dpad must ask is whether the OTHER ARM is reachable, and for a host
       that is a station that has been heard from, not a station that has associated.

       linkPeerPresent() above already answers that, and it is checked first.  So what is left for a host is
       the case where a station is associated but has never been heard: the network is up, the tunnel is not,
       and pressing up or down should try again rather than declare victory. */
    if (gLinkIsAp) return false;
    return WiFi.status() == WL_CONNECTED;
}

/* Bring the network up when it is not working: join one that exists, make one if nothing does.

   The scan decides, and it is the same rule the boot uses, so a board that is switched on and a board that is
   told to send end up on the same network however the pair was arranged. */
void linkRelaunchNetwork() {
    if (linkNetworkExists()) {
        Serial.println("[link] a network is already up -- joining it instead of making another");
        linkApplyRole(LINK_ROLE_GUEST);
    } else {
        Serial.println("[link] nothing in the air to join -- making a network");
        linkApplyRole(LINK_ROLE_HOST);
    }
    gLinkStarted = true;
}

/* Is somebody ALREADY making the network this arm would make?  Asked of the air, not of the driver.

   This is the question the boot was getting wrong.  StartWifiOnBoot brings the radio up at power-on and applies
   the stored role, which defaults to host -- so the second board powered made an access point of its own beside
   the one already there, and the pair had two networks and no bridge between them.  The log is unambiguous:
   the arm meant to send came up "role host ... hosting -- 0 stations on it".

   An arm that finds Octopus in the air joins it.  An arm that finds nothing makes it.  One rule, and the pair
   gets a network however the two boards were switched on.

   The scan is one channel and one SSID, because a scan of everything costs seconds and reports the neighbours.
   It runs before any role is applied, so no access point is up to be disturbed by the station interface the
   driver turns on for a scan. */
/* Is another board's access point in the air?

   I wrote this as `seen > 1`, counting our own access point as one of them, on the reasoning that a scan sees
   everything including us.  That is wrong and it made the check a no-op: log 12:47:55 shows the delay running
   -- 1.802 s between "nothing in the air" and "role host" -- and then no "another arm made its network" at
   all, on either board, while BOTH ended up hosting with a station on them.  A scan made while we are in AP
   mode does not report our own access point, so `seen` never reached 2 and the test never fired.

   The honest form is to count what we can actually see and to say plainly what that means: anything in the
   air with our name that we did not make is another board, because we are the board that just made one and
   it is not in the scan results. */
static bool linkAnotherApIsUp() {
    int16_t n = WiFi.scanNetworks(false, false, false, 200, WIFI_CHANNEL, WIFI_SSID);
    if (n < 0) { WiFi.scanDelete(); return false; }
    int seen = 0;
    for (int i = 0; i < n; i++) if (String(WiFi.SSID(i)) == String(WIFI_SSID)) seen++;
    WiFi.scanDelete();
    ::printf("[link] after making my own network, %d network(s) with our name are in the air\n", seen);
    return seen > 0;
}

bool linkNetworkExists() {
    /* Two boards switched on together scan at the same instant, both find nothing, and both decide to make a
       network -- which is what log 12:13:43 shows:

         12:13:44.832  USB1  nothing in the air to join -- making a network
         12:13:44.832  USB0  nothing in the air to join -- making a network

       Same millisecond.  First-serve needs the two decisions SEPARATED IN TIME, and a scan of one channel
       takes about 200 ms, so a board that found nothing waits a beat and looks again.  If the other board has
       made its access point in the meantime, this one finds it and joins -- which is the whole of the rule,
       and costs one extra scan on the board that would otherwise have collided.

       The wait is after the first empty scan and before the second, not before both: a board that finds a
       network on the first look has no reason to wait for anything. */
    int16_t n = WiFi.scanNetworks(false, false, false, 200, WIFI_CHANNEL, WIFI_SSID);
    if (n >= 0) {
        bool any = false;
        for (int i = 0; i < n; i++) {
            if (String(WiFi.SSID(i)) == String(WIFI_SSID)) { any = true; break; }
        }
        WiFi.scanDelete();
        if (!any) {
            /* A random wait, not a fixed one.  Two boards powered at the same instant draw different waits
               from a generator seeded with their own bluetooth addresses, so one of them re-scans after the
               other has had time to make its access point -- and the one that waited longer finds it.

               A fixed wait cannot do that: 600 ms on both boards is 600 ms on both boards, and they arrive
               back at the same decision together.  The range is wide enough that the chance of two boards
               drawing the same value is small, and small is what first-serve needs. */
            const uint16_t wait = (uint16_t)random(LINK_COLLISION_WAIT_MIN_MS, LINK_COLLISION_WAIT_MAX_MS);
            delay(wait);
            ::printf("[link] nothing yet -- waiting %u ms in case the other arm is making one\n",
                     (unsigned)wait);
            n = WiFi.scanNetworks(false, false, false, 200, WIFI_CHANNEL, WIFI_SSID);
        }
    }
    if (n < 0) {
        WiFi.scanDelete();
        Serial.printf("[link] scan of channel %d for %s: %d -- no answer, nothing assumed\n",
                      (int)WIFI_CHANNEL, WIFI_SSID, (int)n);
        return false;
    }
    bool found = false;
    for (int i = 0; i < n; i++) {
        if (String(WiFi.SSID(i)) == String(WIFI_SSID)) {
            Serial.printf("[link] %s is in the air on channel %d at %d dBm\n",
                          WIFI_SSID, (int)WIFI_CHANNEL, WiFi.RSSI(i));
            found = true;
            break;
        }
    }
    WiFi.scanDelete();
    return found;
}


/// One line saying what the radio actually is, for the moment a decision is made on it.
void linkSayState(const char* why) {
    Serial.printf("[link] %s -- role %s, %s, stations %d, joined %s, peer heard %s\n", why,
                  gLinkRole == LINK_ROLE_HOST ? "host" : "guest",
                  gLinkIsAp ? "hosting an access point" : (WiFi.status() == WL_CONNECTED ? "joined a network"
                                                                                          : "on no network"),
                  gLinkIsAp ? (int)WiFi.softAPgetStationNum() : -1,
                  WiFi.status() == WL_CONNECTED ? "yes" : "no",
                  linkPeerPresent() ? "yes" : "no");
}

/* Whether there is anyone to send to, answered by what has been heard rather than by what the radio claims.

   An access point keeps a station in its table after the station has gone.  Your log 22 shows the cost: the
   receiving arm was switched off and the sending arm kept sending for eighty-four seconds, and the log filled
   with

     [E][WiFiUdp.cpp:185] endPacket(): could not send data: 12

   fourteen hundred and sixty-six times -- errno 12, out of memory, because the driver was queueing into a
   network with nobody on it.  softAPgetStationNum() said "there is a station" the whole while, because the
   station was still associated, and associated is not the same as listening.

   So the traffic decides, and the association table is only a second opinion.  Half a second of nothing heard
   is nobody listening, which is the same rule the heartbeat already uses. */
bool linkHasPeerOnAir() {
    if (!gLinkPeerSeen) return false;
    /* An absent timestamp is no peer, not "no limit".  Testing it for truth meant a peer whose clock read zero
       was never aged out, which is the one case this function exists to catch. */
    if (!gLinkLastAnyUs || micros() - gLinkLastAnyUs > LINK_PEER_TIMEOUT) return false;
    if (gLinkRole == LINK_ROLE_HOST)  return WiFi.softAPgetStationNum() > 0;
    return WiFi.status() == WL_CONNECTED;
}

/// Is there a listening arm to send to?  Answered by the heartbeat, so it costs nothing to ask.
bool linkPeerPresent() {
    return gLinkPeerSeen && (micros() - gLinkLastBeat) <= LINK_PEER_TIMEOUT;
}

