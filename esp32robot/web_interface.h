/* ─────────────────────────────────────────────────────────────────────────────
   web_interface.h -- a small HTTP interface, read-only, on the arm's own network.

   Join the network the arm made, point a browser at its address, and ask:

       /              what this is, and where to go next
       /status        everything the arm knows about itself, in one reply
       /listDevices   the stations on this arm's access point

   Nothing here changes anything.  It is a window, not a handle: an interface that could move the arm from a
   browser would be an interface anybody on the network could move the arm from, and the arm has no way of
   knowing who is asking.

   Two things a reader of /status should know before believing it, because both are limits of the libraries
   rather than of this file:

   *   The Bluetooth addresses of PAIRED controllers are not available.  Bluepad32 exposes nine methods and
       none of them lists paired controllers -- this was checked in the compiled library, not read from a
       header comment.  So /status reports the arm's own Bluetooth address, how many controllers are in hand
       right now, and whether new ones are welcome.  It cannot report which remote is paired.

   *   The IP addresses of stations on the access point are not available either.  esp_wifi_ap_get_sta_list
       reports association -- a MAC and a signal -- and nothing about addressing.  So /listDevices gives the
       MAC and the signal for every station, and an address only for the ones this arm has actually heard
       from.  "Associated" is not "addressed", and the difference is the same one that broke the send gate
       earlier in this project.

   Included in the middle of the sketch, like link_transport.h, because it reads what the sketch knows.
   ───────────────────────────────────────────────────────────────────────────── */
#pragma once

#include <WebServer.h>
#include <esp_wifi.h>
/* Three functions from inside Bluepad32, and they are the only way to answer what /status is asked.  None
   of them is in the Arduino API, which exposes nine methods and no list of controllers:
     uni_bt_enable_new_connections_is_enabled  -- whether a stranger may connect at all
     uni_hid_device_get_instance_for_idx       -- walk the devices the stack knows, by index
     uni_bt_conn_get_address / _get_state      -- the address of one of them, and where it is in the handshake
   The device table was the answer to a question I first answered wrongly.  The allowlist looked like the
   paired set and is not: it is a fixed table of slots, and on a real arm it returned four addresses of
   00:00:00:00:00:00 while a remote was in the operator's hand -- empty slots, not devices. */
#include <bt/uni_bt.h>
#include <bt/uni_bt_allowlist.h>
#include <bt/uni_bt_conn.h>
#include <uni_hid_device.h>

static WebServer  gWeb(80);
static bool       gWebStarted = false;
static uint32_t   gWebHits    = 0;      /* requests served, so the log can say the window is being used */

/* The addresses this arm has actually heard from.  A station on the access point is reported by the radio as
   a MAC and a signal and nothing else -- esp_wifi_ap_get_sta_list has no address in it, and an IPv4 address
   does not contain a MAC to compare against, so a MAC-to-address match cannot be built.  What CAN be said is
   which addresses have spoken: the arm we teleoperate with, and every browser that asked. */
/* The tolerance a wifi move is judged on.  Its own number, not the sequence's: a sequence walks to poses that
   were recorded by a hand on this arm, and a request from a client is a specification -- the same stopping
   distance should not mean different things in the two.  It is up here rather than beside the goto because the
   page quotes it, and a constant the page needs has to be declared before the page. */

static const int WEB_SEEN_CAP = 4;
static const int WEB_NAME_CAP = 24;  /* a Bluetooth name is 240 bytes of buffer and a page is not the place */
static IPAddress  gWebSeen[WEB_SEEN_CAP];
static int        gWebSeenN = 0;

static void webSeenAdd(const IPAddress& ip) {
    for (int i = 0; i < gWebSeenN; i++) if (gWebSeen[i] == ip) return;   /* already known */
    if (gWebSeenN < WEB_SEEN_CAP) { gWebSeen[gWebSeenN++] = ip; return; }
    for (int i = 1; i < WEB_SEEN_CAP; i++) gWebSeen[i - 1] = gWebSeen[i];   /* oldest goes */
    gWebSeen[WEB_SEEN_CAP - 1] = ip;
}

/* ── small helpers, so the handlers below are about content and not about formatting ── */

static void webMac(char* out, const uint8_t* m) {
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

static void webBool(char* out, bool b) { snprintf(out, 6, b ? "true" : "false"); }

/// A Bluetooth name is bytes we did not choose.  Append it with the quotes and the control characters
/// escaped, and cut it short: a browser page is not the place for 240 bytes of a device's marketing name.
static void webEscape(String& s, const char* name, int cap) {
    for (int i = 0; name != nullptr && name[i] != '\0' && i < cap; i++) {
        unsigned char c = (unsigned char)name[i];
        if (c == '"' || c == '\\') { s += "\\"; s += (char)c; }
        else if (c < 0x20)         { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); s += b; }
        else                       { s += (char)c; }
    }
}

/// How many of the pad slots hold a controller.  The sketch keeps them in an array of three, so the count is
/// a count of the slots that are not empty -- which is "in hand", not "paired".
static int webPadsInHand() {
    int n = 0;
    for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) if (gPads[i] != nullptr) n++;
    return n;
}

/// May a controller that has never been seen connect?  Asked of the stack, which knows, rather than of a
/// flag this sketch keeps and could get out of step with it.
static bool btAcceptsNew() { return uni_bt_enable_new_connections_is_enabled(); }

/// The arm's own Bluetooth address, or a dash if the stack has not reported one.
static void webMyBtMac(char* out) {
    const uint8_t* m = BP32.localBdAddress();
    if (!m) { snprintf(out, 18, "unknown"); return; }
    webMac(out, m);
}

/* ── GET / ── */

/* ── GET /status ── */
/* ── the remotes this arm knows, kept by us ────────────────────────────────────────────────────────────
   Bluepad32 does keep the keys of every remote it has paired, and does not let us read them: the functions
   that would show them -- uni_bt_list_keys_safe, uni_bt_bredr_list_bonded_keys -- return void and print, and
   the allowlist is a fixed table of empty slots.  So the address list on this page is ours: an address is
   remembered the first time a device is seen connected, and saved in flash so it outlives the power.

   That makes the list "the remotes that have driven this arm", which is a different claim from "the remotes
   the bluetooth stack will pair with" -- and for the purpose it is for, deciding whose remotes are ours, it
   is the better claim, because it is built from devices that actually operated it. */
/* How often the table is walked.  A pairing takes seconds, so a second would have been plenty for collecting
   addresses -- but while the door is locked this is also the sweep that turns a stranger away, and a second of
   a stranger holding the arm is a second of the arm moving.  A tenth of a second matches the control tick. */
static const uint32_t REMOTE_SCAN_US = 100000;
static uint8_t  gRemotes[REMOTE_CAP][6];
static int      gRemoteN      = 0;
static bool     gRemotesRead  = false;
static uint32_t gRemoteScanUs = 0;
static Preferences gRemotePrefs;

/// Read one "AA:BB:CC:DD:EE:FF" out of the stored text into a slot.  Six pairs, five colons, and not all
/// zeroes -- anything else is not an address, and a slot that is not one is skipped rather than kept.
static bool remotesTake(const char* text, uint8_t out[6]) {
    if (strlen(text) != 17) return false;
    bool zero = true;
    for (int b = 0; b < 6; b++) {
        char two[3] = { text[b * 3], text[b * 3 + 1], 0 };
        uint8_t byte = (uint8_t)strtoul(two, nullptr, 16);
        out[b] = byte;
        if (byte != 0) zero = false;
    }
    return !zero;
}

static void remotesSave();          /* defined below: loading may rewrite the list in the new shape */
static void remotesLoad() {
    if (gRemotesRead) return;
    gRemotesRead = true;
    /* One key holding the whole list, and asked whether it exists before asking what it holds.  Eight keys
       a0..a7 meant eight lookups of which most were not there, and nvs_get_str logs an ERROR line for every
       key it cannot find -- so a board with two remotes printed six errors on every boot about addresses
       that were never stored.  isKey does not log, so the question is asked without the noise. */
    gRemotePrefs.begin("remotes", true);
    String v;
    if (gRemotePrefs.isKey("list")) v = gRemotePrefs.getString("list", "");
    gRemotePrefs.end();

    /* Builds that wrote one key per remote are still out there, and this arm's list is the thing that decides
       who may drive it -- losing it would mean re-adopting every remote by hand.  So the old shape is read
       once and rewritten in the new one, with isKey guarding each lookup for the same reason. */
    if (v.length() == 0) {
        gRemotePrefs.begin("remotes", true);
        int n = 0;
        for (int i = 0; i < REMOTE_CAP; i++) {
            String k = "a" + String(i);
            if (!gRemotePrefs.isKey(k.c_str())) continue;
            uint8_t slot[6];
            if (remotesTake(gRemotePrefs.getString(k.c_str(), "").c_str(), slot)) {
                for (int b = 0; b < 6; b++) gRemotes[n][b] = slot[b];
                n++;
            }
        }
        gRemotePrefs.end();
        if (n > 0) {
            gRemoteN = n;
            remotesSave();                 /* written once in the new shape and never again */
            ::printf("[remotes] %d migrated from one key per remote\n", gRemoteN);
            return;
        }
    }

    /* Otherwise the list is the text between commas: 17 characters each, 18 with its separator. */
    int n = 0;
    const char* p = v.c_str();
    while (*p != '\0' && n < REMOTE_CAP) {
        const char* comma = strchr(p, ',');
        int len = comma ? (int)(comma - p) : (int)strlen(p);
        char one[18];
        if (len > 17) len = 17;
        memcpy(one, p, len);
        one[len] = '\0';
        if (remotesTake(one, gRemotes[n])) n++;
        if (!comma) break;
        p = comma + 1;
    }
    gRemoteN = n;
    ::printf("[remotes] %d allowed in flash\n", gRemoteN);
}

/// Write the whole list.  One key, so a power cut during the write cannot leave half a list behind: either
/// the old list is whole or the new one is.
static void remotesSave() {
    char buf[REMOTE_CAP * 18 + 1];
    int n = 0;
    for (int i = 0; i < gRemoteN; i++) {
        char m[18];
        webMac(m, gRemotes[i]);
        if (i) buf[n++] = ',';
        for (int k = 0; m[k]; k++) buf[n++] = m[k];
    }
    buf[n] = '\0';
    gRemotePrefs.begin("remotes", false);
    gRemotePrefs.putString("list", buf);
    gRemotePrefs.end();
}

/// Remember one address.  Returns true when it is new, so the caller can say so once rather than forever.
static bool remotesAdd(const uint8_t a[6]) {
    remotesLoad();
    for (int i = 0; i < gRemoteN; i++) {
        bool same = true;
        for (int k = 0; k < 6; k++) if (gRemotes[i][k] != a[k]) { same = false; break; }
        if (same) return false;
    }
    if (gRemoteN >= REMOTE_CAP) return false;      /* a full list is a list to prune, not to overwrite */
    for (int k = 0; k < 6; k++) gRemotes[gRemoteN][k] = a[k];
    gRemoteN++;
    remotesSave();
    char m[18]; webMac(m, a);
    ::printf("[remotes] remote %s allowed (%d of %d)\n", m, gRemoteN, REMOTE_CAP);
    return true;
}

int btRemoteCount() { return gRemoteN; }

/// Push this arm's record of who may drive it onto the stack's list.
///
/// There are two lists and they are not the same list.  gRemotes[] in the "remotes" namespace is this arm's
/// record -- what the page shows, what survives a power cut, what the operator pressed Allow to add.  The
/// stack has its own, and uni_bt_allowlist_is_allowed_addr() consults THE STACK's, not ours.  Nothing pushed
/// ours onto theirs: add_addr() was called from exactly one place, the Allow button.
///
/// So on a board where Allow had never been pressed, the stack's list was empty while the page said ENFORCED
/// and the arm admitted nobody -- including the pad paired to it.  And on a board where pads had paired
/// themselves, the stack's list held addresses our record did not, which is how a pad could be admitted while
/// the page said it was not on the list.  Two lists, one gate, and no reconciliation between them.
///
/// This does not call uni_bt_allowlist_init().  That one CLEARS the stored addresses; add_addr() appends.
void btRemotesPushToStack() {
    remotesLoad();
    const int have = gRemoteN;
    int added = 0, already = 0;
    for (int i = 0; i < have; i++) {
        /* bd_addr_t IS uint8_t[6] -- the layout get_all() hands back and the layout gRemotes[] holds.  No
           conversion; there was an addr_str_to_bytes() call here and that function is not in this SDK. */
        const bd_addr_t* list = nullptr;
        int total = 0;
        uni_bt_allowlist_get_all(&list, &total);
        bool found = false;
        for (int k = 0; k < total && !found; k++) {
            bool same = true;
            for (int b = 0; b < 6; b++) if (list[k][b] != gRemotes[i][b]) { same = false; break; }
            found = same;
        }
        if (found) { already++; continue; }
        bd_addr_t a;
        for (int b = 0; b < 6; b++) a[b] = gRemotes[i][b];
        if (uni_bt_allowlist_add_addr(a)) added++;
    }
    char m[18];
    if (added || already) {
        ::printf("[bt] the stack held %d of our %d recorded address(es); %d added, %s\n",
                 already, have, added, added ? "the gate now covers the whole record" : "nothing to add");
    } else {
        ::printf("[bt] WARNING: %d address(es) recorded and NONE reached the stack -- "
                 "the gate will admit nobody\n", have);
    }
    (void)m;
}

/// Walk the stack's device table and remember every device that is connected now.  Rate limited, and cheap:
/// it reads three fields of a struct and touches flash only when a new address turns up.
/* Bluepad32 does not remember the door: there is no stored key for it anywhere in the library, so a power
   cycle puts the arm back to welcoming strangers -- which for a security setting is the wrong way to fail.
   The wish is therefore kept in our own flash and put back on the stack at power-on. */
/* gEnableNewBluetoothConnections lives in bt_gates.h, because setup() has to read it before this file is included. */
static bool     gBtGatesRestored = false;


/// Which saved slot holds this address, or -1 if none does.  One answer rather than two: "do we know this
/// address" and "which id is it" are the same question, and two loops that agree by luck is how a page comes
/// to say id 2 for the remote that is really id 3.
static int remotesIndexOf(const uint8_t a[6]) {
    for (int i = 0; i < gRemoteN; i++) {
        bool same = true;
        for (int k = 0; k < 6; k++) if (gRemotes[i][k] != a[k]) { same = false; break; }
        if (same) return i;
    }
    return -1;
}

static const int WEB_DROP_CAP = 5;   /* how many strangers to turn away before the mechanism is admitted to failing */
static int  gWebDropped = 0;         /* addresses refused while the door was locked */
static bool gWebRefused   = false;   /* so the reason is said once and not ten times a second */         /* intruders turned away while the door was locked */

static void remotesScan() {
    uint32_t now = micros();
    if (now - gRemoteScanUs < REMOTE_SCAN_US) return;
    gRemoteScanUs = now;
    remotesLoad();
    /* The list is no longer filled by watching what connects.  It is chosen: a remote is allowed by a button
       pressed by someone who can see it.  Two lists that grew on their own and one that grew because somebody
       asked were the same list wearing two names, and the arm's rule was whichever one was read.

       So all this does is notice.  A remote that is connected and not allowed is announced once, because that
       is the state an operator needs to see -- and the stack refuses it at the gate when the door is closed,
       which is the part that actually stops it. */
    for (int i = 0; i < WEB_BT_MAX; i++) {
        uni_hid_device_t* d = uni_hid_device_get_instance_for_idx(i);
        if (d == nullptr) break;
        bd_addr_t addr;
        uni_bt_conn_get_address(&d->conn, addr);
        if ((int)uni_bt_conn_get_state(&d->conn) < (int)UNI_BT_CONN_STATE_L2CAP_CONTROL_CONNECTED) continue;
        bool zero = true;
        for (int k = 0; k < 6; k++) if (addr[k] != 0) { zero = false; break; }
        if (zero) continue;
        if (remotesIndexOf(addr) < 0 && !gEnableNewBluetoothConnections) {
            char m[18]; webMac(m, addr);
            ::printf("[web] %s is connected but not allowed -- press Allow on the page, or open and close the "
                     "door to admit it\n", m);
        }
    }
}

/* Which remote is in hand, and which ones are let in.

   Both of these are facts the log has never had.  A pad that joins is announced by the sketch as a count --
   "1 pad(s) connected" -- and nothing says WHO, so when it does not come back there is no address to compare
   with the list in flash.  And the scan below only ever sees a pad that IS connected: a pad the gate refuses
   never appears in the device table at all, so the one case an operator is trying to understand is the one
   case that prints nothing.

   So, from the control loop and not from the Bluetooth task:

     when a pad arrives, its address and whether it is allowed;
     when no pad is here and new connections are disabled, the addresses that are -- once a minute. */
static uint32_t gPadAddrSaidAt = 0;
static int      gPadAddrSeen   = -1;      /* how many pads were seen the last time this looked */

/* The addresses that were in hand on the previous pass, so that an address is announced once and not on every
   pass.  Comparing a count is not enough and was not: the first version asked whether the count had changed
   before it had counted anything, so the answer was always yes while a pad was connected, and the line came out
   a hundred times a second.  An address that leaves and comes back is announced again, which is what an
   operator wants to see. */
static uint8_t gPadAddrLast[WEB_BT_MAX][6];
static int     gPadAddrLastN = 0;

static bool padAddrKnown(const uint8_t a[6]) {
    for (int i = 0; i < gPadAddrLastN; i++) {
        bool same = true;
        for (int k = 0; k < 6; k++) if (gPadAddrLast[i][k] != a[k]) { same = false; break; }
        if (same) return true;
    }
    return false;
}

static void padWhoIsHere() {
    /* Gather first.  Nothing is said until the list is complete, because "has this one been announced" cannot
       be answered from a list that is still being built. */
    uint8_t here[WEB_BT_MAX][6];
    int     hereN = 0;
    for (int i = 0; i < WEB_BT_MAX && hereN < WEB_BT_MAX; i++) {
        uni_hid_device_t* d = uni_hid_device_get_instance_for_idx(i);
        if (d == nullptr) break;
        if ((int)uni_bt_conn_get_state(&d->conn) < (int)UNI_BT_CONN_STATE_L2CAP_CONTROL_CONNECTED) continue;
        bd_addr_t addr;
        uni_bt_conn_get_address(&d->conn, addr);
        bool zero = true;
        for (int k = 0; k < 6; k++) if (addr[k] != 0) { zero = false; break; }
        if (zero) continue;
        memcpy(here[hereN], addr, 6);
        hereN++;
    }

    /* Then say the ones that are new. */
    for (int i = 0; i < hereN; i++) {
        if (padAddrKnown(here[i])) continue;
        char m[18];
        webMac(m, here[i]);
        ::printf("[pad] in hand: %s -- %s\n", m,
                 remotesIndexOf(here[i]) >= 0 ? "on the allowed list"
                 : (!gEnableNewBluetoothConnections ? "NOT on the allowed list, and new bluetooth connections are DISABLED -- it will not be admitted "
                                 "again when it drops"
                                : "not on the allowed list, which is harmless while the door is open"));
    }

    for (int i = 0; i < hereN; i++) memcpy(gPadAddrLast[i], here[i], 6);
    gPadAddrLastN = hereN;
    gPadAddrSeen  = hereN;

    /* And the list of the allowed, when there is nothing in hand to compare it with.  Once a minute, because an
       operator gets one look at it and not a hundred. */
    if (hereN == 0 && !gEnableNewBluetoothConnections && millis() - gPadAddrSaidAt >= 60000) {
        gPadAddrSaidAt = millis();
        ::printf("[pad] nothing in hand and new bluetooth connections are disabled -- these %d are let in:\n", gRemoteN);
        for (int i = 0; i < gRemoteN; i++) {
            char m[18];
            webMac(m, gRemotes[i]);
            ::printf("[pad]   %s\n", m);
        }
        ::printf("[pad]   a remote that is not here will be refused.  Press Unlock on the page to admit "
                 "whatever is switched on next.\n");
    }
}

static void webStatus() {
    char mac[18];
    webMyBtMac(mac);

    /* The position, in both units the arm thinks in.  Servo counts are what the hardware takes; radians are
       what the kinematics uses, and a reader who is debugging a move wants both. */
    readAllPositions();

    String s;
    s += "{\n";

    /* where the arm is */
    s += "  \"position\": {\n";
    s += "    \"servos\": [";
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (i) s += ", ";
        s += String(rawPos[i]);
    }
    s += "],\n";
    s += "    \"radians\": [";
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (i) s += ", ";
        s += String(servoToRad(rawPos[i]), 4);
    }
    s += "],\n";
    s += "    \"commanded\": [";
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (i) s += ", ";
        s += String(gCmdPose[i], 4);
    }
    s += "]\n";
    s += "  },\n";

    /* what the arm is being asked to do */
    const char* modeName = (drivingMode == DRIVING_MODE_012345)        ? "direct-012345"
                         : (drivingMode == DRIVING_MODE_IK_XYZ34)      ? "ik-xyz34"
                                                                       : "ik-thetarz34";
    s += "  \"control\": {\n";
    s += "    \"mode\": \"";      s += modeName; s += "\",\n";
    /* Every mode's factor, not just this one -- a page that shows only the current mode's speed cannot tell
       an operator that the other two are somewhere else. */
    s += "    \"speed_factor\": "; s += String(speedFactor(drivingMode)) + ",\n";
    s += "    \"speed_factors_by_mode\": [";
    for (int i = 0; i < DRIVING_MODE_COUNT; i++) {
        if (i) s += ", ";
        s += String(speedFactor(i));
    }
    s += "],\n";
    s += "    \"torque\": ";     { char b[6]; webBool(b, torqueOn); s += b; } s += ",\n";
    s += "    \"homing\": ";     { char b[6]; webBool(b, homing);   s += b; } s += ",\n";
    s += "    \"tick_hz\": ";    s += String(1000000UL / TICK_US) + ",\n";
    s += "    \"sequence_length\": "; s += String(gSeqLen) + ",\n";
    s += "    \"sequence_playing\": "; { char b[6]; webBool(b, gSeqPlaying); s += b; } s += ",\n";
    s += "    \"trajectory_length\": "; s += String(gTrajLen) + ",\n";
    s += "    \"trajectory_state\": ";  s += String(gTrajState) + ",\n";
    s += "    \"looping\": ";    { char b[6]; webBool(b, gTrajLoop); s += b; } s += "\n";
    s += "  },\n";

    /* bluetooth: what can honestly be said about it */
    s += "  \"bluetooth\": {\n";
    s += "    \"esp32_address\": \""; s += mac; s += "\",\n";
    s += "    \"controllers_in_hand\": "; s += String(webPadsInHand()) + ",\n";
    s += "    \"controller_capacity\": "; s += String(BP32_MAX_GAMECONTROLLERS) + ",\n";
    s += "    \"controller_stack\": "; s += String((int)esp_bt_controller_get_status()) + ",\n";
    /* Active, and the power save that travels with it.  The specification asks for a way to see whether
       Bluetooth is active, and a raw controller status is a number that means something only to whoever wrote
       the header -- so the flag the policy acts on is printed beside it, with the radio state that goes with
       it, because the whole point of turning the controller away is the tunnel that replacing it buys. */
    s += "    \"active\": ";           { char b[6]; webBool(b, gBtAwake);                  s += b; } s += ",\n";
    s += "    \"wifi_power_save\": ";  { char b[6]; webBool(b, WiFi.getSleep() != WIFI_PS_NONE); s += b; } s += ",\n";
    /* Asked of the stack rather than of a flag of ours: whether a stranger may connect is something the
       stack knows and we only ever guessed at. */
    const bd_addr_t* gate = nullptr;
    int gateN = 0;
    uni_bt_allowlist_get_all(&gate, &gateN);
    /* Two booleans, and they are the two the user controls -- named as bluepad32 names them.  What the
       stack says right now is reported in the log, not as extra fields here: a third field for the same
       question is how "wanted" and "enforced" drifted into three names for two things, and a page that
       carries both cannot tell the operator which one to act on. */
    s += "    \"enableNewBluetoothConnections\": "; { char b[6]; webBool(b, gEnableNewBluetoothConnections); s += b; } s += ",\n";
    s += "    \"useAllowLists\": ";              { char b[6]; webBool(b, gBtAllowlistEnabled);            s += b; } s += ",\n";
    s += "    \"allowlist_count\": ";       s += String(gateN) + ",\n";
    s += "    \"allowlist\": [";
    for (int i = 0; i < gateN; i++) {
        bool empty = true;
        for (int k = 0; k < 6; k++) if (gate[i][k] != 0) { empty = false; break; }
        if (empty) continue;                 /* a slot of zeroes is not an address */
        if (i) s += ", ";
        char m[18]; webMac(m, gate[i]);
        s += "\"" + String(m) + "\"";
    }
    s += "],\n";

    /* The remotes, walked out of the stack's own table rather than remembered in ours.  A device that has
       only ever been discovered sits in the same table as one that is playing right now, so the state is
       reported with the address: a list of addresses with no state is a list you cannot act on. */
    s += "    \"controllers\": [\n";
    int listed = 0;
    for (int i = 0; i < WEB_BT_MAX; i++) {
        uni_hid_device_t* d = uni_hid_device_get_instance_for_idx(i);
        if (d == nullptr) break;
        bd_addr_t addr;
        uni_bt_conn_get_address(&d->conn, addr);
        /* Six zeroes is not an address, it is an empty slot -- which is exactly what the allowlist reported
           on the real arm while a remote was in hand.  A slot with nothing in it is not a controller. */
        bool empty = true;
        for (int k = 0; k < 6; k++) if (addr[k] != 0) { empty = false; break; }
        if (empty) continue;
        int state = (int)uni_bt_conn_get_state(&d->conn);
        bool connected = (state >= (int)UNI_BT_CONN_STATE_L2CAP_CONTROL_CONNECTED);
        if (listed) s += ",\n";
        s += "      {\"address\": \""; { char m[18]; webMac(m, addr); s += m; }
        s += "\",\"state\": " + String(state);
        s += ",\"connected\": "; { char b[6]; webBool(b, connected); s += b; }
        s += ",\"name\": \""; webEscape(s, d->name, WEB_NAME_CAP); s += "\"}";
        listed++;
    }
    s += "\n    ],\n";
    s += "    \"controllers_listed\": " + String(listed) + ",\n";

    /* The only list of who may drive the arm: what is written in flash, what fills the gate, and what the page
       calls Allowed.  It was called saved once and allowed another, and being two names for one list is how
       the page came to look as though there were two rules. */
    remotesLoad();
    s += "    \"allowed\": [\n";
    for (int i = 0; i < gRemoteN; i++) {
        /* Is it among the devices connected right now?  The two lists are kept separately, so this is a
           search across them rather than a field of one. */
        bool now = false;
        for (int j = 0; j < WEB_BT_MAX; j++) {
            uni_hid_device_t* d = uni_hid_device_get_instance_for_idx(j);
            if (d == nullptr) break;
            if ((int)uni_bt_conn_get_state(&d->conn) < (int)UNI_BT_CONN_STATE_L2CAP_CONTROL_CONNECTED) continue;
            bd_addr_t a;
            uni_bt_conn_get_address(&d->conn, a);
            bool same = true;
            for (int k = 0; k < 6; k++) if (a[k] != gRemotes[i][k]) { same = false; break; }
            if (same) { now = true; break; }
        }
        if (i) s += ",\n";
        char m[18]; webMac(m, gRemotes[i]);
        /* The id is here because revoking is done by it: a list an operator cannot point at is a list they
           can only read. */
        s += "      {\"id\": " + String(i) + ", \"address\": \"" + String(m) + "\"";
        s += ",\"connected_now\": "; { char b[6]; webBool(b, now); s += b; }
        s += "}";
    }
    s += "\n    ],\n";
    s += "    \"allowed_count\": " + String(gRemoteN) + ",\n";
    s += "    \"note\": \"controllers is every device the stack has a table entry for -- discovered or "
             "connected -- so state and connected are what tell you which are in use\"\n";
    s += "  },\n";

    /* wifi and the link between two arms */
    s += "  \"wifi\": {\n";
    s += "    \"up\": ";         { char b[6]; webBool(b, gLinkUp); s += b; } s += ",\n";
    s += "    \"role\": \"";     s += (gLinkRole == LINK_ROLE_HOST ? "host" : "guest"); s += "\",\n";
    s += "    \"wifi_at_power_on\": "; { char b[6]; webBool(b, StartWifiOnBoot); s += b; } s += ",\n";
    /* No closing quote inside the strings: the concatenation already adds one, and a quote in both places
       makes "starts by itself at power-on"" -- which is what broke the status JSON. */
    s += "    \"what_that_means\": \"" + String(StartWifiOnBoot
           ? "starts by itself at power-on" : "waits for the first press") + "\",\n";
    s += "    \"ssid\": \"";     s += WIFI_SSID; s += "\",\n";
    s += "    \"ip\": \"";       s += (gLinkRole == LINK_ROLE_HOST ? WiFi.softAPIP().toString()
                                                                   : WiFi.localIP().toString());
    s += "\",\n";
    s += "    \"stations\": ";   s += String(WiFi.softAPgetStationNum()) + ",\n";
    s += "    \"channel\": ";    s += String((int)WIFI_CHANNEL) + "\n";
    s += "  },\n";

    s += "  \"link\": {\n";
    s += "    \"sending\": ";    { char b[6]; webBool(b, gLinkSending);  s += b; } s += ",\n";
    s += "    \"receptive\": ";  { char b[6]; webBool(b, gLinkReceptive); s += b; } s += ",\n";
    s += "    \"peer_seen\": ";  { char b[6]; webBool(b, gLinkPeerSeen);  s += b; } s += ",\n";
    s += "    \"peer_address\": \"";
    s += gLinkPeerKnown ? gLinkPeerIp.toString().c_str() : "unknown";
    s += "\",\n";
    s += "    \"sent\": ";       s += String((unsigned long)gLinkTxCount) + ",\n";
    s += "    \"received\": ";   s += String((unsigned long)gLinkRxCount) + ",\n";
    s += "    \"stale_dropped\": "; s += String((unsigned long)gLinkStale) + ",\n";
    s += "    \"radio_hz\": ";   s += String(1000000UL / LINK_LINK_US) + "\n";
    s += "  },\n";

    s += "  \"web\": {\n";
    s += "    \"requests_served\": "; s += String((unsigned long)gWebHits) + ",\n";
    s += "    \"uptime_s\": ";        s += String(millis() / 1000) + "\n";
    s += "  }\n";
    s += "}\n";

    gWeb.send(200, "application/json", s);
    gWebHits++;
}

/* ── GET /listDevices ── */
static void webListDevices() {
    wifi_sta_list_t sta;
    esp_err_t err = esp_wifi_ap_get_sta_list(&sta);

    String s;
    s += "{\n";
    s += "  \"note\": \"the radio reports association -- a MAC and a signal -- and nothing about addressing; "
             "the addresses below are the ones this arm has heard from, and they cannot be matched to a MAC\",\n";

    if (err != ESP_OK || sta.num <= 0) {
        s += "  \"count\": 0,\n";
        s += "  \"devices\": []\n";
        s += "}\n";
        gWeb.send(200, "application/json", s);
        gWebHits++;
        return;
    }

    s += "  \"count\": "; s += String((int)sta.num) + ",\n";
    s += "  \"devices\": [\n";
    for (int i = 0; i < sta.num; i++) {
        char mac[18];
        webMac(mac, sta.sta[i].mac);

        /* The address is null, and that is the honest answer rather than a missing feature: the radio reports
           association, and nothing about addressing.  The addresses that ARE known are listed below. */
        s += "    {";
        s += "\"address\": \""; s += mac; s += "\"";
        s += ", \"signal_dbm\": "; s += String((int)sta.sta[i].rssi);
        s += ", \"ip\": null";
        s += "}";
        if (i + 1 < sta.num) s += ",\n";
        else                 s += "\n";
    }
    s += "  ],\n";

    /* What is known about addressing: the arm this one talks to, and the browsers that have asked.  Every one
       of them is quoted, because an address written bare is a number to a JSON reader and not a string. */
    s += "  \"heard_from\": [";
    bool first = true;
    if (gLinkPeerKnown) { s += "\"" + gLinkPeerIp.toString() + "\""; first = false; }
    for (int i = 0; i < gWebSeenN; i++) {
        IPAddress ip = gWebSeen[i];
        if (!ip) continue;                       /* an empty slot is not an address */
        if (!first) s += ", ";
        s += "\"" + ip.toString() + "\"";
        first = false;
    }
    s += "]\n";
    s += "}\n";

    gWeb.send(200, "application/json", s);
    gWebHits++;
}

/* ── the door, and the two ways to move it ──────────────────────────────────────────────────────────────
   "New connections welcome" is the whole of it: while it is on the stack looks for controllers and connects
   to the ones it supports, and while it is off only devices that have paired before may connect.  That is
   the switch the request asked for, and it is Bluepad32's own -- not a list we keep, because a list we keep
   would be a rule we enforce and the stack would go on accepting whoever it liked.

   Both answer with the state afterwards rather than with a promise, read back from the stack, so the page
   cannot claim a lock the stack did not take. */
/* Gone.  It wrote the same key btGatesSave() writes, one line later, and it wrote ONLY that one -- so a
   board that still had the old "locked" key would have been saved with the door right and the allowlist
   stale.  btGatesSave() writes both, and that is the one that runs. */

/* ── the stack's own gate ──────────────────────────────────────────────────────────────────────────────
   Bluepad32 carries an allowlist: the addresses it will connect to, and a switch that decides whether the
   list is enforced at all.  That is the right place for this rule, for two reasons the log proved.

   The first is that a rule we enforce after a connection has been made is a rule about the past.  The sweep
   saw the operator's own remote connected, called the library's disconnect on it, and the pad stayed
   connected anyway -- the disconnect ran, printed nothing this time, and changed nothing.

   The second is that the disconnect is where the board crashed.  So nothing is disconnected here now: the
   list is filled before the gate is closed, and the stack refuses at the door instead of us arguing afterwards. */
/* The gate holds the allowed list and nothing else.  Whatever is connected at this instant is not added:
   locking is about who may come in, and a list that grows every time the door is closed is a list of whatever
   happened to be nearby.

   The cost of uncoupling this is real and worth naming.  A pad already in hand is not evicted -- nothing is
   disconnected, because uni_hid_device_disconnect crashed the board -- so it keeps working until it drops.
   What the lock does to it is make sure it does not come back.  The page shows it as connected and not allowed,
   and the sweep says so once, which is how an operator finds out rather than assumes.

   That reading is now moot: the sketch does not enforce a list of its own, so there is no empty-list case
   to get wrong.  See btGateApplyAll() for why. */
static void doorFillAllowlist() {
    /* remotesLoad() only.  It used to push every address into the stack's list with
       uni_bt_allowlist_add_addr(), which is how a list that holds two addresses in flash came to be reported
       as holding four.  The stack keeps its own list of what has paired; this sketch reads Preferences to be
       able to SAY who is stored, and no longer writes that into the stack. */
    remotesLoad();
}

/// Report the stack's own list.  It no longer imposes anything.
///
/// This used to call uni_bt_allowlist_set_enabled(locked), which made the STACK enforce the list this
/// sketch keeps in Preferences -- on top of the paired-device list bluepad32 already maintains.  Two gates
/// where one was meant, and they disagreed: your log says "[remotes] 2 allowed in flash" and, in the same
/// breath, "allowlist enforced, holding 4 address(es)".  Four is not two, and nothing in the sketch explains
/// the difference, because doorFillAllowlist() adds to a list the stack was already filling.
///
/// Worse, the two do not survive the same events.  enableNewBluetoothConnections() is posted to the stack's
/// thread and survives a controller cycle; the allow-list is rebuilt underneath it.  So after a cycle the
/// enforcement flag and the list it points at can be in different states -- and one of those states is
/// "enforcing, with nothing on it", which admits nobody, including the pad that was in hand.  That is the
/// one state your logs would show as "the pad never arrives".
///
/// The bluepad32 list is authoritative, as it should be: the stack refuses a device that did not pair, and
/// enableNewBluetoothConnections(false) closes the door on new ones.  That is the whole gate.  What is left
/// here is reporting, so the page can still show what is stored.
/* The name this file used to give it, kept because call sites read better with it.  It takes no argument:
   both gates are settings with their own buttons, and passing the state of one into the application of the
   other is how they became coupled in the first place. */
static void btGateApplyAll() {
    btGateApply();
}

/// Put the stored wish back on the stack.  Once, on the first pass of the loop -- setup() has already called
/// BP32.setup, and the door is a bluetooth property rather than a network one, so it does not wait for wifi.
static void webDoorRestore() {
    if (gBtGatesRestored) return;
    gBtGatesRestored = true;
    /* setup() already read both gates and put them on the stack, so there is nothing to restore -- and
       reading them again here would be a second writer to the same flag.  What is left is the report, because
       the operator should be able to see in the log what the arm booted with. */
    /* Nothing is applied here.  setup() read both gates and put them on the stack before the first pass of
       the loop, so applying them again is the same write twice -- and it printed a second "[bt] allowlist"
       line at every power-on, which is the noise you saw.  btGateApply() now only speaks when the flag
       actually moves, so a repeated call says nothing at all. */
}


/// Adopt every device that is connected right now.  Done before a lock closes the door, so that locking can
/// never turn away the pad that is in the operator's hand -- a lock that drops the person holding it is a
/// lock that has to be undone by someone with physical access to the arm.

/// The saved list on or off, on its own button.  This is the setting that decides whether an address must be
/// on the list at all, and it is separate from the door because "no strangers" and "only my pads" are
/// different answers.
static void webSetAllowlist() {
    String q = gWeb.arg("on");
    bool on;
    if      (q == "true")  on = true;
    else if (q == "false") on = false;
    else {
        gWeb.send(400, "application/json", "{\"error\": \"on= must be true or false\"}\n");
        return;
    }
    gBtAllowlistEnabled = on;
    btGatesSave();
    btLockoutGuard();   /* refusing new connections with nothing recorded is a way to be locked out */
    btGateApplyAll();
    const bd_addr_t* list = nullptr;
    int total = 0;
    uni_bt_allowlist_get_all(&list, &total);
    ::printf("[web] saved list %s -- %d address(es) on it, %s\n",
             on ? "enforced" : "NOT enforced", total,
             (on && total == 0) ? "which means NO controller will be accepted" : "as asked");
    String out = "{\n";
    out += "  \"requested\": "; out += (on ? "true" : "false"); out += ",\n";
    out += "  \"allowlist_on\": "; out += (uni_bt_allowlist_is_enabled() ? "true" : "false"); out += ",\n";
    out += "  \"addresses_on_list\": "; out += String(total); out += ",\n";
    out += "  \"what_it_means\": \"";
    out += (on && total == 0) ? "enforced with nothing on it -- nobody will connect"
                              : (on ? "only saved addresses may connect"
                                    : "any paired controller may connect");
    out += "\"\n}\n";
    gWeb.send(200, "application/json", out);
}

static void webSetDoor(bool welcome) {
    /* Disabling new connections does not add anything to the allowlist.  It used to put every connected device
       on it, so the list grew every time new connections were refused -- which makes it a record of what
       happened to be nearby rather than of who was allowed, and pressing the button twice a way to grant an
       admission nobody asked for.  Who is allowed is decided by a button, not by this one. */
    BP32.enableNewBluetoothConnections(welcome);
    /* Welcoming a controller that has never been seen and enforcing a list it is not on are mutually
       exclusive: with the list enforced, a new controller is refused whatever the door says.  So welcoming
       turns enforcement off, and refusing leaves it alone -- refusing is the strict half, and undoing a
       stricter setting on the way to a stricter one would be backwards. */
    if (welcome && gBtAllowlistEnabled) {
        gBtAllowlistEnabled = false;
        ::printf("[bt] new controllers are welcome, so the allowlist is no longer enforced -- the two cannot both be true\n");
    }
    btGatesSave();
    btLockoutGuard();   /* refusing new connections with nothing recorded is a way to be locked out */
    btGateApplyAll();                            /* and the allowlist, which is the part that refuses */
    /* The stack applies this on its own thread: uni_bt_enable_new_connections_safe posts the change, and the
       flag is written when that thread gets to it.  Reading it in the same breath therefore measures the value
       from before the request -- which is what made the first lock of the log report "did NOT take" while the
       second one, ten seconds later, reported success.  Nothing had changed in between but time. */
    bool after = btAcceptsNew();
    gEnableNewBluetoothConnections = welcome;                  /* what was asked for, and what we go on enforcing */
    /* btGatesSave() already wrote both booleans; there is no second write here. */
    ::printf("[web] enableNewBluetoothConnections -> %s -- the stack says %s, applied on its own thread\n",
             gEnableNewBluetoothConnections ? "true" : "false", after ? "enabled" : "disabled");
    /* Built line by line rather than as one expression: a ternary inside a chain of concatenations is where
       a quote stops terminating the string it is meant to close, and that is a compile error nobody wants to
       read at 2am. */
    String out = "{\n";
    /* The same two booleans as /status, under the same names, and no third one.  The stack applies the
       request on its own thread, so reading it back in the same breath measures the value from before --
       which is why the field is what was asked for and the log is where the stack's answer lands. */
    out += "  \"enableNewBluetoothConnections\": "; out += (gEnableNewBluetoothConnections ? "true" : "false"); out += ",\n";
    out += "  \"useAllowLists\": ";             out += (gBtAllowlistEnabled ? "true" : "false"); out += ",\n";
    out += "  \"meaning\": \"";
    /* Read against what was asked, not against the state alone: an open door is the normal state, and saying
       "the lock did not take" about it would be nonsense.  The failure is only worth naming when a lock was
       asked for and the stack still says strangers are welcome. */
    /* The state above is read before the stack has applied the request, so it is reported as what it is and
       not as a verdict.  What is enforced is the saved wish, and /status shows both side by side. */
    if (!welcome) out += "new controllers are refused: only a saved remote may drive the arm";
    else          out += "new controllers are welcomed: any paired controller may connect";
    out += "\",\"allowed_list_in_flash\": true,\n";
    out += "  \"turned_away_so_far\": " + String(gWebDropped) + "\n";
    out += "}\n";
    gWeb.send(200, "application/json", out);
}
static void webLock()   { webSetDoor(false); }
static void webUnlock() { webSetDoor(true); }

/* ── the Bluetooth controller, by hand ────────────────────────────────────────────────────────────────────
   The policy puts the controller away when an arm is driven by the air and its pad is gone, because the radio
   may then leave power save -- and brings it back after five seconds without a pose.  That is right for an arm
   nobody is touching and useless for an arm somebody is about to pick up a remote for: the wait is five seconds
   of silence on the air, and a live tunnel is never silent.

   So the page can decide.  Every one of these sets gBtManual, which makes the policy stand down; without it
   the policy would put the controller away again on the next pass and the button would do nothing at all.

   The answer reports what the controller IS, not what was asked for.  webSetDoor learned that reading state in
   the same breath as changing it measures the value from before the change, and the controller is worse still:
   btBringBack() is rate limited to two seconds and may decline to act at all. */
/// How many station entries the page will list.  The driver's table is small and the page is not a monitor.

/* Who is on this network, and what the driver will actually say about them.

   The station table gives MAC addresses and nothing else.  An associated station that has not been given an
   address yet has no address to show, and the ARP table is not consulted for them here -- so a list of MACs is
   the honest answer to "which arms are on the network", and calling them addresses would be a guess.

   The peer this arm has HEARD is a different thing and is worth more: it is the arm whose poses arrived, with
   the address it sent them from and when.  It is printed beside the table rather than mixed into it. */
static void webArmsOnNetwork(String& out) {
    out += "<h2>Arms on this network</h2><ul>";

    /* This arm, first, because the list is of little use without knowing which end of it you are looking at. */
    out += "<li>this arm: <strong>" + String(gLinkIsAp ? "hosting" : "joined") + "</strong>, ip "
         + WiFi.localIP().toString() + ", ";
    out += (gLinkIsAp ? String("ssid ") + WIFI_SSID + ", channel " + String(WIFI_CHANNEL)
                      : String("channel ") + String(WIFI_CHANNEL));
    out += "</li>";

    if (gLinkIsAp) {
        int n = WiFi.softAPgetStationNum();
        out += "<li>stations associated to this access point: <strong>" + String(n) + "</strong></li>";
        if (n > 0) {
            wifi_sta_list_t list;
            memset(&list, 0, sizeof(list));
            if (esp_wifi_ap_get_sta_list(&list) == ESP_OK) {
                out += "<li>their addresses, which the driver gives as MACs and not as IPs: <ul>";
                int shown = list.num < 0 ? 0 : (list.num > WEB_STA_MAX ? WEB_STA_MAX : list.num);
                for (int i = 0; i < shown; i++) {
                    out += "<li>" + String(list.sta[i].mac[0], HEX) + ":" + String(list.sta[i].mac[1], HEX) + ":"
                         + String(list.sta[i].mac[2], HEX) + ":" + String(list.sta[i].mac[3], HEX) + ":"
                         + String(list.sta[i].mac[4], HEX) + ":" + String(list.sta[i].mac[5], HEX) + "</li>";
                }
                out += "</ul></li>";
                if (list.num > shown)
                    out += "<li>" + String(list.num - shown) + " more, not shown</li>";
            } else {
                out += "<li>the station table could not be read</li>";
            }
        }
    }

    /* The peer, when there has been one.  This is the arm that is actually talking to this one. */
    if (gLinkPeerKnown) {
        out += "<li>the peer this arm has heard: <strong>" + gLinkPeerIp.toString() + "</strong>, ";
        /* micros(), because that is the clock this is kept in -- millis() would be a second conversion for a
           number that is already there, and a wrong one if the two are mixed. */
        out += (gLinkLastAnyUs ? String((uint32_t)((micros() - gLinkLastAnyUs) / 1000000)) + String(" s since the last packet")
                               : "address learned, nothing timed");
        out += "</li>";
    } else {
        out += "<li>the peer this arm has heard: <strong>none</strong> &mdash; nothing has arrived from another arm</li>";
    }
    out += "</ul>";
    out += "<p>A station with no address appears only as a MAC. The peer above is not the same list.</p>";
}

/// How many pads are in hand, for the answer above.  gPads is the sketch's own list.
static int btPadCount() {
    int n = 0;
    for (int i = 0; i < BP32_MAX_GAMECONTROLLERS; i++) if (gPads[i]) n++;
    return n;
}

static void webBtReply(const char* what, bool acted) {
    /* Every line but the last ends in a comma, and the last does not.  The first version of this dropped the
       comma after "requested" while putting quotes on it, and the answer was not JSON -- which is exactly the
       kind of thing a test that prints the body instead of parsing it lets through. */
    String out = "{\n";
    out += "  \"requested\": \""; out += String(what); out += "\",\n";
    out += "  \"acted\": ";       out += (acted ? "true" : "false"); out += ",\n";
    out += "  \"controller\": "; out += (gBtAwake ? "\"on\"" : "\"away\""); out += ",\n";
    out += "  \"wifi power save\": "; out += (WiFi.getSleep() == WIFI_PS_NONE ? "\"off\"" : "\"on\""); out += ",\n";
    out += "  \"policy\": "; out += (gBtManual ? "\"set aside by request\"" : "\"deciding\""); out += ",\n";
    out += "  \"pads connected\": "; out += String(btPadCount()); out += "\n";
    out += "}\n";
    gWeb.send(200, "application/json", out);
    ::printf("[web] bluetooth %s -- the controller is %s, power save %s\n", what,
             gBtAwake ? "on" : "away", WiFi.getSleep() == WIFI_PS_NONE ? "off" : "on");
}

static void webBtOn() {
    gBtManual = true;
    /* A click is not the policy.  The two-second throttle between the policy's own attempts has no business
       answering an operator, so the clock is put back before asking -- otherwise the button does nothing and
       the page says "requested". */
    gBtLastTryUs = 0;
    bool acted = btBringBack();
    webBtReply("on", acted);
    if (!acted) ::printf("[web] bluetooth on was asked for and the controller did not come back -- see the line above\n");
}
static void webBtOff() {
    gBtManual = true;
    bool acted = btPutAway();
    webBtReply("off", acted);
}
static void webBtAuto() { gBtManual = false; webBtReply("back to the policy", true); }


/* ── allowing a remote that is connected right now ───────────────────────────────────────────────────────
   The id is the one the page prints beside each connected remote, and it is the index in THAT list, not in
   the allowed one -- which is why every button on the page carries its own id and no number is typed.

   Adding here means two things at once: it goes into the list kept in flash, so it is allowed after a power
   cycle, and onto the gate that is open right now, so it is allowed without waiting for the door to be closed
   and opened again. */
/* POST /wifiOnBoot?on=true|false

   What it answers is what the board will do at the NEXT power-on, not what it is doing now -- the radio may
   well be up already, and that is a different question.  So both are in the body: the flag, and whether the
   radio is up right now.  And it says what is remembered, because a setting that does not say where it went
   is a setting the operator cannot trust. */

static void webWifiBoot() {
    if (!gWeb.hasArg("on")) {
        gWeb.send(400, "application/json",
            String("{\n  \"error\": \"say which: /wifiOnBoot?on=true or ?on=false\"\n}\n"));
        return;
    }
    const String a = gWeb.arg("on");
    if (a != "true" && a != "false") {
        gWeb.send(400, "application/json",
            String("{\n  \"error\": \"on= must be true or false\"\n}\n"));
        return;
    }
    const bool on = (a == "true");
    StartWifiOnBoot = on;
    linkWifiBootSave();

    String out = "{\n";
    out += "  \"requested\": \"" + a + "\",\n";
    out += "  \"wifi_at_power_on\": "; out += (StartWifiOnBoot ? "true" : "false"); out += ",\n";
    out += "  \"remembered_in_flash\": true,\n";
    out += "  \"radio_up_right_now\": "; out += (gLinkStarted ? "true" : "false"); out += ",\n";
    out += "  \"takes_effect_at\": \"next power-on\"\n";
    out += "}\n";
    gWeb.send(200, "application/json", out);
}

static void webAllowRemote() {
    if (!gWeb.hasArg("id")) {
        gWeb.send(400, "application/json",
            String("{\n  \"error\": \"no id given -- /allowRemote?id=N, where N is the id beside a connected "
                   "remote on the page\"\n}\n"));
        return;
    }
    int id = gWeb.arg("id").toInt();
    remotesLoad();

    bd_addr_t addr;
    bool zero = true;
    int seen = -1;
    for (int i = 0; i < WEB_BT_MAX; i++) {
        uni_hid_device_t* d = uni_hid_device_get_instance_for_idx(i);
        if (d == nullptr) break;
        bd_addr_t a;
        uni_bt_conn_get_address(&d->conn, a);
        if ((int)uni_bt_conn_get_state(&d->conn) < (int)UNI_BT_CONN_STATE_L2CAP_CONTROL_CONNECTED) continue;
        bool empty = true;
        for (int k = 0; k < 6; k++) if (a[k] != 0) { empty = false; break; }
        if (empty) continue;
        seen++;
        if (seen == id) { for (int k = 0; k < 6; k++) addr[k] = a[k]; zero = false; }
    }
    /* Refused by name, as everywhere else: an id that is not there is not a remote that was allowed. */
    if (zero) {
        String out = "{\n  \"error\": \"no connected remote with id ";
        out += String(id);
        out += ", and ";               /* still inside the error string; a quote here closes it early */
        if (seen < 0) out += "nothing is connected at all";
        else { out += String(seen + 1); out += (seen == 0 ? " is connected" : " are connected"); }
        out += "\"\n}\n";
        gWeb.send(404, "application/json", out);
        return;
    }

    bool was = (remotesIndexOf(addr) >= 0);
    remotesAdd(addr);                       /* into flash, so it survives the power */
    bool onGate = uni_bt_allowlist_is_allowed_addr(addr);
    uni_bt_allowlist_add_addr(addr);        /* and onto the gate, so it works without waiting */
    char m[18]; webMac(m, addr);
    ::printf("[web] remote %s allowed -- %s before, %d allowed in all\n", m,
            was ? "already allowed" : "not allowed", gRemoteN);

    String out = "{\n  \"allowed\": \"" + String(m) + "\"";
    out += ",\n  \"was_already_allowed\": " + String(was ? "true" : "false");
    out += ",\n  \"added_to_the_gate\": " + String(onGate ? "false" : "true");
    out += ",\n  \"saved_in_flash\": true";
    out += ",\n  \"allowed_count\": " + String(gRemoteN) + "\n";
    out += "}\n";
    gWeb.send(200, "application/json", out);
}

/* ── taking a remote back ───────────────────────────────────────────────────────────────────────────────
   Revoking is asked for by index, and the index is the one /status prints beside each address.  Two things
   have to happen for it to mean anything, and doing one of them is how a revocation comes back:

   The address leaves the saved list, so it is not written back to flash and is not put on the gate at the
   next power-on.  And it leaves the gate that is open right now, because a remote that is still on the
   allowlist can walk back in without asking. */
static void webRevokeRemote() {
    if (!gWeb.hasArg("id")) {
        gWeb.send(400, "application/json",
            String("{\n  \"error\": \"no id given -- /RevokeRemote?id=N, where N is the id in /status\"\n}\n"));
        return;
    }
    int id = gWeb.arg("id").toInt();
    remotesLoad();

    /* An index that is not there is refused by name rather than answered as though something had been taken.
       A revocation that silently revokes nothing leaves the operator believing a remote is gone. */
    if (id < 0 || id >= gRemoteN) {
        String out = "{\n  \"error\": \"no remote with id ";
        out += String(id);
        out += ", and ";                 /* still inside the error string: a quote here would close it early */
        if (gRemoteN == 0) out += "no remotes are saved at all";
        else {
            out += String(gRemoteN);
            out += (gRemoteN == 1 ? " is saved, its id is 0" : " are saved, ids 0 to ");
            if (gRemoteN > 1) out += String(gRemoteN - 1);
        }
        out += "\"\n}\n";
        gWeb.send(404, "application/json", out);
        return;
    }

    char was[18];
    webMac(was, gRemotes[id]);
    /* Off the gate first, while the address is still known: removing it from the list would leave nothing to
       take it off with. */
    bool still = uni_bt_allowlist_is_allowed_addr(gRemotes[id]);
    uni_bt_allowlist_remove_addr(gRemotes[id]);
    /* Asked while the address is still at this index.  Closing the gap below moves another remote into this
       slot, so asking afterwards would answer about a different address and report the wrong one as still
       allowed. */
    bool after = uni_bt_allowlist_is_allowed_addr(gRemotes[id]);

    for (int i = id; i + 1 < gRemoteN; i++)
        for (int k = 0; k < 6; k++) gRemotes[i][k] = gRemotes[i + 1][k];
    gRemoteN--;
    remotesSave();
    ::printf("[web] remote %s revoked -- %s the gate, %d left\n",
            was, still ? "it was on" : "it was not on", gRemoteN);

    String out = "{\n  \"revoked\": \"" + String(was) + "\"";
    out += ",\n  \"was_on_the_gate\": " + String(still ? "true" : "false");
    out += ",\n  \"still_on_the_gate\": " + String(after ? "true" : "false");
    out += ",\n  \"removed_from_flash\": true";
    out += ",\n  \"remaining\": " + String(gRemoteN) + "\n";
    out += "}\n";
    /* The last remote going is a way to be locked out: with new connections refused there is then no pad
       that could ever reach this board, and no press that could bring the radio up. */
    btLockoutGuard();
    gWeb.send(200, "application/json", out);
}

static void webIndex() {
    remotesLoad();
    String s;
    s += "<html><head><title>SO-101 arm</title></head><body>";
    s += "<h1>SO-101 arm</h1>";

    /* Two booleans, and the page says each one in the operator's own words.  They used to be four fields
       here -- the wish, the stack's answer, the wish under a second name -- and a page carrying all of them
       cannot tell anyone which one to act on. */
    s += "<h2>Who may connect a controller</h2>";
    s += "<p style=\"font-size:1.3em\"><strong>";
    s += gEnableNewBluetoothConnections
           ? "New controllers are WELCOMED &mdash; any paired controller may connect"
           : "New controllers are REFUSED &mdash; only a saved remote may connect";
    s += "</strong></p>";
    s += "<p><strong>";
    s += gBtAllowlistEnabled
           ? "The allowlist is ENFORCED &mdash; an incoming controller must be on the saved list"
           : "The allowlist is NOT enforced &mdash; any paired controller passes";
    s += "</strong></p>";

    /* One button per boolean, under the heading each boolean is stated under.  There used to be two sections
       here -- "Bluetooth door" with Lock and Unlock, and lower down "Who may connect" with the allowlist --
       and the words did not match the state they reported, which is why the page could not be trusted to say
       which was which. */
    s += "<p>";
    s += "<form method=\"post\" action=\"/unlockNewBluetoothDevices\" style=\"display:inline\">";
    s += "<button type=\"submit\">Welcome new controllers</button></form> ";
    s += "<form method=\"post\" action=\"/lockNewBluetoothDevices\" style=\"display:inline\">";
    s += "<button type=\"submit\">Refuse new controllers</button></form>";
    s += "</p>";
    s += "<p>";
    s += "<form method=\"post\" action=\"/allowlistOn?on=true\" style=\"display:inline\">";
    s += "<button type=\"submit\">Enforce the saved list</button></form> ";
    s += "<form method=\"post\" action=\"/allowlistOn?on=false\" style=\"display:inline\">";
    s += "<button type=\"submit\">Do not enforce the list</button></form>";
    s += "</p>";

    s += "<ul>";
    s += "<li>addresses on the saved list: " + String(gRemoteN) + "</li>";
    s += "<li>turned away since power-on: " + String(gWebDropped) + "</li>";
    s += "</ul>";
    s += "<p>Welcoming a controller that has never been seen <strong>turns enforcement off</strong>, because "
             "with the list enforced a new controller is refused whatever the door says.  Refusing leaves the "
             "list alone.</p>";
    if (gBtAllowlistEnabled && gRemoteN == 0) {
        s += "<p style=\"color:#b00\"><strong>The list is enforced and empty &mdash; no controller will be "
             "accepted until one is added below.</strong></p>";
    }

    /* The controller.  The policy puts it away when this arm is driven by the air and has no pad, so that the
       radio may leave power save; it comes back after five seconds without a pose.  A live tunnel is never
       silent, so in the middle of a session the pad cannot come back by waiting -- hence the buttons. */
    webArmsOnNetwork(s);

    s += "<h2>Bluetooth controller</h2>";
    s += "<p style=\"font-size:1.3em\"><strong>";
    s += gBtAwake ? "ON &mdash; a remote can connect"
                  : "AWAY &mdash; no remote can connect, the radio is out of power save";
    s += "</strong></p><ul>";
    s += "<li>who is deciding: " + String(gBtManual ? "<strong>you</strong> &mdash; the policy is set aside"
                                                    : "the policy &mdash; it puts the controller away when the air drives this arm") + "</li>";
    s += "<li>wifi power save: " + String(WiFi.getSleep() == WIFI_PS_NONE ? "off" : "on") + "</li>";
    s += "<li>remotes in hand: " + String(btPadCount()) + "</li>";
    s += "</ul>";
    s += "<form method=\"post\" action=\"/bluetoothOn\" style=\"display:inline\">";
    s += "<button type=\"submit\">Turn Bluetooth on</button></form> ";
    s += "<form method=\"post\" action=\"/bluetoothOff\" style=\"display:inline\">";
    s += "<button type=\"submit\">Turn Bluetooth off</button></form> ";
    s += "<form method=\"post\" action=\"/bluetoothAuto\" style=\"display:inline\">";
    s += "<button type=\"submit\">Let the policy decide again</button></form>";
    s += "<p>Off is what an arm driven by the air does for throughput; the cost is that <strong>no remote can "
             "connect</strong> until it is back on. Turning it on by hand holds the policy off until you hand "
             "the decision back.</p>";

    /* The boot flag, on the same page and for the same reason: it is a radio setting, and a radio setting
       that lives in the source is a setting the operator cannot see or change. */
    s += "<h2>Wifi at power-on</h2>";
    s += "<p style=\"font-size:1.3em\"><strong>";
    s += StartWifiOnBoot ? "ON &mdash; the radio starts by itself at power-on"
                         : "OFF &mdash; the first press brings it up";
    s += "</strong></p><ul>";
    s += "<li>radio up right now: " + String(gLinkStarted ? "yes" : "no") + "</li>";
    s += "<li>takes effect at the next power-on, and is remembered in flash</li>";
    s += "</ul>";
    s += "<form method=\"post\" action=\"/wifiOnBoot?on=true\" style=\"display:inline\">";
    s += "<button type=\"submit\">Start the wifi by itself at power-on</button></form> ";
    s += "<form method=\"post\" action=\"/wifiOnBoot?on=false\" style=\"display:inline\">";
    s += "<button type=\"submit\">Wait for the remote at power-on</button></form>";
    s += "<p>Off: nothing happens at power-on until you press up or down. On: the board joins the network "
             "and starts by itself, with nobody holding a controller.</p>";



    /* Connected now.  Each one carries its own button, so no id is ever typed by hand -- and the id on this
       list is not the id on the list below it, which is why the two sections are labelled apart. */
    s += "<h2>Connected now</h2><ul>";
    int shown = 0;
    for (int i = 0; i < WEB_BT_MAX; i++) {
        uni_hid_device_t* d = uni_hid_device_get_instance_for_idx(i);
        if (d == nullptr) break;
        bd_addr_t addr;
        uni_bt_conn_get_address(&d->conn, addr);
        if ((int)uni_bt_conn_get_state(&d->conn) < (int)UNI_BT_CONN_STATE_L2CAP_CONTROL_CONNECTED) continue;
        bool zero = true;
        for (int k = 0; k < 6; k++) if (addr[k] != 0) { zero = false; break; }
        if (zero) continue;
        char m[18]; webMac(m, addr);
        s += "<li>" + String(m) + " &mdash; " + String(remotesIndexOf(addr) >= 0 ? "allowed" : "<em>not allowed</em>");
        s += " &mdash; <form method=\"post\" action=\"/allowRemote\" style=\"display:inline\">";
        s += "<input type=\"hidden\" name=\"id\" value=\"" + String(shown) + "\">";
        s += "<button type=\"submit\">Allow this one</button></form></li>";
        shown++;
    }
    if (shown == 0) s += "<li>nothing connected</li>";
    s += "</ul>";

    /* The allowed list, which is the only list of who may drive the arm.  It is what is written in flash, what
       fills the gate, and what /status calls allowed. */
    s += "<h2>Allowed</h2><ul>";
    for (int i = 0; i < gRemoteN; i++) {
        char m[18]; webMac(m, gRemotes[i]);
        s += "<li>" + String(m);
        s += " &mdash; <form method=\"post\" action=\"/RevokeRemote\" style=\"display:inline\">";
        s += "<input type=\"hidden\" name=\"id\" value=\"" + String(i) + "\">";
        s += "<button type=\"submit\">Revoke</button></form></li>";
    }
    if (gRemoteN == 0) s += "<li>nothing allowed &mdash; connect a remote and press Allow this one</li>";
    s += "</ul>";

    s += "<h2>To look</h2><ul>";
    s += "<li><a href=\"/status\">/status</a> &mdash; everything the arm knows about itself</li>";
    s += "<li><a href=\"/listDevices\">/listDevices</a> &mdash; the stations on this access point</li>";
    s += "</ul>";
    /* The page used to end by saying it could not move the arm.  It can now, so the sentence has to be true
       and it has to say what the risk is rather than claim there is none. */
    s += "<h2>Move the arm</h2>";
    s += "<p><code>POST /goto</code> walks the arm to a pose. It takes either <code>{_0:..,_1:..,_2:..,";
    s += "_3:..,_4:..,_5:..}</code> in radians, or <code>{x:0.3,y:0.2,z:0.3,_3:..,_4:..,_5:..}</code> for a "
             "position with the two wrist angles. A pose the arm cannot reach is refused, not rewritten.</p>";
    s += "<p><code>GET /moveStatus</code> says where the arm is and whether it is still travelling. A move is "
             "judged at ";
    s += String(WIFI_GOTO_TOL, 3);
    s += " rad over the joints.</p>";
    /* A box to write the pose in, prefilled with where the arm actually is.  The prefill is the safety:
       pressing the button without editing it asks for a move to the pose it is already in, so a stray enter
       cannot swing a real arm.  It is also the template -- the numbers in it are the arm's own. */
    {
        float q[NUM_SERVOS];
        currentPoseRad(q);
        String now = "{";
        for (int i = 0; i < NUM_SERVOS; i++) {
            if (i) now += ",";
            now += "_"; now += String(i); now += ":"; now += String(q[i], 4);
        }
        now += "}";
        s += "<form method=\"post\" action=\"/goto\">";
        s += "<p><textarea name=\"pose\" rows=\"3\" cols=\"54\">" + now + "</textarea></p>";
        s += "<p>joints in radians, or <code>{x:0.3,y:0.2,z:0.3,_3:0.1,_4:0.4,_5:0.3}</code> for a position. ";
        s += "Press it as it stands to ask for the pose the arm is already in, which moves nothing.</p>";
        s += "<p><button type=\"submit\">Go to this pose</button></p>";
        s += "</form>";
    }
    s += "<p><strong>Everything else here is a window. This one is a handle, and so is the box above it</strong> "
             "&mdash; a request from anyone who can reach this page moves a real arm.</p>";
    s += "</body></html>";
    gWeb.send(200, "text/html", s);
    gWebHits++;
}

/* ═══════════════════════════════════════════════════════════════════════════════════════════════════════
   The goto: a pose asked for over wifi, and the answer to "did it get there".

   This file is included in the middle of the sketch, so the loop below can call into it -- the walk and the
   reporting live here beside the endpoint that starts them rather than in two files that have to be kept in
   agreement about a state machine.
   ═══════════════════════════════════════════════════════════════════════════════════════════════════════ */

enum {
    WMOVE_IDLE    = 0,   /* nothing asked for */
    WMOVE_WALKING = 1,   /* walking toward it */
    WMOVE_REACHED = 2,   /* stopped inside the tolerance */
    WMOVE_MISSED  = 3,   /* stopped outside it */
    WMOVE_REFUSED = 4    /* never started: not solvable, not our turn, or no torque */
};

static int      gWmoveState   = WMOVE_IDLE;
static float    gWmoveWant[NUM_SERVOS];   /* the pose asked for, in radians */
static float    gWmoveStopped = 0.0f;     /* how far it was when it stopped */
static uint32_t gWmoveAtUs    = 0;
static float    gWmoveLast[NUM_SERVOS];   /* the pose asked for last, for reporting */

/* How fast each joint is actually moving, in rad/s, measured from the position samples the loop already
   takes.  Not the servo's speed register: that is a raw count in a unit the datasheet states in words, and a
   number reported in a unit nobody checked is worse than no number.  This one is a difference of two
   readings divided by the time between them, which is what speed means. */
static float    gWmoveRate[NUM_SERVOS];
static int      gWmovePrev[NUM_SERVOS];
static uint32_t gWmoveRateUs  = 0;
static bool     gWmoveHavePrev = false;

static void wifiGotoRates() {
    uint32_t now = micros();
    int cur[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) cur[i] = rawPos[i];
    if (!gWmoveHavePrev) {
        for (int i = 0; i < NUM_SERVOS; i++) gWmovePrev[i] = cur[i];
        gWmoveRateUs = now;
        gWmoveHavePrev = true;
        return;
    }
    uint32_t dt = now - gWmoveRateUs;
    if (dt < 1000) return;                       /* too short to divide by */
    gWmoveRateUs = now;
    float per = (float)dt / 1000000.0f;
    for (int i = 0; i < NUM_SERVOS; i++) {
        float r = (servoToRad(cur[i]) - servoToRad(gWmovePrev[i])) / per;
        /* A single sample pair is noisy at the servo's quantisation, so a jump of one count reads as a rate.
           Nothing is filtered out of it -- the point is to report what the arm is doing -- but the smallest
           step is stated rather than hidden, since one count is 2*pi/4095 rad. */
        gWmoveRate[i] = r;
        gWmovePrev[i] = cur[i];
    }
}

/// Start a walk toward a pose given in radians.  The command is the pose asked for, and the sphere on the
/// way out turns it into a walk: a request may name a pose far away and what the arm does is step toward it.
static bool wifiGotoBegin(const float want[NUM_SERVOS], int state) {
    if (!torqueOn) {                              /* an arm with no torque is told to stay where it is */
        gWmoveState = WMOVE_REFUSED;
        return false;
    }
    if (gTrajState != TRAJ_IDLE || gSeqPlaying) { /* two owners of one arm is how an arm jumps */
        gWmoveState = WMOVE_REFUSED;
        return false;
    }
    for (int i = 0; i < NUM_SERVOS; i++) gWmoveWant[i] = want[i];
    gotoBegin(want);
    gWmoveState = WMOVE_WALKING;
    gWmoveAtUs = micros();
    gWmoveStopped = 0.0f;
    return true;
}

/// One step of the walk, and the judgement when it stops making progress.  Ahead of everything the pad would
/// do, and it ends the way every other move ends: on a distance that stops improving, not on a clock.
static void wifiGotoTick() {
    if (gWmoveState != WMOVE_WALKING) return;

    float qCmd[NUM_SERVOS], qOut[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) qCmd[i] = gWmoveWant[i];
    clampJointCommand(qCmd, qOut);
    for (int i = 0; i < NUM_SERVOS; i++) gCmdPose[i] = qOut[i];

    s16 pos[NUM_SERVOS]; u16 spd[NUM_SERVOS]; u8 a[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) {
        pos[i] = (s16)radToServo(qOut[i]);
        spd[i] = CMD_SPEED;
        a[i]   = CMD_ACC;
    }
    sms_sts.SyncWritePosEx(ids, NUM_SERVOS, pos, spd, a);
    readAllPositions();
    gGoto.push(gotoDistance());

    if (!gGoto.stalled(micros())) return;
    gWmoveStopped = gotoDistance();
    gWmoveState = (gWmoveStopped <= WIFI_GOTO_TOL) ? WMOVE_REACHED : WMOVE_MISSED;
    /* Its own tolerance, the one the status line already judges by -- not the home or trajectory number. */
    gotoEnd("wifi goto", WIFI_GOTO_TOL);
    ::printf("[wifi] %s after %.3f s -- stopped %.4f rad from the pose (tolerance %.2f)\n",
            gWmoveState == WMOVE_REACHED ? "reached" : "MISSED",
            (float)(micros() - gWmoveAtUs) / 1000000.0f, gWmoveStopped, WIFI_GOTO_TOL);
    /* The arm is handed over from where it stopped, the way a finished trajectory is: it holds this pose and
       the pad takes it back on the next movement, rather than the arm being told to go somewhere else. */
    trajHandBack(gWmoveState == WMOVE_REACHED ? "wifi goto reached" : "wifi goto missed");
}

/// Where the arm is, as the three numbers the pose is described by.
static void wifiGotoTip(float xyz[3]) {
    REAL q[5];
    for (int i = 0; i < 5; i++) q[i] = servoToRad(rawPos[i]);
    ik_fk_tip_pos(q, xyz);
}

/* ── reading the request ───────────────────────────────────────────────────────────────────────────────
   The payload is the simplified json in the request: {x:0.3,y:0.2,z:0.3,_3:0.1,_4:0.4,_5:0.3}, and the same
   tokens with = instead of : and & between them, because a body and a query string are the same idea written
   two ways and making the caller care which is not a distinction worth having.

   Two shapes are accepted.  _0.._5 are the six joints in radians.  x, y, z with _3 and _4 are the position
   and the two wrist angles, which is the pose the arm is described by everywhere else in this sketch. */
enum { WEB_GOTO_JOINTS = 0, WEB_GOTO_XYZ = 1 };

struct WebGotoField { char name[8]; float value; };

/// One token: everything up to a separator.  Names and numbers come out of the same scan.
/* One token, and the pointer always moves.  The brackets, the commas and the colon are skipped rather than
   stopped on: a token that ends at a separator without crossing it makes the caller loop on an empty token
   forever, which is what it did on the closing brace of every request -- the arm was fine, the parser was not
   returning.  Only = stops a token, so name=value reads as a name and a value the same way name:value does. */
static bool webNextToken(const char*& p, char* buf, int cap) {
    while (*p && strchr(",{}& \t\r\n:", (unsigned char)*p)) p++;
    int n = 0;
    while (*p && !strchr(",{}& :=\t\r\n", (unsigned char)*p)) {
        if (n < cap - 1) buf[n++] = *p;
        p++;
    }
    buf[n] = 0;
    return n > 0;
}

static bool webIsName(const char* t) {
    char c = t[0];
    return (c == '_' || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'));
}

static bool webTokenIsNumber(const char* t) {
    char* e = nullptr;
    strtof(t, &e);
    return e != t && *e == 0;
}

/* ── the two endpoints ─────────────────────────────────────────────────────────────────────────────── */
/* Collect the fields from a body, falling back to the query string.  A body of nothing is not an error: it
   means the caller put the pose in the query, and both have to mean the same request. */
static int webGotoFields(char names[][8], float vals[], int cap) {
    /* A form field comes before the raw body.  The page sends pose={x:0.3,...} url-encoded, which the server
       decodes back into text; a caller posting the json directly sends it as the body.  Reading only the body
       would make the button on the page look broken, and reading only the field would make curl look broken,
       and both would be right about the code and wrong about the request. */
    String body = gWeb.hasArg("pose") ? gWeb.arg("pose") : gWeb.arg("plain");
    const char* p = body.c_str();
    int n = 0;
    char pending[8] = {0};
    char tok[8];
    while (*p) {
        /* One scratch token, read into the list only once it is known to be a name.  Reading into the list
           first and testing after is how a rejected token leaves a half-written entry behind. */
        if (!webNextToken(p, tok, 8)) break;
        const char* t = tok;
        if (*t == 0) break;
        if (webIsName(t)) {
            /* A name is only a name if a value follows it; otherwise it is a bare token and worth refusing. */
            const char* q = p;
            char nxt[8];
            if (!webNextToken(q, nxt, 8)) { ::printf("[web] /goto: %s has no value\n", t); return -1; }
            if (!webTokenIsNumber(nxt)) { ::printf("[web] /goto: %s is not a number\n", nxt); return -1; }
            /* The peek has to consume.  Reading ahead into a copy and leaving the pointer where it was made the
               value come back round as a name on the next pass, which is how every request read as junk. */
            p = q;
            if (n >= cap) return -1;
            snprintf(pending, sizeof(pending), "%s", t);
            snprintf(names[n], sizeof(names[n]), "%s", pending);
            vals[n] = strtof(nxt, nullptr);
            n++;
            continue;
        }
        /* A number with no name: the query-string spelling has names in it, so this is a mistake. */
        ::printf("[web] /goto: %s is not a name\n", t);
        return -1;
    }
    if (n == 0) {
        /* No body.  Try the query string, which the server has already parsed. */
        static const char* QN[] = {"x","y","z","_0","_1","_2","_3","_4","_5"};
        for (int i = 0; i < 9 && n < cap; i++) {
            if (!gWeb.hasArg(QN[i])) continue;
            snprintf(names[n], 8, "%s", QN[i]);
            vals[n] = gWeb.arg(QN[i]).toFloat();
            n++;
        }
    }
    return n;
}

static float webField(const char names[][8], const float vals[], int n, const char* name, bool* found) {
    for (int i = 0; i < n; i++)
        if (strcmp(names[i], name) == 0) { if (found) *found = true; return vals[i]; }
    if (found) *found = false;
    return 0.0f;
}

static void webGoto() {
    char   names[12][8];
    float  vals[12];
    int n = webGotoFields(names, vals, 12);
    if (n < 0) {
        gWeb.send(400, "application/json",
            String("{\n  \"error\": \"unreadable pose -- send {x:0.3,y:0.2,z:0.3,_3:0.1,_4:0.4,_5:0.3} "
                   "or {_0:..,_1:..,_2:..,_3:..,_4:..,_5:..} in radians\"\n}\n"));
        return;
    }

    float q[NUM_SERVOS];
    currentPoseRad(q);
    bool have[6];
    for (int i = 0; i < 6; i++) {
        char nm[4]; snprintf(nm, sizeof(nm), "_%d", i);
        have[i] = false;
        q[i] = webField(names, vals, n, nm, &have[i]);
    }
    bool fx=false, fy=false, fz=false;
    float x = webField(names, vals, n, "x", &fx);
    float y = webField(names, vals, n, "y", &fy);
    float z = webField(names, vals, n, "z", &fz);

    if (n == 0) {
        gWeb.send(400, "application/json",
            String("{\n  \"error\": \"nothing in the request -- send {x:0.3,y:0.2,z:0.3,_3:0.1,_4:0.4,_5:0.3} "
                   "or {_0:..,_1:..,_2:..,_3:..,_4:..,_5:..} in radians\"\n}\n"));
        return;
    }

    float want[NUM_SERVOS];
    int kind;

    if (fx || fy || fz) {
        /* A position.  Anything missing is taken from where the arm is rather than guessed: half a pose is
           not a pose, and inventing a wrist angle would move the arm somewhere nobody asked for. */
        if (!(fx && fy && fz)) {
            /* Built with the closing quote last.  Closing it after the words and appending the detail put the
               detail outside the string, which is the third reply this session that read as two strings and a
               fragment -- and every one of them was caught by a parser rather than by reading. */
            String out = "{\n  \"error\": \"a position needs x, y and z together";
            if (!fx) out += ", and x is missing";
            if (!fy) out += ", and y is missing";
            if (!fz) out += ", and z is missing";
            out += "\"\n}\n";
            gWeb.send(400, "application/json", out);
            return;
        }
        REAL t[3] = { (REAL)x, (REAL)y, (REAL)z };
        REAL lo[5], hi[5], cur[5], sol[5];
        for (int i = 0; i < 5; i++) {
            lo[i] = (REAL)JOINT_RANGES[i].min;
            hi[i] = (REAL)JOINT_RANGES[i].max;
            cur[i] = (REAL)q[i];
        }
        if (!proj_ik_solve(sol, t, (REAL)q[3], (REAL)q[4], lo, hi, cur)) {
            /* Refused, and said so.  A pose the arm cannot reach is not silently rewritten into the nearest
               one it can -- that is how an arm comes to report a position it was never asked for. */
            gWmoveState = WMOVE_REFUSED;
            String out = "{\n  \"error\": \"no joint solution for x="; out += String(x, 4);
            out += " y="; out += String(y, 4);
            out += " z="; out += String(z, 4);
            out += " -- outside what the arm can reach with wrist 3 and 4 where they are\"\n}\n";
            ::printf("[web] /goto refused: x=%.3f y=%.3f z=%.3f has no solution\n", x, y, z);
            gWeb.send(404, "application/json", out);
            return;
        }
        kind = WEB_GOTO_XYZ;
        for (int i = 0; i < 5; i++) want[i] = (float)sol[i];
        want[5] = have[5] ? q[5] : q[5];
    } else {
        /* The six joints.  All six or nothing: a move to five of them leaves the sixth to where it happens
           to be, and that is a surprise rather than a request. */
        for (int i = 0; i < 6; i++) {
            if (!have[i]) {
                char nm[4]; snprintf(nm, sizeof(nm), "_%d", i);
                String out = "{\n  \"error\": \"a pose in joints needs all six, _0 to _5, and ";
                out += String(nm);
                out += " is missing\"\n}\n";
                gWeb.send(400, "application/json", out);
                return;
            }
        }
        kind = WEB_GOTO_JOINTS;
        for (int i = 0; i < 6; i++) want[i] = q[i];
    }

    String how = (kind == WEB_GOTO_XYZ) ? "x,y,z with joints 3 and 4" : "six joints";
    if (!wifiGotoBegin(want, WMOVE_WALKING)) {
        String why = "not started";
        if (!torqueOn)                        why = "torque is off -- the arm will not move itself";
        else if (gTrajState != TRAJ_IDLE || gSeqPlaying) why = "a trajectory or a sequence owns the arm";
        String out = "{\n  \"error\": \"the move was not started: ";
        out += why.c_str();
        out += "\"\n}\n";
        gWeb.send(409, "application/json", out);
        return;
    }
    for (int i = 0; i < NUM_SERVOS; i++) gWmoveLast[i] = want[i];

    ::printf("[web] /goto walking to %s: ", how.c_str());
    for (int i = 0; i < NUM_SERVOS; i++) ::printf("%.3f ", want[i]);
    ::printf("\n");

    String out = "{\n  \"accepted\": true";
    out += ",\n  \"given_as\": \"" + how + "\"";
    out += ",\n  \"target_rad\": [";
    for (int i = 0; i < NUM_SERVOS; i++) { if (i) out += ", "; out += String(want[i], 4); }
    out += "]";
    if (kind == WEB_GOTO_XYZ) {
        out += ",\n  \"target_xyz\": [";
        out += String(x, 4); out += ", "; out += String(y, 4); out += ", "; out += String(z, 4);
        out += "]";
    }
    out += ",\n  \"state\": \"walking\"";
    out += ",\n  \"tolerance_rad\": " + String(WIFI_GOTO_TOL, 3);
    out += ",\n  \"note\": \"the arm walks this in steps; ask /moveStatus for where it has got to\"\n";
    out += "}\n";
    gWeb.send(202, "application/json", out);
}

static void webMoveStatus() {
    remotesLoad();
    float q[NUM_SERVOS];
    currentPoseRad(q);
    float xyz[3];
    wifiGotoTip(xyz);

    const char* state;
    bool moving;
    switch (gWmoveState) {
        case WMOVE_WALKING: state = "walking";  moving = true;  break;
        case WMOVE_REACHED: state = "reached";  moving = false; break;
        case WMOVE_MISSED:  state = "missed";   moving = false; break;
        case WMOVE_REFUSED: state = "refused";  moving = false; break;
        default:            state = "idle";     moving = false; break;
    }

    String s = "{\n";
    s += "  \"moving\": " + String(moving ? "true" : "false");
    s += ",\n  \"state\": \"" + String(state) + "\"";
    s += ",\n  \"joints_rad\": [";
    for (int i = 0; i < NUM_SERVOS; i++) { if (i) s += ", "; s += String(q[i], 4); }
    s += "]";
    s += ",\n  \"joints_counts\": [";
    for (int i = 0; i < NUM_SERVOS; i++) { if (i) s += ", "; s += String(rawPos[i]); }
    s += "]";
    s += ",\n  \"speeds_rad_s\": [";
    for (int i = 0; i < NUM_SERVOS; i++) { if (i) s += ", "; s += String(gWmoveRate[i], 4); }
    s += "]";
    s += ",\n  \"xyz345\": {\"x\": " + String(xyz[0], 4);
    s += ", \"y\": " + String(xyz[1], 4);
    s += ", \"z\": " + String(xyz[2], 4);
    s += "}";
    /* Distance is only a measurement while there is somewhere to be going.  Between moves the target is the
       last one asked for, and reporting the distance to it says how far the arm has drifted from a request
       nobody is pursuing -- 4.4 rad in the harness, which is not a fault, it is a stale question. */
    if (gWmoveState != WMOVE_IDLE) {
        s += ",\n  \"distance_rad\": " + String(gotoDistance(), 4);
        s += ",\n  \"tolerance_rad\": " + String(WIFI_GOTO_TOL, 3);
    }
    if (gWmoveState != WMOVE_IDLE) {
        s += ",\n  \"stopped_at_rad\": " + String(gWmoveStopped, 4);
        s += ",\n  \"within_tolerance\": " + String(gWmoveState == WMOVE_REACHED ? "true" : "false");
        s += ",\n  \"target_rad\": [";
        for (int i = 0; i < NUM_SERVOS; i++) { if (i) s += ", "; s += String(gWmoveLast[i], 4); }
        s += "]";
    }
    /* A move judged on progress rather than on a clock, so it can also still be going with no target named. */
    s += ",\n  \"torque\": " + String(torqueOn ? "true" : "false");
    s += "\n}\n";
    gWeb.send(200, "application/json", s);
}

/* ── called from the loop; starts serving once there is a network to serve on ── */
static void webTask() {
    /* The remotes are collected whether or not anybody is looking at the page: an address is only ever
       seen once, at the moment a remote is first used, and a scan that waits for a browser would miss it. */
    webDoorRestore();
    remotesScan();
    padWhoIsHere();          /* qui est en main, et qui est admis -- dit d'ici, pas de la tache Bluetooth */

    /* Whoever is asking is worth remembering: the browser in the operator's hand is the one address on this
       network we can name with certainty, because it is the one that spoke to us.  WebServer keeps one client
       and hands it out by reference, so this is a check on that one. */
    if (gWebStarted) {
        /* client() returns by value here, so the check is made on a copy of the reference it hands back. */
        WiFiClient c = gWeb.client();
        if (c.connected()) { IPAddress who = c.remoteIP(); if (who) webSeenAdd(who); }
    }
    if (!gWebStarted) {
        /* Serving on a radio that is not up would be a server nobody can reach, and starting the sockets
           before the network exists is what the boot flag was asked to avoid. */
        if (!gLinkUp) return;
        gWeb.on("/",          HTTP_GET, webIndex);
        gWeb.on("/status",    HTTP_GET, webStatus);
        gWeb.on("/listDevices", HTTP_GET, webListDevices);
        /* Both are POST.  A GET that changes the arm can be repeated by a proxy, a prefetch, or a crawler
           without anybody meaning to, and this page is reachable by anything on the network -- so the method
           is what keeps a glance from becoming a lock.  A GET to either now finds nothing, which is the
           honest answer: the capability is not there rather than there and wrong. */
        gWeb.on("/bluetoothOn",   HTTP_POST, webBtOn);
        gWeb.on("/bluetoothOff",  HTTP_POST, webBtOff);
        gWeb.on("/bluetoothAuto", HTTP_POST, webBtAuto);
        gWeb.on("/wifiOnBoot",    HTTP_POST, webWifiBoot);
        gWeb.on("/allowlistOn",       HTTP_POST, webSetAllowlist);
        gWeb.on("/lockNewBluetoothDevices",   HTTP_POST, webLock);
        gWeb.on("/unlockNewBluetoothDevices", HTTP_POST, webUnlock);
        gWeb.on("/goto",          HTTP_POST, webGoto);
        gWeb.on("/moveStatus",    HTTP_GET,  webMoveStatus);
        gWeb.on("/allowRemote",   HTTP_POST, webAllowRemote);
        gWeb.on("/RevokeRemote", HTTP_POST, webRevokeRemote);
        gWeb.begin();
        gWebStarted = true;
        Serial.println("[web] serving -- /status and /listDevices");
    }
    gWeb.handleClient();
}