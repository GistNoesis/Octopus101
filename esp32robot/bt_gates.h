#pragma once
/* =========================================================================================================
   bt_gates.h — the two bluetooth questions, under the names bluepad32 already uses for them.

   They are named after the library's own API on purpose.  An earlier version called the first one
   gDoorLocked, which is the same concept wearing an inverted sense: "locked" is true when the library's
   "enabled" is false.  Two names for one thing, pointing in opposite directions, is how a setting ends up
   read the wrong way at two in the morning.

     gEnableNewBluetoothConnections   the library's own word — true means a controller never seen before
                                     MAY connect.  Mirrors BP32.enableNewBluetoothConnections(bool).
     gBtAllowlistEnabled              mirrors uni_bt_allowlist_set_enabled(bool) — true means an incoming
                                     controller must be on the saved list.

   Both are read from flash at power-on and both have a button on the configuration page, because the person
   holding the arm is the one who knows whether it is in a locked room.  Neither default is chosen here.

   They are two settings because they answer two questions.  "No strangers" and "only my pads" are different
   answers, and a board that has to work in someone else's room needs the first without the second.  Coupling
   them was the old behaviour and it was wrong in both directions: welcoming a stranger also switched off the
   list, and refusing strangers switched the list on while it was empty, which admits nobody at all.
   ========================================================================================================= */

#include <Preferences.h>
#include <bt/uni_bt_allowlist.h>

/* The same namespace that holds the saved remotes, so all three answers live in one place. */
static Preferences gBtGatePrefs;

/* What was asked for.  The first is true by default — a board that will not accept the pad in the
   operator's hand is worse than one that will accept a stranger.  The second is true by default because an
   unenforced list protects nobody, and the page says so in red when it is on and empty. */
static bool gEnableNewBluetoothConnections = true;
static bool gBtAllowlistEnabled           = true;

/// Read both from flash.  Called from setup() before BP32 is told anything, so the value the arm boots with
/// is the value on the page rather than the value compiled into the sketch.
///
/// The door's key changed from "locked" to "newConnections" along with its sense.  An old board still has
/// "locked" written in it, so that is read first and inverted, rather than leaving a pad that was let in
/// shut out after an update.
static void btGatesLoad() {
    gBtGatePrefs.begin("remotes", true);
    if (gBtGatePrefs.isKey("newConnections")) {
        gEnableNewBluetoothConnections = gBtGatePrefs.getBool("newConnections", true);
    } else {
        gEnableNewBluetoothConnections = !gBtGatePrefs.getBool("locked", false);
    }
    /* "allowlist", not "allowlistEnabled": NVS keys are 15 characters and that name was 16, so every write
       failed with KEY_TOO_LONG.  The failure is silent in the sense that nothing checks it -- the flag
       changed in RAM, the stack was told, the log said "no longer enforced", and the flash still held true.
       At the next power-on the arm read true back and enforced the list again, which is why a button press
       looked like it had worked and then undone itself.

       An old board may still have the 16-character key nowhere, but it may have "locked"; that is handled
       above.  This key has never been written successfully, so there is nothing to migrate. */
    gBtAllowlistEnabled = gBtGatePrefs.getBool("allowlist", true);
    gBtGatePrefs.end();
    ::printf("[bt] from flash: new bluetooth connections %s, allowlist %s\n",
             gEnableNewBluetoothConnections ? "ENABLED" : "DISABLED",
             gBtAllowlistEnabled ? "enabled" : "disabled");
}

static void btGatesSave() {
    gBtGatePrefs.begin("remotes", false);
    /* Both writes checked, because the one that failed was the one nobody was looking at. */
    const bool okList = gBtGatePrefs.putBool("allowlist", gBtAllowlistEnabled);
    const bool okConn = gBtGatePrefs.putBool("newConnections", gEnableNewBluetoothConnections);
    if (!okList || !okConn) {
        ::printf("[bt] WARNING: the gates could not be saved -- allowlist %s, connections %s. "
                 "The arm will boot with the OLD values.\n",
                 okList ? "saved" : "FAILED", okConn ? "saved" : "FAILED");
    }
    gBtGatePrefs.end();
}

/// Push the arm's own record of who may drive it onto the stack's list.
///
/// There are two lists and they are not the same list.  gRemotes[] in the "remotes" namespace is this arm's
/// record -- what the page shows, what survives a power cut, what the operator pressed Allow to add.  The
/// stack has its own, and uni_bt_allowlist_is_allowed_addr() consults THE STACK's, not ours.  Nothing pushed
/// ours onto theirs at boot: add_addr() was called from exactly one place, the Allow button.
///
/// So on a board that had never had Allow pressed, the stack's list was empty while the page said ENFORCED
/// and the arm admitted nobody -- including the pad that was paired to it.  And on a board where pads had
/// paired themselves, the stack's list held addresses our record did not, which is how a pad could be
/// admitted while the page said it was not on the list.
///
/// This does not call uni_bt_allowlist_init().  That one CLEARS the stored addresses; add_addr() appends.
/* Defined in web_interface.h, where gRemotes[] and remotesLoad() live.  setup() is above that include, so
   all that can be said here is that it exists -- the same way webDoorRestore() is reached. */
void btRemotesPushToStack();

/* How many remotes this arm has on record.  Defined in web_interface.h, where the list lives; setup() is
   above that include, so all that can be said here is that it exists.  It is asked because a board with
   nothing on record and no new connections welcomed has no way to be reached at all. */
int  btRemoteCount();

void linkWifiBootSave();   /* defined in link_transport.h, which is included below this one */

/* Are we in the configuration from which there is no way back?

   The wifi comes up by exactly two paths: the flag, or a press of up or down -- and the press needs a pad
   that is already connected.  So a board with no recorded remote and new connections refused has no pad that
   could ever reach it, no press can bring the radio up, and the only way to change any of it is to reflash.

   Enforcement on an empty record is the same case rather than a separate one: an enforced empty list admits
   nobody, and the record IS what btRemotesPushToStack() puts on the stack.

   This is asked at boot and after every setting that could cause it.  It SAVES, and the save is guarded by
   the flag it is about to change -- so it cannot run twice, and cannot run in a loop.  Flash writes are
   finite and an unexpected boot loop is exactly where they would be spent. */
bool areWeInALockedOutOfWifiConfiguration() {
    const bool couldEverConnect = gEnableNewBluetoothConnections || (btRemoteCount() > 0);
    return !StartWifiOnBoot && !couldEverConnect;
}

/* Called after a setting changes.  Turns the flag on and writes it once; says nothing when there is nothing
   to say, because a line printed on every boot that finds nothing wrong is a line nobody reads. */
void btLockoutGuard() {
    if (!areWeInALockedOutOfWifiConfiguration()) return;
    if (StartWifiOnBoot) return;          /* already turned on: no second write */
    StartWifiOnBoot = true;
    linkWifiBootSave();
    ::printf("[link] this board had no way in without the radio -- wifi at power-on is now ON so the "
             "settings can still be reached\n");
}


/// Put both stored wishes on the stack.
///
/// The allowlist call is the one that makes the saved list mean anything: uni_bt_allowlist_is_allowed_addr
/// returns TRUE for every address while the enforcement flag is off, and that flag lives in .bss, which is
/// zero at power-on.  Nothing turning it on is how an arm ended up accepting any pad that could pair.
///
/// The report says what the flag was and what it is, because a setting that changes silently is the one that
/// takes four logs to find.
static void btGateApply() {
    const bool was = uni_bt_allowlist_is_enabled();
    uni_bt_allowlist_set_enabled(gBtAllowlistEnabled);
    const bool now = uni_bt_allowlist_is_enabled();

    /* Only when the flag actually moved.  A setting that reports its own non-changes is a setting nobody
       can read: two identical lines a second apart at every power-on buried the one that mattered. */
    if (was == now) return;

    const bd_addr_t* list = nullptr;
    int total = 0;
    uni_bt_allowlist_get_all(&list, &total);
    ::printf("[bt] allowlist %s -> %s, holding %d address(es)\n",
             was ? "enabled" : "disabled", now ? "enabled" : "disabled", total);
    if (gBtAllowlistEnabled && total == 0) {
        ::printf("[bt]   the allowlist is enabled and EMPTY -- no controller will be accepted until one is added\n");
    }
}