/****************************************************************************
Original DS3 support by Marcelo Lorenzati mlorenzati@gmail.com
LEDs, rumble support + additional fixes by Ricardo Quesada

Technical info taken from:
https://github.com/torvalds/linux/blob/master/drivers/hid/hid-sony.c
https://github.com/libretro/RetroArch/blob/5166eebcaf82ad784fe4856791880014d78807bd/input/common/hid/device_ds3.c#L180
http://wiki.ros.org/ps3joy
https://github.com/ros-drivers/joystick_drivers/blob/master/ps3joy/scripts/ps3joy_node.py
https://github.com/felis/USB_Host_Shield_2.0/wiki/PS3-Information#Bluetooth
https://github.com/jvpernis/esp32-ps3

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
****************************************************************************/

#include "parser/uni_hid_parser_ds3.h"
/*  COPIED WITH esp32robot.ino -- the two are one unit.  This file defines the globals the sketch
    prints: ds3_shoulder_*, ds3_raw_*, ds3_calls_*, ds3_reject, ds3_raw_dump, ds3_pad_mac, ds3_conn_state,
    ds3_conn_protocol.  A newer .ino against an older copy of this file does not compile -- the link fails
    with "undefined reference to ds3_pad_mac" and similar -- which is the whole of that error.  */

#include <string.h>

#include "controller/uni_controller.h"
#include "hid_usage.h"
#include "uni_config.h"
#include "uni_hid_device.h"
#include "uni_log.h"

static const uint16_t DUALSHOCK3_VID = 0x054c;  // Sony
static const uint16_t DUALSHOCK3_PID = 0x0268;  // DualShock 3
// static const uint16_t PS3NAV_PID = 0x042f;      // PS3 Navigation Controller

// Required steps to determine what kind of extensions are supported.
typedef enum ds3_fsm {
    DS3_FSM_0,                    // Uninitialized
    DS3_FSM_REQUIRES_LED_UPDATE,  // Requires LED to be updated
    DS3_FSM_LED_UPDATED,          // LED updated
} ds3_fsm_t;

typedef enum {
    DS3_STATE_RUMBLE_DISABLED,
    DS3_STATE_RUMBLE_DELAYED,
    DS3_STATE_RUMBLE_IN_PROGRESS,
} ds3_state_rumble_t;

// ds3_instance_t represents data used by the DS3 driver instance.
typedef struct ds3_instance_s {
    ds3_fsm_t state;
    uint8_t player_leds;  // bitmap of LEDs
    bool clone_controller;

    btstack_timer_source_t rumble_timer_duration;
    btstack_timer_source_t rumble_timer_delayed_start;
    ds3_state_rumble_t rumble_state;

    // Used by delayed start
    uint16_t rumble_weak_magnitude;
    uint16_t rumble_strong_magnitude;
    uint16_t rumble_duration_ms;
} ds3_instance_t;
_Static_assert(sizeof(ds3_instance_t) < HID_DEVICE_MAX_PARSER_DATA, "DS3 instance too big");

// As defined here:
// https://github.com/ros-drivers/joystick_drivers/blob/52e8fcfb5619382a04756207b228fbc569f9a3ca/ps3joy/scripts/ps3joy_node.py#L276
/* L1 and R1 pressure.  This file already reads those two bytes out of the report -- they are fields
   of ds3_input_report_t, right after brake and throttle -- and the stock parser passes brake and
   throttle on and drops these two.  uni_gamepad_t has no fields for them and Controller::_data is
   private, so they are kept here instead.  Scaled by 4 exactly as brake and throttle are. */
int32_t ds3_shoulder_l1 = 0;
int32_t ds3_shoulder_r1 = 0;
int      ds3_shoulder_patch = 0;

/* What the pad actually put in the report, byte for byte, so the sketch can say what arrived rather
   than what the library decided to report.  These are the raw bytes, 0..255, not the scaled values. */
uint8_t  ds3_raw_brake = 0;      /* L2 pressure */
uint8_t  ds3_raw_throttle = 0;   /* R2 pressure */
uint8_t  ds3_raw_l1 = 0;
uint8_t  ds3_raw_r1 = 0;
uint8_t  ds3_raw_buttons[3] = {0, 0, 0};
uint8_t  ds3_raw_sticks[4] = {0, 0, 0, 0};   /* x, y, rx, ry, 128 is centre */
uint8_t  ds3_raw_dpad[4] = {0, 0, 0, 0};     /* up, right, down, left */

/* Does this pad have pressure sensors behind L1 R1 L2 R2, or are they on or off?  Both are measurable
   from the bytes: a sensor produces values strictly between the two ends, an on/off button never does.
   The sketch decides from these instead of guessing from the model name alone. */
uint8_t  ds3_pressure_seen_mid = 0;    /* a pressure byte took a value other than 0 or 255 */
uint8_t  ds3_pressure_seen_step = 0;   /* a pressure byte went from 0 straight to 255, or back */
uint16_t ds3_last_len = 0;
uint32_t ds3_report_count = 0;   /* every report that reaches this function, accepted or not */

/* Provenance.  The counter used to be incremented at the end of this function, after the two checks
   that return early, so a report that arrived and was refused looked exactly like a report that never
   arrived.  Both left the count at zero and both were indistinguishable in the log.

   ds3_reject says which check turned it away, and ds3_raw_dump keeps the bytes as they arrived so the
   sketch can print what the pad actually sent.  Nothing is printed here: this runs on the Bluetooth
   task, and printing from there crashed the board before. */
uint8_t  ds3_reject = 0;         /* 0 accepted, 1 too short, 2 unexpected report_id */
uint8_t  ds3_raw_dump[64];
uint16_t ds3_dump_len = 0;
uint32_t ds3_reject_count = 0;

/* Which of these six functions BluePad32 actually calls.  The last log showed reports staying at 0 while
   BluePad32 plainly received reports -- l2() went true on a press -- so the question became whether this
   parser is invoked at all.  A counter per entry point turns that into a number: all zero means BluePad32
   never comes here, and the reports are decoded somewhere else entirely. */
uint32_t ds3_calls_setup = 0;
uint32_t ds3_calls_init = 0;
uint32_t ds3_calls_parse = 0;
uint32_t ds3_calls_leds = 0;
uint32_t ds3_calls_rumble = 0;
uint32_t ds3_calls_name = 0;

/* The name BluePad32 offered this matcher, and the ids it carries. */
char     ds3_name_seen[64];
uint16_t ds3_vid = 0;
uint16_t ds3_pid = 0;
uint32_t ds3_cod = 0;
uint8_t  ds3_name_result = 255;   /* 0 refused, 1 claimed */
uint8_t  ds3_forced = 0;          /* 1: claimed by the extra list above, not by the Sony name */
char     ds3_pad_mac[18];         /* the address of the pad this matcher was offered */
uint8_t  ds3_conn_state = 0;      /* where in the connection sequence that was */
uint8_t  ds3_conn_protocol = 0;   /* BR/EDR or BLE */
uint8_t  ds3_dump_id = 0;        /* the report_id byte as it arrived */

typedef struct __attribute((packed)) {
    uint8_t transation_type;  // 0x52
    uint8_t report_id;        // 0x01
    uint8_t padding0;
    uint8_t motor_right_duration;  // 0xff == forever
    uint8_t motor_right_enabled;   // 0 or 1
    uint8_t motor_left_duration;   // 0xff == forever
    uint8_t motor_left_force;      // 0-255
    uint8_t padding1[4];
    uint8_t player_leds;
    uint8_t led4[5];  // 0xff, 0x27, 0x10, 0x00, 0x32,
    uint8_t led3[5];  // ditto above
    uint8_t led2[5];  // ditto above
    uint8_t led1[5];  // ditto above
    uint8_t reserved[5];
} ds3_output_report_t;

typedef struct __attribute((packed)) {
    uint8_t report_id;
    uint8_t unk0;

    // Dpad, main buttons, misc buttons
    uint8_t buttons[3];

    uint8_t unk1;

    // Axis
    uint8_t x, y;  // 0-255, 128-middle
    uint8_t rx, ry;

    uint8_t unk2[4];

    // All these buttons have "pressure", a value that goes from 0 - 255

    uint8_t dpad_up;     // 0-255
    uint8_t dpad_right;  // 0-255
    uint8_t dpad_down;   // 0-255
    uint8_t dpad_left;   // 0-255

    uint8_t brake;     // l2
    uint8_t throttle;  // r2
    uint8_t l1;
    uint8_t r1;

    uint8_t north;  // triangle
    uint8_t east;   // circle
    uint8_t south;  // cross
    uint8_t west;   // square

    // Don't care about the following values, added for completeness.

    uint8_t unk3[3];

    uint8_t charge;  // charging status ? 02 = charge, 03 = normal
    uint8_t battery_status;
    uint8_t connection;  // connection type

    uint8_t unk4[9];

    uint16_t accel_x;
    uint16_t accel_y;
    uint16_t accel_z;
    uint16_t gyro_x;
} ds3_input_report_t;

static ds3_instance_t* get_ds3_instance(uni_hid_device_t* d);
static void ds3_update_led(uni_hid_device_t* d, uint8_t player_leds);
static void ds3_send_output_report(uni_hid_device_t* d, ds3_output_report_t* out);
static void on_ds3_set_rumble_on(btstack_timer_source_t* ts);
static void on_ds3_set_rumble_off(btstack_timer_source_t* ts);
static void ds3_stop_rumble_now(uni_hid_device_t* d);
static void ds3_play_dual_rumble_now(uni_hid_device_t* d,
                                     uint16_t duration_ms,
                                     uint8_t weak_magnitude,
                                     uint8_t strong_magnitude);

void uni_hid_parser_ds3_init_report(uni_hid_device_t* d) {
    ds3_calls_init++;
    uni_controller_t* ctl = &d->controller;
    memset(ctl, 0, sizeof(*ctl));

    ctl->klass = UNI_CONTROLLER_CLASS_GAMEPAD;
}

void uni_hid_parser_ds3_parse_input_report(uni_hid_device_t* d, const uint8_t* report, uint16_t len) {
    ds3_calls_parse++;
    ds3_instance_t* ins = get_ds3_instance(d);
    if (ins->state == DS3_FSM_REQUIRES_LED_UPDATE) {
        ds3_update_led(d, ins->player_leds);
    }

    // Report len should be 49, at least in DS3. Not sure whether clones or older
    // sixaxis version report the same length. To be safe, only query about the
    // data that is going to be used.
    /* Count and copy first, so that a refused report is visible instead of invisible. */
    ds3_report_count++;
    ds3_last_len = len;
    {
        uint16_t n = len < sizeof(ds3_raw_dump) ? len : (uint16_t)sizeof(ds3_raw_dump);
        memcpy(ds3_raw_dump, report, n);
        ds3_dump_len = n;
        ds3_dump_id = n > 0 ? report[0] : 0;
    }

    if (len < 30) {
        ds3_reject = 1;
        ds3_reject_count++;
        loge("ds3: Invalid report length, got: %d\n want: >= 29", len);
        return;
    }

    ds3_input_report_t* r = (ds3_input_report_t*)report;

    if (r->report_id != 0x01) {
        ds3_reject = 2;
        ds3_reject_count++;
        loge("ds3: Unexpected report_id, got: 0x%02x, want: 0x01\n", r->report_id);
        return;
    }

    ds3_reject = 0;

    uni_controller_t* ctl = &d->controller;

    // Axis
    ctl->gamepad.axis_x = (r->x - 127) * 4;
    ctl->gamepad.axis_y = (r->y - 127) * 4;
    ctl->gamepad.axis_rx = (r->rx - 127) * 4;
    ctl->gamepad.axis_ry = (r->ry - 127) * 4;

    // Brake & throttle
    ctl->gamepad.brake = r->brake * 4;
    ctl->gamepad.throttle = r->throttle * 4;

    // The two the stock parser drops.
    ds3_shoulder_l1 = (int32_t)r->l1 * 4;
    ds3_shoulder_r1 = (int32_t)r->r1 * 4;
    ds3_shoulder_patch = 1;

    /* Keep the bytes as they arrived. */
    ds3_raw_brake = r->brake;
    ds3_raw_throttle = r->throttle;
    ds3_raw_l1 = r->l1;
    ds3_raw_r1 = r->r1;
    ds3_raw_buttons[0] = r->buttons[0];
    ds3_raw_buttons[1] = r->buttons[1];
    ds3_raw_buttons[2] = r->buttons[2];
    ds3_raw_sticks[0] = r->x;
    ds3_raw_sticks[1] = r->y;
    ds3_raw_sticks[2] = r->rx;
    ds3_raw_sticks[3] = r->ry;
    /* Watch the four pressure bytes for a sensor. */
    {
        uint8_t cur[4] = {r->brake, r->throttle, r->l1, r->r1};
        static uint8_t prev[4] = {0, 0, 0, 0};
        for (int i = 0; i < 4; i++) {
            if (cur[i] != 0 && cur[i] != 255) ds3_pressure_seen_mid = 1;
            if ((cur[i] == 0 && prev[i] == 255) || (cur[i] == 255 && prev[i] == 0))
                ds3_pressure_seen_step = 1;
            prev[i] = cur[i];
        }
    }

    ds3_raw_dpad[0] = r->dpad_up;
    ds3_raw_dpad[1] = r->dpad_right;
    ds3_raw_dpad[2] = r->dpad_down;
    ds3_raw_dpad[3] = r->dpad_left;
    ds3_last_len = len;
    ds3_report_count++;

    // Battery values:
    //   0x01 : Shutdown
    //   0x02 : Dying
    //   0x03 : Low
    //   0x04 : High
    //   0x05 : Full
    //   0xEE : Charging
    switch (r->battery_status) {
        case 1:
            ctl->battery = 0;
            break;
        case 2:
            ctl->battery = 64;
            break;
        case 3:
            ctl->battery = 128;
            break;
        case 4:
            ctl->battery = 192;
            break;
        case 5:
        case 0xEE:
            // Report charging same as full
            ctl->battery = 255;
            break;
        default:
            logi("DS3: Battery status not supported: %d\n", r->battery_status);
    }

    // Buttons
    if (r->buttons[0] & 0x01)
        ctl->gamepad.misc_buttons |= MISC_BUTTON_SELECT;  // Select
    if (r->buttons[0] & 0x02)
        ctl->gamepad.buttons |= BUTTON_THUMB_L;  // Thumb L
    if (r->buttons[0] & 0x04)
        ctl->gamepad.buttons |= BUTTON_THUMB_R;  // Thumb R
    if (r->buttons[0] & 0x08)
        ctl->gamepad.misc_buttons |= MISC_BUTTON_START;  // Start
    if (r->buttons[0] & 0x10)
        ctl->gamepad.dpad |= DPAD_UP;  // Dpad up
    if (r->buttons[0] & 0x20)
        ctl->gamepad.dpad |= DPAD_RIGHT;  // Dpad right
    if (r->buttons[0] & 0x40)
        ctl->gamepad.dpad |= DPAD_DOWN;  // Dpad down
    if (r->buttons[0] & 0x80)
        ctl->gamepad.dpad |= DPAD_LEFT;  // Dpad left
    if (r->buttons[1] & 0x01)
        ctl->gamepad.buttons |= BUTTON_TRIGGER_L;  // L2
    if (r->buttons[1] & 0x02)
        ctl->gamepad.buttons |= BUTTON_TRIGGER_R;  // R2
    if (r->buttons[1] & 0x04)
        ctl->gamepad.buttons |= BUTTON_SHOULDER_L;  // L1
    if (r->buttons[1] & 0x08)
        ctl->gamepad.buttons |= BUTTON_SHOULDER_R;  // R1
    if (r->buttons[1] & 0x10)
        ctl->gamepad.buttons |= BUTTON_Y;  // West
    if (r->buttons[1] & 0x20)
        ctl->gamepad.buttons |= BUTTON_B;  // South
    if (r->buttons[1] & 0x40)
        ctl->gamepad.buttons |= BUTTON_A;  // East
    if (r->buttons[1] & 0x80)
        ctl->gamepad.buttons |= BUTTON_X;  // North
    if (r->buttons[2] & 0x01)
        ctl->gamepad.misc_buttons |= MISC_BUTTON_SYSTEM;  // PS
}

void uni_hid_parser_ds3_set_player_leds(uni_hid_device_t* d, uint8_t leds) {
    ds3_calls_leds++;
    ds3_instance_t* ins = get_ds3_instance(d);
    // Always update instance value. It could be used by rumble.
    ins->player_leds = leds;

    // It seems that if a LED update is sent before the "request stream report",
    // then the stream report is ignored.
    // Update LED after stream report is set.
    if (ins->state <= DS3_FSM_REQUIRES_LED_UPDATE) {
        ins->state = DS3_FSM_REQUIRES_LED_UPDATE;
        return;
    }
    ds3_update_led(d, leds);
}

void uni_hid_parser_ds3_play_dual_rumble(struct uni_hid_device_s* d,
                                         uint16_t start_delay_ms,
                                         uint16_t duration_ms,
                                         uint8_t weak_magnitude,
                                         uint8_t strong_magnitude) {
    ds3_calls_rumble++;
    if (d == NULL) {
        loge("DS3: Invalid device\n");
        return;
    }

    ds3_instance_t* ins = get_ds3_instance(d);
    switch (ins->rumble_state) {
        case DS3_STATE_RUMBLE_DELAYED:
            btstack_run_loop_remove_timer(&ins->rumble_timer_delayed_start);
            break;
        case DS3_STATE_RUMBLE_IN_PROGRESS:
            btstack_run_loop_remove_timer(&ins->rumble_timer_duration);
            break;
        default:
            // Do nothing
            break;
    }

    if (start_delay_ms == 0) {
        ds3_play_dual_rumble_now(d, duration_ms, weak_magnitude, strong_magnitude);
    } else {
        // Set timer to have a delayed start
        ins->rumble_timer_delayed_start.process = &on_ds3_set_rumble_on;
        ins->rumble_timer_delayed_start.context = d;
        ins->rumble_state = DS3_STATE_RUMBLE_DELAYED;
        ins->rumble_duration_ms = duration_ms;
        ins->rumble_strong_magnitude = strong_magnitude;
        ins->rumble_weak_magnitude = weak_magnitude;

        btstack_run_loop_set_timer(&ins->rumble_timer_delayed_start, start_delay_ms);
        btstack_run_loop_add_timer(&ins->rumble_timer_delayed_start);
    }
}

void uni_hid_parser_ds3_setup(struct uni_hid_device_s* d) {
    ds3_calls_setup++;
    // Dual Shock 3 Sixasis requires a magic packet to be sent in order to enable reports. Taken from:
    // https://github.com/torvalds/linux/blob/1d1df41c5a33359a00e919d54eaebfb789711fdc/drivers/hid/hid-sony.c#L1684
    static uint8_t sixaxisEnableReports[] = {(HID_MESSAGE_TYPE_SET_REPORT << 4) | HID_REPORT_TYPE_FEATURE,
                                             0xf4,  // Report ID
                                             0x42,
                                             0x03,
                                             0x00,
                                             0x00};
    uni_hid_device_send_ctrl_report(d, (uint8_t*)&sixaxisEnableReports, sizeof(sixaxisEnableReports));

    // TODO: should set "ready_complete" once we receive an ack from DS3 regarding report id 0xf4 (???)
    uni_hid_device_set_ready_complete(d);
}

/* Names that are a PS3 pad in everything but the name it answers with.  The pad under test announces
   itself as "Pro Controller" while being a PS3 clone, and BluePad32 picks a parser from the first name
   that claims it, so this list is what keeps it out of the Switch parser. */
/* OFF, and it answered its own question.  With it on, BluePad32 decoded this pad as a DualShock 3 --
   model=33 -- the DS3 parser ran on it and refused every report, all 12 bytes long:

       3f 00 00 08 00 80 00 80 00 80 00 80

   0x3f is SWITCH_INPUT_BUTTON_EVENT in uni_hid_parser_switch.c, and those twelve bytes are that report
   field for field: report_id, three button bytes, hat, then the four axes as lsb/msb pairs at 0x0080.
   The DS3 report is 49 bytes and asks for 30, so this pad was never a DualShock 3 on the wire whatever
   its label says, and no code turns a Switch report into a DS3 report.

   It also broke the connection: the pad stopped coming up as player 1 with LEDs 2 and 3 lit, because
   BluePad32 was answering it with DS3 LED and rumble commands it does not answer.  Setting this to 0
   gives the arm back.

   It stays here, off, because it is the experiment that produced the answer -- set it to 1 to run it
   again on a pad that does claim to be a PS3 one. */
#define DS3_CLAIM_PRO_CONTROLLER 0

static const char* const k_ds3_also_claims[] = {
    "Pro Controller",
};

static bool ds3_name_is_also_claimed(const char* name) {
    if (!name) return false;
    for (unsigned i = 0; i < sizeof(k_ds3_also_claims) / sizeof(k_ds3_also_claims[0]); i++) {
        if (strcmp(name, k_ds3_also_claims[i]) == 0) return true;
    }
    return false;
}

bool uni_hid_parser_ds3_does_name_match(struct uni_hid_device_s* d, const char* name) {
    ds3_calls_name++;

    /* The third log answered where the reports go: name=2 with setup, init and parse all at zero, and
       BluePad32 calling the pad model 38, "[Switch Pro]".  So this matcher is reached and the pad is
       decoded by another parser.  What decides that is the name BluePad32 hands us and the vendor and
       product id it has for the device, and both are readable here -- this function is the last place
       before the choice that sees them. */
    ds3_name_seen[0] = 0;
    if (name) {
        uint16_t n = 0;
        while (name[n] && n < sizeof(ds3_name_seen) - 1) { ds3_name_seen[n] = name[n]; n++; }
        ds3_name_seen[n] = 0;
    }
    if (d) {
        ds3_vid = d->vendor_id;
        ds3_pid = d->product_id;
        ds3_cod = d->cod;
        /* Which physical pad this is.  The name is not enough to tell two pads apart when both are clones,
           and the address is: the clone investigated earlier in this project is 81:26:05:23:3E:DB and the
           genuine Sixaxis is 00:19:C1:3C:29:61.  If the address changes with a mode combination, the pad
           re-announces itself; if it does not, the combination changed nothing. */
        bd_addr_t addr;
        uni_bt_conn_get_address(&d->conn, addr);
        for (int i = 0; i < 6; i++) {
            ds3_pad_mac[i * 3 + 0] = "0123456789abcdef"[(addr[i] >> 4) & 0x0f];
            ds3_pad_mac[i * 3 + 1] = "0123456789abcdef"[addr[i] & 0x0f];
            ds3_pad_mac[i * 3 + 2] = i < 5 ? ':' : 0;
        }
        ds3_pad_mac[17] = 0;
        ds3_conn_state = (uint8_t)d->conn.state;
        ds3_conn_protocol = (uint8_t)d->conn.protocol;
    }

    // Matching names like:
    // - "PLAYSTATION(R)3 Controller"
    // - "PLAYSTATION(R)3Conteroller-PANHAI"
    // - "PLAYSTATION(R)3Controller-ghic"
    // - "Navigation Controller"
    uint16_t product_id = DUALSHOCK3_PID;
    if (strcmp("Navigation Controller", name) == 0) {
        // Should report this product id but need to update uni_hid_device_vendors.h
        // product_id = PS3NAV_PID;
    } else if (strncmp("PLAYSTATION(R)3", name, 15) == 0) {
        if (strcmp("PLAYSTATION(R)3 Controller", name) != 0) {
            ds3_instance_t* ins = get_ds3_instance(d);
            ins->clone_controller = true;
        }
    } else if (DS3_CLAIM_PRO_CONTROLLER && ds3_name_is_also_claimed(name)) {
        /* A PS3 clone that answers "Pro Controller" over Bluetooth.  BluePad32 offers each pre-SDP
           matcher the name and takes the first claim, so refusing this name sends a PS3 pad to the Switch
           parser, where brake and throttle are never assigned and the four buttons are button bits with
           no pressure behind them.  It is claimed here, with the Sony ids, so the type lookup that
           follows lands on the DS3 parser instead.

           If the pad is not a DS3 after all, its reports do not parse: the length and id checks refuse
           them, ds3_reject and ds3_reject_count say so, and the raw dump shows what arrived.  A wrong
           claim is therefore a measurement, not a silent misread. */
        ds3_instance_t* ins = get_ds3_instance(d);
        ins->clone_controller = true;
        ds3_forced = 1;
    } else {
        ds3_name_result = 0;
        return false;
    }
    // Fake PID/VID
    uni_hid_device_set_vendor_id(d, DUALSHOCK3_VID);
    uni_hid_device_set_product_id(d, product_id);
    ds3_name_result = 1;
    return true;
}

//
// Helpers
//
static ds3_instance_t* get_ds3_instance(uni_hid_device_t* d) {
    return (ds3_instance_t*)&d->parser_data[0];
}

static void ds3_update_led(uni_hid_device_t* d, uint8_t player_leds) {
    ds3_instance_t* ins = get_ds3_instance(d);
    ins->state = DS3_FSM_LED_UPDATED;

    ds3_output_report_t out = {0};

    // LED cmd. LED1==2, LED2==4, etc...
    out.player_leds = player_leds << 1;

    ds3_send_output_report(d, &out);
}

static void ds3_stop_rumble_now(uni_hid_device_t* d) {
    ds3_instance_t* ins = get_ds3_instance(d);

    // No need to protect it with a mutex since it runs in the same main thread
    assert(ins->rumble_state == DS3_STATE_RUMBLE_IN_PROGRESS);
    ins->rumble_state = DS3_STATE_RUMBLE_DISABLED;

    ds3_output_report_t out = {0};

    // Don't overwrite Player LEDs
    // LED cmd. LED1==2, LED2==4, etc...
    out.player_leds = ins->player_leds << 1;

    ds3_send_output_report(d, &out);
}

static void ds3_play_dual_rumble_now(uni_hid_device_t* d,
                                     uint16_t duration_ms,
                                     uint8_t weak_magnitude,
                                     uint8_t strong_magnitude) {
    ds3_instance_t* ins = get_ds3_instance(d);

    if (duration_ms == 0) {
        if (ins->rumble_state == DS3_STATE_RUMBLE_IN_PROGRESS)
            ds3_stop_rumble_now(d);
        return;
    }

    ds3_output_report_t out = {0};

    // Spec says that 0xff is "forever", but depends on the devices.
    // Clones might work different.
    out.motor_right_duration = 0xff;
    out.motor_right_enabled = (weak_magnitude != 0);  // 0 or 1 only
    out.motor_left_duration = 0xff;
    out.motor_left_force = strong_magnitude;

    // Don't overwrite Player LEDs
    // LED cmd. LED1==2, LED2==4, etc...
    out.player_leds = ins->player_leds << 1;

    ds3_send_output_report(d, &out);

    // Set timer to turn off rumble
    ins->rumble_timer_duration.process = &on_ds3_set_rumble_off;
    ins->rumble_timer_duration.context = d;
    ins->rumble_state = DS3_STATE_RUMBLE_IN_PROGRESS;
    btstack_run_loop_set_timer(&ins->rumble_timer_duration, duration_ms);
    btstack_run_loop_add_timer(&ins->rumble_timer_duration);
}

static void on_ds3_set_rumble_off(btstack_timer_source_t* ts) {
    uni_hid_device_t* d = ts->context;
    ds3_stop_rumble_now(d);
}

static void on_ds3_set_rumble_on(btstack_timer_source_t* ts) {
    uni_hid_device_t* d = ts->context;
    ds3_instance_t* ins = get_ds3_instance(d);

    ds3_play_dual_rumble_now(d, ins->rumble_duration_ms, ins->rumble_weak_magnitude, ins->rumble_strong_magnitude);
}

static void ds3_send_output_report(uni_hid_device_t* d, ds3_output_report_t* out) {
    out->transation_type = 0x52;  // SET_REPORT output
    out->report_id = 0x01;

    // Default LEDs configuration.
    static const uint8_t leds[] = {
        0xff, 0x27, 0x10, 0x00, 0x32,  // Led4
        0xff, 0x27, 0x10, 0x00, 0x32,  // Led3
        0xff, 0x27, 0x10, 0x00, 0x32,  // Led2
        0xff, 0x27, 0x10, 0x00, 0x32,  // Led1
    };
    memcpy(&out->led4, leds, sizeof(leds));

    ds3_instance_t* ins = get_ds3_instance(d);
    // Sony PS3 controllers expect the report on the control channel
    uni_hid_device_send_ctrl_report(d, (uint8_t*)out, sizeof(*out));
    if (ins->clone_controller) {
        // Clone controllers expect the report on the interrupt channel
        uni_hid_device_send_intr_report(d, (uint8_t*)out, sizeof(*out));
    }
}
