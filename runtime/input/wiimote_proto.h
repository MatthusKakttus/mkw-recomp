// The Wii Remote (Wiimote) and its MotionPlus: the Bluetooth HID protocol of the remote as a Mayflash DolphinBar
// (mode 4) or a Windows driver's device passes it on as USB HID, and the maths of its sensors. Pure C, no platform
// headers, so tests/t_wiimote.c checks it on any machine; wiimote.c is the session that turns it into a virtual SDL
// gamepad (wiimote.h) and wiimote_hid.c the transport that finds the devices.
//
// Where it comes from: written from the Wiibrew wiki's reverse engineering (the pages "Wiimote",
// "Wiimote/Extension Controllers" and "…/Wii Motion Plus", retrieved 03/12/2026) and from SDL's Wii driver
// (libsdl-org/SDL, src/joystick/hidapi/SDL_hidapi_wii.c in main, zlib): the report framing, the accelerometer's low
// bits hidden in the button bytes, the MotionPlus bit layout, its 8192-count centre and the sensor frames. None of
// the code is copied; the constants and bit layouts are the protocol's own, and both sources are named in
// docs/project/research.md#sources. Wiibrew's MotionPlus calibration block at 0xA60020 does not fit its own
// documented formula on the samples the page itself shows, so the gyro takes the wiki's worked example instead: a
// fixed 13.768 counts per degree per second at the slow scale (8192 counts = 595 deg/s, the ADXL's 1.35 V reference
// over the gyro's 2.27 mV/deg/s), 2000/440 of that at the fast scale, and a zero learned while the remote lies still,
// which the wiki recommends ("it is best to calibrate for a few seconds every time you start"). SDL divides by 18.62
// counts instead (440 deg/s at 8192); with its factor the same turn reads 1.35 times as fast. The scale is the one
// number no document agrees on: a real turn measured against these constants will tell.
//
// Frames. The remote's own axes (its accelerometer's): x across its face pointing LEFT, y along its body toward the
// BACK (the battery end), z out of its face — lying flat, face up, z reads +1 G (Wiibrew's diagram; SDL's driver
// permutes the same three into its standard axes as (-x, z, y), which fixes them). The MotionPlus reports rates
// about those same axes: its "pitch" channel about x, its "roll" about y, its "yaw" about z (the composition of
// SDL's HandleMotionPlusData with its accel permutation). A player holds the remote either like a wheel, face up,
// front (the IR window) to the LEFT so the D-pad falls under the left thumb — the Wii Wheel grip, Mario Kart Wii's —
// or like a pointer, front toward the screen. The maps below turn the remote's readings into the Switch controller
// frame of motion_fusion.c (x right, y toward the top edge, z out of the face, acceleration as gravity reads:
// lying flat face up, z = -1 G). In the wheel grip the remote's own y (its length) becomes the steering axle, which
// is the Switch frame's y: turning the wheel reads, in the Switch frame, exactly what a Pro Controller tilted the
// same way reads.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ---- the device

enum { WM_VENDOR_ID = 0x057E, WM_PID_REMOTE = 0x0306, WM_PID_REMOTE_TR = 0x0330 };   // 0x0306: the remote's own, which the DolphinBar carries; 0x0330: the Remote Plus
enum { WM_REPORT_MAX = 22 };   // every input and output report, as the HID interface sizes them

// Output reports (the first byte of each; the first payload byte of every one carries the rumble bit)
enum { WM_OUT_RUMBLE = 0x10, WM_OUT_LEDS = 0x11, WM_OUT_MODE = 0x12, WM_OUT_STATUS = 0x15, WM_OUT_WRITE = 0x16,
       WM_OUT_READ = 0x17 };
// Input reports
enum { WM_IN_STATUS = 0x20, WM_IN_READ = 0x21, WM_IN_ACK = 0x22, WM_IN_BUTTONS = 0x30, WM_IN_ACC = 0x31,
       WM_IN_ACC_EXT = 0x35 };
enum { WM_F_RUMBLE = 0x01, WM_F_CONTINUOUS = 0x04, WM_F_REGISTERS = 0x04 };   // first payload byte: rumble; 0x12's continuous; 0x16/0x17's address space
// 0x11's payload: the player LEDs (the Wii's own order), and the rumble bit that rides along
enum { WM_LED_1 = 0x10, WM_LED_2 = 0x20, WM_LED_3 = 0x40, WM_LED_4 = 0x80 };
// The registers (Wiibrew: the extension's own at 0xA4xxxx, the MotionPlus's at 0xA6xxxx)
#define WM_A_EXT_INIT   0xA400F0u   // write 0x55: initialises the extension (and deactivates an active MotionPlus)
#define WM_A_EXT_ENC_OFF 0xA400FBu  // write 0x00: the new-way init that leaves the type bytes readable
#define WM_A_EXT_ID     0xA400FEu   // the extension type, 2 bytes (0x0005 with the MotionPlus' bit mask 0xF0FF)
#define WM_A_MP_INIT    0xA600F0u   // write 0x55: initialises the MotionPlus
#define WM_A_MP_ID      0xA600FEu   // 0x0005 once initialised: the MotionPlus, inactive; error 7 once activated
#define WM_A_ACC_CAL    0x000016u   // EEPROM: the accelerometer's 0 G and 1 G per axis, 10 bytes
enum { WM_MP_MODE_NONE = 0x00, WM_MP_MODE_STANDARD = 0x04, WM_MP_MODE_NUNCHUK = 0x05, WM_MP_MODE_GAMEPAD = 0x07 };

// The two bytes of an extension type at WM_A_EXT_ID / WM_A_MP_ID. Nothing inserted reads as error 7, not 0xFFFF.
enum { WM_ID_NUNCHUK = 0x0000, WM_ID_CLASSIC = 0x0101, WM_ID_MOTIONPLUS = 0x0005 };
#define WM_ID_MP_MASK 0xF0FF   // the high byte is the active MotionPlus mode (standard 0x04, nunchuk 0x05, gamepad 0x07)

// The buttons: the first two payload bytes of every input report, big endian; bits 5-7 of each are the
// accelerometer's low bits in report 0x31 and are masked off here. d is the whole report, its id first.
enum { WM_B_TWO = 0x0001, WM_B_ONE = 0x0002, WM_B_B = 0x0004, WM_B_A = 0x0008, WM_B_MINUS = 0x0010, WM_B_HOME = 0x0080,
       WM_B_LEFT = 0x0100, WM_B_RIGHT = 0x0200, WM_B_DOWN = 0x0400, WM_B_UP = 0x0800, WM_B_PLUS = 0x1000 };
static inline uint16_t wm_buttons(const uint8_t *d) {
    return (uint16_t)(((d[1] & 0x1F) << 8) | (d[2] & 0x9F));
}

// ---- the accelerometer

// Report 0x31's three bytes carry the top eight bits of each axis; the low bits travel in the button bytes (SDL's
// driver: X<1:0> in the first button byte's bits 5-4, Y<1> and Z<1> in the second's bits 5 and 6; Wiibrew's table
// says the same). X has ten bits, Y and Z nine, the missing low bit read as zero. d is the whole report: the raw
// 10-bit values come out.
static inline void wm_acc31(const uint8_t *d, int out[3]) {
    out[0] = (d[3] << 2) | (d[1] >> 5 & 0x03);
    out[1] = (d[4] << 2) | (d[2] >> 4 & 0x02);
    out[2] = (d[5] << 2) | (d[2] >> 5 & 0x02);
}
// Report 0x35's three bytes are eight bits of each axis: the same raw 10-bit values with the low bits zero
static inline void wm_acc35(const uint8_t *d, int out[3]) {
    out[0] = d[3] << 2, out[1] = d[4] << 2, out[2] = d[5] << 2;
}

// The remote's own calibration of its accelerometer, in EEPROM at WM_A_ACC_CAL (10 bytes: 0 G of x, y, z as 10-bit
// values with their low two bits packed in the fourth byte, 1 G the same, the motor/volume byte, a checksum). The
// block is stored twice (the second at WM_A_ACC_CAL2), and Nintendo's own libraries fall back to the second when
// the first's checksum is wrong (Wiibrew). Returns 0 and leaves c alone for a short block or a wrong checksum; 1 with
// the axis spans filled.
enum { WM_ACC_ZERO = 512, WM_ACC_SPAN = 100 };   // when no block reads: a zero mid-range and the span real remotes show
#define WM_A_ACC_CAL2  0x000020u   // the redundant second block, right after the first
typedef struct { float zero[3], one_g[3]; } wm_acc_cal;
static inline void wm_acc_cal_default(wm_acc_cal *c) {
    for (int i = 0; i < 3; i++) c->zero[i] = WM_ACC_ZERO, c->one_g[i] = WM_ACC_ZERO + WM_ACC_SPAN;
}
static inline int wm_acc_cal_parse(const uint8_t *d, size_t n, wm_acc_cal *c) {
    if (!d || n < 10 || !c) return 0;
    uint8_t sum = 0x55;
    for (size_t i = 0; i < 9; i++) sum += d[i];
    if (sum != d[9]) return 0;   // "all prior bytes plus 0x55" (Wiibrew); Nintendo's libraries demand it too
    wm_acc_cal v;
    for (int i = 0; i < 3; i++) {
        v.zero[i] = (float)((d[i] << 2) | (d[3] >> (4 - 2 * i) & 0x03));
        v.one_g[i] = (float)((d[4 + i] << 2) | (d[7] >> (4 - 2 * i) & 0x03));
        // A G's span, wider than first assumed: the ADXL330's datasheet says "+/-3g", which reads as 171 counts a G,
        // but the chips' real range is wider — this remote's own EEPROM says 94-98 and Wiibrew's example ~106-111
        // (measured 03-04/12/2026, DolphinBar). The window below takes all of that and still refuses garbage: an
        // unwritten EEPROM block reads a zero span, an inverted one a negative. Hardware run 1b steered nowhere
        // because the old [100, 250] window rejected this remote's 94-98 and the chip defaults closed the tilt gate.
        float span = v.one_g[i] - v.zero[i];
        if (span < 50.f || span > 400.f) return 0;
    }
    *c = v;
    return 1;
}
// Raw counts to G, as the chip reads them: a push, so lying flat face up z is +1 G (the Switch frame's gravity-read
// is the other way; the grip maps below do that flip)
static inline void wm_acc_g(const int raw[3], const wm_acc_cal *c, float out[3]) {
    for (int i = 0; i < 3; i++) out[i] = ((float)raw[i] - c->zero[i]) / (c->one_g[i] - c->zero[i]);
}

// ---- the MotionPlus

// Its six bytes in the extension room of report 0x35 (Wiibrew's bit table; SDL's driver the same). yaw, roll and
// pitch are 14-bit values centred near 8192 (about 8063 at rest); the slow bit of an axis is 1 at the slow scale,
// 0 at the fast one; byte 4's bit 0 says an extension is plugged into the MotionPlus' own port; byte 5's bit 1
// marks a MotionPlus frame in the interleaved modes and bit 0 a frame not to be trusted (a hotplug).
typedef struct { int yaw, roll, pitch; int slow[3], ext, ok; } wm_mp_frame;
static inline int wm_mp_parse(const uint8_t e[6], wm_mp_frame *f) {
    if (!e || !f) return 0;
    memset(f, 0, sizeof *f);
    if (e[5] & 0x01) return 0;   // invalid, often while the port settles
    f->yaw = e[0] | (e[3] & 0xFC) << 6;
    f->roll = e[1] | (e[4] & 0xFC) << 6;
    f->pitch = e[2] | (e[5] & 0xFC) << 6;
    f->slow[0] = e[3] & 0x02, f->slow[1] = e[4] & 0x02, f->slow[2] = e[3] & 0x01;
    f->ext = e[4] & 0x01, f->ok = 1;
    return 1;
}
// Counts to degrees per second: (raw - zero) at 13.768 counts a degree per second at the slow scale, at 2000/440 of
// that (the two ranges of the IDG-600 and the Epson yaw gyro) at the fast one. The rates are continuous across a
// mode flip (the same physical turn reads the same deg/s either side), so no latching of the mode is needed.
#define WM_MP_SLOW_CPD 13.768f
#define WM_MP_FAST_CPD (13.768f * 440.f / 2000.f)
#define WM_MP_REST 8063   // what the channels read at rest, before the learned zero takes over
static inline float wm_mp_dps(float counts, int slow) { return counts / (slow ? WM_MP_SLOW_CPD : WM_MP_FAST_CPD); }

// The gyro's zero, learned while the remote lies still (Wiibrew recommends it at every start; the calibration block
// it stores is not used — see the header). About a second of frames in which no channel moves more than 100 counts
// makes their mean the new zero, blended half into the old one; a mean further than 200 counts from WM_MP_REST is a
// slow turn, not rest, and is not taken. Like s2_rest in switch2_proto.h, for the same purpose.
enum { WM_REST_N = 64, WM_REST_SPREAD = 100, WM_REST_FAR = 200 };
typedef struct { int n, have; int32_t sum[3]; int lo[3], hi[3]; float zero[3]; } wm_rest;
static inline void wm_rest_start(wm_rest *r) {
    memset(r, 0, sizeof *r);
    for (int i = 0; i < 3; i++) r->zero[i] = WM_MP_REST;
}
static inline void wm_rest_update(wm_rest *r, const int raw[3]) {
    if (!r->n) for (int i = 0; i < 3; i++) { r->sum[i] = 0; r->lo[i] = r->hi[i] = raw[i]; }
    for (int i = 0; i < 3; i++) {
        r->sum[i] += raw[i];
        if (raw[i] < r->lo[i]) r->lo[i] = raw[i];
        if (raw[i] > r->hi[i]) r->hi[i] = raw[i];
        if (r->hi[i] - r->lo[i] > WM_REST_SPREAD) { r->n = 0; return; }   // moving: the window starts again
    }
    if (++r->n < WM_REST_N) return;
    r->n = 0;
    float m[3];
    for (int i = 0; i < 3; i++) {
        m[i] = (float)r->sum[i] / WM_REST_N;
        if (fabsf(m[i] - WM_MP_REST) > WM_REST_FAR) return;   // a slow turn: not rest
    }
    for (int i = 0; i < 3; i++) r->zero[i] = r->have ? 0.5f * r->zero[i] + 0.5f * m[i] : m[i];
    r->have = 1;
}

// ---- to the Switch controller frame

// Six signed channels, s2_motion's shape: 1-3 the accelerometer's x, y, z (a push, in G), 4-6 the rates about the
// remote's x, y and z axes (the MotionPlus' pitch, roll and yaw channels, rad/s). The outputs, in the order below,
// are the Switch frame's acceleration (as gravity reads, G), then its rotation rates (rad/s).
//
// The pointer grip (front toward the screen, face up): the remote's x points left, so the Switch frame's x (right)
// is -x, its y (forward, toward the screen) is -y (the remote's y points back at the player) and its z (out of the
// face) is z. The wheel grip is the pointer grip turned a quarter turn about up, the front to the left: the remote's
// y (its length, the steering axle) becomes the Switch frame's y, its x points at the player, and -x is the Switch
// frame's x (right); z stays out of the face.
static const int8_t wm_map_wheel[6] = {-2, 1, -3, 5, -4, 6};
static const int8_t wm_map_point[6] = {1, 2, -3, -4, -5, 6};
// The map of grip: "wheel" (the default, the Wii Wheel hold) or "point"; NULL when the name is neither
static inline const int8_t *wm_map_of(const char *grip) {
    if (!grip || strcmp(grip, "point")) return wm_map_wheel;
    return wm_map_point;
}
// Readings in the remote's frame to the Switch frame of motion_fusion.c: acceleration as gravity reads (G), rates
// in rad/s. push: the accelerometer's G as the chip reads them (a push); rot: the rates about the remote's x, y and
// z axes, rad/s (the MotionPlus' pitch, roll and yaw). The signs are in the map itself, s2_motion's way: a flat face
// up remote pushes +1 G out of its face, and the map turns that into the Switch frame's -1 G.
static inline void wm_motion(const int8_t map[6], const float push[3], const float rot[3], float acc[3], float gyro[3]) {
    for (int i = 0; i < 6; i++) {
        int c = map[i] < 0 ? -map[i] : map[i];
        float s = map[i] < 0 ? -1.f : 1.f;
        float v = s * (i < 3 ? push[c - 1] : rot[c - 4]);
        if (i < 3) acc[i] = v;
        else gyro[i - 3] = v;
    }
}

// ---- motion steering without a MotionPlus

// The accelerometer alone: the gravity direction, followed by a low-passed estimate whose derivative is the rate
// the six-axis sensor wants (rotation about gravity itself is invisible to the accelerometer; the six-axis sensor
// has no reference for it either, and MKW's steering reads the tilt, which this covers).
//
// Why a follower and not the raw derivative of two samples: the Wiimote's 10-bit gravity read quantises at about
// 0.3 degrees, and two samples 10 ms apart differ by steps of up to ~30 deg/s — a raw derivative hands that jitter
// to the fusion as gyro noise, which its integrator turns into wander around the neutral (hardware run 2's first
// complaint). A fast big turn is worse: the wrist adds linear acceleration to every sample, the apparent direction
// swings with it, and the junk rate integrates into the fusion's steering angle — which the gravity correction
// then needs its ~2 s to bleed out, exactly the "it keeps steering the first direction for a second or two" of
// run 2's second complaint. The follower fixes both at the root: ĝ follows the measured direction with an 80 ms
// time constant, so quantisation jitter averages out ~8x, and a swing's junk is resisted twice (the smoothing,
// then the step cap). A constant rotation is still read exactly: the estimate chases a rotating direction at the
// same angular rate, at a constant lag, so dĝ/dt x ĝ = ω in the steady state (checked: a rotation about x from
// flat gives (rate, 0, 0) at any angle).
enum { WM_TILT_TAU_MS = 40, WM_TILT_GRAV_MS = 80, WM_TILT_STILL_MS = 10 };
// The swing gate, wide on purpose: what the fusion receives is the unit emission (wm_tilt_steer), so a junk |a|
// only contends for the estimate itself, which the 80 ms smoothing and the step cap below resist — a narrow gate
// froze the estimate through a big whip and the steering held the old pose for the whip's whole duration, run 4's
// "an almost 180-degree movement still stucks". Only a truly violent swing blanks it, and then the step cap
// credits the turn back fast.
#define WM_TILT_MIN_G 0.55f
#define WM_TILT_MAX_G 1.90f
// The estimate's step, capped at this rate over the sample period (not over a gate's gap): after a swing the whole
// turn is credited at this pace across the following samples, which the fusion's integrator receives in full and
// fast — a one-sample snap would instead spike past the rate clamp and deliver a fraction of the turn, the rest
// waiting on the fusion's ~2 s gravity pull (run 4's "~0.3 s of lag between big fast turns"). Steering itself never
// turns a remote faster than ~4.5 rad/s (measured, a deliberate flick), so the cap only paces catch-up and junk.
#define WM_TILT_CATCH 5.f
#define WM_TILT_STILL_RATE 0.12f   // rad/s: a held pose, however unsteady the hand
typedef struct {
    int have;                // the follower has a direction (one clean sample has come)
    int clean;               // the last sample was clean, within the swing gate
    uint64_t at;             // the last clean sample's time, ns
    float grav[3];           // the follower's unit gravity estimate
    float w[3];              // the estimate's low-passed rate, rad/s
    float still_ms;          // continuously still (clean, the rate under WM_TILT_STILL_RATE)
    uint64_t hand_until;     // the session writes it: a button seen at/after this, so the remote is in hand
    // the wheel's response (wm_tilt_steer):
    int seeded;              // the neutral has been learned
    float neutral[3];        // the pose held still in hand: the game captures its own at the same kind of moment
    float sent[3];           // the last emitted direction
    uint64_t sent_at;        // its time, ns
    float cw[3];             // the emitted rate's low-pass
} wm_tilt;
static inline void wm_tilt_reset(wm_tilt *t) { memset(t, 0, sizeof *t); }
// acc: the Switch frame's gravity-read G; at: the sample's time in ns; out: the rate, rad/s in the Switch frame
static inline void wm_tilt_update(wm_tilt *t, const float acc[3], uint64_t at, float out[3]) {
    // The output's low-pass runs on every sample, gated or not; a gap in the samples (or the gate closing for a
    // swing) has t->at far behind, which makes k 1: the rate falls to its target at once, never across a gap
    float k = 1.f;
    if (t->have) {
        double dt = (double)(at - t->at) / 1e9;
        k = dt >= 0.0005 && dt <= 0.1 ? (float)(dt * 1000.0 / WM_TILT_TAU_MS) : 1.f;
    }
    float target[3] = {0.f, 0.f, 0.f};
    float m = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    t->clean = m >= WM_TILT_MIN_G && m <= WM_TILT_MAX_G;
    if (t->clean) {   // the estimate follows the measured direction
        float e[3] = {acc[0] / m, acc[1] / m, acc[2] / m};
        if (t->have) {
            double dtg = (double)(at - t->at) / 1e9;
            if (dtg >= 0.0005) {   // below that the clock has not moved: no rate, just follow
                float kg = (float)(dtg * 1000.0 / WM_TILT_GRAV_MS);
                if (kg > 1.f) kg = 1.f;   // a gate's gap: converge from where the estimate was left
                float dg[3];
                for (int i = 0; i < 3; i++) dg[i] = kg * (e[i] - t->grav[i]);
                // ...but never in one sample more than the cap allows over a sample period: see WM_TILT_CATCH
                double dtc = dtg > 0.015 ? 0.015 : dtg;
                float dn = sqrtf(dg[0] * dg[0] + dg[1] * dg[1] + dg[2] * dg[2]);
                float cap = (float)(dtc * WM_TILT_CATCH);
                if (dn > cap && dn > 0.f) {
                    float sc = cap / dn;
                    for (int i = 0; i < 3; i++) dg[i] *= sc;
                }
                float gn = sqrtf((t->grav[0] + dg[0]) * (t->grav[0] + dg[0]) + (t->grav[1] + dg[1]) * (t->grav[1] + dg[1]) +
                                 (t->grav[2] + dg[2]) * (t->grav[2] + dg[2]));
                for (int i = 0; i < 3; i++) {
                    t->grav[i] = (t->grav[i] + dg[i]) / gn;
                    dg[i] = (float)(dg[i] / dtg);
                }
                target[0] = dg[1] * t->grav[2] - dg[2] * t->grav[1];
                target[1] = dg[2] * t->grav[0] - dg[0] * t->grav[2];
                target[2] = dg[0] * t->grav[1] - dg[1] * t->grav[0];
                // Stillness: a held pose, clean and barely moving. A second of it is how the wheel's neutral is
                // learned (wm_tilt_steer), and the game recaptures its own neutral at the same kind of moment
                float rate = sqrtf(t->w[0] * t->w[0] + t->w[1] * t->w[1] + t->w[2] * t->w[2]);
                t->still_ms = rate < WM_TILT_STILL_RATE ? t->still_ms + (float)(dtg * 1000.0) : 0.f;
            } else {
                memcpy(t->grav, e, sizeof e);
            }
        } else {
            memcpy(t->grav, e, sizeof e);   // the first sample: the pose, no rate
        }
        t->at = at, t->have = 1;
    } else {
        t->still_ms = 0;   // a swing is not stillness
    }
    for (int i = 0; i < 3; i++) {
        t->w[i] += (target[i] - t->w[i]) * k;
        // Steering never turns a remote faster than ~4.5 rad/s (a deliberate fast flick, measured 04/12/2026);
        // handling that also translates it spikes the apparent direction at up to ~12, and the follower's catch-up
        // after a big gated swing reads the change over the gap. The clamp keeps all of it out of the fusion's
        // integrator while keeping every real turn.
        if (t->w[i] > 6.f) t->w[i] = 6.f;
        if (t->w[i] < -6.f) t->w[i] = -6.f;
    }
    memcpy(out, t->w, sizeof(float[3]));
}

// The wheel's response around a neutral learned in hand: the deadzone and the saturation the game itself does not
// give ("reduce sensitivity so small rolls have smaller impact and bigger rolls max out", hardware run 3), and the
// emission the fusion can trust while the remote moves. What it emits is the curved direction as the acceleration —
// a unit vector, so the fusion's gravity window (|a| within 15% of 1 G, motion_fusion.c) never closes: during big
// fast turns the raw |a| leaves that window, the fusion stopped correcting and stayed frozen on the pose before the
// movement, the kart holding the first turn's direction for as long as the player kept moving — run 3's complaint.
// The rate is the curved direction's own derivative, so the fusion's integrator and its gravity pull always agree.
//
// The neutral: the game captures its own when motion steering is turned on, and this learns at the same kind of
// moment — the remote still for a second with a button pressed in the last 30 s (wm_tilt.hand_until, the session
// writes it: a remote parked on the desk is still too, and must not become the wheel's center). Until that first
// moment the emission is the raw estimate. After it, the neutral follows a held pose only near itself (within
// WM_WHEEL_NEAR_DEG): a long drift held at 20 degrees must not move the center under the player's hands, while the
// natural pose held still does bring it back. Small tilts then read the deadzone, mid tilts a soft power curve,
// and a roll past WM_WHEEL_MAX_DEG saturates — the game's own lock angle sits past it, so a big roll reaches it.
enum { WM_WHEEL_DEADZONE_DEG = 5, WM_WHEEL_MAX_DEG = 60, WM_WHEEL_NEAR_DEG = 8, WM_TILT_STILL_LEARN_MS = 1000 };
// The response between them, run 4's ask: "the sensitivity is still too high with small rolls and it reaches
// complete steering too soon". A 10-degree roll now reads 1.3 degrees, a 20-degree roll 7.5, a 40-degree roll 28,
// and only a roll past 60 degrees saturates — small corrections stay small, and full lock asks for a real turn.
#define WM_WHEEL_POWER 1.60f
#define WM_DEG 0.017453292519943295f
// at: the sample's time in ns; acc_out: the curved direction, gravity-read G (unit); gyro_out: rad/s
static inline void wm_tilt_steer(wm_tilt *t, uint64_t at, float acc_out[3], float gyro_out[3]) {
    float rot[3];
    memcpy(rot, t->grav, sizeof rot);   // until the neutral is learned: the raw estimate, run 3's emission
    if (t->seeded) {
        float dot = t->grav[0] * t->neutral[0] + t->grav[1] * t->neutral[1] + t->grav[2] * t->neutral[2];
        if (dot > 1.f) dot = 1.f;
        if (dot < -1.f) dot = -1.f;
        float th = acosf(dot);
        if (th < WM_WHEEL_DEADZONE_DEG * WM_DEG) {
            memcpy(rot, t->neutral, sizeof rot);   // the deadzone: the game sees its own captured neutral
        } else {
            float axis[3] = {t->neutral[1] * t->grav[2] - t->neutral[2] * t->grav[1],
                              t->neutral[2] * t->grav[0] - t->neutral[0] * t->grav[2],
                              t->neutral[0] * t->grav[1] - t->neutral[1] * t->grav[0]};
            float an = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
            if (an > 1e-4f) {
                for (int i = 0; i < 3; i++) axis[i] /= an;
                float u = (th - WM_WHEEL_DEADZONE_DEG * WM_DEG) / ((WM_WHEEL_MAX_DEG - WM_WHEEL_DEADZONE_DEG) * WM_DEG);
                if (u > 1.f) u = 1.f;
                float th2 = WM_WHEEL_MAX_DEG * WM_DEG * powf(u, WM_WHEEL_POWER);
                // axis is perpendicular to the neutral (it is neutral x grav), so Rodrigues is two terms
                float cn[3] = {axis[1] * t->neutral[2] - axis[2] * t->neutral[1],
                               axis[2] * t->neutral[0] - axis[0] * t->neutral[2],
                               axis[0] * t->neutral[1] - axis[1] * t->neutral[0]};
                float s = sinf(th2), c = cosf(th2);
                for (int i = 0; i < 3; i++) rot[i] = t->neutral[i] * c + cn[i] * s;
            }   // anti-parallel (an absurd hold): the raw estimate goes out as is
        }
    }
    float k = 1.f;
    double dt = 0;
    if (t->sent_at) {
        dt = (double)(at - t->sent_at) / 1e9;
        k = dt >= 0.0005 && dt <= 0.1 ? (float)(dt * 1000.0 / WM_TILT_TAU_MS) : 1.f;
    }
    float target[3] = {0.f, 0.f, 0.f};
    if (t->sent_at && dt >= 0.0005) {   // the rate of what is actually emitted, so the fusion's pair agrees
        float dg[3], n[3];
        for (int i = 0; i < 3; i++) dg[i] = (float)((rot[i] - t->sent[i]) / dt);
        float nn = sqrtf(rot[0] * rot[0] + rot[1] * rot[1] + rot[2] * rot[2]);
        for (int i = 0; i < 3; i++) n[i] = rot[i] / nn;
        target[0] = dg[1] * n[2] - dg[2] * n[1];
        target[1] = dg[2] * n[0] - dg[0] * n[2];
        target[2] = dg[0] * n[1] - dg[1] * n[0];
    }
    for (int i = 0; i < 3; i++) {
        t->cw[i] += (target[i] - t->cw[i]) * k;
        if (t->cw[i] > 6.f) t->cw[i] = 6.f;
        if (t->cw[i] < -6.f) t->cw[i] = -6.f;
    }
    // The neutral: learn it at the first still moment in hand, then follow a held pose near itself
    if (!t->seeded) {
        if (t->still_ms >= WM_TILT_STILL_LEARN_MS && at < t->hand_until) {
            memcpy(t->neutral, t->grav, sizeof t->neutral);
            t->seeded = 1;
        }
    } else if (t->still_ms >= WM_TILT_STILL_LEARN_MS && at < t->hand_until &&
               (t->grav[0] * t->neutral[0] + t->grav[1] * t->neutral[1] + t->grav[2] * t->neutral[2]) >
                   cosf(WM_WHEEL_NEAR_DEG * WM_DEG)) {
        float kb = (float)(dt * 0.3);   // ~0.3/s: the held pose becomes the center over ~3 s of stillness
        if (kb > 0.1f) kb = 0.1f;
        float v[3] = {t->neutral[0] + kb * (t->grav[0] - t->neutral[0]), t->neutral[1] + kb * (t->grav[1] - t->neutral[1]),
                      t->neutral[2] + kb * (t->grav[2] - t->neutral[2])};
        float vn = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        for (int i = 0; i < 3; i++) t->neutral[i] = v[i] / vn;
    }
    memcpy(t->sent, rot, sizeof rot);
    t->sent_at = at;
    memcpy(acc_out, rot, sizeof rot);
    memcpy(gyro_out, t->cw, sizeof(float[3]));
}

// ---- the shake: Mario Kart Wii's air trick by flicking the remote — the game's own input, not a button

// The game detects a shake the way it does for the controllers it was built for: from its six-axis samples, whose
// acceleration we hand it (motion_fusion.c passes the measured acceleration through verbatim). The steering above
// deliberately hides the magnitude from it — the emission is a unit vector, so the game always reads 1 G and a
// flick could never register. What this does instead: a sample whose measured |a| reaches WM_SHAKE_G carries its
// true magnitude (capped at a real controller's ceiling), so the game's trick-by-shake sees what a Joy-Con's
// flick looks like and decides by its own rules — no button is pressed, so on the ground nothing hops. The
// threshold sits above every motion a race makes and below a deliberate flick, all measured on hardware
// (05/12/2026, a guided probe with the true EEPROM calibration): driving 1.28 G at the worst, the game's own
// rumble 1.62 G with the motor on and the remote in hand, hard 180-degree whips 2.22 G, a committed trick flick
// 4.5-8.5 G (p90 5.9). 3.0 G clears the worst driving motion by a third; the game's fusion window also stops its
// gravity pull through exactly those samples, so the wheel holds through a flick as it does through a whip.
// The first flick is logged without the trace (the log must show whether the detector fires at all: hardware run
// 7 pressed the drift button instead, no trick and no hop either, and with nothing logged the cause could not
// be told); the trace logs one line a flick, the cooldown deduping the sample stream. Run 13 proved the design on
// hardware: the trick fires off ramps through the game's own shake input, the ground stays still, and driving's
// in-race worst (2.6 G) never reaches the threshold. Runs 7-12 showed none of it — not these levels, which the
// probes had measured, but a spill switch held dead by a calloc-zero cache beside cfg_version's 0 (wiimote.c,
// shake_on): a live switch must never ride a zero-initialized seen-counter.
enum { WM_SHAKE_COOLDOWN_MS = 500 };   // the trace log's dedup: one line a flick, not one a sample
#define WM_SHAKE_G 3.0f
#define WM_SHAKE_CAP_G 8.0f   // what a real controller's accelerometer tops out at; past it the sensor is saturating
typedef struct { uint64_t last; } wm_shake;   // the last logged flick, ns (0: none yet)
static inline void wm_shake_reset(wm_shake *k) { k->last = 0; }
// acc: the remote's frame, gravity-read G (only its length is read); at: the sample's time in ns. 1 = a flick
static inline int wm_shake_update(wm_shake *k, const float acc[3], uint64_t at) {
    if (k->last && at - k->last < WM_SHAKE_COOLDOWN_MS * 1000000ull) return 0;
    float m = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (m < WM_SHAKE_G) return 0;
    k->last = at ? at : 1;
    return 1;
}
// The emission's gain for a sample: 1 below the flick threshold (the unit vector, as always), the measured |a|
// capped at a controller's ceiling above it — the game sees the flick itself, nothing else changes
static inline float wm_shake_mag(const float acc[3]) {
    return sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
}
static inline float wm_shake_gain(const float acc[3]) {
    float m = wm_shake_mag(acc);
    return m < WM_SHAKE_G ? 1.f : (m > WM_SHAKE_CAP_G ? WM_SHAKE_CAP_G : m);
}

// ---- the rumble: the motor follows the envelope, never the game's pulse train

// A Wiimote's motor is spinning up or down through ~0.1 s, so an ask that has not held this long is a sample the
// motor could not have answered even on a wire; and the delivery of an output report is the OS's channel to
// schedule, never ours to promise fast (hardware run 15's inverted, seconds-late rumble over a Bluetooth pairing
// was the transport's tick waiting for a read gap that the link's even cadence never gave — fixed there; what
// this hold adds on any link is coherence: the motor flips at most once a hold, so a link that does fall behind
// delivers the envelope, never a pile of stale toggles). On must be wanted for WM_RUMBLE_ON_MS, off must be quiet
// for WM_RUMBLE_OFF_MS, and a flip rides the session's next tick (the transport's ~40 Hz cue, wiromote_hid.c).
// On the DolphinBar's own path the same rule holds — no hold longer than the motor's own response, which it
// cannot answer faster than anyway.
enum { WM_RUMBLE_ON_MS = 150, WM_RUMBLE_OFF_MS = 300 };
typedef struct { int want, motor; uint64_t want_at; } wm_rumble;   // the ask and the bit as sent; want_at, ns
static inline void wm_rumble_reset(wm_rumble *r) { memset(r, 0, sizeof *r); }
// want: the game's ask now (any motor amplitude above zero); at: the sample's time, ns. 1 when the motor's bit
// changed — the caller sends report 0x10 with it.
static inline int wm_rumble_update(wm_rumble *r, int want, uint64_t at) {
    if (want != r->want) r->want = want, r->want_at = at;
    if (want == r->motor) return 0;
    uint64_t hold = (uint64_t)(want ? WM_RUMBLE_ON_MS : WM_RUMBLE_OFF_MS) * 1000000ull;
    if (at - r->want_at < hold) return 0;
    r->motor = want;
    return 1;
}
