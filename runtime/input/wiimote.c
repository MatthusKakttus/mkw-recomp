// Wii Remotes over USB HID (wiimote.h): the session on the transport's thread. The protocol is Wiibrew's and SDL's
// reverse engineering (wiimote_proto.h); what this adds is the flow — the extension init, a MotionPlus' activation,
// the accelerometer's own calibration, the report mode, then reports — and each remote as a virtual SDL gamepad
// (switch2.c's pattern), so players, button layout, rumble and motion work as for any other gamepad. A status
// report from the port re-runs the init, so a MotionPlus can be plugged while the game runs. We own no remote: what
// is checked without one is the protocol (tests/runtime/test_wiimote.py).
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <SDL3/SDL.h>

#include "cfg.h"
#include "host.h"
#include "wiimote.h"
#include "wiimote_proto.h"

enum { WM_TIMEOUT_MS = 300, WM_TRIES = 3, WM_RETRY_MS = 20, WM_SILENT_NS = 1000000000ull,
       WM_RATE_NS = 5000000000ull, WM_REINIT_NS = 1000000000ull };

// One remote = one gamepad. The Rumble callback (SDL's thread) only stores the ask; the session's thread holds it
// into the motor's state and queues every report to the remote, and the transport's writer carries them out.
typedef struct WmPad {
    SDL_JoystickID id;
    SDL_Joystick *js;
    _Atomic uint32_t rumble;   // low << 16 | high, as the game last set them
    int index;                 // the player LED (the Wii's own: the first remote lights LED 1)
    wm_rumble motor;           // the ask held and the bit as sent (wiimote_proto.h): every output report carries the bit
    struct WmPad *next;
} WmPad;

static WmPad *pads;

struct WmSession {
    WmLink *link;
    const WmLinkOps *ops;
    int trace;
    WmPad *pad;
    int mp;                      // the MotionPlus' mode (WM_MP_MODE_*; WM_MP_MODE_NONE without one)
    int port_ext;                 // what the port read last: an extension (1) or nothing (0)
    int mp_ext;                   // an extension on the MotionPlus' own port (logged, not read)
    const int8_t *map;            // the grip's axis map, live (cfg_version); NULL until first read
    int point;                    // the hold is the pointer's (grip): the D-pad keeps its edges; the wheel's turn a quarter
    unsigned map_seen;
    int shake_on;                 // the flick trick's switch, live (cfg_version); -1 until first read
    unsigned shake_seen;
    wm_acc_cal cal;               // the remote's own calibration of its accelerometer
    wm_rest rest;                 // the MotionPlus' zero, learned at rest
    wm_tilt tilt;                 // the gravity-derived rate of a remote without a MotionPlus
    wm_shake shake;               // the flick's log dedup (wiimote_proto.h)
    int shake_logged;             // its first flick logged: proves the feature ran, the trace off too
    uint64_t sec_at;              // the census second, ns / 1e9 (the per-second strongest push, the trace)
    float sec_max;                // ... and its strongest push
    int sec_raw[3];               // ... and the raw counts of the sample that made it
    unsigned sec_31, sec_20, sec_other;   // ... and its reports by id (a stopped or switched stream reads here)
    uint16_t want;                // the read the handshake waits for: its address' low 16 bits
    uint8_t want_len, reply[16];
    int got, err;                 // a matching 0x21 arrived / its error nibble
    int in_init;                  // an init runs: its own status reports are not the port's
    uint64_t next_init;           // a status report re-runs the init at most once a second
    uint64_t last_report, rate_t0, rate_n;
    int rate_done;
};

static uint64_t now_ns(void) { return SDL_GetTicksNS(); }

// ---- to the remote

// Every output report's first payload byte carries the rumble bit (Wiibrew), so a report while the motors run keeps
// them running. The transport pads the report to the interface's 22 bytes.
static int send(WmSession *s, const uint8_t *d, size_t n) { return s->ops->write(s->link, d, n); }

// The registers (0x16): the address space bit, the address big endian, then the bytes. Fire and forget: the read
// replies are the real synchronisation, as a Wii does it.
static void write_at(WmSession *s, uint32_t addr, int registers, const uint8_t *data, size_t n) {
    uint8_t d[22] = {0};
    d[0] = WM_OUT_WRITE;
    d[1] = (uint8_t)(registers ? WM_F_REGISTERS : 0) | (s->pad && s->pad->motor.motor);
    d[2] = (uint8_t)(addr >> 16), d[3] = (uint8_t)(addr >> 8), d[4] = (uint8_t)addr;
    d[5] = (uint8_t)n;
    memcpy(d + 6, data, n);
    send(s, d, sizeof d);
}

// The registers and the EEPROM (0x17). Returns 1 with the bytes, 0 when nothing answered (an empty DolphinBar slot,
// a device that is no remote, or the writer's queue full — the link's writes are that stuck), -1 when the remote
// answered with an error (nothing on the extension port reads as error 7). A reply is matched by its address' low
// 16 bits; no two of our reads share them.
static int read_at(WmSession *s, uint32_t addr, int registers, size_t n, uint8_t *out) {
    uint8_t d[7] = {WM_OUT_READ, (uint8_t)((registers ? WM_F_REGISTERS : 0) | (s->pad && s->pad->motor.motor)),
                    (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr, 0, (uint8_t)n};
    if (n > 16) return 0;
    for (int try = 0; try < WM_TRIES; try++) {
        s->want = (uint16_t)addr, s->want_len = (uint8_t)n, s->got = 0, s->err = 0;
        if (!send(s, d, sizeof d)) return 0;
        for (uint64_t end = now_ns() + WM_TIMEOUT_MS * 1000000ull; !s->got && now_ns() < end;) s->ops->pump(s->link, 10);
        if (!s->got) continue;   // no answer: again (a Wii tries three times before giving the port up)
        if (s->err) return -1;
        memcpy(out, s->reply, n);
        return 1;
    }
    return 0;
}

// ---- the gamepad

static bool SDLCALL pad_rumble(void *userdata, Uint16 low, Uint16 high) {
    atomic_store(&((WmPad *)userdata)->rumble, (uint32_t)low << 16 | high);
    return true;
}

static int attach(WmPad *p, int mp) {
    static const SDL_VirtualJoystickSensorDesc sensors[2] = {{SDL_SENSOR_ACCEL, 100.f}, {SDL_SENSOR_GYRO, 100.f}};
    SDL_VirtualJoystickDesc d;
    SDL_INIT_INTERFACE(&d);
    d.type = SDL_JOYSTICK_TYPE_GAMEPAD;
    // Nintendo's ids, as switch2.c: SDL then labels it a Switch Pro Controller (A on the east button), as the input's
    // layout expects, and the sticks' dead zones take Nintendo's own
    d.vendor_id = WM_VENDOR_ID;
    d.product_id = 0x2069;
    d.naxes = SDL_GAMEPAD_AXIS_COUNT;
    d.nbuttons = SDL_GAMEPAD_BUTTON_COUNT;
    d.nsensors = 2;
    d.sensors = sensors;
    d.name = mp ? "Wii Remote with MotionPlus" : "Wii Remote";
    d.userdata = p;
    d.Rumble = pad_rumble;
    p->id = SDL_AttachVirtualJoystick(&d);
    p->js = p->id ? SDL_OpenJoystick(p->id) : NULL;
    if (!p->js) rt_log("input: Wii Remote: no virtual gamepad (%s)", SDL_GetError());
    return p->js != NULL;
}

static void detach(WmPad *p) {
    if (p->js) SDL_CloseJoystick(p->js);
    if (p->id) SDL_DetachVirtualJoystick(p->id);
    p->js = NULL, p->id = 0;
}

static WmPad *pad_new(void) {
    WmPad *p = calloc(1, sizeof *p);
    if (!p) return NULL;
    int used = 0;
    for (WmPad *q = pads; q; q = q->next) used |= 1 << q->index;
    while (used & 1 << p->index) p->index++;
    p->next = pads, pads = p;
    return p;
}

static void pad_free(WmPad *p) {
    WmPad **l = &pads;
    while (*l && *l != p) l = &(*l)->next;
    if (*l) *l = p->next;
    free(p);
}

// The player LED (0x11), the Wii's own order: the first remote lights LED 1
static void led(WmSession *s) {
    if (!s->pad) return;
    uint8_t d[2] = {WM_OUT_LEDS, (uint8_t)(WM_LED_1 << (s->pad->index & 3))};
    if (s->pad->motor.motor) d[1] |= WM_F_RUMBLE;
    send(s, d, sizeof d);
}

static const int8_t *grip(WmSession *s);   // below: the hold, and with it the D-pad's rotation

// The buttons, held like a wheel (the D-pad under the left thumb, 2 under the right): 2 accelerates, 1 brakes, the
// trigger under drifts, the big face button takes the item — Mario Kart Wii's own layout on the remote, told to the
// game as A, B, ZR and ZL, all four remappable in the Controls tab (the pad is a gamepad like any other)
static void push_buttons(WmSession *s, uint16_t b) {
    WmPad *p = s->pad;
    if (!p->js) return;
    static const struct { uint16_t bit; SDL_GamepadButton sdl; } map[] = {
        {WM_B_TWO, SDL_GAMEPAD_BUTTON_EAST}, {WM_B_ONE, SDL_GAMEPAD_BUTTON_SOUTH},
        {WM_B_PLUS, SDL_GAMEPAD_BUTTON_START}, {WM_B_MINUS, SDL_GAMEPAD_BUTTON_BACK},
        {WM_B_HOME, SDL_GAMEPAD_BUTTON_GUIDE},
    };
    for (size_t i = 0; i < sizeof map / sizeof *map; i++)
        SDL_SetJoystickVirtualButton(p->js, map[i].sdl, (b & map[i].bit) != 0);
    // The D-pad as the thumb feels it, not as the remote labels it: the wheel hold lies the remote face up, its
    // front to the left, so the remote's own up points left, its right away (the screen's up), its down right, its
    // left back (the screen's down) — the quarter turn of the hold, asked for after run 13 proved the rest. The
    // point hold faces the front at the screen and keeps each edge where it is labelled
    (void)grip(s);   // the hold, read once here: a button can arrive before any motion sample has
    static const struct { uint16_t bit; SDL_GamepadButton wheel, point; } dpad[] = {
        {WM_B_UP, SDL_GAMEPAD_BUTTON_DPAD_LEFT, SDL_GAMEPAD_BUTTON_DPAD_UP},
        {WM_B_RIGHT, SDL_GAMEPAD_BUTTON_DPAD_UP, SDL_GAMEPAD_BUTTON_DPAD_RIGHT},
        {WM_B_DOWN, SDL_GAMEPAD_BUTTON_DPAD_RIGHT, SDL_GAMEPAD_BUTTON_DPAD_DOWN},
        {WM_B_LEFT, SDL_GAMEPAD_BUTTON_DPAD_DOWN, SDL_GAMEPAD_BUTTON_DPAD_LEFT},
    };
    for (size_t i = 0; i < sizeof dpad / sizeof *dpad; i++)
        SDL_SetJoystickVirtualButton(p->js, s->point ? dpad[i].point : dpad[i].wheel, (b & dpad[i].bit) != 0);
    SDL_SetJoystickVirtualAxis(p->js, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER, b & WM_B_B ? SDL_JOYSTICK_AXIS_MAX : 0);
    SDL_SetJoystickVirtualAxis(p->js, SDL_GAMEPAD_AXIS_LEFT_TRIGGER, b & WM_B_A ? SDL_JOYSTICK_AXIS_MAX : 0);
}

// Motion in the Switch frame of motion_fusion.c (acceleration as gravity reads in G, rates in rad/s), handed to SDL
// in its own axes, the inverse of input.c's input_motion_axes — switch2.c's push_motion, for the same purpose
static void push_motion(WmSession *s, const float acc[3], const float gyro[3], uint64_t at) {
    if (!s->pad || !s->pad->js) return;
    float a[3] = {-acc[0] * SDL_STANDARD_GRAVITY, -acc[2] * SDL_STANDARD_GRAVITY, acc[1] * SDL_STANDARD_GRAVITY};
    float g[3] = {gyro[0], gyro[2], -gyro[1]};
    SDL_SendJoystickVirtualSensorData(s->pad->js, SDL_SENSOR_ACCEL, at, a, 3);
    SDL_SendJoystickVirtualSensorData(s->pad->js, SDL_SENSOR_GYRO, at, g, 3);
}

// The grip's axis map, live: a player who holds the remote the other way turns it in the menu's file without a
// restart. A value that is neither grip warns once and falls back (a missing row reads as the default, wheel).
// s->map is the "never read" sentinel (calloc's NULL): cfg_version stays 0 until a setting really changes —
// cfg_load at startup bumps nothing (cfg.c's version is cfg_set/cfg_reload_key's) — so a seen-counter alone
// starts equal to it and the switch would never be read (hw12: shake_on's counter did exactly that, and the
// flick spill sat dead through runs 7-12 while the census read 0.00 G — not even gravity — for want of a read)
static const int8_t *grip(WmSession *s) {
    unsigned v = cfg_version();
    if (s->map && s->map_seen == v) return s->map;
    s->map_seen = v;
    // MKW_WIIMOTE_GRIP (live, no menu row): the hold — wheel, the Wii Wheel's (its front to the left, the D-pad
    // under the left thumb), or point, like a pointer at the screen
    const char *g = cfg_get("MKW_WIIMOTE_GRIP");
    if (g && strcmp(g, "wheel") && strcmp(g, "point"))
        rt_log("input: MKW_WIIMOTE_GRIP \"%s\" is neither wheel nor point: the wheel hold it is", g);
    s->map = wm_map_of(g);
    s->point = g && !strcmp(g, "point");   // the hold, for the D-pad's rotation (push_buttons) — wm_map_of's own test
    return s->map;
}

// The flick trick's switch, live the same way (a value that is not "0" stays on: the switch is an opt-out). The
// -1 sentinel is the whole fix: with the seen-counter alone, calloc's 0 == cfg_version's 0 and the block never ran,
// the spill never flowed and every "no trick" run pointed at the delivery path instead (hw12's census: strongest
// 0.00 G, raw 0 0 0 — no sample at all, not an attenuated one)
static int shake_on(WmSession *s) {
    unsigned v = cfg_version();
    if (s->shake_on >= 0 && s->shake_seen == v) return s->shake_on;
    s->shake_seen = v;
    // MKW_WIIMOTE_SHAKE (live, no menu row): the air trick by flicking the remote, as Mario Kart Wii
    const char *e = cfg_get("MKW_WIIMOTE_SHAKE");
    s->shake_on = !(e && !strcmp(e, "0"));
    return s->shake_on;
}

// The strongest push any session has read, for --probe-wiimote's verdict: relaxed — a lost race between two remotes
// only under-reports a diagnostic
static float shake_max_all;

// --probe-wiimote turns the census unconditional: every second logs, its reports by id, its strongest push with the
// raw counts that made it. The 1.5 G gate that the game's trace keeps (a quiet race logs nothing) proved to hide
// exactly the case it was built to catch: run hw12's hard flicks left every second under the gate, and the ungated
// run read strongest 0.00 G, raw 0 0 0 — not an attenuated flick, no sample at all — which unmasked the spill's
// dead switch (shake_on's calloc-zero cache, see grip). The bytes were never attenuated; the report counts by id
// stay because a stopped or reset stream (a status report pauses the remote's data reporting until the re-init)
// reads the same as a small push through a gate.
static int census_all;
void wiimote_census_all(int on) { census_all = on; }

// The census's second rollover, from whichever of the report and the tick first sees the new second (both run on
// the transport's thread, so they cannot both). Probe mode prints every second; the game's trace only the seconds
// that passed 1.5 G.
static void census_step(WmSession *s, uint64_t at) {
    uint64_t sec = at / 1000000000ull;
    if (sec == s->sec_at) return;
    if (s->trace && census_all)
        rt_log("input: Wii Remote: the second: 0x31 %u, status %u, other %u, strongest %.2f G (raw %d %d %d)",
               s->sec_31, s->sec_20, s->sec_other, (double)s->sec_max, s->sec_raw[0], s->sec_raw[1], s->sec_raw[2]);
    else if (s->trace && s->sec_max >= 1.5f)
        rt_log("input: Wii Remote: the second's strongest push: %.2f G (raw %d %d %d)", (double)s->sec_max,
               s->sec_raw[0], s->sec_raw[1], s->sec_raw[2]);
    s->sec_at = sec, s->sec_max = 0.f, s->sec_31 = s->sec_20 = s->sec_other = 0;
}

// A flick of the remote, as Mario Kart Wii's: what the steering discards is what the game's own trick-by-shake
// reads, so the emission carries it (wiimote_proto.h, wm_shake_gain — no button pressed, nothing hops on the
// ground). Returns the gain for the sample: 1 below the flick threshold, the measured |a| above it. The first
// flick is logged without the trace — run 7 showed the log must prove the feature ran — the trace logs each.
// raw: the sample's raw accelerometer counts, carried only to the census line.
static float shake_latch(WmSession *s, const float push[3], const int raw[3], uint64_t at) {
    if (!shake_on(s)) return 1.f;
    float m = wm_shake_mag(push);
    // The strongest push any session has read, for --probe-wiimote's verdict (wiimote_shake_peak): relaxed — a lost
    // race between two remotes only under-reports a diagnostic
    float seen = __atomic_load_n(&shake_max_all, __ATOMIC_RELAXED);
    if (m > seen) __atomic_store_n(&shake_max_all, m, __ATOMIC_RELAXED);
    // The census's strongest sample of the second, with the raw counts that made it (census_step prints them when
    // the second turns, ungated in probe mode): hw12's strongest 0.00 G with raw 0 0 0 — not even gravity's 1 G —
    // is what unmasked the spill's dead switch (shake_on's calloc-zero cache, see grip), and a value that flat
    // must never again hide behind the 1.5 G gate
    if (m > s->sec_max) s->sec_max = m, memcpy(s->sec_raw, raw, sizeof s->sec_raw);
    float gain = wm_shake_gain(push);
    if (gain <= 1.f) return gain;
    if (!s->shake_logged) {
        s->shake_logged = 1;
        rt_log("input: Wii Remote: a flick: its magnitude flows to the game (|a| %.1f G)", gain);
    } else if (s->trace && wm_shake_update(&s->shake, push, at)) {
        rt_log("input: Wii Remote: a flick (|a| %.1f G)", gain);
    }
    return gain;
}

// ---- the reports

// Report 0x35 with a MotionPlus: its six bytes are the rates; the accelerometer's are the three before them. The
// MotionPlus' zero is learned while the remote lies still (wiimote_proto.h, wm_rest_update); until then it is
// Wiibrew's documented rest reading, so motion steering works from the first second.
static void motion_mp(WmSession *s, const uint8_t *d, uint64_t at) {
    wm_mp_frame f;
    if (!wm_mp_parse(d + 6, &f)) return;
    if (f.ext != s->mp_ext) {
        s->mp_ext = f.ext;
        if (s->trace)
            rt_log("input: Wii Remote: the MotionPlus' own port %s", f.ext ? "has an extension (not read)" : "is empty");
    }
    int acc[3];
    wm_acc35(d, acc);
    int raw[3] = {f.pitch, f.roll, f.yaw};             // about the remote's x, y and z: wm_motion's channel order
    int slow[3] = {f.slow[2], f.slow[1], f.slow[0]};   // the same; wm_mp_parse keeps the wiki's order (yaw, roll, pitch)
    wm_rest_update(&s->rest, raw);
    float push[3], rot[3];
    wm_acc_g(acc, &s->cal, push);
    (void)shake_latch(s, push, acc, at);   // the log only: with a MotionPlus the raw acceleration flows as it is
    const float rad = 0.017453292519943295f;
    for (int i = 0; i < 3; i++) rot[i] = wm_mp_dps((float)raw[i] - s->rest.zero[i], slow[i]) * rad;
    float a[3], g[3];
    wm_motion(grip(s), push, rot, a, g);
    push_motion(s, a, g, at);
}

// Report 0x31 without one: the accelerometer carries the tilt — the Wii Wheel's own way of steering, on the remote
// the Wii shipped without a gyro. The follower turns the gravity direction into a rate the fusion can trust, the
// wheel's curve gives the deadzone and the saturation around a neutral learned in hand (wiimote_proto.h), and the
// MotionPlus, when one is plugged, takes over in report 0x35.
static void motion_no_mp(WmSession *s, const uint8_t *d, uint64_t at) {
    int acc[3];
    wm_acc31(d, acc);
    float push[3], a[3], g[3], none[3] = {0, 0, 0};
    wm_acc_g(acc, &s->cal, push);
    float gain = shake_latch(s, push, acc, at);
    wm_motion(grip(s), push, none, a, g);   // a: the Switch frame's raw gravity-read
    float acc_out[3], gyro_out[3];
    wm_tilt_update(&s->tilt, a, at, g);
    wm_tilt_steer(&s->tilt, at, acc_out, gyro_out);
    for (int i = 0; i < 3; i++) acc_out[i] *= gain;   // a flick: the game's own trick-by-shake reads the magnitude
    push_motion(s, acc_out, gyro_out, at);
}

// The 0x21 a read asked for
static void read_reply(WmSession *s, const uint8_t *d, size_t n) {
    if (n < 22 || !s->want) return;
    uint16_t addr = (uint16_t)(d[4] << 8 | d[5]);
    if (addr != s->want) return;
    s->err = d[3] & 0x0F;
    size_t len = (d[3] >> 4) + 1;
    if (!s->err && len >= s->want_len) memcpy(s->reply, d + 6, s->want_len);
    s->got = 1;
}

// ---- the init: the extension port, a MotionPlus, the calibration, the report mode

// What the port holds, and the MotionPlus ready to report. Returns the mode (WM_MP_MODE_NONE without one); -1 when
// nothing answers at all (the transport should close the link).
static int init_port(WmSession *s) {
    uint8_t id[2] = {0}, b55 = 0x55, b00 = 0x00, mode = WM_MP_MODE_STANDARD;
    // The new-way init (Wiibrew): 0x55 then 0x00, which leaves the type bytes readable — and deactivates a
    // MotionPlus a run before this one left active, so the port reads the same whatever it was left as
    write_at(s, WM_A_EXT_INIT, 1, &b55, 1);
    write_at(s, WM_A_EXT_ENC_OFF, 1, &b00, 1);
    for (uint64_t end = now_ns() + WM_RETRY_MS * 1000000ull; now_ns() < end;) s->ops->pump(s->link, 5);
    int got = read_at(s, WM_A_EXT_ID, 1, 2, id);
    if (!got) return -1;
    if (got < 0) {   // error 7: the port is empty
        s->port_ext = 0;
        return WM_MP_MODE_NONE;
    }
    uint16_t type = (uint16_t)(id[0] << 8 | id[1]);
    if (s->trace) rt_log("input: Wii Remote: the port reads %02x %02x", id[0], id[1]);
    s->port_ext = 1;
    if ((type & WM_ID_MP_MASK) == WM_ID_MOTIONPLUS) {
        int was = type >> 8;   // the mode it was left in: standard already reports, a passthrough mode does not
        if (!was || was == WM_MP_MODE_NUNCHUK || was == WM_MP_MODE_GAMEPAD) {
            if (!was) {
                write_at(s, WM_A_MP_INIT, 1, &b55, 1);   // its init, as a Wii game does it
                uint8_t mp_id[2] = {0};
                if (read_at(s, WM_A_MP_ID, 1, 2, mp_id) < 1 && s->trace)
                    rt_log("input: Wii Remote: the MotionPlus did not answer its own id read");
            }
            write_at(s, WM_A_MP_ID, 1, &mode, 1);   // the standard mode: the extension room carries its rates
        }
        return WM_MP_MODE_STANDARD;
    }
    if (type == 0x2E2E || type == 0xFFFF)
        rt_log("input: Wii Remote: an extension is on the port that the remote will not name; it is not read");
    else if (type == WM_ID_NUNCHUK) rt_log("input: Wii Remote: a Nunchuk is on the port; its stick is not read");
    else if (type == WM_ID_CLASSIC) rt_log("input: Wii Remote: a Classic Controller is on the port; it is not read");
    return WM_MP_MODE_NONE;   // an extension without a MotionPlus: its room stays 0x31, the remote alone plays
}

// The accelerometer's own calibration (EEPROM): block 1 at WM_A_ACC_CAL, and when its checksum is wrong block 2 at
// WM_A_ACC_CAL2 — the block is stored twice and Nintendo's own libraries fall back the same way (Wiibrew). Both
// remotes measured so far read it fine; a worn EEPROM must not silently leave the session on the chip's defaults,
// so the source is logged either way.
static void init_cal(WmSession *s) {
    uint8_t cal[10];
    int block = 0;
    if (read_at(s, WM_A_ACC_CAL, 0, sizeof cal, cal) == 1 && wm_acc_cal_parse(cal, sizeof cal, &s->cal)) block = 1;
    else if (read_at(s, WM_A_ACC_CAL2, 0, sizeof cal, cal) == 1 && wm_acc_cal_parse(cal, sizeof cal, &s->cal)) block = 2;
    if (block) {
        rt_log("input: Wii Remote: accelerometer calibration, EEPROM block %d: 0 G %.0f/%.0f/%.0f, 1 G %.0f/%.0f/%.0f",
               block, s->cal.zero[0], s->cal.zero[1], s->cal.zero[2], s->cal.one_g[0], s->cal.one_g[1], s->cal.one_g[2]);
        return;
    }
    rt_log("input: Wii Remote: the accelerometer's calibration does not read; the typical values of a remote used");
    wm_acc_cal_default(&s->cal);
}

// The report mode (0x12), continuous: a steady ~100 Hz even at rest, which the tilt's differences and the MotionPlus'
// rest zero both need
static void report_mode(WmSession *s) {
    uint8_t d[3] = {WM_OUT_MODE, (uint8_t)(WM_F_CONTINUOUS | (s->pad && s->pad->motor.motor)),
                    (uint8_t)(s->mp ? WM_IN_ACC_EXT : WM_IN_ACC)};
    send(s, d, sizeof d);
}

// Everything a remote needs after a link or a port event. Returns 0 when nothing answers (the transport closes).
static int init_remote(WmSession *s) {
    s->in_init = 1;
    int mp = init_port(s);
    s->in_init = 0;
    if (mp < 0) return 0;
    if (mp && !s->mp) {
        wm_rest_start(&s->rest);
        wm_tilt_reset(&s->tilt);
    }
    if (!mp && s->mp) wm_tilt_reset(&s->tilt);   // the MotionPlus went: the accelerometer carries the tilt again
    s->mp = mp;
    init_cal(s);
    report_mode(s);
    s->last_report = now_ns();   // silence counts from the mode write, not from the first report
    return 1;
}

// ---- the API (wiimote.h)

WmSession *wiimote_new(WmLink *l, const WmLinkOps *ops, int trace) {
    WmSession *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    s->link = l, s->ops = ops, s->trace = trace;
    wm_acc_cal_default(&s->cal);
    wm_rest_start(&s->rest);
    wm_tilt_reset(&s->tilt);
    s->shake_on = -1;   // not yet read: grip's s->map NULL and this -1 are the live switches' sentinels
    return s;
}

int wiimote_handshake(WmSession *s) {
    if (!init_remote(s)) {
        // A bar's four HID interfaces each answer nothing but the data one, so this is quiet: the transport says
        // once when no remote at all has answered (wiimote_hid.c), and trace says which device fell silent
        if (s->trace) rt_log("input: Wii Remote: the HID device answered nothing");
        return 0;
    }
    WmPad *p = pad_new();
    if (!p || !attach(p, s->mp)) {
        if (p) pad_free(p);
        return 0;
    }
    s->pad = p;
    led(s);
    rt_log("input: %s connected (%s)%s", s->mp ? "Wii Remote with MotionPlus" : "Wii Remote",
           s->port_ext ? "the extension port read" : "the extension port empty", s->trace ? ", trace on" : "");
    return 1;
}

void wiimote_report(WmSession *s, const uint8_t *d, size_t n, uint64_t at) {
    if (!s || !n) return;
    s->last_report = at;
    census_step(s, at);   // the second's turn: whichever report or tick first sees it prints the last one
    if (census_all) {   // --probe-wiimote's census counts every report, by id — read replies and acks included
        if (d[0] == WM_IN_ACC) s->sec_31++;
        else if (d[0] == WM_IN_STATUS) s->sec_20++;
        else s->sec_other++;
    }
    if (d[0] == WM_IN_READ) {
        read_reply(s, d, n);
        return;
    }
    if (d[0] == WM_IN_ACK) {
        if (s->trace) rt_log("input: Wii Remote: output report 0x%02x %s", d[3], d[4] ? "failed" : "acknowledged");
        return;
    }
    if (d[0] == WM_IN_STATUS) {
        if (s->trace)
            rt_log("input: Wii Remote: status, battery %u, %s", d[6], d[3] & 0x02 ? "an extension on the port" : "the port empty");
        if (!s->in_init && s->pad) {
            // A status that was not asked for means the port changed (Wiibrew: the remote sends one itself), and the
            // data reporting it reset with it — so the init runs again, at most once a second. A MotionPlus plugged
            // while the game runs is picked up here.
            if (now_ns() >= s->next_init) {
                s->next_init = now_ns() + WM_REINIT_NS;
                int was_mp = s->mp;
                if (init_remote(s) && s->mp != was_mp)
                    rt_log("input: Wii Remote: %s", s->mp ? "a MotionPlus was plugged in" : "the MotionPlus is gone");
            }
        }
        return;
    }
    if (!s->pad || n < (d[0] == WM_IN_ACC_EXT ? 22u : d[0] == WM_IN_ACC ? 6u : 3u)) return;
    if (!s->rate_t0) s->rate_t0 = at, s->rate_n = 0;
    else if (!s->rate_done && at - s->rate_t0 >= WM_RATE_NS) {
        s->rate_done = 1;
        rt_log("input: Wii Remote: %.0f reports a second", (double)s->rate_n / ((at - s->rate_t0) / 1e9));
    }
    s->rate_n++;
    uint16_t b = wm_buttons(d);
    if (b) s->tilt.hand_until = at + 30000000000ull;   // a button: the remote is in hand (the wheel's neutral learns)
    push_buttons(s, b);
    if (d[0] == WM_IN_ACC) motion_no_mp(s, d, at);
    else if (d[0] == WM_IN_ACC_EXT && s->mp) motion_mp(s, d, at);
    // other data reports (0x30): the buttons alone; the mode write of the tick brings the sensors back
}

void wiimote_tick(WmSession *s) {
    if (!s || !s->pad) return;
    if (census_all) census_step(s, now_ns());   // a second with no reports still prints: a stopped stream is a verdict too
    // The game's ask as the motor's held state (wiimote_proto.h): no flip faster than the motor's own response,
    // and a link that falls behind delivers the envelope, never a pile of stale toggles
    uint32_t v = atomic_load(&s->pad->rumble);
    if (wm_rumble_update(&s->pad->motor, ((v >> 16) | (v & 0xFFFF)) > 0, now_ns())) {
        uint8_t d[2] = {WM_OUT_RUMBLE, (uint8_t)s->pad->motor.motor};
        if (s->trace) rt_log("input: Wii Remote: the motor %s", s->pad->motor.motor ? "on" : "off");
        send(s, d, sizeof d);
    }
    // A silent remote (continuous mode reports ~100 Hz) lost its mode — a bar switched modes, or the port was worked
    // on: the mode write again, once a second at most
    if (s->last_report && now_ns() - s->last_report >= WM_SILENT_NS) {
        s->last_report = now_ns();
        if (now_ns() >= s->next_init) s->next_init = now_ns() + WM_REINIT_NS, init_remote(s);
    }
}

void wiimote_close(WmSession *s) {
    if (!s) return;
    if (s->pad) {
        // The Wii clears a remote's LEDs and stops its motor when it drops the link, and a remote holds its last
        // output report forever: one paired to the OS stays connected after the game ends, so without this its
        // player LED burns on at the desk and a mid-rumble quit leaves the motor running (hardware run 15). One
        // report does both — 0x11's payload is the LEDs and the rumble bit. The writer carries it out (wiimote_hid.c)
        uint8_t d[2] = {WM_OUT_LEDS, 0};
        send(s, d, sizeof d);
        rt_log("input: %s disconnected", s->mp ? "Wii Remote with MotionPlus" : "Wii Remote");
        detach(s->pad);
        pad_free(s->pad);
    }
    free(s);
}

// --probe-wiimote's verdict (probes/wiimote_probe.c): the strongest |a| any session has read, in G — shake_latch
// keeps it, so the probe can print it where the player flicked, no log to open
float wiimote_shake_peak(void) { return __atomic_load_n(&shake_max_all, __ATOMIC_RELAXED); }
