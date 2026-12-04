// The Wii Remote's protocol and sensor maths (runtime/input/wiimote_proto.h), written from Wiibrew and SDL's Wii
// driver: the button bits and the accelerometer's low bits hidden among them, the MotionPlus' bit layout and its
// scales, the zero it learns at rest, the two grips' axis maps (checked against the chain SDL's driver ->
// input_motion_axes, which is what the runtime really computes for any other controller), the tilt-derived
// rotation rate of a remote without a MotionPlus, the flick detector's levels and cooldown, and the rumble hold's
// on and off times. No remote is needed: every input here is built in the test.
//
// Usage: uv run pytest tests  (tests/runtime/test_wiimote.py compiles and runs this)
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "wiimote_proto.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

int main(void) {
    // ---- the buttons: the low bits of the accelerometer that share their bytes are not buttons
    {
        uint8_t d[23] = {WM_IN_ACC};
        d[1] = 0x18 | 0x60, d[2] = 0x01 | 0x40;   // Plus and Up, with X<1:0> = 3 and Z<1> = 1 riding along
        CHECK(wm_buttons(d) == (WM_B_PLUS | WM_B_UP | WM_B_TWO));
        d[1] = 0x1F, d[2] = 0x9F;
        CHECK(wm_buttons(d) == (WM_B_PLUS | WM_B_UP | WM_B_LEFT | WM_B_RIGHT | WM_B_DOWN | WM_B_TWO | WM_B_ONE |
                                WM_B_B | WM_B_A | WM_B_MINUS | WM_B_HOME));
        d[1] = 0xE0, d[2] = 0x60;   // only riding bits: nothing pressed
        CHECK(wm_buttons(d) == 0);
    }

    // ---- report 0x31's accelerometer: the low bits out of the button bytes (SDL's bit positions)
    {
        uint8_t d[6] = {WM_IN_ACC, 0x20, 0x00, 0x7E, 0x7C, 0x82};   // X<1:0> = 1 in the first button byte's bits 5-4
        int a[3];
        wm_acc31(d, a);
        CHECK(a[0] == (0x7E << 2 | 1) && a[1] == 0x7C << 2 && a[2] == 0x82 << 2);
        d[1] = 0x00, d[2] = 0x60;   // X<1:0> = 0, Y<1> = 1 (bit 5), Z<1> = 1 (bit 6)
        wm_acc31(d, a);
        CHECK(a[0] == 0x7E << 2 && a[1] == (0x7C << 2 | 2) && a[2] == (0x82 << 2 | 2));
    }
    // Report 0x35's: eight bits of each axis, the low bits zero
    {
        uint8_t d[7] = {WM_IN_ACC_EXT, 0, 0, 0x80, 0x7F, 0x81};
        int a[3];
        wm_acc35(d, a);
        CHECK(a[0] == 0x200 && a[1] == 0x1FC && a[2] == 0x204);
    }

    // ---- the accelerometer's own calibration in EEPROM: 0 G and 1 G per axis, checksummed
    {
        // zero 512/512/512, one G 683 each (a span of 171 counts; each axis' low two bits are 3), motor/volume 0x40
        uint8_t cal[10] = {0x80, 0x80, 0x80, 0x00, 0xAA, 0xAA, 0xAA, 0x3F, 0x40, 0x00};
        uint8_t sum = 0x55;
        for (int i = 0; i < 9; i++) sum += cal[i];
        cal[9] = sum;
        wm_acc_cal c;
        CHECK(wm_acc_cal_parse(cal, sizeof cal, &c));
        for (int i = 0; i < 3; i++) CHECK(NEAR(c.zero[i], 512.f, 0.5f) && NEAR(c.one_g[i], 683.f, 0.5f));
        cal[9] ^= 1;
        CHECK(!wm_acc_cal_parse(cal, sizeof cal, &c));   // the checksum
        cal[9] ^= 1, cal[4] = 0x7F;                      // 1 G of x below its zero: not a G's span
        CHECK(!wm_acc_cal_parse(cal, sizeof cal, &c));
        CHECK(!wm_acc_cal_parse(cal, 9, &c));
        // A real remote's block, read from this one's EEPROM (04/12/2026, DolphinBar): zero 472/474/476, 1 G
        // 570/568/570 — spans 98/94/94. The old [100, 250] window rejected it, the session fell back to the
        // ADXL330 datasheet's 171, every sample failed the tilt gate and hardware run 1b steered nowhere: the
        // window now takes what remotes really store.
        uint8_t real[10] = {0x76, 0x76, 0x77, 0x08, 0x8E, 0x8E, 0x8E, 0x22, 0x40, 0xCC};
        CHECK(wm_acc_cal_parse(real, sizeof real, &c));
        CHECK(NEAR(c.zero[0], 472.f, 0.5f) && NEAR(c.zero[1], 474.f, 0.5f) && NEAR(c.zero[2], 476.f, 0.5f));
        CHECK(NEAR(c.one_g[0], 570.f, 0.5f) && NEAR(c.one_g[1], 568.f, 0.5f) && NEAR(c.one_g[2], 570.f, 0.5f));
        // At rest flat it reads 1 G out of the face, the pose the whole chain starts from
        int flat[3] = {473, 475, 571};
        float g[3];
        wm_acc_g(flat, &c, g);
        CHECK(NEAR(g[0], 0.f, 0.05f) && NEAR(g[1], 0.f, 0.05f) && NEAR(g[2], 1.f, 0.05f));
        wm_acc_cal_default(&c);   // the typical remote's own when no calibration reads (the datasheet's 171 is not)
        for (int i = 0; i < 3; i++) CHECK(NEAR(c.zero[i], 512.f, 0.5f) && NEAR(c.one_g[i] - c.zero[i], 100.f, 0.5f));
        int raw[3] = {512, 512 + 100, 512 - 100};
        float d[3];
        wm_acc_g(raw, &c, d);
        CHECK(NEAR(d[0], 0.f, 0.01f) && NEAR(d[1], 1.f, 0.01f) && NEAR(d[2], -1.f, 0.01f));
    }

    // ---- the MotionPlus frame: 14-bit channels, the slow bits, the passthrough and invalid flags
    {
        uint8_t e[6] = {0x55, 0x80, 0x00, 0x83, 0x7D, 0x3E};   // yaw 0x2055 slow, roll 0x1F80 fast + ext, pitch 0x0F00 slow
        wm_mp_frame f;
        CHECK(wm_mp_parse(e, &f));
        CHECK(f.yaw == 0x2055 && f.roll == 0x1F80 && f.pitch == 0x0F00);
        CHECK(f.slow[0] && !f.slow[1] && f.slow[2]);   // yaw slow (byte 3 bit 1), roll fast (byte 4 bit 1), pitch slow (byte 3 bit 0)
        CHECK(f.ext == 1);
        e[5] |= 0x01;   // byte 5's bit 0: a frame not to be trusted
        CHECK(!wm_mp_parse(e, &f));
        // 20 counts from rest: 1.45 deg/s at the slow scale, 6.6 at the fast one (Wiibrew's own worked example)
        CHECK(NEAR(wm_mp_dps(20, 1), 1.45f, 0.01f) && NEAR(wm_mp_dps(20, 0), 6.6f, 0.02f));
        CHECK(NEAR(wm_mp_dps(13.768f, 1), 1.f, 1e-4f) && NEAR(wm_mp_dps(3.029f, 0), 1.f, 1e-4f));
    }

    // ---- the MotionPlus' zero, learned while it lies still
    {
        wm_rest r;
        wm_rest_start(&r);
        for (int i = 0; i < 3; i++) CHECK(NEAR(r.zero[i], (float)WM_MP_REST, 0.01f));   // Wiibrew's rest reading first
        int still[3] = {8100, 8050, 7990};
        for (int i = 0; i < WM_REST_N; i++) wm_rest_update(&r, still);
        CHECK(r.have);
        for (int i = 0; i < 3; i++) CHECK(NEAR(r.zero[i], (float)still[i], 0.01f));
        // a moving remote starts the window again and learns nothing new
        int moved[3] = {8100, 8050, 7990};
        for (int i = 0; i < WM_REST_N - 1; i++) wm_rest_update(&r, moved);
        moved[2] += WM_REST_SPREAD + 1;
        wm_rest_update(&r, moved);
        CHECK(r.n == 0);
        // steady again but 237 counts past rest on z: a slow turn, not rest, and the zero keeps the old one
        int turn[3] = {8100, 8050, 8300};
        for (int i = 0; i < WM_REST_N; i++) wm_rest_update(&r, turn);
        for (int i = 0; i < 3; i++) CHECK(NEAR(r.zero[i], (float)still[i], 0.01f));   // not taken
    }

    // ---- the grips' axis maps, against the chain the runtime computes for any other controller
    //
    // A controller SDL's Wii driver would report: the remote held as a pointer, face up, front toward the screen.
    // SDL's driver hands its sensors to SDL's own axes (its HandleWiiRemoteAccelData and HandleMotionPlusData), and
    // input.c's input_motion_axes turns those into the Switch frame. wm_motion(wm_map_point, ...) must agree with
    // that chain, and wm_motion(wm_map_wheel, ...) must be the same for the wheel grip.
    {
        const float push[3] = {0.3f, -0.2f, 0.9f};                 // G, as the remote's chip reads them
        const float rot[3] = {1.1f, -2.2f, 3.3f};                 // rad/s about the remote's x, y, z (pitch, roll, yaw)
        // SDL's driver: accel (-x, z, y) as a push in m/s^2, gyro (-pitch, yaw, roll) in its own axes
        float sdl_a[3] = {-push[0], push[2], push[1]}, sdl_g[3] = {-rot[0], rot[2], rot[1]};
        // input_motion_axes (input.c): Switch acc = (-a_x, a_z, -a_y) in G, gyro = (g_x, -g_z, g_y)
        float chain_acc[3] = {-sdl_a[0], sdl_a[2], -sdl_a[1]}, chain_gyro[3] = {sdl_g[0], -sdl_g[2], sdl_g[1]};
        float acc[3], gyro[3], zero[3] = {0, 0, 0}, one[3] = {0, 0, 1}, axle[3] = {-1.f, 0.f, 0.f};
        wm_motion(wm_map_point, push, rot, acc, gyro);
        for (int i = 0; i < 3; i++) CHECK(NEAR(acc[i], chain_acc[i], 1e-5f) && NEAR(gyro[i], chain_gyro[i], 1e-5f));
        // The wheel grip: flat face up still reads the Switch frame's rest state, and turning the wheel about the
        // remote's length (the axle) reads on the Switch frame's y, as it does for a Pro Controller tilted the same way
        wm_motion(wm_map_wheel, one, zero, acc, gyro);
        CHECK(NEAR(acc[0], 0.f, 1e-6f) && NEAR(acc[1], 0.f, 1e-6f) && NEAR(acc[2], -1.f, 1e-6f));
        // turning the wheel right: -1 rad/s about the remote's x (its front points left, so about the axle this is
        // the MotionPlus' pitch channel), and the Switch frame's y sees +1 rad/s
        wm_motion(wm_map_wheel, one, axle, acc, gyro);
        CHECK(NEAR(gyro[0], 0.f, 1e-6f) && NEAR(gyro[1], 1.f, 1e-6f) && NEAR(gyro[2], 0.f, 1e-6f));
        CHECK(NEAR(acc[2], -1.f, 1e-6f));
        // both maps keep the gyro a proper rotation (det +1), and the accel map is its mirror (det -1): a push turned
        // into gravity-read is a negation, s2_motion's way (s2_map_pair's accel channels are negative for the same
        // reason). Any other determinant and the gyro would not keep the accel's frame.
        const int8_t *maps[2] = {wm_map_wheel, wm_map_point};
        for (int m = 0; m < 2; m++)
            for (int part = 0; part < 2; part++) {
                float mat[3][3] = {{0}};
                for (int i = 0; i < 3; i++) {
                    int c = maps[m][i + 3 * part];
                    mat[i][(c < 0 ? -c : c) - 1 - 3 * part] = c < 0 ? -1.f : 1.f;
                }
                float det = mat[0][0] * (mat[1][1] * mat[2][2] - mat[1][2] * mat[2][1]) -
                            mat[0][1] * (mat[1][0] * mat[2][2] - mat[1][2] * mat[2][0]) +
                            mat[0][2] * (mat[1][0] * mat[2][1] - mat[1][1] * mat[2][0]);
                CHECK(NEAR(det, part ? 1.f : -1.f, 1e-6f));
            }
        CHECK(wm_map_of("wheel") == wm_map_wheel && wm_map_of("point") == wm_map_point && wm_map_of("") == wm_map_wheel);
        CHECK(wm_map_of(NULL) == wm_map_wheel);
    }

    // ---- motion steering without a MotionPlus: the gravity estimate's follower and its rate
    {
        wm_tilt t;
        wm_tilt_reset(&t);
        // a rotation about the Switch frame's x at 1.5 rad/s, from flat: gravity-read (0, -sin, -cos). The estimate
        // chases a rotating direction at the same angular rate at a constant lag, so the rate is exactly (1.5, 0, 0)
        // in the steady state, at any angle — not only near rest
        double omega = 1.5;
        uint64_t at = 0;
        float out[3];
        for (int i = 0; i < 100; i++) {
            double th = omega * (double)at / 1e9;
            float acc[3] = {0.f, -(float)sin(th), -(float)cos(th)};
            wm_tilt_update(&t, acc, at, out);
            at += 10000000ull;   // the remote's ~100 Hz
        }
        CHECK(NEAR(out[0], 1.5f, 0.05f) && NEAR(out[1], 0.f, 0.05f) && NEAR(out[2], 0.f, 0.05f));
        // the same far from flat
        wm_tilt_reset(&t);
        at = 2000000000ull;   // theta ~ 3 rad already
        for (int i = 0; i < 100; i++) {
            double th = omega * (double)at / 1e9;
            float acc[3] = {0.f, -(float)sin(th), -(float)cos(th)};
            wm_tilt_update(&t, acc, at, out);
            at += 10000000ull;
        }
        CHECK(NEAR(out[0], 1.5f, 0.05f));
        // the 10-bit quantisation jitter around the neutral: a raw derivative of two samples 10 ms apart would read
        // steps of about +/-1 rad/s and wander the fusion's integrator around the neutral (hardware run 2's first
        // complaint); the follower must leave the rate a tenth of that or less
        wm_tilt_reset(&t);
        at = 0;
        for (int i = 0; i < 400; i++) {
            float acc[3] = {0.f, (i & 1) * 0.011f, -1.f};   // one count of y, alternating
            wm_tilt_update(&t, acc, at, out);
            at += 10000000ull;
        }
        CHECK(fabsf(out[0]) < 0.15f && fabsf(out[1]) < 0.15f && fabsf(out[2]) < 0.15f);
        // a swing (|a| far from 1 G) decays the rate and does not spike when it ends
        wm_tilt_reset(&t);
        at = 0;
        for (int i = 0; i < 100; i++) {
            float acc[3] = {0.f, 0.f, -1.f};
            wm_tilt_update(&t, acc, at, out);
            at += 10000000ull;
        }
        for (int i = 0; i < 200; i++) {   // half a second swung: the rate is gone
            float acc[3] = {1.8f, 0.f, -0.9f};
            wm_tilt_update(&t, acc, at, out);
            at += 10000000ull;
        }
        CHECK(NEAR(out[0], 0.f, 1e-5f) && NEAR(out[1], 0.f, 1e-5f) && NEAR(out[2], 0.f, 1e-5f));
        for (int i = 0; i < 100; i++) {   // back to gravity, same pose: no jolt, the estimate never went stale
            float acc[3] = {0.f, 0.f, -1.f};
            wm_tilt_update(&t, acc, at, out);
            at += 10000000ull;
        }
        CHECK(fabsf(out[0]) < 0.6f && fabsf(out[1]) < 0.6f && fabsf(out[2]) < 0.6f);
        // a gap in the samples with a 45-degree turn in it: the turn is credited back at the catch-up pace over
        // the samples that follow — the integral of the rate over the catch-up is the whole turn, so the fusion's
        // integrator receives it in full and fast (run 4's ~0.3 s lag was a one-sample snap the rate clamp cut)
        at += 500000000ull;
        float acc[3] = {0.f, -0.7f, -0.7f};
        double credit = 0;
        for (int i = 0; i < 40; i++) {
            wm_tilt_update(&t, acc, at, out);
            credit += out[0] * 0.010;
            at += 10000000ull;
        }
        CHECK(NEAR(credit, 0.785, 0.15) && fabsf(out[1]) < 0.1f && fabsf(out[2]) < 0.1f);
    }

    // ---- the wheel's response: the deadzone, the curve and the saturation around a neutral learned in hand
    {
        wm_tilt t;
        float out[3], a[3], g[3], flat[3] = {0.f, 0.f, -1.f};
        uint64_t at = 0;
        // without a button ever pressed (the remote parked on the desk), the neutral never seeds and the emission
        // is the raw estimate: the desk pose must not become the wheel's center
        wm_tilt_reset(&t);
        for (int i = 0; i < 200; i++) {
            wm_tilt_update(&t, flat, at, out);
            wm_tilt_steer(&t, at, a, g);
            at += 10000000ull;
        }
        CHECK(!t.seeded && NEAR(a[2], -1.f, 1e-5f));
        // in hand (a button seen): a second of stillness at flat seeds the neutral, and the deadzone emits exactly
        // it — the game sees its own captured neutral and drives straight (run 3's "not enough margin")
        wm_tilt_reset(&t);
        t.hand_until = 1ull << 60;
        for (int i = 0; i < 200; i++) {
            wm_tilt_update(&t, flat, at, out);
            wm_tilt_steer(&t, at, a, g);
            at += 10000000ull;
        }
        CHECK(t.seeded);
        CHECK(NEAR(a[0], 0.f, 1e-4f) && NEAR(a[1], 0.f, 1e-4f) && NEAR(a[2], -1.f, 1e-4f));
        CHECK(fabsf(g[0]) < 0.05f && fabsf(g[1]) < 0.05f && fabsf(g[2]) < 0.05f);
        // a 10-degree roll, beyond the deadzone and past the near-guard (so the neutral stays): the curve emits
        // 60*((10-5)/55)^1.6 = 1.3 degrees — small rolls read far smaller, run 4's ask
        float roll10[3] = {0.f, -(float)sin(10.f * WM_DEG), -(float)cos(10.f * WM_DEG)};
        for (int i = 0; i < 150; i++) {
            wm_tilt_update(&t, roll10, at, out);
            wm_tilt_steer(&t, at, a, g);
            at += 10000000ull;
        }
        float ang = acosf(a[0] * 0.f + a[1] * 0.f + a[2] * -1.f) / WM_DEG;   // the angle from flat
        CHECK(NEAR(ang, 1.3f, 0.7f));
        // a 90-degree hold: saturated at WM_WHEEL_MAX_DEG, so full lock asks for a real big roll
        float roll90[3] = {0.f, -1.f, 0.f};
        for (int i = 0; i < 150; i++) {
            wm_tilt_update(&t, roll90, at, out);
            wm_tilt_steer(&t, at, a, g);
            at += 10000000ull;
        }
        ang = acosf(-a[2]) / WM_DEG;
        CHECK(NEAR(ang, 60.f, 0.5f));
        // still in hand near the neutral (5 degrees, within the near-guard): the center follows the held pose over
        // ~3 s of stillness — the natural hold becomes the new straight
        float roll5[3] = {0.f, -(float)sin(5.f * WM_DEG), -(float)cos(5.f * WM_DEG)};
        for (int i = 0; i < 400; i++) {
            wm_tilt_update(&t, roll5, at, out);
            wm_tilt_steer(&t, at, a, g);
            at += 10000000ull;
        }
        float nd = acosf(-t.neutral[2]) / WM_DEG;   // the neutral itself, moved off flat toward the pose
        CHECK(nd > 2.f && nd < 5.f);
        float dotn = a[0] * t.neutral[0] + a[1] * t.neutral[1] + a[2] * t.neutral[2];
        CHECK(acosf(dotn) / WM_DEG < (float)WM_WHEEL_DEADZONE_DEG + 1.f);   // and the emission sits in its deadzone
        // a swing, |a| far from 1 G: what is emitted stays a unit vector (the fusion's gravity window never
        // closes — the stuck-of-run-3 fix) and the rate falls to zero, the pair frozen and consistent
        float swung[3] = {1.8f, 0.f, -0.9f};
        for (int i = 0; i < 30; i++) {
            wm_tilt_update(&t, swung, at, out);
            wm_tilt_steer(&t, at, a, g);
            at += 10000000ull;
        }
        float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        CHECK(NEAR(n, 1.f, 1e-4f));
        CHECK(fabsf(g[0]) < 0.05f && fabsf(g[1]) < 0.05f && fabsf(g[2]) < 0.05f);
    }

    // ---- the shake: Mario Kart Wii's flick trick, on the |a| the steering above never reads. The levels are the
    // guided probe's measurements of 05/12/2026: driving 1.28 G, rumble 1.62, hard whips 2.22, flicks 4.5-8.5
    {
        wm_shake k;
        wm_shake_reset(&k);
        uint64_t at = 1000000000ull;
        float drive[3] = {0.2f, 0.9f, 0.5f}, rumble[3] = {0.7f, 1.1f, 0.8f}, whip[3] = {1.5f, 1.4f, 0.9f};
        CHECK(wm_shake_update(&k, drive, at) == 0);                       // |a| 1.05 G
        CHECK(wm_shake_update(&k, rumble, at + 10000000ull) == 0);        // 1.53 G, the motor on
        CHECK(wm_shake_update(&k, whip, at + 20000000ull) == 0);          // 2.24 G, a hard 180-degree whip
        float flick[3] = {2.2f, 1.9f, 1.4f};                             // 3.25 G, a committed flick
        CHECK(wm_shake_update(&k, flick, at + 30000000ull) == 1);        // latches
        CHECK(wm_shake_update(&k, flick, at + 40000000ull) == 0);        // the cooldown: one flick one line
        CHECK(wm_shake_update(&k, flick, at + 450000000ull) == 0);       // still inside 500 ms
        CHECK(wm_shake_update(&k, flick, at + 540000000ull) == 1);       // past it: the next flick
        wm_shake_reset(&k);
        float edge[3] = {2.9f, 0.f, 0.f};
        CHECK(wm_shake_update(&k, edge, at) == 0);                       // under the threshold: no
        edge[0] = 3.0f;
        CHECK(wm_shake_update(&k, edge, at + 1000000ull) == 1);          // at it: yes — a flick clears it 2x
        wm_shake_reset(&k);
        float alone[3] = {0.f, 3.2f, 0.f};                               // the magnitude alone decides, the
        CHECK(wm_shake_update(&k, alone, at) == 1);                     // axis never enters
        // the emission's gain: 1 through everything a race makes, the measured truth above the threshold
        CHECK(NEAR(wm_shake_gain(drive), 1.f, 1e-5f));                   // driving
        CHECK(NEAR(wm_shake_gain(rumble), 1.f, 1e-5f));                  // rumble on, in hand
        CHECK(NEAR(wm_shake_gain(whip), 1.f, 1e-5f));                   // the hard whip
        CHECK(NEAR(wm_shake_gain(flick), 3.2263f, 0.001f));              // the flick itself, unclamped
        CHECK(NEAR(wm_shake_gain(alone), 3.2f, 1e-5f));                  // any axis
        float saturated[3] = {5.6f, 5.6f, 5.6f};                         // the sensor saturating past 9.7 G
        CHECK(NEAR(wm_shake_gain(saturated), WM_SHAKE_CAP_G, 1e-5f));   // capped at a controller's ceiling
    }

    // ---- the rumble: the motor follows the game's ask as a held envelope, never its pulse train. The hold is the
    // motor's own response time (a Wiimote motor spins up and down through ~0.1 s) and coherence on any link (run
    // 15's inverted rumble was the transport's gap-dependent tick, fixed there; a link that does fall behind
    // delivers the envelope, never a pile of stale toggles). On wants WM_RUMBLE_ON_MS, off quiet WM_RUMBLE_OFF_MS.
    {
        wm_rumble r;
        wm_rumble_reset(&r);
        uint64_t at = 1000000000ull;
        CHECK(wm_rumble_update(&r, 1, at) == 0);                        // the ask first held: nothing sent
        CHECK(wm_rumble_update(&r, 1, at + 149000000ull) == 0);        // one ms short of WM_RUMBLE_ON_MS
        CHECK(wm_rumble_update(&r, 1, at + 150000000ull) == 1);        // on: the ask held the whole hold
        CHECK(r.motor == 1);
        CHECK(wm_rumble_update(&r, 1, at + 200000000ull) == 0);        // already on: nothing to send
        CHECK(wm_rumble_update(&r, 0, at + 300000000ull) == 0);        // quiet asks; the motor holds through
        CHECK(wm_rumble_update(&r, 1, at + 310000000ull) == 0);        // a flicker back on: no change to send
        CHECK(wm_rumble_update(&r, 0, at + 500000000ull) == 0);        // quiet again: the hold restarts here
        CHECK(wm_rumble_update(&r, 0, at + 799000000ull) == 0);        // one ms short of WM_RUMBLE_OFF_MS
        CHECK(wm_rumble_update(&r, 0, at + 800000000ull) == 1);        // off: quiet held the whole hold
        CHECK(r.motor == 0 && r.want == 0);
        CHECK(wm_rumble_update(&r, 1, at + 900000000ull) == 0);        // and on again wants its own hold
        CHECK(r.motor == 0);                                           // the motor never flips on a sample
    }

    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
