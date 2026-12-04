// Wii Remotes over USB HID (wiimote_hid.c: a Mayflash DolphinBar in mode 4, or a Bluetooth driver's device): the
// session that speaks the remote's protocol (wiimote_proto.h, Wiibrew's and SDL's reverse engineering) and shows
// each remote as a virtual SDL gamepad with a gyro and an accelerometer — players, button layout, rumble and motion
// then work as for any other gamepad, and a remote with a MotionPlus (or without one, its accelerometer carrying the
// tilt) feeds the six-axis sensor, which is MKW's motion steering. MKW_WIIMOTE=1 (Settings > Controls) turns it on;
// everything here runs on the transport's thread, never the game's.
#pragma once
#include <stddef.h>
#include <stdint.h>

void wiimote_start(void);   // input.c's start: the transport's thread, when MKW_WIIMOTE=1
int wiimote_connected(void);   // --probe-wiimote's cue: a remote got through the handshake and is playing
float wiimote_shake_peak(void);   // --probe-wiimote's verdict: the strongest |a| any session has read, G
void wiimote_census_all(int on);   // --probe-wiimote: every second's report counts and strongest push, gates off

// ---- between a transport and wiimote.c

typedef struct WmLink WmLink;       // one connected remote, the transport's
typedef struct WmSession WmSession;
typedef struct {
    int (*write)(WmLink *l, const uint8_t *d, size_t n);   // one output report (padded to 22 bytes); 0 on failure
    void (*pump)(WmLink *l, int ms);   // the transport's events for up to ms (input reports reach the session from here)
} WmLinkOps;

WmSession *wiimote_new(WmLink *l, const WmLinkOps *ops, int trace);   // NULL when out of memory
// The remote's init: the extension port's handshake, a MotionPlus' activation, the accelerometer's own calibration,
// the report mode and the player LED; the pad appears here. 0 when nothing answers (an empty DolphinBar slot): the
// transport closes the link.
int wiimote_handshake(WmSession *s);
void wiimote_report(WmSession *s, const uint8_t *d, size_t n, uint64_t at);   // one input report, its id first
void wiimote_tick(WmSession *s);   // a read that timed out: rumble changes, a silent remote's report mode again
void wiimote_close(WmSession *s);   // the link is gone: its gamepad goes
