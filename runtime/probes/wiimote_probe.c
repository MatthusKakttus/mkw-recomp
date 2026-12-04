// --probe-wiimote: the session's own view of a flick of the remote, with no game and no Python: the exact delivery
// path a race runs — wiimote_hid.c's transport, wiimote.c's session, every second's census on the console as it
// happens (reports by id, the strongest push with the raw counts that made it).
// Why: hardware runs 7-12 searched the delivery path for an attenuation that never existed — python-hidapi read
// the same hard flicks at 6.96 G while the session's census sat silent, and this probe's ungated second run read
// strongest 0.00 G, raw 0 0 0: no sample at all, which unmasked the spill's dead switch (shake_on's calloc-zero
// cache beside cfg_version's 0, wiimote.c). With the switch fixed it read 8.3 G, matching the external reader —
// the transport and session are proven on hardware, and this stays as their self-test: a "no trick" report now has
// one command that says which side of the remote the fault is on.
// How: build/mkw --probe-wiimote, a remote synced to the bar; flick hard when the console says the remote
// connected, ~15 s. Verdicts: ~7 G and raw counts swinging from the calibration zero toward 1023, the path is
// clean; ~1.0 G and raw counts flat through the flick, the read; raw swinging but G flat, the conversion.
#include <SDL3/SDL.h>
#include <stdio.h>

#include "host.h"
#include "platform/platform.h"
#include "wiimote.h"
#include "wiimote_proto.h"

enum { WAIT_S = 30, FLICK_S = 15 };

int probe_wiimote(void) {
    if (!SDL_Init(SDL_INIT_GAMEPAD)) {   // as input.c's start: the session attaches a virtual gamepad
        printf("probe-wiimote: SDL gamepad init failed (%s)\n", SDL_GetError());
        return 1;
    }
    // The transport as a race starts it, its trace on (the census lines land on the console too), and the flick
    // spill forced on: a player's MKW_WIIMOTE_SHAKE=0 must not turn the probe into a silent nothing. The census
    // prints every second (hw12's lesson: its 1.5 G gate hid exactly the attenuated case the probe exists to catch)
    plat_setenv("MKW_WIIMOTE", "2");
    plat_setenv("MKW_WIIMOTE_SHAKE", "1");
    wiimote_census_all(1);
    printf("probe-wiimote: waiting up to %d s for a remote (a DolphinBar in mode 4, one synced to its slot)\n",
           WAIT_S);
    fflush(stdout);
    wiimote_start();
    int on = 0;
    for (int i = 0; i < WAIT_S && !on; i++) {
        plat_wait_ns(1000000000ull);
        on = wiimote_connected();   // not the bar's slot LEDs: they say nothing about the session
    }
    if (!on) {
        printf("probe-wiimote: no remote connected\n");
        fflush(stdout);
        return 1;
    }
    printf("probe-wiimote: flick now, hard, like a trick — %d s\n", FLICK_S);
    fflush(stdout);
    for (int i = 0; i < FLICK_S; i++) plat_wait_ns(1000000000ull);
    float peak = wiimote_shake_peak();
    if (peak >= WM_SHAKE_G)
        printf("probe-wiimote: the session's own read saw %.1f G: the delivery path is clean; "
               "what changes is the game's presence\n", (double)peak);
    else if (peak < 1.5f)
        printf("probe-wiimote: the session's own read stayed under 1.5 G: it attenuates — the raw counts in the log "
               "say whether the bytes arrive small (SDL's read) or big (the conversion)\n");
    else
        printf("probe-wiimote: the session's own read peaked at %.1f G, under the %.0f G threshold: partly eaten — "
               "the raw counts in the log\n", (double)peak, (double)WM_SHAKE_G);
    printf("probe-wiimote: done (the log carries the second-by-second census)\n");
    fflush(stdout);   // the exe is a GUI-subsystem app: nothing waits for it or flushes for it (run hw12's lesson)
    return 0;
}
