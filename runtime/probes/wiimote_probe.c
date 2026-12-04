// --probe-wiimote: the session's own view of the remote, with no game and no Python: the exact delivery path a
// race runs — wiimote_hid.c's transport, wiimote.c's session, every second's census on the console as it happens
// (reports by id, the strongest push with the raw counts that made it), and now the way out: five rumble
// on/offs, whose asks the log times and whose writes the writer names when a link is slow.
// Why: hardware runs 7-12 searched the delivery path for an attenuation that never existed — python-hidapi read
// the same hard flicks at 6.96 G while the session's census sat silent, and this probe's ungated second run read
// strongest 0.00 G, raw 0 0 0: no sample at all, which unmasked the spill's dead switch (shake_on's calloc-zero
// cache beside cfg_version's 0, wiimote.c). With the switch fixed it read 8.3 G, matching the external reader —
// and hardware run 15 then found the rumble inverted and seconds late over a Bluetooth pairing, which nothing
// instrumented: the flick proves the way in, this rumble phase the way out.
// How: build/mkw --probe-wiimote, a remote synced to the bar's slot or paired to the OS's Bluetooth; flick hard
// when the console says the remote connected, then watch the motor through the five on/offs, ~15 s + 10 s.
// Verdicts: ~7 G and raw counts swinging from the calibration zero toward 1023, the way in is clean; ~1.0 G and
// raw counts flat through the flick, the read; raw swinging but G flat, the conversion. The motor: it follows
// the asks' envelope within the hold (on after 150 ms of ask, off after 300 ms of quiet, wiimote_proto.h) — a
// motor that never moves says the tick never ran (the gap-dependent bug of run 15), a "failed" write line says
// the way out.
#include <SDL3/SDL.h>
#include <stdio.h>

#include "host.h"
#include "platform/platform.h"
#include "wiimote.h"
#include "wiimote_proto.h"

enum { WAIT_S = 30, FLICK_S = 15, RUMBLE_N = 5 };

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
    printf("probe-wiimote: waiting up to %d s for a remote (a DolphinBar in mode 4, or one paired to the OS's "
           "Bluetooth)\n", WAIT_S);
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
        wiimote_stop();   // the transport leaves now, not when the process's end takes its threads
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
    // The rumble: the way out — an output report and the motor it drives, what the flick cannot test. Five
    // on/offs, one a second, the log timing each ask; the session's hold paces the motor (on after 150 ms of ask,
    // off after 300 ms of quiet, wiimote_proto.h) and the writer names a write that costs more than 5 ms or fails.
    // Watch the motor: it should follow the asks' envelope within the hold — a motor that never moves while the
    // asks go by is the tick that never ran (hardware run 15's bug), and the log's lines say which side.
    printf("probe-wiimote: rumble next: the motor on and off, %d times, about a second each — watch the remote\n",
           RUMBLE_N);
    fflush(stdout);
    SDL_PumpEvents();
    SDL_Gamepad *pad = NULL;
    int n = 0;
    SDL_JoystickID *ids = SDL_GetGamepads(&n);
    for (int i = 0; ids && i < n && !pad; i++) {   // our virtual pad: Nintendo's ids, the remote's own name
        SDL_Gamepad *g = SDL_OpenGamepad(ids[i]);
        if (g && SDL_GetGamepadVendor(g) == WM_VENDOR_ID && SDL_GetGamepadProduct(g) == 0x2069) pad = g;
        else if (g) SDL_CloseGamepad(g);
    }
    SDL_free(ids);
    for (int i = 0; pad && i < RUMBLE_N; i++) {
        printf("probe-wiimote: rumble on (%d of %d)\n", i + 1, RUMBLE_N);
        fflush(stdout);
        SDL_RumbleGamepad(pad, 0xFFFF, 0xFFFF, 5000);
        plat_wait_ns(1000000000ull);
        printf("probe-wiimote: rumble off\n");
        fflush(stdout);
        SDL_RumbleGamepad(pad, 0, 0, 5000);
        plat_wait_ns(1000000000ull);
    }
    if (pad) SDL_CloseGamepad(pad);
    else {
        printf("probe-wiimote: no gamepad of ours to rumble (the session's pad did not appear)\n");
        fflush(stdout);
    }
    printf("probe-wiimote: done (the log carries the census and the rumble's timed asks)\n");
    fflush(stdout);   // the exe is a GUI-subsystem app: nothing waits for it or flushes for it (run hw12's lesson)
    wiimote_stop();   // the goodbye: the remote's LEDs off, as the game leaves them (wiimote.c)
    return 0;
}
