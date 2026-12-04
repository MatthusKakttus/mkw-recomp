// Wii Remotes as USB HID devices (wiimote.h): a Mayflash DolphinBar in mode 4 passes the remote's Bluetooth HID
// reports on as USB HID under Nintendo's ids, and a Windows Bluetooth driver (HIDWiimote) presents the same, so
// SDL's HIDAPI — already in the binary (renhdrum_recomp_bridge_win.c loads it) — finds them by vendor 0x057E and
// product 0x0306 (the Remote Plus' 0x0330). Windows' own Bluetooth stack exposes no HID device for a remote, so on
// Windows the bar or such a driver is the way; on Linux the kernel's hid-wiimote claims both, which a follow-up
// transport would read instead. One reader thread per remote, everything but its own HID reads on it. A device that
// answers nothing (an empty bar slot, the bar not in mode 4) waits longer before each further probe; a remote that
// played and left is probed again as soon as it reappears.
#include <SDL3/SDL.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "cfg.h"
#include "host.h"
#include "platform/platform.h"
#include "wiimote.h"
#include "wiimote_proto.h"

enum { WM_SCAN_NS = 1000000000ull, WM_PROBE_NS = 5000000000ull, WM_PROBE_MAX_NS = 60000000000ull,
       WM_HINT_NS = 15000000000ull, WM_READ_MS = 20, WM_PATH = 256 };

typedef struct WmHidSlot {
    char path[WM_PATH];   // the device's HID path: what reappears when a remote connects again
    _Atomic int32_t running;   // a device thread is on it (the scan leaves it alone)
    uint64_t probe_again;      // not before this (SDL ticks ns): a failed probe's backoff
    int fails;                 // probes in a row that answered nothing (a clean play resets it)
    int played;                // a session ever got through the handshake on it
    struct WmHidSlot *next;
} WmHidSlot;

struct WmLink {
    SDL_hid_device *dev;
    WmSession *session;
    int trace;
};

static PlatMutex lock = PLAT_MUTEX_INIT;   // the list below
static WmHidSlot *slots;
static int trace;

static int hid_write(WmLink *l, const uint8_t *d, size_t n) {
    uint8_t b[WM_REPORT_MAX] = {0};   // the interface's reports are 22 bytes, zero-padded
    memcpy(b, d, n < sizeof b ? n : sizeof b);
    return SDL_hid_write(l->dev, b, sizeof b) == (int)sizeof b;
}

// One read, its reports to the session, and the session's tick when it times out (harmless mid-handshake: the tick
// only touches a pad that exists)
static void hid_pump(WmLink *l, int ms) {
    uint8_t buf[WM_REPORT_MAX];
    int n = SDL_hid_read_timeout(l->dev, buf, sizeof buf, ms);
    if (n > 0 && l->session) wiimote_report(l->session, buf, (size_t)n, SDL_GetTicksNS());
    else if (!n && l->session) wiimote_tick(l->session);
}

// One remote: open, the handshake, then its reports until the device goes. Slots are never taken off the list (a
// path that stays gone costs nothing), so this only marks the slot free and sets when it may be probed again.
static void hid_dev(void *arg) {
    WmHidSlot *slot = arg;
    int played = 0;
    SDL_hid_device *dev = SDL_hid_open_path(slot->path);
    if (!dev) {
        if (trace) rt_log("input: Wii Remote: the HID device could not be opened (%s)", SDL_GetError());
    } else {
        WmLink link = {dev, NULL, trace};
        static const WmLinkOps ops = {hid_write, hid_pump};
        WmSession *s = wiimote_new(&link, &ops, trace);
        if (s) {
            link.session = s;
            if ((played = wiimote_handshake(s))) {
                // Playing now, not only once the device goes: --probe-wiimote's cue reads it (wiimote_connected),
                // and a session that is live must not read as absent
                plat_mutex_lock(&lock);
                slot->played = 1;
                plat_mutex_unlock(&lock);
                for (;;) {
                    uint8_t buf[WM_REPORT_MAX];
                    int n = SDL_hid_read_timeout(dev, buf, sizeof buf, WM_READ_MS);
                    if (n < 0) break;   // the device is gone
                    if (n > 0) wiimote_report(s, buf, (size_t)n, SDL_GetTicksNS());
                    else wiimote_tick(s);
                }
            }
            wiimote_close(s);
        }
        SDL_hid_close(dev);
    }
    atomic_store(&slot->running, 0);
    plat_mutex_lock(&lock);
    slot->fails = played ? 0 : slot->fails + 1;   // it played: whatever comes next is new, not the same dead slot
    slot->played |= played;
    uint64_t backoff = (uint64_t)WM_PROBE_NS << (slot->fails > 4 ? 4 : slot->fails);
    slot->probe_again = SDL_GetTicksNS() + (played ? 0 : backoff);
    if (slot->probe_again - SDL_GetTicksNS() > WM_PROBE_MAX_NS) slot->probe_again = SDL_GetTicksNS() + WM_PROBE_MAX_NS;
    plat_mutex_unlock(&lock);
}

static void scan(void) {
    SDL_hid_device_info *e = SDL_hid_enumerate(WM_VENDOR_ID, 0);
    for (; e; e = e->next) {
        if (e->product_id != WM_PID_REMOTE && e->product_id != WM_PID_REMOTE_TR) continue;
        if (strlen(e->path) >= WM_PATH) continue;
        WmHidSlot *s = NULL;
        int start = 0;
        plat_mutex_lock(&lock);
        for (WmHidSlot *t = slots; t; t = t->next)
            if (!strcmp(t->path, e->path)) {
                s = t;
                break;
            }
        if (!s) {
            s = calloc(1, sizeof *s);
            if (s) strcpy(s->path, e->path), s->next = slots, slots = s, start = 1;
        } else if (!atomic_load(&s->running) && SDL_GetTicksNS() >= s->probe_again)
            start = 1;
        if (start) atomic_store(&s->running, 1);
        plat_mutex_unlock(&lock);
        if (start && s && !plat_thread_spawn(hid_dev, s, "wiimote", 0)) {
            rt_log("input: Wii Remote: no thread for the HID device");
            atomic_store(&s->running, 0);
            plat_mutex_lock(&lock);
            s->probe_again = SDL_GetTicksNS() + WM_PROBE_NS;
            plat_mutex_unlock(&lock);
        }
    }
    SDL_hid_free_enumeration(e);
}

// Whether any device ever got through the handshake: under the lock, the slots' played flags
static int any_played(void) {
    plat_mutex_lock(&lock);
    int played = 0;
    for (WmHidSlot *s = slots; s; s = s->next) played |= s->played;
    plat_mutex_unlock(&lock);
    return played;
}

// --probe-wiimote's cue (probes/wiimote_probe.c): a remote is playing. The bar's own slot LEDs say nothing about
// the session (hardware run 11's lesson: LED 1 on with the window closed, on with another pad player 1), so the
// probe waits for this, not for a light
int wiimote_connected(void) { return any_played(); }

static void hid_scan_main(void *arg) {
    (void)arg;
    // SDL_hid_init returns 0 on success (SDL_hidapi.h), not the true of SDL_Init and the other bool APIs: the
    // inverted test was the whole reason run 1 saw no remote (03/12/2026) — the transport turned itself off
    // on success, with SDL's empty error string, the moment the DolphinBar was on
    if (SDL_hid_init() != 0) {
        rt_log("input: Wii Remotes off: SDL's HIDAPI would not start (%s)", SDL_GetError());
        return;
    }
    rt_log("input: Wii Remotes: looking for them (a DolphinBar in mode 4, one remote a slot)");
    // A bar's four HID interfaces answer nothing but the data one, so a silent probe is no news; but a player whose
    // remote never arrives deserves one line, not silence — once, after the first probes had their chance
    uint64_t start = 0;
    int hinted = 0;
    for (;;) {
        scan();
        if (!start) start = SDL_GetTicksNS();
        else if (!hinted && !any_played() && SDL_GetTicksNS() - start >= WM_HINT_NS) {
            hinted = 1;
            rt_log("input: Wii Remotes: none answered yet (a DolphinBar in mode 4, a remote synced to its slot?)");
        }
        plat_wait_ns(WM_SCAN_NS);
    }
}

// MKW_WIIMOTE (default 0; Settings > Controls): 1 on, 2 with a line per handshake step and status report. The
// transport starts at the input's start and never stops (its threads end with the process, as switch2's do).
void wiimote_start(void) {
    trace = cfg_int("MKW_WIIMOTE") >= 2;
    if (cfg_int("MKW_WIIMOTE") && !plat_thread_spawn(hid_scan_main, NULL, "wiimote", 0))
        rt_log("input: Wii Remotes off: no thread");
}
