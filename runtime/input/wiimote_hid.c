// Wii Remotes as HID devices (wiimote.h): a Mayflash DolphinBar in mode 4 passes the remote's Bluetooth HID
// reports on as USB HID under Nintendo's ids, and a remote paired in Windows' own Bluetooth settings shows up the
// same way (SDL's HIDAPI — already in the binary — finds both by vendor 0x057E and product 0x0306, the Remote
// Plus' 0x0330; hardware run 15 proved the pairing end to end, and the bar stays the surer link: its writes take
// ~1 ms). On Linux the kernel's hid-wiimote claims the device before SDL can, which a follow-up transport would
// read instead. A Bluetooth link differs in what this file owns: the reports' timing is the stack's, not ours —
// the probe of 04/12/2026 measured the writes themselves fast but the link's cadence so even that a 20 ms read
// gap happened about never, and the session's rumble, which waited for one, read seconds late and inverted (run
// 15). So the tick runs at least every 25 ms of wall time, and every write runs on a writer thread the reader
// never waits on (the control channel's scheduling is the OS's to change). And the link outlives the game — a
// remote paired to the OS stays connected — so wiimote_stop (from plat_exit) sends each session's goodbye and
// waits for the writers. One reader thread and one writer thread per remote. A device that answers nothing (an
// empty bar slot, the bar not in mode 4) waits longer before each further probe; a remote that played and left is
// probed again as soon as it reappears.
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
       WM_HINT_NS = 15000000000ull, WM_READ_MS = 20, WM_TICK_NS = 25000000ull, WM_PATH = 256, WM_QUEUE = 32,
       WM_STOP_MS = 5000 };

typedef struct WmHidSlot {
    char path[WM_PATH];   // the device's HID path: what reappears when a remote connects again
    _Atomic int32_t running;   // a device thread is on it (the scan leaves it alone)
    uint64_t probe_again;      // not before this (SDL ticks ns): a failed probe's backoff
    int fails;                 // probes in a row that answered nothing (a clean play resets it)
    int played;                // a session ever got through the handshake on it
    struct WmHidSlot *next;
} WmHidSlot;

// One link, shared by two threads: the reader finds the remote's reports, the writer sends the session's. The
// queue and the stop live under the lock; the last of the two threads to leave frees the link (refs).
struct WmLink {
    SDL_hid_device *dev;
    WmSession *session;                 // the reader's: the handshake's pump hands it what it reads
    int trace;
    PlatMutex lock;                     // the queue and the stop below
    PlatCond wake;                      // the writer sleeps on it; the reader signals what it queued
    uint8_t q[WM_QUEUE][WM_REPORT_MAX]; // output reports, padded, in flight
    int head, count;
    int stop;                           // the link's end: drain what is queued and leave
    _Atomic int32_t refs;               // the reader and the writer: the last to leave frees the link
};

static PlatMutex lock = PLAT_MUTEX_INIT;   // the list below
static WmHidSlot *slots;
static int trace;
static volatile int32_t stopped;   // wiimote_stop ran: no new links, the readers say goodbye and leave
static _Atomic int32_t readers, writers;   // the live link threads; wiimote_stop waits for them, readers first

static int hid_write(WmLink *l, const uint8_t *d, size_t n) {
    // Padded and queued, never sent here: the reader's 20 ms reads must not wait on whatever the OS's channel
    // costs a write (the control channel's scheduling is not ours to bound — measured small over Bluetooth,
    // 04/12/2026, but never ours to promise). 0 when the queue is full — the writer is stuck for a while, which
    // the session reads as no answer, the way it reads a device gone.
    uint8_t b[WM_REPORT_MAX] = {0};   // the interface's reports are 22 bytes, zero-padded
    memcpy(b, d, n < sizeof b ? n : sizeof b);
    plat_mutex_lock(&l->lock);
    if (l->count == WM_QUEUE) {
        plat_mutex_unlock(&l->lock);
        return 0;
    }
    memcpy(l->q[(l->head + l->count) % WM_QUEUE], b, sizeof b);
    l->count++;
    plat_cond_signal(&l->wake);
    plat_mutex_unlock(&l->lock);
    return 1;
}

// One read, its reports to the session, and the session's tick when it times out (harmless mid-handshake: the tick
// only touches a pad that exists)
static void hid_pump(WmLink *l, int ms) {
    uint8_t buf[WM_REPORT_MAX];
    int n = SDL_hid_read_timeout(l->dev, buf, sizeof buf, ms);
    if (n > 0 && l->session) wiimote_report(l->session, buf, (size_t)n, SDL_GetTicksNS());
    else if (!n && l->session) wiimote_tick(l->session);
}

// The writer: the queue's reports to the device, one at a time (a link's writes are ordered — every report
// carries the rumble bit). It owns the device's closing: the reader has left by the time it is asked to, and it
// drains what the reader queued on the way out, the goodbye included.
static void writer_main(void *arg) {
    WmLink *l = arg;
    for (;;) {
        plat_mutex_lock(&l->lock);
        while (!l->count && !l->stop) plat_cond_wait(&l->wake, &l->lock);
        if (!l->count) {   // the link's end, the queue drained
            plat_mutex_unlock(&l->lock);
            break;
        }
        uint8_t b[WM_REPORT_MAX];
        memcpy(b, l->q[l->head], sizeof b);
        l->head = (l->head + 1) % WM_QUEUE, l->count--;
        plat_mutex_unlock(&l->lock);
        uint64_t t0 = SDL_GetTicksNS();
        int ok = SDL_hid_write(l->dev, b, sizeof b) == (int)sizeof b;
        double ms = (double)(SDL_GetTicksNS() - t0) / 1e6;
        // The bar's writes take ~1 ms and a Bluetooth link's measured under 5 (the probe, 04/12/2026) — a write
        // that costs more is the link going wrong, so it is named, not guessed at
        if (l->trace && (ms >= 5.0 || !ok))
            rt_log("input: Wii Remote: the write of report 0x%02x %s, %.0f ms", b[0], ok ? "went out" : "failed", ms);
    }
    SDL_hid_close(l->dev);   // the reader is gone by now: the device is the writer's to close
    atomic_fetch_sub(&writers, 1);
    if (atomic_fetch_sub(&l->refs, 1) == 1) free(l);
}

// One remote: open, the handshake, then its reports until the device goes or the process stops. Slots are never
// taken off the list (a path that stays gone costs nothing), so this only marks the slot free and sets when it may
// be probed again. The link is shared with the writer thread, which outlives this frame: it closes the device, and
// the last of the two threads frees the link.
static void hid_dev(void *arg) {
    WmHidSlot *slot = arg;
    int played = 0;
    SDL_hid_device *dev = SDL_hid_open_path(slot->path);
    if (!dev) {
        if (trace) rt_log("input: Wii Remote: the HID device could not be opened (%s)", SDL_GetError());
    } else if (stopped) {   // the process is leaving: not a probe, and no link to say goodbye with
        SDL_hid_close(dev);
        dev = NULL;
    }
    if (dev) {
        WmLink *l = calloc(1, sizeof *l);   // zeroed: a valid unlocked lock, an empty condition, no queue
        if (l) l->dev = dev, l->trace = trace, atomic_store(&l->refs, 2);
        PlatThread *w = l ? plat_thread_new(writer_main, l, "wiimote write") : NULL;
        if (!l || !w) {
            if (l) free(l);
            SDL_hid_close(dev);
            rt_log("input: Wii Remote: no thread for the HID device's writes");
        } else {
            atomic_fetch_add(&readers, 1);
            atomic_fetch_add(&writers, 1);
            static const WmLinkOps ops = {hid_write, hid_pump};
            WmSession *s = wiimote_new(l, &ops, trace);
            if (s) {
                l->session = s;
                if ((played = wiimote_handshake(s))) {
                    // Playing now, not only once the device goes: --probe-wiimote's cue reads it (wiimote_connected),
                    // and a session that is live must not read as absent
                    plat_mutex_lock(&lock);
                    slot->played = 1;
                    plat_mutex_unlock(&lock);
                    // Rumble work must not wait for a read gap: over Bluetooth the stack's report cadence is so
                    // even that a 20 ms gap happens about never (the probe, 04/12/2026: zero ticks in 10 s at 98
                    // reports a second), and the game's rumble, riding only the rare hiccup, read seconds late and
                    // inverted (hardware run 15 — the writes themselves measured fast). The tick runs at least
                    // every 25 ms of wall time, reports or no reports.
                    uint64_t last_tick = 0;
                    for (;;) {
                        uint8_t buf[WM_REPORT_MAX];
                        int n = SDL_hid_read_timeout(dev, buf, sizeof buf, WM_READ_MS);
                        if (n < 0) break;   // the device is gone
                        if (stopped) break;   // wiimote_stop: the goodbye next, not another report
                        uint64_t at = SDL_GetTicksNS();
                        if (n > 0) {
                            wiimote_report(s, buf, (size_t)n, at);
                            if (at - last_tick >= WM_TICK_NS) last_tick = at, wiimote_tick(s);
                        } else wiimote_tick(s);
                    }
                }
                wiimote_close(s);   // the goodbye rides the queue: the remote's LEDs and motor off (wiimote.c)
            }
            // The link's end: the writer drains what is left (the goodbye) and closes the device. The stop is its
            // cue, so it is detached, not joined — a stuck write must not hold this frame's return
            plat_mutex_lock(&l->lock);
            l->stop = 1;
            plat_cond_signal(&l->wake);
            plat_mutex_unlock(&l->lock);
            atomic_fetch_sub(&readers, 1);
            if (atomic_fetch_sub(&l->refs, 1) == 1) free(l);
            plat_thread_detach(w);
        }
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
    rt_log("input: Wii Remotes: looking for them (a DolphinBar in mode 4, or a remote paired in the OS's Bluetooth)");
    // A bar's four HID interfaces each answer nothing but the data one, so a silent probe is no news; but a player
    // whose remote never arrives deserves one line, not silence — once, after the first probes had their chance
    uint64_t start = 0;
    int hinted = 0;
    while (!stopped) {
        scan();
        if (!start) start = SDL_GetTicksNS();
        else if (!hinted && !any_played() && SDL_GetTicksNS() - start >= WM_HINT_NS) {
            hinted = 1;
            rt_log("input: Wii Remotes: none answered yet (a remote synced to the bar's slot, or paired to the OS's "
                   "Bluetooth?)");
        }
        plat_wait_ns(WM_SCAN_NS);
    }
}

// MKW_WIIMOTE (default 0; Settings > Controls): 1 on, 2 with a line per handshake step and status report. The
// transport starts at the start screen's init (either UI — before Play a remote is no gamepad yet, and the start
// screen is all a remote player has to press) or, the start screen skipped, at the input's start: whichever comes
// first, and it ends at wiimote_stop, which plat_exit calls: the process ends with each remote's goodbye out, not
// with threads that die mid-report. Idempotent, and the setting is read at every call: a start screen with it off
// still starts the transport at the game's start if the player turned it on in between, and once running it runs
// to the process's end.
void wiimote_start(void) {
    trace = cfg_int("MKW_WIIMOTE") >= 2;
    if (!cfg_int("MKW_WIIMOTE")) return;
    static _Atomic int32_t started;
    if (atomic_exchange(&started, 1)) return;
    if (!plat_thread_spawn(hid_scan_main, NULL, "wiimote", 0)) {
        atomic_store(&started, 0);
        rt_log("input: Wii Remotes off: no thread");
    }
}

// plat_exit's call (win32_sys.c, linux_sys.c — the process is about to end and no atexit runs; the crash handler
// ends there too): the Wii clears a remote's LEDs and stops its motor when it drops the link, and a remote paired
// to the OS stays connected after the game — so the readers say their goodbyes (wiimote_close: one 0x11 with
// everything off) and this waits for the writers to carry them out, readers first then writers, bounded: whatever
// a stuck write costs, the process must still end. A link busier than the bound keeps its LED — never a process
// that will not quit.
void wiimote_stop(void) {
    stopped = 1;
    for (int pass = 0; pass < 2; pass++) {
        _Atomic int32_t *left = pass ? &writers : &readers;
        uint64_t end = SDL_GetTicksNS() + WM_STOP_MS * 1000000ull;
        while (atomic_load(left) && SDL_GetTicksNS() < end) plat_wait_ns(10000000ull);
        if (atomic_load(left))
            rt_log("input: Wii Remotes: %s still busy at the end (a remote's LED may stay)",
                   pass ? "a writer" : "a reader");
    }
}
