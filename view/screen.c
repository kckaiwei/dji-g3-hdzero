// SPDX-License-Identifier: AGPL-3.0-or-later
/* DJI's HAL as PC Display uses it (mods/pcdisplay/bridge/dispout.c and hwdec.c, which say where
 * each offset comes from), reduced to one NV12 plane fed from the CPU. */
#include "../gen/tg_open_ofdm_contract.h"
#include "screen.h"
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <math.h>
#include <unistd.h>
#include "tg_contract.h"
#include "quickkey.h"
#include "c2d.h"

#define PANEL_W 1920
#define PANEL_H 1080
#define VIDEO0  4
#define PLANE_MS    200
#define PLANE_TRIES 125                 /* 25 s */
#define BUFS    5

#ifdef __aarch64__
#define LINE_OUT(p)  __asm__ volatile("dc cvac, %0" :: "r"(p))
#define LINES_DONE() __asm__ volatile("dsb sy")
#else                                   /* the host's tests */
#define LINE_OUT(p)  (void)(p)
#define LINES_DONE() (void)0
#endif

#define FRM_SIZE 0x330
#define U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))
enum { FRM_MEM = 0x20, FRM_FMT = 0x28, FRM_W = 0x38, FRM_H = 0x3c, FRM_STRIDE = 0x40, FRM_LUMA_H = 0x4c,
       FRM_LUMA_SIZE = 0x50, FRM_UV_STRIDE = 0x5c, FRM_UV_OFF = 0x60, FRM_UV_H = 0x68, FRM_UV_SIZE = 0x6c,
       FRM_PLANES = 0xb0, FMT_NV12 = 2 };

typedef struct { const char *name; void *attach, *detach, *rsv; } hal_dev_t;
typedef struct __attribute__((packed)) {
    uint8_t enable, global_alpha, pre_blend, pad0;
    uint32_t alpha;
    uint8_t alg, order, pad1[2];
    uint32_t pos;
    int32_t x, y;
} blend_t;
typedef int (*pop_cb_t)(void *inst, int8_t plane, void *fb, void *user);

static struct {
    int (*initialize)(hal_dev_t *);
    int (*device_open)(const char *, void *, void **);
    int (*device_start)(void *, void *);
    int (*device_close)(void *);
    int (*mem_alloc)(void *, void **, uint32_t, uint32_t, uint32_t, uint32_t);
    int (*mem_map)(void *, void **);
    int (*mem_sync)(void *, uint32_t);
    int (*display_open)(void *, void **, uint8_t);
    int (*display_close)(void *, void **);
    int (*aquire_plane)(void *, uint8_t, int8_t *);
    int (*release_plane)(void *, int8_t);
    int (*on_frame_cycle)(void *, int8_t, pop_cb_t, void *);
    int (*push_frame)(void *, int8_t, void *);
    int (*blending_set)(void *, int8_t, void *);
    int (*wait_sync)(void *);
    int (*output)(void *, uint8_t);
    int (*timing_get)(void *, void *);
    int (*timing_set)(void *, void *);
    int (*mode_get)(void *, void *);
    int (*mode_set)(void *, void *);
} H;

enum { FREE, OURS, QUEUED };
typedef struct { screen_buf_t b; void *fb; int state; uint32_t seq; uint64_t t_push; } buf_t;

static struct {
    void *ion, *dev, *disp;
    int8_t plane;
    buf_t buf[BUFS], *last;             /* last: pushed, so on the panel or next */
    int width, h, v;                    /* h, v: the panel's timing, 0: not known */
    int max_w, max_h;
    uint32_t buf_size;
    uint32_t mode;                      /* the panel's when we came, MODE_PANEL if it was ours */
    pthread_mutex_t mu;
    screen_stats_t st;
    beam_t beam;
    beam_other_t other;                 /* the refresh it may have instead */
    double given;                       /* the last one that we gave it */
    int lease;
    volatile int own;                   /* the panel has, or may have, a timing of ours: never leave it so */
    int img_h;                          /* the picture's height, for the plane's place */
    volatile int away;                  /* DJI's camera view has the screen (screen_away): nothing reaches the panel */
    pthread_rwlock_t hw;                /* the plane: held to use it, written to give it up or take it */
    pthread_mutex_t panel_mu;           /* the panel's timing: one at a time (screen_panel_begin) */
} S = { .mu = PTHREAD_MUTEX_INITIALIZER, .lease = -1, .plane = -1, .hw = PTHREAD_RWLOCK_INITIALIZER,
        .panel_mu = PTHREAD_MUTEX_INITIALIZER };
static int g_hal_init = 0;

static int load(void) {
    void *h = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!h) { fprintf(stderr, "screen: %s\n", dlerror()); return -1; }
#define L(f, n) if (!(*(void **)&H.f = dlsym(h, n))) { fprintf(stderr, "screen: no %s\n", n); return -1; }
    L(initialize, "duss_hal_initialize")
    L(device_open, "duss_hal_device_open")
    L(device_start, "duss_hal_device_start")
    L(device_close, "duss_hal_device_close")
    L(mem_alloc, "duss_hal_mem_alloc")
    L(mem_map, "duss_hal_mem_map")
    L(mem_sync, "duss_hal_mem_sync")
    L(display_open, "duss_hal_display_open")
    L(display_close, "duss_hal_display_close")
    L(aquire_plane, "duss_hal_display_aquire_plane")
    L(release_plane, "duss_hal_display_release_plane")
    L(on_frame_cycle, "duss_hal_display_register_frame_cycle_callback")
    L(push_frame, "duss_hal_display_push_frame")
    L(blending_set, "duss_hal_display_plane_blending_set")
    L(wait_sync, "duss_hal_display_wait_sync_signal")
    L(output, "duss_hal_display_output_ctrl")
    L(timing_get, "duss_hal_display_timing_detail_get")
    L(timing_set, "duss_hal_display_timing_detail_set")
    L(mode_get, "duss_hal_display_timing_get")
    L(mode_set, "duss_hal_display_timing_set")
#undef L
    static hal_dev_t devs[3];
    devs[0] = (hal_dev_t){ "/dev/ion0", dlsym(h, "duss_hal_attach_ion_mem"), dlsym(h, "duss_hal_detach_ion_mem"), NULL };
    devs[1] = (hal_dev_t){ "/dev/dji_display", dlsym(h, "duss_hal_attach_disp"), dlsym(h, "duss_hal_detach_disp"), NULL };
    if (!devs[0].attach || !devs[1].attach) { fprintf(stderr, "screen: HAL devices missing\n"); return -1; }
    if (g_hal_init) return 0;
    int r = H.initialize(devs);
    if (r) fprintf(stderr, "screen: HAL: %d\n", r);
    else g_hal_init = 1;
    return r ? -1 : 0;
}

/* ---- the UI above us (core.display's lease, docs/mods.md) ---- */
static char g_lease_path[256], g_ack_path[256];

static int lease_take(void) {
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(g_lease_path, sizeof g_lease_path, "%s/%s", root, TG_FILE_GUI_HIDE);
    snprintf(g_ack_path, sizeof g_ack_path, "%s/%s", root, TG_FILE_GUI_HIDDEN);
    for (int tries = 0; tries < 10; tries++) {
        int fd = open(g_lease_path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
        if (fd < 0) return -1;
        if (flock(fd, LOCK_EX | LOCK_NB) < 0) { close(fd); return -1; }     /* another app shows its picture */
        struct stat a, b;       /* core.display removes unheld files: is ours still the named one? */
        if (fstat(fd, &a) || stat(g_lease_path, &b) || a.st_ino != b.st_ino || a.st_dev != b.st_dev) { close(fd); continue; }
        char line[64];
        memset(line, ' ', sizeof line);
        /* Overlay mode: keep GUI plane transparent except active popups/overlay HUD, and claim BACK/UP/DOWN */
#if TG_CAPS_REC_KEY /* the N3 has no Record button: OK is ours (view.c) */
        int n = snprintf(line, sizeof line, "%d alpha=255 keys=%d,%d,%d,%d",
                         (int)getpid(), TG_KEY_BACK_CODE, TG_KEY_UP_CODE, TG_KEY_DOWN_CODE, TG_KEY_OK_CODE);
#else
        int n = snprintf(line, sizeof line, "%d alpha=255 keys=%d,%d,%d",
                         (int)getpid(), TG_KEY_BACK_CODE, TG_KEY_UP_CODE, TG_KEY_DOWN_CODE);
#endif
        line[n] = ' '; line[sizeof line - 1] = '\n';
        if (ftruncate(fd, 0) < 0 || pwrite(fd, line, sizeof line, 0) < 0) { close(fd); return -1; }
        for (int i = 0; i < 50; i++) {
            if (access(g_ack_path, F_OK) == 0) { S.lease = fd; quickkey_start(); return 0; }
            usleep(20000);
        }
        unlink(g_lease_path); close(fd);
        return -1;
    }
    return -1;
}

static void lease_give(void) {
    if (S.lease < 0) return;
    quickkey_stop();
    unlink(g_lease_path);
    close(S.lease);
    S.lease = -1;
}

/* ---- the plane ---- */
/* The panel runs at the other refresh: with ours it has to be put back in the end */
static void beam_note(int swapped) { if (swapped && S.beam.own > 0.0) S.own = 1; }
/* Frames come back in order, but the ones the display skipped do not come back at all: when
 * one returns, everything queued before it is free too. */
static int on_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane; (void)user;
    pthread_mutex_lock(&S.mu);
    for (int i = 0; i < BUFS; i++) {
        if (S.buf[i].fb != fb || S.buf[i].state != QUEUED) continue;
        const uint32_t seq = S.buf[i].seq;
        S.buf[i].state = FREE; S.st.shown++;
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        const uint64_t now = (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
        beam_note(beam_both(&S.beam, &S.other, now));
        if (S.last && S.last->state == QUEUED) {
            const uint32_t us = (uint32_t)(now - S.last->t_push);
            S.st.flips++; S.st.flip_sum += us;
            if (us > S.st.flip_max) S.st.flip_max = us;
            if (!S.st.flip_min || us < S.st.flip_min) S.st.flip_min = us;
        }
        for (int k = 0; k < BUFS; k++)
            if (S.buf[k].state == QUEUED && (int32_t)(S.buf[k].seq - seq) < 0) { S.buf[k].state = FREE; S.st.dropped++; }
        break;
    }
    pthread_mutex_unlock(&S.mu);
    return 0;
}

static void config_bufs(int w, int h) {
    const uint32_t stride = (uint32_t)(w + 255) & ~255u;
    for (int i = 0; i < BUFS; i++) {
        uint8_t *f = (uint8_t *)S.buf[i].fb;
        if (!f) continue;
        U32(f, FRM_FMT) = FMT_NV12;
        U32(f, FRM_W) = (uint32_t)w; U32(f, FRM_H) = (uint32_t)h;
        U32(f, FRM_STRIDE) = stride; U32(f, FRM_LUMA_H) = (uint32_t)h;
        U32(f, FRM_LUMA_SIZE) = stride * (uint32_t)h;
        U32(f, FRM_UV_STRIDE) = stride; U32(f, FRM_UV_OFF) = stride * (uint32_t)h;
        U32(f, FRM_UV_H) = (uint32_t)h / 2; U32(f, FRM_UV_SIZE) = stride * (uint32_t)h / 2;
        U32(f, FRM_PLANES) = 2;
        S.buf[i].b.uv = S.buf[i].b.y + stride * (uint32_t)h;
        S.buf[i].b.stride = (int)stride;
    }
}

static int make_buffers(int w, int h) {
    uint32_t zero = 0;
    int r = H.device_open("/dev/ion0", &zero, &S.ion);
    if (!r) r = H.device_start(S.ion, &zero);
    if (r) { fprintf(stderr, "screen: ion: %d\n", r); return -1; }
    /* panel-sized, so a later screen_resize() to the full 1920x1080 (16:9 fill) always fits */
    const int alloc_w = (w > PANEL_W ? w : PANEL_W), alloc_h = (h > PANEL_H ? h : PANEL_H);
    const uint32_t alloc_stride = (uint32_t)(alloc_w + 255) & ~255u;
    const uint32_t size = (alloc_stride * (uint32_t)alloc_h * 3 / 2 + 4095) & ~4095u;
    S.max_w = alloc_w; S.max_h = alloc_h; S.buf_size = size;
    for (int i = 0; i < BUFS; i++) {
        uint8_t *f = calloc(1, FRM_SIZE);
        void *va = NULL;
        if (!f || H.mem_alloc(S.ion, &PTR(f, FRM_MEM), size, 0x80, 0, 0) || H.mem_map(PTR(f, FRM_MEM), &va) || !va) {
            fprintf(stderr, "screen: no memory for buffer %d\n", i); return -1;
        }
        S.buf[i] = (buf_t){ { va, NULL, 0 }, f, FREE, 0 };
    }
    config_bufs(w, h);
    return 0;
}

/* kHz; pixels: shown, sync from, to, all; skew; rows: the same; flags */
enum { T_WORDS = 13, T_H = 4, T_VSYNC = 7, T_VSYNC_END = 8, T_V = 9 };
static const uint32_t NTSC[T_WORDS] = TG_PANEL_WORDS;

/* Blank rows are added before the sync: from there to the first row shown it stays TG_PANEL_BLANK */
static int timing_set(int h, int v) {
    uint32_t w[64] = { 0 };
    memcpy(w, NTSC, sizeof NTSC);
    w[T_H] = (uint32_t)h; w[T_V] = (uint32_t)v;
    w[T_VSYNC] = (uint32_t)v - TG_PANEL_BLANK; w[T_VSYNC_END] = (uint32_t)v - TG_PANEL_BLANK + NTSC[T_VSYNC_END] - NTSC[T_VSYNC];
    S.own = 1;
    if (H.timing_set(S.disp, w)) return -1;
    S.h = h; S.v = v;
    return 0;
}

/* A timing of one's own makes the panel's mode MODE_OWN, also with the numbers of another mode. DJI's player notes the mode, sets
 * its own and goes back to the one noted: to MODE_OWN without any numbers, 0 Hz. The panel stands still, the media
 * service aborts again and again, and in the end the kernel with it (seen after a video from the Album). So we never
 * leave it like that. */
#define MODE_OWN   1000u
#define MODE_PANEL 0u                   /* the panel's default: it reads as 2026 then, 100 Hz */
static int mode_set(uint32_t mode) { uint32_t w[64] = { mode }; return H.mode_set(S.disp, w); }

/* A crash must not leave the panel in MODE_OWN either (a SIGKILL still does: timing_open() of the next start mends it) */
static const int CRASH[] = { SIGSEGV, SIGBUS, SIGILL, SIGFPE, SIGABRT };
static struct sigaction g_crash_old[sizeof CRASH / sizeof *CRASH];
static void on_crash(int sig) {
    if (S.own && S.disp) {
        S.own = 0;
        signal(SIGALRM, SIG_DFL);
        alarm(2);                       /* DJI's library may hang here: then we are gone all the same */
        (void)mode_set(MODE_PANEL);
        (void)H.output(S.disp, 1);
    }
    for (size_t i = 0; i < sizeof CRASH / sizeof *CRASH; i++) sigaction(CRASH[i], &g_crash_old[i], NULL);
    raise(sig);
}
static void crash_guard(void) {
    static int done;
    if (done) return;
    done = 1;
    struct sigaction a;
    memset(&a, 0, sizeof a);
    a.sa_handler = on_crash;
    for (size_t i = 0; i < sizeof CRASH / sizeof *CRASH; i++) sigaction(CRASH[i], &a, &g_crash_old[i]);
}

/* Where only DJI's modes can be had (the clock does the rest, trim.c): the one for NTSC, whatever a picture that was killed or
 * DJI's liveview left. S.h stays 0 where the panel does not take it or stays dark. */
static void fixed_open(void) {
    uint32_t w[64] = { 0 };
    S.mode = TG_PANEL_OWN_MODE;
    if (H.timing_get(S.disp, w)) return;
    if (memcmp(w, NTSC, sizeof NTSC)) {
        H.output(S.disp, 0);
        const int r = mode_set(S.mode), on = screen_start();
        fprintf(stderr, "screen: the panel was at %u kHz, %u, %u: mode %u again, %d %d\n", w[0], w[T_H], w[T_V], S.mode, r, on);
        usleep(50000);
        if (on && screen_start()) return;
        memset(w, 0, sizeof w);
        if (H.timing_get(S.disp, w)) return;
    }
    if (!memcmp(w, NTSC, sizeof NTSC)) { S.h = (int)w[T_H]; S.v = (int)w[T_V]; }
    else fprintf(stderr, "screen: unknown timing: %u kHz, %u, %u of %u\n", w[0], w[T_H], w[T_VSYNC], w[T_V]);
}

static void timing_open(void) {
    crash_guard();
    uint32_t w[64] = { 0 };
    S.h = S.v = 0;
    if (TG_PANEL_FIXED) { fixed_open(); return; }
    S.mode = H.mode_get(S.disp, w) || w[0] == MODE_OWN ? MODE_PANEL : w[0];
    if (w[0] == MODE_OWN) {
        fprintf(stderr, "screen: resetting panel from MODE_OWN to 100 Hz: %d\n", mode_set(MODE_PANEL));
        usleep(200000);
        return;
    }
    memset(w, 0, sizeof w);
    if (H.timing_get(S.disp, w)) return;
    if (!w[T_H]) {
        fprintf(stderr, "screen: the panel stands still: started again, %d\n", mode_set(MODE_PANEL));
        usleep(200000);
        return;
    }
    /* Keep the OLED panel at its native 100 Hz (10 ms vsync instead of 16.7 ms NTSC) for lower display latency. */
    /* The N3's LCD has one fixed timing, 60 Hz: nothing to keep (contract.json "panel".fixed) */
    if (!TG_PANEL_FIXED && w[0] == NTSC[0] && w[1] == NTSC[1] && w[6] == NTSC[6]) {
        const double hz = NTSC[0] * 1e3 / ((double)w[T_H] * w[T_V]);
        if (hz < 95.0) (void)mode_set(MODE_PANEL);
    }
}

int screen_timing(int *h, int *v) { *h = S.h; *v = S.v; return S.h ? 0 : -1; }

int screen_stop(int h, int v, int pal) {
    if (TG_PANEL_FIXED) {       /* one timing, the modes are DJI's */
        H.wait_sync(S.disp);
        if (H.output(S.disp, 0)) return -1;
        if (S.v == v) return 0;
        if (mode_set(pal ? TG_PANEL_PAL_MODE : S.mode)) return -1;
        S.h = h; S.v = v;
        return 0;
    }
    if (h != S.h || v != S.v || !S.own) {
        if (timing_set(h, v)) return -1;
        usleep(60000);
    }
    H.wait_sync(S.disp);
    return H.output(S.disp, 0) ? -1 : 0;
}

int screen_start(void) {
    int r = -1;
    for (int i = 0; i < 5 && (r = H.output(S.disp, 1)) != 0; i++) usleep(2000);
    if (r) fprintf(stderr, "screen: the panel does not start again: %d\n", r);
    return r ? -1 : 0;
}

int screen_dji_mode(void) {
    uint32_t zero = 0;
    if (load() < 0 || H.device_open("/dev/dji_display", &zero, &S.dev) || H.display_open(S.dev, &S.disp, 0)) return -1;
    timing_open();
    H.display_close(S.dev, &S.disp);
    H.device_close(S.dev);
    return S.h ? 0 : -1;
}

void screen_rhythm(double own) {
    pthread_mutex_lock(&S.mu);
    if (own > 0.0) S.given = own;
    S.beam = (beam_t){ .own = own };
    S.other = (beam_other_t){ .b = { .own = own > 0.0 ? 0.0 : S.given } };
    pthread_mutex_unlock(&S.mu);
}

int screen_own_rate(void) {
    if (!S.disp || !S.own) return 0;
    const int r = mode_set(MODE_PANEL);
    if (r) return -1;                   /* S.own stays: screen_close() tries again */
    S.own = 0;
    S.h = S.v = 0;
    screen_rhythm(0.0);
    return 0;
}

static int plane_setup(void) {
    blend_t b = { .enable = 1, .global_alpha = 1, .alpha = 255, .x = ((PANEL_W - S.width) / 2) & ~1, .y = ((PANEL_H - S.img_h) / 2) & ~1 };
    int r = H.blending_set(S.disp, S.plane, &b);
    if (!r) r = H.on_frame_cycle(S.disp, S.plane, on_pop, NULL);
    return r;
}

int screen_open(int w, int h, int (*wait)(void)) {
    S.width = w;
    S.img_h = h;
    if (load() < 0 || make_buffers(w, h) < 0) return -1;
    const int away = __atomic_load_n(&S.away, __ATOMIC_ACQUIRE);
    if (!away && lease_take() < 0) { fprintf(stderr, "screen: no tinkerglass session, or another app has the screen\n"); return -1; }
    uint32_t zero = 0;
    int r = H.device_open("/dev/dji_display", &zero, &S.dev);
    if (!r) r = H.display_open(S.dev, &S.disp, 0);
    if (away) {                         /* DJI's camera view has it: screen_back() takes it */
        S.plane = -1;
        if (r) fprintf(stderr, "screen: display: %d\n", r);
        return r ? -1 : 0;
    }
    /* DJI's liveview keeps the plane for some seconds after the link with an aircraft is gone */
    int tries = 0;
    do {
        S.plane = VIDEO0;
        if (!r) r = H.aquire_plane(S.disp, 6, &S.plane);
        if (!r || !S.disp || ++tries > PLANE_TRIES || !wait()) break;
        r = 0;
        usleep(PLANE_MS * 1000);
    } while (1);
    if (tries) fprintf(stderr, "screen: waited %.1f s for the video plane\n", tries * PLANE_MS / 1e3);
    if (r || S.plane != VIDEO0) { fprintf(stderr, "screen: video plane: %d (in use?)\n", r); S.plane = -1; return -1; }
    if ((r = plane_setup())) { fprintf(stderr, "screen: plane setup: %d\n", r); return -1; }
    timing_open();
    return 0;
}

int screen_resize(int w, int h) {
    if (!S.disp) return -1;
    const uint32_t stride = (uint32_t)(w + 255) & ~255u;
    const uint32_t need = stride * (uint32_t)h * 3u / 2u;
    if (need > S.buf_size) return -1;
    pthread_rwlock_rdlock(&S.hw);
    const int away = S.away;            /* (changes only under the write lock) */
    if (!away && S.plane < 0) { pthread_rwlock_unlock(&S.hw); return -1; }
    if (!away) {
        H.wait_sync(S.disp);
        H.wait_sync(S.disp);
    }
    pthread_mutex_lock(&S.mu);
    for (int i = 0; i < BUFS; i++) S.buf[i].state = FREE;
    config_bufs(w, h);
    S.width = w;
    S.img_h = h;
    S.last = NULL;
    pthread_mutex_unlock(&S.mu);
    blend_t b = { .enable = 1, .global_alpha = 1, .alpha = 255, .x = ((PANEL_W - w) / 2) & ~1, .y = ((PANEL_H - h) / 2) & ~1 };
    const int r = !away && H.blending_set(S.disp, S.plane, &b) ? -1 : 0;     /* away: screen_back() places it */
    pthread_rwlock_unlock(&S.hw);
    return r;
}

screen_buf_t *screen_get(void) {
    screen_buf_t *b = NULL;
    pthread_mutex_lock(&S.mu);
    for (int i = 0; i < BUFS && !b; i++)
        if (S.buf[i].state == FREE) { S.buf[i].state = OURS; b = &S.buf[i].b; }
    pthread_mutex_unlock(&S.mu);
    return b;
}

void screen_put_back(screen_buf_t *b) {
    pthread_mutex_lock(&S.mu);
    ((buf_t *)b)->state = FREE;
    pthread_mutex_unlock(&S.mu);
}

static int screen_push_internal(screen_buf_t *sb, int rows_ready) {
    buf_t *b = (buf_t *)sb;
    pthread_rwlock_rdlock(&S.hw);
    if (S.away) {                       /* drawn, and done with at once: the panel is DJI's */
        pthread_mutex_lock(&S.mu);
        b->state = FREE;
        S.last = NULL;
        pthread_mutex_unlock(&S.mu);
        pthread_rwlock_unlock(&S.hw);
        return 0;
    }
    if (rows_ready > 0 && rows_ready <= S.max_h) screen_rows(sb, 0, rows_ready);
    else H.mem_sync(PTR(b->fb, FRM_MEM), 1);
    pthread_mutex_lock(&S.mu);
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    b->t_push = (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
    b->state = QUEUED; b->seq = S.st.pushed++; S.last = b;
    pthread_mutex_unlock(&S.mu);
    int r = H.push_frame(S.disp, S.plane, b->fb);
    pthread_rwlock_unlock(&S.hw);
    if (r) {
        if (S.st.errors++ < 5) fprintf(stderr, "screen: push: %d\n", r);
        screen_put_back(sb);
    }
    return r ? -1 : 0;
}

int screen_push(screen_buf_t *sb) {
    return screen_push_internal(sb, 0);
}

int screen_push_rows(screen_buf_t *sb, int rows_ready) {
    return screen_push_internal(sb, rows_ready);
}

screen_buf_t *screen_front(void) {
    pthread_mutex_lock(&S.mu);
    buf_t *b = S.away ? NULL : S.last;
    pthread_mutex_unlock(&S.mu);
    return b ? &b->b : NULL;
}

void screen_rows(screen_buf_t *b, int row0, int row1) {
    for (int r = row0; r < row1; r++) {
        for (int k = 0; k < (r & 1 ? 1 : 2); k++) {
            const uint8_t *p = k ? b->uv + (size_t)b->stride * (r / 2) : b->y + (size_t)b->stride * r;
            for (int x = 0; x < S.width; x += 64) LINE_OUT(p + x);
        }
    }
    LINES_DONE();
}

int screen_vsync(void) { return H.wait_sync(S.disp) ? -1 : 0; }

int screen_is_ours(void) { return S.own; }

int screen_refresh(void) { return S.own && S.beam.own > 0.0 ? (int)(S.beam.own + 0.5) : 10000; }

int screen_tick(void) {
    uint64_t at[2];
    const int n = S.given > 0.0 ? 2 : 1;                        /* which refresh it has: two in a row */
    for (int i = 0; i < n; i++) {
        if (screen_vsync() < 0) return -1;
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        at[i] = (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
    }
    pthread_mutex_lock(&S.mu);
    beam_seen(&S.beam, at[0]);
    if (n > 1) beam_note(beam_vote(&S.beam, &S.other, at[1], (double)(at[1] - at[0])));
    pthread_mutex_unlock(&S.mu);
    return 0;
}

void screen_beam(beam_t *b) {
    pthread_mutex_lock(&S.mu);
    *b = S.beam;
    pthread_mutex_unlock(&S.mu);
}

void screen_stats(screen_stats_t *s) {
    pthread_mutex_lock(&S.mu);
    *s = S.st;
    S.st.flips = S.st.flip_sum = S.st.flip_min = S.st.flip_max = 0;
    pthread_mutex_unlock(&S.mu);
}

void screen_close(void) {
    pthread_mutex_lock(&S.panel_mu);
    if (S.disp) {
        if (TG_PANEL_FIXED ? (S.h && S.v != (int)NTSC[T_V]) : (S.own || S.h)) {
            if (mode_set(S.mode)) fprintf(stderr, "screen: the panel keeps our timing\n");
            else S.own = 0;
        }
        if (S.plane >= 0) H.release_plane(S.disp, S.plane);
        H.display_close(S.dev, &S.disp);
    }
    if (S.dev) H.device_close(S.dev);
    c2d_close();
    if (S.ion) { if (!c2d_stuck()) H.device_close(S.ion); S.ion = NULL; }
    for (int i = 0; i < BUFS; i++) { free(S.buf[i].fb); S.buf[i].fb = NULL; S.buf[i].state = FREE; }
    S.disp = S.dev = NULL;
    S.plane = -1;
    lease_give();
    pthread_mutex_unlock(&S.panel_mu);
}

/* ---- DJI's camera view (camera_view.h) ---- */
int screen_is_away(void) { return __atomic_load_n(&S.away, __ATOMIC_ACQUIRE); }

int screen_panel_begin(void) {
    pthread_mutex_lock(&S.panel_mu);
    if (!S.away && S.disp) return 0;
    pthread_mutex_unlock(&S.panel_mu);
    return -1;
}

void screen_panel_end(void) { pthread_mutex_unlock(&S.panel_mu); }

static void set_away(int away) {
    pthread_mutex_lock(&S.mu);
    __atomic_store_n(&S.away, away, __ATOMIC_RELEASE);
    for (int i = 0; i < BUFS; i++) if (S.buf[i].state == QUEUED) S.buf[i].state = FREE;      /* the display gives none back now */
    S.last = NULL;
    pthread_mutex_unlock(&S.mu);
}

int screen_away(void) {
    pthread_mutex_lock(&S.panel_mu);
    if (S.away || !S.disp) {            /* not open yet: screen_open() leaves the panel alone */
        __atomic_store_n(&S.away, 1, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&S.panel_mu);
        return 0;
    }
    /* the panel as it was when we came: DJI's pipeline notes the mode it finds and goes back to it (see MODE_OWN) */
    if (S.own || S.h) {
        if (mode_set(S.mode)) {
            fprintf(stderr, "screen: the panel keeps our timing: the screen stays ours\n");
            pthread_mutex_unlock(&S.panel_mu);
            return -1;
        }
        S.own = 0;
        S.h = S.v = 0;
        screen_rhythm(0.0);
    }
    pthread_rwlock_wrlock(&S.hw);       /* no picture on its way to the plane */
    set_away(1);
    if (S.plane >= 0) {
        H.wait_sync(S.disp);            /* the last one handed over is shown */
        const int r = H.release_plane(S.disp, S.plane);
        if (r) fprintf(stderr, "screen: video plane release: %d\n", r);
        S.plane = -1;
    }
    pthread_rwlock_unlock(&S.hw);
    /* The GUI lease stays: given back, core.display restored the UI's background (the home picture) at once, and DJI's
     * home screen showed over the cameras and again between the view's end and our return (2026-12-22). At alpha 255 the
     * lease leaves the GUI plane's blending as DJI's own; it only keeps that background hidden and BACK/UP/DOWN from the
     * UI's home screen, and BACK, while away, closes the view (view.c). */
    pthread_mutex_unlock(&S.panel_mu);
    return 0;
}

int screen_back(void) {
    pthread_mutex_lock(&S.panel_mu);
    if (!S.away || !S.disp) {           /* not open: screen_open() takes it all */
        __atomic_store_n(&S.away, 0, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&S.panel_mu);
        return 0;
    }
    int r = 0;
    if (S.plane < 0) {                  /* DJI's liveview keeps it for some seconds after the view */
        int8_t p = VIDEO0;
        r = H.aquire_plane(S.disp, 6, &p);
        if (r || p != VIDEO0) { pthread_mutex_unlock(&S.panel_mu); return -1; }
        pthread_rwlock_wrlock(&S.hw);
        S.plane = p;
        if ((r = plane_setup())) fprintf(stderr, "screen: plane setup again: %d\n", r);
        pthread_rwlock_unlock(&S.hw);
    }
    if (S.lease < 0 && lease_take() < 0) { pthread_mutex_unlock(&S.panel_mu); return -1; }     /* a popup: later */
    timing_open();                      /* as DJI left the panel; mended if need be */
    screen_rhythm(0.0);
    pthread_rwlock_wrlock(&S.hw);
    set_away(0);
    pthread_rwlock_unlock(&S.hw);
    pthread_mutex_unlock(&S.panel_mu);
    return 0;
}

void *screen_ion(void) { return S.ion; }
void *screen_frame(screen_buf_t *b) { return ((buf_t *)b)->fb; }

/* Takes the processor's copy of these lines back, written out first: what the unit wrote is read then */
static void forget(const uint8_t *p, size_t n) {
#if defined(__aarch64__)
    for (size_t i = 0; i < n; i += 64) __asm__ volatile("dc civac, %0" :: "r"(p + i));
    __asm__ volatile("dsb sy");
#else
    (void)p; (void)n;
#endif
}

static int test_run(buf_t *b, int strips, int times, uint32_t *mean, uint32_t *max) {
    c2d_stats_t s;
    c2d_stats(&s);
    for (int k = 0; k < times; k++)
        for (int i = 0; i < strips; i++) {
            const int r0 = 90 * i / strips, r1 = 90 * (i + 1) / strips, o = i ? C2D_OVER : 0;
            if (c2d_strip(b->fb, 960, 8 * r0 - o, 8 * r1, 1920, 12 * r0 - o * 3 / 2, 12 * r1, 200000)) return -1;
        }
    c2d_stats(&s);
    *mean = s.us_sum / (s.strips ? s.strips : 1u);
    *max = s.us_max;
    return 0;
}

int screen_c2d_test(void) {
    static const int STRIPS[] = { 1, 4, 9, 15, 30 };
    uint8_t *uv, *y, *first = NULL;
    int stride, bad = 1;
    if (load() < 0 || make_buffers(PANEL_W, PANEL_H) < 0 || c2d_open(S.ion, 960, 720) < 0) goto out;
    y = c2d_source(&uv, &stride);
    buf_t *const b = &S.buf[0];
    const size_t size = (size_t)b->b.stride * PANEL_H * 3 / 2;
    if (!(first = malloc(size))) goto out;
    uint32_t seed = 1, mean, max;
    for (int i = 0; i < stride * 720 * 3 / 2; i++) { seed = seed * 1103515245u + 12345u; y[i] = (uint8_t)(seed >> 16); }
    /* the buffers are new to the processor's caches and are written by the unit alone */
    memset(b->b.y, 0, size);
    forget(b->b.y, size);
    for (size_t k = 0; k < sizeof STRIPS / sizeof *STRIPS; k++) {
        if (test_run(b, STRIPS[k], 30, &mean, &max) < 0) goto out;
        fprintf(stderr, "c2d-test: %2d strips: %u us a strip, longest %u, %u us a picture", STRIPS[k], mean, max, mean * (uint32_t)STRIPS[k]);
        forget(b->b.y, size);
        if (!k) memcpy(first, b->b.y, size);
        int rows = 0, most = 0;
        for (int r = 0; k && r < PANEL_H; r++) {
            int d = 0;
            for (int x = 0; x < PANEL_W; x++) { const int e = abs(b->b.y[r * b->b.stride + x] - first[r * b->b.stride + x]); if (e > d) d = e; }
            rows += d > 0;
            if (d > most) most = d;
        }
        if (k) fprintf(stderr, ", against one strip: %d lines differ, by %d at most\n", rows, most); else fprintf(stderr, "\n");
    }
    /* one bright line, one bright column: what is seen of them is the filter */
    for (int way = 0; way < 2; way++) {
        memset(y, 0, (size_t)stride * 720);
        memset(uv, 128, (size_t)stride * 360);
        for (int i = 0; i < (way ? 720 : 960); i++) y[way ? i * stride + 480 : 360 * stride + i] = 240;
        if (test_run(b, 1, 1, &mean, &max) < 0) goto out;
        forget(b->b.y, size);
        fprintf(stderr, "c2d-test: %s, around %d:", way ? "a column of 240 at 480" : "a line of 240 at 360", way ? 960 : 540);
        for (int i = -6; i <= 8; i++) fprintf(stderr, " %d", way ? b->b.y[540 * b->b.stride + 960 + i] : b->b.y[(540 + i) * b->b.stride + 960]);
        fprintf(stderr, "\n");
    }
    bad = 0;
out:
    fprintf(stderr, "c2d-test: %s\n", bad ? "failed" : "done");
    free(first);
    c2d_close();
    if (c2d_stuck()) _exit(1);          /* the unit may still write: the memory goes with the process, not before */
    if (S.ion) { H.device_close(S.ion); S.ion = NULL; }
    return bad ? 1 : 0;
}
