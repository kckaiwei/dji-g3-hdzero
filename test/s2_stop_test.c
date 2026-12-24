/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A stop while the DSP engine's radio has fallen silent: wherever in open, tune, stream and close that happens, the client
 * has to be out of the way soon enough for the stock firmware to be on its way back within the 3 s before SIGKILL.
 * The two TG_PATH_USB_* of tg_contract.h have to name the directory s2_stop_test.d (a changed copy of it, found first).
 * cc -std=gnu11 -I<that copy> -Itest/host -Iview -o t test/s2_stop_test.c -lpthread -lm && ./t */
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <dirent.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/usbdevice_fs.h>
static int fake_ioctl(int fd, unsigned long what, void *arg);
static int fake_poll(struct pollfd *p, int n, int ms) { (void)p; (void)n; (void)ms; usleep(500); return 1; }
#define ioctl(fd, what, arg) fake_ioctl(fd, what, arg)
#define poll(p, n, ms) fake_poll(p, n, ms)
#include "tg_contract.h"
#include "../view/s2_radio.c"
#undef ioctl
#undef poll

static int hang_at, hang_out, calls, streaming, queued;
static struct s2_usb_rsp answer;
static int have_answer, extra, writing;
static struct usbdevfs_urb *q[64];
static int parts_known, part_len, odd_counts;     /* the radio can send parts, and with 2 S2_DEMOD_PART_SOON too; bytes a transfer, 0 a whole chunk */
static unsigned long got_syms;
static s2_radio_stats_t last;
static volatile int stop;
static uint64_t stop_at;

uint64_t now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u; }
int radio_s2_lo_khz(void) { return 0; }

static int silent(unsigned ms) { usleep(ms * 1000u); errno = ETIMEDOUT; return -1; }

static int fake_ioctl(int fd, unsigned long what, void *arg) {
    (void)fd;
    if (what == USBDEVFS_SUBMITURB) { q[queued++ & 63] = arg; return 0; }
    if (what == USBDEVFS_REAPURBNDELAY) {
        static uint64_t last;
        if (!queued || !streaming || now_us() - last < (part_len ? 300u : 1200u)) { errno = EAGAIN; return -1; }
        last = now_us();
        struct usbdevfs_urb *u = q[0];
        memmove(q, q + 1, sizeof q - sizeof q[0]);
        queued--;
        u->status = 0;
        u->actual_length = part_len ? part_len : u->buffer_length;
        *(struct usbdevfs_urb **)arg = u;
        return 0;
    }
    if (what != USBDEVFS_BULK) return 0;
    const struct usbdevfs_bulktransfer *b = arg;
    const int hung = hang_at >= 0 && calls >= hang_at;
    if (b->ep == S2_USB_EP_OUT) {
        if (writing > 0) { if (hung) return silent(b->timeout); writing -= (int)b->len; if (writing <= 0) have_answer = 1; return (int)b->len; }
        if (hung && hang_out) return silent(b->timeout);
        const struct s2_usb_cmd *c = b->data;
        calls++;
        memset(&answer, 0, sizeof answer);
        answer.magic = S2_USB_PROTO_MAGIC; answer.op = c->op; answer.v2 = 1u;
        have_answer = 1; extra = 0; writing = 0;
        if (c->op == S2_USB_OP_MEM_WRITE) writing = (int)c->a1;
        if (c->op == S2_USB_OP_TELEM) { answer.extra_len = 80u; extra = 80; }
        if (c->op == S2_USB_OP_DEMOD_STREAM) {
            const uint32_t ask = (c->a1 >> S2_DEMOD_PART_SHIFT) & S2_DEMOD_PART_MASK;
            streaming = c->a2 != 0u;                /* 0: asks how the last one went */
            if (streaming) part_len = parts_known && ask ? (int)(ask * 4u * sizeof(struct s2_ofdm_sym_pkt)) : 0;
            answer.v1 = part_len ? (uint32_t)part_len : (uint32_t)S2_DEMOD_CHUNK_SZ;
            const int soon = parts_known > 1 && (c->a1 & S2_DEMOD_PART_SOON);
            if (streaming) answer.v2 = soon && ask ? S2_DEMOD_RSP2_PART_SOON : 0u;
            else answer.v0 = soon ? 77u : 5u;   /* such banks, or the chunks */
        }
        if (c->op == S2_USB_OP_DSP_HALT && streaming) { streaming = 0; have_answer = 0; }
        return (int)b->len;
    }
    if (hang_at >= 0 && calls > hang_at) return silent(b->timeout);
    if (have_answer) { have_answer = 0; memcpy(b->data, &answer, sizeof answer); return (int)sizeof answer; }
    if (extra) { memset(b->data, 0, b->len); extra = 0; return (int)b->len; }
    return silent(b->timeout);
}

static void *stopper(void *arg) { usleep((useconds_t)(*(int *)arg) * 1000u); stop_at = now_us(); stop = 1; return NULL; }

/* As view.c's run_live_dsp goes about it; ms: when the stop comes. Returns how long the client still took. */
static double run(int at, int out, int ms) {
    pthread_t th;
    hang_at = at; hang_out = out; calls = streaming = queued = have_answer = extra = writing = 0; stop = 0;
    pthread_create(&th, NULL, stopper, &ms);
    for (int t = 0; t < 3 && !stop; t++) {
        if (s2_radio_open("s2_stop_test.bin", "s2_stop_test.bin") < 0) continue;
        int dead = s2_radio_tune(5658, 0, 1, 12, 1, 1) < 0 || s2_radio_start(1, 1) < 0;
        while (!dead && !stop) {
            size_t n;
            s2_radio_stats_t st;
            if (s2_radio_next(200, &n)) {
                got_syms += n;
                odd_counts += n * sizeof(struct s2_ofdm_sym_pkt) != (part_len ? (size_t)part_len : S2_DEMOD_CHUNK_SZ);
                s2_radio_done();
                continue;
            }
            s2_radio_stats(&st);
            dead = st.failed;
        }
        if (dead) { s2_radio_drop(); continue; }
        s2_radio_stop();
        s2_radio_stats(&last);
        struct s2_ofdm_telem tm;
        (void)s2_radio_telem(&tm);
        s2_radio_close();
        break;
    }
    const uint64_t end = now_us();
    pthread_join(th, NULL);
    return end > stop_at ? (double)(end - stop_at) * 1e-6 : 0.0;
}

int main(void) {
    const char *dev = "s2_stop_test.d";
    const struct { const char *f, *v; } F[] = { { "idVendor", "1209" }, { "idProduct", "5332" }, { "busnum", "1" }, { "devnum", "2" } };
    char p[128];
    mkdir(dev, 0755); snprintf(p, sizeof p, "%s/1-1", dev); mkdir(p, 0755);
    for (int i = 0; i < 4; i++) { snprintf(p, sizeof p, "%s/1-1/%s", dev, F[i].f); FILE *f = fopen(p, "w"); if (f) { fputs(F[i].v, f); fclose(f); } }
    snprintf(p, sizeof p, "%s/001", dev); mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/001/002", dev); FILE *f = fopen(p, "w"); if (f) fclose(f);
    if ((f = fopen("s2_stop_test.bin", "w"))) { fwrite(p, 1, sizeof p, f); fclose(f); }
    s2_radio_set_stop(&stop);

    const double good = run(-1, 0, 300);
    const int all = calls;
    printf("healthy radio: %d calls, out %.2f s after the stop\n", all, good);
    double worst = good;
    for (int k = 0; k <= all; k++) for (int out = 0; out < 2; out++) {
        const double s = run(k, out, 300);
        if (s > worst) worst = s;
        if (s > 2.0) printf("FAIL silent from call %d (%s): %.2f s\n", k, out ? "command" : "answer", s);
    }
    printf("silent at every call in turn: at most %.2f s %s\n", worst, worst <= 2.0 && all > 15 ? "ok" : "FAILED");
    /* a chunk in parts (dev.conf radio_part), from a radio that can and from one that cannot */
    int bad = 0;
    for (parts_known = 2; parts_known >= 0; parts_known--) for (int syms = 4; syms <= 16; syms *= 2) {
        s2_stream_opts_t o = { .part_syms = syms, .part_soon = 1 };
        s2_radio_set_opts(&o);
        got_syms = 0; odd_counts = 0;
        const double s = run(-1, 0, 300);
        const int ok = got_syms > 1000 && !odd_counts && s <= 2.0 && (part_len != 0) == (parts_known != 0) && last.soon == (parts_known > 1) && last.soon_banks == (parts_known > 1 ? 77u : 0u);
        bad += !ok;
        printf("%d symbols a transfer, %s: %lu symbols, out %.2f s after the stop %s\n", syms, parts_known > 1 ? "known, and part_soon" : parts_known ? "known" : "not known", got_syms, s, ok ? "ok" : "FAILED");
    }
    return !(worst <= 2.0 && all > 15) || bad;
}
