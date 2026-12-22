/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The watchdog's search without a retune (view/reacq.h, dev.conf soft_reacq): which way it goes, and on a fake radio that
 * S2_USB_OP_REACQ goes out while the stream runs, with no tune, no stop and the symbols still coming; also what the full
 * restart costs on the host's side alone against a radio that answers at once.
 * The two TG_PATH_USB_* of tg_contract.h have to name the directory reacq_test.d (a changed copy of it, found first).
 * cc -std=gnu11 -I<that copy> -Itest/host -Iview -o t test/reacq_test.c -lpthread -lm && ./t */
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
#include "reacq.h"

static int streaming, queued, have_answer, extra, writing;
static struct s2_usb_rsp answer;
static struct usbdevfs_urb *q[16];
static uint32_t ops[256];
static int n_ops;
static volatile int stop;

uint64_t now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u; }
int radio_s2_lo_khz(void) { return 0; }

static int fake_ioctl(int fd, unsigned long what, void *arg) {
    (void)fd;
    if (what == USBDEVFS_SUBMITURB) { q[queued++ & 15] = arg; return 0; }
    if (what == USBDEVFS_REAPURBNDELAY) {
        static uint64_t last;
        if (!queued || !streaming || now_us() - last < 1200u) { errno = EAGAIN; return -1; }
        last = now_us();
        struct usbdevfs_urb *u = q[0];
        memmove(q, q + 1, sizeof q - sizeof q[0]);
        queued--;
        u->status = 0;
        u->actual_length = u->buffer_length;
        *(struct usbdevfs_urb **)arg = u;
        return 0;
    }
    if (what != USBDEVFS_BULK) return 0;
    const struct usbdevfs_bulktransfer *b = arg;
    if (b->ep == S2_USB_EP_OUT) {
        if (writing > 0) { writing -= (int)b->len; if (writing <= 0) have_answer = 1; return (int)b->len; }
        const struct s2_usb_cmd *c = b->data;
        if (n_ops < 256) ops[n_ops++] = c->op;
        if (streaming && (c->op == S2_USB_OP_REACQ || c->op == S2_USB_OP_SET_GAIN)) return (int)b->len;   /* mid-stream: no answer */
        memset(&answer, 0, sizeof answer);
        answer.magic = S2_USB_PROTO_MAGIC; answer.op = c->op; answer.v2 = 1u;
        have_answer = 1; extra = 0; writing = 0;
        if (c->op == S2_USB_OP_MEM_WRITE) writing = (int)c->a1;
        if (c->op == S2_USB_OP_TELEM) { answer.extra_len = 80u; extra = 80; }
        if (c->op == S2_USB_OP_DEMOD_STREAM) streaming = c->a1 != 0u;
        if (c->op == S2_USB_OP_DSP_HALT && streaming) { streaming = 0; have_answer = 0; }
        return (int)b->len;
    }
    if (have_answer) { have_answer = 0; memcpy(b->data, &answer, sizeof answer); return (int)sizeof answer; }
    if (extra) { memset(b->data, 0, b->len); extra = 0; return (int)b->len; }
    usleep(b->timeout * 1000u); errno = ETIMEDOUT; return -1;
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void policy(void) {
    reacq_t off = { .on = 0 };
    CHECK(rq_pick(&off, 0) == RQ_FULL, "off: always the full restart");
    reacq_t r = { .on = 1 };
    CHECK(rq_pick(&r, 100) == RQ_SOFT, "first time soft");
    rq_did(&r, RQ_SOFT, 100);
    CHECK(rq_pick(&r, 100) == RQ_FULL, "soft brought no picture: full");
    CHECK(rq_pick(&r, 101) == RQ_SOFT, "soft brought a picture: soft again");
    rq_did(&r, RQ_FULL, 101);
    CHECK(rq_pick(&r, 101) == RQ_SOFT, "after a full one soft again");
    CHECK(r.soft == 1u && r.full == 1u, "counts %u %u", r.soft, r.full);
    r.last = 0;                                       /* view.c: a new stream */
    CHECK(rq_pick(&r, 0) == RQ_SOFT, "a new stream starts soft");

    rq_time_t t;
    rq_time_start(&t, RQ_SOFT, 1000000u, 500u);
    CHECK(!rq_time_pic(&t, 500u), "no new picture yet");
    CHECK(rq_time_pic(&t, 501u), "a new picture");
    rq_time_start(&t, RQ_FULL, 1000000u, 500u);
    CHECK(t.shown0 == 0u && rq_time_pic(&t, 1u), "full: a new stream counts from 0");
    CHECK(rq_ms(1000000u, 1012600u) == 13u && rq_ms(0u, 5u) == 0u && rq_ms(5u, 4u) == 0u, "ms");
    rq_time_t none = { 0 };
    CHECK(!rq_time_pic(&none, 9u), "nothing measured");
}

static int count_op(int from, uint32_t op) { int n = 0; for (int i = from; i < n_ops; i++) n += ops[i] == op; return n; }
static double ms_since(uint64_t t) { return (double)(now_us() - t) * 1e-3; }

static void on_fake_radio(void) {
    const char *dev = "reacq_test.d";
    const struct { const char *f, *v; } F[] = { { "idVendor", "1209" }, { "idProduct", "5332" }, { "busnum", "1" }, { "devnum", "2" } };
    char p[128];
    mkdir(dev, 0755); snprintf(p, sizeof p, "%s/1-1", dev); mkdir(p, 0755);
    for (int i = 0; i < 4; i++) { snprintf(p, sizeof p, "%s/1-1/%s", dev, F[i].f); FILE *f = fopen(p, "w"); if (f) { fputs(F[i].v, f); fclose(f); } }
    snprintf(p, sizeof p, "%s/001", dev); mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/001/002", dev); FILE *f = fopen(p, "w"); if (f) fclose(f);
    if ((f = fopen("reacq_test.bin", "w"))) { fwrite(p, 1, sizeof p, f); fclose(f); }
    s2_radio_set_stop(&stop);

    CHECK(s2_radio_reacq() < 0, "no radio open: nothing sent");
    if (s2_radio_open("reacq_test.bin", "reacq_test.bin") < 0) { CHECK(0, "fake radio did not open"); return; }
    CHECK(s2_radio_reacq() < 0, "not streaming: nothing sent");
    CHECK(s2_radio_tune(5806, 0, 4, 12, 1, 1) == 0 && s2_radio_start(4, 1) == 0, "tune and start");
    size_t n;
    int got = 0;
    for (uint64_t t = now_us(); got < 4 && now_us() - t < 2000000u;) if (s2_radio_next(50, &n)) { s2_radio_done(); got++; }
    CHECK(got > 3, "symbols before: %d chunks", got);

    const int mark = n_ops;
    uint64_t t0 = now_us();
    CHECK(s2_radio_reacq() == 0, "soft reacquire sent");
    const double soft_ms = ms_since(t0);
    got = 0;
    for (uint64_t t = now_us(); got < 4 && now_us() - t < 2000000u;) if (s2_radio_next(50, &n)) { s2_radio_done(); got++; }
    s2_radio_stats_t st;
    s2_radio_stats(&st);
    CHECK(got > 3 && !st.failed, "symbols go on after it: %d chunks, failed %d", got, st.failed);
    CHECK(count_op(mark, S2_USB_OP_REACQ) == 1, "one REACQ command");
    CHECK(count_op(mark, S2_USB_OP_DSP_HALT) == 0 && count_op(mark, S2_USB_OP_DEMOD_STREAM) == 0 &&
          count_op(mark, S2_USB_OP_AMT_LITE) == 0 && count_op(mark, S2_USB_OP_AMT_TUNE) == 0, "no stop, no tune, no start");
    CHECK(g_s2.streaming, "still streaming");

    /* the full restart as view.c does it, against a radio that answers at once: the host's part of its cost */
    t0 = now_us();
    s2_radio_stop();
    const double stop_ms = ms_since(t0);
    queued = 0;                                       /* the stopped reader's transfers are gone with it */
    uint64_t t1 = now_us();
    CHECK(s2_radio_tune(5806, 0, 4, 12, 1, 1) == 0, "tune again");
    const double tune_ms = ms_since(t1);
    t1 = now_us();
    CHECK(s2_radio_start(4, 1) == 0, "start again");
    const double start_ms = ms_since(t1);
    uint64_t first = 0;
    for (uint64_t t = now_us(); !first && now_us() - t < 500000u;) if (s2_radio_next(50, &n)) { s2_radio_done(); first = now_us(); }
    const double full_ms = first ? (double)(first - t0) * 1e-3 : -1.0;
    printf("host side on an instant radio: soft %.2f ms to send; full restart %.1f ms to the first symbol (stop %.1f, tune %.1f, start %.1f)\n",
           soft_ms, full_ms, stop_ms, tune_ms, start_ms);
    CHECK(full_ms > 100.0, "the full restart waits for the stopped transfers (%.1f ms)", full_ms);
    CHECK(soft_ms < 5.0, "the soft one only sends (%.2f ms)", soft_ms);
    s2_radio_stop();
    queued = 0;
    s2_radio_close();
}

int main(void) {
    policy();
    on_fake_radio();
    printf("%s (%d failed)\n", fails ? "reacq FAILED" : "reacq ok", fails);
    return fails != 0;
}
