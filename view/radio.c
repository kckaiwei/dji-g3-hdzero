// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "radio.h"
#include "tg_contract.h"
#include "../hook/dsp_offload.h"
#include "../hook/fe27_live.h"
#include "../gen/tg_open_ofdm_contract.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define IFACE   10
#define MAGIC   0x494a444fu             /* every request and response of the hook */
enum { CMD_PING = 1, CMD_READ = 4, CMD_WRITE = 8, CMD_TUNE = 9 };

typedef struct { uint32_t magic, cmd, a[4]; } req_t;
typedef struct { uint32_t magic, cmd, status, len; } rsp_t;

/* The kernel keeps receiving into these while the thread is not scheduled (70 ms) */
#define PARK (2284u + 5633u - 5470u)    /* no analog channel, and away from O4's (5746 and 5200 MHz) */
#define URBS 96
#define CHUNK 48u                       /* frames per request, ~38 ms; the next one is sent ahead */
#define APPLIED 8u                      /* frames after a gapless change's write by which its gain is in the samples (2 to 7 measured) */
#if TG_TUNE_LAYOUT == 2
#define START_MS 8000                   /* a stream's first answer: the hook may change the bandwidth and tune, 4 s at the most, and try again */
#define ANSWER_MS 5000                  /* a tune by way of the channel beside it: 3.3 s at the most */
#else
#define START_MS 1000
#define ANSWER_MS 3000
#endif
#define SMALL_URBS 64                    /* of IQP_SMALL_URB: 67 ms */
#define SMALL_CHUNK 256u                /* pieces per request, 34 ms */
#define RING 96u                        /* frames the decoder may lag behind (OFDM always takes whole frames) */

static struct usbdevfs_urb g_out;
static struct {
    int fd, ep_in, ep_out;
    struct usbdevfs_urb in[URBS];
    req_t out_req;
    int queued, out_busy;
    unsigned head;                      /* next URB to complete */
    unsigned off, len; int have;        /* the one being read is head - 1 */
    uint8_t *buf;
    int antennas; uint32_t flags;       /* radio_start's */
    int small, urbs;                    /* atomic: IQP_F_CP_OFFLOAD's small pieces; the transfers in use */
    unsigned why;                       /* failures told */
    int refused, unclean;               /* CP did not answer; the receiver started badly (Goggles N3) */
    int wait;                           /* ms for the next transfer */
    uint8_t *sbuf[SMALL_URBS];          /* theirs then: the kernel's own memory, so that a piece is seen before its transfer ends */
    void (*direct)(radio_frame_t *);    /* atomic */
    unsigned piece;                     /* the next one in the transfer `head` */
    uint64_t beat;                      /* ns: when the last one came */

    pthread_t th; int running;
    int stop;                           /* atomic */
    req_t first;
    pthread_mutex_t mu; pthread_cond_t cv;
    radio_frame_t *ring;
    _Alignas(64) unsigned wr;
    _Alignas(64) unsigned rd;
    _Alignas(64) int waiters;
    int gain_want, gain_now, gain_ok;
#if TG_TUNE_LAYOUT == 2
    uint32_t gain4_want_pk, gain4_now_pk; /* bit 31: on; bytes 0..3: per-antenna table indices (atomic, no tearing) */
#endif
    uint32_t epoch, epoch_wait;         /* radio_frame_t.gain_epoch; frames until it counts the last change */
    int gain_in;                        /* radio_frame_t.gain */
    int hasty;                          /* only looking: the stock firmware never answers */
    unsigned urb;                       /* bytes an IN transfer: the stream's frame size */
    uint32_t pos, run;                  /* radio_frame_t's, of the next frame */
    uint32_t carry;                     /* samples dropped here, owed to the next frame's `lost` */
    uint64_t good_us;                   /* when the radio's last report came */
    radio_stats_t st;
} R = { .fd = -1, .mu = PTHREAD_MUTEX_INITIALIZER, .gain_want = RADIO_GAIN_NONE, .gain_now = RADIO_GAIN_NONE };

uint64_t now_us(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* ---- the device ---- */
static long sysfs_num(const char *dev, const char *file, int base) {
    char p[300], b[32];
    snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", dev, file);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
    if (fd >= 0) close(fd);
    if (n <= 0) return -1;
    b[n] = 0;
    return strtol(b, NULL, base);
}

static int g_bulk_errno;        /* errno of the last failed transfer: 110 timeout (the hook is silent), 19 device gone, 32 stall, 71 protocol, 75 overflow */
static int bulk(int ep, void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = data };
    const int n = ioctl(R.fd, USBDEVFS_BULK, &b);
    if (n < 0) g_bulk_errno = errno;
    return n;
}

static uint32_t g_rsp_body[8];   /* last reply payload, for diagnostics */
static int bulk_in(void *data, unsigned len, unsigned ms) {
    for (int empty = 0; empty < 8; empty++) {
        const int n = bulk(R.ep_in, data, len, ms);
        if (n != 0) return n;
    }
    return 0;
}

static int command_req(const req_t *q, uint32_t *status) {
    rsp_t r;
    uint8_t body[1024];
    memset(g_rsp_body, 0, sizeof g_rsp_body);
    if (bulk(R.ep_out, (void *)q, sizeof *q, R.hasty ? 150 : 1000) != (int)sizeof *q) return -1;
    if (bulk_in(body, sizeof body, R.hasty ? 150 : ANSWER_MS) != (int)sizeof r) return -1;
    memcpy(&r, body, sizeof r);
    if (r.magic != MAGIC || r.cmd != q->cmd || r.len > sizeof body) return -1;
    for (uint32_t got = 0; got < r.len;) {
        int n = bulk_in(body, sizeof body, 3000);
        if (n <= 0) return -1;
        got += (uint32_t)n;
    }
    if (r.len >= 4) memcpy(g_rsp_body, body, r.len < sizeof g_rsp_body ? r.len : sizeof g_rsp_body);
    if (status) *status = r.status;
    return 0;
}

static int command(uint32_t cmd, uint32_t a0, uint32_t *status) {
    const req_t q = { MAGIC, cmd, { a0, 0, 0, 0 } };
    return command_req(&q, status);
}

#if TG_TUNE_LAYOUT == 2
static int command4(uint32_t cmd, const int steps[4], uint32_t *status) {
    const req_t q = { MAGIC, cmd, { (uint32_t)steps[0], (uint32_t)steps[1], (uint32_t)steps[2], (uint32_t)steps[3] } };
    return command_req(&q, status);
}
#endif

static int read_word(uint32_t addr, uint32_t *v) {
    const req_t q = { MAGIC, CMD_READ, { addr, 4, 0, 0 } };
    uint8_t b[1024];
    if (bulk(R.ep_out, (void *)&q, sizeof q, 1000) != (int)sizeof q) return -1;
    if (bulk_in(b, sizeof b, 3000) != (int)sizeof(rsp_t)) return -1;
    if (bulk_in(b, sizeof b, 3000) != 4) return -1;
    memcpy(v, b, 4);
    return 0;
}

/* A word of the radio's memory, while no stream runs */
int radio_peek(uint32_t addr, uint32_t *v) {
    if (R.fd < 0) return -1;
    return read_word(addr, v);
}

/* The radio's memory in pieces of about 4 KB, while no stream runs. Never a multiple of 512 (the bulk packet): the
 * N3's driver ends such a reply with a zero-length packet, which the next reply's header read would get (2026-12-20) */
static int read_mem(uint32_t addr, void *buf, uint32_t len) {
    uint8_t *dst = (uint8_t *)buf;
    for (uint32_t off = 0u; off < len;) {
        uint32_t chunk = (len - off > 4000u) ? 4000u : (len - off);
        if (chunk % 512u == 0u) chunk -= 4u;
        const req_t q = { MAGIC, CMD_READ, { addr + off, chunk, 0u, 0u } };
        uint8_t hdr_b[64];
        rsp_t r;
        if (bulk(R.ep_out, (void *)&q, sizeof q, 2000) != (int)sizeof q) return -1;
        if (bulk(R.ep_in, hdr_b, sizeof hdr_b, 3000) != (int)sizeof r) return -1;
        memcpy(&r, hdr_b, sizeof r);
        if (r.magic != MAGIC || r.cmd != CMD_READ || r.len != chunk) return -1;
        for (uint32_t got = 0u; got < chunk;) {
            int n = bulk(R.ep_in, dst + off + got, chunk - got, 3000);
            if (n <= 0) return -1;
            got += (uint32_t)n;
        }
        off += chunk;
    }
    return 0;
}

/* Words written by the hook (CMD_WRITE): all of them, or -1 */
static int write_pairs(const uint32_t (*w)[2], unsigned n) {
    struct { req_t q; uint32_t w[8][2]; } m;
    rsp_t r;
    if (n == 0 || n > 8) return -1;
    m.q = (req_t){ MAGIC, CMD_WRITE, { n, 0, 0, 0 } };
    memcpy(m.w, w, n * sizeof m.w[0]);
    const int len = (int)(sizeof m.q + n * sizeof m.w[0]);
    if (bulk(R.ep_out, &m, (unsigned)len, 1000) != len || bulk(R.ep_in, &r, sizeof r, 3000) != (int)sizeof r) return -1;
    return r.magic == MAGIC && r.cmd == CMD_WRITE && r.status == n && !r.len ? 0 : -1;
}

int radio_poke(uint32_t addr, uint32_t v) {
    if (R.fd < 0) return -1;
    const uint32_t w[1][2] = { { addr, v } };
    return write_pairs(w, 1);
}

/* Goggles N3: the Goggles 3's wideband receive filter (hook/hook.c l1c_set_rx_wideband), found rather than at fixed
 * addresses, as the N3's L1C firmware is another build. Three places in L1C ITCM:
 *  - the bw=5 analog LPF multiplier: 0x0002127f (fc about +/-10.1 MHz) -> 0x00014000 (about +/-16.5 MHz), between the
 *    pointer to the RC calibration (0x2000xxxx) and 0x0001c2f0;
 *  - just after it, the SPI cache-skip: `movs r0, #0` 0x2000 -> `movs r0, #1` 0x2001 (a tune on the same channel commits
 *    it again), after a `bne` (0xd100) and before an `ldrh.w` (0xf8b1): on the Goggles 3 at +0x20, on the N3 (fw 01.00.0900,
 *    dump 2026-12-20) at +0x26, a halfword off the word;
 *  - the RXDFE channel FIR (+/-9.5 MHz): `bic.w r0, r0, #8` 0x0008f020 -> `orr.w` 0x0008f040, on the Goggles 3 0x78
 *    before the bw=5 sample rate (30720000, between 61440000 and 15360000).
 * Each must be found exactly once, or nothing is written. RAM only: a radio reset (radio_stock) brings back the stock words. */
#define N3F_LO          0x71000000u
#define N3F_LEN         0x00050000u     /* up to past the band tables (contract band_addr, 0x7104b0xx) */
#define N3F_LPF_STOCK   0x0002127fu
#define N3F_LPF_WIDE    0x00014000u
#define N3F_LPF_NEXT    0x0001c2f0u
#define N3F_FIR_ON      0x0008f020u
#define N3F_FIR_BYPASS  0x0008f040u
static struct { int state; uint32_t lpf, skip, skip_shift, fir, rate, nco; int nco_ok; uint16_t nco_stock[4]; } F;     /* state: 0 unsearched, 1 found, -1 not */

static int n3_filter_find(void) {
    uint32_t *m = malloc(N3F_LEN);
    const unsigned nw = N3F_LEN / 4u;
    unsigned lpf_n = 0, lpf_i = 0, rs_n = 0, rs_i = 0, fir_n = 0, fir_i = 0, skip_n = 0, skip_h = 0;
    F.state = -1;
    if (!m) return -1;
    /* Step by step, each logged before it is tried: the first read of L1C ITCM (4 KiB at once) lost the hook,
     * 2026-12-20 15:18. A word of the band table (contract band_addr[0], stock 166332652) and one of DTCM first */
    {
        static const struct { uint32_t at, len; } step[] = {
            { 0x7120ec30u, 4u }, { 0x71047e30u, 4u }, { 0x71000000u, 4u }, { 0x71010000u, 4u },
            { 0x71010000u, 64u }, { 0x71010000u, 1024u },
        };
        for (unsigned s = 0; s < sizeof step / sizeof *step; s++) {
            fprintf(stderr, "radio: filter: try %u bytes at %08x\n", step[s].len, step[s].at);
            if (read_mem(step[s].at, m, step[s].len) < 0) {
                fprintf(stderr, "radio: filter: failed there\n");
                free(m);
                return -1;
            }
            fprintf(stderr, "radio: filter: ok, %08x\n", m[0]);
        }
    }
    fprintf(stderr, "radio: filter: reading %u KiB\n", N3F_LEN / 1024u);
    if (read_mem(N3F_LO, m, N3F_LEN) < 0) {
        fprintf(stderr, "radio: filter: L1C ITCM unread\n");
        free(m);
        return -1;
    }
    {   /* a copy on the SD card, next to the log, to look for what is not found (once: kept if there) */
        const char *dp = "/mnt/media_rw/sdcard0/OPENOFDM/l1c_itcm_71000000.bin";
        if (access(dp, F_OK) != 0) {
            FILE *df = fopen(dp, "wb");
            const int dok = df && fwrite(m, 1, N3F_LEN, df) == N3F_LEN;
            if (df) fclose(df);
            fprintf(stderr, "radio: filter: L1C ITCM %s %s\n", dok ? "saved to" : "not saved to", dp);
        }
    }
    for (unsigned i = 1; i + 16u < nw; i++) {
        if ((m[i] == N3F_LPF_STOCK || m[i] == N3F_LPF_WIDE) && m[i + 1u] == N3F_LPF_NEXT && (m[i - 1u] >> 16) == 0x2000u) {
            lpf_n++; lpf_i = i;
        }
        if (m[i - 1u] == 61440000u && m[i] == 30720000u && m[i + 1u] == 15360000u) { rs_n++; rs_i = i; }
    }
    if (rs_n == 1u) {
        const unsigned at = rs_i - 0x78u / 4u;
        if (rs_i >= 0x78u / 4u && (m[at] == N3F_FIR_ON || m[at] == N3F_FIR_BYPASS)) { fir_n = 1; fir_i = at; }
        else for (unsigned i = rs_i > 128u ? rs_i - 128u : 0u; i < rs_i; i++)
            if (m[i] == N3F_FIR_ON || m[i] == N3F_FIR_BYPASS) { fir_n++; fir_i = i; }
    }
    if (lpf_n == 1u) {      /* halfwords from 8 to 64 bytes after the multiplier */
        const uint16_t *h = (const uint16_t *)m;
        for (unsigned k = 2u * lpf_i + 4u; k < 2u * lpf_i + 32u; k++)
            if (h[k - 1u] == 0xd100u && (h[k] == 0x2000u || h[k] == 0x2001u) && h[k + 1u] == 0xf8b1u) { skip_n++; skip_h = k; }
    }
    fprintf(stderr, "radio: filter: lpf %u at %08x (%08x), skip %u at %08x (%04x), rate %u at %08x, fir %u at %08x (%08x, %d from rate)\n",
            lpf_n, N3F_LO + 4u * lpf_i, lpf_n ? m[lpf_i] : 0u, skip_n, N3F_LO + 2u * skip_h,
            skip_n ? ((const uint16_t *)m)[skip_h] : 0u, rs_n, N3F_LO + 4u * rs_i,
            fir_n, N3F_LO + 4u * fir_i, fir_n ? m[fir_i] : 0u, fir_n ? (int)(4u * fir_i) - (int)(4u * rs_i) : 0);
    if (lpf_n != 1u || skip_n != 1u || rs_n != 1u || fir_n != 1u) { free(m); return -1; }

    /* the RXDFE NCO step (Goggles 3: hook.c l1c_set_rx_nco_500k at 0x7101685c): `movs r2,#31; mov r0,r5` 221f 4628, a
     * halfword, then 8 bytes of two `bl` that compute desc[+0x74] (replaced by movw/movt r0 of a fixed step), then
     * `str r0,[r4,#0x74]` 6760 and 6c70 67a0. N3 fw 01.00.0900: 0x71016444 */
    {
        const uint16_t *h = (const uint16_t *)m;
        unsigned nco_n = 0, nco_h = 0;
        for (unsigned k = 0; k + 10u < 2u * nw; k++)
            if (h[k] == 0x221fu && h[k + 1u] == 0x4628u && h[k + 7u] == 0x6760u && h[k + 8u] == 0x6c70u && h[k + 9u] == 0x67a0u &&
                (h[k + 3u] & 0xf800u) == 0xf000u && (h[k + 5u] & 0xf800u) == 0xf000u) { nco_n++; nco_h = k + 3u; }
        F.nco_ok = nco_n == 1u;
        if (F.nco_ok) {
            F.nco = N3F_LO + 2u * nco_h;
            memcpy(F.nco_stock, h + nco_h, sizeof F.nco_stock);
        }
        fprintf(stderr, "radio: filter: nco %u at %08x (%04x %04x %04x %04x)\n", nco_n, N3F_LO + 2u * nco_h,
                nco_n ? h[nco_h] : 0u, nco_n ? h[nco_h + 1u] : 0u, nco_n ? h[nco_h + 2u] : 0u, nco_n ? h[nco_h + 3u] : 0u);
    }

    /* the RC calibration L1C scales the multiplier by (L1C 0x2000xxxx = 0x7120xxxx here): the result must stay in 48..255 */
    const uint32_t rc = 0x71200000u + (m[lpf_i - 1u] & 0xffffu);
    uint8_t b[8];
    if (read_mem(rc & ~3u, b, sizeof b) < 0) { free(m); return -1; }
    uint16_t rc0, rc1;
    memcpy(&rc0, b + (rc & 3u), 2);
    memcpy(&rc1, b + (rc & 3u) + 2u, 2);
    const int32_t r7_0 = -9 + (int32_t)((N3F_LPF_WIDE * (rc0 + 34u)) >> 15);
    const int32_t r7_1 = -9 + (int32_t)((N3F_LPF_WIDE * (rc1 + 34u)) >> 15);
    fprintf(stderr, "radio: filter: rc cal at %08x %u %u -> %d %d\n", rc, rc0, rc1, r7_0, r7_1);
    if (rc0 > 20000u || rc1 > 20000u || r7_0 < 48 || r7_0 > 255 || r7_1 < 48 || r7_1 > 255) { free(m); return -1; }

    F.lpf = N3F_LO + 4u * lpf_i;
    F.skip = (N3F_LO + 2u * skip_h) & ~3u;            /* its word, and which half */
    F.skip_shift = (skip_h & 1u) ? 16u : 0u;
    F.fir = N3F_LO + 4u * fir_i;
    F.rate = N3F_LO + 4u * rs_i;
    F.state = 1;
    free(m);
    return 0;
}

int radio_n3_filter(int wide) {
    if (R.fd < 0 || R.running) return -1;
    if (F.state == 0) n3_filter_find();
    if (F.state != 1) return -1;
    uint32_t sk;
    if (read_word(F.skip, &sk) < 0) return -1;
    sk = (sk & ~(0xffffu << F.skip_shift)) | ((wide ? 0x2001u : 0x2000u) << F.skip_shift);
    const uint32_t w[3][2] = {
        { F.lpf,  wide ? N3F_LPF_WIDE : N3F_LPF_STOCK },
        { F.skip, sk },
        { F.fir,  wide ? N3F_FIR_BYPASS : N3F_FIR_ON },
    };
    uint32_t v[3];
    int same = 1;
    for (unsigned i = 0; i < 3; i++) {
        if (read_word(w[i][0], &v[i]) < 0) return -1;
        same &= v[i] == w[i][1];
    }
    if (same) return 0;
    if (write_pairs(w, 3) < 0) { fprintf(stderr, "radio: filter: write failed\n"); return -1; }
    for (unsigned i = 0; i < 3; i++)
        if (read_word(w[i][0], &v[i]) < 0 || v[i] != w[i][1]) {
            fprintf(stderr, "radio: filter: %08x reads %08x, not %08x\n", w[i][0], v[i], w[i][1]);
            return -1;
        }
    return 1;
}

/* Experimental N3 L1C rate-word/NCO patch. The combined mode failed off-channel; rate-only and NCO-only were not isolated.
 * The caller keeps it disabled until validated. Writes are made only while not streaming; a new-channel tune commits them. */
int radio_n3_hw27(int mode) {
    if (R.fd < 0 || R.running || F.state != 1 || !F.nco_ok) return -1;
    const int on = mode & 1, nco = mode & 2;
    uint16_t hw[4];
    if (nco) {
        const uint32_t step = 0x0084a9fau, lo = step & 0xffffu, hi = step >> 16;
        hw[0] = (uint16_t)(0xf240u | (((lo >> 11) & 1u) << 10) | ((lo >> 12) & 0xfu));
        hw[1] = (uint16_t)((((lo >> 8) & 7u) << 12) | (lo & 0xffu));
        hw[2] = (uint16_t)(0xf2c0u | (((hi >> 11) & 1u) << 10) | ((hi >> 12) & 0xfu));
        hw[3] = (uint16_t)((((hi >> 8) & 7u) << 12) | (hi & 0xffu));
    } else {
        memcpy(hw, F.nco_stock, sizeof hw);
    }
    /* the 8 bytes in the words around them (on a halfword: three words) */
    const uint32_t w0 = F.nco & ~3u, nwords = ((F.nco + 8u + 3u) & ~3u) - w0 >= 12u ? 3u : 2u;
    uint8_t b[12];
    if (read_mem(w0, b, 4u * nwords) < 0) return -1;
    memcpy(b + (F.nco - w0), hw, sizeof hw);
    uint32_t w[4][2];
    unsigned n = 0;
    w[n][0] = F.rate; w[n++][1] = on ? 27000000u : 30720000u;
    for (unsigned i = 0; i < nwords; i++) { w[n][0] = w0 + 4u * i; memcpy(&w[n++][1], b + 4u * i, 4); }
    if (write_pairs((const uint32_t (*)[2])w, n) < 0) { fprintf(stderr, "radio: hw27: write failed\n"); return -1; }
    for (unsigned i = 0; i < n; i++) {
        uint32_t v;
        if (read_word(w[i][0], &v) < 0 || v != w[i][1]) {
            fprintf(stderr, "radio: hw27: %08x reads %08x, not %08x\n", w[i][0], v, w[i][1]);
            return -1;
        }
    }
    fprintf(stderr, "radio: hw27 mode %d (rate %s, nco %s): rate %08x, nco %08x: %04x %04x %04x %04x\n", mode, on ? "27M" : "30.72M",
            nco ? "+500k" : "stock", F.rate, F.nco, hw[0], hw[1], hw[2], hw[3]);
    return 0;
}

/* The bulk endpoints of interface 10, from the descriptors usbfs returns */
static int endpoints(void) {
    uint8_t d[4096];
    ssize_t n = pread(R.fd, d, sizeof d, 0);
    int ours = 0;
    R.ep_in = R.ep_out = 0;
    for (ssize_t i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i]) {
        if (d[i + 1] == 4 && d[i] >= 9) ours = d[i + 2] == IFACE && d[i + 3] == 0;
        if (d[i + 1] == 5 && d[i] >= 7 && ours && (d[i + 3] & 3) == 2) {
            if (d[i + 2] & 0x80) R.ep_in = d[i + 2]; else R.ep_out = d[i + 2];
        }
    }
    return R.ep_in && R.ep_out ? 0 : -1;
}

static int gain_known(void);
static int gain_set_idle(int db);

static int attach(int quiet) {
    DIR *dir = opendir(TG_PATH_USB_SYSFS);
    if (!dir) return -1;
    char path[64] = "";
    for (struct dirent *e; !path[0] && (e = readdir(dir));) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        if (sysfs_num(e->d_name, "idVendor", 16) != 0x2ca3 || sysfs_num(e->d_name, "idProduct", 16) != 0x1020) continue;
        snprintf(path, sizeof path, TG_PATH_USB_NODES "/%03ld/%03ld", sysfs_num(e->d_name, "busnum", 10),
                 sysfs_num(e->d_name, "devnum", 10));
    }
    closedir(dir);
    const char *why = "not on USB";
    uint32_t proto = 0;
    if (path[0] && (R.fd = open(path, O_RDWR | O_CLOEXEC)) < 0) why = strerror(errno);
    if (R.fd >= 0) {
        unsigned iface = IFACE;
        if (endpoints() < 0 || ioctl(R.fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) why = "its interface is taken";
        else if (command(CMD_PING, 0, &proto) < 0) why = "the receive hook does not answer";
        else if (proto != IQP_PROTO) why = "the receive hook is another version's";
        else return 0;
        close(R.fd);
        R.fd = -1;
    }
    if (!quiet) fprintf(stderr, "radio: %s\n", why);
    return -1;
}

int radio_hooked(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    if (ok) close(R.fd);
    R.fd = -1;
    return ok;
}

#if TG_TUNE_LAYOUT == 2
/* Goggles N3: the hook writes the two tune slot words itself (CMD_TUNE); parking asks it to tune away */
int radio_park(int wait_ms, const volatile int *stop) {
    const uint64_t end = now_us() + (uint64_t)wait_ms * 1000u;
    while (!(stop && *stop) && now_us() < end) {
        R.hasty = 1;
        const int ok = attach(1) == 0;
        R.hasty = 0;
        if (!ok) { usleep(5000); continue; }
        uint32_t st = 1;
        const int r = (stop && *stop) || now_us() >= end ? -1 : command(CMD_TUNE, PARK, &st);     /* attach takes its time */
        close(R.fd);
        R.fd = -1;
        if (r == 0 && st == 0) return 0;
        if (!(stop && *stop) && now_us() + 150000u >= end)
            fprintf(stderr, "radio: park: tune %s, status %08x\n", r == 0 ? "answered" : "did not answer", st);
        usleep(100000);
    }
#if TG_CP_LAYOUT == 2
    /* The second core then (2026-12-20 17:57: the first tune did not answer, with a new CP hook): ready, its count, its
     * idle count, a fault word, its vector table, the SP it came with */
    if (!(stop && *stop) && attach(1) == 0) {
        static const uint32_t off[7] = { 0x00u, 0x04u, 0x18u, 0x18u, 0x1cu, 0x38u, 0x3cu };
        uint32_t v[7] = { 0 };
        int ok = 1;
        for (int i = 0; i < 7 && ok; i++) { if (i == 3) usleep(100000); ok = read_word(0x611ff000u + off[i], &v[i]) == 0; }
        if (ok) fprintf(stderr, "radio: park failed; second core: ready=%08x count %u, idle %u -> %u in 100 ms, job %08x, "
                                "sp %08x\n", v[0], v[1], v[2], v[3], v[4], v[6]);
        else fprintf(stderr, "radio: park failed; the radio does not answer reads\n");
        close(R.fd);
        R.fd = -1;
    }
#endif
    return -1;
}
#else
/* The firmware fills in its search's channels about 0.3 s after the hook answers, passing through other values, and
 * starts to listen within 20 ms. An aircraft that is switched on is found in the first second; once linked, the
 * radio no longer follows these words. So they are changed the moment they are there. */
#define SCAN_CH    0x71286ab0u
#define SCAN_STOCK 0x00040a00u
#define TUNED      0x71248f7cu
int radio_park(int wait_ms, const volatile int *stop) {
    static const struct { req_t q; uint32_t w[4][2]; } m = { { MAGIC, CMD_WRITE, { 4, 0, 0, 0 } }, {
        { SCAN_CH, 0x00040000u | PARK }, { 0x71286ab8u, PARK << 16 | 1u }, { 0x71286ac4u, 0x00040000u | PARK }, { 0x71286ac8u, 0x00050000u | PARK } } };
    const uint64_t end = now_us() + (uint64_t)wait_ms * 1000u;
    int there = 0;
    while (!there && !(stop && *stop) && now_us() < end) {
        R.hasty = 1;
        const int ok = attach(1) == 0;
        R.hasty = 0;
        if (!ok) { usleep(5000); continue; }
        uint32_t v;
        while (!there && !(stop && *stop) && now_us() < end && read_word(SCAN_CH, &v) == 0) {
            rsp_t r;
            if (v == SCAN_STOCK && (bulk(R.ep_out, (void *)&m, sizeof m, 1000) != (int)sizeof m || bulk_in(&r, sizeof r, 3000) != (int)sizeof r)) break;
            if (v == m.w[0][1] && read_word(TUNED, &v) == 0) there = (v & 0xffffu) == PARK;
            usleep(200);
        }
        close(R.fd);
        R.fd = -1;
    }
    return there ? 0 : -1;
}
#endif

int radio_ready(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    const int ready = ok && gain_known();
    if (ok) close(R.fd);
    R.fd = -1;
    return ready;
}

static void release(void) {
    for (int i = 0; i < SMALL_URBS; i++) {
        if (R.sbuf[i]) { munmap(R.sbuf[i], IQP_SMALL_URB); R.sbuf[i] = NULL; }
    }
    close(R.fd); R.fd = -1;             /* first: the kernel may still receive into buf */
    free(R.buf); free(R.ring);
    R.buf = NULL; R.ring = NULL;
}

static void cond_init(void) {
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&R.cv, &a);
    pthread_condattr_destroy(&a);
}

int radio_open(void) {
    static pthread_once_t once = PTHREAD_ONCE_INIT;         /* for all streams of the program */
    if (pthread_once(&once, cond_init) != 0 || attach(0) < 0) return -1;
    R.buf = malloc((size_t)URBS * RADIO_FRAME_MAX);
    R.urb = RADIO_FRAME + 1024u;
    R.ring = malloc(RING * sizeof *R.ring);
    R.gain_ok = gain_known();
    if (!R.gain_ok) fprintf(stderr, "radio: unknown firmware, the gain stays automatic\n");
    if (R.gain_ok) R.gain_want = 0;
    if (R.buf && R.ring) return 0;
    release();
    return -1;
}

int radio_tune(int mhz) {
    uint32_t st = 1;
    if (mhz < 5470 || mhz > 5969) return -1;
    if (R.gain_ok && gain_set_idle(R.gain_want) < 0) {     /* tuning opens a window with it */
        fprintf(stderr, "radio: gain_set_idle(%d) failed\n", R.gain_want);
        return -1;
    }
    R.gain_now = R.gain_want;
#if TG_TUNE_LAYOUT == 2
    {
        const uint32_t pk = __atomic_load_n(&R.gain4_want_pk, __ATOMIC_ACQUIRE);
        if (pk & 0x80000000u) R.gain4_now_pk = pk;
    }
#endif
    /* just after the radio's start its search takes a second or two to begin */
    for (int i = 0; i < 5; i++) {
        const int cr = command(CMD_TUNE, 2284u + (uint32_t)(mhz - 5470), &st);
        if (cr < 0) { fprintf(stderr, "radio: CMD_TUNE transport failed\n"); return -1; }
        if (st == 0) return 0;
        fprintf(stderr, "radio: CMD_TUNE nf=%u status=0x%x cur=%u ms=%u\n",
                2284u + (uint32_t)(mhz - 5470), st, g_rsp_body[0], g_rsp_body[1]);
    }
    return -1;
}

/* ---- the stream ---- */
static int submit(struct usbdevfs_urb *u, int ep, void *data, int len) {
    memset(u, 0, sizeof *u);
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = (unsigned char)ep;
    u->buffer = data;
    u->buffer_length = len;
    return ioctl(R.fd, USBDEVFS_SUBMITURB, u);
}

static uint8_t *in_buf(unsigned i) { return R.small ? R.sbuf[i] : R.buf + (size_t)i * RADIO_FRAME_MAX; }
static volatile uint32_t *piece_mark(uint8_t *p) { return (volatile uint32_t *)(void *)(p + IQP_SMALL_BYTES - 4u); }

static int submit_in(unsigned i) {
    if (R.small) {
        for (unsigned k = 0; k < IQP_SMALL_URB; k += IQP_SMALL_BYTES) *piece_mark(R.sbuf[i] + k) = 0;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }
    if (submit(&R.in[i], R.ep_in, in_buf(i), (int)R.urb) < 0) return -1;
    R.queued++;
    return 0;
}

#if TG_TUNE_LAYOUT == 2
/* Frames that ask() came across while it looked for its own transfer: reap() hands them out first, in their order */
static struct { struct usbdevfs_urb *u[URBS]; unsigned wr, rd; } g_early;
#endif
static struct usbdevfs_urb *reap(int ms) {
#if TG_TUNE_LAYOUT == 2
    if (g_early.rd != g_early.wr) { R.queued--; return g_early.u[g_early.rd++ % URBS]; }
#endif
    for (;;) {
        struct usbdevfs_urb *u = NULL;
        if (ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0) {
            if (u == &g_out) R.out_busy = 0; else R.queued--;
            return u;
        }
        if (errno != EAGAIN) return NULL;
        struct pollfd p = { .fd = R.fd, .events = POLLOUT };
        const int n = poll(&p, 1, ms);
        if (n < 0 && errno == EINTR) continue;          /* a signal is not a broken stream */
        if (n <= 0 || (p.revents & ~POLLOUT)) return NULL;
    }
}

static void queue_stop(void) {
    for (int i = 0; i < R.urbs; i++) ioctl(R.fd, USBDEVFS_DISCARDURB, &R.in[i]);
    if (R.out_busy) ioctl(R.fd, USBDEVFS_DISCARDURB, &g_out);
    while ((R.queued > 0 || R.out_busy) && reap(500)) { }
}

static int ask(const req_t *q) {
#if TG_TUNE_LAYOUT == 2
    /* the previous request may have gone out without its event being read yet */
    for (struct usbdevfs_urb *u = NULL; R.out_busy && ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0; ) {
        if (u == &g_out) R.out_busy = 0;
        else g_early.u[g_early.wr++ % URBS] = u;        /* at most the URBS that are queued */
    }
#endif
    if (R.out_busy) return -1;
    R.out_req = *q;
    if (submit(&g_out, R.ep_out, &R.out_req, sizeof R.out_req) < 0) return -1;
    R.out_busy = 1;
    return 0;
}

static int read_exact(void *dst, unsigned n) {
    uint8_t *o = dst;
    while (n) {
        if (R.have && R.off < R.len) {
            unsigned c = R.len - R.off < n ? R.len - R.off : n;
            memcpy(o, in_buf((R.head + (unsigned)R.urbs - 1) % (unsigned)R.urbs) + R.off, c);
            o += c; n -= c; R.off += c;
            continue;
        }
        if (R.have) { R.have = 0; if (submit_in((R.head + (unsigned)R.urbs - 1) % (unsigned)R.urbs) < 0) return -1; }
        struct usbdevfs_urb *u = reap(R.wait);
        if (!u || u->status != 0) return -1;
        if (u == &g_out) continue;
        if (u != &R.in[R.head]) return -1;
        R.len = (unsigned)u->actual_length; R.off = 0; R.have = 1;
        R.head = (R.head + 1) % (unsigned)R.urbs;
    }
    return 0;
}

static uint64_t now_ns(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

/* Out of memory that is not cached for us: 256 bytes asked for before the first is used (measured 2026-12-19: 183 MB/s; as
 * memcpy does it 95, 64 bytes at a time 48) */
static void copy_uncached(uint8_t *d, const uint8_t *s, unsigned n) {
#ifdef __aarch64__
    for (; n >= 256; n -= 256, s += 256, d += 256)
        __asm__ volatile("ldp q0, q1, [%0]\n ldp q2, q3, [%0, #32]\n ldp q4, q5, [%0, #64]\n ldp q6, q7, [%0, #96]\n"
            "ldp q16, q17, [%0, #128]\n ldp q18, q19, [%0, #160]\n ldp q20, q21, [%0, #192]\n ldp q22, q23, [%0, #224]\n"
            "stp q0, q1, [%1]\n stp q2, q3, [%1, #32]\n stp q4, q5, [%1, #64]\n stp q6, q7, [%1, #96]\n"
            "stp q16, q17, [%1, #128]\n stp q18, q19, [%1, #160]\n stp q20, q21, [%1, #192]\n stp q22, q23, [%1, #224]\n"
            :: "r"(s), "r"(d) : "memory", "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23");
#endif
    memcpy(d, s, n);
}

/* The next piece, as soon as its last word is in memory; its transfer goes on. The thread sleeps until just before it is due.
 * `beat` keeps the radio's rhythm: a late wake-up does not move the next one. */
#define PIECE_NS (IQP_SMALL_N * 1000000000ull / RADIO_RATE)
static const uint8_t *piece_wait(void) {
    if (R.have) { R.have = 0; if (submit_in((R.head + (unsigned)R.urbs - 1) % (unsigned)R.urbs) < 0) return NULL; }
    uint8_t *const p = R.sbuf[R.head] + R.piece * IQP_SMALL_BYTES;
    const uint64_t t0 = now_ns(), due = R.beat + PIECE_NS;
    int looked = 0;
    for (uint64_t t = t0; !*piece_mark(p); t = now_ns()) {
        if (t - t0 > 1000000000ull) return NULL;
        const int far = due > t + 15000u;
        const uint64_t w = far ? due - 5000u : t - t0 > 3000000u ? t + 200000u : t + 15000u;
        looked |= !far;
        const struct timespec ts = { (time_t)(w / 1000000000u), (long)(w % 1000000000u) };
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
    }
    const uint64_t t = now_ns();
    R.beat = looked || t < due || t > due + 2000000u ? t : due - 1000u;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return p;
}

/* The piece is used; its transfer goes back to the radio with its last one */
static int piece_done(void) {
    if (++R.piece < IQP_SMALL_URB / IQP_SMALL_BYTES) return 0;
    R.piece = 0;
    struct usbdevfs_urb *u;
    do u = reap(1000); while (u == &g_out);
    if (u != &R.in[R.head] || u->status != 0 || u->actual_length != (int)IQP_SMALL_URB) return -1;
    const unsigned i = R.head;
    R.head = (R.head + 1) % (unsigned)R.urbs;
    return submit_in(i);
}

static int take_frame(unsigned bytes) {
    static radio_frame_t spare;
    const unsigned wr = R.wr;
    const int full = (wr - __atomic_load_n(&R.rd, __ATOMIC_ACQUIRE)) >= RING;
    void (*const take)(radio_frame_t *) = R.small ? __atomic_load_n(&R.direct, __ATOMIC_ACQUIRE) : NULL;
    radio_frame_t *f = full || take ? &spare : &R.ring[wr % RING];
    f->body = f->u.bytes + sizeof f->u.h;
    if (R.small) {
        const uint8_t *const p = piece_wait();
        if (!p) return -1;
        copy_uncached(f->u.bytes, p, IQP_SMALL_BYTES);
    } else if (read_exact(f->u.bytes, bytes) < 0) return -1;
    if (f->u.h.magic != IQP_MAGIC || iqp_payload_bytes(f->u.h.fmt & IQP_FMT_MASK, f->u.h.n) + sizeof f->u.h > bytes) return -1;
    if (R.epoch_wait && --R.epoch_wait == 0) { R.epoch++; R.gain_in = R.gain_now; }
    f->led = !OFDM_N3 ? 0 : (R.first.a[3] & IQP_F_FAST_GAIN) && f->u.h.shift >= IQP_GAIN_LEAST;     /* (Goggles 3: the bit is IQP_F_MRC_FAST) */
    if (f->led) {
        const int db = (int)f->u.h.shift - IQP_GAIN_ZERO;
        if (db != R.gain_in) { R.gain_in = db; R.epoch++; pthread_mutex_lock(&R.mu); R.st.gains++; pthread_mutex_unlock(&R.mu); }
    }
    f->gain_epoch = R.epoch; f->gain = R.gain_in;
    R.pos += f->u.h.lost;
    f->pos = R.pos; f->run = R.run;
    R.pos += f->u.h.n;
    if (full && !take) R.carry += f->u.h.n + f->u.h.lost;
    else { f->u.h.lost += R.carry; R.carry = 0; f->t_us = now_us(); }
    __atomic_fetch_add(&R.st.frames, 1u, __ATOMIC_RELAXED);
    if (take) { }
    else if (full) __atomic_fetch_add(&R.st.overruns, 1u, __ATOMIC_RELAXED);
    else {
        __atomic_store_n(&R.wr, wr + 1u, __ATOMIC_SEQ_CST);      /* seq_cst both: a waiter that counts itself in after the store is seen */
        if (__atomic_load_n(&R.waiters, __ATOMIC_SEQ_CST)) {
            pthread_mutex_lock(&R.mu);
            pthread_cond_signal(&R.cv);
            pthread_mutex_unlock(&R.mu);
        }
    }
    if (take) take(f);
    return R.small ? piece_done() : 0;
}

/* One request's answer: a header, its frames, the hook's statistics. With `next`, that request
 * goes out right away, so that the hook finds it waiting and leaves no gap between the two. */
static int chunk(const req_t *q, const req_t *next) {
    rsp_t r;
    struct iqp_stats st;
    R.wait = q->a[3] & IQP_F_CONTINUE ? 1000 : START_MS;
    const int got = read_exact(&r, sizeof r);
    R.wait = 1000;
    if (got < 0 || r.magic != MAGIC || r.cmd != CMD_IQ_STREAM_PACKED || !r.len) {
        /* say why, a few times a start (2026-12-20 N3: a start that failed said nothing) */
        if (R.why++ < 4u)
            fprintf(stderr, "radio: stream answer %s (magic %08x cmd %u status %08x len %u, frames so far %u)\n",
                    got < 0 ? "missing" : !r.len ? "refused" : "garbled", got < 0 ? 0u : r.magic, got < 0 ? 0u : r.cmd,
                    got < 0 ? 0u : r.status, got < 0 ? 0u : r.len, R.st.frames);
        return -1;
    }
    const unsigned f = IQP_STATUS_FMT(r.status), n = IQP_STATUS_N(r.status);
    const unsigned bytes = R.small ? IQP_SMALL_BYTES : iqp_frame_bytes(f, n);
    if (R.small && !n) { if (r.status) R.unclean = 1; else R.refused = 1; return -1; }
    /* the hook counts from the ring's start: one begun anew in the middle is another run to both */
    if ((q->a[3] & IQP_F_CONTINUE) && !IQP_STATUS_RESUMED(r.status)) { R.pos = 0; R.run++; }
    if (bytes > RADIO_FRAME_MAX || (next && ask(next) < 0)) return -1;
    __atomic_store_n(&R.st.hw27, IQP_STATUS_HW27(r.status), __ATOMIC_RELAXED);
    __atomic_store_n(&R.st.mrc, IQP_STATUS_MRC(r.status), __ATOMIC_RELAXED);
    for (uint32_t i = 0; i < (q->a[0] & 0xffffu); i++)
        if (take_frame(bytes) < 0) {
            if (R.why++ < 4u) fprintf(stderr, "radio: stream frame %u of %u (%u B, fmt %u n %u) did not come (usb errno %d)\n", i, q->a[0] & 0xffffu, bytes, f, n, g_bulk_errno);
            return -1;
        }
    const uint32_t data_bytes = (q->a[0] & 0xffffu) * bytes;
    const uint32_t st_len = (r.len >= data_bytes) ? (r.len - data_bytes) : 0u;
    memset(&st, 0, sizeof st);
    const uint32_t take = st_len < (uint32_t)sizeof st ? st_len : (uint32_t)sizeof st;
    if (take < (uint32_t)offsetof(struct iqp_stats, ant_pwr) || read_exact(&st, take) < 0 || st.magic != IQP_STATS_MAGIC)
        return -1;
    for (uint32_t rem = st_len - take; rem > 0;) {
        uint8_t skip[256];
        const uint32_t c = rem < (uint32_t)sizeof skip ? rem : (uint32_t)sizeof skip;
        if (read_exact(skip, c) < 0) return -1;
        rem -= c;
    }
    pthread_mutex_lock(&R.mu);
    R.st.ring_lost += st.lost; R.st.paused += st.paused; R.st.pauses += st.pauses;
    if (st.lat[3] && st.cycles_per_tick) {
        const double us = 1000.0 / st.cycles_per_tick, least = st.lat[2] * us;
        R.st.lat_us += st.lat[0] * us; R.st.lat_n += st.lat[3];
        if (!R.st.lat_least || least < R.st.lat_least) R.st.lat_least = (float)least;
    }
    R.st.pack_cycles += (uint64_t)st.pack_cycles_hi << 32 | st.pack_cycles_lo; R.st.packed += st.samples; R.st.usb_cycles += (uint64_t)st.usb_cycles_hi << 32 | st.usb_cycles_lo;
    R.st.cp_cycles += (uint64_t)st.cp_cycles_hi << 32 | st.cp_cycles_lo;
    memcpy(R.st.ant_pwr, st.ant_pwr, sizeof R.st.ant_pwr);
#if TG_CP_LAYOUT == 2
    if (st.cp_most > R.st.cp_most) R.st.cp_most = st.cp_most;
    R.st.align = st.align;
    R.st.gain_again = st.gain_again;
    R.st.mrc_w = st.mrc_w;
    R.st.cycles_per_tick = st.cycles_per_tick;
    if (take >= (uint32_t)offsetof(struct iqp_stats, iqs) + sizeof st.iqs)
        for (int i = 0; i < 21; i++) R.st.iqs[i] += st.iqs[i];
#endif
    pthread_mutex_unlock(&R.mu);
    R.good_us = now_us();
    return 0;
}

/* ---- gain ----
 * The O4 search listens with three gains in turn, taken from its gain-control tables when it opens
 * a receive window; holding the search keeps the window and with it the gain. So all three become
 * the gain we want, and a change needs a new window: the search runs for one request, then it is
 * held again. All of it is the radio's RAM; radio_close() puts the stock values back. */
#define SEARCH_WORD  0x7302a690u
#define SEARCH_STOCK 0xe027e146u
#define GAIN_TABLES  5u
static const struct { uint32_t addr, a, b; } GAIN[GAIN_TABLES] = {      /* a: .. .. g0 g1, b: g2 .. .. .. */
    { 0x71277468u, 0x0aec1900u, 0x06121e2du }, { 0x712775a4u, 0x0aec1900u, 0x06121e2du },
    { 0x712776e0u, 0x0aec1900u, 0x06121e2du }, { 0x7127781cu, 0x0aec1900u, 0x06121e28u },
    { 0x71277958u, 0x0aec1900u, 0x06121e2du },
};
/* Next to them, the receiver's calibration for our band, by antenna and for both bandwidths. Two of its bytes
 * switch the DC correction, which takes a signal's mean for an offset, and FM's mean over a short time is anything:
 *   0x01000000  a quick estimate when a window opens; with the other one too, every millisecond. Measured after it:
 *               14 % of the signal on average, up to 55 %, different for every antenna and window.
 *   0x00000100  slow tracking: 1-5 % (measured at 20 MHz).
 * Until the search has been on its second channel, the lowest bit is set too.
 * So only the slow one. What stays of that is taken out of the phases (offset.c). */
#define DC_WORDS 8u
#define DC_STOCK 0x01000100u
#define DC_TRACK 0x00000100u
static const uint32_t DC[DC_WORDS] = { 0x7120ebd4u, 0x7120ebf0u, 0x7120ec0cu, 0x7120ec28u,
                                       0x7120ec44u, 0x7120ec60u, 0x7120ec7cu, 0x7120ec98u };
typedef struct { req_t q; uint32_t w[2 * GAIN_TABLES + DC_WORDS + 1][2]; } gain_msg_t;

/* The message that sets a gain (RADIO_GAIN_NONE: the stock three) and lets the search run */
static void gain_msg(gain_msg_t *m, int db) {
    const uint32_t g = (uint8_t)(int8_t)db;
    unsigned n = 0;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = GAIN[i].addr;     m->w[n++][1] = stock ? GAIN[i].a : (GAIN[i].a & 0xffffu) | g << 16 | g << 24;
        m->w[n][0] = GAIN[i].addr + 4; m->w[n++][1] = stock ? GAIN[i].b : (GAIN[i].b & ~0xffu) | g;
    }
    for (unsigned i = 0; i < DC_WORDS; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = DC[i]; m->w[n++][1] = stock ? DC_STOCK : DC_TRACK;
    }
    m->w[n][0] = SEARCH_WORD; m->w[n++][1] = SEARCH_STOCK;
    m->q = (req_t){ MAGIC, CMD_WRITE, { n, 0, 0, 0 } };
}

/* Is this the firmware the addresses are for? The gains themselves may be ours, from a run that
 * was killed. */
static int gain_known(void) {
#if TG_GAIN_LAYOUT == 2
    return 1;           /* the hook writes the chip itself, without the L1 core's tables */
#else
    uint32_t v;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        if (read_word(GAIN[i].addr, &v) < 0 || (v & 0xffffu) != (GAIN[i].a & 0xffffu)) return 0;
        if (read_word(GAIN[i].addr + 4, &v) < 0 || (v & ~0xffu) != (GAIN[i].b & ~0xffu)) return 0;
    }
    for (unsigned i = 0; i < DC_WORDS; i++)
        if (read_word(DC[i], &v) < 0 || (v & ~(DC_STOCK | 1u))) return 0;
    return 1;
#endif
}

static int gain_set_idle(int db) {
#if TG_GAIN_LAYOUT == 2
    if (db == RADIO_GAIN_NONE) return 0;        /* the L1 core sets its own at each window it opens */
    {
        const uint32_t pk = __atomic_load_n(&R.gain4_want_pk, __ATOMIC_ACQUIRE);
        if (pk & 0x80000000u) {
            const int gains[4] = { (int)(pk & 0xffu), (int)((pk >> 8) & 0xffu),
                                   (int)((pk >> 16) & 0xffu), (int)((pk >> 24) & 0x7fu) };
            uint32_t st = 1;
            return command4(CMD_N3_GAIN4, gains, &st) < 0 || st ? -1 : 0;
        }
    }
    uint32_t st = 1;
    return command(CMD_N3_GAIN, (uint32_t)db, &st) < 0 || st ? -1 : 0;
#else
    gain_msg_t m;
    rsp_t r;
    gain_msg(&m, db);
    if (bulk(R.ep_out, &m, sizeof m, 1000) != (int)sizeof m || bulk_in(&r, sizeof r, 3000) != (int)sizeof r) return -1;
    return r.magic == MAGIC && r.cmd == CMD_WRITE && r.status == m.q.a[0] ? 0 : -1;
#endif
}

static int write_streaming(gain_msg_t *pm) {
    static gain_msg_t m;
    rsp_t r;
    if (R.out_busy) return -1;
    m = *pm;
    if (submit(&g_out, R.ep_out, &m, (int)(sizeof m.q + m.q.a[0] * sizeof m.w[0])) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_WRITE || r.status != m.q.a[0] || r.len ? -1 : 0;
}


/* Without a gap: the held search sent to its state 1, which opens a new window with the new gain (the AGC init copies
 * the presets) on the same channel, and is held again. 0 samples lost, a few lines. At 20 MHz with four receivers
 * (beyond the search's own limit of two) about one in 500-1000 of these stalls L1C into an assert and the radio
 * restarts (stress, 2026-12-09); flights change gain about once a minute, so that is one restart in 8-16 hours. */
#define SEARCH_STATE 0x71248f40u        /* the held search's state: 2 */
#if TG_GAIN_LAYOUT == 2
/* The hook answers between two requests, so the reply is among the frames */
static int gain_set_streaming_n3(int db) {
    static req_t q;
    rsp_t r;
    if (R.out_busy) return -1;
    q = (req_t){ MAGIC, CMD_N3_GAIN, { (uint32_t)db, 0, 0, 0 } };
    if (submit(&g_out, R.ep_out, &q, (int)sizeof q) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_N3_GAIN || r.status || r.len ? -1 : 0;
}
static int gain_set_streaming_n3_4(const int steps[4]) {
    static req_t q;
    rsp_t r;
    if (R.out_busy) return -1;
    q = (req_t){ MAGIC, CMD_N3_GAIN4, { (uint32_t)steps[0], (uint32_t)steps[1], (uint32_t)steps[2], (uint32_t)steps[3] } };
    if (submit(&g_out, R.ep_out, &q, (int)sizeof q) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_N3_GAIN4 || r.status || r.len ? -1 : 0;
}
#endif
static int gain_set_gapless(int db) {
#if TG_GAIN_LAYOUT == 2
    return gain_set_streaming_n3(db);
#else
    gain_msg_t m;
    gain_msg(&m, db);
    m.w[m.q.a[0] - 1][0] = SEARCH_STATE;           /* instead of releasing the search */
    m.w[m.q.a[0] - 1][1] = 1u;
    return write_streaming(&m);
#endif
}

void radio_gain(int db) {
    db = db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : db;
#if TG_TUNE_LAYOUT == 2
    __atomic_store_n(&R.gain4_want_pk, 0u, __ATOMIC_RELEASE);
#endif
    if (R.gain_ok) __atomic_store_n(&R.gain_want, db, __ATOMIC_RELAXED);
}

#if TG_TUNE_LAYOUT == 2
void radio_gain4(int base_db, const int ant_db[4]) {
    if (!R.gain_ok || !ant_db) return;
    base_db = base_db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : base_db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : base_db;
    uint32_t pk = 0x80000000u;
    for (int i = 0; i < 4; i++) {
        const int db = ant_db[i] < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : ant_db[i] > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : ant_db[i];
        int idx = (45 - db) / 2;
        if (idx < 0) idx = 0;
        if (idx > 43) idx = 43;
        pk |= (uint32_t)idx << (8 * i);
    }
    __atomic_store_n(&R.gain_want, base_db, __ATOMIC_RELAXED);
    __atomic_store_n(&R.gain4_want_pk, pk, __ATOMIC_RELEASE);
}
#endif

static struct { uint32_t run, at, len16; } g_fields;    /* under R.mu */
void radio_fields(uint32_t run, uint32_t at, uint32_t len16) {
    pthread_mutex_lock(&R.mu);
    g_fields.run = run; g_fields.at = at; g_fields.len16 = len16;
    pthread_mutex_unlock(&R.mu);
}

/* A request with what is known of the fields now: the analog mod's headband antennas. OpenOFDM has none to look at
 * (its hook takes a0 and a1 as they are), so the request goes as it is. */
static int g_doubt = -1;                /* atomic; N3: the antenna that counts 12 dB less in the hook's choice, -1 none */
void radio_doubt(int ant) { __atomic_store_n(&g_doubt, ant, __ATOMIC_RELAXED); }
static req_t with_fields(req_t q) {
    (void)g_fields;
#if TG_TUNE_LAYOUT == 2
    /* the hook reads the flags of every request: the viewer's choice of a doubted antenna follows at once, no restart */
    const int d = __atomic_load_n(&g_doubt, __ATOMIC_RELAXED);
    if (d >= -1 && (q.a[3] & IQP_F_ANT_SLOW)) {
        q.a[3] &= ~(0x80000000u | (3u << 26));
        if (d >= 0) q.a[3] |= IQP_F_DOUBT(d);
    }
#endif
    return q;
}

static int g_again;                     /* atomic; stays until it is done, also over a break of the stream */
void radio_gain_again(int db) {
    if (!R.gain_ok) return;             /* unknown firmware: nothing is written there */
#if TG_TUNE_LAYOUT == 2
    if (__atomic_load_n(&R.gain4_want_pk, __ATOMIC_ACQUIRE) & 0x80000000u) {
        db = db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : db;
        __atomic_store_n(&R.gain_want, db, __ATOMIC_RELAXED);
    } else
#endif
        radio_gain(db);
    __atomic_store_n(&g_again, 1, __ATOMIC_RELEASE);
}

#if TG_TUNE_LAYOUT == 2
/* ---- dsp_live (test.txt): our DSP image left running after the dsp-test, looked at between two stream requests ----
 * One question in a gap, once a second, after the stream's first 5 s: a NOOP, a copy of 16 KiB and one of 24 KiB from the
 * sample ring into the DSP's memory, then 64 bytes of what arrived. The copy's rate comes from the difference of the
 * two copies (the round trip cancels), against the 246 MB/s that four antennas at 30.72 MS/s need. */
#define DSP_LIVE_RING 0x732f8000u       /* hook.c PK_RING_BASE */
#define DSP_LIVE_DMEM 0x20000u          /* free in our image (the dsp-test's buffers) */
static int g_dsp_live;                  /* atomic */
static struct { unsigned step, looks; uint32_t noop, d16, d24, sum, fe_w0, fe_frames, fe_wait, fe_at;
                  fe27_stats_t fs; uint64_t next_us; int dead; } g_dl;
void radio_dsp_live(int on) { __atomic_store_n(&g_dsp_live, on, __ATOMIC_RELEASE); }

static int dsp_live_step(void) {
    static struct { req_t q; uint32_t ex[3]; } m;
    static const char *const what[3] = { "NOOP", "copy of 16 KiB", "copy of 24 KiB" };
    rsp_t r;
    uint8_t body[64];
    memset(&r, 0, sizeof r);
    const unsigned s = g_dl.step % 4u;
    for (struct usbdevfs_urb *u = NULL; R.out_busy && ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0; ) {
        if (u == &g_out) R.out_busy = 0;
        else g_early.u[g_early.wr++ % URBS] = u;
    }
    if (R.out_busy) return -1;
    unsigned len;
    /* 2: the DSP is the stream's front end (hook/fe27_run.h): its counters instead of a NOOP */
    const int fe = __atomic_load_n(&g_dsp_live, __ATOMIC_ACQUIRE) == 2;
    /* with the front end, the hook's fe27_stats_t (its address from the last status) in place of the DMEM look */
    const int fs = fe && s == 3u && g_dl.fe_at != 0u;
    if (s == 3u) {
        m.q = (req_t){ MAGIC, CMD_READ, { fs ? g_dl.fe_at : DSP_DMEM_GLOBAL + DSP_LIVE_DMEM, 64u, 0u, 0u } };
        len = (unsigned)sizeof m.q;
    } else if (s == 0u && fe) {
        m.q = (req_t){ MAGIC, CMD_DSP_CTL, { DSP_CTL_FE27, 2u, 0u, 0u } };
        len = (unsigned)sizeof m.q;
    } else {
        m.q = (req_t){ MAGIC, CMD_DSP_CTL, { DSP_CTL_RPC, s ? DSP_OP_DDMA_IN : DSP_OP_NOOP, s ? DSP_LIVE_RING : 0u,
                                             s ? DSP_LIVE_DMEM : 0u } };
        m.ex[0] = s == 1u ? 16384u : s == 2u ? 24576u : 0u; m.ex[1] = m.ex[2] = 0u;
        len = (unsigned)sizeof m;
    }
    if (submit(&g_out, R.ep_out, &m, (int)len) < 0) return -1;
    R.out_busy = 1;
    const uint32_t want_cmd = s == 3u ? CMD_READ : CMD_DSP_CTL, want_len = s == 3u ? 64u : (uint32_t)sizeof(dsp_ctl_rsp_t);
    if (read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != want_cmd || r.len != want_len ||
        read_exact(body, r.len) < 0) {
        fprintf(stderr, "dsp-live: no answer to the %s (cmd %u len %u): the stream ends here\n", s == 3u ? "read" : what[s],
                (unsigned)r.cmd, (unsigned)r.len);
        return -1;
    }
    g_dl.step++;
    if (s < 3u) {
        dsp_ctl_rsp_t c;
        memcpy(&c, body, sizeof c);
        if (r.status != 0u) {
            fprintf(stderr, "dsp-live: the %s failed (status 0x%08x, rc %d, DSP status 0x%08x): our DSP no longer answers, "
                    "no more looks\n", what[s], (unsigned)r.status, (int)c.w0, (unsigned)c.w1);
            g_dl.dead = 1;
            return 0;
        }
        if (s == 0u && fe) { g_dl.fe_w0 = c.w0; g_dl.fe_frames = c.w1; g_dl.fe_wait = c.cycles; g_dl.fe_at = c.a4; }
        else if (s == 0u) g_dl.noop = c.cycles; else if (s == 1u) g_dl.d16 = c.cycles; else g_dl.d24 = c.cycles;
        return 0;
    }
    if (fs) {
        fe27_stats_t t;
        _Static_assert(sizeof t == 64u, "fe27_stats_t: 64 bytes");
        memcpy(&t, body, sizeof t);
        if (t.magic != FE27_STATS_MAGIC) {
            fprintf(stderr, "dsp-live: the hook's front-end numbers at 0x%08x not there (0x%08x)\n", (unsigned)g_dl.fe_at,
                    (unsigned)t.magic);
            return 0;
        }
        const uint32_t ds = t.samples - g_dl.fs.samples, df = t.frames - g_dl.fs.frames;
        double cy[5], tot = 0.0;
        for (unsigned k = 0; k < 5u; k++) {
            cy[k] = ds ? 16.0 * (double)(uint32_t)(t.c[k] - g_dl.fs.c[k]) / (double)ds : 0.0;
            tot += cy[k];
        }
        fprintf(stderr, "dsp-live: front end, cycles per output sample (budget 23.1): frame start %.1f, USB %.1f, "
                "waits for the DSP %.1f, cache of the copies %.1f, read, pack and DC %.1f, total %.1f\n", cy[0], cy[1],
                cy[2], cy[3], cy[4], tot);
        /* (the frame start's parts, t.s[], are no longer timed by the hook: measured once, 2026-12-21) */
        fprintf(stderr, "dsp-live: %.0f output samples a frame, weights unchanged in %u of %u frames\n",
                df ? (double)ds / df : 0.0, (unsigned)(t.wskip - g_dl.fs.wskip), (unsigned)df);
        g_dl.fs = t;
        return 0;
    }
    unsigned nz = 0;
    uint32_t sum = 0x811c9dc5u;
    for (unsigned i = 0; i < 64u; i++) { nz += body[i] != 0; sum = (sum ^ body[i]) * 16777619u; }
    const double d_us = ((double)g_dl.d24 - (double)g_dl.d16) / 624.0;
    char rate[48];
    if (d_us > 0.0) snprintf(rate, sizeof rate, "%.0f MB/s", 8192.0 / d_us);
    else snprintf(rate, sizeof rate, "unknown (24 KiB not slower)");
    fprintf(stderr, "dsp-live: look %u: NOOP %.2f us, copy 16 KiB %.1f us, 24 KiB %.1f us, so %s from the ring (four antennas "
            "need 246 MB/s); %u of 64 bytes copied not 0, %s\n", ++g_dl.looks, g_dl.noop / 624.0, g_dl.d16 / 624.0,
            g_dl.d24 / 624.0, rate, nz, g_dl.looks > 1u && sum == g_dl.sum ? "the same as the last look (stale)" : "new data");
    g_dl.sum = sum;
    if (fe)
        fprintf(stderr, "dsp-live: front end %s, %u frames through the DSP, longest wait for a block %.1f us, fails %u%s\n",
                (g_dl.fe_w0 & 1u) ? "on" : "OFF", g_dl.fe_frames, g_dl.fe_wait / 624.0, g_dl.fe_w0 >> 16,
                (g_dl.fe_w0 >> 8) & 0xffu ? ((g_dl.fe_w0 >> 8 & 0xffu) == 3u ? " (last: a block late)" :
                                             (g_dl.fe_w0 >> 8 & 0xffu) == 4u ? " (last: the op did not end)" :
                                             (g_dl.fe_w0 >> 8 & 0xffu) == 2u ? " (last: the DSP busy)" :
                                             (g_dl.fe_w0 >> 8 & 0xffu) == 6u ? " (last: its copy out to SHARERAM wrong)" :
                                             " (last: other)") : "");
    return 0;
}
#endif

static int stream(void) {
    R.piece = 0; R.beat = 0;
    R.head = R.off = R.len = 0; R.pos = 0; R.run++; R.have = R.queued = R.out_busy = 0;
#if TG_TUNE_LAYOUT == 2
    g_early.wr = g_early.rd = 0;
#endif
    for (unsigned i = 0; i < (unsigned)R.urbs; i++) if (submit_in(i) < 0) return -1;
    req_t q = R.first, more = R.first, last = R.first;
    more.a[3] |= IQP_F_CONTINUE;
    last.a[0] = R.small ? IQP_SMALL_URB / IQP_SMALL_BYTES : 1; last.a[3] = (last.a[3] | IQP_F_CONTINUE) & ~IQP_F_KEEP;
    if (ask(&q) < 0) return -1;
#if TG_TUNE_LAYOUT == 2
    g_dl.next_us = 0;
#endif
    while (!__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE)) {
#if TG_TUNE_LAYOUT == 2
        /* No look while the DSP is the stream's front end (2): each look ends the pipelined requests for a while. (It
         * did not cause the picture bursts of 2026-12-21: no samples were lost, and they stayed without it) */
        if (__atomic_load_n(&g_dsp_live, __ATOMIC_ACQUIRE) == 1 && !g_dl.dead) {
            const uint64_t t = now_us();
            if (!g_dl.next_us) g_dl.next_us = t + 5000000u;
            else if (t >= g_dl.next_us) {
                g_dl.next_us = t + 1000000u;
                const req_t next = with_fields(more);
                if (chunk(&q, NULL) < 0 || dsp_live_step() < 0 || ask(&next) < 0) return -1;
                q = next;
                continue;
            }
        }
#endif
#if TG_TUNE_LAYOUT == 2
        {
            const uint32_t pk = __atomic_load_n(&R.gain4_want_pk, __ATOMIC_ACQUIRE);
            if (pk & 0x80000000u) {
                const int want = __atomic_load_n(&R.gain_want, __ATOMIC_RELAXED);
                const int again = __atomic_load_n(&g_again, __ATOMIC_ACQUIRE);
                if (want == R.gain_now && pk == R.gain4_now_pk && !again) {
                    const req_t next = with_fields(more);
                    if (chunk(&q, &next) < 0) return -1;
                    q = next;
                    continue;
                }
                const int want4[4] = { (int)(pk & 0xffu), (int)((pk >> 8) & 0xffu),
                                       (int)((pk >> 16) & 0xffu), (int)((pk >> 24) & 0x7fu) };
                if (chunk(&q, NULL) < 0 || gain_set_streaming_n3_4(want4) < 0 || ask(&more) < 0) return -1;
                R.epoch_wait = R.small ? 4 * APPLIED : APPLIED;
                R.gain_now = want;
                R.gain4_now_pk = pk;
                if (again) __atomic_store_n(&g_again, 0, __ATOMIC_RELEASE);
                pthread_mutex_lock(&R.mu);
                R.st.gains++;
                pthread_mutex_unlock(&R.mu);
                q = more;
                continue;
            }
        }
#endif
        const int want = __atomic_load_n(&R.gain_want, __ATOMIC_RELAXED);
        const int again = __atomic_load_n(&g_again, __ATOMIC_ACQUIRE);
        if (want == R.gain_now && !again) {
            const req_t next = with_fields(more);
            if (chunk(&q, &next) < 0) return -1;
            q = next;
            continue;
        }
        if (chunk(&q, NULL) < 0 || gain_set_gapless(want) < 0 || ask(&more) < 0) return -1;
        R.epoch_wait = R.small ? 4 * APPLIED : APPLIED;
        R.gain_now = want;
        if (again) __atomic_store_n(&g_again, 0, __ATOMIC_RELEASE);
        pthread_mutex_lock(&R.mu);
        R.st.gains++;
        pthread_mutex_unlock(&R.mu);
        q = more;
    }
    /* one request is still out; after it a last frame that stops the radio's buffer */
    return chunk(&q, &last) < 0 || chunk(&last, NULL) < 0 ? -1 : 0;
}

/* The requests and transfers for a stream, in small pieces or in whole frames */
static void plan(int small) {
    /* IQP_FMT_PH8X2: 2 bytes a sample in frames (and transfers) twice as long: as many samples a frame, so the hook's cost
     * per frame stays spread as thin (raw frames of a quarter of the samples took it to 50 core cycles a sample) */
    const uint32_t flags = R.flags;
    /* Goggles N3, four combined: 4 bits at 30.72 MS/s from the radio (hook.c pk_args), frames as one antenna's */
    const int n3mrc = !TG_CAPS_WIDE && !small && (flags & IQP_F_FOUR) && (flags & IQP_F_OFDM27_CP) && !(flags & IQP_F_OFDM27_HW) &&
                      R.antennas == RADIO_ALL;
    const int ofdm20 = (flags & IQP_F_OFDM20) != 0, ofdm27 = !n3mrc && (flags & (IQP_F_OFDM27_CP | IQP_F_OFDM27_HW)) != 0,
              ofdm30 = (n3mrc || (flags & IQP_F_OFDM30) != 0) && !ofdm27;
    const int four = !small && !ofdm27 && !n3mrc && (flags & IQP_F_FOUR) && R.antennas == RADIO_ALL, raw = four || ((flags & IQP_F_COMBINE) && R.antennas == RADIO_ALL);
    const unsigned hdr = (unsigned)sizeof(struct iqp_frame_hdr);
    R.urbs = small ? SMALL_URBS : URBS;
    /* one packet more than a frame: the zero-length packet the radio ends every frame with then completes the frame's own
     * transfer, not an empty one of its own (measured: half of all reaps were empty) */
    /* the Goggles N3's USB requests take 16 KiB at the most (hook.c usb_pool_widen_n3) */
    const unsigned f30 = TG_CAPS_WIDE ? RADIO_FRAME_MAX : RADIO_FRAME_2;
    const unsigned f27 = TG_CAPS_WIDE ? RADIO_FRAME_31K : RADIO_FRAME_2;     /* N3: 10912 6-bit samples in 16 KiB */
    R.urb = small ? IQP_SMALL_URB : four ? RADIO_FRAME_MAX : ofdm30 ? f30 : ofdm27 ? f27 : (raw || ofdm20) ? RADIO_FRAME_2 : (RADIO_FRAME + 1024u);
    R.first = (req_t){ MAGIC, CMD_IQ_STREAM_PACKED, { small ? SMALL_CHUNK : CHUNK, (uint32_t)R.antennas,
        small ? IQP_SMALL_N : four ? (RADIO_FRAME_MAX - 1024u - hdr) / 8u : raw ? (RADIO_FRAME_2 - hdr - IQP_PH8X2_PRELUDE) / 2u :
        ofdm27 ? (((f27 - hdr) / 3u) * 2u) :
        ofdm30 ? (f30 - hdr) : (ofdm20 ? RADIO_FRAME_2 : RADIO_FRAME) - hdr,
        (small ? R.flags : R.flags & ~IQP_F_CP_OFFLOAD) | IQP_F_KEEP } };
    __atomic_store_n(&R.small, small, __ATOMIC_RELEASE);
}

static void *reader(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "oo_radio");
    if (sysconf(_SC_NPROCESSORS_ONLN) >= 4) {
        cpu_set_t cs;
        CPU_ZERO(&cs);
        CPU_SET(3, &cs);
        sched_setaffinity(0, sizeof cs, &cs);
    }
    struct sched_param sp = { .sched_priority = RADIO_PRIO };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    for (int tries = 0;; tries++) {
        const uint32_t before = R.st.frames;        /* only this thread writes it */
        R.unclean = 0;
        const int r = stream();
        queue_stop();
        if (r == 0) break;
        if (R.st.frames - before > 500) tries = 0;
        /* never a picture's worth from CP: the goggles combine the antennas. What worked and broke off is another matter */
        if (R.small && !__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) && (R.refused || (tries && R.st.frames < 500 && !R.unclean))) {
            fprintf(stderr, "radio: its second core %s, whole frames from now on\n", R.refused ? "does not answer" : "sends nothing");
            plan(0);
            tries = 0;
        }
        /* a start that brought nothing at all is not asked twice: the goggles then load the radio anew. The N3's gets three tries */
        const int over = __atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) || tries >= (R.st.frames == before && TG_CP_LAYOUT != 2 ? 1 : 3);
        pthread_mutex_lock(&R.mu);
        if (over) R.st.failed = 1;
        else R.st.restarts++;
        R.st.silent_ms = (uint32_t)((now_us() - R.good_us) / 1000u);
        pthread_mutex_unlock(&R.mu);
        if (over) break;
        usleep(300000);                 /* the hook gives up on the broken transfer */
        uint8_t junk[16384];
        while (bulk(R.ep_in, junk, sizeof junk, 50) > 0) { }
#if TG_CP_LAYOUT == 2
        /* The N3's second core: alive (its count moves), and on which job (2026-12-20 17:22: after 51 s it did not finish
         * one, and the stream did not come back). 0x611ff000: ready, count, done; +0x44 asked; +0x0c the last job's cycles */
        if (R.why < 12u) {
            uint32_t v[33] = { 0 }, c2 = 0, d2 = 0, i2 = 0;
            /* +0x1c a fault (0xfa000000 | exception, 0 none), +0x20 CFSR, +0x24 HFSR, +0x28 PC, +0x2c LR, +0x30 BFAR,
             * +0x34 MMFAR, +0x38 its vector table, +0x3c the SP it came with; the job: +0x58 start, +0x5c out,
             * +0x60 samples, +0x64 shift, +0x6c phase */
            const uint32_t off[33] = { 0x00u, 0x04u, 0x08u, 0x44u, 0x0cu, 0x18u, 0x1cu, 0x20u, 0x24u, 0x28u, 0x2cu,
                                       0x58u, 0x5cu, 0x60u, 0x64u, 0x6cu, 0x30u, 0x34u, 0x38u, 0x3cu,
                                       0xe00u, 0xe04u, 0xe08u, 0xe0cu, 0xe10u, 0xe14u, 0xe18u, 0xe1cu, 0xe20u, 0xe24u, 0xe28u, 0xe2cu, 0xc00u };
            int ok = 1;
            for (int i = 0; i < 33 && ok; i++) ok = read_word(0x611ff000u + off[i], &v[i]) == 0;
            usleep(200000);
            if (ok) ok = read_word(0x611ff004u, &c2) == 0 && read_word(0x611ff008u, &d2) == 0 && read_word(0x611ff018u, &i2) == 0;
            R.why++;
            /* idle: its loop between jobs (0x18), which does not move while a job runs or something else holds the core */
            if (ok) fprintf(stderr, "radio: second core: ready=%08x jobs %u -> %u, idle %u -> %u in 200 ms, done %u -> %u, asked %u, last job %u cycles\n",
                            v[0], v[1], c2, v[5], i2, v[2], d2, v[3], v[4]);
            if (ok) fprintf(stderr, "radio: second core: %s (%08x), entered as %08x (ipsr, control<<8, primask<<16, basepri<<24), test %u, sp at start %08x; job from %u to %08x, %u samples, shift %u, phase %u\n",
                            (v[6] >> 20) == 0x10bu ? "stopped inside a job" : v[6] ? "?" : "stopped between jobs", v[6],
                            v[16], v[17], v[19], v[11], v[12], v[13], v[14], v[15]);
            else fprintf(stderr, "radio: second core: its page did not read\n");
            {   /* did DJI reset or reload the core? its idle patch (ours or stock), the hook's first code words, the code's
                 * own page, a slot, a main-memory word: which of them still read, which are what we wrote */
                uint32_t w[8] = { 0 }; int g[8];
                const uint32_t ad[8] = { TG_CP_IDLE_AT, TG_CP_IDLE_AT + 4u, TG_CP_HOOK_LOAD_GLOBAL, TG_CP_HOOK_LOAD_GLOBAL + 4u,
                                         TG_CP_HOOK_LOAD_GLOBAL + 8u, 0x611fe000u, 0x611f0000u, 0x611ff800u };
                for (int i = 0; i < 8; i++) g[i] = read_word(ad[i], &w[i]) == 0;
                fprintf(stderr, "radio: second core: reset check (usb errno %d; read? value; idle patch ours %08x stock %08x):", g_bulk_errno, (unsigned)TG_CP_IDLE_OURS, (unsigned)TG_CP_IDLE_ORIG);
                for (int i = 0; i < 8; i++) { if (g[i]) fprintf(stderr, " %08x=%08x", ad[i], w[i]); else fprintf(stderr, " %08x=none", ad[i]); }
                fprintf(stderr, "\n");
            }
            /* does the core still take interrupts, and where was it: page +0xe30 all, +0xe34 xPSR, +0xe40.. last four
             * (exception, PC), +0xc00 + 4 n how often each exception was entered */
            if (ok) {
                uint32_t ir[10] = { 0 }, ir2 = 0, cnt[64] = { 0 };
                const uint32_t io[10] = { 0xe30u, 0xe34u, 0xe40u, 0xe44u, 0xe48u, 0xe4cu, 0xe50u, 0xe54u, 0xe58u, 0xe5cu };
                int ok2 = 1;
                for (int i = 0; i < 10 && ok2; i++) ok2 = read_word(0x611ff000u + io[i], &ir[i]) == 0;
                for (int i = 0; i < 64 && ok2; i++) ok2 = read_word(0x611ff000u + 0xc00u + 4u * (uint32_t)i, &cnt[i]) == 0;
                usleep(200000);
                if (ok2) ok2 = read_word(0x611ff000u + 0xe30u, &ir2) == 0;
                if (ok2) {
                    fprintf(stderr, "radio: second core: interrupts %u -> %u in 200 ms; last interrupted xPSR %08x; last four (exception:pc) %u:%08x %u:%08x %u:%08x %u:%08x; entered:",
                            ir[0], ir2, ir[1], ir[2], ir[3], ir[4], ir[5], ir[6], ir[7], ir[8], ir[9]);
                    for (int i = 0; i < 64; i++) if (cnt[i]) fprintf(stderr, " %d=%u", i, cnt[i]);
                    fprintf(stderr, "\n");
                } else fprintf(stderr, "radio: second core: interrupt counts did not read\n");
            }
            /* the fault record (cp_hook.c): v[20..31] = page +0xe00..0xe2c */
            if (ok) fprintf(stderr, "radio: second core: fault %08x (0 none) x%u: CFSR %08x HFSR %08x PC %08x LR %08x BFAR %08x MMFAR %08x SP %08x xPSR %08x; vector table %08x -> %08x\n",
                            v[20], v[29], v[21], v[22], v[23], v[24], v[25], v[26], v[27], v[28], v[30], v[31]);
        }
#endif
    }
    pthread_mutex_lock(&R.mu);
    pthread_cond_signal(&R.cv);
    pthread_mutex_unlock(&R.mu);
    void (*const take)(radio_frame_t *) = __atomic_load_n(&R.direct, __ATOMIC_ACQUIRE);
    if (take) take(NULL);
    return NULL;
}

void radio_direct(void (*take)(radio_frame_t *)) { __atomic_store_n(&R.direct, take, __ATOMIC_RELEASE); }
int radio_small(void) { return __atomic_load_n(&R.small, __ATOMIC_ACQUIRE); }

int radio_start(int antennas, uint32_t flags) {
    R.antennas = antennas; R.flags = flags; R.refused = 0; R.why = 0;
    plan(0);   /* OFDM: whole frames (the analog mod's small pieces are not used) */
    __atomic_store_n(&R.stop, 0, __ATOMIC_RELEASE); R.wr = R.rd = 0; R.waiters = 0; R.carry = 0;
    R.gain_in = R.gain_now;
    memset(&R.st, 0, sizeof R.st);
    R.good_us = now_us();
    if (R.small && !R.sbuf[0]) {
        for (int i = 0; i < SMALL_URBS; i++) {
            void *m = mmap(NULL, IQP_SMALL_URB, PROT_READ | PROT_WRITE, MAP_SHARED, R.fd, 0);
            if (m == MAP_FAILED) {
                fprintf(stderr, "radio: no memory for small pieces, whole frames instead\n");
                while (i--) { munmap(R.sbuf[i], IQP_SMALL_URB); R.sbuf[i] = NULL; }
                plan(0);
                break;
            }
            R.sbuf[i] = m;
        }
    }
    if (pthread_create(&R.th, NULL, reader, NULL) != 0) return -1;
    R.running = 1;
    return 0;
}

radio_frame_t *radio_next(int ms) {
    const unsigned rd = R.rd;
    if (__atomic_load_n(&R.wr, __ATOMIC_ACQUIRE) != rd) return &R.ring[rd % RING];
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    t.tv_nsec += (long)(ms % 1000) * 1000000L; t.tv_sec += ms / 1000;
    if (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; t.tv_sec++; }
    pthread_mutex_lock(&R.mu);
    __atomic_store_n(&R.waiters, 1, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&R.wr, __ATOMIC_SEQ_CST) == rd && !__atomic_load_n(&R.st.failed, __ATOMIC_RELAXED))
        if (pthread_cond_timedwait(&R.cv, &R.mu, &t) != 0) break;
    __atomic_store_n(&R.waiters, 0, __ATOMIC_RELEASE);
    radio_frame_t *f = (__atomic_load_n(&R.wr, __ATOMIC_ACQUIRE) == rd) ? NULL : &R.ring[rd % RING];
    pthread_mutex_unlock(&R.mu);
    return f;
}

void radio_done(void) {
    __atomic_store_n(&R.rd, R.rd + 1u, __ATOMIC_RELEASE);
}

void radio_stats(radio_stats_t *s) {
    pthread_mutex_lock(&R.mu);
    *s = R.st;
    s->frames = __atomic_load_n(&R.st.frames, __ATOMIC_RELAXED);
    s->overruns = __atomic_load_n(&R.st.overruns, __ATOMIC_RELAXED);
    s->hw27 = __atomic_load_n(&R.st.hw27, __ATOMIC_RELAXED);
    s->mrc = __atomic_load_n(&R.st.mrc, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&R.mu);
}

void radio_stop(void) {
    if (!R.running) return;
    __atomic_store_n(&R.stop, 1, __ATOMIC_RELEASE);
    pthread_join(R.th, NULL);
    R.running = 0;
}

void radio_close(void) {
    if (R.fd < 0) return;
    radio_stop();
    if (R.st.failed) { release(); return; }     /* it no longer answers: asking took 8 s, and whoever waits kills after 3 */
    if (R.gain_ok && gain_set_idle(RADIO_GAIN_NONE) < 0) fprintf(stderr, "radio: the stock gains were not restored\n");
    /* not back to O4's channels: it would link with an aircraft. Leaving analog restarts the radio anyway. */
    if (command(CMD_TUNE, PARK, NULL) < 0) fprintf(stderr, "radio: its search did not leave the channel\n");
    release();
}

void radio_drop(void) {
    if (R.fd < 0) return;
    radio_stop();
    release();
}

/* ---- Clean-room CEVA-XC DSP staging & RPC (receive DSP only, idle radio) ---- */
static int dsp_stage_buf(uint32_t dst_addr, const uint8_t *src, uint32_t len) {
    uint8_t tx[sizeof(req_t) + DSP_STAGE_CHUNK];
    uint8_t rx[64];
    for (uint32_t off = 0u; off < len;) {
        const uint32_t chunk = (len - off > DSP_STAGE_CHUNK) ? DSP_STAGE_CHUNK : (len - off);
        req_t q = { MAGIC, CMD_DSP_STAGE, { dst_addr + off, chunk, 0u, 0u } };
        memcpy(tx, &q, sizeof q);
        memcpy(tx + sizeof q, src + off, chunk);
        if (bulk(R.ep_out, tx, (unsigned)(sizeof q + chunk), 2000) != (int)(sizeof q + chunk)) return -1;
        rsp_t r;
        if (bulk_in(rx, sizeof rx, 3000) != (int)sizeof r) return -1;
        memcpy(&r, rx, sizeof r);
        if (r.magic != MAGIC || r.cmd != CMD_DSP_STAGE || r.status != 0u) {
            /* 0xdead0001: a hook without the DSP commands; 0xe0000010: an address outside the staging areas */
            fprintf(stderr, "radio: DSP staging refused at 0x%08x (cmd=%u st=0x%08x)\n",
                    (unsigned)(dst_addr + off), (unsigned)r.cmd, (unsigned)r.status);
            return -1;
        }
        if (r.len > 0u && r.len <= sizeof rx) {
            if (bulk_in(rx, sizeof rx, 3000) != (int)r.len) return -1;
        }
        off += chunk;
    }
    return 0;
}

static int dsp_ctl_xfer(uint32_t subop, uint32_t a1, uint32_t a2, uint32_t a3,
                        const uint32_t extra[3], dsp_ctl_rsp_t *out, uint32_t *status_out) {
    struct { req_t q; uint32_t ex[3]; } m;
    m.q = (req_t){ MAGIC, CMD_DSP_CTL, { subop, a1, a2, a3 } };
    const unsigned tx_len = extra ? (unsigned)sizeof m : (unsigned)sizeof m.q;
    if (extra) { m.ex[0] = extra[0]; m.ex[1] = extra[1]; m.ex[2] = extra[2]; }
    if (bulk(R.ep_out, &m, tx_len, 2000) != (int)tx_len) return -1;
    uint8_t rx[64];
    rsp_t r;
    if (bulk_in(rx, sizeof rx, 5000) != (int)sizeof r) return -1;
    memcpy(&r, rx, sizeof r);
    if (r.magic != MAGIC || r.cmd != CMD_DSP_CTL || r.len != sizeof(dsp_ctl_rsp_t)) return -1;
    if (bulk_in(rx, sizeof rx, 5000) != (int)sizeof(dsp_ctl_rsp_t)) return -1;
    if (out) memcpy(out, rx, sizeof *out);
    if (status_out) *status_out = r.status;
    return 0;
}

static uint8_t *dsp_read_file(const char *path, uint32_t max_len, uint32_t *out_len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    uint8_t *buf = malloc((size_t)max_len + 4u);
    if (!buf) { close(fd); return NULL; }
    uint32_t got = 0u;
    ssize_t n = 0;
    while (got <= max_len && (n = read(fd, buf + got, max_len + 1u - got)) > 0) got += (uint32_t)n;
    close(fd);
    if (n < 0 || got == 0u || got > max_len) { free(buf); return NULL; }
    *out_len = got;
    return buf;
}

static int dsp_mem_read(uint32_t addr, uint8_t *dst, uint32_t len) {
    for (uint32_t off = 0u; off < len;) {
        const uint32_t chunk = (len - off > 4096u) ? 4096u : (len - off);
        const req_t q = { MAGIC, CMD_READ, { addr + off, chunk, 0u, 0u } };
        uint8_t hdr_b[64];
        rsp_t r;
        if (bulk(R.ep_out, (void *)&q, sizeof q, 2000) != (int)sizeof q) return -1;
        if (bulk_in(hdr_b, sizeof hdr_b, 3000) != (int)sizeof r) return -1;
        memcpy(&r, hdr_b, sizeof r);
        if (r.magic != MAGIC || r.cmd != CMD_READ || r.len != chunk) return -1;
        for (uint32_t got = 0u; got < chunk;) {
            int n = bulk_in(dst + off + got, chunk - got, 3000);
            if (n <= 0) return -1;
            got += (uint32_t)n;
        }
        off += chunk;
    }
    return 0;
}

/* The first 64 bytes of a staged image read back: something else in the radio writing there shows up here */
static int dsp_stage_check(const char *what, uint32_t addr, const uint8_t *img, uint32_t len) {
    uint8_t got[64];
    const uint32_t n = len < sizeof got ? len : (uint32_t)sizeof got;
    if (dsp_mem_read(addr, got, n) != 0) {
        fprintf(stderr, "radio: DSP %s at 0x%08x could not be read back\n", what, (unsigned)addr);
        return -1;
    }
    for (uint32_t i = 0u; i < n; i++) {
        if (got[i] != img[i]) {
            fprintf(stderr, "radio: DSP %s at 0x%08x changed after staging (byte %u: 0x%02x, sent 0x%02x)\n",
                    what, (unsigned)addr, (unsigned)i, got[i], img[i]);
            return -1;
        }
    }
    return 0;
}

int radio_dsp_load(const char *boot_path, const char *rpc_path, uint32_t *boot_cyc) {
    if (R.fd < 0 || R.running) return -1;
    uint32_t boot_len = 0u, rpc_len = 0u;
    uint8_t *boot = dsp_read_file(boot_path, DSP_BOOT_MAX, &boot_len);
    uint8_t *rpc  = dsp_read_file(rpc_path, DSP_STAGE_MAX, &rpc_len);
    if (!boot || !rpc) {
        fprintf(stderr, "radio: cannot read DSP images (%s, %s)\n", boot_path, rpc_path);
        free(boot); free(rpc);
        return -1;
    }
    int rc = -1;
#if TG_TUNE_LAYOUT == 2
    /* The N3: through the L1C trampoline (hook/n3_dsp_boot.h) only. (The Goggles 3's sequence from the radio's main core,
     * never needed and a risk to the radio, is no longer in the hook) */
    const int tries = 1;
#else
    const int tries = 3;
#endif
    for (int t = 1; t <= tries && rc != 0; t++) {
        if (dsp_stage_buf(DSP_BOOT_ADDR, boot, boot_len) != 0 ||
            dsp_stage_buf(DSP_STAGE_ADDR, rpc, rpc_len) != 0) break;
        if (dsp_stage_check("loader", DSP_BOOT_ADDR, boot, boot_len) != 0 ||
            dsp_stage_check("image", DSP_STAGE_ADDR, rpc, rpc_len) != 0) break;
        dsp_ctl_rsp_t rsp;
        memset(&rsp, 0, sizeof rsp);
        uint32_t st = 1u;
#if TG_TUNE_LAYOUT == 2
        const uint32_t method = (t == 1) ? 0u : 2u;
#else
        const uint32_t method = 0u;
#endif
        const int xr = dsp_ctl_xfer(DSP_CTL_BOOT, method, 0u, 0u, NULL, &rsp, &st);
#if TG_TUNE_LAYOUT == 2
        if (xr == 0) {
            const uint32_t d = rsp.a4, step = (d >> 16) & 0xffu;
            fprintf(stderr, "radio: N3 DSP boot %s: %s, L1C calls %u, resets %u, magic 0x%08x, status 0x%08x, %u cycles\n",
                    method == 0u ? "through L1C" : "from the main core",
                    step == 1u ? "not firmware 01.00.0900 (hook word differs)" : step == 3u ? "running" : "no answer",
                    (unsigned)(d & 0xffu), (unsigned)((d >> 8) & 0xffu), (unsigned)rsp.w0, (unsigned)rsp.w1,
                    (unsigned)rsp.cycles);
            if (step == 1u) t = tries;                    /* another firmware: do not touch it from the main core either */
        }
#endif
        if (xr == 0 && st == 0u && rsp.w0 == DSP_RPC_MAGIC) {
            if (boot_cyc) *boot_cyc = rsp.cycles;
            if (t > 1) fprintf(stderr, "radio: clean-room DSP booted on try %d\n", t);
            rc = 0;
        } else {
            fprintf(stderr, "radio: clean-room DSP boot failed (st=0x%08x magic=0x%08x), try %d of %d\n",
                    st, rsp.w0, t, tries);
        }
    }
    free(boot);
    free(rpc);
    return rc;
}

int radio_dsp_write(uint32_t dmem_off, const void *buf, uint32_t len) {
    if (R.fd < 0 || R.running || dmem_off > DSP_DMEM_SIZE || len > DSP_DMEM_SIZE - dmem_off) return -1;
    return dsp_stage_buf(DSP_DMEM_GLOBAL + dmem_off, (const uint8_t *)buf, len);
}

int radio_dsp_read(uint32_t dmem_off, void *buf, uint32_t len) {
    if (R.fd < 0 || R.running || dmem_off > DSP_DMEM_SIZE || len > DSP_DMEM_SIZE - dmem_off) return -1;
    return dsp_mem_read(DSP_DMEM_GLOBAL + dmem_off, (uint8_t *)buf, len);
}

int radio_dsp_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4,
                  uint32_t *exec_cyc, uint32_t *out_a4) {
    if (R.fd < 0 || R.running) return -1;
    const uint32_t ex[3] = { a2, a3, a4 };
    dsp_ctl_rsp_t rsp;
    uint32_t st = 1u;
    if (dsp_ctl_xfer(DSP_CTL_RPC, op, a0, a1, ex, &rsp, &st) < 0 || st != 0u) return -1;
    if (exec_cyc) *exec_cyc = rsp.cycles;
    if (out_a4) *out_a4 = rsp.a4;
    return 0;
}

#if TG_TUNE_LAYOUT == 2
int radio_dsp_fe27(uint32_t on, uint32_t *w0, uint32_t *frames, uint32_t *wait_max) {
    if (R.fd < 0 || R.running) return -1;
    dsp_ctl_rsp_t rsp;
    uint32_t st = 1u;
    if (dsp_ctl_xfer(DSP_CTL_FE27, on, 0u, 0u, NULL, &rsp, &st) < 0) return -1;
    if (w0) *w0 = rsp.w0;
    if (frames) *frames = rsp.w1;
    if (wait_max) *wait_max = rsp.cycles;
    return st == 0u ? 0 : -1;
}
#endif

int radio_dsp_halt(void) {
    if (R.fd < 0 || R.running) return -1;
    dsp_ctl_rsp_t rsp;
    uint32_t st = 1u;
    return (dsp_ctl_xfer(DSP_CTL_HALT, 0u, 0u, 0u, NULL, &rsp, &st) == 0 && st == 0u) ? 0 : -1;
}
