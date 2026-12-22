// SPDX-License-Identifier: AGPL-3.0-or-later
#include "upscale.h"
#include <stddef.h>

#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define HAVE_NEON 1
#endif

/* One row of sw bytes (luma) or sw / 2 pairs (chroma) twice as wide, into d and, not NULL, into e as well: a row shown
 * twice is put together once. (llvm-mca's A55 takes twice the time for vst2q as for zips and plain stores.) */
static void row_x2(const uint8_t *s, uint8_t *d, uint8_t *e, int sw, int pairs) {
    int x = 0;
#ifdef HAVE_NEON
    for (; x + 32 <= sw; x += 32) {
        const uint8x16_t a = vld1q_u8(s + x), b = vld1q_u8(s + x + 16);
        uint8x16x2_t z, w;
        if (pairs) {
            const uint16x8x2_t p = vzipq_u16(vreinterpretq_u16_u8(a), vreinterpretq_u16_u8(a));
            const uint16x8x2_t q = vzipq_u16(vreinterpretq_u16_u8(b), vreinterpretq_u16_u8(b));
            z.val[0] = vreinterpretq_u8_u16(p.val[0]); z.val[1] = vreinterpretq_u8_u16(p.val[1]);
            w.val[0] = vreinterpretq_u8_u16(q.val[0]); w.val[1] = vreinterpretq_u8_u16(q.val[1]);
        } else {
            z = vzipq_u8(a, a);
            w = vzipq_u8(b, b);
        }
        for (int k = 0; k < 2; k++) {
            uint8_t *const o = k ? e : d;
            if (!o) break;
            vst1q_u8(o + 2 * x, z.val[0]);
            vst1q_u8(o + 2 * x + 16, z.val[1]);
            vst1q_u8(o + 2 * x + 32, w.val[0]);
            vst1q_u8(o + 2 * x + 48, w.val[1]);
        }
    }
#endif
    for (; x < sw; x++) {
        const int at = pairs ? 2 * (x & ~1) + (x & 1) : 2 * x, by = pairs ? 2 : 1;
        d[at] = d[at + by] = s[x];
        if (e) e[at] = e[at + by] = s[x];
    }
}

/* Column maps for the general case, built once per size */
static int      g_map_sw, g_map_dw;
static uint16_t g_xmap[1920];       /* luma: destination x -> source x */
static uint16_t g_cmap[960];        /* chroma pairs: destination pair -> source pair */
#ifdef HAVE_NEON
/* The same for 16 bytes at once: looked up among the 16 source bytes from `at` on */
typedef struct { uint8_t from[16]; uint16_t at; } grab_t;
static grab_t   g_ygrab[120], g_cgrab[120];
static int      g_grabs;            /* so many of them stay inside the source row */

static void row_grab(const uint8_t *s, uint8_t *d, const grab_t *g) {
    for (int i = 0; i < g_grabs; i++, d += 16) vst1q_u8(d, vqtbl1q_u8(vld1q_u8(s + g[i].at), vld1q_u8(g[i].from)));
}
#endif

static void build_maps(int sw, int dw) {
    if (g_map_sw == sw && g_map_dw == dw) return;
    for (int x = 0; x < dw && x < 1920; x++) g_xmap[x] = (uint16_t)((x * sw) / dw);
    for (int x = 0; x < dw / 2 && x < 960; x++) g_cmap[x] = (uint16_t)((x * (sw / 2)) / (dw / 2));
#ifdef HAVE_NEON
    g_grabs = 0;
    for (int b = 0; sw <= dw && b < dw / 16; b++) {     /* (a wider source's 16 would not fit the look-up) */
        g_ygrab[b].at = g_xmap[16 * b];
        g_cgrab[b].at = (uint16_t)(2 * g_cmap[8 * b]);
        if (g_ygrab[b].at + 16 > sw || g_cgrab[b].at + 16 > sw) break;
        for (int i = 0; i < 16; i++) {
            g_ygrab[b].from[i] = (uint8_t)(g_xmap[16 * b + i] - g_ygrab[b].at);
            g_cgrab[b].from[i] = (uint8_t)(2 * g_cmap[8 * b + i / 2] + i % 2 - g_cgrab[b].at);
        }
        g_grabs = b + 1;
    }
#endif
    g_map_sw = sw;
    g_map_dw = dw;
}

void nv12_upscale_prepare(int sw, int dw) {
    if (sw > 0 && dw > 0 && dw <= 1920 && dw != 2 * sw) build_maps(sw, dw);
}

void nv12_upscale(const uint8_t *sy, const uint8_t *suv, int sstride, int sw, int sh,
                  uint8_t *dy, uint8_t *duv, int dstride, int dw, int dh) {
    nv12_upscale_planes(sy, sstride, sw, sh, dy, dstride, dw, dh, suv, duv);
}

static void row_x2_mid(const uint8_t *s0, const uint8_t *s1, uint8_t *d, int sw, int pairs) {
    int x = 0;
#ifdef HAVE_NEON
    for (; x + 32 <= sw; x += 32) {
        const uint8x16_t a = vrhaddq_u8(vld1q_u8(s0 + x), vld1q_u8(s1 + x));
        const uint8x16_t b = vrhaddq_u8(vld1q_u8(s0 + x + 16), vld1q_u8(s1 + x + 16));
        uint8x16x2_t z, w;
        if (pairs) {
            const uint16x8x2_t p = vzipq_u16(vreinterpretq_u16_u8(a), vreinterpretq_u16_u8(a));
            const uint16x8x2_t q = vzipq_u16(vreinterpretq_u16_u8(b), vreinterpretq_u16_u8(b));
            z.val[0] = vreinterpretq_u8_u16(p.val[0]); z.val[1] = vreinterpretq_u8_u16(p.val[1]);
            w.val[0] = vreinterpretq_u8_u16(q.val[0]); w.val[1] = vreinterpretq_u8_u16(q.val[1]);
        } else {
            z = vzipq_u8(a, a);
            w = vzipq_u8(b, b);
        }
        vst1q_u8(d + 2 * x, z.val[0]);
        vst1q_u8(d + 2 * x + 16, z.val[1]);
        vst1q_u8(d + 2 * x + 32, w.val[0]);
        vst1q_u8(d + 2 * x + 48, w.val[1]);
    }
#endif
    for (; x < sw; x++) {
        const uint8_t m = (uint8_t)(((unsigned)s0[x] + (unsigned)s1[x] + 1u) >> 1);
        const int at = pairs ? 2 * (x & ~1) + (x & 1) : 2 * x, by = pairs ? 2 : 1;
        d[at] = d[at + by] = m;
    }
}

void nv12_upscale_planes(const uint8_t *sy, int sstride, int sw, int sh, uint8_t *dy, int dstride, int dw, int dh,
                         const uint8_t *suv, uint8_t *duv) {
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || dw > 1920) return;
    const int x2 = (dw == 2 * sw);
    if (!x2) build_maps(sw, dw);

    if (x2 && dy && (sh & 1) == 0 && dh * 2 == sh * 3) {
        for (int srow = 0, drow = 0; srow < sh; srow += 2, drow += 3) {
            const uint8_t *s0 = sy + (long)srow * sstride, *s1 = s0 + sstride;
            row_x2(s0, dy + (long)drow * dstride, NULL, sw, 0);
            row_x2_mid(s0, s1, dy + (long)(drow + 1) * dstride, sw, 0);
            row_x2(s1, dy + (long)(drow + 2) * dstride, NULL, sw, 0);
        }
    } else for (int y = 0; dy && y < dh; y++) {
        const int src = (int)(((long)y * sh) / dh);
        uint8_t *d = dy + (long)y * dstride;
        const uint8_t *s = sy + (long)src * sstride;
        if (x2) {
            const int twice = y + 1 < dh && (int)(((long)(y + 1) * sh) / dh) == src;
            if (twice) row_x2(s, d, d + dstride, sw, 0);
            else row_x2(s, d, NULL, sw, 0);
            y += twice;
        } else {
            int x = 0;
#ifdef HAVE_NEON
            row_grab(s, d, g_ygrab);
            x = 16 * g_grabs;
#endif
            for (; x < dw; x++) d[x] = s[g_xmap[x]];
        }
    }

    /* Chroma: half the rows, same scheme on U,V pairs */
    const int sch = sh / 2, dch = dh / 2, spairs = sw / 2, dpairs = dw / 2;
    for (int y = 0; duv && y < dch; y++) {
        const int src = (int)(((long)y * sch) / dch);
        uint8_t *d = duv + (long)y * dstride;
        const uint8_t *s = suv + (long)src * sstride;
        if (x2) {
            const int twice = y + 1 < dch && (int)(((long)(y + 1) * sch) / dch) == src;
            if (twice) row_x2(s, d, d + dstride, 2 * spairs, 1);
            else row_x2(s, d, NULL, 2 * spairs, 1);
            y += twice;
        } else {
            const uint16_t *s16 = (const uint16_t *)s;
            uint16_t *d16 = (uint16_t *)d;
            int x = 0;
#ifdef HAVE_NEON
            row_grab(s, d, g_cgrab);
            x = 8 * g_grabs;
#endif
            for (; x < dpairs; x++) d16[x] = s16[g_cmap[x]];
        }
    }
}
