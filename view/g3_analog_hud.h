/*
 * g3_analog_hud.h - the analog reception HUD's renderer: an anti-aliased sprite in premultiplied ARGB for the goggles'
 * 1920x1080 screen, drawn without libm. From AnalG3N (https://codeberg.org/yi5/AnalG3N, "Native 1920x1080 anti-aliased
 * customizable DJI Goggles 3 Analog HUD"), in tinkerglass under the AGPL with its author's permission (2026-12-13).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Changed for tinkerglass: one font (DJI's italic) and the signal's colours only, the caller counts the bars, a row for
 * each antenna in use, no recording (DJI shows its own), a strip for the screen's edge, the places, and the two
 * antennas in the headband.
 */
#ifndef ODJI_G3_ANALOG_HUD_H
#define ODJI_G3_ANALOG_HUD_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "../gen/tg_open_ofdm_contract.h"

#define G3H_SIDE_OFF     0
#define G3H_SIDE_LEFT    1
#define G3H_SIDE_RIGHT   2
#define G3H_SIDE_CENTER  3

#define G3H_VPOS_BOTTOM  0
#define G3H_VPOS_MIDDLE  1
#define G3H_VPOS_TOP     2

#define G3H_SIZE_SMALL   0
#define G3H_SIZE_MEDIUM  1
#define G3H_SIZE_LARGE   2
#define G3H_SIZE_XLARGE  3
#define G3H_SIZE_COUNT   4

/* the antennas, in the order of the rows */
enum { G3H_A2, G3H_A3, G3H_R0, G3H_R1, G3H_ANTS };

typedef struct {
    int      side, vpos, size;  /* G3H_SIDE_*, G3H_VPOS_*, G3H_SIZE_* */
    int      is_4_3;            /* 1: black bars beside the picture (x 240..1680): a panel in one of them;
                                   0: the picture fills the screen: a strip over it */
    uint32_t shown;             /* the antennas with a row, 1 << G3H_* */
    uint32_t used;              /* those of them in use */
    uint32_t headband;          /* 1 << G3H_A2, G3H_A3: that receiver is on its antenna in the headband (H2, H3) */
    int      bars[G3H_ANTS];    /* 0..4 each */
    int      quality;           /* 1 red, 2 amber, 3 good: the picture's, its colour */
    int      cvbs_ok;           /* 0: NO SIG, in red and without the rows */
    char     channel[3];        /* "R6" */
    char     tag[8];            /* optional mode tag, e.g. "720P", "540P", "OFDM" */
    int32_t  sig_db;
    int      batt_pct;          /* 0..100 goggles battery, or -1 if unavailable */
    int      batt_charging;     /* 1 while charging */
} g3h_params_t;

#define G3H_MAIN_CAP   (232 * 416)  /* the largest sprite (4:3 XLARGE with 4 antennas + battery) */

typedef struct {
    uint32_t main_px[G3H_MAIN_CAP];
    uint32_t fg_tmp[G3H_MAIN_CAP];
    uint8_t  sh_a[G3H_MAIN_CAP];
    uint8_t  sh_b[G3H_MAIN_CAP];
    int      main_w, main_h, main_x, main_y, main_valid;
    g3h_params_t last_main;
} g3h_cache_t;

/* ---- Math & Premultiplied ARGB Primitives (Zero libm Dependency) ---- */

static inline float g3h_fabsf(float x) { return x < 0.0f ? -x : x; }
static inline float g3h_minf(float a, float b) { return a < b ? a : b; }
static inline float g3h_maxf(float a, float b) { return a > b ? a : b; }
static inline float g3h_clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float g3h_sqrtf(float x)
{
    if (x <= 0.0f) return 0.0f;
    union { float f; uint32_t u; } v;
    v.f = x;
    v.u = 0x1fbd1df5u + (v.u >> 1);
    float y = v.f;
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
}

static inline float g3h_cov(float d, float aa)
{
    float t = g3h_clampf(0.5f - d / aa, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline void g3h_blend_px(uint32_t *dst, uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    if (a == 0u) return;
    uint32_t sr = ((uint32_t)r * a + 127u) / 255u;
    uint32_t sg = ((uint32_t)g * a + 127u) / 255u;
    uint32_t sb = ((uint32_t)b * a + 127u) / 255u;
    if (a == 255u) {
        *dst = (255u << 24) | (sr << 16) | (sg << 8) | sb;
        return;
    }
    uint32_t d = *dst;
    uint32_t da = d >> 24;
    if (da == 0u) {
        *dst = ((uint32_t)a << 24) | (sr << 16) | (sg << 8) | sb;
        return;
    }
    uint32_t ia = 255u - a;
    uint32_t oa = a + ((da * ia + 127u) / 255u);
    uint32_t or_ = sr + ((((d >> 16) & 0xffu) * ia + 127u) / 255u);
    uint32_t og  = sg + ((((d >>  8) & 0xffu) * ia + 127u) / 255u);
    uint32_t ob  = sb + ((( d        & 0xffu) * ia + 127u) / 255u);
    if (oa  > 255u) oa  = 255u;
    if (or_ > 255u) or_ = 255u;
    if (og  > 255u) og  = 255u;
    if (ob  > 255u) ob  = 255u;
    *dst = (oa << 24) | (or_ << 16) | (og << 8) | ob;
}

static inline void g3h_plot(uint32_t *buf, int w, int h, int x, int y,
                            uint32_t rgb, float alpha)
{
    if (x < 0 || x >= w || y < 0 || y >= h || alpha <= 0.002f) return;
    int ai = (int)(alpha * 255.0f + 0.5f);
    if (ai <= 0) return;
    if (ai > 255) ai = 255;
    g3h_blend_px(&buf[y * w + x],
                 (uint8_t)((rgb >> 16) & 0xffu),
                 (uint8_t)((rgb >>  8) & 0xffu),
                 (uint8_t)( rgb        & 0xffu),
                 (uint8_t)ai);
}

/* ---- 2D SDF Geometry Helpers ---- */

static inline float g3h_sd_seg(float px, float py, float ax, float ay, float bx, float by)
{
    float pax = px - ax, pay = py - ay;
    float bax = bx - ax, bay = by - ay;
    float denom = bax * bax + bay * bay;
    float h = (denom > 1e-6f) ? g3h_clampf((pax * bax + pay * bay) / denom, 0.0f, 1.0f) : 0.0f;
    float dx = pax - bax * h;
    float dy = pay - bay * h;
    return g3h_sqrtf(dx * dx + dy * dy);
}

static inline float g3h_sd_rrect(float px, float py, float cx, float cy,
                                 float hw, float hh, float rad)
{
    float qx = g3h_fabsf(px - cx) - (hw - rad);
    float qy = g3h_fabsf(py - cy) - (hh - rad);
    float ox = g3h_maxf(qx, 0.0f);
    float oy = g3h_maxf(qy, 0.0f);
    return g3h_sqrtf(ox * ox + oy * oy) + g3h_minf(g3h_maxf(qx, qy), 0.0f) - rad;
}

static void g3h_draw_capsule(uint32_t *buf, int w, int h,
                             float ax, float ay, float bx, float by,
                             float radius, uint32_t rgb, float alpha)
{
    float pad = radius + 1.5f;
    int x0 = (int)(g3h_minf(ax, bx) - pad);
    int x1 = (int)(g3h_maxf(ax, bx) + pad) + 1;
    int y0 = (int)(g3h_minf(ay, by) - pad);
    int y1 = (int)(g3h_maxf(ay, by) + pad) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float py = (float)y + 0.5f;
        for (int x = x0; x < x1; x++) {
            float d = g3h_sd_seg((float)x + 0.5f, py, ax, ay, bx, by) - radius;
            float c = g3h_cov(d, 1.05f);
            if (c > 0.002f) g3h_plot(buf, w, h, x, y, rgb, alpha * c);
        }
    }
}

static void g3h_draw_circle(uint32_t *buf, int w, int h,
                            float cx, float cy, float radius,
                            uint32_t rgb, float alpha)
{
    float pad = radius + 1.5f;
    int x0 = (int)(cx - pad), x1 = (int)(cx + pad) + 1;
    int y0 = (int)(cy - pad), y1 = (int)(cy + pad) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float dy = ((float)y + 0.5f) - cy;
        for (int x = x0; x < x1; x++) {
            float dx = ((float)x + 0.5f) - cx;
            float d = g3h_sqrtf(dx * dx + dy * dy) - radius;
            float c = g3h_cov(d, 1.05f);
            if (c > 0.002f) g3h_plot(buf, w, h, x, y, rgb, alpha * c);
        }
    }
}

static void g3h_draw_rot_rrect(uint32_t *buf, int w, int h,
                               float cx, float cy, float hw, float hh, float rad,
                               float ca, float sa, uint32_t rgb, float alpha)
{
    float ext = g3h_sqrtf(hw * hw + hh * hh) + 2.0f;
    int x0 = (int)(cx - ext), x1 = (int)(cx + ext) + 1;
    int y0 = (int)(cy - ext), y1 = (int)(cy + ext) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float dy = ((float)y + 0.5f) - cy;
        for (int x = x0; x < x1; x++) {
            float dx = ((float)x + 0.5f) - cx;
            float lx =  dx * ca + dy * sa;
            float ly = -dx * sa + dy * ca;
            float d = g3h_sd_rrect(lx, ly, 0.0f, 0.0f, hw, hh, rad);
            float c = g3h_cov(d, 1.05f);
            if (c > 0.002f) g3h_plot(buf, w, h, x, y, rgb, alpha * c);
        }
    }
}

static float g3h_sd_poly(float px, float py, const float (*pts)[2], int n)
{
    float min_d2 = 1e9f;
    float s = 1.0f;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        float ex = pts[j][0] - pts[i][0];
        float ey = pts[j][1] - pts[i][1];
        float wx = px - pts[i][0];
        float wy = py - pts[i][1];
        float denom = ex * ex + ey * ey;
        float t = (denom > 1e-6f) ? g3h_clampf((wx * ex + wy * ey) / denom, 0.0f, 1.0f) : 0.0f;
        float bx = wx - ex * t;
        float by = wy - ey * t;
        float d2 = bx * bx + by * by;
        if (d2 < min_d2) min_d2 = d2;

        int c0 = (py >= pts[i][1]);
        int c1 = (py <  pts[j][1]);
        int c2 = (ex * wy > ey * wx);
        if ((c0 && c1 && c2) || (!c0 && !c1 && !c2)) s = -s;
    }
    return s * g3h_sqrtf(min_d2);
}

static void g3h_draw_poly(uint32_t *buf, int w, int h,
                          const float (*pts)[2], int n,
                          uint32_t fill_rgb, float fill_a,
                          uint32_t stroke_rgb, float stroke_a, float stroke_half_w)
{
    float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
    for (int i = 0; i < n; i++) {
        if (pts[i][0] < minx) minx = pts[i][0];
        if (pts[i][0] > maxx) maxx = pts[i][0];
        if (pts[i][1] < miny) miny = pts[i][1];
        if (pts[i][1] > maxy) maxy = pts[i][1];
    }
    float pad = stroke_half_w + 2.0f;
    int x0 = (int)(minx - pad), x1 = (int)(maxx + pad) + 1;
    int y0 = (int)(miny - pad), y1 = (int)(maxy + pad) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float py = (float)y + 0.5f;
        for (int x = x0; x < x1; x++) {
            float d = g3h_sd_poly((float)x + 0.5f, py, pts, n);
            if (fill_a > 0.002f) {
                float fc = g3h_cov(d, 1.05f);
                if (fc > 0.002f) g3h_plot(buf, w, h, x, y, fill_rgb, fill_a * fc);
            }
            if (stroke_a > 0.002f && stroke_half_w > 0.05f) {
                float sc = g3h_cov(g3h_fabsf(d) - stroke_half_w, 1.05f);
                if (sc > 0.002f) g3h_plot(buf, w, h, x, y, stroke_rgb, stroke_a * sc);
            }
        }
    }
}

/* DJI's lettering as strokes: x << 4 | y on a grid 8 wide and 12 high, 0xfe a break, 0xff the end */
static const uint8_t *g3h_glyph_strokes(char ch, float *out_adv)
{
    #define P(x, y) ((uint8_t)(((x) << 4) | (y)))
    #define BRK     0xfeu
    #define END     0xffu
    static const uint8_t G_0[] = { P(2,0),P(6,0),P(8,2),P(8,10),P(6,12),P(2,12),P(0,10),P(0,2),P(2,0), END };
    static const uint8_t G_1[] = { P(1,2),P(4,0),P(4,12), BRK, P(1,12),P(7,12), END };
    static const uint8_t G_2[] = { P(0,3),P(2,0),P(6,0),P(8,2),P(8,4),P(6,6),P(0,12),P(8,12), END };
    static const uint8_t G_3[] = { P(0,2),P(2,0),P(6,0),P(8,2),P(8,4),P(6,6),P(3,6), BRK, P(6,6),P(8,8),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_4[] = { P(6,12),P(6,0),P(0,8),P(8,8), END };
    static const uint8_t G_5[] = { P(8,0),P(1,0),P(0,5),P(6,5),P(8,7),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_6[] = { P(7,1),P(5,0),P(2,0),P(0,2),P(0,10),P(2,12),P(6,12),P(8,10),P(8,7),P(6,5),P(2,5),P(0,7), END };
    static const uint8_t G_7[] = { P(0,0),P(8,0),P(3,12), END };
    static const uint8_t G_8[] = { P(2,6),P(0,4),P(0,2),P(2,0),P(6,0),P(8,2),P(8,4),P(6,6),P(2,6),P(0,8),P(0,10),P(2,12),P(6,12),P(8,10),P(8,8),P(6,6), END };
    static const uint8_t G_9[] = { P(1,11),P(3,12),P(6,12),P(8,10),P(8,2),P(6,0),P(2,0),P(0,2),P(0,5),P(2,7),P(6,7),P(8,5), END };

    static const uint8_t G_A[] = { P(0,12),P(4,0),P(8,12), BRK, P(1,8),P(7,8), END };
    static const uint8_t G_B[] = { P(0,12),P(0,0),P(6,0),P(8,2),P(8,4),P(6,6),P(0,6), BRK, P(6,6),P(8,8),P(8,10),P(6,12),P(0,12), END };
    static const uint8_t G_C[] = { P(8,2),P(6,0),P(2,0),P(0,2),P(0,10),P(2,12),P(6,12),P(8,10), END };
    static const uint8_t G_D[] = { P(0,12),P(0,0),P(5,0),P(8,3),P(8,9),P(5,12),P(0,12), END };
    static const uint8_t G_E[] = { P(8,0),P(0,0),P(0,12),P(8,12), BRK, P(0,6),P(6,6), END };
    static const uint8_t G_F[] = { P(8,0),P(0,0),P(0,12), BRK, P(0,6),P(6,6), END };
    static const uint8_t G_G[] = { P(8,2),P(6,0),P(2,0),P(0,2),P(0,10),P(2,12),P(6,12),P(8,10),P(8,6),P(5,6), END };
    static const uint8_t G_H[] = { P(0,0),P(0,12), BRK, P(8,0),P(8,12), BRK, P(0,6),P(8,6), END };
    static const uint8_t G_I[] = { P(2,0),P(6,0), BRK, P(4,0),P(4,12), BRK, P(2,12),P(6,12), END };
    static const uint8_t G_J[] = { P(8,0),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_K[] = { P(0,0),P(0,12), BRK, P(8,0),P(0,7), BRK, P(3,5),P(8,12), END };
    static const uint8_t G_L[] = { P(0,0),P(0,12),P(7,12), END };
    static const uint8_t G_M[] = { P(0,12),P(0,0),P(4,7),P(8,0),P(8,12), END };
    static const uint8_t G_N[] = { P(0,12),P(0,0),P(8,12),P(8,0), END };
    static const uint8_t G_O[] = { P(2,0),P(6,0),P(8,2),P(8,10),P(6,12),P(2,12),P(0,10),P(0,2),P(2,0), END };
    static const uint8_t G_P[] = { P(0,12),P(0,0),P(6,0),P(8,2),P(8,5),P(6,7),P(0,7), END };
    static const uint8_t G_Q[] = { P(2,0),P(6,0),P(8,2),P(8,10),P(6,12),P(2,12),P(0,10),P(0,2),P(2,0), BRK, P(5,9),P(8,12), END };
    static const uint8_t G_R[] = { P(0,12),P(0,0),P(6,0),P(8,2),P(8,5),P(6,7),P(0,7), BRK, P(5,7),P(8,12), END };
    static const uint8_t G_S[] = { P(8,2),P(6,0),P(2,0),P(0,2),P(0,4),P(2,6),P(6,6),P(8,8),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_T[] = { P(0,0),P(8,0), BRK, P(4,0),P(4,12), END };
    static const uint8_t G_U[] = { P(0,0),P(0,10),P(2,12),P(6,12),P(8,10),P(8,0), END };
    static const uint8_t G_V[] = { P(0,0),P(4,12),P(8,0), END };
    static const uint8_t G_W[] = { P(0,0),P(2,12),P(4,5),P(6,12),P(8,0), END };
    static const uint8_t G_X[] = { P(0,0),P(8,12), BRK, P(8,0),P(0,12), END };
    static const uint8_t G_Y[] = { P(0,0),P(4,6),P(8,0), BRK, P(4,6),P(4,12), END };
    static const uint8_t G_Z[] = { P(0,0),P(8,0),P(0,12),P(8,12), END };
    static const uint8_t G_d[] = { P(7,0),P(7,12), BRK, P(7,6),P(5,4),P(2,4),P(0,6),P(0,10),P(2,12),P(5,12),P(7,10), END };
    static const uint8_t G_m[] = { P(0,12),P(0,4), BRK, P(0,6),P(2,4),P(4,6),P(4,12), BRK, P(4,6),P(6,4),P(8,6),P(8,12), END };
    static const uint8_t G_DOT[] = { P(1,12),P(1,12), END };
    static const uint8_t G_MID[] = { P(2,6),P(2,6), END };        /* "\xc2\xb7", the middle dot */
    static const uint8_t G_SL[] = { P(7,0),P(1,12), END };
    static const uint8_t G_MIN[] = { P(1,6),P(7,6), END };
    static const uint8_t G_PLS[] = { P(1,6),P(7,6), BRK, P(4,3),P(4,9), END };
    static const uint8_t G_COL[] = { P(3,3),P(3,4), BRK, P(3,9),P(3,10), END };
    static const uint8_t G_PCT[] = {
        P(0,1),P(2,1),P(2,4),P(0,4),P(0,1), BRK,
        P(7,0),P(1,12), BRK,
        P(6,8),P(8,8),P(8,11),P(6,11),P(6,8), END
    };
    #undef P
    #undef BRK
    #undef END

    *out_adv = 10.6f;
    switch (ch) {
    case '0': return G_0;
    case '1': *out_adv = 8.6f; return G_1;
    case '2': return G_2;
    case '3': return G_3;
    case '4': return G_4;
    case '5': return G_5;
    case '6': return G_6;
    case '7': return G_7;
    case '8': return G_8;
    case '9': return G_9;
    case 'A': return G_A;
    case 'B': return G_B;
    case 'C': return G_C;
    case 'D': return G_D;
    case 'E': return G_E;
    case 'F': return G_F;
    case 'G': return G_G;
    case 'H': return G_H;
    case 'I': *out_adv = 7.4f; return G_I;
    case 'J': *out_adv = 9.4f; return G_J;
    case 'K': return G_K;
    case 'L': *out_adv = 9.4f; return G_L;
    case 'M': *out_adv = 11.4f; return G_M;
    case 'N': return G_N;
    case 'O': return G_O;
    case 'P': return G_P;
    case 'Q': return G_Q;
    case 'R': return G_R;
    case 'S': return G_S;
    case 'T': return G_T;
    case 'U': return G_U;
    case 'V': return G_V;
    case 'W': *out_adv = 11.4f; return G_W;
    case 'X': return G_X;
    case 'Y': return G_Y;
    case 'Z': return G_Z;
    case 'd': *out_adv = 9.8f; return G_d;
    case 'm': *out_adv = 11.2f; return G_m;
    case '-': *out_adv = 8.4f; return G_MIN;
    case '+': *out_adv = 9.2f; return G_PLS;
    case ':': *out_adv = 6.0f; return G_COL;
    case '%': *out_adv = 11.6f; return G_PCT;
    case '.': *out_adv = 5.0f; return G_DOT;
    case '/': *out_adv = 8.6f; return G_SL;
    case '\xc2': *out_adv = 0.0f; return NULL;            /* the first byte of the middle dot in UTF-8 */
    case '\xb7': *out_adv = 6.0f; return G_MID;
    case ' ': *out_adv = 5.4f; return NULL;
    default:  *out_adv = 6.0f; return NULL;
    }
}

static float g3h_measure_text(const char *s, float height_px)
{
    float w = 0.0f;
    for (; *s; s++) {
        float adv;
        (void)g3h_glyph_strokes(*s, &adv);
        w += adv * height_px / 12.0f;
    }
    return w;
}

/* DJI's lettering: bold, slanted, round ends */
static float g3h_draw_text(uint32_t *buf, int w, int h, float x, float y, const char *s,
                           float height_px, float stroke_r, uint32_t rgb, float alpha)
{
    const float scale = height_px / 12.0f;
    float cx = x;
    for (; *s; s++) {
        float adv;
        const uint8_t *g = g3h_glyph_strokes(*s, &adv);
        int have_prev = 0;
        float px0 = 0.0f, py0 = 0.0f;
        for (int i = 0; g && g[i] != 0xffu; i++) {
            if (g[i] == 0xfeu) { have_prev = 0; continue; }
            const float gy = (float)(g[i] & 0x0fu);
            const float sx = cx + ((float)(g[i] >> 4) + (12.0f - gy) * 0.165f) * scale;
            const float sy = y + gy * scale;
            if (have_prev) g3h_draw_capsule(buf, w, h, px0, py0, sx, sy, stroke_r, rgb, alpha);
            px0 = sx;
            py0 = sy;
            have_prev = 1;
        }
        cx += adv * scale;
    }
    return cx - x;
}

static void g3h_draw_signal_bars(uint32_t *buf, int w, int h, float x, float y_bot, float bar_w, float gap,
                                 float max_h, int filled, uint32_t active_rgb, float alpha_scale)
{
    static const float frac[4] = { 0.30f, 0.52f, 0.76f, 1.00f };
    for (int i = 0; i < 4; i++) {
        const float bh = max_h * frac[i], bx = x + (float)i * (bar_w + gap), slant = bh * 0.15f;
        const float pts[4][2] = {
            { bx + slant, y_bot - bh }, { bx + slant + bar_w, y_bot - bh }, { bx + bar_w, y_bot }, { bx, y_bot }
        };
        const int on = i < filled;
        g3h_draw_poly(buf, w, h, pts, 4, on ? active_rgb : 0xd0dce6u, on ? alpha_scale : 0.42f * alpha_scale, 0u, 0.0f, 0.0f);
    }
}

/* A row's name: what its receiver is connected to */
static inline const char *g3h_ant_name(const g3h_params_t *p, int ant)
{
    static const char *const NAMES[G3H_ANTS] = { "A2", "A3", "R0", "R1" }, *const HEADBAND[2] = { "H2", "H3" };
    return ant <= G3H_A3 && (p->headband >> ant & 1u) ? HEADBAND[ant] : NAMES[ant];
}

/* ---- Design #4 Exact Chamfered DJI Goggles 3 + V-Stance Paddles + Center X ---- */
static void g3h_draw_design4_goggles(uint32_t *buf, int w, int h,
                                     float ox, float oy, float sz_w,
                                     uint32_t act_mask, uint32_t headband,
                                     uint32_t accent_rgb, uint32_t rim_rgb)
{
    const float s = sz_w / 48.0f;
    const int h2 = (act_mask & headband & 1u) != 0u, h3 = (act_mask & headband & 2u) != 0u;
    const int a2 = (act_mask & 1u) != 0u && !h2;
    const int a3 = (act_mask & 2u) != 0u && !h3;
    const int r0 = (act_mask & 4u) != 0u; /* "/" */
    const int r1 = (act_mask & 8u) != 0u; /* "\" */

    if (a2) {
        g3h_draw_capsule(buf, w, h, ox +  6.2f * s, oy + 4.2f * s, ox +  8.8f * s, oy + 2.2f * s, 0.72f * s, accent_rgb, 0.92f);
        g3h_draw_capsule(buf, w, h, ox +  8.8f * s, oy + 2.2f * s, ox + 12.2f * s, oy + 2.5f * s, 0.72f * s, accent_rgb, 0.92f);
    }
    if (a3) {
        g3h_draw_capsule(buf, w, h, ox + 41.8f * s, oy + 4.2f * s, ox + 39.2f * s, oy + 2.2f * s, 0.72f * s, accent_rgb, 0.92f);
        g3h_draw_capsule(buf, w, h, ox + 39.2f * s, oy + 2.2f * s, ox + 35.8f * s, oy + 2.5f * s, 0.72f * s, accent_rgb, 0.92f);
    }

    /* no headband in the way: a dashed line between the antennas when more than one is combined */
    if (!TG_CAPS_HEADBAND && (act_mask & (act_mask - 1u))) {
        g3h_draw_capsule(buf, w, h, ox + 16.2f * s, oy + 8.0f * s, ox + 19.2f * s, oy + 7.0f * s, 0.65f * s, accent_rgb, 0.78f);
        g3h_draw_capsule(buf, w, h, ox + 22.0f * s, oy + 6.5f * s, ox + 26.0f * s, oy + 6.5f * s, 0.65f * s, accent_rgb, 0.85f);
        g3h_draw_capsule(buf, w, h, ox + 28.8f * s, oy + 7.0f * s, ox + 31.8f * s, oy + 8.0f * s, 0.65f * s, accent_rgb, 0.78f);
    }

    const float c13 = 0.97437f, s13 = 0.22495f;
    g3h_draw_rot_rrect(buf, w, h, ox + 11.45f * s, oy + 10.05f * s,
                       1.95f * s, 5.7f * s, 1.5f * s, c13, -s13,
                       a2 ? accent_rgb : 0xffffffu, a2 ? 1.0f : 0.36f);
    g3h_draw_circle(buf, w, h, ox + 12.65f * s, oy + 15.05f * s, 1.45f * s,
                    a2 ? 0xffffffu : rim_rgb, a2 ? 0.88f : 0.62f);

    g3h_draw_rot_rrect(buf, w, h, ox + 36.55f * s, oy + 10.05f * s,
                       1.95f * s, 5.7f * s, 1.5f * s, c13, s13,
                       a3 ? accent_rgb : 0xffffffu, a3 ? 1.0f : 0.36f);
    g3h_draw_circle(buf, w, h, ox + 35.35f * s, oy + 15.05f * s, 1.45f * s,
                    a3 ? 0xffffffu : rim_rgb, a3 ? 0.88f : 0.62f);

    /* the headband over the goggles, each half the antenna in it */
    for (int side = 0; TG_CAPS_HEADBAND && side < 2; side++) {
        static const float BAND[3][2] = { {8.6f, 4.6f}, {6.4f, 8.6f}, {1.9f, 10.4f} };     /* out from the middle, up from the frame */
        const int on = side ? h3 : h2;
        for (int i = 0; i < 2; i++) {
            const float m = side ? s : -s;
            g3h_draw_capsule(buf, w, h, ox + 24.0f * s + m * BAND[i][0], oy + 17.0f * s - s * BAND[i][1],
                             ox + 24.0f * s + m * BAND[i + 1][0], oy + 17.0f * s - s * BAND[i + 1][1], 1.35f * s,
                             on ? accent_rgb : 0x9aa0a6u, on ? 1.0f : 0.62f);
        }
    }

    static const float OUTER_RAW[12][2] = {
        {14.2f,17.0f}, {33.8f,17.0f}, {41.6f,22.8f}, {43.4f,29.6f},
        {37.8f,38.6f}, {31.4f,39.0f}, {28.4f,37.8f}, {19.6f,37.8f},
        {16.6f,39.0f}, {10.2f,38.6f}, { 4.6f,29.6f}, { 6.4f,22.8f}
    };
    float outer_p[12][2];
    for (int i = 0; i < 12; i++) {
        outer_p[i][0] = ox + OUTER_RAW[i][0] * s;
        outer_p[i][1] = oy + OUTER_RAW[i][1] * s;
    }
    g3h_draw_poly(buf, w, h, outer_p, 12, 0x080d14u, 0.74f, rim_rgb, 1.0f, 1.25f * s);

    static const float INNER_RAW[12][2] = {
        {15.6f,21.0f}, {32.4f,21.0f}, {37.8f,25.0f}, {38.8f,29.4f},
        {35.4f,34.8f}, {29.6f,34.4f}, {26.2f,28.6f}, {21.8f,28.6f},
        {18.4f,34.4f}, {12.6f,34.8f}, { 9.2f,29.4f}, {10.2f,25.0f}
    };
    float inner_p[12][2];
    for (int i = 0; i < 12; i++) {
        inner_p[i][0] = ox + INNER_RAW[i][0] * s;
        inner_p[i][1] = oy + INNER_RAW[i][1] * s;
    }
    g3h_draw_poly(buf, w, h, inner_p, 12, 0xffffffu, 0.13f, 0xffffffu, 0.50f, 0.52f * s);

#if TG_TUNE_LAYOUT == 2
    /* the N3's inner antennas are two patches side by side, R0 left of R1 */
    for (int side = 0; side < 2; side++) {
        const int on = side ? r1 : r0;
        g3h_draw_rot_rrect(buf, w, h, ox + (side ? 30.3f : 17.7f) * s, oy + 25.6f * s, 3.0f * s, 3.0f * s, 0.9f * s,
                           1.0f, 0.0f, on ? accent_rgb : 0xffffffu, on ? 1.0f : 0.24f);
    }
#else
    const float c48 = 0.66913f, s48 = 0.74314f;
    const float xcx = ox + 24.0f * s, xcy = oy + 26.7f * s;
    const float xhw = 1.35f * s, xhh = 6.3f * s, xrd = 1.05f * s;
    if (r0 && !r1) {
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48, -s48, 0xffffffu, 0.24f);
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw * 1.45f, xhh * 1.04f, xrd * 1.3f, c48,  s48, accent_rgb, 0.24f);
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48,  s48, accent_rgb, 1.0f);
    } else if (r1 && !r0) {
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48,  s48, 0xffffffu, 0.24f);
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw * 1.45f, xhh * 1.04f, xrd * 1.3f, c48, -s48, accent_rgb, 0.24f);
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48, -s48, accent_rgb, 1.0f);
    } else {
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48,  s48, r0 ? accent_rgb : 0xffffffu, r0 ? 1.0f : 0.24f);
        g3h_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48, -s48, r1 ? accent_rgb : 0xffffffu, r1 ? 1.0f : 0.24f);
    }
#endif
}

/* Bake smooth soft dark drop shadow behind fg -> out (premul ARGB) */
static void g3h_bake_shadow(const uint32_t *fg, uint32_t *out, uint8_t *a_tmp, uint8_t *b_tmp,
                            int w, int h)
{
    memset(a_tmp, 0, (size_t)w * (size_t)h);
    for (int y = 0; y < h; y++) {
        int sy = y - 2;
        if (sy < 0) continue;
        const uint32_t *srow = fg + sy * w;
        uint8_t *drow = a_tmp + y * w;
        for (int x = 1; x < w; x++) drow[x] = (uint8_t)(srow[x - 1] >> 24);
    }
    for (int y = 0; y < h; y++) {
        const uint8_t *sr = a_tmp + y * w;
        uint8_t *dr = b_tmp + y * w;
        for (int x = 0; x < w; x++) {
            uint32_t sum = 0u;
            int x0 = x - 2; if (x0 < 0) x0 = 0;
            int x1 = x + 2; if (x1 >= w) x1 = w - 1;
            for (int k = x0; k <= x1; k++) sum += sr[k];
            dr[x] = (uint8_t)(sum / 5u);
        }
    }
    for (int y = 0; y < h; y++) {
        int y0 = y - 2; if (y0 < 0) y0 = 0;
        int y1 = y + 2; if (y1 >= h) y1 = h - 1;
        for (int x = 0; x < w; x++) {
            uint32_t sum = 0u;
            for (int k = y0; k <= y1; k++) sum += b_tmp[k * w + x];
            uint32_t sha = (sum * 215u) / (5u * 255u);
            if (sha > 220u) sha = 220u;
            uint32_t fp = fg[y * w + x];
            uint32_t fa = fp >> 24;
            if (fa == 0u) {
                out[y * w + x] = (sha << 24);
            } else if (fa == 255u) {
                out[y * w + x] = fp;
            } else {
                uint32_t oa = fa + ((sha * (255u - fa) + 127u) / 255u);
                if (oa > 255u) oa = 255u;
                out[y * w + x] = (oa << 24) | (fp & 0x00ffffffu);
            }
        }
    }
}

static void g3h_fmt_db(int32_t db, char out[16])
{
    char *p = out;
    if (db <= -1000) {                  /* HUD_DB_NONE: no level measured */
        *p++ = '-'; *p++ = '-'; *p++ = ' '; *p++ = 'd'; *p++ = 'B'; *p = '\0';
        return;
    }
    if (db < 0) { *p++ = '-'; db = -db; }
    if (db >= 100) *p++ = (char)('0' + ((db / 100) % 10));
    if (db >= 10)  *p++ = (char)('0' + ((db / 10) % 10));
    *p++ = (char)('0' + (db % 10));
    *p++ = ' '; *p++ = 'd'; *p++ = 'B'; *p = '\0';
}

static uint32_t g3h_accent_rgb(int quality, int cvbs_ok, int combined)
{
    if (!cvbs_ok || quality <= 1) return 0xff5252u;
    if (quality == 2)             return 0xffbe3bu;
    return combined ? 0x34f5a4u : 0x38e0ffu;
}

static void g3h_fmt_batt(int pct, char out[8])
{
    if (pct < 0) { out[0] = '-'; out[1] = '-'; out[2] = '%'; out[3] = '\0'; return; }
    if (pct > 100) pct = 100;
    char *p = out;
    if (pct >= 100) *p++ = '1', pct -= 100, *p++ = (char)('0' + pct / 10);
    else if (pct >= 10) *p++ = (char)('0' + pct / 10);
    *p++ = (char)('0' + pct % 10);
    *p++ = '%';
    *p = '\0';
}

/* Goggles battery icon + percentage (and lightning bolt while charging), centred around `cx` at `y` */
static void g3h_draw_battery(uint32_t *buf, int w, int h, float cx, float y, float k, int pct, int charging)
{
    char s[8];
    g3h_fmt_batt(pct, s);
    const uint32_t col = charging ? 0x34f5a4u : pct >= 0 && pct <= 15 ? 0xff5252u : pct >= 0 && pct <= 25 ? 0xffbe3bu : 0xffffffu;
    const float th = 20.0f * k, bw = 28.0f * k, bh = 16.0f * k, nub = 3.5f * k, gap = 8.0f * k;
    const float tw = g3h_measure_text(s, th);
    const float total = bw + nub + gap + tw;
    const float x0 = cx - total * 0.5f, cy = y + th * 0.5f;
    /* outer shell + inner cutout + terminal nub */
    const float border = 1.6f * k;
    g3h_draw_rot_rrect(buf, w, h, x0 + bw * 0.5f, cy, bw * 0.5f, bh * 0.5f, 2.8f * k, 1.0f, 0.0f, col, 0.95f);
    g3h_draw_rot_rrect(buf, w, h, x0 + bw * 0.5f, cy, bw * 0.5f - border, bh * 0.5f - border, 1.5f * k, 1.0f, 0.0f, 0x050a10u, 0.94f);
    g3h_draw_rot_rrect(buf, w, h, x0 + bw + nub * 0.55f, cy, nub * 0.45f, bh * 0.24f, 1.0f * k, 1.0f, 0.0f, col, 0.95f);
    /* fill level */
    if (pct > 0) {
        const float frac = pct > 100 ? 1.0f : (float)pct / 100.0f;
        const float pad = 2.9f * k, fw = (bw - 2.0f * pad) * frac, fh = bh - 2.0f * pad;
        if (fw > 1.0f)
            g3h_draw_rot_rrect(buf, w, h, x0 + pad + fw * 0.5f, cy, fw * 0.5f, fh * 0.5f, 1.2f * k, 1.0f, 0.0f, col, 0.95f);
    }
    /* lightning bolt over the shell when charging */
    if (charging) {
        const float bx = x0 + bw * 0.5f;
        g3h_draw_capsule(buf, w, h, bx + 1.8f * k, cy - 5.2f * k, bx - 2.4f * k, cy + 0.3f * k, 1.35f * k, 0x050a10u, 0.98f);
        g3h_draw_capsule(buf, w, h, bx - 2.4f * k, cy + 0.3f * k, bx + 2.4f * k, cy + 0.3f * k, 1.35f * k, 0x050a10u, 0.98f);
        g3h_draw_capsule(buf, w, h, bx + 2.4f * k, cy + 0.3f * k, bx - 1.8f * k, cy + 5.4f * k, 1.35f * k, 0x050a10u, 0.98f);
    }
    g3h_draw_text(buf, w, h, x0 + bw + nub + gap, y, s, th, 1.80f * k, col, 1.0f);
}

/* One antenna's row: its name at (x, y) and its bars beside it */
static void g3h_draw_ant(uint32_t *buf, int w, int h, const g3h_params_t *p, int ant, float x, float y, float k, uint32_t acc)
{
    const int on = (p->used >> ant & 1u) != 0u;
    g3h_draw_text(buf, w, h, x, y, g3h_ant_name(p, ant), 14.5f * k, 1.30f * k, on ? acc : 0xffffffu, on ? 1.0f : 0.34f);
    g3h_draw_signal_bars(buf, w, h, x + 42.0f * k, y + 15.0f * k, 9.0f * k, 5.2f * k, 18.0f * k,
                         p->cvbs_ok ? p->bars[ant] : 0, acc, on ? 1.0f : 0.34f);
}

/* The sprite for these parameters, drawn only when they differ from the last ones */
static void g3h_update_cache(g3h_cache_t *c, const g3h_params_t *p)
{
    if (p->side == G3H_SIDE_OFF) { c->main_valid = 0; return; }
    if (c->main_valid && memcmp(&c->last_main, p, sizeof *p) == 0) return;

    int rows[G3H_ANTS], n = 0, used = 0;
#if TG_TUNE_LAYOUT == 2
    static const int ORDER[G3H_ANTS] = { G3H_A2, G3H_R0, G3H_R1, G3H_A3 };     /* as on the N3, left to right */
#else
    static const int ORDER[G3H_ANTS] = { G3H_A2, G3H_A3, G3H_R0, G3H_R1 };
#endif
    for (int i = 0; i < G3H_ANTS; i++) {
        const int a = ORDER[i];
        if (p->cvbs_ok && (p->shown >> a & 1u)) rows[n++] = a;      /* no picture: the bars would be empty */
        used += (int)(p->used >> a & 1u);
    }
    const uint32_t acc = g3h_accent_rgb(p->quality, p->cvbs_ok, used > 1), hi = 0xffffffu, lo = 0xe2f0fau;
    const char *mtag = p->tag[0] ? p->tag : (used > 1 ? "MRC" : "AUTO");
    char db_s[16] = "NO SIG";
    if (p->cvbs_ok) g3h_fmt_db(p->sig_db, db_s);
    const int size = p->size >= 0 && p->size < G3H_SIZE_COUNT ? p->size : G3H_SIZE_MEDIUM;
    uint32_t *const fg = c->fg_tmp;
    int W, H;

    if (p->side == G3H_SIDE_CENTER) {
        static const float SCALE[G3H_SIZE_COUNT] = { 0.84f, 1.00f, 1.12f, 1.24f };
        const float k = SCALE[size];
        const float ch_w = g3h_measure_text(p->channel, 22.0f * k);
        /* as wide for every level: another width is a new file and a new bitmap */
        const float db_now = g3h_measure_text(db_s, 13.5f * k), db_min = g3h_measure_text("-88 dB", 13.5f * k);
        const float db_w = db_now > db_min ? db_now : db_min;
        const float ant_span = n ? (86.0f * (float)n + 16.0f) * k : 0.0f;
        const float ch_x = 136.0f * k + ant_span;
        const float sep3 = ch_x + ch_w + 10.0f * k + db_w + 14.0f * k;
        W = (int)(sep3 + 128.0f * k + 0.5f);
        H = (int)(56.0f * k + 0.5f);
        memset(fg, 0, (size_t)W * (size_t)H * 4u);
        g3h_draw_rot_rrect(fg, W, H, (float)W * 0.5f, (float)H * 0.5f, (float)W * 0.5f - 4.0f * k,
                           (float)H * 0.5f - 4.0f * k, 12.0f * k, 1.0f, 0.0f, 0x050a10u, 0.54f);
        g3h_draw_design4_goggles(fg, W, H, 16.0f * k, 4.0f * k, 48.0f * k, p->used, p->headband, acc, hi);
        g3h_draw_text(fg, W, H, 72.0f * k, 21.0f * k, mtag, 13.0f * k, 1.25f * k, acc, 0.96f);
        g3h_draw_capsule(fg, W, H, 124.0f * k, 14.0f * k, 124.0f * k, 42.0f * k, 0.8f * k, hi, 0.22f);
        for (int i = 0; i < n; i++) {
            const int ant = rows[i];
            const int on = (p->used >> ant & 1u) != 0u;
            const float ax = 136.0f * k + 86.0f * (float)i * k;
            g3h_draw_text(fg, W, H, ax, 20.0f * k, g3h_ant_name(p, ant), 13.5f * k, 1.25f * k, on ? acc : hi, on ? 1.0f : 0.34f);
            g3h_draw_signal_bars(fg, W, H, ax + 34.0f * k, 34.0f * k, 7.5f * k, 4.0f * k, 15.0f * k,
                                 on && p->cvbs_ok ? p->bars[ant] : 0, acc, on ? 1.0f : 0.34f);
        }
        if (n) g3h_draw_capsule(fg, W, H, ch_x - 14.0f * k, 14.0f * k, ch_x - 14.0f * k, 42.0f * k, 0.8f * k, hi, 0.22f);
        g3h_draw_text(fg, W, H, ch_x, 16.0f * k, p->channel, 22.0f * k, 1.95f * k, hi, 1.0f);
        g3h_draw_text(fg, W, H, ch_x + ch_w + 10.0f * k, 21.0f * k, db_s, 13.5f * k, 1.20f * k, lo, 0.92f);
        g3h_draw_capsule(fg, W, H, sep3, 14.0f * k, sep3, 42.0f * k, 0.8f * k, hi, 0.22f);
        g3h_draw_battery(fg, W, H, sep3 + 64.0f * k, 18.0f * k, 0.95f * k, p->batt_pct, p->batt_charging);
        c->main_x = (1920 - W) / 2;
        c->main_y = p->vpos == G3H_VPOS_BOTTOM ? 1080 - H - 18 : 18;
    } else if (p->is_4_3) {
        static const float SCALE[G3H_SIZE_COUNT] = { 0.84f, 1.00f, 1.10f, 1.16f };
        /* In the right bar DJI has the recording's time (y 410 to 450) and its messages (y 678 to 842, "No video signal"
         * too): without a picture the panel is short, and no larger than fits beside that one. */
        const int right = p->side == G3H_SIDE_RIGHT;
        const float k = right && !n && SCALE[size] > 1.0f ? 1.0f : SCALE[size], foot = (n ? 144.0f + 30.0f * (float)n : 134.0f) * k;
        W = (int)(198.0f * k + 0.5f);
        H = (int)(foot + 92.0f * k + 0.5f);
        memset(fg, 0, (size_t)W * (size_t)H * 4u);
        const float icon_w = 100.0f * k, mid = (float)W * 0.5f;
        g3h_draw_design4_goggles(fg, W, H, mid - icon_w * 0.5f, 10.0f * k, icon_w, p->used, p->headband, acc, hi);
        g3h_draw_text(fg, W, H, mid - g3h_measure_text(mtag, 14.5f * k) * 0.5f, 110.0f * k, mtag, 14.5f * k, 1.30f * k, acc, 0.96f);
        for (int i = 0; i < n; i++) g3h_draw_ant(fg, W, H, p, rows[i], mid - 59.0f * k, (144.0f + 30.0f * (float)i) * k, k, acc);
        g3h_draw_text(fg, W, H, mid - g3h_measure_text(p->channel, 23.0f * k) * 0.5f, foot + 4.0f * k, p->channel, 23.0f * k, 1.95f * k, hi, 1.0f);
        g3h_draw_text(fg, W, H, mid - g3h_measure_text(db_s, 13.5f * k) * 0.5f, foot + 34.0f * k, db_s, 13.5f * k, 1.20f * k, lo, 0.90f);
        g3h_draw_battery(fg, W, H, mid, foot + 59.0f * k, k, p->batt_pct, p->batt_charging);
        c->main_x = p->side == G3H_SIDE_LEFT ? (240 - W) / 2 : 1680 + (240 - W) / 2;
        if (p->vpos == G3H_VPOS_TOP) c->main_y = right && H > 410 - 48 ? (H < 410 ? 410 - H : 0) : 48;
        else if (p->vpos == G3H_VPOS_MIDDLE) c->main_y = right ? 455 : (1080 - H) / 2;
        else c->main_y = right && !n ? 846 : 1080 - H - 36;
    } else {
        static const float SCALE[G3H_SIZE_COUNT] = { 0.82f, 1.00f, 1.18f, 1.32f };
        const float k = SCALE[size], col = 112.0f * k, x = 14.0f * k + col * (float)((n + 1) / 2);
        W = (int)(x + 312.0f * k + 0.5f);
        H = (int)(72.0f * k + 0.5f);
        memset(fg, 0, (size_t)W * (size_t)H * 4u);
        for (int i = 0; i < n; i++) g3h_draw_ant(fg, W, H, p, rows[i], 14.0f * k + col * (float)(i / 2), (14.0f + 28.0f * (float)(i % 2)) * k, k, acc);
        const float ch_w = g3h_draw_text(fg, W, H, x, 14.0f * k, p->channel, 23.0f * k, 2.0f * k, hi, 1.0f);
        const float px = x + ch_w + 7.0f * k, pw = g3h_measure_text(mtag, 11.5f * k) + 10.0f * k;
        const float pill[4][2] = { { px, 17.0f * k }, { px + pw, 17.0f * k }, { px + pw, 35.0f * k }, { px, 35.0f * k } };
        g3h_draw_poly(fg, W, H, pill, 4, 0x050a10u, 0.56f, acc, 0.55f, 0.65f * k);
        g3h_draw_text(fg, W, H, px + 4.5f * k, 20.5f * k, mtag, 11.5f * k, 1.05f * k, acc, 1.0f);
        g3h_draw_text(fg, W, H, x, 44.5f * k, db_s, 13.0f * k, 1.15f * k, lo, 0.90f);
        g3h_draw_design4_goggles(fg, W, H, x + 122.0f * k, 6.0f * k, 66.0f * k, p->used, p->headband, acc, hi);
        g3h_draw_battery(fg, W, H, x + 252.0f * k, 26.0f * k, k, p->batt_pct, p->batt_charging);
        c->main_x = p->side == G3H_SIDE_LEFT ? 52 : 1868 - W;
        c->main_y = p->vpos == G3H_VPOS_TOP ? 40 : p->vpos == G3H_VPOS_MIDDLE ? (1080 - H) / 2 : 1044 - H;
    }
    g3h_bake_shadow(fg, c->main_px, c->sh_a, c->sh_b, W, H);
    c->main_w = W;
    c->main_h = H;
    memcpy(&c->last_main, p, sizeof *p);   /* its padding too, for the memcmp */
    c->main_valid = 1;
}

#endif /* ODJI_G3_ANALOG_HUD_H */
