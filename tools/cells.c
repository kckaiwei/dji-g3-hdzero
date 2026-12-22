/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cells - the goggles' lossless recordings (.cells, view/cells_file.h) to video, on a computer.
 *
 *   cc -O3 -D_GNU_SOURCE -Iview -o cells tools/cells.c view/ofdm_blocks.c view/ofdm_tables.c view/ofdm_conceal.c -lm      (in the mod's folder)
 *
 *   cells info OFDM_0001.cells [OFDM_0001_2.cells ...]
 *   cells video [options] -o out.mp4 OFDM_0001.cells [OFDM_0001_2.cells ...]
 *     -o FILE     made by ffmpeg (in the PATH); "-": y4m to the standard output instead, for a program of your own
 *     --osd       draw the flight controller's letters and digits, as the goggles do
 *     --native    the picture's own pixels (720p60: 960x720, 540p: 720x536, with wide pixels) instead of 16:9
 *     --crf N     quality of the video, lower is better (default 16)
 *     --soften    draw doubted blocks softer, as the goggles' setting does (needs its marks in the recording)
 *     --hide      replace broken blocks as "Broken blocks: Hide" does; --hide-rows as "Hide rows" (by the sign marks kept;
 *                 a recording of "Hide (cells)" by its grades and the slicer's doubts, as it was hidden live)
 *     --marks M   with --hide: signs (as before), cells (as recorded), symbols (of a "Hide (cells)" recording: the grades only,
 *                 bit 4 where a symbol was worse than -9 dB, as "Hide" with DSP 4 antennas does at about -10 dB)
 *     --odd-rows  with --hide: a row's impossibly coded blocks raise the doubt of all its blocks (dev.conf hide_odd=1)
 * Every picture gets the place its time asks for, at the camera's rate (60 pictures a second, 90 for 540p90, 30 for
 * 1080p30: what the record says, else its mode's); where one is missing the last one stands. */
#include "cells_file.h"
#include "ofdm_blocks.h"
#include "ofdm_conceal.h"
#include "ofdm_datalink.h"
#include "ofdm_hud.h"
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#define REC_MAX (4u << 20)

static struct {
    char **files;
    int n_files, at;
    FILE *f;
    uint8_t *rec;
    uint64_t skipped;                    /* bytes that were no record */
} I;

/* The next whole record or NULL; what is damaged is stepped over, a page at a time */
static const cells_rec_t *next(void) {
    cells_rec_t *h = (cells_rec_t *)(void *)I.rec;
    for (;;) {
        if (!I.f) {
            if (I.at == I.n_files) return NULL;
            if (!(I.f = fopen(I.files[I.at++], "rb"))) { perror(I.files[I.at - 1]); return NULL; }
        }
        if (fread(I.rec, 1, CELLS_ALIGN, I.f) != CELLS_ALIGN) { fclose(I.f); I.f = NULL; continue; }
        const size_t cells = (size_t)h->rows * h->units * 2u * ((size_t)h->luma + h->chroma);
        if (h->magic != CELLS_MAGIC || h->version < 1 || h->version > CELLS_VERSION || h->kind != CELLS_PICTURE || h->size % CELLS_ALIGN || !h->size ||
            h->size > REC_MAX || h->n_cells > cells || cells > OFDM_MAX_STREAM || h->osd_cols > OFDM_OSD_COLS || h->osd_rows > OFDM_OSD_ROWS ||
            (size_t)h->osd_at + 2u * h->osd_cols * h->osd_rows > h->size || (size_t)h->cells_at + (h->n_cells + 1u) / 2u > h->size || h->doubt_at > h->size) {
            I.skipped += CELLS_ALIGN;
            continue;
        }
        const long back = ftell(I.f);
        const size_t more = h->size - CELLS_ALIGN;
        uint32_t end;
        if (fread(I.rec + CELLS_ALIGN, 1, more, I.f) == more && (memcpy(&end, I.rec + h->size - 4, 4), end == (CELLS_MAGIC ^ h->seq))) {
            uint32_t p;                  /* test builds of 540p90 wrote period_ns where marks, engine and grade_n are now */
            memcpy(&p, &h->marks, 4);
            if (h->version == 1 && p >= 1000000u && p <= 100000000u && !h->image[0]) {
                h->period_ns = p; h->marks = 0; h->engine = 0; h->grade_n = 0;
            }
            return h;
        }
        I.skipped += CELLS_ALIGN;        /* torn: look on behind its first page */
        if (fseek(I.f, back, SEEK_SET)) { fclose(I.f); I.f = NULL; }
    }
}

static int same(const ofdm_mode_t *m, const cells_rec_t *h) {
    return m->w == h->w && m->h == h->h && m->rows == h->rows && m->units == h->units && m->unit.luma == h->luma && m->unit.chroma == h->chroma
        && m->frame == h->frame && m->long_every == h->long_every && (int)m->band == h->band;
}
static const ofdm_mode_t *mode_of(const cells_rec_t *h) {
    for (int i = 0; i < OFDM_NUM_MODES; i++) if (same(OFDM_MODES[i], h)) return OFDM_MODES[i];
    return NULL;
}
static double period_of(const ofdm_mode_t *m) { return ofdm_mode_cycle(m) * 1056.0 / ofdm_band_msps(m->band) / m->long_every; }
/* us a picture: the record's own figure (since 0.2.3), else its mode's, as before */
static double period_rec(const cells_rec_t *h, const ofdm_mode_t *m) {
    return h->period_ns >= 1000000u && h->period_ns <= 100000000u ? h->period_ns * 1e-3 : period_of(m);
}

/* Where a picture belongs on the camera's grid; the times it was complete at jitter by a few ms and drift */
typedef struct { int have; double t0, T; long long n; } grid_t;
static long long place(grid_t *g, double t) {
    if (!g->have) { g->have = 1; g->t0 = t; g->n = 0; return 0; }
    const double x = (t - g->t0) / g->T;
    long long n = llround(x);
    if (n <= g->n) n = g->n + 1;
    const double e = (x - (double)n) * g->T;
    if (fabs(e) < g->T) g->t0 += 0.02 * e; else g->t0 = t - (double)n * g->T;
    return g->n = n;
}

static void cells_back(const cells_rec_t *h, const ofdm_mode_t *m, uint8_t *c, int doubts) {
    const uint8_t *p = (const uint8_t *)h;
    memset(c, 0, ofdm_mode_stream(m) + 64u);
    cells_unpack(c, p + h->cells_at, h->n_cells);
    if (doubts && h->version >= 2 && h->grade_n && (size_t)h->grade_at + 4u * h->grade_n <= h->size)
        cells_grades_back(c, (const uint32_t *)(const void *)(p + h->grade_at), h->grade_n, h->n_cells);
    if (!doubts || !h->doubt_at) return;
    const size_t rc = ofdm_mode_row_cells(m);
    const uint8_t *d = p + h->doubt_at;
    for (int r = 0; r < m->rows; r++) {
        if (!(h->doubt_rows[r / 8] >> (r & 7) & 1)) continue;
        if (d + cells_bits(rc) > p + h->size) break;
        cells_doubts_back(c + (size_t)r * rc, d, rc);
        d += cells_bits(rc);
    }
}

/* as the viewer's draw_osd_rows */
static void draw_osd(uint8_t *y, const ofdm_mode_t *m, const cells_rec_t *h) {
    if (!h->osd_cols || !h->osd_rows) return;
    const int cw = m->w / h->osd_cols, ch = m->h / h->osd_rows;
    int s = cw / 6 < ch / 8 ? cw / 6 : ch / 8;
    if (s < 1) s = 1;
    for (int r = 0; r < h->osd_rows; r++)
        for (int c = 0; c < h->osd_cols; c++) {
            uint16_t v;
            memcpy(&v, (const uint8_t *)h + h->osd_at + 2u * ((size_t)r * h->osd_cols + (size_t)c), 2);
            if (!((v >= '0' && v <= '9') || (v >= 'A' && v <= 'Z') || (v && v < 128 && strchr(".:-/%()+=", v)))) continue;
            const char t[2] = { (char)v, 0 };
            hud_text_rim(y, m->w, m->h, m->w, c * cw + (cw - 5 * s) / 2, r * ch + (ch - 7 * s) / 2, s, t, 235);
        }
}

static int info(void) {
    const cells_rec_t *h;
    const ofdm_mode_t *m = NULL;
    grid_t g = { 0 };
    unsigned long long n = 0, slow = 0, air = 0, doubted = 0, bytes = 0;
    uint32_t seq = 0;
    double first = 0, last = 0;
    while ((h = next())) {
        const ofdm_mode_t *is = mode_of(h);
        if (!is) { fprintf(stderr, "cells: a picture of a mode this program does not know\n"); continue; }
        if (is != m) {
            m = is;
            g.have = 0; g.T = period_rec(h, m);
            printf("%s, %dx%d, %.3f pictures/s\n", m->name, m->w, m->h, 1e6 / g.T);
            static const char *const MARKS[] = { "not told", "signs", "graded (v4)", "symbols", "cells (slicer)" };
            if (h->marks || h->engine || h->image[0])
                printf("version %u, doubts: %s, engine %d, AP image %.27s\n", h->version, h->marks < 5 ? MARKS[h->marks] : "?",
                       h->engine - 1, h->image[0] ? h->image : "-");
        }
        const long long was = g.n;
        const int had = g.have;
        const long long at = place(&g, (double)h->t_us);
        const uint32_t step = n ? h->seq - seq - 1u : 0u;
        if (had) { slow += step; if ((unsigned long long)(at - was - 1) > step) air += (unsigned long long)(at - was - 1) - step; }
        if (!n) first = (double)h->t_us;
        last = (double)h->t_us;
        seq = h->seq; n++; bytes += h->size; doubted += h->doubt_at != 0;
    }
    printf("%llu pictures in %.2f s, %.1f MB (%.2f MB/s)\n", n, (last - first) * 1e-6, (double)bytes * 1e-6, last > first ? (double)bytes / (last - first) : 0.0);
    printf("missing: %llu not received, %llu the card was too slow for; %llu with doubted cells; %llu bytes unreadable\n", air, slow, doubted,
           (unsigned long long)I.skipped);
    return n ? 0 : 1;
}

static FILE *to_ffmpeg(const char *out, const ofdm_mode_t *m, int native, const char *crf, pid_t *pid) {
    int p[2];
    char vf[160];
    if (native) snprintf(vf, sizeof vf, "setsar=%d/%d", 16 * m->h, 9 * m->w);
    else snprintf(vf, sizeof vf, "scale=%d:%d:flags=lanczos:in_range=full:out_range=full,setsar=1", (m->h * 16 / 9 + 1) & ~1, m->h);
    if (pipe(p)) return NULL;
    *pid = fork();
    if (!*pid) {
        dup2(p[0], 0); close(p[0]); close(p[1]);
        execlp("ffmpeg", "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "yuv4mpegpipe", "-i", "-", "-vf", vf, "-c:v", "libx264",
               "-preset", "medium", "-crf", crf, "-pix_fmt", "yuvj420p", "-color_range", "pc", "-colorspace", "bt470bg", "-movflags", "+faststart",
               out, (char *)NULL);
        perror("ffmpeg");
        _exit(127);
    }
    close(p[0]);
    return *pid < 0 ? NULL : fdopen(p[1], "wb");
}

enum { MARKS_AS_RECORDED = -1 };
/* OFDM_CONCEAL_* to hide a record's picture by */
static int marks_of(const cells_rec_t *h, int want) {
    const int cells = h->version >= 2 && h->grade_n && h->marks == 1 + OFDM_CONCEAL_CELLS;
    if (want == OFDM_CONCEAL_SIGNS || !cells) return OFDM_CONCEAL_SIGNS;
    return want == OFDM_CONCEAL_SYMBOLS ? OFDM_CONCEAL_SYMBOLS : OFDM_CONCEAL_CELLS;
}
/* --marks symbols: the slicer's doubts off, the sign doubt of the whole symbol in their place */
static void symbols_only(uint8_t *c, size_t n) {
    for (size_t i = 0; i < n; i++) c[i] = (uint8_t)((c[i] & ~OFDM_DOUBT_SIGN) | ((c[i] >> OFDM_SYMBOL_SHIFT) == 7 ? OFDM_DOUBT_SIGN : 0));
}

static int video(const char *out, int osd, int native, int soften, int conceal, const char *crf, int plain, int odd_rows) {
    static uint8_t cells[OFDM_MAX_STREAM + 64], Y[OFDM_MAX_W * OFDM_MAX_H], UV[OFDM_MAX_W * OFDM_MAX_H / 2], P[OFDM_MAX_W * OFDM_MAX_H / 2];
    const cells_rec_t *h;
    const ofdm_mode_t *m = NULL;
    grid_t g = { 0 };
    FILE *f = NULL;
    pid_t pid = 0;
    size_t ny = 0;
    long long want, made = 0, real = 0;
    ofdm_hide_t hide;
    if (ofdm_hide_init(&hide) < 0) return 1;
    hide.soft = 1;
    ofdm_conceal_t cc;
    if (conceal && ofdm_conceal_init(&cc) < 0) return 1;
    cc.whole_rows = conceal > 1;
    cc.odd_rows = odd_rows;
    while ((h = next())) {
        const ofdm_mode_t *is = mode_of(h);
        if (!is || (m && is != m)) { fprintf(stderr, "cells: another video mode: not in this video\n"); continue; }
        if (!m) {
            m = is;
            g.T = period_rec(h, m);
            ny = (size_t)m->w * (size_t)m->h;
            f = strcmp(out, "-") ? to_ffmpeg(out, m, native, crf, &pid) : stdout;
            if (!f) { perror(out); return 1; }
            const double fps = 1e6 / g.T;
            fprintf(f, "YUV4MPEG2 W%d H%d F%d:1000 Ip A%d:%d C420jpeg XCOLORRANGE=FULL\n", m->w, m->h,
                    fabs(fps - round(fps)) < 0.1 ? (int)round(fps) * 1000 : (int)round(fps * 1000), 16 * m->h, 9 * m->w);
        }
        want = place(&g, (double)h->t_us);
        for (; made < want && !ferror(f); made++) { fprintf(f, "FRAME\n"); fwrite(Y, 1, ny, f); fwrite(P, 1, ny / 2, f); }     /* the last one stands */
        cells_back(h, m, cells, soften || conceal);
        const int marks = marks_of(h, plain);
        if (marks == OFDM_CONCEAL_SYMBOLS) symbols_only(cells, h->n_cells);
        if (conceal) ofdm_conceal_begin(&cc, m, marks, h->t_us);
        if (soften) ofdm_hide_mode(&hide, m);
        const size_t rc = ofdm_mode_row_cells(m);
        for (int r = 0; r < m->rows; r++) {
            const size_t at = (size_t)r * rc, left = at < h->n_cells ? h->n_cells - at : 0u;
            ofdm_decode_row_nv12_hide(m, cells + at, left < rc ? left : rc, r, r, Y, UV, m->w, soften ? &hide : NULL);
            if (conceal) ofdm_conceal_row(&cc, cells + at, left < rc ? left : rc, r, Y + (size_t)(8 * r) * (size_t)m->w, UV + (size_t)(4 * r) * (size_t)m->w, m->w);
        }
        if (osd) draw_osd(Y, m, h);
        for (size_t i = 0; i < ny / 4; i++) { P[i] = UV[2 * i]; P[ny / 4 + i] = UV[2 * i + 1]; }
        fprintf(f, "FRAME\n"); fwrite(Y, 1, ny, f); fwrite(P, 1, ny / 2, f);
        made++; real++;
        if (ferror(f)) { fprintf(stderr, "cells: cannot write the video\n"); break; }
    }
    ofdm_hide_free(&hide);
    if (conceal) ofdm_conceal_free(&cc);
    int bad = !real;
    if (f && (ferror(f) | fclose(f))) bad = 1;
    if (pid) { int st = 1; waitpid(pid, &st, 0); if (st) bad = 1; }
    fprintf(stderr, "cells: %lld pictures, %lld of them repeated, %llu bytes unreadable%s\n", made, made - real, (unsigned long long)I.skipped, bad ? ", FAILED" : "");
    return bad;
}

int main(int argc, char **argv) {
    const char *out = NULL, *crf = "16";
    int osd = 0, native = 0, soften = 0, hide = 0, odd_rows = 0, marks = MARKS_AS_RECORDED, i = 2;
    for (; i < argc && argv[i][0] == '-'; i++) {
        if (!strcmp(argv[i], "-o") && i + 1 < argc) out = argv[++i];
        else if (!strcmp(argv[i], "--crf") && i + 1 < argc) crf = argv[++i];
        else if (!strcmp(argv[i], "--osd")) osd = 1;
        else if (!strcmp(argv[i], "--native")) native = 1;
        else if (!strcmp(argv[i], "--soften")) soften = 1;
        else if (!strcmp(argv[i], "--hide")) hide = 1;
        else if (!strcmp(argv[i], "--hide-rows")) hide = 2;
        else if (!strcmp(argv[i], "--odd-rows")) odd_rows = 1;
        else if (!strcmp(argv[i], "--marks") && i + 1 < argc) {
            const char *v = argv[++i];
            marks = !strcmp(v, "signs") ? OFDM_CONCEAL_SIGNS : !strcmp(v, "symbols") ? OFDM_CONCEAL_SYMBOLS
                  : !strcmp(v, "cells") ? MARKS_AS_RECORDED : -2;
            if (marks == -2) i = argc;
        }
        else i = argc;
    }
    const int do_info = argc > 1 && !strcmp(argv[1], "info"), do_video = argc > 1 && !strcmp(argv[1], "video") && out;
    if (i >= argc || (!do_info && !do_video)) {
        fprintf(stderr, "cells info FILE...\ncells video [--osd] [--native] [--soften] [--hide|--hide-rows] [--odd-rows] [--marks signs|symbols|cells] [--crf 16] -o out.mp4 FILE...\n");
        return 2;
    }
    signal(SIGPIPE, SIG_IGN);
    I.files = argv + i; I.n_files = argc - i;
    if (!(I.rec = malloc(REC_MAX))) return 1;
    ofdm_blocks_init();
    return do_info ? info() : video(out, osd, native, soften, hide, crf, marks, odd_rows);
}
