/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Pictures decoded while they are still being received.
 *
 * The equalizer's thread (real-time) only copies a row of cells into the open slot and publishes the row count in
 * `word`; the worker (and a helper, if it could not become real-time) takes rows from a shared counter, sleeps on
 * `word` for the ones that have not arrived (a futex: the equalizer never waits for a lock held while decoding) and
 * writes them, OSD included, into a screen buffer nobody sees yet. The worker picks the newest picture that has begun. The frontend does not say when
 * it gives a picture up: the next one's beginning does, or no new row for PS_STALL_MS. */
#ifndef OFDM_PICSTREAM_H
#define OFDM_PICSTREAM_H
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#if defined(__linux__)
#include <linux/futex.h>
#include <sys/syscall.h>
#endif
#include "ofdm_blocks.h"
#include "ofdm_conceal.h"
#include "ofdm_datalink.h"
#include "ofdm_mode.h"
#include "upscale.h"

#define PIC_SLOTS   4
#define PS_DONE     0x10000u
#define PS_ABORT    0x20000u
#define PS_STALL_MS 50
#define PS_TAIL     4        /* rows the helper leaves to the worker, so a held-up helper does not hold up the end */
#define BAND_STRIDE ((OFDM_MAX_W + 63) & ~63)

typedef struct {
    uint8_t           *cells;      /* OFDM_MAX_STREAM */
    const ofdm_mode_t *mode;
    ofdm_osd_t         osd;        /* valid with PS_DONE, as n_cells and t_done are */
    size_t             n_cells;
    uint64_t           t_done;
    uint64_t           t_begin;
    uint64_t           t_came;     /* the samples or symbols that it begins with, over USB; 0: not known */
    uint32_t           t_row[OFDM_MAX_H / 8];  /* when each row came, us (its low bits): for the log */
    uint32_t           word;       /* rows here | PS_DONE | PS_ABORT */
    int                waiters;
} pic_slot_t;

typedef struct {
    pic_slot_t      slot[PIC_SLOTS];
    pic_slot_t     *open;          /* the equalizer's thread only */
    unsigned        begun, claimed;
    int             busy, stop;
    uint64_t        replaced, aborted;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
} pic_stream_t;

static inline uint64_t ps_clock_us(clockid_t c) {
    struct timespec t;
    clock_gettime(c, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static inline void ps_wake(pic_slot_t *s) {
    if (!__atomic_load_n(&s->waiters, __ATOMIC_SEQ_CST)) return;
#if defined(__linux__)
    syscall(SYS_futex, &s->word, FUTEX_WAKE_PRIVATE, 8, NULL, NULL, 0);
#endif
}

static inline void ps_sleep(pic_slot_t *s, uint32_t seen) {
    __atomic_fetch_add(&s->waiters, 1, __ATOMIC_SEQ_CST);
#if defined(__linux__)
    const struct timespec to = { 0, 10 * 1000000L };
    syscall(SYS_futex, &s->word, FUTEX_WAIT_PRIVATE, seen, &to, NULL, 0);
#else
    if (__atomic_load_n(&s->word, __ATOMIC_SEQ_CST) == seen) usleep(100);
#endif
    __atomic_fetch_sub(&s->waiters, 1, __ATOMIC_SEQ_CST);
}

/* Waits until the slot has more than `row` rows or has ended; 0 = given up (or nothing new for PS_STALL_MS). */
static inline uint32_t ps_wait(pic_slot_t *s, int row) {
    uint32_t last = __atomic_load_n(&s->word, __ATOMIC_SEQ_CST);
    uint64_t t0 = 0;
    for (;;) {
        const uint32_t v = __atomic_load_n(&s->word, __ATOMIC_SEQ_CST);
        if (v & PS_ABORT) return 0;
        if ((v & PS_DONE) || (int)(v & 0xffffu) > row) return v;
        const uint64_t now = ps_clock_us(CLOCK_MONOTONIC);
        if (!t0 || v != last) { t0 = now; last = v; }
        else if (now - t0 > PS_STALL_MS * 1000u) return 0;
        ps_sleep(s, v);
    }
}

/* ---- the equalizer's thread ---- */
static inline void ps_begin(pic_stream_t *p, const ofdm_mode_t *mode, uint64_t t_came) {
    if (p->open) {
        __atomic_fetch_or(&p->open->word, PS_ABORT, __ATOMIC_SEQ_CST);
        ps_wake(p->open);
        p->open = NULL;
    }
    pthread_mutex_lock(&p->mu);
    const unsigned q = p->begun + 1u;
    if (p->busy && p->claimed % PIC_SLOTS == q % PIC_SLOTS) {
        p->replaced++;
    } else {
        pic_slot_t *s = &p->slot[q % PIC_SLOTS];
        if (s->cells) {
            s->mode = mode;
            s->n_cells = 0;
            s->t_begin = ps_clock_us(CLOCK_MONOTONIC);
            s->t_came = t_came;
            __atomic_store_n(&s->word, 0u, __ATOMIC_SEQ_CST);
            p->begun = q;
            p->open = s;
            pthread_cond_signal(&p->cv);
        }
    }
    pthread_mutex_unlock(&p->mu);
}

static inline void ps_row(pic_stream_t *p, int row, const uint8_t *cells, size_t n, const ofdm_mode_t *mode) {
    pic_slot_t *s = p->open;
    if (!s || s->mode != mode || (uint32_t)row != __atomic_load_n(&s->word, __ATOMIC_RELAXED)) return;
    memcpy(s->cells + (size_t)row * n, cells, n);
    if ((size_t)row < sizeof s->t_row / sizeof s->t_row[0]) s->t_row[row] = (uint32_t)ps_clock_us(CLOCK_MONOTONIC);
    __atomic_store_n(&s->word, (uint32_t)row + 1u, __ATOMIC_SEQ_CST);
    ps_wake(s);             /* every one: with every fourth only, the last of a radio block lay there until the next block came */
}

static inline void ps_end(pic_stream_t *p, const uint8_t *cells, size_t n, const ofdm_mode_t *mode, const ofdm_osd_t *osd) {
    pic_slot_t *s = p->open;
    if (!s || s->mode != mode) return;
    const uint32_t rows = __atomic_load_n(&s->word, __ATOMIC_RELAXED);
    const size_t have = (size_t)rows * ofdm_mode_row_cells(mode), max = ofdm_mode_stream(mode);
    if (n > max) n = max;
    if (n > have) memcpy(s->cells + have, cells + have, n - have);
    s->n_cells = n;
    s->osd = *osd;
    s->t_done = ps_clock_us(CLOCK_MONOTONIC);
    __atomic_store_n(&s->word, rows | PS_DONE, __ATOMIC_SEQ_CST);
    ps_wake(s);
    p->open = NULL;
}

/* ---- the worker: the newest picture begun, NULL = stop ---- */
static inline pic_slot_t *ps_claim(pic_stream_t *p) {
    pic_slot_t *s = NULL;
    pthread_mutex_lock(&p->mu);
    while (p->begun == p->claimed && !p->stop) pthread_cond_wait(&p->cv, &p->mu);
    if (!p->stop) {
        p->replaced += p->begun - p->claimed - 1u;
        p->claimed = p->begun;
        p->busy = 1;
        s = &p->slot[p->claimed % PIC_SLOTS];
    }
    pthread_mutex_unlock(&p->mu);
    return s;
}

static inline void ps_release(pic_stream_t *p, int aborted) {
    pthread_mutex_lock(&p->mu);
    p->busy = 0;
    p->aborted += (uint64_t)aborted;
    pthread_mutex_unlock(&p->mu);
}

static inline void ps_init(pic_stream_t *p) {
    memset(p, 0, sizeof *p);
    pthread_mutex_init(&p->mu, NULL);
    pthread_cond_init(&p->cv, NULL);
    for (int i = 0; i < PIC_SLOTS; i++) p->slot[i].cells = (uint8_t *)malloc(OFDM_MAX_STREAM);
}

/* Once the frontend's threads are gone; then join the worker, then ps_free. */
static inline void ps_stop(pic_stream_t *p) {
    if (p->open) { __atomic_fetch_or(&p->open->word, PS_ABORT, __ATOMIC_SEQ_CST); ps_wake(p->open); p->open = NULL; }
    pthread_mutex_lock(&p->mu);
    p->stop = 1;
    pthread_cond_signal(&p->cv);
    pthread_mutex_unlock(&p->mu);
}

static inline void ps_free(pic_stream_t *p) {
    for (int i = 0; i < PIC_SLOTS; i++) free(p->slot[i].cells);
    pthread_mutex_destroy(&p->mu);
    pthread_cond_destroy(&p->cv);
}

/* ---- decoding: bands of one row (8 lines) through a small cached buffer straight to the screen buffer ---- */
/* Draws the OSD on rows top..top+n of the shown picture, y = the first of them; y NULL: is there any? */
typedef int (*pic_over_t)(void *ctx, uint8_t *y, int stride, int top, int n);

/* Something that stretches whole strips, from a buffer of its own into which the rows are decoded (c2d.h); run: -1 = not done */
typedef struct {
    uint8_t *y, *uv;
    int      stride, strips;
    int    (*run)(void *ctx, int w, int from, int to, int dw, int d0, int d1);
    void    *ctx;
} pic_hw_t;

typedef struct {
    pic_over_t      over;                       /* set before the first picture; may be NULL */
    void           *over_ctx;
    void          (*row_done)(void *ctx, int row);      /* after each row, in order; only without a helper */
    void           *row_ctx;
    ofdm_hide_t    *hide;                       /* what is hidden with what was shown before; NULL: nothing */
    ofdm_conceal_t *conceal;                    /* replaces single broken blocks; NULL: not */
    int             marks;                      /* with conceal: what the cells are marked with, OFDM_CONCEAL_* */
    const pic_hw_t *hw;                         /* for the next picture; NULL: none. Only with fill and without a helper */
    pic_slot_t     *s;
    uint8_t        *y, *uv;
    int             stride, fill;               /* fill: the width to stretch to, 0: as it is */
    int             next, dead;                 /* atomic */
    pthread_mutex_t mu;
    pthread_cond_t  go, done;
    unsigned        gen;
    int             busy, stop, have_helper;
    pthread_t       th;
    uint32_t        cpu_us;                     /* atomic: both threads, this picture */
} pic_job_t;

/* panel lines a row of 8 lines is stretched to: 720 -> 12, 1080 -> 8, 536 -> 16 (then 1072 in all: 4 stay black above
 * and below) */
static inline int band_lines(const ofdm_mode_t *m) { return 8 * 1080 / m->h; }
static inline int bands_ok(const ofdm_mode_t *m) {
    const int lh = band_lines(m);
    return m->h == m->rows * 8 && lh % 2 == 0 && lh * m->rows >= 1072;
}

/* A row's cells, as many as came of it */
static inline size_t pic_row_cells(const pic_slot_t *s, uint32_t v, int r, size_t rc) {
    const size_t at = (size_t)r * rc;
    if ((int)(v & 0xffffu) > r) return rc;
    const size_t left = at < s->n_cells ? s->n_cells - at : 0u;         /* ended short of this row */
    return left < rc ? left : rc;
}

/* Luma of a row with OSD: put together in the cache, the screen is slow. 0: there is no OSD on it */
static inline int pic_row_over(pic_job_t *j, int r, int lh, const uint8_t *by, int stride) {
    uint8_t oy[1920 * 16] __attribute__((aligned(64)));
    if (lh > 16 || !j->over || !j->over(j->over_ctx, NULL, 0, r * lh, lh)) return 0;
    const int dw = j->fill;
    uint8_t *dy = j->y + (size_t)(r * lh) * (size_t)j->stride;
    nv12_upscale_planes(by, stride, j->s->mode->w, 8, oy, 1920, dw, lh, NULL, NULL);
    j->over(j->over_ctx, oy, 1920, r * lh, lh);
    for (int i = 0; i < lh; i++) memcpy(dy + (size_t)i * (size_t)j->stride, oy + (size_t)i * 1920u, (size_t)dw);
    return 1;
}

#define PIC_OVER 4      /* lines of the strip before, for the filter at the seam: 4 -> 6 or 8, so the chroma stays whole */

/* The picture in strips with j->hw. Returns the first row that is not on the screen: the caller goes on from there */
static inline int pic_job_strips(pic_job_t *j) {
    const pic_hw_t *const hw = j->hw;
    pic_slot_t *s = j->s;
    const ofdm_mode_t *m = s->mode;
    const size_t rc = ofdm_mode_row_cells(m);
    const int lh = band_lines(m), n = hw->strips;
    const uint64_t c0 = ps_clock_us(CLOCK_THREAD_CPUTIME_ID);
    int from = 0, was_over = 1;                         /* OSD on the row before: that one is not touched again */
    for (int k = 0; k < n; k++) {
        const int to = m->rows * (k + 1) / n;
        for (int r = from; r < to; r++) {
            const uint32_t v = ps_wait(s, r);
            if (!v) { __atomic_store_n(&j->dead, 1, __ATOMIC_RELAXED); goto out; }
            if (j->hide) __atomic_store_n(&j->hide->hurry, (int)(v & 0xffffu) - r > 4, __ATOMIC_RELAXED);
            const size_t nc = pic_row_cells(s, v, r, rc);
            ofdm_decode_row_nv12_hide(m, s->cells + (size_t)r * rc, nc, r, r, hw->y, hw->uv, hw->stride, j->hide);
            if (j->conceal)                                 /* the unit's source is plain memory: read and mended in place */
                ofdm_conceal_row(j->conceal, s->cells + (size_t)r * rc, nc, r, hw->y + (size_t)(8 * r) * (size_t)hw->stride,
                                 hw->uv + (size_t)(4 * r) * (size_t)hw->stride, hw->stride);
        }
        const int o = was_over ? 0 : PIC_OVER;
        if (hw->run(hw->ctx, m->w, 8 * from - o, 8 * to, j->fill, lh * from - o * lh / 8, lh * to)) break;
        for (int r = from; r < to; r++) {
            was_over = pic_row_over(j, r, lh, hw->y + (size_t)(8 * r) * (size_t)hw->stride, hw->stride);
            if (j->row_done) j->row_done(j->row_ctx, r);
        }
        from = to;
    }
out:
    __atomic_fetch_add(&j->cpu_us, (uint32_t)(ps_clock_us(CLOCK_THREAD_CPUTIME_ID) - c0), __ATOMIC_RELAXED);
    return from;
}

static inline void pic_job_rows(pic_job_t *j, int helper) {
    uint8_t by[BAND_STRIDE * 8] __attribute__((aligned(64)));
    uint8_t buv[BAND_STRIDE * 4] __attribute__((aligned(64)));
    pic_slot_t *s = j->s;
    const ofdm_mode_t *m = s->mode;
    const size_t rc = ofdm_mode_row_cells(m);
    const int lim = helper ? m->rows - PS_TAIL : m->rows;
    const uint64_t c0 = ps_clock_us(CLOCK_THREAD_CPUTIME_ID);
    for (;;) {
        int r = __atomic_load_n(&j->next, __ATOMIC_RELAXED);
        while (r < lim && !__atomic_compare_exchange_n(&j->next, &r, r + 1, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
        if (r >= lim || __atomic_load_n(&j->dead, __ATOMIC_RELAXED)) break;
        const uint32_t v = ps_wait(s, r);
        if (!v) { __atomic_store_n(&j->dead, 1, __ATOMIC_RELAXED); break; }
        /* a radio block brings four or five rows: with more than that waiting, catching up goes before mending */
        if (j->hide) __atomic_store_n(&j->hide->hurry, (int)(v & 0xffffu) - r > 4, __ATOMIC_RELAXED);
        const size_t at = (size_t)r * rc;
        const size_t nc = pic_row_cells(s, v, r, rc);
        if (!j->fill) {
            uint8_t *const py = j->y + (size_t)(r * 8) * (size_t)j->stride, *const puv = j->uv + (size_t)(r * 4) * (size_t)j->stride;
            if (!j->conceal) {
                ofdm_decode_row_nv12_hide(m, s->cells + at, nc, r, r, j->y, j->uv, j->stride, j->hide);
            } else {                                        /* it reads what was drawn: not from the slow screen */
                ofdm_decode_row_nv12_hide(m, s->cells + at, nc, r, 0, by, buv, BAND_STRIDE, j->hide);
                ofdm_conceal_row(j->conceal, s->cells + at, nc, r, by, buv, BAND_STRIDE);
                for (int i = 0; i < 8; i++) memcpy(py + (size_t)i * (size_t)j->stride, by + i * BAND_STRIDE, (size_t)m->w);
                for (int i = 0; i < 4; i++) memcpy(puv + (size_t)i * (size_t)j->stride, buv + i * BAND_STRIDE, (size_t)m->w);
            }
            if (j->over) j->over(j->over_ctx, py, j->stride, r * 8, 8);
            if (j->row_done && !j->have_helper) j->row_done(j->row_ctx, r);
            continue;
        }
        const int lh = band_lines(m), dw = j->fill;
        ofdm_decode_row_nv12_hide(m, s->cells + at, nc, r, 0, by, buv, BAND_STRIDE, j->hide);
        if (j->conceal) ofdm_conceal_row(j->conceal, s->cells + at, nc, r, by, buv, BAND_STRIDE);
        uint8_t *dy = j->y + (size_t)(r * lh) * (size_t)j->stride, *duv = j->uv + (size_t)(r * lh / 2) * (size_t)j->stride;
        if (pic_row_over(j, r, lh, by, BAND_STRIDE)) {
            nv12_upscale_planes(NULL, BAND_STRIDE, m->w, 8, NULL, j->stride, dw, lh, buv, duv);
        } else {
            nv12_upscale(by, buv, BAND_STRIDE, m->w, 8, dy, duv, j->stride, dw, lh);
        }
        if (j->row_done && !j->have_helper) j->row_done(j->row_ctx, r);
    }
    __atomic_fetch_add(&j->cpu_us, (uint32_t)(ps_clock_us(CLOCK_THREAD_CPUTIME_ID) - c0), __ATOMIC_RELAXED);
}

static void *pic_helper_fn(void *arg) {
    pic_job_t *j = (pic_job_t *)arg;
    pthread_setname_np(pthread_self(), "oo_pichelp");
    unsigned seen = 0;
    pthread_mutex_lock(&j->mu);
    for (;;) {
        while (j->gen == seen && !j->stop) pthread_cond_wait(&j->go, &j->mu);
        if (j->stop) break;
        seen = j->gen;
        j->busy = 1;
        pthread_mutex_unlock(&j->mu);
        pic_job_rows(j, 1);
        pthread_mutex_lock(&j->mu);
        j->busy = 0;
        pthread_cond_signal(&j->done);
    }
    pthread_mutex_unlock(&j->mu);
    return NULL;
}

/* the helper inherits the caller's scheduling, niceness and cores */
static inline void pic_job_start(pic_job_t *j, int helper) {
    memset(j, 0, sizeof *j);
    pthread_mutex_init(&j->mu, NULL);
    pthread_cond_init(&j->go, NULL);
    pthread_cond_init(&j->done, NULL);
    j->have_helper = helper && pthread_create(&j->th, NULL, pic_helper_fn, j) == 0;
}

static inline void pic_job_stop(pic_job_t *j) {
    if (j->have_helper) {
        pthread_mutex_lock(&j->mu);
        j->stop = 1;
        pthread_cond_signal(&j->go);
        pthread_mutex_unlock(&j->mu);
        pthread_join(j->th, NULL);
    }
    pthread_mutex_destroy(&j->mu);
    pthread_cond_destroy(&j->go);
    pthread_cond_destroy(&j->done);
}

/* 1 = the whole picture is in y/uv, 0 = it was given up. Neither thread touches the slot or the buffer afterwards. */
static inline int pic_job_run(pic_job_t *j, pic_slot_t *s, uint8_t *y, uint8_t *uv, int stride, int fill) {
    if (fill) nv12_upscale_prepare(s->mode->w, fill);
    pthread_mutex_lock(&j->mu);
    while (j->busy) pthread_cond_wait(&j->done, &j->mu);     /* woke up late for the last one */
    if (j->hide) ofdm_hide_mode(j->hide, s->mode);
    if (j->conceal) ofdm_conceal_begin(j->conceal, s->mode, j->marks, s->t_begin);
    j->s = s; j->y = y; j->uv = uv; j->stride = stride; j->fill = fill;
    __atomic_store_n(&j->next, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&j->dead, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&j->cpu_us, 0u, __ATOMIC_RELAXED);
    j->gen++;
    pthread_cond_signal(&j->go);
    pthread_mutex_unlock(&j->mu);
    if (j->hw && fill && !j->have_helper) __atomic_store_n(&j->next, pic_job_strips(j), __ATOMIC_RELAXED);
    pic_job_rows(j, 0);
    pthread_mutex_lock(&j->mu);
    while (j->busy) pthread_cond_wait(&j->done, &j->mu);
    __atomic_store_n(&j->next, 1 << 20, __ATOMIC_RELAXED);   /* a helper still to wake up finds no rows */
    pthread_mutex_unlock(&j->mu);
    if (__atomic_load_n(&j->dead, __ATOMIC_RELAXED)) return 0;
    const uint32_t v = ps_wait(s, 0xffff);                   /* the last row comes just before the verdict */
    return (v & PS_DONE) != 0;
}
#endif /* OFDM_PICSTREAM_H */
