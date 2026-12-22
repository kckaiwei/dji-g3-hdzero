/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test for the lossless recorder: what goes in comes out, in every mode, with a card that stands still, one that
 * fails, and files that were cut off; and the camera's rate (90 pictures a second for 540p90) from the record to the video,
 * also of a file from before the record said it. cc -O2 -D_GNU_SOURCE -Iview -o t test/cells_test.c view/ofdm_blocks.c view/ofdm_tables.c view/ofdm_conceal.c -lm
 * -lpthread && ./t EMPTY_FOLDER */
#include <errno.h>
#include <unistd.h>
static int g_stall_us, g_fail_after = -1;
static ssize_t card_write(int fd, const void *p, size_t n) {
    if (g_stall_us) { usleep((useconds_t)g_stall_us); g_stall_us = 0; }
    if (g_fail_after >= 0 && g_fail_after-- == 0) { errno = EIO; return -1; }
    return write(fd, p, n > 100000 ? 100000 : n);           /* short writes */
}
#define write card_write
#include "../view/cells_rec.c"
#undef write
#define main cells_main
#include "../tools/cells.c"
#undef main

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static uint32_t rnd(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s >> 16; }
static int g_grades;                                          /* "Hide (cells)": a grade a symbol of 700 cells */
static size_t picture(const ofdm_mode_t *m, uint32_t k, uint8_t *c) {
    uint32_t s = k * 7919u + 1u;
    size_t n = ofdm_mode_stream(m);
    for (size_t i = 0; i < n; i++) c[i] = (uint8_t)(rnd(&s) & 15u);
    if (k % 3 == 1) for (int i = 0; i < 40; i++) c[(rnd(&s) << 8 ^ rnd(&s)) % n] |= OFDM_DOUBT_SIGN;
    if (k % 5 == 2) n -= 1001;                                /* the end never came */
    if (g_grades) for (size_t i = 0; i < n; i++) c[i] |= (uint8_t)(((i / 700u + k) % 8u) << OFDM_SYMBOL_SHIFT);
    return n;
}
static ofdm_osd_t *screen(uint32_t k) {
    static ofdm_osd_t o;
    o.cols = k % 4 ? 50 : 0; o.rows = 18;
    for (int r = 0; r < 18; r++) for (int c = 0; c < 50; c++) o.cell[r][c] = (uint16_t)(k + (uint32_t)(r * 50 + c));
    return &o;
}
static uint8_t in[OFDM_MAX_STREAM + 64], back[OFDM_MAX_STREAM + 64];

static void begin(const char *dir) {
    cells_rec_stats_t s;
    CHECK(cells_rec_begin(dir, 1) == 0);
    for (int i = 0; i < 1000; i++) { cells_rec_stats(&s); if (s.on) break; usleep(1000); }
    CHECK(s.on);
}
/* reads a file; the pictures in it are as given and in order. Returns how many */
static unsigned look(const char *dir, const char *name, const ofdm_mode_t *m, uint32_t first) {
    char p[300], *one = p;
    snprintf(p, sizeof p, "%s/%s", dir, name);
    I.files = &one; I.n_files = 1; I.at = 0; I.skipped = 0;
    unsigned n = 0;
    uint32_t last = 0;
    for (const cells_rec_t *h; (h = next()); n++) {
        CHECK(mode_of(h) == m && h->period_ns == cells_period_ns(m));
        CHECK(!n || h->seq > last);
        last = h->seq;
        const uint32_t k = h->seq - first;
        const size_t len = picture(m, k, in);
        CHECK(h->n_cells == len);
        cells_back(h, m, back, 1);
        CHECK(memcmp(in, back, len) == 0);
        if (g_grades) CHECK(h->version == 2 && h->grade_n > 0 && h->marks == 1 + OFDM_CONCEAL_CELLS && h->engine == 3 &&
                            !strcmp(h->image, "ap_ofdm4fd2.bin") && marks_of(h, MARKS_AS_RECORDED) == OFDM_CONCEAL_CELLS);
        else CHECK(h->version == 1 && h->grade_n == 0 && marks_of(h, MARKS_AS_RECORDED) == OFDM_CONCEAL_SIGNS);
        const ofdm_osd_t *o = screen(k);
        CHECK(h->osd_cols == (o->cols ? 50 : 0));
        if (h->osd_cols) for (int r = 0; r < 18; r++) CHECK(!memcmp((const uint8_t *)h + h->osd_at + r * 100, o->cell[r], 100));
    }
    return n;
}

/* A file of pictures at t_us[k] (seq k), each a record of `m`; keep_period 0: as before 0.2.3, 2: as the 540p90 test builds */
static void write_file(const char *path, const ofdm_mode_t *m, int n, int keep_period) {
    static uint8_t rec[4u << 20];
    FILE *f = fopen(path, "wb");
    CHECK(f != NULL);
    if (!f) return;
    for (int k = 0; k < n; k++) {
        if (k == 30 || k == 31 || k == 32) continue;            /* three never came: the video repeats the one before */
        const size_t len = picture(m, (uint32_t)k, in);
        const ofdm_osd_t *o = screen((uint32_t)k);
        const uint32_t size = cells_put(rec, m, in, len, o->cols ? &o->cell[0][0] : NULL, OFDM_OSD_COLS, o->cols, o->rows,
                                        (uint32_t)k, 5000000u + (uint64_t)llround(k * (cells_period_ns(m) * 1e-3)) + (uint64_t)(k % 3) * 1500u,
                                        0, NULL);
        CHECK(size <= cells_room(m, 50 * 18));
        cells_rec_t *h = (cells_rec_t *)(void *)rec;
        if (keep_period == 2) memcpy(&h->marks, &h->period_ns, 4);   /* 540p90 test builds: right after doubt_at */
        if (keep_period != 1) h->period_ns = 0;
        CHECK(fwrite(rec, 1, size, f) == size);
    }
    fclose(f);
}

/* `cells video -o -` of the file: the y4m header's rate and how many pictures */
static int y4m_of(const char *cells, const char *y4m, char *head, size_t cap, long *frames) {
    char *one = (char *)cells;
    I.files = &one; I.n_files = 1; I.at = 0; I.skipped = 0; I.f = NULL;
    fflush(stdout);
    const pid_t pid = fork();                                  /* video() closes its standard output: in a child of its own */
    if (pid == 0) {
        const int fd = open(y4m, O_CREAT | O_TRUNC | O_WRONLY, 0644);
        if (fd < 0) _exit(3);
        dup2(fd, 1); close(fd);
        _exit(video("-", 1, 0, 0, 1, "16", MARKS_AS_RECORDED, 0));
    }
    int st = -1;
    if (pid < 0 || waitpid(pid, &st, 0) != pid) return -1;
    const int bad = !WIFEXITED(st) || WEXITSTATUS(st);
    FILE *f = fopen(y4m, "rb");
    if (!f || !fgets(head, (int)cap, f)) { if (f) fclose(f); return -1; }
    const char *sz = strstr(head, " W"), *sh = strstr(head, " H");
    const long w = sz ? atol(sz + 2) : 0, h = sh ? atol(sh + 2) : 0, one_frame = 6 + w * h * 3 / 2;
    fseek(f, 0, SEEK_END);
    *frames = one_frame > 6 ? (ftell(f) - (long)strlen(head)) / one_frame : -1;
    fclose(f);
    unlink(y4m);
    return bad;
}

static int rate_test(const char *dir) {
    const int before = fails;
    static const struct { const ofdm_mode_t *m; const char *rate; uint32_t ns, bytes; } R[] = {
        { &OFDM_MODE_720P60, " F60000:1000 ", 16666920u, 172032u }, { &OFDM_MODE_540P90, " F90000:1000 ", 11111111u, 102400u },
        { &OFDM_MODE_540P90CROP, " F90000:1000 ", 11111111u, 98304u }, { &OFDM_MODE_1080P30, " F30000:1000 ", 33332444u, 331776u },
        { &OFDM_MODE_540P60, " F60000:1000 ", 16668235u, 98304u },
    };
    char cells[300], y4m[300], head[200];
    snprintf(cells, sizeof cells, "%s/rate.cells", dir);
    snprintf(y4m, sizeof y4m, "%s/rate.y4m", dir);
    for (size_t i = 0; i < sizeof R / sizeof R[0]; i++) {
        const ofdm_mode_t *m = R[i].m;
        CHECK(cells_period_ns(m) == R[i].ns);
        static uint8_t rec[4u << 20];
        const ofdm_osd_t *o = screen(1);                       /* a whole picture, 50x18 OSD, no doubts */
        size_t n = ofdm_mode_stream(m);
        for (size_t c = 0; c < n; c++) in[c] = (uint8_t)(c & 15u);
        const uint32_t size = cells_put(rec, m, in, n, &o->cell[0][0], OFDM_OSD_COLS, 50, 18, 0, 0, 0, NULL);
        CHECK(size == R[i].bytes);
        printf("%-11s %8u ns a picture, %6u bytes: %4.0f MB a minute\n", m->name, R[i].ns, size, size * 60e-6 * 1e9 / R[i].ns);
        for (int keep = 2; keep >= 0; keep--) {                /* the record's period, one of a file from before, of a test build */
            write_file(cells, m, 120, keep);
            if (keep == 2) {                                   /* read as its period, not as marks, engine and grades */
                char *one = cells;
                I.files = &one; I.n_files = 1; I.at = 0; I.skipped = 0; I.f = NULL;
                const cells_rec_t *h = next();
                CHECK(h && h->period_ns == R[i].ns && !h->marks && !h->engine && !h->grade_n);
                if (I.f) { fclose(I.f); I.f = NULL; }
            }
            long frames = 0;
            CHECK(y4m_of(cells, y4m, head, sizeof head, &frames) == 0);
            CHECK(strstr(head, R[i].rate) != NULL);
            CHECK(frames == 120);                              /* 117 pictures, the 3 missing as the one before them */
            if (!strstr(head, R[i].rate) || frames != 120) printf("%s keep %d: %s %ld frames\n", m->name, keep, head, frames);
        }
        unlink(cells);
    }
    return fails != before;
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    const char *dir = argv[1];
    char name[64], path[300];
    if (!(I.rec = malloc(REC_MAX))) return 1;
    cells_rec_stats_t s;
    int file = 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++) {                /* past the buffer's end several times */
        const ofdm_mode_t *m = OFDM_MODES[i];
        const uint32_t first = C.seq;
        begin(dir);
        for (uint32_t k = 0; k < 150; k++) { const size_t n = picture(m, k, in); cells_rec_picture(in, n, m, screen(k)); usleep(6000); }
        cells_rec_stop();
        cells_rec_stats(&s);
        CHECK(s.pictures == 150 && s.lost == 0);
        snprintf(name, sizeof name, "OFDM_%04d.cells", ++file);
        CHECK(look(dir, name, m, first) == 150 && I.skipped == 0);
    }
    const ofdm_mode_t *m = OFDM_MODES[0];
    uint32_t first = C.seq;
    g_grades = 1;                                             /* "Hide (cells)": version 2, the grades come back */
    cells_rec_meta(OFDM_CONCEAL_CELLS, 2, "ap_ofdm4fd2.bin");
    begin(dir);
    for (uint32_t k = 0; k < 40; k++) { const size_t n = picture(m, k, in); cells_rec_picture(in, n, m, screen(k)); usleep(6000); }
    cells_rec_stop();
    snprintf(name, sizeof name, "OFDM_%04d.cells", ++file);
    CHECK(look(dir, name, m, first) == 40 && I.skipped == 0);
    g_grades = 0;
    cells_rec_meta(OFDM_CONCEAL_SYMBOLS, -2, NULL);           /* "Hide": still version 1, as tools of before read it */
    first = C.seq;
    begin(dir);
    for (uint32_t k = 0; k < 10; k++) { const size_t n = picture(m, k, in); cells_rec_picture(in, n, m, screen(k)); usleep(6000); }
    cells_rec_stop();
    snprintf(name, sizeof name, "OFDM_%04d.cells", ++file);
    CHECK(look(dir, name, m, first) == 10 && I.skipped == 0);
    cells_rec_meta(-1, -1, "");
    first = C.seq;
    begin(dir);                                               /* the card stands still for 2.5 s: lost pictures, nothing else */
    g_stall_us = 2500000;
    uint64_t worst = 0;
    for (uint32_t k = 0; k < 150; k++) {
        const size_t n = picture(m, k, in);
        const uint64_t t = clock_us(CLOCK_MONOTONIC);
        cells_rec_picture(in, n, m, screen(k));
        const uint64_t d = clock_us(CLOCK_MONOTONIC) - t;
        if (d > worst) worst = d;
        usleep(16667);
    }
    cells_rec_stop();
    cells_rec_stats(&s);
    snprintf(name, sizeof name, "OFDM_%04d.cells", ++file);
    CHECK(s.lost > 0 && s.lost < 140 && s.pictures + s.lost == 150);
    CHECK(look(dir, name, m, first) == s.pictures);
    printf("card still for 2.5 s: %u of 150 lost, the decoder never waited over %.1f ms\n", s.lost, worst * 1e-3);

    first = C.seq;                                            /* it fails: the wish goes, what was written stays */
    snprintf(path, sizeof path, "%s/" CELLS_WISH, dir);
    snprintf(C.wish, sizeof C.wish, "%s", path);
    close(open(path, O_CREAT | O_WRONLY, 0644));
    begin(dir);
    g_fail_after = 10;
    for (uint32_t k = 0; k < 60; k++) { const size_t n = picture(m, k, in); cells_rec_picture(in, n, m, screen(k)); usleep(16667); }
    cells_rec_stats(&s);
    CHECK(!s.on && access(path, F_OK) != 0);
    g_fail_after = -1;
    cells_rec_stop();
    snprintf(name, sizeof name, "OFDM_%04d.cells", ++file);
    const unsigned kept = look(dir, name, m, first);
    CHECK(kept > 0 && kept < 60);

    snprintf(path, sizeof path, "%s/OFDM_0001.cells", dir);    /* cut off in a picture, and a hole in another */
    const int fd = open(path, O_RDWR);
    static const uint8_t zero[8192];
    off_t to = 0, hole = 0;
    cells_rec_t h;
    for (int k = 0; k < 100 && pread(fd, &h, sizeof h, to) == sizeof h; k++, to += h.size) if (k == 10) hole = to;
    CHECK(ftruncate(fd, to + 50000) == 0 && pwrite(fd, zero, sizeof zero, hole) == sizeof zero);
    close(fd);
    const unsigned left = look(dir, "OFDM_0001.cells", OFDM_MODES[0], 0);
    CHECK(left == 99);

    grid_t g = { .T = 16667.0 };                              /* jitter of 4 ms either way, 100 ppm, 7 pictures missing */
    uint32_t r = 5;
    long long at = 0;
    for (int k = 0; k < 20000; k++) {
        if (k >= 5000 && k <= 5006) continue;
        at = place(&g, 1e9 + k * 16667.0 * 1.0001 + (double)(rnd(&r) % 8000u) - 4000.0);
        CHECK(at == k);
    }
    g = (grid_t){ .T = 1e6 / 90.0 };                        /* 540p90: the same at 11.1 ms */
    r = 7;
    for (int k = 0; k < 20000; k++) {
        if (k >= 5000 && k <= 5006) continue;
        at = place(&g, 1e9 + k * (1e6 / 90.0) * 1.0001 + (double)(rnd(&r) % 8000u) - 4000.0);
        CHECK(at == k);
    }
    CHECK(rate_test(dir) == 0);
    printf(fails ? "%d FAILED\n" : "ok\n", fails);
    return fails != 0;
}
