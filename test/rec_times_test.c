/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test for rec_times.c: from the press to the file, with a clock of its own and a card that is a folder; and the
 * rule for the frames' times on what nine real recordings were. cc -I../../../device/sdk -o t rec_times_test.c -lm */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <math.h>
#include <stdarg.h>
#include <sys/stat.h>
#include <time.h>

static struct timespec g_now;
static int test_clock(clockid_t c, struct timespec *t)
{
    *t = g_now;
    if (c == CLOCK_REALTIME) t->tv_sec += 1700000000;
    return 0;
}
#define clock_gettime test_clock
#include "../movtime.c"
#include "../rec_times.c"

static int fails, g_opens;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static char g_log[4096], g_dir[64];
static const char *g_set = "1";
static void h_log(char level, const char *who, const char *fmt, ...)
{
    va_list a;
    (void)level; (void)who;
    const size_t n = strlen(g_log);
    va_start(a, fmt); vsnprintf(g_log + n, sizeof g_log - n, fmt, a); va_end(a);
}
static int h_cfg(const char *m, const char *k, char *o, int n) { (void)m; (void)k; g_opens++; return snprintf(o, (size_t)n, "%s", g_set); }
static const tg_host HOST = { .sdk = "1", .mod_id = "open_ofdm", .log = h_log, .cfg_get = h_cfg };

static void b32(FILE *f, uint32_t v) { uint8_t b[4]; put32(b, v); fwrite(b, 1, 4, f); }
static void boxh(FILE *f, uint32_t n, const char *t) { b32(f, n); fwrite(t, 1, 4, f); }
static void nul(FILE *f, int n) { while (n-- > 0) fputc(0, f); }

/* As DJI's: `entries` of 7 frames 20 ms apart and one of `gap` slots; made at `created` (monotonic s) */
static void movie(const char *name, int entries, uint32_t gap, long created)
{
    char p[160];
    snprintf(p, sizeof p, "%s/%s", g_dir, name);
    FILE *f = fopen(p, "wb");
    const uint32_t n = (uint32_t)entries * 2, frames = (uint32_t)entries * 8, ticks = (uint32_t)entries * (7000 + 1000 * gap);
    const uint32_t stts = 16 + 8 * n, stbl = 8 + stts + 20, minf = 8 + stbl, mdia = 8 + 32 + 33 + minf, trak = 8 + 92 + 36 + mdia;
    boxh(f, 12, "ftyp"); fwrite("qt  ", 1, 4, f);
    boxh(f, 108, "mdat"); nul(f, 100);
    boxh(f, 8 + 108 + trak, "moov");
    boxh(f, 108, "mvhd"); b32(f, 0); b32(f, (uint32_t)(created + 1700000000 + MAC_EPOCH)); b32(f, 0); b32(f, 50000); b32(f, ticks); nul(f, 80);
    boxh(f, trak, "trak");
    boxh(f, 92, "tkhd"); nul(f, 20); b32(f, ticks); nul(f, 60);
    boxh(f, 36, "edts"); boxh(f, 28, "elst"); b32(f, 0); b32(f, 1); b32(f, ticks); b32(f, 0); b32(f, 0x10000);
    boxh(f, mdia, "mdia");
    boxh(f, 32, "mdhd"); b32(f, 0); b32(f, 0); b32(f, 0); b32(f, 50000); b32(f, ticks); b32(f, 0);
    boxh(f, 33, "hdlr"); b32(f, 0); b32(f, 0); fwrite("vide", 1, 4, f); nul(f, 13);
    boxh(f, minf, "minf"); boxh(f, stbl, "stbl");
    boxh(f, stts, "stts"); b32(f, 0); b32(f, n);
    for (int i = 0; i < entries; i++) { b32(f, 7); b32(f, 1000); b32(f, 1); b32(f, 1000 * gap); }
    boxh(f, 20, "stsz"); b32(f, 0); b32(f, 1000); b32(f, frames);
    fclose(f);
}

static double secs(const char *name)
{
    movtime_t m = { 0 };
    const int fd = open_movie(name, O_RDONLY);
    if (fd < 0 || movtime_read(fd, &m)) m.seconds = -1;
    if (fd >= 0) close(fd);
    return m.seconds;
}

static void steps(double s, int idle, int recording)
{
    for (int i = 0; i < (int)(s * 4 + 0.5); i++) {
        ofdm_times_step(&HOST, idle, recording);
        g_now.tv_nsec += 250000000;
        if (g_now.tv_nsec >= 1000000000) { g_now.tv_sec++; g_now.tv_nsec -= 1000000000; }
    }
}
/* One of ours: 1 s to the first frame, `s` of recording, a file of 800 frames */
static void take(const char *name, double s, uint32_t gap)
{
    ofdm_times_began(now_ns(CLOCK_MONOTONIC));
    steps(1, 0, 0);
    const long made = g_now.tv_sec;
    steps(s, 0, 1);
    ofdm_times_stopped();
    steps(0.5, 0, 0);
    movie(name, 100, gap, made);
}

int main(void)
{
    int h;
    /* ---- the rule, against DJI's clock in the picture: the first four of 19.12. ---- */
    static const struct { double start, stop, created; unsigned frames; double hole, real; } REAL[4] = {
        { 17.658, 41.074, 19, 889, 2.68, 21.87 }, { 48.984, 113.111, 50, 3091, 0.80, 63.29 },
        { 45.696, 128.559, 46, 3935, 1.48, 82.46 }, { 40.731, 211.029, 41, 8243, 2.16, 169.48 },
    };
    for (int i = 0; i < 4; i++) {
        const double first = fmax(REAL[i].created + FIRST, REAL[i].start), p = ofdm_rec_period(REAL[i].stop - first, REAL[i].frames, REAL[i].hole, 0.020, 0.020, &h);
        const double is = p * REAL[i].frames + (h ? REAL[i].hole : 0);
        printf("DJI_%04d: really %.2f s, now %.2f (%+.2f %%)\n", 97 + i, REAL[i].real, is, (is / REAL[i].real - 1) * 100);
        CHECK(fabs(is / REAL[i].real - 1) < 0.015);
    }
    CHECK(ofdm_rec_period(100, 5000, 0, 0.020, 0.020, &h) == 0.020 && ofdm_rec_period(99.7, 5000, 0, 0.020, 0.020, &h) == 0.020);      /* nothing lost */
    CHECK(ofdm_rec_period(99, 5000, 0, 0.020, 0.020, &h) == 0 && ofdm_rec_period(160, 5000, 0, 0.020, 0.020, &h) == 0);                /* cannot be */
    CHECK(fabs(ofdm_rec_period(102, 5000, 3, 0.020, 0.020, &h) - 0.0204) < 1e-9 && !h);                                  /* the holes do not fit in */
    CHECK(ofdm_rec_period(2, 100, 0, 0.020, 0.020, &h) == 0 && ofdm_rec_period(-1, 1000, 0, 0.020, 0.020, &h) == 0);

    /* ---- the panel at 60 Hz: every refresh, or every second one as in DJI_0109 and _0110 (2387 and 1802 frames) ---- */
    CHECK(ofdm_rec_period(100, 6000, 0, 1 / 60.0, 1 / 60.0, &h) == 1 / 60.0 && fabs(ofdm_rec_period(100, 5900, 0, 1 / 60.0, 1 / 60.0, &h) - 0.01695) < 1e-5);
    CHECK(ofdm_rec_period(60.1, 1802, 0, 0.020, 0.020, &h) == 0 && fabs(ofdm_rec_period(60.1, 1802, 0, 1 / 30.0, 1 / 30.0, &h) - 0.03335) < 1e-5);
    CHECK(fabs(ofdm_rec_period(120, 6800, 0, 1 / 60.0, 0.020, &h) - 0.017647) < 1e-5);                   /* it changed on the way */
    /* 540p90 with the panel at 90 Hz (dev.conf panel_90): every second refresh, 22.2 ms; also after 2 s on the 20 ms of 100 Hz */
    CHECK(fabs(ofdm_rec_period(100, 4500, 0, 2 / 90.0, 2 / 90.0, &h) - 2 / 90.0) < 1e-9 && fabs(ofdm_rec_period(100, 4500, 0, 0.020, 2 / 90.0, &h) - 2 / 90.0) < 1e-9);
    CHECK(fabs(ofdm_rec_period(100, 4400, 0, 2 / 90.0, 2 / 90.0, &h) - 100 / 4400.0) < 1e-9 && ofdm_rec_period(95, 4500, 0, 2 / 90.0, 2 / 90.0, &h) == 0);

    strcpy(g_dir, "/tmp/rec-times-XXXXXX");
    CHECK(mkdtemp(g_dir) != NULL);
    g_dcim = g_dir;
    char p[160];
    snprintf(p, sizeof p, "%s/101MEDIA", g_dir); mkdir(p, 0700);
    g_now.tv_sec = 5000;
    movie("101MEDIA/DJI_0100.MOV", 100, 2, 4000);

    /* ---- 800 frames, 18 s in DJI's file, in 17 s ---- */
    take("101MEDIA/DJI_0101.MOV", 17, 2);
    steps(1, 1, 0);
    CHECK(secs("101MEDIA/DJI_0101.MOV") == 18.0 && !g_opens);          /* DJI may still be at it */
    steps(0.5, 1, 0);
    CHECK(fabs(secs("101MEDIA/DJI_0101.MOV") - 16.8) < 0.1 && !F.armed);
    CHECK(secs("101MEDIA/DJI_0100.MOV") == 18.0);                      /* the one before is not touched */
    const double was = secs("101MEDIA/DJI_0101.MOV");

    /* ---- the next, at once; the first is not touched again ---- */
    take("101MEDIA/DJI_0102.MOV", 17, 2); steps(2, 1, 0);
    CHECK(fabs(secs("101MEDIA/DJI_0102.MOV") - 16.8) < 0.1 && secs("101MEDIA/DJI_0101.MOV") == was);

    /* ---- switched off ---- */
    g_set = "0"; take("101MEDIA/DJI_0103.MOV", 17, 2); steps(2, 1, 0); g_set = "1";
    CHECK(secs("101MEDIA/DJI_0103.MOV") == 18.0 && !F.armed);

    /* ---- split in two by DJI, which also stops it: a full card ---- */
    ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(1, 0, 0);
    const long c = g_now.tv_sec;
    steps(40, 0, 1);
    movie("101MEDIA/DJI_0104.MOV", 100, 2, c); movie("101MEDIA/DJI_0105.MOV", 100, 4, c + 17);
    steps(2, 1, 0);
    const double a = secs("101MEDIA/DJI_0104.MOV"), b = secs("101MEDIA/DJI_0105.MOV");
    CHECK(fabs(a + b - 39.8) < 0.5 && fabs(b - a - 6) < 0.01);

    /* ---- 60 a second on a grid of 50: 18 s in the file, 13.5 s really; the next one is back at 50 ---- */
    ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(1, 0, 0);
    const long c6 = g_now.tv_sec;
    ofdm_times_slot(1 / 60.0); steps(13.5, 0, 1); ofdm_times_stopped(); ofdm_times_slot(0.020); steps(0.5, 0, 0);
    movie("101MEDIA/DJI_0107.MOV", 100, 2, c6); steps(2, 1, 0);
    CHECK(fabs(secs("101MEDIA/DJI_0107.MOV") - 13.3) < 0.1);
    take("101MEDIA/DJI_0108.MOV", 17, 2); steps(2, 1, 0);
    CHECK(fabs(secs("101MEDIA/DJI_0108.MOV") - 16.8) < 0.1);

    /* ---- 5 s at 50 and 10 at 30 a second: kept as it is; half a second of the other does not count ---- */
    for (int i = 0; i < 2; i++) {
        char f[32];
        snprintf(f, sizeof f, "101MEDIA/DJI_%04d.MOV", 109 + i);
        ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(1, 0, 0);
        const long c = g_now.tv_sec;
        for (int r = 0; r < 60; r++) { ofdm_times_slot(r < (i ? 2 : 20) ? 0.020 : 1 / 30.0); steps(0.25, 0, 1); }
        ofdm_times_stopped(); steps(0.5, 0, 0);
        movie(f, 50, 2, c); const double was = secs(f); steps(2, 1, 0);
        CHECK(i ? fabs(secs(f) - 14.8) < 0.2 : secs(f) == was);
    }

    /* ---- never began; its file never comes (torn); a new one begins first; too short ---- */
    ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(21, 1, 0); CHECK(!F.armed);
    ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(2, 0, 1); ofdm_times_stopped(); steps(22, 1, 0); CHECK(!F.armed && strstr(g_log, "no file of it"));
    ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(2, 0, 1); ofdm_times_stopped(); steps(0.5, 1, 0); steps(1, 0, 1);
    CHECK(!F.armed && strstr(g_log, "a new one began"));
    steps(2, 1, 0);
    ofdm_times_began(now_ns(CLOCK_MONOTONIC)); steps(2, 0, 1); movie("101MEDIA/DJI_0111.MOV", 10, 2, g_now.tv_sec - 2); ofdm_times_stopped(); steps(2, 1, 0);
    CHECK(secs("101MEDIA/DJI_0111.MOV") == 1.8 && !F.armed);

    snprintf(p, sizeof p, "rm -r '%s'", g_dir);
    CHECK(system(p) == 0);
    puts(fails ? g_log : "rec_times: all passed");
    return fails != 0;
}
