/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "cells_rec.h"
#include "cells_file.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>
#ifndef O_DIRECT
#define O_DIRECT 0
#endif

#define CARD     "/mnt/media_rw/sdcard0"
#define RING     (12u << 20)            /* 73 pictures of 720p60 (1.2 s), 122 of 540p90 (1.4 s): how long the card may stand still */
#define CHUNK    (1u << 20)
#define PART     3900000000ull          /* bytes a file: FAT32 ends at 4 GiB */
#define FREE_MIN (300ull << 20)         /* bytes left for DJI's recorder */
#define SYNC_US  2000000u               /* a battery pulled in flight costs no more than this */
#ifndef CARD_WAIT_MS
#define CARD_WAIT_MS 5000u              /* for a card that is not mounted yet (vold, after a USB host let it go, 2026-12-22) */
#endif
#define CARD_LOOK_MS 250u
#define USB_LUN  "/sys/kernel/config/usb_gadget/g1/functions/mass_storage.0/lun.0/file"   /* the card, lent to a computer */

static struct {
    uint8_t  *ring;                     /* made at the first start, kept until the viewer ends */
    uint64_t  head, tail;               /* bytes ever in (decoder's thread) and out (writer): atomic */
    int       on;                       /* atomic: pictures are taken */
    int       packing;                  /* atomic: one is being packed right now */
    int       want, busy;               /* the writer shall run; it does (atomic) */
    int       any_disk;
    uint64_t  no_card_at;               /* atomic: when a recording ended for want of a card, 0: it did not (cells_rec_no_card) */
    char      dir[200], wish[256];
    uint32_t  seq;                      /* the decoder's thread only */
    uint32_t  pictures, lost, write_max;
    uint64_t  bytes, pack_us, cpu_us;
} C;

static uint64_t clock_us(clockid_t c) {
    struct timespec t;
    clock_gettime(c, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static pthread_mutex_t meta_mu = PTHREAD_MUTEX_INITIALIZER;
static cells_meta_t g_meta = { -1, -1, "" };

void cells_rec_meta(int marks, int engine, const char *image) {
    pthread_mutex_lock(&meta_mu);
    if (marks != -2) g_meta.marks = marks;
    if (engine != -2) g_meta.engine = engine;
    if (image) { strncpy(g_meta.image, image, sizeof g_meta.image - 1u); g_meta.image[sizeof g_meta.image - 1u] = 0; }
    pthread_mutex_unlock(&meta_mu);
}

/* ---- the decoder's thread ---- */
static void pack(const uint8_t *cells, size_t n, const ofdm_mode_t *mode, const ofdm_osd_t *osd) {
    const uint64_t t = clock_us(CLOCK_MONOTONIC);
    const int cols = osd && osd->cols > 0 && osd->cols <= OFDM_OSD_COLS ? osd->cols : 0;
    const int rows = cols && osd->rows > 0 && osd->rows <= OFDM_OSD_ROWS ? osd->rows : 0;
    const uint32_t room = cells_room(mode, cols * rows), seq = C.seq++;
    uint64_t head = __atomic_load_n(&C.head, __ATOMIC_RELAXED);
    const uint64_t used = head - __atomic_load_n(&C.tail, __ATOMIC_ACQUIRE);
    uint32_t at = (uint32_t)(head % RING), skip = RING - at < room ? RING - at : 0u;
    if (used + skip + room > RING) { __atomic_fetch_add(&C.lost, 1u, __ATOMIC_RELAXED); return; }
    if (skip) {
        cells_rec_t *s = (cells_rec_t *)(void *)(C.ring + at);
        s->magic = CELLS_MAGIC; s->kind = CELLS_SKIP; s->size = skip;
        head += skip;
        at = 0;
    }
    cells_meta_t meta;
    pthread_mutex_lock(&meta_mu);
    meta = g_meta;
    pthread_mutex_unlock(&meta_mu);
    head += cells_put(C.ring + at, mode, cells, n, rows ? &osd->cell[0][0] : NULL, OFDM_OSD_COLS, cols, rows, seq, t,
                      clock_us(CLOCK_REALTIME), &meta);
    __atomic_store_n(&C.head, head, __ATOMIC_RELEASE);
    __atomic_fetch_add(&C.pictures, 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&C.pack_us, clock_us(CLOCK_MONOTONIC) - t, __ATOMIC_RELAXED);
}

void cells_rec_picture(const uint8_t *cells, size_t n, const ofdm_mode_t *mode, const ofdm_osd_t *osd) {
    if (!__atomic_load_n(&C.on, __ATOMIC_RELAXED)) return;
    __atomic_store_n(&C.packing, 1, __ATOMIC_SEQ_CST);         /* first this, then "on" again: see off() */
    if (__atomic_load_n(&C.on, __ATOMIC_SEQ_CST)) pack(cells, n, mode, osd);
    __atomic_store_n(&C.packing, 0, __ATOMIC_RELEASE);
}

/* ---- the writer ---- */
/* The folder is on a card of its own: without one the path is the goggles' memory */
static int card_there(const char *card) {
    struct stat a, b;
    char up[220];
    snprintf(up, sizeof up, "%s/..", card);
    return stat(card, &a) == 0 && stat(up, &b) == 0 && a.st_dev != b.st_dev;
}

static int (*g_card_there)(const char *) = card_there;     /* host tests put theirs */
static const char *g_usb_lun = USB_LUN;

/* The card is exported to a computer over USB (vold unmounts it from the goggles meanwhile: tinkerglass'
 * docs/architecture.md, "The SD card behaves as in stock"): a
 * hint for the log only, as the path is the usual configfs one and was not seen on the goggles */
static int card_on_usb(void) {
    char b[8] = "";
    const int fd = open(g_usb_lun, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    const ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    return n > 0 && b[0] != '\n';
}

/* The card, waited for up to CARD_WAIT_MS while the recording is still wanted: 1 there, 0 not, -1 no longer wanted */
static int card_wait(void) {
    if (C.any_disk || g_card_there(CARD)) return 1;
    fprintf(stderr, "open_ofdm: lossless recording: no SD card yet, waiting up to %.0f s%s\n", CARD_WAIT_MS / 1000.0,
            card_on_usb() ? " (it is lent to a computer over USB)" : "");
    for (unsigned waited = 0; waited < CARD_WAIT_MS; waited += CARD_LOOK_MS) {
        usleep(CARD_LOOK_MS * 1000u);
        if (!__atomic_load_n(&C.want, __ATOMIC_ACQUIRE)) return -1;
        if (g_card_there(CARD)) {
            fprintf(stderr, "open_ofdm: lossless recording: the SD card is there after %.2f s\n", (waited + CARD_LOOK_MS) / 1000.0);
            return 1;
        }
    }
    return 0;
}

static int room_left(const char *dir) {
    struct statvfs v;
    return statvfs(dir, &v) == 0 && (uint64_t)v.f_bavail * v.f_frsize > FREE_MIN;
}

static int next_number(const char *dir) {
    int max = 0, k;
    DIR *d = opendir(dir);
    struct dirent *e;
    while (d && (e = readdir(d))) if (sscanf(e->d_name, "OFDM_%d", &k) == 1 && k > max) max = k;
    if (d) closedir(d);
    return max + 1;
}

static int open_part(int number, int part) {
    char name[300];
    if (part > 1) snprintf(name, sizeof name, "%s/OFDM_%04d_%d.cells", C.dir, number, part);
    else snprintf(name, sizeof name, "%s/OFDM_%04d.cells", C.dir, number);
    int fd = open(name, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_DIRECT, 0644);
    if (fd < 0 && errno == EINVAL) fd = open(name, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    fprintf(stderr, "open_ofdm: lossless recording: %s%s%s\n", name, fd < 0 ? ": " : "", fd < 0 ? strerror(errno) : "");
    return fd;
}

static int write_all(int fd, const uint8_t *p, size_t n) {
    while (n) {
        const ssize_t r = write(fd, p, n);
        if (r < 0 && errno == EINTR) continue;
#if O_DIRECT
        if (r < 0 && errno == EINVAL) {                        /* this file system cannot */
            const int fl = fcntl(fd, F_GETFL);
            if (fl >= 0 && (fl & O_DIRECT) && fcntl(fd, F_SETFL, fl & ~O_DIRECT) == 0) continue;
            errno = EINVAL;
        }
#endif
        if (r <= 0) { if (!r) errno = ENOSPC; return -1; }
        p += r; n -= (size_t)r;
    }
    return 0;
}

/* Whole records, at most CHUNK or one, in one piece; 0: nothing there */
static size_t chunk(const uint8_t **p) {
    uint64_t tail = C.tail;
    const uint64_t head = __atomic_load_n(&C.head, __ATOMIC_ACQUIRE);
    size_t n = 0;
    while (tail + n < head) {
        const uint32_t at = (uint32_t)((tail + n) % RING);
        const cells_rec_t *h = (const cells_rec_t *)(const void *)(C.ring + at);
        if (n && (!at || h->kind == CELLS_SKIP || n + h->size > CHUNK)) break;
        if (h->kind == CELLS_SKIP) {
            tail += h->size;
            __atomic_store_n(&C.tail, tail, __ATOMIC_RELEASE);
            continue;
        }
        n += h->size;
    }
    *p = C.ring + tail % RING;
    return n;
}

/* No picture is taken any more, and none is still being packed, however long the decoder was kept from it */
static void off(void) {
    __atomic_store_n(&C.on, 0, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&C.packing, __ATOMIC_SEQ_CST)) usleep(1000);
}

static void *writer_fn(void *arg) {
    (void)arg;
#if defined(__linux__)
    cpu_set_t all;
    CPU_ZERO(&all);
    for (int c = 0; c < CPU_SETSIZE; c++) CPU_SET(c, &all);
    sched_setaffinity(0, sizeof all, &all);                    /* the receiver's loop is bound to a core */
    const struct sched_param sp = { 0 };
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    setpriority(PRIO_PROCESS, 0, 0);                           /* no nicer than the goggles' own programs */
#endif
    const uint64_t c0 = clock_us(CLOCK_THREAD_CPUTIME_ID);
    const char *why = NULL;
    int fd = -1, part = 1, number = 0;
    uint64_t in_part = 0, synced = 0;
    __atomic_store_n(&C.pictures, 0u, __ATOMIC_RELAXED);       /* also for one that cannot begin: its line in the log */
    __atomic_store_n(&C.lost, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&C.write_max, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&C.bytes, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&C.pack_us, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&C.cpu_us, 0u, __ATOMIC_RELAXED);
    const int card = card_wait();
    if (card < 0) why = "stopped before the SD card was there";
    else if (!card) {
        why = card_on_usb() ? "no SD card (it is lent to a computer over USB)" : "no SD card";
        __atomic_store_n(&C.no_card_at, clock_us(CLOCK_MONOTONIC), __ATOMIC_RELEASE);
    }
    if (!why && mkdir(C.dir, 0755) < 0 && errno != EEXIST) why = strerror(errno);
    if (!why && !room_left(C.dir)) why = "the card is full";
    if (!why && !C.ring) {
        uint8_t *r = mmap(NULL, RING, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (r == MAP_FAILED) why = "no memory";
        else { memset(r, 1, RING); C.ring = r; }               /* its pages are here before the decoder needs them */
    }
    if (!why && (fd = open_part(number = next_number(C.dir), part)) < 0) why = "no file";
    if (!why) {
        C.tail = C.head;
        synced = clock_us(CLOCK_MONOTONIC);
        __atomic_store_n(&C.on, 1, __ATOMIC_RELEASE);
    }
    for (int last = 0; !why;) {
        if (!last && !__atomic_load_n(&C.want, __ATOMIC_ACQUIRE)) {
            off();
            last = 1;
        }
        const uint8_t *p;
        const size_t n = chunk(&p);
        if (!n && last) break;
        if (n) {
            if (in_part + n > PART) {
                const int bad = fsync(fd) < 0 ? errno : 0;
                close(fd);
                fd = -1;
                if (bad) { why = strerror(bad); break; }
                in_part = 0;
                if ((fd = open_part(number, ++part)) < 0) { why = "no next file"; break; }
            }
            const uint64_t t = clock_us(CLOCK_MONOTONIC);
            if (write_all(fd, p, n) < 0) { why = strerror(errno); break; }
            const uint32_t took = (uint32_t)(clock_us(CLOCK_MONOTONIC) - t);
            if (took > C.write_max) __atomic_store_n(&C.write_max, took, __ATOMIC_RELAXED);
            in_part += n;
            __atomic_fetch_add(&C.bytes, n, __ATOMIC_RELAXED);
            __atomic_store_n(&C.tail, C.tail + n, __ATOMIC_RELEASE);
        }
        const uint64_t now = clock_us(CLOCK_MONOTONIC);
        if (now - synced >= SYNC_US) {                         /* the directory's entry gets the file's length only now */
            if (fsync(fd) < 0) { why = strerror(errno); break; }
            synced = clock_us(CLOCK_MONOTONIC);
#if defined(__linux__)
            posix_fadvise(fd, 0, 0, POSIX_FADV_DONTNEED);      /* where O_DIRECT went through the cache: memory is short */
#endif
            if (!room_left(C.dir)) why = "the card is full";
            __atomic_store_n(&C.cpu_us, clock_us(CLOCK_THREAD_CPUTIME_ID) - c0, __ATOMIC_RELAXED);
        }
        if (!last && n < CHUNK / 2) usleep(50000);
    }
    off();
    if (fd >= 0) {
        if (fsync(fd) < 0 && !why) why = strerror(errno);
        close(fd);
    }
    __atomic_store_n(&C.cpu_us, clock_us(CLOCK_THREAD_CPUTIME_ID) - c0, __ATOMIC_RELAXED);
    if (why && C.wish[0]) unlink(C.wish);                      /* so nobody thinks it records */
    fprintf(stderr, "open_ofdm: lossless recording ended%s%s: %u pictures, %u lost, %.0f MB, longest write %.0f ms, "
            "packing %.2f ms and writing %.2f ms of CPU a picture\n", why ? ": " : "", why ? why : "", C.pictures, C.lost,
            (double)C.bytes * 1e-6, C.write_max * 1e-3, C.pictures ? (double)C.pack_us * 1e-3 / C.pictures : 0.0,
            C.pictures ? (double)C.cpu_us * 1e-3 / C.pictures : 0.0);
    __atomic_store_n(&C.busy, 0, __ATOMIC_RELEASE);
    return NULL;
}

/* ---- */
int cells_rec_begin(const char *dir, int any_disk) {
    if (__atomic_load_n(&C.busy, __ATOMIC_ACQUIRE)) return -1; /* still writing the last one */
    __atomic_store_n(&C.no_card_at, 0u, __ATOMIC_RELEASE);
    snprintf(C.dir, sizeof C.dir, "%s", dir ? dir : CARD "/OpenOFDM");
    C.any_disk = any_disk;
    __atomic_store_n(&C.want, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&C.busy, 1, __ATOMIC_RELEASE);
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);  /* a card can hang: nobody waits for this thread */
    const int r = pthread_create(&th, &a, writer_fn, NULL);
    pthread_attr_destroy(&a);
    if (r) __atomic_store_n(&C.busy, 0, __ATOMIC_RELEASE);
    return r ? -1 : 0;
}

void cells_rec_end(void) { __atomic_store_n(&C.want, 0, __ATOMIC_RELEASE); }

void cells_rec_poll(const char *wish, int on) {
    static int was;                     /* begun for the wish that is there: one that failed is not tried again */
    if (!on && !was) return;
    const int want = on && access(wish, F_OK) == 0;
    if (want == was) return;
    if (want) {
        snprintf(C.wish, sizeof C.wish, "%s", wish);
        if (cells_rec_begin(NULL, 0) < 0) return;              /* next time */
    } else {
        cells_rec_end();
        if (!on) unlink(wish);          /* turned off meanwhile: no sign that it goes on */
    }
    was = want;
}

void cells_rec_stop(void) {
    cells_rec_end();
    for (int i = 0; i < 300 && __atomic_load_n(&C.busy, __ATOMIC_ACQUIRE); i++) usleep(10000);
}

int cells_rec_no_card(uint64_t now_us) {
    const uint64_t at = __atomic_load_n(&C.no_card_at, __ATOMIC_ACQUIRE);
    return at && now_us >= at && now_us - at < CELLS_NO_CARD_US;
}

void cells_rec_stats(cells_rec_stats_t *s) {
    s->pictures = __atomic_load_n(&C.pictures, __ATOMIC_RELAXED);
    s->lost = __atomic_load_n(&C.lost, __ATOMIC_RELAXED);
    s->write_max_us = __atomic_load_n(&C.write_max, __ATOMIC_RELAXED);
    s->bytes = __atomic_load_n(&C.bytes, __ATOMIC_RELAXED);
    s->pack_us = __atomic_load_n(&C.pack_us, __ATOMIC_RELAXED);
    s->cpu_us = __atomic_load_n(&C.cpu_us, __ATOMIC_RELAXED);
    s->on = __atomic_load_n(&C.on, __ATOMIC_RELAXED);
}
