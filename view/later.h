// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * Small files and log lines written on a dedicated low-priority thread so flash
 * stalls never delay the real-time radio or decoder threads.
 */
#ifndef TG_OFDM_LATER_H
#define TG_OFDM_LATER_H
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

enum { LATER_STATUS, LATER_LOG, LATER_LOG2 /* after LATER_LOG */, LATER_READ, LATER_RATES, LATER_N };

static struct {
    sem_t sem;
    pthread_t th;
    int running, quit;
    struct { int full, append; void (*call)(void); char path[300], text[2600]; } f[LATER_N];
} g_later;

#define LATER_APPEND_MAX (2 << 20)

static void later_write(const char *path, const char *text, int append) {
    char tmp[sizeof g_later.f[0].path + 4];
    if (!path[0]) { fputs(text, stderr); return; }
    if (append) {
        int fd = open(path, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
        if (fd < 0) return;
        struct stat st;
        if (fstat(fd, &st) < 0) { close(fd); return; }
        if (st.st_size > LATER_APPEND_MAX) {
            snprintf(tmp, sizeof tmp, "%s.1", path);
            if (rename(path, tmp) < 0) { close(fd); return; }
            close(fd);
            fd = open(path, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
            if (fd < 0) return;
        }
        FILE *f = fdopen(fd, "a");
        if (f) { fputs(text, f); fclose(f); }
        else close(fd);
        return;
    }
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    const int good = fputs(text, f) >= 0;
    if (fclose(f) == 0 && good) rename(tmp, path);
}

static void *later_run(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "oo_later");
    for (int quit = 0; !quit;) {
        while (sem_wait(&g_later.sem) != 0) { }
        quit = __atomic_load_n(&g_later.quit, __ATOMIC_ACQUIRE);
        for (int i = 0; i < LATER_N; i++) {
            if (!__atomic_load_n(&g_later.f[i].full, __ATOMIC_ACQUIRE)) continue;
            if (g_later.f[i].call) g_later.f[i].call();
            else later_write(g_later.f[i].path, g_later.f[i].text, g_later.f[i].append);
            __atomic_store_n(&g_later.f[i].full, 0, __ATOMIC_RELEASE);
        }
    }
    return NULL;
}

/* Call before raising the caller's thread priority so this writer inherits SCHED_OTHER. */
static int later_start(void) {
    if (g_later.running) return 0;
    __atomic_store_n(&g_later.quit, 0, __ATOMIC_RELAXED);
    if (sem_init(&g_later.sem, 0, 0) != 0 || pthread_create(&g_later.th, NULL, later_run, NULL) != 0) return -1;
    g_later.running = 1;
    return 0;
}

/* Non-blocking submit: returns 1 if queued, 0 if previous write in slot i is still pending. */
static int later_to(int i, const char *path, const char *text, int append) {
    if (!g_later.running || i < 0 || i >= LATER_N) return 0;
    if (__atomic_load_n(&g_later.f[i].full, __ATOMIC_ACQUIRE)) return 0;
    g_later.f[i].append = append;
    g_later.f[i].call = NULL;
    snprintf(g_later.f[i].path, sizeof g_later.f[i].path, "%s", path);
    snprintf(g_later.f[i].text, sizeof g_later.f[i].text, "%s", text);
    __atomic_store_n(&g_later.f[i].full, 1, __ATOMIC_RELEASE);
    sem_post(&g_later.sem);
    return 1;
}

static int later(int i, const char *path, const char *text) { return later_to(i, path, text, 0); }

static void later_stop(void) {
    if (!g_later.running) return;
    __atomic_store_n(&g_later.quit, 1, __ATOMIC_RELEASE);
    sem_post(&g_later.sem);
    pthread_join(g_later.th, NULL);
    sem_destroy(&g_later.sem);
    g_later.running = 0;
}
#endif /* TG_OFDM_LATER_H */
