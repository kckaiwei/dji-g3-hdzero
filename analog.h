/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef OFDM_ANALOG_H
#define OFDM_ANALOG_H

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>
#include "tg_open_ofdm_contract.h"

/* If Analog dies or stock restoration fails, its boot ID stays in "radio"
 * for recovery. An earlier boot's marker has no bearing on this one. */
static inline int ofdm_analog_owner(int dir)
{
    char mark[64], boot[64];
    int fd = openat(dir, TG_OPEN_OFDM_ANALOG_RADIO, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT ? 0 : -1;
    const ssize_t n = read(fd, mark, sizeof mark);
    close(fd);
    if (n <= 0) return -1;
    fd = open(TG_OPEN_OFDM_BOOT_ID, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    const ssize_t k = read(fd, boot, sizeof boot);
    close(fd);
    return n == k ? !memcmp(mark, boot, (size_t)n) : -1;
}

/* 0 free, 1 held or awaiting recovery, -1 unknown. Analog holds the
 * exclusive lock until its stock radio restart finishes. */
static inline int ofdm_analog_state(const char *dir)
{
    const int d = open(dir, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (d < 0) return errno == ENOENT ? 0 : -1;
    const int fd = openat(d, TG_OPEN_OFDM_ANALOG_LOCK, O_RDONLY | O_CLOEXEC);
    int state = 0;
    if (fd < 0) {
        if (errno != ENOENT) state = -1;
    } else if (flock(fd, LOCK_SH | LOCK_NB) < 0) {
        state = errno == EWOULDBLOCK ? 1 : -1;
    }
    if (!state) state = ofdm_analog_owner(d);
    if (fd >= 0) close(fd);
    close(d);
    return state;
}
#endif
