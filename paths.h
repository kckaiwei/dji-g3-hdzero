/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Where OpenOFDM's files are, on both goggles. Goggles 3: the versioned layout under TG_PATH_CURRENT, programs in
 * mods/open_ofdm/bin. Goggles N3 (flat backend): the installed version's directory comes in TG_CURRENT_DIR (from the N3
 * boot launcher, passed on to apps by core.menu), and the programs are flat /vendor/tg_open_ofdm_* files, as /data is not
 * executable there (contract.json "paths"). */
#ifndef OPEN_OFDM_PATHS_H
#define OPEN_OFDM_PATHS_H
#include <stdio.h>
#include <stdlib.h>
#include "tg_contract.h"
#include "tg_open_ofdm_contract.h"

static inline const char *ofdm_current_dir(void)
{
    const char *e = getenv("TG_CURRENT_DIR");
    return e && e[0] == '/' ? e : TG_PATH_CURRENT;
}

/* A file of the mod's own, by its path inside the mod's directory ("assets/radio_hook.bin") */
static inline const char *ofdm_file(char *out, size_t n, const char *rel)
{
    snprintf(out, n, "%s/mods/open_ofdm/%s", ofdm_current_dir(), rel);
    return out;
}

/* The receiver's program */
static inline const char *ofdm_view_bin(char *out, size_t n)
{
    return TG_PATHS_VIEW_BIN[0] == '/' ? (snprintf(out, n, "%s", TG_PATHS_VIEW_BIN), out) : ofdm_file(out, n, TG_PATHS_VIEW_BIN);
}

/* The run directory of all mods */
static inline const char *ofdm_run_root(void)
{
    const char *e = getenv("TG_RUN_ROOT");
    return e && e[0] == '/' ? e : TG_PATH_RUN;
}
#endif
