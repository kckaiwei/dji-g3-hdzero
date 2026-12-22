// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * The OpenOFDM reception HUD over the video picture: active antenna, channel, signal level,
 * link quality (EVM / lock), mode tag, and goggles battery, rendered by g3_analog_hud.h and
 * published via core.display's overlay card (run/display/overlay).
 */
#ifndef OFDM_OVERLAY_HUD_H
#define OFDM_OVERLAY_HUD_H

#include "g3_analog_hud.h"
#include "radio.h"
#include "hud_warn.h"
#include "settings.h"
#include "tg_popup.h"

#define HUD_DB_NONE (-1000)     /* no level measured: shown as "--", not as a number */

typedef struct {
    unsigned ants;          /* active antenna bit: 1u << ant (0=R0, 1=R1, 2=A2, 3=A3) */
    uint32_t ant_pwr[4];    /* live RXDFE_POWER(0..3) & 0xffffff */
    int locked;             /* 1 when OFDM locked */
    int video;              /* 1 when receiving live frames */
    int signal_db;          /* RF level est_dbm(peak, gain_db), or HUD_DB_NONE */
    int evm_db_x10;         /* OFDM EVM * 10 (e.g. -230 for -23.0 dB) */
    char channel[8];        /* e.g. "R1" */
    char mode_tag[8];       /* "720P", "540P", "1080", or "OFDM" */
    int batt_pct;           /* 0..100 or -1 */
    int batt_charging;      /* 0 or 1 */
    int armed, rec_switch;  /* warn_in_t (hud_warn.h) */
    int lost;               /* 1: no new picture for WARN_LOST_US (SIGNAL LOST, with the warnings) */
    int held, held_s;       /* 1: the last picture is held (hold.h), for held_s seconds: SIGNAL LOST · N S, also without warnings */
} hud_in_t;

#define HUD_BATTERY_MISSED 7
typedef struct { int pct, charging, missed; long at; } hud_battery_t;
#define HUD_BATTERY_NONE ((hud_battery_t){ -1, 0, 0, -1 })

int  hud_battery_read(const char *path, int *soc, int *charging, long *at);
void hud_battery_look(hud_battery_t *b, const char *path);
int  hud_battery_known(void);

typedef struct { int db, evm10, ant_db[4]; } hud_shown_t;
void hud_params(const hud_in_t *in, const ofdm_settings_t *set, hud_shown_t *shown, g3h_params_t *out);

typedef struct { char path[256]; tg_popup_hdr *map; size_t len; } hud_out_t;
int  hud_publish(hud_out_t *o, const hud_card_t *c);

typedef void (*hud_sample_fn)(hud_in_t *in);
typedef void (*hud_settings_fn)(const ofdm_settings_t *set);

/* A short note in the HUD for 2 s (HUD_TOAST_US), e.g. "R5 \xc2\xb7 5806 MHz" after a change of channel: in front of the
 * warnings, in capitals. Any thread, does not block for long and draws nothing itself: the HUD's thread does, within 200 ms.
 * A new note replaces the one shown; NULL or "" takes it away. Shown only while the HUD runs (hud_start). */
void hud_toast(const char *text);
/* The setting ui_mode is "Advanced" (else Simple, also when it is not there): numbers for the expert on the status page.
 * hud_ui_read reads it now; the HUD's thread reads it again every second. */
int  hud_ui_advanced(void);
void hud_ui_read(const char *config);

void hud_start(hud_sample_fn sample, const char *config, hud_settings_fn on_settings);
void hud_stop(void);

#endif /* OFDM_OVERLAY_HUD_H */
