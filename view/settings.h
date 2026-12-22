// SPDX-License-Identifier: AGPL-3.0-or-later
/* Live OpenOFDM settings from mod.json's config (TG_PATH_CONFIG/open_ofdm.conf), and the development switches of
 * data/open_ofdm/dev.conf (dev_conf.h), which are not in the menu. */
#ifndef OFDM_SETTINGS_H
#define OFDM_SETTINGS_H

#define OFDM_SETTINGS_FILE "open_ofdm.conf"
/* "DSP 4 antennas", our firmware: the LO 105 kHz below the channel (3.98 carriers of 26.37 kHz), so the receiver's DC
 * and the spur around it at +45 dB sit at carrier -5 instead of -1, near the middle of the carriers that never carry data
 * (-11..+3): 9 carriers from the first data carrier above instead of 5, 7 from the one below instead of 11
 * (test/lo_offset_test.c). dev.conf lo_offset=0 puts it back, -79 puts it in the very middle (view/load.h). */
#define OFDM_LO_OFFSET_4ANT 0            /* -105: spur 4 carriers further out; default once flown */

enum { OFDM_ENGINE_E3T, OFDM_ENGINE_DSP /* 2 antennas */, OFDM_ENGINE_DSP4 /* 4 antennas */,
       OFDM_ENGINE_DSP4U /* 4 antennas, earlynerd's firmware of 67d9f44 unchanged (ant4u/) */ };

typedef struct {
    int engine;     /* OFDM_ENGINE_*: where the signal is demodulated; read once, at the start */
    int osd;        /* 1 = show Betaflight MSP DisplayPort OSD */
    int hud_side;   /* G3H_SIDE_*: 0=Off, 1=Left, 2=Right, 3=Center */
    int hud_vpos;   /* G3H_VPOS_*: 0=Bottom, 1=Middle, 2=Top */
    int hud_size;   /* G3H_SIZE_*: 0=Small, 1=Medium, 2=Large, 3=Extra large */
    int diversity;  /* 1 = Quad (4 antennas), 0 = Single (strongest) */
    int aspect;     /* 0 = 16:9 fullscreen (stretched to 1920x1080), 1 = native 1:1 */
    int early;      /* 1 = pictures go to the display while their last rows are still being written */
    int match;      /* 1 = the panel refreshes at the camera's rate (genlock.h) */
    int direct;     /* 1 = rows are written into the picture that is on the panel */
    int lost;       /* 1 = SIGNAL LOST on the last picture after 0.3 s, and only a whole picture ends it */
    int hold;       /* "On signal loss" (hold.h): seconds the last picture stays before the status page; 0 at once, -1 always */
    int panel_rows; /* with match: the panel reads its rows faster than they come (gl_timing_rows) */
    int match_first; /* with match: the panel is set before the pictures are shown and the recorder starts (panel_first.h) */
    int video_mode; /* 0 Auto (what the VTX says), 1 720p60, 2 1080p30, 3 540p90: decoded so until the VTX names another */
    int panel_90;   /* with match: 540p90 too gets the camera's rate, 90 Hz (gl_can); never tried on the goggles, dev.conf only */
    int osd_font;   /* OSD_FONT_* (osd_font.h): 1 = Betaflight's symbols, 2 = its letters too */
    int warnings;   /* WARNINGS_* (hud_warn.h) */
    int rec_switch; /* 1 = the OSD's "&0".."&9" is the pilot's record switch (always, but dev.conf rec_switch=0) */
    int recording;  /* OFDM_REC_* (rec_mode.h): what the Record button and the switch start */
    int rec_start;  /* OFDM_REC_START_*: also once by itself as soon as the picture is there */
    int cells;      /* 0 = off, else a recording is also, or only, made as it was received (cells_rec.h); of recording */
    int c2d;        /* strips that the goggles' 2D unit stretches the picture in (c2d.h), 0 = the processor does it */
    int hide;       /* 1 = badly received blocks are drawn softer, from this picture alone */
    int conceal;    /* 1 = single broken blocks are replaced by what is around them or was there before (ofdm_conceal.h);
                     * 2 = and rows with many doubts by the picture before, whole ("Hide rows") */
    int doubt_cells;/* 1 = with conceal 1, "Hide (cells)": DSP 4 antennas also sends the slicer's doubt of every carrier
                     * (ap_ofdm4fd2/4sd2 + dsp_rpc4d), Hide judges a block by them (OFDM_CONCEAL_CELLS) */
    int rx;         /* OFDM_RX_* (ofdm_rx.h): 0 = as flown, 1 = v3, 2 = v4 */
    int dc_frame;   /* 1 = the DC is taken off each radio frame by its own mean (not with the receiver as flown) */
    int pair;       /* 1 = two sums of the antennas, made one per carrier (ofdm_pair.h); with v4 only */
    int ant_fast;   /* 1 = with v4: the four antennas' weights anew every radio frame, not every 2nd */
    int look_short; /* 1 = with v4: 11 symbols looked ahead instead of 15, for less latency (ofdm_frontend_set_look) */
    int follow;     /* 1 = DSP with 4 antennas: our firmware, whose weights follow (ant4/README.md); 0 = upstream's */
    int follow_fast; /* with follow: the CP image whose forecast fits itself to the motion */
    int rx_log;     /* with follow or steady: the AP image that tells its state in the stream, for the log (rxlog.h) */
    int steady;     /* follows too: the symbols wait 0.47 ms on the radio chip for weights of their own time; 2: 0.31 ms */
    int follow_fix; /* with follow or steady: the AP image that corrects each bank by its own pilots after combining */
    int watch_storm; /* dev.conf watch_storm=1: dsp_watch.h starts the stream anew in a restart storm too */
    int fly_keep;    /* dev.conf fly_keep=1: ofdm_dsp_set_fly_keep */
    int soft_reacq;  /* dev.conf soft_reacq=1: the watchdog has the radio search anew in the running stream first (reacq.h) */
    int agc_max;     /* dev.conf agc_max=43: the 4-antenna AGC goes no higher (0: its own top, 45 dB) */
    int lo_offset;   /* dev.conf lo_offset=-105: DSP 4 antennas (ours), the LO this many kHz from the channel (view/load.h) */
    int carrier_marks; /* dev.conf carrier_marks=0 turns it off: ofdm_dsp_set_carrier_marks (bad_carriers.h) */
    int hide_odd;   /* dev.conf hide_odd=1: Hide raises a row's doubt by its impossibly coded blocks (ofdm_conceal.h odd_rows) */
    int testmode;   /* dev.conf testmode=1: "What do these do?" also offers Next test and Restart tests */
    int dev;        /* 1 = dev.conf was there */
    int read;       /* 1 = the file was there; else all of this is defaults */
} ofdm_settings_t;

/* Where dev.conf is read: OFDM_DEV_PATH, NULL for none (the host tests set their own) */
extern const char *ofdm_settings_dev_path;
/* The menu's file at path, then dev.conf over it. The menu's engine "DSP (recommended)" is DSP 4 antennas whose weights
 * follow, faster (the old "DSP 4 antennas" and the other DSP engines of before read as it); only dev.conf picks the
 * others. With E3T, Glitch cleanup's Hide and Hide rows soften instead (E3T could not be flown with them). */
void ofdm_settings_read(const char *path, ofdm_settings_t *s);
/* The engine to start: the command line's (OFDM_ENGINE_*, -1: not given) before the settings'; raw_bw: --bw was given,
 * which only the raw stream of E3T has. */
int ofdm_engine_pick(int cli, int raw_bw, const ofdm_settings_t *s);
/* DSP 4 antennas with our firmware: the AP and CP images in assets/ that belong together for these settings; 0 and both NULL
 * when nothing follows, which is upstream's pair. Steadier picture in motion follows by itself and has a CP image of its own,
 * so Faster weights that follow do nothing with it. */
int ofdm_dsp4_images(const ofdm_settings_t *s, const char **ap, const char **cp);
/* 1: ofdm_dsp4_images gives the images with the slicer's doubts, which want dsp_rpc4d.bin */
int ofdm_dsp4_doubts(const ofdm_settings_t *s);

#endif /* OFDM_SETTINGS_H */
