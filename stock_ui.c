/*
 * stock_ui — DJI's UI while OpenOFDM is running (Goggles 3, fw 01.00.1600).
 *
 * Hides O4 link/battery/telemetry/obstacle clutter on the stock OSD, drops O4
 * "Connecting to DJI O4 Air Unit" and "Connection failed" messages, keeps the
 * goggles awake (no screensaver), and hides DJI's goggles battery icon ONLY while
 * OpenOFDM's overlay HUD is visible with a valid battery reading.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../device/core/display/bgsupp.h"
#include "record.h"
#include "tg_sym.h"
#include "stock_ui.h"

#define EXPORT __attribute__((visibility("default")))
#define REAL(ret, name, ...) \
    static ret (*real)(__VA_ARGS__); \
    if (!real) real = (ret (*)(__VA_ARGS__))tg_sym_next(name, NULL)

/* MxNotificationNotification */
#define NOTE_KIND 0x80
#define NOTE_CODE 0x84
static int is_note(const void *n, int kind, int code)
{
    return n && *(const int32_t *)((const char *)n + NOTE_KIND) == kind &&
           *(const int32_t *)((const char *)n + NOTE_CODE) == code;
}
#define CONNECTING(n)     is_note(n, 6, 16)
#define CONNECT_FAILED(n) is_note(n, 8, 12)

typedef struct {
    unsigned long (*frames)(void);
    int (*gui_plane)(void);
    int (*gui_hidden)(void);
    int (*ui_post)(void (*fn)(void *), void *);
    int (*overlay_shown)(void);
} ofdm_display_v3_t;

typedef struct {
    void *view;
    bg_supp s;
} ofdm_bg_view;

static inline void ofdm_bgview_tick(ofdm_bg_view *v, int want, void *layer, bgsupp_get_fn get, bgsupp_set_fn set)
{
    if (v->view != layer) {
        if (v->s.suppressed && v->view) {
            v->s.suppressed = 0;
            set(v->view, v->s.saved);
        }
        v->view = layer;
        v->s = (bg_supp){ 0, 0 };
    }
    bgsupp_tick(&v->s, want, layer, get, set);
}

static const tg_host *H;
static const tg_display_api *g_display;
static const ofdm_display_v3_t *g_overlay;
static volatile int g_on, g_pending;
static void *volatile g_root;

int ofdm_stock_ui_active(void) { return __atomic_load_n(&g_on, __ATOMIC_RELAXED); }

static void (*g_set_visible)(void *, unsigned char);

EXPORT void DuNotificationViewCapsule_UpdateCaption(void *self, void *note)
{
    REAL(void, "DuNotificationViewCapsule_UpdateCaption", void *, void *);
    if (ofdm_stock_ui_active() && g_set_visible && CONNECTING(note)) {
        g_set_visible(self, 0);
        return;
    }
    if (real) real(self, note);
}

EXPORT void DuNotificationViewToast_PopUpWithNotification(void *self, void *note)
{
    REAL(void, "DuNotificationViewToast_PopUpWithNotification", void *, void *);
    if (ofdm_stock_ui_active() && CONNECT_FAILED(note)) note = NULL;
    if (real) real(self, note);
}

EXPORT int CoreRoot__DoesNeedUpdate(void *root)
{
    REAL(int, "CoreRoot__DoesNeedUpdate", void *);
    __atomic_store_n(&g_root, root, __ATOMIC_RELAXED);
    return real ? real(root) : 0;
}

/* Without an aircraft the UI hides its REC sign again and again (this and the shortcut bar's Record: the Analog mod's) */
static int g_rec;                       /* UI thread: the sign is ours */

EXPORT void DuOSDRecordIndicators_hideBothRec(void *self)
{
    REAL(void, "DuOSDRecordIndicators_hideBothRec", void *);
    if (real && !g_rec) real(self);
}

/* Record in the shortcut bar: grey and dead without an aircraft */
EXPORT int DuQuickBarRecordCaptureItem_configFrameNumber(void *self)
{
    REAL(int, "DuQuickBarRecordCaptureItem_configFrameNumber", void *);
    return ofdm_stock_ui_active() || !real ? 0 : real(self);    /* 0: white */
}

EXPORT void DuQuickBarRecordCaptureItem_OnSetActive(void *self, unsigned char active)
{
    REAL(void, "DuQuickBarRecordCaptureItem_OnSetActive", void *, unsigned char);
    if (real) real(self, ofdm_stock_ui_active() ? (unsigned char)ofdm_record_runs() : active);
}

EXPORT void DuQuickBarRecordCaptureItem_onTap(void *self, void *sender)
{
    REAL(void, "DuQuickBarRecordCaptureItem_onTap", void *, void *);
    if (ofdm_record_press(OFDM_RECORD_BY_QUICK_BAR, 0)) DuQuickBarRecordCaptureItem_OnSetActive(self, 0);
    else if (real) real(self, sender);
}

static struct {
    int (*count)(void *);
    void *(*at)(void *, int);
    int (*get_opacity)(void *);
    void (*set_opacity)(void *, int);
    void (*capsule_event)(void *, void *), (*toast_event)(void *, void *);
    void *osd, *record, *indicators, *notes, *capsule, *toast, *sd, *batt;
    void *(*auto_object)(void *, void *);
    void *idle, *idle_class;
    void (*become_busy)(void *), (*leave_busy)(void *);
    int (*idle_state)(void *), (*has_reason)(void *);
    void *(*load_str)(const void *), *rec_literals;
    void (*rec_flicker)(void *, void *, unsigned char);
    void *liveview, *liveview_class;
    unsigned (*rec_time_get)(void *);
    void (*rec_time_set)(void *, unsigned);
} U;

#define REC_OF_GOGGLES 0x5e0            /* after __vmt_DuOSDRecStateGroup */
static void show_rec(void *indicators, int rec)
{
    if (!indicators || rec == g_rec || !U.rec_flicker) return;
    g_rec = rec;
    if (rec) U.rec_flicker(indicators, U.load_str((char *)U.rec_literals + REC_OF_GOGGLES), 0);
    else DuOSDRecordIndicators_hideBothRec(indicators);
}

/* The time next to it is DJI's goggles recording time, DeviceMiscLiveview.RecordTime in seconds (flickerTopRec binds the
 * label's formatter to it, DuOSDRecordIndicators__Init). Only DJI's recorder counts it: with the lossless recording alone
 * it would stay at 0:00, so then it gets that one's time, and 0 again once it is over. With DJI's recorder running
 * (alone or both) it is left to DJI. Looked at every round, as DJI's UI may put it back to 0 (resetTimeValue). */
static int g_fed;                       /* UI thread: the time is ours */
static void rec_time(int secs)
{
    if (!U.rec_time_set || (secs < 0 && !g_fed)) return;
    void *lv = U.auto_object(U.liveview, U.liveview_class);
    if (!lv) return;
    const unsigned want = secs < 0 ? 0u : (unsigned)secs;
    if (U.rec_time_get(lv) != want) U.rec_time_set(lv, want);
    g_fed = secs >= 0;
}

static const char *const KEEP[] = {
    "__vmt_DuOSDGlassBatteryIndicator", "__vmt_DuOSDRecordAndCapture", "__vmt_DuOSDScreenRecordIcon",
    "__vmt_DuSafetyFrameSafetyFrameView", "__vmt_ViewsImage", "__vmt_DuOSDAuxiliaryLineView",
};
#define NKEEP         ((int)(sizeof KEEP / sizeof KEEP[0]))
#define ANCESTOR      0x10
#define IMAGE_OPACITY 0x8c
static void *g_keep[NKEEP], *g_group_class, *g_image_class, *g_oa_layer;
static void (*g_image_opacity)(void *, int);
#define GONE_MAX 96
static struct { void *view; int image; bg_supp s; } g_gone[GONE_MAX];
static int g_ngone;
static ofdm_bg_view g_card, g_rec_card;
static ofdm_bg_view g_batt;

static void *vmt_of(void *o) { return o ? *(void **)o : NULL; }

static void *child(void *group, void *vmt, int nth)
{
    void *found = NULL;
    int k = 0;
    for (int i = 0, n = group ? U.count(group) : 0; i < n; i++) {
        void *v = U.at(group, i);
        if (vmt_of(v) != vmt) continue;
        if (nth < 0) { if (k++) found = v; }
        else if (k++ == nth) return v;
    }
    return found;
}

static int is_a(void *o, void *cls)
{
    for (void *v = vmt_of(o); v; v = *(void **)((char *)v + ANCESTOR)) if (v == cls) return 1;
    return 0;
}
static int image_opacity(void *v) { return *(int32_t *)((char *)v + IMAGE_OPACITY); }

static void gone_tick(void *v, int on, int seen[GONE_MAX])
{
    void *cls = vmt_of(v);
    for (int k = 0; k < NKEEP; k++) if (cls == g_keep[k]) return;
    const int image = is_a(v, g_image_class);
    if (image ? !g_image_opacity : !is_a(v, g_group_class)) return;
    int i = 0;
    while (i < g_ngone && g_gone[i].view != v) i++;
    if (i == g_ngone) {
        if (!on || i == GONE_MAX) return;
        g_gone[g_ngone++] = (typeof(g_gone[0])){ v, image, { 0, 0 } };
    } else if (g_gone[i].image != image) {
        g_gone[i] = (typeof(g_gone[0])){ v, image, { 0, 0 } };
    }
    seen[i] = 1;
    if (image) bgsupp_tick(&g_gone[i].s, on, v, image_opacity, g_image_opacity);
    else bgsupp_tick(&g_gone[i].s, on, v, U.get_opacity, U.set_opacity);
}

static void gone_apply(void *root, void *osd, int on)
{
    if (!on && !g_ngone) return;
    int seen[GONE_MAX] = { 0 };
    void *oa = child(root, g_oa_layer, 0);
    for (int i = 0, n = U.count(osd); i < n; i++) gone_tick(U.at(osd, i), on, seen);
    for (int i = 0, n = oa ? U.count(oa) : 0; i < n; i++) gone_tick(U.at(oa, i), on, seen);
    if (!on) { g_ngone = 0; return; }
    for (int i = 0; i < g_ngone;) {
        if (seen[i]) i++;
        else { g_gone[i] = g_gone[--g_ngone]; seen[i] = seen[g_ngone]; }
    }
}

enum { ACTIVE = 0, SCREENSAVER = 1, BUSY = 3, AWAY = 4 };
static void stay_awake(int on)
{
    static int held;
    if ((!on && !held) || !U.become_busy || !U.auto_object) return;
    void *idle = U.auto_object(U.idle, U.idle_class);
    if (!idle) return;
    const int state = U.idle_state(idle);
    if (on && (state == ACTIVE || state == SCREENSAVER || state == AWAY)) {
        if (state == SCREENSAVER) TG_LOG(H, TG_INFO, "screensaver closed");
        U.become_busy(idle);
    }
    if (!on && state == BUSY && !(U.has_reason(idle) & 0xff)) U.leave_busy(idle);
    held = on;
}

static int g_hud_battery;
static int g_settled = 1;

static void apply(void *arg)
{
    static int was;
    (void)arg;
    void *root = __atomic_load_n(&g_root, __ATOMIC_RELAXED);
    const int on = ofdm_stock_ui_active();
    void *osd = root ? child(root, U.osd, 0) : NULL;
    stay_awake(on);
    if (osd) {
        void *indicators = child(child(osd, U.record, 0), U.indicators, 0);
        if (g_group_class) gone_apply(root, osd, on);
        if (U.batt) {
            const int hide_batt = on && __atomic_load_n(&g_hud_battery, __ATOMIC_RELAXED) &&
                                  g_overlay && g_overlay->overlay_shown();
            ofdm_bgview_tick(&g_batt, hide_batt, child(osd, U.batt, 0), U.get_opacity, U.set_opacity);
        }
        ofdm_bgview_tick(&g_card, on, child(indicators, U.sd, -1), U.get_opacity, U.set_opacity);
        const int rec = on && U.rec_flicker && ofdm_record_runs();
        ofdm_bgview_tick(&g_rec_card, rec, child(indicators, U.sd, 0), U.get_opacity, U.set_opacity);
        show_rec(indicators, rec);
        rec_time(rec ? ofdm_record_cells_secs() : -1);
        if (on != was) {
            void *notes = child(root, U.notes, 0);
            void *c = child(notes, U.capsule, 0);
            void *t = child(notes, U.toast, 0);
            if (c) U.capsule_event(c, c);
            if (t) U.toast_event(t, t);
            TG_LOG(H, TG_INFO, "the stock UI's O4 parts are %s", on ? "hidden" : "back");
            was = on;
        }
        if (!on && !g_batt.s.suppressed && !g_card.s.suppressed && !g_rec_card.s.suppressed && !g_ngone && !g_fed)
            __atomic_store_n(&g_settled, 1, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&g_pending, 0, __ATOMIC_RELEASE);
}

void ofdm_stock_ui_set(int active, int hud_battery)
{
    if (!g_display) return;
    if (active != g_on) {
        __atomic_store_n(&g_on, active, __ATOMIC_RELAXED);
        __atomic_store_n(&g_settled, 0, __ATOMIC_RELAXED);
    }
    if ((!active && __atomic_load_n(&g_settled, __ATOMIC_RELAXED)) ||
        __atomic_load_n(&g_pending, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&g_hud_battery, active && hud_battery, __ATOMIC_RELAXED);
    __atomic_store_n(&g_pending, 1, __ATOMIC_RELAXED);
    if (g_display->ui_post(apply, NULL) < 0)
        __atomic_store_n(&g_pending, 0, __ATOMIC_RELAXED);
}

void ofdm_stock_ui_start(const tg_host *host)
{
    H = host;
    int ok = 1;
#define S(f, n) (ok &= (*(void **)&(f) = tg_sym(n)) != NULL)
    S(U.count, "CoreGroup_CountViews");
    S(U.at, "CoreGroup_GetViewAtIndex");
    S(U.get_opacity, "CoreGroup_OnGetOpacity");
    S(U.set_opacity, "CoreGroup__OnSetOpacity");
    S(U.capsule_event, "DuNotificationViewCapsule_onEvent");
    S(U.toast_event, "DuNotificationViewToast_onEvent");
    S(U.toast, "__vmt_DuNotificationViewToast");
    S(U.osd, "__vmt_DuOSDView");
    S(U.record, "__vmt_DuOSDRecordAndCapture");
    S(U.indicators, "__vmt_DuOSDRecordIndicators");
    S(U.sd, "__vmt_DuOSDSDStateGroup");
    S(U.notes, "__vmt_DuNotificationViewView");
    S(U.capsule, "__vmt_DuNotificationViewCapsule");
    S(g_set_visible, "CoreGroup__OnSetVisible");
#undef S
    U.batt = tg_sym("__vmt_DuOSDGlassBatteryIndicator");
    *(void **)&U.auto_object = tg_sym("EwGetAutoObject");
    U.idle = tg_sym("DuPowerManagementgIdleManager");
    U.idle_class = tg_sym("__vmt_DuPowerManagementIdleManager");
    *(void **)&U.idle_state = tg_sym("MxPowerManagementIdleManager_OnGetState");
    *(void **)&U.has_reason = tg_sym("MxPowerManagementIdleManager_Busy");
    *(void **)&U.leave_busy = tg_sym("MxPowerManagementIdleManager_onLeaveBusy");
    if (U.idle && U.idle_class && U.idle_state && U.has_reason && U.leave_busy)
        *(void **)&U.become_busy = tg_sym("MxPowerManagementIdleManager_onBecomeBusy");
    for (int i = 0; i < NKEEP; i++) g_keep[i] = tg_sym(KEEP[i]);
    g_group_class = tg_sym("__vmt_CoreGroup");
    g_image_class = tg_sym("__vmt_ViewsImage");
    g_oa_layer = tg_sym("__vmt_DuOSDOALayer");
    if (g_image_class) *(void **)&g_image_opacity = tg_sym("ViewsImage_OnSetOpacity");
    *(void **)&U.load_str = tg_sym("EwLoadString");
    U.rec_literals = tg_sym("__vmt_DuOSDRecStateGroup");
    if (U.load_str && U.rec_literals) *(void **)&U.rec_flicker = tg_sym("DuOSDRecordIndicators_flickerTopRec");
    U.liveview = tg_sym("DeviceMiscgLiveview");
    U.liveview_class = tg_sym("__vmt_DeviceMiscLiveview");
    *(void **)&U.rec_time_get = tg_sym("DeviceMiscLiveview_OnGetRecordTime");
    if (U.rec_flicker && U.auto_object && U.liveview && U.liveview_class && U.rec_time_get)
        *(void **)&U.rec_time_set = tg_sym("DeviceMiscLiveview_Update_RecordTime");     /* notifies the label */
    const tg_display_api *d = host->service_get(TG_SERVICE_DISPLAY, 2);
    if (!ok || !d) {
        TG_LOG(H, TG_WARN, "the stock UI keeps its O4 parts: missing %s", d ? "symbols" : "core.display");
        return;
    }
    g_display = d;
    g_overlay = (const ofdm_display_v3_t *)host->service_get(TG_SERVICE_DISPLAY, 3);
}
