/*
 * open_ofdm — the OPENOFDM row in the stock Select Aircraft menu, like the ANALOG row of the Analog mod
 * (Goggles 3, fw 01.00.1600, and Goggles N3, fw 01.00.0900; the class map and the three pointers are those of the Analog mod's
 * RE-aircraft-switch.md, AGPL-3.0-or-later).
 *
 * Select Aircraft is one radio-group item fed by DuStatusMenuUavSwitchItemMenuDataSource: the group asks it for its
 * tiles (class vtable slots Size and At) and reports a press through a GOT slot, the setter
 * DuStatusMenuUavSwitchDataSource_OnSetToSetUavType(index). Three pointers are replaced:
 *
 *   vtable Size   what was there + 1
 *   vtable At     the extra index returns a copy of a stock tile, "OPENOFDM"
 *   GOT setter    the extra index asks the menu to open OpenOFDM's channel list and closes the menus; every other
 *                 press goes to what was there
 *
 * "What was there" is called through, whatever it is: DJI's function, another preloaded mod's wrapper of it
 * (aircraft_list), or the hooks of the Analog mod, which adds its own row the same way. This one is put in after a few
 * seconds, so the Analog mod's pointer checks (the slots must hold DJI's function or a wrapper) have been made first,
 * and its row comes before this one's in the list: the stock rows, ANALOG, OPENOFDM.
 *
 * The channel picker handles leaving Analog. The stock UI thread never waits for the radio.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fcntl.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "tg.h"
#include "tg_open_ofdm_contract.h"
#include "tg_request.h"
#include "aircraft.h"
#include "analog.h"

/* per goggles model in contract.json ("stock_menu", from tinkerglass-mod-analog#33): Goggles 3 fw 01.00.1600, N3 01.00.0900 */
#define BUILD_LINE "ro.build.version.incremental=" TG_STOCK_MENU_BUILD
#define SET_GOT_FROM_VMT TG_STOCK_MENU_SET_GOT    /* the setter's GOT slot, relative to the tile class vtable */
#define SLOT_SIZE 11
#define SLOT_AT   12
#define SETTLE_MS 3000              /* after libew_gls.so: the Analog mod's checks come first */

/* MxBindableMenuItemData */
#define TILE_VALUE 32
#define TILE_TITLE 128
#define TILE_IDENT 136
#define TILE_TYPE  144
#define TILE_TYPE_UAV_SWITCH 0x17

typedef struct { void *obj; void *fn; } slot_t;

typedef struct {
    void **ds_vmt, **set_slot;
    int   (*size)(void *ds);
    void *(*at)(void *ds, int index);
    void  (*set)(void *self, int index);
    void  *dismiss;
    const void *value_class;
    void *(*new_str)(const char *);
    void *(*share_str)(void *);
    void *(*new_obj)(const void *cls, long arg);
    void *(*copy_tile)(void *tile);
    void  (*post)(slot_t slot, void *sender);
    /* optional: the tile's own picture (assets/tile.rgba), as the Analog mod draws its own */
    void  (*set_bitmap)(void *value, void *bitmap);
    void *(*create_bmp)(int, uint64_t, uint64_t, int);
    void *(*lock_bmp)(void *, int, uint64_t, uint64_t, int, int);
    void  (*unlock_bmp)(void *);
    const void *res_bmp;
} ew_syms_t;

static const tg_host *H;
static ew_syms_t g_ew;
static int g_row = -1;              /* the index of the OPENOFDM row last handed to the menu */
static char g_launch[192], g_analog_dir[192];

#define NOTE(lvl, ...) do { if (H) TG_LOG(H, lvl, __VA_ARGS__); } while (0)

/* The menu's launch request (core.menu, tg_request.h): the channel list of this mod */
static int launch_list(void)
{
    char path[TG_REQUEST_PATH];
    static const char line[] = "open_ofdm\n";
    return tg_request_put(g_launch, "open_ofdm", line, sizeof line - 1, path, sizeof path);
}

int ofdm_open_last(void)
{
    char path[TG_REQUEST_PATH];
    static const char line[] = "open_ofdm --last\n";
    if (ofdm_analog_state(g_analog_dir) != 0) return 0;
    return tg_request_put(g_launch, "open_ofdm", line, sizeof line - 1, path, sizeof path) == 0 ? 1 : -1;
}

/* ---- the tile's picture: 200x120, as DuStatusMenuUavSwitchIndexedImageMenuItem shows it ---- */
#define TILE_W 200
#define TILE_H 120
static unsigned char g_icon[TILE_W * TILE_H * 4];   /* premultiplied BGRA, as the UI keeps it */
static int g_icon_ok;
static uint64_t xy(int x, int y) { return (uint32_t)x | (uint64_t)(uint32_t)y << 32; }

/* NC01: "NC01", width, height (LE32), RGBA; centred */
static int icon_load(const char *path)
{
    static unsigned char line[TILE_W * 4];
    unsigned char h[12];
    g_icon_ok = 0;
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    if (read(fd, h, 12) == 12 && !memcmp(h, "NC01", 4)) {
        const int w = h[4] | h[5] << 8, n = h[8] | h[9] << 8, x0 = (TILE_W - w) / 2, y0 = (TILE_H - n) / 2;
        g_icon_ok = w > 0 && n > 0 && w <= TILE_W && n <= TILE_H;
        for (int y = 0; g_icon_ok && y < n; y++) {
            if (read(fd, line, (size_t)w * 4) != w * 4) { g_icon_ok = 0; break; }
            for (int x = 0; x < w; x++) {
                unsigned char *d = g_icon + ((y0 + y) * TILE_W + x0 + x) * 4;
                const unsigned a = line[4 * x + 3];
                for (int c = 0; c < 3; c++) d[c] = (unsigned char)((line[4 * x + 2 - c] * a + 127) / 255);
                d[3] = (unsigned char)a;
            }
        }
    }
    close(fd);
    return g_icon_ok;
}

/* A ResourcesBitmap around a new bitmap with the picture, as core.menu and the Analog mod make theirs */
static void *tile_bitmap(void)
{
    if (!g_icon_ok || !g_ew.create_bmp || !g_ew.lock_bmp || !g_ew.unlock_bmp || !g_ew.res_bmp) return NULL;
    unsigned char *raw = g_ew.create_bmp(0, xy(TILE_W, TILE_H), 0, 1);
    unsigned char *lk = raw ? g_ew.lock_bmp(raw, 0, 0, xy(TILE_W, TILE_H), 0, 1) : NULL;
    if (!lk) return NULL;
    unsigned char *px = *(unsigned char **)lk;
    const int dx = *(int *)(lk + 8), dy = *(int *)(lk + 12), ok = px && dx == 4 && dy >= TILE_W * 4;
    for (int y = 0; ok && y < TILE_H; y++) memcpy(px + (long)y * dy, g_icon + y * TILE_W * 4, TILE_W * 4);
    g_ew.unlock_bmp(lk);
    unsigned char *o = ok ? g_ew.new_obj(g_ew.res_bmp, 0) : NULL;
    if (!o) return NULL;
    *(void **)(o + 40) = raw;
    memcpy(o + 48, raw + 12, 4);
    memcpy(o + 52, raw + 20, 4);
    memcpy(o + 56, raw + 4, 8);
    o[65] = 1;
    return o;
}

/* Built anew for every list: EW collects strings and objects that no live object refers to */
static void *make_tile(void *ds, int n)
{
    char *stock = NULL;
    for (int i = 0; i < n && !stock; i++) {
        char *t = g_ew.at(ds, i);
        if (t && *(int32_t *)(t + TILE_TYPE) == TILE_TYPE_UAV_SWITCH) stock = t;
    }
    if (!stock) return NULL;
    void *title = g_ew.new_str("OPENOFDM");
    void *value = g_ew.new_obj(g_ew.value_class, 0);
    void *icon = value && g_ew.set_bitmap ? tile_bitmap() : NULL;
    if (icon) g_ew.set_bitmap(value, icon);         /* without it, the stock tile's own picture */
    char *tile = title && value ? g_ew.copy_tile(stock) : NULL;
    if (!tile) return NULL;
    title = g_ew.share_str(title);
    *(void **)(tile + TILE_TITLE) = title;
    *(void **)(tile + TILE_IDENT) = title;
    *(void **)(tile + TILE_VALUE) = value;
    return tile;
}

static int hook_size(void *ds)
{
    const int n = g_ew.size(ds);
    return n > 0 ? n + 1 : n;
}

static void *hook_at(void *ds, int index)
{
    const int n = g_ew.size(ds);
    if (n <= 0 || index != n) return g_ew.at(ds, index);
    void *tile = make_tile(ds, n);
    g_row = tile ? index : -1;
    if (!tile) NOTE(TG_INFO, "no OPENOFDM row: tile not built");
    return tile;                    /* the radio group skips NULL */
}

static void hook_set(void *self, int index)
{
    if (g_row < 0 || index != g_row) { g_ew.set(self, index); return; }
    if (launch_list() == 0) NOTE(TG_INFO, "OPENOFDM -> the channel list");
    else { NOTE(TG_WARN, "OPENOFDM pressed, but the launch request cannot be written"); return; }
    /* Posted, not called: the pressed row is still on the stack */
    g_ew.post((slot_t){ self, g_ew.dismiss }, self);
}

/* ---- install ---- */

/* Vtable and GOT are RELRO: read-only after load, and left read-only */
static int poke(void **slot, void *value)
{
    const uintptr_t ps = (uintptr_t)sysconf(_SC_PAGESIZE);
    void *page = (void *)((uintptr_t)slot & ~(ps - 1));
    if (mprotect(page, ps, PROT_READ | PROT_WRITE) != 0) return 0;
    __atomic_store_n(slot, value, __ATOMIC_RELEASE);
    mprotect(page, ps, PROT_READ);
    return 1;
}

static int ofdm_aircraft_install(const ew_syms_t *s)
{
    if (!s->ds_vmt || !s->set_slot || !s->dismiss || !s->value_class || !s->new_str || !s->share_str ||
        !s->new_obj || !s->copy_tile || !s->post) {
        NOTE(TG_WARN, "aircraft row: not installed, a symbol is missing");
        return 0;
    }
    void **size = &s->ds_vmt[SLOT_SIZE], **at = &s->ds_vmt[SLOT_AT];
    g_ew = *s;
    g_ew.size = (int (*)(void *))*size;         /* what is there, whoever put it */
    g_ew.at = (void *(*)(void *, int))*at;
    g_ew.set = (void (*)(void *, int))*s->set_slot;
    if (!g_ew.size || !g_ew.at || !g_ew.set) {
        NOTE(TG_WARN, "aircraft row: not installed, a slot is empty");
        return 0;
    }
    /* Size last: the list must not grow before At and the setter know the extra row */
    if (!poke(s->set_slot, (void *)hook_set) || !poke(at, (void *)hook_at) || !poke(size, (void *)hook_size)) {
        NOTE(TG_ERROR, "aircraft row: not installed, mprotect failed");
        return 0;
    }
    NOTE(TG_INFO, "aircraft row: OPENOFDM added to Select Aircraft");
    return 1;
}

#ifdef OFDM_AIRCRAFT_TEST
void ofdm_aircraft_reset(void) { memset(&g_ew, 0, sizeof g_ew); g_row = -1; }
void ofdm_aircraft_paths(const char *launch, const char *analog_dir)
{
    snprintf(g_launch, sizeof g_launch, "%s", launch);
    snprintf(g_analog_dir, sizeof g_analog_dir, "%s", analog_dir);
}
void *ofdm_hook_size(void) { return (void *)hook_size; }
void *ofdm_hook_at(void) { return (void *)hook_at; }
void *ofdm_hook_set(void) { return (void *)hook_set; }
#else   /* the device side */

#include <dlfcn.h>

static int build_ok(const char *prop)
{
    const size_t len = strlen(BUILD_LINE);
    while (prop) {
        if (!strncmp(prop, BUILD_LINE, len) && (prop[len] == 0 || prop[len] == '\n' || prop[len] == '\r')) return 1;
        prop = strchr(prop, '\n');
        if (prop) prop++;
    }
    return 0;
}

static void resolve(void *h, ew_syms_t *s)
{
    memset(s, 0, sizeof *s);
#define SYM(field, name) (*(void **)(&s->field) = dlsym(h, name))
    SYM(ds_vmt, "__vmt_DuStatusMenuUavSwitchItemMenuDataSource");
    SYM(dismiss, "DuStatusMenuUavSwitchDataSource_DismissCurrentMenu");
    SYM(value_class, "__vmt_MxBindableMenuItemIndexedImageValue");
    SYM(new_str, "EwNewStringAnsi");
    SYM(share_str, "EwShareString");
    SYM(new_obj, "EwNewObjectIndirect");
    SYM(copy_tile, "MxBindableMenuItemData_CreateCopy");
    SYM(post, "EwPostSignal");
    SYM(set_bitmap, "MxBindableMenuItemIndexedImageValue_OnSetBitmap");
    SYM(create_bmp, "EwCreateBitmap");
    SYM(lock_bmp, "EwLockBitmap");
    SYM(unlock_bmp, "EwUnlockBitmap");
    SYM(res_bmp, "__vmt_ResourcesBitmap");
#undef SYM
    if (s->ds_vmt) s->set_slot = (void **)((char *)s->ds_vmt + SET_GOT_FROM_VMT);
}

/* The loader runs before dji_glasses has loaded libew_gls.so */
static void *worker(void *arg)
{
    (void)arg;
    for (int i = 0; i < 160; i++) {     /* up to 40 s */
        void *h = dlopen("libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (!h) h = dlopen("/system/lib64/libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (h) {
            usleep(SETTLE_MS * 1000);
            ew_syms_t s;
            resolve(h, &s);
            ofdm_aircraft_install(&s);
            return NULL;
        }
        usleep(250 * 1000);
    }
    NOTE(TG_WARN, "aircraft row: not installed, libew_gls.so never loaded");
    return NULL;
}

void ofdm_aircraft_start(const tg_host *host)
{
    H = host;
    snprintf(g_launch, sizeof g_launch, "%s/%s", TG_PATH_RUN, TG_FILE_LAUNCH);
    snprintf(g_analog_dir, sizeof g_analog_dir, "%s", TG_PATH_ANALOG_DIR);
    char buf[16384];
    const int fd = open("/system/build.prop", O_RDONLY | O_CLOEXEC);
    const ssize_t n = fd >= 0 ? read(fd, buf, sizeof buf - 1) : -1;
    if (fd >= 0) close(fd);
    buf[n > 0 ? n : 0] = 0;
    if (!build_ok(buf)) {       /* the offsets are for this one build */
        TG_LOG(H, TG_WARN, "aircraft row: off, needs the firmware of build " TG_STOCK_MENU_BUILD);
        return;
    }
    char tile[256];
    if (H->path(TG_PATH_KIND_FILES, NULL, tile, (int)sizeof tile - 24) > 0) {
        strcat(tile, "/assets/tile.rgba");
        if (!icon_load(tile)) TG_LOG(H, TG_INFO, "aircraft row: no tile picture, the stock one shows");
    }
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&th, &a, worker, NULL) != 0) TG_LOG(H, TG_ERROR, "aircraft row: off, no worker thread");
    pthread_attr_destroy(&a);
}
#endif
