// aircraft.c with a pretended menu library: a stock list of three aircraft, optionally with one more row below (the
// Analog mod's), the vtable and the GOT slot in pages of their own.
#define OFDM_AIRCRAFT_TEST 1
#include <dirent.h>
#include "../aircraft.c"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

#define STOCK 3
static char g_tiles[STOCK + 1][256];
static int g_below;                 /* rows another mod adds below this one's */
static int g_set_called, g_set_index, g_posted;
static void *g_dismiss_fn = (void *)0x1234;

static int s_size(void *ds) { (void)ds; return STOCK + g_below; }
static void *s_at(void *ds, int i) {
    (void)ds;
    return i >= 0 && i < STOCK + g_below ? g_tiles[i < STOCK ? i : STOCK] : NULL;
}
static void s_set(void *self, int i) { (void)self; g_set_called++; g_set_index = i; }
static void *f_str(const char *s) { return strdup(s); }
static void *f_share(void *s) { return s; }
static void *f_obj(const void *c, long a) { (void)c; (void)a; return calloc(1, 64); }
static void *f_copy(void *t) { void *n = malloc(256); memcpy(n, t, 256); return n; }
static void f_post(slot_t slot, void *sender) { (void)sender; if (slot.fn == g_dismiss_fn) g_posted++; }

static void **g_vmt, **g_got;
static ew_syms_t syms(void) {
    ew_syms_t s = { .ds_vmt = g_vmt, .set_slot = g_got, .dismiss = g_dismiss_fn, .value_class = (void *)1,
                    .new_str = f_str, .share_str = f_share, .new_obj = f_obj, .copy_tile = f_copy, .post = f_post };
    return s;
}
static void fresh(void) {
    const long ps = sysconf(_SC_PAGESIZE);
    g_vmt = mmap(NULL, (size_t)ps, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    g_got = mmap(NULL, (size_t)ps, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    g_vmt[SLOT_SIZE] = (void *)s_size;
    g_vmt[SLOT_AT] = (void *)s_at;
    g_got[0] = (void *)s_set;
    memset(g_tiles, 0, sizeof g_tiles);
    for (int i = 0; i <= STOCK; i++) *(int32_t *)(g_tiles[i] + TILE_TYPE) = TILE_TYPE_UAV_SWITCH;
    g_below = 0; g_set_called = g_posted = 0;
    ofdm_aircraft_reset();
}
static int (*size_fn(void))(void *) { return (int (*)(void *))g_vmt[SLOT_SIZE]; }
static void *(*at_fn(void))(void *, int) { return (void *(*)(void *, int))g_vmt[SLOT_AT]; }
static void (*set_fn(void))(void *, int) { return (void (*)(void *, int))g_got[0]; }

static char g_dir[64];
static int requests(char *text, size_t n) {
    DIR *d = opendir(g_dir);
    int count = 0;
    for (struct dirent *e; d && (e = readdir(d));) {
        if (e->d_name[0] == '.') continue;
        count++;
        char p[400];
        snprintf(p, sizeof p, "%s/%s", g_dir, e->d_name);
        FILE *f = fopen(p, "r");
        size_t k = f ? fread(text, 1, n - 1, f) : 0;
        text[k] = 0;
        if (f) fclose(f);
        unlink(p);
    }
    if (d) closedir(d);
    return count;
}

static void adds_a_row_and_opens_the_list(void) {
    char text[64] = "";
    fresh();
    CHECK(ofdm_aircraft_install(&(ew_syms_t){0}) == 0);                 /* missing symbols: nothing patched */
    ew_syms_t s = syms();
    CHECK(ofdm_aircraft_install(&s) == 1);
    CHECK(size_fn()(NULL) == STOCK + 1);
    CHECK(at_fn()(NULL, 1) == (void *)g_tiles[1]);                     /* the stock rows as they were */
    char *tile = at_fn()(NULL, STOCK);
    CHECK(tile && !strcmp(*(char **)(tile + TILE_TITLE), "OPENOFDM") && *(int32_t *)(tile + TILE_TYPE) == TILE_TYPE_UAV_SWITCH);
    set_fn()(NULL, 1);                                                 /* another aircraft: what was there */
    CHECK(g_set_called == 1 && g_set_index == 1 && !g_posted && requests(text, sizeof text) == 0);
    set_fn()(NULL, STOCK);
    CHECK(g_set_called == 1 && g_posted == 1);
    CHECK(requests(text, sizeof text) == 1 && !strcmp(text, "open_ofdm\n"));
}
static void sits_above_another_mods_row(void) {
    char text[64] = "";
    fresh();
    g_below = 1;                                                       /* ANALOG is there already */
    ew_syms_t s = syms();
    CHECK(ofdm_aircraft_install(&s) == 1);
    CHECK(size_fn()(NULL) == STOCK + 2);
    CHECK(at_fn()(NULL, STOCK) == (void *)g_tiles[STOCK]);             /* its row, as it was */
    char *tile = at_fn()(NULL, STOCK + 1);
    CHECK(tile && !strcmp(*(char **)(tile + TILE_TITLE), "OPENOFDM"));
    set_fn()(NULL, STOCK);                                             /* a press on the other mod's row */
    CHECK(g_set_called == 1 && g_set_index == STOCK && !g_posted && requests(text, sizeof text) == 0);
    set_fn()(NULL, STOCK + 1);
    CHECK(g_set_called == 1 && requests(text, sizeof text) == 1);
}
static void leaves_the_menu_alone_without_a_tile_to_copy(void) {
    fresh();
    for (int i = 0; i <= STOCK; i++) *(int32_t *)(g_tiles[i] + TILE_TYPE) = 0;
    ew_syms_t s = syms();
    CHECK(ofdm_aircraft_install(&s) == 1);
    CHECK(at_fn()(NULL, STOCK) == NULL);                               /* the radio group skips NULL */
    char text[64];
    set_fn()(NULL, STOCK);                                             /* no row was handed out: stock */
    CHECK(g_set_called == 1 && requests(text, sizeof text) == 0);
}
static void only_manual_opens_while_analog_has_the_radio(void) {
    char text[64];
    fresh();
    ew_syms_t s = syms();
    CHECK(ofdm_aircraft_install(&s) == 1);
    at_fn()(NULL, STOCK);
    char dir[100], lock[128];
    snprintf(dir, sizeof dir, "%s/.analog", g_dir);      /* a dot name: not a request */
    CHECK(mkdir(dir, 0700) == 0);
    snprintf(lock, sizeof lock, "%s/service.lock", dir);
    const int fd = open(lock, O_RDWR | O_CREAT, 0644);
    CHECK(fd >= 0 && flock(fd, LOCK_EX) == 0);
    char prefix[100];
    snprintf(prefix, sizeof prefix, "%s/launch-", g_dir);
    ofdm_aircraft_paths(prefix, dir);
    CHECK(ofdm_open_last() == 0 && requests(text, sizeof text) == 0);
    set_fn()(NULL, STOCK);
    CHECK(g_posted == 1 && g_set_called == 0);
    CHECK(requests(text, sizeof text) == 1 && !strcmp(text, "open_ofdm\n"));
    close(fd);
    CHECK(ofdm_open_last() == 1);
    CHECK(requests(text, sizeof text) == 1 && !strcmp(text, "open_ofdm --last\n"));
}

static void loads_the_tile_picture(void) {
    char p[512];
    snprintf(p, sizeof p, "%s", __FILE__);
    char *slash = strrchr(p, '/');
    snprintf(slash ? slash + 1 : p, sizeof p - (size_t)(slash ? slash + 1 - p : 0), "../assets/tile.rgba");
    CHECK(icon_load(p) == 1);
    CHECK(g_icon[3] == 0);                                                      /* a corner: transparent */
    int opaque = 0;
    for (int i = 3; i < TILE_W * TILE_H * 4; i += 4) opaque += g_icon[i] == 255;
    CHECK(opaque > TILE_W * TILE_H / 5);                                        /* and a picture in it */
    CHECK(icon_load("/nonexistent/tile.rgba") == 0 && !g_icon_ok);
}

int main(void) {
    char c[100], prefix[100];
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-ofdm-aircraft-XXXXXX");
    if (!mkdtemp(g_dir)) return 1;
    snprintf(prefix, sizeof prefix, "%s/launch-", g_dir);
    snprintf(c, sizeof c, "%s/no-analog", g_dir);
    ofdm_aircraft_paths(prefix, c);
    adds_a_row_and_opens_the_list();
    ofdm_aircraft_paths(prefix, c);
    sits_above_another_mods_row();
    leaves_the_menu_alone_without_a_tile_to_copy();
    only_manual_opens_while_analog_has_the_radio();
    loads_the_tile_picture();
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) fails++;
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
