/* Host test for the APRS CFG editor: compiles the real app source against
 * a stub app_api_t and drives app_main() with scripted key presses.
 * Stations are one-line CALL-SSID fields (key 1 types the dash, a long
 * press types an SSID digit); the loaded profile is the factory one
 * (DIRECT path, HELLO message), which every scenario checks survives.
 *
 *   editor_host_test <assets.bin> type     VA3XYZ-7 / VA3ABC-15 from scratch
 *   editor_host_test <assets.bin> nossid   VA3XYZ (no dash) / VA3ABC-0
 *   editor_host_test <assets.bin> invalid  -16 corrected to -15; -7 with no
 *                                          call and a 7-char call rejected
 *   editor_host_test <assets.bin> boot     boot-callsign pre-fill (VA3ABC-7)
 *                                          survives an open + MENU commit
 *
 * Build (from this directory, after ./build.sh has generated the assets):
 *   cc -std=gnu11 -Wall -Wextra -I../.. editor_host_test.c -o /tmp/editor_host_test
 *   /tmp/editor_host_test ../aprscfg_assets.bin type
 *   /tmp/editor_host_test ../aprscfg_assets.bin nossid
 *   /tmp/editor_host_test ../aprscfg_assets.bin invalid
 *   /tmp/editor_host_test ../aprscfg_assets.bin boot
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* Host only: app_api.h asserts the 32-bit table layout, which cannot hold
 * with 64-bit host pointers. The radio build keeps the real asserts. */
#define _Static_assert(cond, msg)
#include "app_api.h"
#include "aprsmsg_profile.h"

#ifndef APP_SRC
#define APP_SRC "../aprscfg_app.c"
#endif
#include APP_SRC

static uint8_t h_assets[8192];
static size_t h_assets_len;
static uint8_t h_saved[APRSMSG_PROFILE_LEN];
static int h_saves;
static const char *h_boot = "";
static uint8_t h_fb[8][128];

static uint8_t h_script[16384];
static int h_script_len, h_script_pos;
static long h_key_calls;

static void push(uint8_t key) { h_script[h_script_len++] = key; }
static void tap(uint8_t key) { push(key); push(APP_KEY_INVALID); }
static void wait_ticks(int n) { while (n--) push(APP_KEY_INVALID); }
static void hold(uint8_t key, int n)
{
    while (n--) push(key);
    push(APP_KEY_INVALID);
}
/* multi-tap letter: key tapped `taps` times, then let it settle */
static void letter(uint8_t key, int taps)
{
    while (taps--) tap(key);
    wait_ticks(90);
}

static uint8_t h_get_key(void)
{
    if (++h_key_calls > 200000 || h_script_pos >= h_script_len) {
        fprintf(stderr, "FAIL: app did not exit (script exhausted)\n");
        exit(2);
    }
    return h_script[h_script_pos++];
}
static int8_t h_nav_dir(uint8_t key)   /* UV-K5 mapping, per app_api.h */
{
    return key == APP_KEY_UP ? 1 : key == APP_KEY_DOWN ? -1 : 0;
}
static void h_cfg_load(uint8_t *buf, uint8_t len)
{
    uint8_t p[APRSMSG_PROFILE_LEN];
    const uint32_t magic = APRSMSG_PROFILE_MAGIC;
    memset(p, ' ', sizeof p);
    memcpy(p, &magic, 4);
    p[APRSMSG_PROFILE_MSG_LEN] = 5;               /* factory message HELLO */
    memcpy(p + APRSMSG_PROFILE_MSG, "HELLO", 5);
    p[APRSMSG_PROFILE_ROUTE] = (0u << 4) | 7u;    /* DIRECT, own SSID 7 */
    p[APRSMSG_PROFILE_DROUTE] = 4u << 4;           /* twist 0, dest SSID 0 */
    p[APRSMSG_PROFILE_LEVEL] = 66;
    p[APRSMSG_PROFILE_MSGNUM] = 1;
    p[APRSMSG_PROFILE_RESERVED] = 0;
    p[APRSMSG_PROFILE_OWN_LEN] = 0;
    p[APRSMSG_PROFILE_DST_LEN] = 0;
    memcpy(buf, p, len < sizeof p ? len : sizeof p);
}
static void h_cfg_save(const uint8_t *buf, uint8_t len)
{
    memcpy(h_saved, buf, len < sizeof h_saved ? len : sizeof h_saved);
    h_saves++;
}
static uint16_t h_asset_read(uint16_t offset, void *buf, uint16_t len)
{
    uint8_t *d = buf;
    for (uint16_t i = 0; i < len; i++)
        d[i] = offset + i < h_assets_len ? h_assets[offset + i] : 0;
    return len;
}
static void h_boot_callsign(char *buf, uint8_t len)
{
    snprintf(buf, len, "%s", h_boot);
}
static bool h_handoff(const char *name, const void *msg, uint8_t len)
{
    (void)msg; (void)len;
    printf("handoff -> %s\n", name);
    return true;
}
static int16_t h_handoff_read(void *buf, uint8_t max, char *from)
{
    (void)buf; (void)max; (void)from;
    return -1;   /* launched from the menu */
}
static char *h_append_i32(char *dst, int32_t v)
{
    return dst + sprintf(dst, "%d", (int)v);
}
static void h_noop(void) {}
static void h_draw_line(app_fb_t fb, int16_t x1, int16_t y1,
                        int16_t x2, int16_t y2, bool black)
{ (void)fb; (void)x1; (void)y1; (void)x2; (void)y2; (void)black; }
static void h_print_bold(const char *s, uint8_t a, uint8_t b, uint8_t c)
{ (void)s; (void)a; (void)b; (void)c; }
static void h_print_tiny(const char *s, uint8_t x, uint8_t y, bool a, bool b)
{ (void)s; (void)x; (void)y; (void)a; (void)b; }
static void h_print_inverse(const char *s, uint8_t x, uint8_t line,
                            bool a, bool b, uint8_t endx)
{ (void)s; (void)x; (void)line; (void)a; (void)b; (void)endx; }
static void h_delay(uint32_t ms) { (void)ms; }

static int check_call(const char *what, uint8_t len_off, uint8_t call_off,
                      const char *want)
{
    const uint8_t len = h_saved[len_off];
    const size_t want_len = strlen(want);
    if (len == want_len && memcmp(h_saved + call_off, want, want_len) == 0) {
        printf("ok: %s = \"%s\"\n", what, want);
        return 0;
    }
    printf("FAIL: %s len=%u \"%.*s\", want \"%s\"\n", what, len,
           len <= 6 ? len : 6, h_saved + call_off, want);
    return 1;
}

static int check_ssid(const char *what, uint8_t route_off, unsigned want)
{
    const unsigned got = h_saved[route_off] & 15u;
    if (got == want) {
        printf("ok: %s SSID = %u\n", what, want);
        return 0;
    }
    printf("FAIL: %s SSID = %u, want %u\n", what, got, want);
    return 1;
}

/* The factory defaults the editor must not disturb: DIRECT + HELLO. */
static int check_defaults(void)
{
    const unsigned path = h_saved[APRSMSG_PROFILE_ROUTE] >> 4;
    if (path == 0 && h_saved[APRSMSG_PROFILE_MSG_LEN] == 5 &&
        memcmp(h_saved + APRSMSG_PROFILE_MSG, "HELLO", 5) == 0) {
        printf("ok: defaults DIRECT + HELLO\n");
        return 0;
    }
    printf("FAIL: defaults path=%u msg_len=%u \"%.*s\", want DIRECT + HELLO\n",
           path, h_saved[APRSMSG_PROFILE_MSG_LEN], 5,
           h_saved + APRSMSG_PROFILE_MSG);
    return 1;
}

int main(int argc, char **argv)
{
    if (argc != 3) {
        fprintf(stderr, "usage: %s <assets.bin> type|nossid|invalid|boot\n",
                argv[0]);
        return 2;
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    h_assets_len = fread(h_assets, 1, sizeof h_assets, f);
    fclose(f);

    if (strcmp(argv[2], "type") == 0) {
        /* Own: VA3XYZ-7 (V=8x3 A=2 3=long-press X=9x2 Y=9x3 Z=9x4,
         * dash=key 1, SSID digit=long-press) */
        tap(APP_KEY_MENU);
        letter(APP_KEY_8, 3); letter(APP_KEY_2, 1); hold(APP_KEY_3, 45);
        letter(APP_KEY_9, 2); letter(APP_KEY_9, 3); letter(APP_KEY_9, 4);
        tap(APP_KEY_1); hold(APP_KEY_7, 45);
        tap(APP_KEY_MENU);                    /* commit Own */
        tap(APP_KEY_UP);                      /* Own -> Dest (nav +1) */
        tap(APP_KEY_MENU);
        /* Dest: VA3ABC-15 (two-digit SSID) */
        letter(APP_KEY_8, 3); letter(APP_KEY_2, 1); hold(APP_KEY_3, 45);
        letter(APP_KEY_2, 1); letter(APP_KEY_2, 2); letter(APP_KEY_2, 3);
        tap(APP_KEY_1); hold(APP_KEY_1, 45); hold(APP_KEY_5, 45);
        tap(APP_KEY_MENU);                    /* commit Dest */
        tap(APP_KEY_EXIT);
    } else if (strcmp(argv[2], "nossid") == 0) {
        /* Own: VA3XYZ with no dash (SSID 0, overriding the default 7) */
        tap(APP_KEY_MENU);
        letter(APP_KEY_8, 3); letter(APP_KEY_2, 1); hold(APP_KEY_3, 45);
        letter(APP_KEY_9, 2); letter(APP_KEY_9, 3); letter(APP_KEY_9, 4);
        tap(APP_KEY_MENU);
        tap(APP_KEY_UP);
        tap(APP_KEY_MENU);
        /* Dest: VA3ABC-0 */
        letter(APP_KEY_8, 3); letter(APP_KEY_2, 1); hold(APP_KEY_3, 45);
        letter(APP_KEY_2, 1); letter(APP_KEY_2, 2); letter(APP_KEY_2, 3);
        tap(APP_KEY_1); hold(APP_KEY_0, 45);
        tap(APP_KEY_MENU);
        tap(APP_KEY_EXIT);
    } else if (strcmp(argv[2], "invalid") == 0) {
        /* Own: VA3XYZ-16 is rejected (editor stays open), erase the 6,
         * type 5, and -15 commits. */
        tap(APP_KEY_MENU);
        letter(APP_KEY_8, 3); letter(APP_KEY_2, 1); hold(APP_KEY_3, 45);
        letter(APP_KEY_9, 2); letter(APP_KEY_9, 3); letter(APP_KEY_9, 4);
        tap(APP_KEY_1); hold(APP_KEY_1, 45); hold(APP_KEY_6, 45);
        tap(APP_KEY_MENU);                    /* invalid: still editing */
        tap(APP_KEY_F);                       /* erase the 6 */
        hold(APP_KEY_5, 45);
        tap(APP_KEY_MENU);                    /* commit VA3XYZ-15 */
        tap(APP_KEY_UP);
        tap(APP_KEY_MENU);
        /* Dest: -7 with no callsign is rejected; EXIT cancels. */
        tap(APP_KEY_1); hold(APP_KEY_7, 45);
        tap(APP_KEY_MENU);                    /* invalid: still editing */
        tap(APP_KEY_EXIT);                    /* cancel, back to the list */
        tap(APP_KEY_MENU);
        /* Dest: VA3ABCX, a 7-character call, is rejected; EXIT cancels. */
        letter(APP_KEY_8, 3); letter(APP_KEY_2, 1); hold(APP_KEY_3, 45);
        letter(APP_KEY_2, 1); letter(APP_KEY_2, 2); letter(APP_KEY_2, 3);
        letter(APP_KEY_9, 2);
        tap(APP_KEY_MENU);                    /* invalid: still editing */
        tap(APP_KEY_EXIT);
        tap(APP_KEY_EXIT);
    } else if (strcmp(argv[2], "boot") == 0) {
        h_boot = "VA3ABC";
        tap(APP_KEY_MENU);                    /* open Own (pre-filled) */
        tap(APP_KEY_MENU);                    /* commit untouched */
        tap(APP_KEY_EXIT);
    } else {
        fprintf(stderr, "unknown scenario %s\n", argv[2]);
        return 2;
    }

    app_api_t api;
    memset(&api, 0, sizeof api);
    api.fb = h_fb;
    api.display_clear = h_noop;
    api.status_clear = h_noop;
    api.draw_line = h_draw_line;
    api.print_bold = h_print_bold;
    api.print_normal = h_print_bold;
    api.print_tiny = h_print_tiny;
    api.print_inverse = h_print_inverse;
    api.blit_full = h_noop;
    api.blit_status = h_noop;
    api.get_key = h_get_key;
    api.delay_ms = h_delay;
    api.cfg_load = h_cfg_load;
    api.cfg_save = h_cfg_save;
    api.draw_battery = h_noop;
    api.battery_sample = h_noop;
    api.backlight_on = h_noop;
    api.backlight_update = h_noop;
    api.boot_callsign = h_boot_callsign;
    api.nav_dir = h_nav_dir;
    api.asset_read = h_asset_read;
    api.append_i32 = h_append_i32;
    api.handoff = h_handoff;
    api.handoff_read = h_handoff_read;

    app_main(&api);

    if (!h_saves) { printf("FAIL: cfg_save never called\n"); return 1; }
    int rc = check_defaults();
    rc |= check_call("own", APRSMSG_PROFILE_OWN_LEN, APRSMSG_PROFILE_OWN,
                     strcmp(argv[2], "boot") == 0 ? "VA3ABC" : "VA3XYZ");
    rc |= check_ssid("own", APRSMSG_PROFILE_ROUTE,
                     strcmp(argv[2], "type") == 0 ? 7 :
                     strcmp(argv[2], "invalid") == 0 ? 15 :
                     strcmp(argv[2], "boot") == 0 ? 7 : 0);
    if (strcmp(argv[2], "boot") != 0) {
        rc |= check_call("dest", APRSMSG_PROFILE_DST_LEN, APRSMSG_PROFILE_DST,
                         strcmp(argv[2], "invalid") == 0 ? "" : "VA3ABC");
        rc |= check_ssid("dest", APRSMSG_PROFILE_DROUTE,
                         strcmp(argv[2], "type") == 0 ? 15 : 0);
    }
    printf("%s: %s (%d cfg_save calls)\n", argv[2], rc ? "FAIL" : "PASS", h_saves);
    return rc;
}
