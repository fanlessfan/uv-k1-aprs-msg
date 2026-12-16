/* Host test for the APRS MSG send/ack flow: compiles the real app source
 * against a stub app_api_t and drives the exact on-air scenario that
 * failed with v0.3.3 - own VA3EMQ-7, dest VA3EFZ-7 (a TH-D75), SEND
 * from APRS CFG (handoff path, message number 01), then the D75's ack
 * frame back through house()/parse(). The Python model in msg_model.py
 * accepted this; this test checks the C code itself, state and all.
 *
 *   python3 ../gen_assets.py /tmp/aprsmsg_assets.bin /tmp/aprsmsg_assets.h
 *   cc -std=gnu11 -fno-builtin -Wall -Wextra -I../.. \
 *      handoff_host_test.c -o /tmp/handoff_host_test
 *   /tmp/handoff_host_test /tmp/aprsmsg_assets.bin
 *
 * Exit status 0 = the ack stopped the retries on both send paths.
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
#define APP_SRC "../aprsmsg_app.c"
#endif
#include APP_SRC

static uint8_t h_assets[8192];
static size_t h_assets_len;
static uint32_t h_now_ms = 100000;
static uint32_t h_cycles;
static int h_tx_count;
static uint8_t h_key = APP_KEY_INVALID;

static uint32_t h_ticks_ms(void) { return h_now_ms; }
static uint32_t h_clk(void) { return h_cycles += 50000; } /* bit waits pass */
static int h_key_script;        /* app_main exit test: scripted keys */
static bool h_green_at_key2;
static uint16_t h_q_len;        /* frame queued into app_main's rxbuf */
static uint8_t h_q_info;
static uint8_t h_q_frame[RX_MAX];
static uint8_t h_get_key(void); /* defined with the LED state below */
static uint8_t h_tx_state(void) { return 0; }
static uint32_t h_tx_freq(void) { return 14439000; }
static void h_noop(void) {}
static void h_noop_bool(bool b) { (void)b; }
static int h_beeps;
static void h_play_tone(uint16_t hz, uint16_t ms) { (void)hz; (void)ms; h_beeps++; }

/* LED / BK4819 GPIO simulation (v0.3.7, TX/RX semantics v0.3.8): the resident drives REG_33
 * from a RAM shadow (0x90xx: RX enable + VHF LNA in RX, PA added for
 * TX, green bit from the API led call); the shadow never holds the red
 * bit, so a resident shadow write (tx_set_params / tx_end / led) turns
 * red off. The app sets red by reading REG_33 back and writing it with
 * the red bit (0x0001) set, as CW Keyer does. h_reg33 is the hardware
 * register; h_shadow is the resident copy. */
#define H_GPIO_PA    0x0020u
#define H_GPIO_GREEN 0x0002u
#define H_GPIO_RED   0x0001u
static uint16_t h_shadow, h_reg33;
static bool h_red_during_tx;    /* red bit seen at tx_tone / tone writes */
static int h_led_calls;
static void h_led(bool on)
{
    h_led_calls++;
    if (on) h_shadow |= H_GPIO_GREEN;
    else    h_shadow &= (uint16_t)~H_GPIO_GREEN;
    h_reg33 = h_shadow;                  /* resident shadow write */
}
static uint16_t h_bk_read(uint8_t r) { return r == 0x33 ? h_reg33 : 0; }
static void h_bk_write(uint8_t r, uint16_t v)
{
    if (r == 0x33) h_reg33 = v;
    if ((r == 0x70 || r == 0x71) && (h_reg33 & H_GPIO_RED))
        h_red_during_tx = true;          /* tones playing, red on */
}
static void h_tx_set_params(void)
{
    h_shadow |= H_GPIO_PA;
    h_reg33 = h_shadow;
}
static void h_tx_end(void)
{
    h_shadow &= (uint16_t)~H_GPIO_PA;
    h_reg33 = h_shadow;                  /* red off with the PA */
}
static void h_tx_tone(uint16_t hz)
{
    (void)hz;
    h_tx_count++;
    if (h_reg33 & H_GPIO_RED) h_red_during_tx = true;
}
static uint8_t h_get_key(void)
{
    if (!h_key_script) return h_key;
    /* exit test: slot 1 parses the queued message (no green latch:
     * the stub sample source is silence, so nothing is receiving),
     * then EXIT (inbox -> main), release, EXIT (quit) */
    switch (h_key_script++) {
    case 1:  /* app_main has pointed g.rxbuf at its stack by now */
             memcpy(g.rxbuf, h_q_frame, h_q_len);
             g.rxLen = h_q_len;
             g.rxInfo = h_q_info;
             return APP_KEY_INVALID;
    case 2:  h_green_at_key2 = (h_reg33 & H_GPIO_GREEN) != 0;
             return APP_KEY_EXIT;
    case 3:  return APP_KEY_INVALID;
    default: return APP_KEY_EXIT;
    }
}
static uint16_t h_af_sample(void) { return 2048; }
static int16_t h_handoff_read(void *buf, uint8_t len, char *from)
{ (void)buf; (void)len; (void)from; return 0; }
static void h_set_af(uint8_t m) { (void)m; }
/* last drawn screen: print_tiny rows by y, for display assertions */
static char h_screen[64][40];
static void h_print_tiny(const char *s, uint8_t x, uint8_t y, bool sb, bool f)
{ (void)x; (void)sb; (void)f;
  if (y < 64) { strncpy(h_screen[y], s, 39); h_screen[y][39] = 0; } }
static void h_draw_freq(uint32_t f, uint8_t x, uint8_t l)
{ (void)f; (void)x; (void)l; }
static void h_cfg_load(uint8_t *buf, uint8_t len) { memset(buf, 0, len); }
static void h_cfg_save(const uint8_t *buf, uint8_t len)
{ (void)buf; (void)len; }
static bool h_handoff(const char *name, const void *buf, uint8_t len)
{ (void)name; (void)buf; (void)len; return false; }

/* asset_read serves the real assets, with the profile block replaced by
 * the user's settings: own VA3EMQ-7, dest VA3EFZ-7, WIDE1-1, "Hello". */
static uint16_t h_asset_read(uint16_t off, void *buf, uint16_t len)
{
    uint8_t p[APRSMSG_PROFILE_LEN];
    const uint32_t magic = APRSMSG_PROFILE_MAGIC;
    memset(p, ' ', sizeof p);
    memcpy(p, &magic, 4);
    p[APRSMSG_PROFILE_MSG_LEN] = 5;
    p[APRSMSG_PROFILE_ROUTE] = (1u << 4) | 7u;    /* WIDE1-1, own SSID 7 */
    p[APRSMSG_PROFILE_DROUTE] = (4u << 4) | 7u;   /* twist 0, dest SSID 7 */
    p[APRSMSG_PROFILE_LEVEL] = 66;
    p[APRSMSG_PROFILE_MSGNUM] = 1;
    p[APRSMSG_PROFILE_RESERVED] = 0;
    p[APRSMSG_PROFILE_OWN_LEN] = 6;
    memcpy(p + APRSMSG_PROFILE_OWN, "VA3EMQ", 6);
    p[APRSMSG_PROFILE_DST_LEN] = 6;
    memcpy(p + APRSMSG_PROFILE_DST, "VA3EFZ", 6);
    memcpy(p + APRSMSG_PROFILE_MSG, "Hello", 5);
    uint8_t *o = buf;
    for (uint16_t i = 0; i < len; i++) {
        uint16_t at = (uint16_t)(off + i);
        o[i] = at < sizeof p ? p[at]
             : at < h_assets_len ? h_assets[at] : 0;
    }
    return len;
}

static app_api_t h_api;
static uint8_t h_rxbuf[RX_MAX], h_sent[FRAME_MAX], h_ownDst[14];
static char h_msg[MSG_MAX + 1], h_inbox[MSG_MAX + 1];
static char h_inboxFrom[CALL_MAX], h_ackTo[CALL_MAX];

static void setup(void)
{
    memset(&h_api, 0, sizeof h_api);
    h_api.ticks_ms = h_ticks_ms;
    h_api.cycles_48mhz = h_clk;
    h_api.get_key = h_get_key;
    h_api.tx_state = h_tx_state;
    h_api.tx_freq = h_tx_freq;
    h_api.tx_set_params = h_tx_set_params;
    h_api.tx_end = h_tx_end;
    h_api.display_clear = h_noop;
    h_api.blit_full = h_noop;
    h_api.backlight_on = h_noop;
    h_api.af_capture_open = h_noop;
    h_api.af_capture_close = h_noop;
    h_api.af_capture_sample = h_af_sample;
    h_api.handoff_read = h_handoff_read;
    h_api.tx_mute = h_noop_bool;
    h_api.audio_path = h_noop_bool;
    h_api.led = h_led;
    h_api.play_tone = h_play_tone;      /* v1.0.1 new-message beep */
    h_api.tones_off_rx = h_noop;
    h_api.bk_read = h_bk_read;
    h_api.bk_write = h_bk_write;
    h_api.tx_tone = h_tx_tone;
    h_api.set_af = h_set_af;
    h_api.print_tiny = h_print_tiny;
    h_api.draw_frequency = h_draw_freq;
    h_api.cfg_load = h_cfg_load;
    h_api.cfg_save = h_cfg_save;
    h_api.handoff = h_handoff;
    h_api.asset_read = h_asset_read;

    memset(&g, 0, sizeof g);
    g.A = &h_api;
    g.clk = h_clk;
    g.rxbuf = h_rxbuf; g.sentFrm = h_sent;
    g.msg = h_msg; g.inbox = h_inbox; g.ownDst = h_ownDst;
    g.inboxFrom = h_inboxFrom; g.ackTo = h_ackTo;
    g.held_key = APP_KEY_INVALID;
    g.running = true;
    h_tx_count = 0;
    h_shadow = 0x9044;                   /* resident RX state: RX + VHF LNA */
    h_reg33 = h_shadow;
    h_red_during_tx = false;
    h_led_calls = 0;
    h_key_script = 0;
    h_green_at_key2 = false;
    h_key = APP_KEY_INVALID;
    memset(h_screen, 0, sizeof h_screen);
    loadSettings();
}

static uint8_t *put_addr(uint8_t *o, const char *call, uint8_t ssid, bool last)
{
    for (int i = 0; i < 6; i++)
        *o++ = (uint8_t)((call[i] ? call[i] : ' ') << 1);
    *o++ = (uint8_t)(0x60u | (ssid << 1) | (last ? 1u : 0u));
    return o;
}

/* Queue a frame from VA3EFZ-7 via WIDE1-1 exactly as accept() does
 * (FCS stripped), then run one housekeeping slot. */
static void feed(const char *addressee, const uint8_t *text, size_t text_len)
{
    uint8_t *o = h_rxbuf;
    o = put_addr(o, "APK005", 0, false);          /* TH-D75 tocall */
    o = put_addr(o, "VA3EFZ", 7, false);
    o = put_addr(o, "WIDE1", 1, true);
    *o++ = 0x03; *o++ = 0xF0;
    g.rxInfo = (uint8_t)(o - h_rxbuf);
    *o++ = ':';
    size_t alen = strlen(addressee);
    memcpy(o, addressee, alen); o += alen;
    while (alen++ < 9) *o++ = ' ';
    *o++ = ':';
    memcpy(o, text, text_len); o += text_len;
    g.rxLen = (uint16_t)(o - h_rxbuf);
    house(false);
}

static int fails;
static void check(const char *label, bool ok)
{
    printf("%-44s %s\n", label, ok ? "ok" : "FAIL");
    if (!ok) fails++;
}

/* One full cycle: send (handoff or PTT), verify the sent frame and the
 * wait state, feed the ack, verify it stops the retries. */
static void cycle(const char *label, bool handoff, const char *ack_text)
{
    setup();
    check("profile loaded (own/dst/ssids)",
          g.profileOk && g.ownLen == 6 && g.dstLen == 6 &&
          g.ownSsid == 7 && g.dstSsid == 7 && g.msgLen == 5);
    if (handoff) {                 /* APRS CFG SEND: number handed over */
        g.nextNum = 1;
        g.sendReqAt = h_now_ms | 1u;
        h_now_ms += 100;           /* listen() slots pass */
        house(false);
    } else {                       /* direct PTT in APRS MSG */
        g.nextNum = 1;
        h_key = APP_KEY_PTT;
        house(false);              /* pollKeys requests the send */
        h_key = APP_KEY_INVALID;
        h_now_ms += 100;
        house(false);              /* send goes out */
    }
    /* sent frame: VA3EMQ-7>APZK5,WIDE1-1::VA3EFZ-7 :Hello{01 */
    bool frame_ok = g.sentLen > 23 &&
        memcmp(g.sentFrm + 23, ":VA3EFZ-7 :Hello{01", 19) == 0 &&
        g.sentLen == 23 + 19 + 2;
    printf("%-44s sentLen=%u ackState=%d ackNum=%d tx=%d\n", label,
           g.sentLen, g.ackState, g.ackNum, h_tx_count);
    check("sent frame addressee/text/number", frame_ok);
    check("waiting for ack #01", g.ackState == ACK_WAIT && g.ackNum == 1);
    feed("VA3EMQ-7", (const uint8_t *)ack_text, strlen(ack_text));
    printf("%-44s ackState=%d inboxFromLen=%u inbox=\"%.*s\"\n", label,
           g.ackState, g.inboxFromLen, g.inboxLen, g.inbox);
    check("ack accepted, no inbox", g.ackState == ACK_OK && !g.inboxFromLen);
    /* 40 s later: no retry transmission */
    int before = h_tx_count;
    h_now_ms += 40000;
    house(false);
    check("no retry after ack", h_tx_count == before);
    h_now_ms += 100000;
}

/* A D75-style incoming message ("Hi from D75{03" + Kenwood CR) must land
 * in the inbox, switch the screen to it (drawn rows checked), and be
 * auto-acked ~0.9 s later. Driven in the three states the radio can be
 * in when a reply arrives: idle, waiting for our ack, ack accepted. */
static void incoming(const char *label, int state)
{
    setup();
    if (state) {                       /* send ours first (handoff path) */
        g.nextNum = 1;
        g.sendReqAt = h_now_ms | 1u;
        h_now_ms += 100;
        house(false);
        if (state == 2)                /* ack accepted before the reply */
            feed("VA3EMQ-7", (const uint8_t *)"ack01\r", 6);
    }
    int tx_before = h_tx_count;
    feed("VA3EMQ-7", (const uint8_t *)"Hi from D75{03\r", 15);
    printf("%-44s screen=%d inboxFrom=%.*s-%u inbox=\"%.*s\" ackAt=%s\n",
           label, g.screen, g.inboxFromLen, g.inboxFrom, g.inboxSsid,
           g.inboxLen, g.inbox, g.ackAt ? "set" : "clear");
    check("inbox stored, sender kept",
          g.inboxFromLen == 6 && memcmp(g.inboxFrom, "VA3EFZ", 6) == 0 &&
          g.inboxSsid == 7);
    check("inbox text, {03 split off",
          g.inboxLen == 11 && memcmp(g.inbox, "Hi from D75", 11) == 0);
    check("screen switched to inbox", g.screen == SCR_INBOX);
    check("drawn: From header + text rows",
          strcmp(h_screen[10], "From VA3EFZ-7") == 0 &&
          strcmp(h_screen[17], "Hi from D75") == 0);
    check("auto-ack scheduled", g.ackAt != 0 && g.ackPendNum == 3);
    if (state == 1)
        check("still waiting for our ack", g.ackState == ACK_WAIT);
    if (state == 2)
        check("ack state kept", g.ackState == ACK_OK);
    h_now_ms += 1000;                  /* auto-ack delay passes */
    house(false);
    check("auto-ack transmitted", h_tx_count == tx_before + 1);
    check("auto-ack frame :VA3EFZ-7 :ack03",
          memcmp(g.rxbuf + 23, ":VA3EFZ-7 :ack03", 16) == 0);
    check("inbox screen survives auto-ack TX",
          g.screen == SCR_INBOX &&
          strcmp(h_screen[17], "Hi from D75") == 0);
    h_now_ms += 100000;
}

/* Addressee variants a D75 might send: no SSID (accepted), wrong SSID
 * (a different station: ignored), unnumbered text (shown, not acked),
 * reply-ack style "{03}" suffix (shown; number not split, not acked). */
static void incoming_variants(void)
{
    setup();
    feed("VA3EMQ", (const uint8_t *)"No SSID{04\r", 11);
    check("addressee without SSID shown + acked",
          g.screen == SCR_INBOX && g.ackPendNum == 4);
    h_now_ms += 100000;

    setup();
    feed("VA3EMQ-9", (const uint8_t *)"Wrong SSID{04\r", 14);
    check("addressee wrong SSID ignored",
          g.screen == SCR_MAIN && !g.inboxFromLen && !g.ackAt);
    h_now_ms += 100000;

    setup();
    feed("VA3EMQ-7", (const uint8_t *)"Unnumbered\r", 11);
    check("unnumbered shown, not acked",
          g.screen == SCR_INBOX && g.inboxLen == 10 && !g.ackAt);
    h_now_ms += 100000;

    setup();
    feed("VA3EMQ-7", (const uint8_t *)"Reply ack{03}\r", 14);
    printf("%-44s inbox=\"%.*s\" ackAt=%s\n", "reply-ack {03} suffix",
           g.inboxLen, g.inbox, g.ackAt ? "set" : "clear");
    check("reply-ack suffix shown (not acked)",
          g.screen == SCR_INBOX && !g.ackAt);
    h_now_ms += 100000;
}

/* ---- full-frame feeds through accept()/isUI() and hdlcBit() ----
 * feed() above sets g.rxInfo by hand, so the info-offset computation
 * (digipeater addresses!) and the HDLC/FCS layer were never host-tested
 * in C. These build complete AX.25 frames from the D75 (dest APK102,
 * source VA3EFZ-7) with a path, control/PID, info and FCS, and queue
 * them exactly as a slicer would. A D75-originated message uses the
 * D75's configured path (typically WIDE1-1,WIDE2-1) while its ack to
 * our DIRECT message may not - the shapes below separate the two. */
typedef struct { const char *call; uint8_t ssid; bool hbit; } digi_t;

static uint8_t *put_addr_h(uint8_t *o, const char *call, uint8_t ssid,
                           bool last, bool hbit)
{
    for (int i = 0; i < 6; i++)
        *o++ = (uint8_t)((call[i] ? call[i] : ' ') << 1);
    *o++ = (uint8_t)((hbit ? 0x80u : 0x60u) | (ssid << 1) | (last ? 1u : 0u));
    return o;
}

/* Build dest+source+path+UI+info+FCS into buf; returns total length.
 * *info_off gets the info offset a correct parser must find. */
static uint16_t build_frame(uint8_t *buf, const digi_t *path, int npath,
                            const char *addressee, const char *text,
                            uint16_t *info_off)
{
    uint8_t *o = buf;
    o = put_addr_h(o, "APK102", 0, false, false);   /* TH-D75 tocall */
    o = put_addr_h(o, "VA3EFZ", 7, npath == 0, false);
    for (int i = 0; i < npath; i++)
        o = put_addr_h(o, path[i].call, path[i].ssid,
                       i == npath - 1, path[i].hbit);
    *o++ = 0x03; *o++ = 0xF0;
    *info_off = (uint16_t)(o - buf);
    *o++ = ':';
    size_t alen = strlen(addressee);
    memcpy(o, addressee, alen); o += alen;
    while (alen++ < 9) *o++ = ' ';
    *o++ = ':';
    size_t tlen = strlen(text);
    memcpy(o, text, tlen); o += tlen;
    uint16_t c = 0xFFFFu;
    for (uint8_t *p = buf; p < o; p++) c = crcByte(c, *p);
    c ^= 0xFFFFu;
    *o++ = (uint8_t)c; *o++ = (uint8_t)(c >> 8);
    return (uint16_t)(o - buf);
}

/* Queue via accept() (isUI + FCS strip), then one housekeeping slot.
 * Returns the rxInfo accept() computed (0 = frame rejected). */
static uint8_t feed_accept(const digi_t *path, int npath,
                           const char *addressee, const char *text,
                           uint16_t *want_info)
{
    static uint8_t frame[RX_MAX];
    uint16_t n = build_frame(frame, path, npath, addressee, text, want_info);
    sl_t m;
    memset(&m, 0, sizeof m);
    memcpy(m.buf, frame, n);
    m.n = n;
    accept(&m);
    uint8_t got = g.rxLen ? g.rxInfo : 0;
    house(false);
    return got;
}

/* One D75 message shape: must land in the inbox and schedule an auto-ack
 * for message number num (0 = unnumbered, no ack expected). */
static void shape(const char *label, const digi_t *path, int npath,
                  const char *addressee, const char *text, int num)
{
    setup();
    uint16_t want;
    uint8_t got = feed_accept(path, npath, addressee, text, &want);
    printf("%-44s rxInfo=%u want=%u screen=%d inbox=\"%.*s\" ackAt=%s\n",
           label, got, want, g.screen, g.inboxLen, g.inbox,
           g.ackAt ? "set" : "clear");
    check("accept() found info offset", got == want);
    check("message displayed in inbox",
          g.screen == SCR_INBOX && g.inboxFromLen == 6 &&
          memcmp(g.inboxFrom, "VA3EFZ", 6) == 0 && g.inboxSsid == 7);
    if (num)
        check("auto-ack scheduled, right number",
              g.ackAt != 0 && g.ackPendNum == num);
    else
        check("no auto-ack (unnumbered)", !g.ackAt);
    h_now_ms += 100000;
}

static void path_shapes(void)
{
    static const digi_t w1[]   = {{"WIDE1", 1, false}};
    static const digi_t w12[]  = {{"WIDE1", 1, false}, {"WIDE2", 1, false}};
    static const digi_t w12h[] = {{"WIDE1", 1, true},  {"WIDE2", 1, false}};
    static const digi_t w12hh[]= {{"WIDE1", 1, true},  {"WIDE2", 1, true}};
    static const digi_t real[] = {{"VA3XYZ", 1, true}, {"WIDE2", 1, false}};
    static const digi_t eight[]= {{"WIDE1",1,true},{"WIDE2",1,true},
                                  {"VA3AAA",1,true},{"VA3BBB",2,true},
                                  {"VA3CCC",3,true},{"VA3DDD",4,true},
                                  {"VA3EEE",5,true},{"VA3FFF",6,false}};
    shape("msg DIRECT (no digi)", NULL, 0, "VA3EMQ-7", "Hi from D75{03\r", 3);
    shape("msg via WIDE1-1", w1, 1, "VA3EMQ-7", "Hi from D75{03\r", 3);
    shape("msg via WIDE1-1,WIDE2-1", w12, 2, "VA3EMQ-7",
          "Hi from D75{03\r", 3);
    shape("msg via WIDE1-1*,WIDE2-1", w12h, 2, "VA3EMQ-7",
          "Hi from D75{03\r", 3);
    shape("msg via WIDE1-1*,WIDE2-1*", w12hh, 2, "VA3EMQ-7",
          "Hi from D75{03\r", 3);
    shape("msg via real digi callsign", real, 2, "VA3EMQ-7",
          "Hi from D75{03\r", 3);
    shape("msg via 8 digis (AX.25 max)", eight, 8, "VA3EMQ-7",
          "Hi from D75{03\r", 3);
    shape("msg WIDE path, addressee no SSID", w12, 2, "VA3EMQ",
          "Hi from D75{03\r", 3);
    /* longest APRS message text: 67 chars + {NN + CR */
    shape("msg 67-char text, WIDE1-1,WIDE2-1", w12, 2, "VA3EMQ-7",
          "0123456789012345678901234567890123456789012345678901234567890123456"
          "{03\r", 3);
    /* formats that must at least display */
    shape("msg reply-ack {03}AB, WIDE path", w12, 2, "VA3EMQ-7",
          "Hi from D75{03}AB\r", 0);
    shape("msg single-digit {3, WIDE path", w12, 2, "VA3EMQ-7",
          "Hi from D75{3\r", 0);
    shape("msg unnumbered, WIDE path", w12, 2, "VA3EMQ-7",
          "Hi from D75\r", 0);

    /* An ack carrying the WIDE path, while we wait: if this is accepted,
     * ack acceptance on air proves nothing about path handling either
     * way; if it were rejected, path would explain everything. */
    setup();
    g.nextNum = 1;
    g.sendReqAt = h_now_ms | 1u;
    h_now_ms += 100;
    house(false);
    uint16_t want;
    uint8_t got = feed_accept(w12, 2, "VA3EMQ-7", "ack01\r", &want);
    printf("%-44s rxInfo=%u want=%u ackState=%d\n",
           "ack01<CR> via WIDE1-1,WIDE2-1", got, want, g.ackState);
    check("ack via WIDE path accepted", g.ackState == ACK_OK);
    h_now_ms += 100000;
}

/* Bit-stream feed through hdlcBit(): TX-delay flags, stuffed frame bits
 * LSB first, closing flag - everything below the demodulator. */
static void feed_hdlc(const digi_t *path, int npath,
                      const char *addressee, const char *text)
{
    static uint8_t frame[RX_MAX];
    uint16_t want;
    uint16_t n = build_frame(frame, path, npath, addressee, text, &want);
    sl_t m;
    memset(&m, 0, sizeof m);
    for (int f = 0; f < 40; f++)            /* TX delay: flags */
        for (int i = 0; i < 8; i++) hdlcBit(&m, (0x7Eu >> i) & 1u);
    int ones = 0;
    for (uint16_t k = 0; k < n; k++) {
        uint8_t v = frame[k];
        for (int i = 0; i < 8; i++) {
            uint8_t b = (uint8_t)(v & 1u);
            v >>= 1;
            hdlcBit(&m, b);
            if (!b) ones = 0;
            else if (++ones == 5) { hdlcBit(&m, 0); ones = 0; }
        }
    }
    for (int i = 0; i < 8; i++) hdlcBit(&m, (0x7Eu >> i) & 1u);
    house(false);
}

static void hdlc_shapes(void)
{
    static const digi_t w12[] = {{"WIDE1", 1, false}, {"WIDE2", 1, false}};
    setup();
    feed_hdlc(w12, 2, "VA3EMQ-7", "Hi from D75{03\r");
    printf("%-44s screen=%d inbox=\"%.*s\" ackAt=%s\n",
           "HDLC bits: msg WIDE1-1,WIDE2-1", g.screen, g.inboxLen,
           g.inbox, g.ackAt ? "set" : "clear");
    check("HDLC-fed WIDE-path message displayed + acked",
          g.screen == SCR_INBOX && g.ackAt != 0 && g.ackPendNum == 3);
    h_now_ms += 100000;

    setup();
    feed_hdlc(w12, 2, "VA3EMQ-7",
              "012345678901234567890123456789012345678901234567890123456789"
              "0123456{03\r");
    printf("%-44s screen=%d inboxLen=%u ackAt=%s\n",
           "HDLC bits: 67-char msg, WIDE path", g.screen, g.inboxLen,
           g.ackAt ? "set" : "clear");
    check("HDLC-fed 67-char message displayed + acked",
          g.screen == SCR_INBOX && g.inboxLen == MSG_MAX &&
          g.ackAt != 0 && g.ackPendNum == 3);
    h_now_ms += 100000;
}

/* Exact bench sequences from the v0.3.3 regression report: both radios'
 * message-number sequences are small, so the D75's reply number equals
 * the number of our just-acked message. The dedup state (sender +
 * number, merged ackedAt timestamp) must not classify that reply as a
 * duplicate: it must display and be auto-acked. Earlier tests used
 * ack01 followed by reply {03 and could not see a collision. */
static void bench_send(uint8_t num)
{
    g.nextNum = num;
    g.sendReqAt = h_now_ms | 1u;
    h_now_ms += 100;
    house(false);
}

static void bench_reply(const char *label, const char *text, int num,
                        const char *ack_frame)
{
    int tx_before = h_tx_count;
    feed("VA3EMQ-7", (const uint8_t *)text, strlen(text));
    printf("%-44s screen=%d inbox=\"%.*s\" ackAt=%s ackPendNum=%u\n",
           label, g.screen, g.inboxLen, g.inbox,
           g.ackAt ? "set" : "clear", g.ackPendNum);
    check("reply displayed in inbox",
          g.screen == SCR_INBOX && g.inboxFromLen == 6 &&
          memcmp(g.inboxFrom, "VA3EFZ", 6) == 0 && g.inboxSsid == 7 &&
          strcmp(h_screen[10], "From VA3EFZ-7") == 0);
    check("reply auto-ack scheduled",
          g.ackAt != 0 && g.ackPendNum == num);
    h_now_ms += 1000;                  /* auto-ack delay passes */
    house(false);
    check("reply auto-ack transmitted", h_tx_count == tx_before + 1);
    check("reply auto-ack frame",
          memcmp(g.rxbuf + 23, ack_frame, strlen(ack_frame)) == 0);
    h_now_ms += 100000;
}

static void bench_sequences(void)
{
    /* send #01 -> ack01<CR> accepted -> D75 message {01 */
    setup();
    bench_send(1);
    feed("VA3EMQ-7", (const uint8_t *)"ack01\r", 6);
    check("bench1 ack01 accepted", g.ackState == ACK_OK);
    bench_reply("bench1 reply {01 after ack01",
                "Hi from D75{01\r", 1, ":VA3EFZ-7 :ack01");

    /* send #02 -> ack02<CR> accepted -> D75 message {02 */
    setup();
    bench_send(2);
    feed("VA3EMQ-7", (const uint8_t *)"ack02\r", 6);
    check("bench2 ack02 accepted", g.ackState == ACK_OK);
    bench_reply("bench2 reply {02 after ack02",
                "Hi from D75{02\r", 2, ":VA3EFZ-7 :ack02");

    /* message {01 with no prior send/ack (fresh profile, first frame) */
    setup();
    check("fresh state: dedup fields zero",
          g.ackedAt == 0 && g.ackedNum == 0 && g.ackToLen == 0);
    bench_reply("bench3 reply {01, no prior ack",
                "Hi from D75{01\r", 1, ":VA3EFZ-7 :ack01");

    /* control: reply number differs from the acked number */
    setup();
    bench_send(1);
    feed("VA3EMQ-7", (const uint8_t *)"ack01\r", 6);
    bench_reply("bench4 reply {07 after ack01 (control)",
                "Hi from D75{07\r", 7, ":VA3EFZ-7 :ack07");

    /* two incoming in a row, same number: the second (a retry copy)
     * still displays; dedup only suppresses the second auto-ack. */
    setup();
    feed("VA3EMQ-7", (const uint8_t *)"First{05\r", 9);
    check("first {05 displayed + ack scheduled",
          g.screen == SCR_INBOX && g.ackAt != 0 && g.ackPendNum == 5);
    h_now_ms += 1000;
    house(false);                      /* auto-ack goes out */
    int tx_before = h_tx_count;
    feed("VA3EMQ-7", (const uint8_t *)"Retry{05\r", 9);
    printf("%-44s screen=%d inbox=\"%.*s\" ackAt=%s\n",
           "second {05 within dedup minute", g.screen,
           g.inboxLen, g.inbox, g.ackAt ? "set" : "clear");
    check("retry {05 still displayed",
          g.screen == SCR_INBOX && g.inboxLen == 5 &&
          memcmp(g.inbox, "Retry", 5) == 0);
    check("retry {05 auto-ack deduped", !g.ackAt);
    h_now_ms += 1000;
    house(false);
    check("no second auto-ack TX", h_tx_count == tx_before);
    h_now_ms += 100000;

    /* two incoming in a row, different numbers, second inside the 10 s
     * rate-limit window: displays; its auto-ack must not be lost. */
    setup();
    feed("VA3EMQ-7", (const uint8_t *)"First{05\r", 9);
    h_now_ms += 1000;
    house(false);                      /* auto-ack {05 goes out */
    tx_before = h_tx_count;
    feed("VA3EMQ-7", (const uint8_t *)"Second{06\r", 10);
    printf("%-44s screen=%d inbox=\"%.*s\" ackAt=%s ackPendNum=%u\n",
           "second {06 inside rate window", g.screen,
           g.inboxLen, g.inbox, g.ackAt ? "set" : "clear", g.ackPendNum);
    check("second {06 displayed",
          g.screen == SCR_INBOX && g.inboxLen == 6 &&
          memcmp(g.inbox, "Second", 6) == 0);
    h_now_ms += 1000;                  /* ack delay passes, rate not yet */
    house(false);
    check("second {06 auto-ack deferred, not dropped", g.ackAt != 0);
    h_now_ms += 9500;                  /* rate window ends (house runs
                                          every 50 ms on the radio) */
    house(false);
    check("second {06 auto-ack eventually sent",
          h_tx_count == tx_before + 1 &&
          memcmp(g.rxbuf + 23, ":VA3EFZ-7 :ack06", 16) == 0);
    h_now_ms += 100000;
}

/* ---- key 6 / screen-toggle sequences, as the user drives them ----
 * Complaint on v0.3.4: "6 inbox is not working. I can only see last
 * received MSG or just sent MSG on screen." Receiving auto-switches to
 * the inbox screen and the inbox holds only the most recent message
 * (RAM only: a relaunch, e.g. returning from APRS CFG, empties it), so
 * the sequences below pin down what key 6 must do from every screen -
 * including with an empty inbox, where it must still give feedback
 * ("No message") instead of appearing dead. */
static void press(uint8_t key)
{
    h_key = key;
    house(false);                      /* pollKeys sees a fresh press */
    h_now_ms += 100;                   /* slots pass (send request due) */
    h_key = APP_KEY_INVALID;
    house(false);                      /* release: next press is fresh */
    h_now_ms += 600;                   /* past the post-TX key blanking */
}

static void key_sequences(void)
{
    /* launch, nothing received yet: 6 must open the (empty) inbox */
    setup();
    g.dirty = true;                    /* listen() sets this at launch */
    house(false);                      /* first draw: main screen */
    check("launch: main screen, sent text drawn",
          g.screen == SCR_MAIN && strcmp(h_screen[17], "Hello") == 0);
    press(APP_KEY_6);
    printf("%-44s screen=%d header=\"%s\"\n", "6 with empty inbox",
           g.screen, h_screen[10]);
    check("6 with empty inbox opens it, says No message",
          g.screen == SCR_INBOX &&
          strcmp(h_screen[10], "No message") == 0);
    press(APP_KEY_6);
    check("6 again back to main", g.screen == SCR_MAIN &&
          strcmp(h_screen[17], "Hello") == 0);
    press(APP_KEY_6);
    check("6 reopens empty inbox", g.screen == SCR_INBOX);
    press(APP_KEY_EXIT);
    check("EXIT from inbox back to main, still running",
          g.screen == SCR_MAIN && g.running);
    press(APP_KEY_EXIT);
    check("EXIT from main quits", !g.running);
    h_now_ms += 100000;

    /* receive (auto-switch to inbox) -> EXIT -> 6 reopens it -> 6 back */
    setup();
    feed("VA3EMQ-7", (const uint8_t *)"Hi from D75{03\r", 15);
    check("receive auto-switches to inbox",
          g.screen == SCR_INBOX &&
          strcmp(h_screen[17], "Hi from D75") == 0);
    press(APP_KEY_EXIT);
    check("EXIT to main (sent text)", g.screen == SCR_MAIN &&
          strcmp(h_screen[17], "Hello") == 0);
    press(APP_KEY_6);
    check("6 reopens last received",
          g.screen == SCR_INBOX &&
          strcmp(h_screen[10], "From VA3EFZ-7") == 0 &&
          strcmp(h_screen[17], "Hi from D75") == 0);
    press(APP_KEY_6);
    check("6 toggles back to main", g.screen == SCR_MAIN);
    h_now_ms += 100000;

    /* send -> ack -> 6 (nothing received: empty inbox, not dead key),
     * then a reply arrives and 6 reopens it after EXIT */
    setup();
    bench_send(1);
    feed("VA3EMQ-7", (const uint8_t *)"ack01\r", 6);
    check("send+ack: main screen, ACK bottom line",
          g.screen == SCR_MAIN && g.ackState == ACK_OK &&
          strcmp(h_screen[49], "ACK #01") == 0);
    press(APP_KEY_6);
    check("6 after ack, empty inbox opens with No message",
          g.screen == SCR_INBOX &&
          strcmp(h_screen[10], "No message") == 0);
    press(APP_KEY_6);
    check("6 back to main after ack", g.screen == SCR_MAIN);
    feed("VA3EMQ-7", (const uint8_t *)"Reply{02\r", 9);
    check("reply auto-switches to inbox",
          g.screen == SCR_INBOX && strcmp(h_screen[17], "Reply") == 0);
    press(APP_KEY_EXIT);
    press(APP_KEY_6);
    check("6 reopens reply", g.screen == SCR_INBOX &&
          strcmp(h_screen[17], "Reply") == 0);
    h_now_ms += 100000;

    /* receive -> send ours -> ack -> 6 still shows the last received.
     * PTT on the inbox screen returns to main without sending. */
    setup();
    feed("VA3EMQ-7", (const uint8_t *)"Hi from D75{03\r", 15);
    h_now_ms += 1000;
    house(false);                      /* auto-ack TX */
    h_now_ms += 600;
    house(false);                      /* slots pass: key sentinel clears */
    int tx_before = h_tx_count;
    press(APP_KEY_PTT);
    check("PTT on inbox: back to main, nothing sent",
          g.screen == SCR_MAIN && h_tx_count == tx_before);
    press(APP_KEY_PTT);                /* main: send ours (#01) */
    check("PTT on main sends, waiting ack",
          h_tx_count == tx_before + 1 && g.ackState == ACK_WAIT);
    feed("VA3EMQ-7", (const uint8_t *)"ack01\r", 6);
    check("ack accepted on main screen",
          g.ackState == ACK_OK && g.screen == SCR_MAIN);
    press(APP_KEY_6);
    check("6 after send+ack shows last received",
          g.screen == SCR_INBOX &&
          strcmp(h_screen[10], "From VA3EFZ-7") == 0 &&
          strcmp(h_screen[17], "Hi from D75") == 0);
    h_now_ms += 100000;

    /* relaunch (return from APRS CFG / reopen app): inbox is RAM-only,
     * so it starts empty - 6 must say so, not appear dead */
    setup();
    g.dirty = true;
    house(false);
    press(APP_KEY_6);
    check("after relaunch 6 opens empty inbox, No message",
          g.screen == SCR_INBOX && !g.inboxFromLen &&
          strcmp(h_screen[10], "No message") == 0);
    h_now_ms += 100000;
}

/* ---- LED indication (v0.3.8, noise debounce v0.3.9): red =
 * transmitting, green = receiving, nothing else. Green lights only
 * on the fourth consecutive busy slot (rxLed() at the listen() slot
 * boundary, busyFor = consecutive busy slots before this one), with
 * a 3-slot hold; noise busy bursts of one to three slots, however
 * often repeated, must never light it, and it never latches on an
 * ack or a stored message. The stubs above simulate the resident
 * REG_33 shadow, so these check the real register writes, including
 * red being cleared by tx_end's shadow rewrite. ---- */
static bool green_on(void) { return (h_reg33 & H_GPIO_GREEN) != 0; }
static bool red_on(void)   { return (h_reg33 & H_GPIO_RED) != 0; }
/* one reception of n consecutive busy slots, as listen() drives it */
static void rx_busy(int n)
{
    for (int i = 0; i < n; i++) rxLed(true, (uint8_t)i);
}
static void rx_idle(int n)
{
    for (int i = 0; i < n; i++) rxLed(false, 0);
}

static void led_sequences(void)
{
    /* noise: isolated and short busy bursts, repeated and scattered,
     * never light green and never write the LED */
    setup();
    rx_idle(1);
    check("green off and unwritten when idle",
          !green_on() && h_led_calls == 0);
    for (int burst = 1; burst <= 3; burst++) {
        rx_busy(burst);                /* 1, 2, then 3 busy slots */
        check("green dark through a short noise burst",
              !green_on() && h_led_calls == 0);
        rx_idle(2);
    }
    for (int i = 0; i < 20; i++) {     /* scattered busy slots */
        rx_busy(2);
        rx_idle(1);
    }
    check("green dark through scattered noise",
          !green_on() && !red_on() && h_led_calls == 0);
    h_now_ms += 100000;

    /* a real reception: dark for the first three busy slots, green
     * from the fourth, held without rewrites, 3-slot hold after the
     * end, then off; an ack-length reception (~10 busy slots) still
     * lights green for most of it */
    setup();
    rx_busy(3);
    check("green dark before the fourth busy slot",
          !green_on() && h_led_calls == 0);
    rxLed(true, 3);
    check("green on from the fourth busy slot",
          green_on() && !red_on() && h_led_calls == 1);
    rxLed(true, 4);
    rxLed(true, 5);
    rxLed(true, 6);
    rxLed(true, 7);
    rxLed(true, 8);
    rxLed(true, 9);                    /* ~10 busy slots: an ack */
    check("green held while receiving (v1.0.1 rewrites each busy slot)",
          green_on() && h_led_calls == 7);
    rx_idle(2);
    check("green held through a short busy gap", green_on());
    rx_busy(4);                        /* gap bridged, still receiving */
    check("green still on after gap",
          green_on() && h_led_calls == 8);
    rx_idle(2);
    check("green still on inside the hold", green_on());
    rx_idle(1);
    check("green off when reception ends", !green_on());
    h_now_ms += 100000;

    /* send: red during the burst, off after; ack accepted: no green
     * latch (reception is over by the time the ack is parsed) */
    setup();
    bench_send(1);
    printf("%-44s reg33=%04x red_during=%d\n", "LED send",
           h_reg33, h_red_during_tx);
    check("red on during TX, off after, green off",
          h_red_during_tx && !red_on() && !green_on());
    feed("VA3EMQ-7", (const uint8_t *)"ack01\r", 6);
    check("ack accepted, no green latch",
          g.ackState == ACK_OK && !green_on() && !red_on());
    press(APP_KEY_6);
    check("key press does not light green", !green_on());
    h_now_ms += 100000;

    /* retry transmission also lights red; wrong-number ack and
     * matched rej: no green latch either way */
    setup();
    bench_send(1);
    h_red_during_tx = false;
    h_now_ms += 30000;                 /* retry due */
    house(false);
    check("red on retry TX, off after",
          h_red_during_tx && !red_on() && g.txCount == 2);
    feed("VA3EMQ-7", (const uint8_t *)"ack07\r", 6);
    check("no green on wrong-number ack", !green_on());
    feed("VA3EMQ-7", (const uint8_t *)"rej01\r", 6);
    check("rej accepted, no green latch",
          g.ackState == ACK_REJ && !green_on());
    h_now_ms += 100000;

    /* incoming message: green while it is on the air, message stored
     * with no latch once reception ends, auto-ack TX red during and
     * both LEDs off after */
    setup();
    rx_busy(10);                       /* frame on the air */
    check("green on during message reception", green_on());
    feed("VA3EMQ-7", (const uint8_t *)"Hi from D75{03\r", 15);
    check("message stored, green only in its hold",
          g.inboxFromLen == 6 && green_on());
    rx_idle(3);
    check("green off after reception, before auto-ack", !green_on());
    h_now_ms += 1000;                  /* auto-ack due */
    house(false);
    check("red on auto-ack TX, LEDs off after",
          h_red_during_tx && !red_on() && !green_on());
    h_now_ms += 100000;

    /* TX takes precedence: green on, send, green off and red during;
     * reception after the transmission relights green at once */
    setup();
    rx_busy(6);
    check("green on before TX", green_on());
    bench_send(1);
    check("TX clears green, red during, both off after",
          h_red_during_tx && !red_on() && !green_on());
    rx_busy(3);
    check("green dark for first slots after TX", !green_on());
    rxLed(true, 3);
    check("green relights for reception after TX", green_on());
    rx_idle(3);
    check("green off again after reception", !green_on());
    h_now_ms += 100000;

    /* frames not for us / own echo: no green latch */
    setup();
    feed("VA3EMQ-9", (const uint8_t *)"Wrong SSID{04\r", 14);
    check("no green on wrong-SSID message", !green_on());
    h_now_ms += 100000;

    /* exit: drive app_main itself with a queued message and scripted
     * keys; the stub sample source is silence, so nothing is
     * receiving and green must never latch; both LEDs off when
     * app_main returns, red never on */
    setup();
    {
        uint8_t *o = h_q_frame;        /* queued by the get_key hook */
        o = put_addr(o, "APK005", 0, false);
        o = put_addr(o, "VA3EFZ", 7, false);
        o = put_addr(o, "WIDE1", 1, true);
        *o++ = 0x03; *o++ = 0xF0;
        h_q_info = (uint8_t)(o - h_q_frame);
        memcpy(o, ":VA3EMQ-7 :Hi{03\r", 17); o += 17;
        h_q_len = (uint16_t)(o - h_q_frame);
    }
    h_key_script = 1;                  /* get_key counts from here */
    app_main(&h_api);
    printf("%-44s green_at_key2=%d reg33=%04x led_calls=%d\n",
           "LED app_main exit", h_green_at_key2, h_reg33, h_led_calls);
    check("no green latch for message inside app_main",
          !h_green_at_key2);
    check("LEDs off when app_main returns",
          !green_on() && !red_on() && !h_red_during_tx);
    h_now_ms += 100000;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s assets.bin\n", argv[0]); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    h_assets_len = fread(h_assets, 1, sizeof h_assets, f);
    fclose(f);

    cycle("handoff SEND, ack01", true, "ack01");
    cycle("handoff SEND, ack01<CR>", true, "ack01\r");
    cycle("direct PTT, ack01", false, "ack01");
    cycle("direct PTT, ack01<CR>", false, "ack01\r");
    incoming("reply while idle", 0);
    incoming("reply while waiting for ack", 1);
    incoming("reply after ack accepted", 2);
    incoming_variants();
    path_shapes();
    hdlc_shapes();
    bench_sequences();
    key_sequences();
    led_sequences();
    printf(fails ? "FAIL: %d check(s)\n" : "all checks ok\n", fails);
    return fails != 0;
}
