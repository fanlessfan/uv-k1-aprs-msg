/* Host test for APRS MSG receive parsing: compiles the real app source
 * against a stub app_api_t and drives parse() directly with crafted
 * ack/reply frames, so the C logic itself - not the Python model in
 * msg_model.py - is what gets checked. Written after the v0.3.3 on-air
 * failure: a TH-D75 ack displayed in the inbox as "ack01" while the app
 * kept waiting and re-sending, even though the model accepted "ack01\r".
 *
 *   cc -std=gnu11 -fno-builtin -Wall -Wextra -I../.. \
 *      parse_host_test.c -o /tmp/parse_host_test
 *   /tmp/parse_host_test
 *
 * Exit status 0 = every case behaved as the table in main() states.
 * The table records current behaviour, including the variants that
 * reproduce the on-air symptom (inbox + still WAIT); when the ack
 * parser is fixed, update the expectations for those rows.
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

static uint32_t h_ticks_ms(void) { return 100000; }
static void h_led(bool on) { (void)on; }   /* green LED: not checked here */
static int h_beeps, h_restores;
static void h_play_tone(uint16_t hz, uint16_t ms) { (void)hz; (void)ms; h_beeps++; }
static void h_tones_off_rx(void) { h_restores++; }
static void h_set_af(uint8_t m) { (void)m; h_restores++; }
static app_api_t h_api;   /* ticks_ms, led and the beep path reach parse() */

static uint8_t h_rxbuf[RX_MAX], h_sent[FRAME_MAX], h_ownDst[14];
static char h_msg[MSG_MAX + 1], h_inbox[MSG_MAX + 1];
static char h_inboxFrom[CALL_MAX], h_ackTo[CALL_MAX];

/* own VA3ABC-7 waiting for ack01 from VA3XYZ-7 (the D75), as on air */
static void setup(void)
{
    memset(&g, 0, sizeof g);
    h_api.ticks_ms = h_ticks_ms;
    h_api.led = h_led;
    h_api.play_tone = h_play_tone;
    h_api.tones_off_rx = h_tones_off_rx;
    h_api.set_af = h_set_af;
    h_beeps = h_restores = 0;
    g.A = &h_api;
    g.rxbuf = h_rxbuf; g.sentFrm = h_sent;
    g.msg = h_msg; g.inbox = h_inbox; g.ownDst = h_ownDst;
    g.inboxFrom = h_inboxFrom; g.ackTo = h_ackTo;
    memset(h_ownDst, ' ', sizeof h_ownDst);
    h_ownDst[0] = 6; memcpy(h_ownDst + 1, "VA3ABC", 6);
    h_ownDst[7] = 6; memcpy(h_ownDst + 8, "VA3XYZ", 6);
    g.ownLen = 6; g.ownSsid = 7;
    g.dstLen = 6; g.dstSsid = 7;
    g.ackState = ACK_WAIT;
    g.ackNum = 1;
    g.nextNum = 2;
    g.screen = SCR_MAIN;
    g.running = true;
}

static uint8_t *put_addr(uint8_t *o, const char *call, uint8_t ssid, bool last)
{
    for (int i = 0; i < 6; i++)
        *o++ = (uint8_t)((call[i] ? call[i] : ' ') << 1);
    *o++ = (uint8_t)(0x60u | (ssid << 1) | (last ? 1u : 0u));
    return o;
}

/* One UI frame from VA3XYZ-7 via WIDE1-1, info = ":VA3ABC-7 :" + text,
 * queued exactly as accept() queues it (FCS already stripped). */
static void feed(const uint8_t *text, size_t text_len)
{
    uint8_t *o = h_rxbuf;
    o = put_addr(o, "APZK5", 0, false);
    o = put_addr(o, "VA3XYZ", 7, false);
    o = put_addr(o, "WIDE1", 1, true);
    *o++ = 0x03; *o++ = 0xF0;
    g.rxInfo = (uint8_t)(o - h_rxbuf);
    memcpy(o, ":VA3ABC-7 :", 11); o += 11;
    memcpy(o, text, text_len); o += text_len;
    g.rxLen = (uint16_t)(o - h_rxbuf);
    parse();
}

static void esc(const char *s, int n)
{
    for (int i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c >= 0x20 && c < 0x7F) putchar(c);
        else printf("<%02x>", c);
    }
}

struct kase { const char *label; const char *text; size_t len;
              int want_state; bool want_inbox; int want_beeps; };

/* v1.0.1: a new inbox message beeps once; an ack/rej never does. */
#define K(label, text, state, inbox) \
    { label, text, sizeof(text) - 1, state, inbox, inbox ? 1 : 0 }

int main(void)
{
    static const struct kase cases[] = {
        /* accepted as the ack today */
        K("ack01",        "ack01",        ACK_OK,   false),
        K("ack01<CR>",    "ack01\r",      ACK_OK,   false),
        K("ack01<CR><LF>","ack01\r\n",    ACK_OK,   false),
        K("ack01<SP><SP>","ack01  ",      ACK_OK,   false),
        K("rej01<CR>",    "rej01\r",      ACK_REJ,  false),
        K("ack01<NUL>",   "ack01\0",      ACK_OK,   false),
        /* reproduce the on-air symptom: inbox + still WAIT */
        K("ack01<FF>",    "ack01\xff",    ACK_WAIT, true),
        K("ack01<CR><FF>","ack01\r\xff",  ACK_WAIT, true),
        K("ACK01",        "ACK01",        ACK_WAIT, true),
        K("<SP>ack01",    " ack01",       ACK_WAIT, true),
        K("ack01{01",     "ack01{01",     ACK_WAIT, true),
        K("ack1",         "ack1",         ACK_WAIT, true),
        K("ack001",       "ack001",       ACK_WAIT, true),
        K("ack01{",       "ack01{",       ACK_WAIT, true),
    };
    int fails = 0;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        const struct kase *k = &cases[i];
        setup();
        feed((const uint8_t *)k->text, k->len);
        bool inbox = g.inboxFromLen != 0;
        bool ok = g.ackState == k->want_state && inbox == k->want_inbox &&
                  h_beeps == k->want_beeps && h_restores == 2 * h_beeps;
        printf("%-16s state=%d inbox=%d autoack=%d beeps=%d  inbox-text=\"",
               k->label, g.ackState, inbox, g.ackAt != 0, h_beeps);
        if (inbox) esc(g.inbox, g.inboxLen);
        printf("\" %s\n", ok ? "" : "  <-- UNEXPECTED");
        if (!ok) fails++;
    }
    /* Beep dedup: same message again (retransmit/digipeater copy) does
     * not beep twice; a different message does; unnumbered likewise. */
    setup();
    feed((const uint8_t *)"hello{02", 8);
    feed((const uint8_t *)"hello{02", 8);
    feed((const uint8_t *)"world{03", 8);
    feed((const uint8_t *)"plain", 5);
    feed((const uint8_t *)"plain", 5);
    printf("%-16s beeps=%d (want 3: hello, world, plain)\n", "beep-dedup", h_beeps);
    if (h_beeps != 3) fails++;
    printf(fails ? "FAIL: %d case(s)\n" : "all cases as tabled\n", fails);
    return fails != 0;
}
