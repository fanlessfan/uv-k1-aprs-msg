/* Copyright 2026 Armel F4HWN
 * https://github.com/armel
 *
 * Demodulator from the APRS RX app,
 * Copyright 2026 Armel F4HWN
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

/*
 * APRS MSG - a directed APRS messenger on the VFO: sends one APRS message
 * (AX.25 UI frame, Bell 202 AFSK 1200 bauds) to another callsign, then
 * listens for the ack and for replies. The companion of APRS TX for talking
 * to one station instead of beaconing a position.
 *
 * This app only transmits and receives. Everything it sends - own and
 * destination callsign + SSID, path, tone level and twist, the message
 * text and the next message number - is configured in APRS CFG, which
 * edits this app's mutable profile asset through the configuration proxy
 * (as APRS Edit edits APRS TX's), and hands off here to send. Key 0 hands
 * off to APRS CFG and returns after editing. The message draft therefore
 * persists in the profile.
 *
 * Frame: OWN-SSID>APZK5,path::DEST-SSID :text{NN - the addressee padded to
 * 9 characters, NN the message number (01-99). The destination, path and
 * UI bytes are AX.25-encoded frame templates in gen_assets.py (assets);
 * the app adds the source, the info field and the FCS.
 *
 * Messenger behaviour: after a send the app waits for the ack. No ack in
 * 30 s resends the same frame (same number), at most three retries, then
 * it gives up ("no ack #NN"). An ackNN or rejNN from the addressee (base
 * callsign match) stops the retries at once ("ACK #NN" / "REJ #NN");
 * trailing spaces and carriage returns are trimmed first, because
 * Kenwood radios append a CR after the ack ("ack04\r") - v0.3.2 required
 * exactly five characters, so a TH-D75's ack was displayed in the inbox
 * as a message and the retries ran on. A
 * message addressed to the own callsign (with the own SSID, or no SSID)
 * is shown (sender + text, the most recent kept in RAM; key 6 toggles
 * between it and the main screen, showing "No message" while the inbox
 * is still empty - it starts empty at every launch) and,
 * when it carries a {NN message number, acked automatically about 0.9 s
 * later once the channel is clear, so the sender stops retrying. The same
 * sender + number is acked at most once a minute and auto-acks are rate
 * limited, so digipeater copies and a sender's retries cannot make this
 * app transmit in a loop. Our own frames heard back through a digipeater
 * are ignored.
 *
 * Robustness, after v0.2 hung on the air transmitting forever: that build
 * masked interrupts while the bits played (as KISS TNC does) but timed
 * them with the API cycle clock, which is built on the 10 ms tick
 * interrupt - with interrupts masked the clock froze inside one 10 ms
 * window and the bit loop waited forever with the carrier on. This build
 * never masks interrupts (as APRS TX, whose transmitter this is), every
 * wait loop has an iteration guard that aborts the transmission, the
 * message frame is counted in exactly one place with a hard cap of four
 * transmissions per send, keys and housekeeping are deferred while a
 * frame is being received (EXIT waits at most three seconds; polling keys
 * every slot punched a ~400 us hole in the sampling every 50 ms, which
 * stopped the demodulator decoding at all - v0.3.1 transmitted fine and
 * never heard the ack), send keys need a fresh press after a
 * transmission, and no state
 * depends on the receiver decoding anything to make progress: with no
 * ack ever decoded the app retries three times, gives up, and stays
 * responsive. Listening is the APRS RX demodulator (PA4 sampled at
 * 9.6 kHz through the resident capture, band-pass, 1200/2200 Hz
 * correlators, per-tone AGC, 3 slicers with their DPLL, NRZI, HDLC, FCS;
 * aprsrx/test/model_rx.py is the reference), run as the main loop, with
 * keys, parsing, timers and the screen in a 50 ms housekeeping slot
 * deferred while a slicer is inside a preamble or a plausible frame (as
 * APRS RX, header check included, so noise rarely defers it), and never
 * by more than three seconds. The backlight stays on while the app is open.
 *
 * LEDs (v0.3.7, TX/RX indication in v0.3.8, noise debounce in
 * v0.3.9): red while transmitting, green while receiving - nothing
 * else. Green follows the demodulator's busy state (a slicer inside
 * a preamble or a frame whose first bytes look like a callsign, the
 * same state that defers housekeeping), checked at each 50 ms slot
 * boundary in listen(). Noise makes
 * busy true a few percent of the time in bursts of a few ms, which
 * blinked green every second or two on air (v0.3.8 lit on any busy
 * slot), so green lights only on the fourth consecutive busy slot
 * (listen()'s busyFor count): a real transmission (TX delay plus
 * frame, busy continuously for ~0.5 s even for a short ack) reaches
 * it in ~200 ms, noise essentially never does, and a short hold
 * after reception ends bridges one-slot gaps inside a transmission.
 * There is no squelch signal in the app API (the
 * resident lights green on squelch-open); busy is the honest
 * equivalent for frame reception. Both LEDs are off when idle and
 * on exit; a transmission turns green off (red takes over).
 * The API only drives the green LED, so red is
 * set by reading REG_33 (the BK4819 GPIO outputs) back and setting its
 * bit, exactly as CW Keyer does: the resident drives that register from
 * a RAM shadow (high byte 0x90) that never holds the red bit, so the
 * read-back is left alone unless it reads 0x90xx, and tx_end's shadow
 * rewrite (PA off) turns red off with the carrier. The blue LED is
 * USB/charging hardware, not firmware.
 *
 * Settings: v0.1/v0.2 kept own/destination/path/number in the local
 * config; v0.3 does not migrate them (the two-app split left no room
 * for the migration code beside the proven demodulator). They are
 * entered once in APRS CFG, which pre-fills the own callsign from the
 * boot message when the profile is empty. The message text was never
 * persisted before v0.3 and starts empty either way.
 *
 * AFSK comes from the BK4829 tone generator exactly as APRS TX keys it:
 * tx_set_params, REG_51 = 0 (no CTCSS/DCS under the AFSK), tx_tone(1200),
 * then the tone frequency REG_71 rewritten at each NRZI transition, bits
 * timed to the cycle (40000 cycles at 48 MHz). tx_mute + tx_end restore
 * RX on every path, then the FM audio path is put back for listening.
 * test/msg_model.py mirrors the frame building, the receive parsing and
 * the send/retry/ack state machine and checks them against the APRS RX
 * app's AX.25 reference.
 *
 * Keys (UV-K5 and UV-K1): PTT or MENU send (while waiting for an ack:
 *   resend now, within the four-transmission cap) - 0 open APRS CFG and
 *   return after editing - 6 show the last message received, or
 *   "No message" if none yet this launch (again: back)
 *   - EXIT quit (from the message view, back to the main screen).
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "../app_api.h"
#include "../aprsmsg_profile.h"
#include "aprsmsg_assets.h"     /* generated by gen_assets.py */

/* ---- sampling: the PA4 capture and the 48 MHz cycle clock are resident
 * (API level 3), as APRS RX ---- */
#define FS             9600u
#define CYC_PER_SAMPLE (48000000u / FS)            /* 5000 */
#define CYC_PER_BIT    (48000000u / 1200u)         /* 40000: exact */
#define HOUSE_EVERY    480u    /* samples between housekeeping slots (50 ms) */
#define BUSY_MAX       60u     /* serve them anyway after 60 busy slots (3 s,
                                  as APRS RX / KISS TNC: a message frame with
                                  TX delay runs well past 1 s on the air, and
                                  forcing housekeeping into it punches a
                                  sampling hole that destroys the decode -
                                  the short ack frame survived, the longer
                                  message frame did not) */

/* ---- messenger timing (signed: compared against int32 differences) ---- */
#define RETRY_MS       30000   /* resend interval while waiting for the ack   */
#define MAX_TX         4u      /* hard cap: 1 send + 3 retries, counted once  */
#define ACK_DELAY_MS   900     /* auto-ack: let the channel settle first      */
#define ACK_DEFER_MS   5000    /* auto-ack dropped if the channel stays busy  */
#define RETRY_DEFER_MS 5000    /* retry goes anyway after this much busy      */
#define SEND_DEFER_MS  2000    /* a manual send waits this long for clear     */
#define ACK_DEDUP_MS   60000   /* same sender + number acked once a minute    */
#define ACK_RATE_MS    10000   /* auto-acks at most one per 10 s              */

/* ---- demodulator (APRS RX, test/model_rx.py class Demod) ---- */
#define BP_B0       5356
#define BP_A1     (-10714)
#define BP_A2       5673
#define AGC_ATT     5      /* peak tracker: attack 1/32 ...                 */
#define AGC_DEC     10     /* ... decay 1/1024 per sample                   */
#define PK_MIN      16     /* as APRS RX / KISS TNC / APRS Digi */
#define PLL_STEP    8192
#define PLL_CTR     36864
#define PLL_SHIFT   2
#define NSL         3
#define PRE_BITS    24u

/* ---- BK4829 ---- */
#define REG_33      0x33   /* GPIO outputs: resident shadow, high byte 0x90    */
#define GPIO_RED    0x0001u /* GPIO5 pin 1, the red LED (green is the API led) */
#define REG_51      0x51   /* sub-audio: 0 = no CTCSS/DCS (BK4819_ExitSubAu)   */
#define REG_70      0x70   /* tone 1: <15> enable, <14:8> gain                */
#define REG_71      0x71   /* tone 1 frequency, Hz x 10.32444                 */
#define F_MARK      12389u /* 1200 Hz: (f * 1353245 + 2^16) >> 17, scale_freq */
#define F_SPACE     22714u /* 2200 Hz                                         */

/* ---- AX.25 / APRS message ---- */
#define TXDELAY_FLAGS 40u  /* 267 ms of flags before the frame                */
#define TAIL_FLAGS  3u
#define CALL_MAX    APRSMSG_CALL_MAX
#define MSG_MAX     APRSMSG_MSG_MAX
#define INFO_MAX    (1u + 9u + 1u + MSG_MAX + 3u)  /* :addressee :text{NN     */
#define PATH_HOPS   2u     /* WIDE entries: 0 = DIRECT, 3 = ARISS alone       */
#define FRAME_MAX   (7u + 7u + PATH_HOPS * 7u + 2u + INFO_MAX + 2u)
#define RX_MAX      192u   /* longest received frame kept (longer: dropped)   */
#define FRAME_MIN   18u    /* 2 addresses + control + PID + FCS               */
#define FCS_GOOD    0xF0B8u

/* Local config, 2 bytes staged (of the 16 available): [0] magic,
 * [1] next message number. Everything else lives in the profile; the
 * number is kept here because an app cannot write its own assets
 * (APRS CFG's SEND hands its number over, see aprsmsg_profile.h). */
#define CFG_MAGIC 0xB4u
#define CFG_LEN   2u

enum { ST_IDLE = 0, ST_DENIED, ST_NOEDIT, ST_TXERR, ST_TX, ST_SETUP }; /* T_STATUS */
enum { SCR_MAIN = 0, SCR_INBOX };
#define KEY_MUST_RELEASE 0xFEu  /* held_key sentinel: wait for a release */
enum { ACK_NONE = 0, ACK_OK, ACK_REJ, ACK_GAVEUP, ACK_WAIT };  /* T_ACKSTATE index */

typedef struct {
    int32_t  dc;
    int32_t  x1, x2, y1, y2;
    int32_t  v[4];                    /* sliding correlator sums          */
    int32_t  pm, ps;                   /* per-tone magnitude peaks (AGC)   */
    uint32_t r, ks;
    int16_t  ring[8][4];
    int8_t   cm[8], cs[48];
} dem_t;
_Static_assert(COS2200==COS1200+COS1200_LEN && offsetof(dem_t,cm)==DEMOD_INIT_LEN &&
               COS1200==DEMOD_INIT+DEMOD_INIT_LEN &&
               sizeof(dem_t)==DEMOD_INIT_LEN+COS1200_LEN+COS2200_LEN,
               "demodulator initialization asset must match dem_t");

typedef struct {
    int32_t  dprev, phase;
    uint16_t n, crc;
    uint8_t  w, last;   /* slicer weights wa<<2 | wb */
    uint8_t  sr, ones, byte, nb;
    uint8_t  inframe, hdr;
    uint8_t  bits;
    bool     pre;
    uint8_t  buf[RX_MAX];
} sl_t;

/* The app state in one struct: a function loads one base address instead of one
 * literal-pool word per global. Bytes first, then the halfword, then words, so
 * fields stay within the Thumb load/store immediate ranges. The big buffers
 * (message, frames, inbox text) live on app_main's stack, reached through
 * pointers: only .bss counts against the 4 KiB overlay. The loader zeroes
 * the overlay (.bss) at every launch, so the fields start at 0. */
static struct {
    uint8_t  path, ownSsid, dstSsid, level, status, screen;
    int8_t   twist;
    uint8_t  ownLen, dstLen, msgLen;
    uint8_t  held_key, ackState, txCount, ackNum, nextNum;
    uint8_t  space, ones, flen, sentLen;
    uint8_t  inboxLen, inboxSsid, inboxFromLen;
    uint8_t  ackToLen, ackToSsid, ackPendNum, ackedNum, rxInfo, inboxHash;
    bool     running, dirty, profileOk;
    uint16_t rxLen;
    const app_api_t *A;
    uint32_t (*clk)(void);                    /* cycles_48mhz, held for the bit loop */
    uint8_t *sentFrm, *rxbuf;                 /* frames (app_main's stack)    */
    char    *msg, *inbox;                    /* texts (app_main's stack)     */
    uint32_t next;                     /* next TX bit edge */
    uint32_t retryAt, ackAt, sendReqAt;
    uint32_t ackedAt;   /* auto-ack dedup + rate limit (one time) */
    uint8_t *ownDst;   /* profile mirror: ownLen, own[6], dstLen, dst[6] */
    char    *inboxFrom, *ackTo;
} g;
#define OWN ((const char *)g.ownDst+1)
#define DST ((const char *)g.ownDst+8)

/* ---- tiny freestanding helpers: GCC may turn small copies into calls ---- */
void *memset(void *d, int c, size_t n) {
    uint8_t *p = d; while (n) p[--n] = (uint8_t)c; return d;
}
void *memcpy(void *d, const void *s, size_t n) {
    uint8_t *p = d; const uint8_t *q = s;
    while (n) { --n; p[n] = q[n]; } return d;
}

/* ---- formatting ---- */

static char *put(char *o,const char *s){ while(*s)*o++=*s++; return o; }
/* Local stubs for the frequent services past the ldr immediate range of
 * the table: one plain bl per call site instead of a literal-pool load. */
__attribute__((noinline))
static void printTiny(const char *s,uint8_t y){ g.A->print_tiny(s,0,y,false,true); }
__attribute__((noinline))
static void assetRead(uint16_t off,void *buf,uint16_t len){ g.A->asset_read(off,buf,len); }
__attribute__((noinline))
static uint32_t ticksMs(void){ return g.A->ticks_ms(); }
__attribute__((noinline))
static bool txDenied(void){ return g.A->tx_state()!=0; }
/* two digits, zero padded (message numbers), by subtraction: no division */
static char *put2(char *o,uint8_t v){
    uint8_t tens=0;
    while(v>=10u){ v=(uint8_t)(v-10u); tens++; }
    *o++=(char)('0'+tens);
    *o++=(char)('0'+v);
    return o;
}
/* "VA3XYZ-7", or "VA3XYZ" when the SSID is 0 */
__attribute__((noinline))
static char *putCall(char *o,const char *call,uint8_t len,uint8_t ssid){
    memcpy(o,call,len); o+=len;
    if(ssid){
        *o++='-';
        if(ssid>=10u){ *o++='1'; ssid=(uint8_t)(ssid-10u); }
        *o++=(char)('0'+ssid);
    }
    return o;
}
static bool callChar(char c){
    return (uint8_t)(c-'A')<=25u || (uint8_t)(c-'0')<=9u;
}
__attribute__((noinline))
static bool eqCall(const char *a,uint8_t alen,const char *b,uint8_t blen){
    if(alen!=blen) return false;
    while(alen--) if(*a++!=*b++) return false;
    return true;
}
/* CRC-16/X.25 (the AX.25 FCS), one byte: shared by sender and receiver. */
__attribute__((noinline))
static uint16_t crcByte(uint16_t c,uint8_t v){
    c^=v;
    for(uint8_t i=0;i<8u;i++) c=(c&1u)?(uint16_t)((c>>1)^0x8408u):(uint16_t)(c>>1);
    return c;
}

/* ---- the frame: dest, source (own callsign + SSID), path, UI, info, FCS.
 * The info field is ":ADDRESSEE :text" plus "{NN" when num is nonzero (a
 * message; an auto-ack passes num 0 and the text "ackNN"). ---- */
__attribute__((noinline))
static void build(uint8_t *f,const char *dst,uint8_t dstLen,uint8_t dstSsid,
                  const char *text,uint8_t textLen,uint8_t num){
    uint8_t k=(uint8_t)(16u+(g.path==3u?1u:g.path)*7u);  /* template length */
    assetRead((uint16_t)(TMPL+g.path*TMPL_STRIDE),f,k);
    for(uint8_t i=0;i<6u;i++) f[7+i]=(uint8_t)((i<g.ownLen?OWN[i]:' ')<<1);
    f[13]|=(uint8_t)(0x60u|(g.ownSsid<<1));  /* template SSID bits are 0,
                                                end bit already in place */
    f[k++]=':';
    char *o=putCall((char *)f+k,dst,dstLen,dstSsid);
    memset(o,' ',(size_t)((char *)f+k+9u-o)); o=(char *)f+k+9u;  /* pad to 9 */
    *o++=':';
    memcpy(o,text,textLen); o+=textLen;
    if(num){ *o++='{'; o=put2(o,num); }
    k=(uint8_t)(o-(char *)f);
    uint16_t c=0xFFFFu;
    for(uint8_t *p=f;p<f+k;p++) c=crcByte(c,*p);
    c^=0xFFFFu;
    f[k++]=(uint8_t)c; f[k++]=(uint8_t)(c>>8);
    g.flen=k;
}

/* ---- AFSK modulator (APRS TX; interrupts stay enabled, see the header) ---- */
static void setTone(void){
    uint32_t v=g.level;
    if(g.space){ v=(v*(uint32_t)(8+g.twist))>>3; if(v>127u) v=127u; }
    uint16_t fr=g.space?F_SPACE:F_MARK;
    g.A->bk_write(REG_71,fr);
    g.A->bk_write(REG_70,(uint16_t)(0x8000u|(v<<8)));
}
/* Wait for the next bit edge. Iteration-guarded: a clock that stops
 * advancing aborts the transmission instead of holding the carrier
 * forever. Shared by sendBit and the tail wait in transmit(). */
__attribute__((noinline))
static void waitBit(void){
    uint32_t guard=0;
    while((int32_t)(g.clk()-g.next)<0){
        if(++guard>200000u){ g.status=ST_TXERR; return; }
    }
}
/* one bit on the air: NRZI (a 0 changes the tone), from the next bit edge */
static void sendBit(uint8_t b){
    waitBit();
    if(!b){ g.space^=1u; setTone(); }
    g.next+=CYC_PER_BIT;
}
/* one byte LSB first; inside the frame, a 0 is stuffed after five 1s */
__attribute__((noinline))
static void sendByte(uint8_t v,bool stuff){
    for(uint8_t i=0;i<8u;i++){
        if(g.status==ST_TXERR) return;
        uint8_t b=(uint8_t)(v&1u);
        v>>=1;
        sendBit(b);
        if(stuff){
            if(!b) g.ones=0;
            else if(++g.ones==5u){ sendBit(0); g.ones=0; }
        }
    }
}

static void draw(void);

/* One frame on the air, then back to listening. The caller has checked
 * tx_state. The screen freezes for the second or so it plays (red LED
 * shows the transmission; the TRANSMIT redraw was traded for the v1.0.1
 * beep). Every path ends with tx_mute + tx_end. */
__attribute__((noinline))
static void transmit(const uint8_t *f,uint8_t n){
    const app_api_t *A=g.A;
    A->tx_set_params();                  /* carrier + PA on the TX VFO          */
    A->led(false);                       /* green off: TX takes the LED         */
    /* Red on (CW Keyer's pattern, see the header): read REG_33 back and
     * set the red bit only if it is the resident shadow; tx_end below
     * rewrites the shadow (PA off), which turns red off with the carrier.
     * Before the bit timing starts, so it cannot disturb it. */
    uint16_t gpio=A->bk_read(REG_33);
    if(gpio>>8==0x90u) A->bk_write(REG_33,(uint16_t)(gpio|GPIO_RED));
    A->bk_write(REG_51,0);               /* no CTCSS/DCS under the AFSK         */
    A->tx_tone(1200);                    /* tone path on, mic off, 50 ms settle */
    g.space=0;
    setTone();                           /* mark at our level                   */
    g.next=g.clk()+CYC_PER_BIT;
    g.ones=0;
    for(uint16_t i=0;i<(uint16_t)(TXDELAY_FLAGS+n+TAIL_FLAGS);i++)
        sendByte(i<TXDELAY_FLAGS||i>=(uint16_t)(TXDELAY_FLAGS+n)?0x7Eu
                 :f[i-TXDELAY_FLAGS],
                 i>=TXDELAY_FLAGS && i<(uint16_t)(TXDELAY_FLAGS+n));
    if(g.status!=ST_TXERR) waitBit();   /* last bit plays out */
    A->tx_mute(true);
    A->tx_end();                         /* PA off + RX restored                */
    A->set_af(APP_AF_FM);                /* back to listening                   */
    A->audio_path(false);
    g.held_key=KEY_MUST_RELEASE;         /* send keys need a fresh press        */
    g.ones=0;                            /* green LED hold reset (rxLed)       */
    if(g.status!=ST_TXERR) g.status=ST_IDLE;
    g.dirty=true;
}

/* The one place message-frame transmissions are counted: at most MAX_TX
 * per send, whatever path asks. Returns false when the cap is reached or
 * TX is denied (nothing went on the air, nothing counted). */
static bool transmitMsg(void){
    if(g.txCount>=MAX_TX || txDenied()) return false;
    g.txCount++;
    transmit(g.sentFrm,g.sentLen);
    return true;
}

/* ---- display ---- */
/* Three tiny rows of 32 characters at y = 17, 23, 29 (print_tiny does not
 * clip, so every row stays within 32). */
__attribute__((noinline))
static void tinyRows(const char *buf,uint8_t len){
    char row[33];
    for(uint8_t r=0;r<3u;r++){
        uint8_t at=(uint8_t)(r*32u), n=0;
        while(n<32u && at+n<len){ row[n]=buf[at+n]; n++; }
        row[n]='\0';
        printTiny(row,(uint8_t)(17u+r*6u));
    }
}

__attribute__((noinline)) static void draw(void){
    /* The UI texts live in the assets after the profile: one read per frame
     * into this word-aligned stack block (gen_assets.py keeps every offset
     * aligned), addressed through S() as the header defines them. */
    char buf[UI_SIZE-T_TITLE] __attribute__((aligned(4)));
    char str[33];   /* header / bottom-line scratch */
#define S(x) (buf+(x)-T_TITLE)  /* UI texts, rebased to the buffer */
    const app_api_t *A=g.A;
    assetRead(T_TITLE,buf,UI_SIZE-T_TITLE);
    A->display_clear();
    printTiny(S(T_TITLE),2);
    char *o=str;
    if(!g.profileOk){
        printTiny(S(T_MISMATCH),10);
        tinyRows(S(T_REINSTALL),18);
    }else if(g.screen==SCR_INBOX){
        o=put(o,S(g.inboxFromLen?T_FROM:T_NOMSG));
        if(g.inboxFromLen) o=putCall(o,g.inboxFrom,g.inboxFromLen,g.inboxSsid);
        *o='\0';
        printTiny(str,10);
        tinyRows(g.inbox,g.inboxLen);
    }else{
        o=g.ownLen?putCall(o,OWN,g.ownLen,g.ownSsid):put(o,S(T_NOOWN));
        *o++='>';
        o=g.dstLen?putCall(o,DST,g.dstLen,g.dstSsid):put(o,S(T_NODST));
        *o++=' ';
        o=put(o,S(T_PATHS)+g.path*T_PATHS_STRIDE);
        *o='\0';
        printTiny(str,10);
        tinyRows(g.msgLen?g.msg:S(T_NOMSG),g.msgLen?g.msgLen:10u);
        A->draw_frequency(A->tx_freq(),0,4);
    }
    /* the bottom line: why nothing was sent, else the messenger state */
    o=str;
    if(g.status) o=put(o,S(T_STATUS)+g.status*T_STATUS_STRIDE);
    else if(g.ackState==ACK_WAIT){
        o=put(o,S(T_WAIT)); o=put2(o,g.ackNum);
        o=put(o,S(T_TRY)); *o++=(char)('0'+g.txCount);
        o=put(o,S(T_SLASH4));
    }else if(g.ackState){
        o=put(o,S(T_ACKSTATE)+g.ackState*T_ACKSTATE_STRIDE);
        o=put2(o,g.ackNum);
    }else o=put(o,S(T_HINT)+g.screen*(T_HINT_INBOX-T_HINT)); /* screen 0/1 */
    *o='\0';
    printTiny(str,49);
    A->blit_full();
}

/* ---- settings: profile asset + local config ---- */
/* Load the local config (the next number) and the profile, the
 * effective settings. Character sets and the level/twist ranges are the
 * editor's guarantee; lengths and the path, which would break framing
 * or overflow a buffer, are checked here. */
static void loadSettings(void){
    uint8_t p[APRSMSG_PROFILE_LEN] __attribute__((aligned(4)));
    uint8_t c[CFG_LEN];
    g.nextNum=1;
    g.A->cfg_load(c,CFG_LEN);
    if(c[0]==CFG_MAGIC && c[1]>=1u && c[1]<=99u) g.nextNum=c[1];

    assetRead(F_PROFILE,p,sizeof p);
    uint32_t magic=*(uint32_t*)p;
    const uint8_t path=(uint8_t)(p[APRSMSG_PROFILE_ROUTE]>>4);
    /* (own|dst)<=CALL_MAX iff both are: a length over CALL_MAX (6) has
     * a bit above 0b110 set, which the OR keeps. Saves a few bytes. */
    g.profileOk = magic==APRSMSG_PROFILE_MAGIC &&
        p[APRSMSG_PROFILE_MSG_LEN]<=MSG_MAX && path<=APRSMSG_PATH_MAX &&
        (p[APRSMSG_PROFILE_OWN_LEN]|p[APRSMSG_PROFILE_DST_LEN])<=CALL_MAX;
    if(!g.profileOk) return;
    memcpy(g.ownDst,p+APRSMSG_PROFILE_OWN_LEN,14);
    g.ownLen=g.ownDst[0];
    g.dstLen=g.ownDst[7];
    g.ownSsid=(uint8_t)(p[APRSMSG_PROFILE_ROUTE]&15u);
    g.dstSsid=(uint8_t)(p[APRSMSG_PROFILE_DROUTE]&15u);
    g.path=path;
    g.level=p[APRSMSG_PROFILE_LEVEL];
    uint8_t tw=(uint8_t)(p[APRSMSG_PROFILE_DROUTE]>>4);
    g.twist=(int8_t)(tw-4);
    g.msgLen=p[APRSMSG_PROFILE_MSG_LEN];
    memcpy(g.msg,p+APRSMSG_PROFILE_MSG,g.msgLen);
}

/* Stage the local config (written by the loader on exit / at power-on):
 * just the next message number. */
static void cfgSave(void){
    uint8_t c[CFG_LEN];
    c[0]=CFG_MAGIC;
    c[1]=g.nextNum;
    g.A->cfg_save(c,CFG_LEN);
}

/* Hand off to APRS CFG and return after editing. */
static void openEdit(void){
    uint8_t req=MSG_HANDOFF_EDIT;
    if(g.A->handoff(APRSMSG_CFG_APP_NAME,&req,1)) g.running=false;
    else { g.status=ST_NOEDIT; g.dirty=true; }
}

/* ---- input: polled in the housekeeping slot, between frames ---- */
static void pollKeys(void){
    const app_api_t *A=g.A;
    uint8_t key=A->get_key();
    if(key==APP_KEY_SAVER||key==APP_KEY_WAKE){
        g.held_key=APP_KEY_INVALID; g.dirty=true; return;
    }
    if(key==APP_KEY_INVALID){
        g.held_key=APP_KEY_INVALID; return;
    }
    if(key==g.held_key) return;          /* held: no repeats */
    bool fresh=g.held_key==APP_KEY_INVALID;
    g.held_key=key;
    if(key==APP_KEY_EXIT){               /* always answers, even unarmed */
        if(g.screen==SCR_INBOX){ g.screen=SCR_MAIN; g.dirty=true; }
        else g.running=false;
        return;
    }
    if(!fresh) return;                   /* fresh press after a release only */
    g.status=ST_IDLE;                    /* a key clears the refusal note */
    if(key==APP_KEY_MENU||key==APP_KEY_PTT){
        if(g.screen==SCR_INBOX){ g.screen=SCR_MAIN; g.dirty=true; }
        else if(g.profileOk){
            uint32_t now=ticksMs();
            if(g.ackState==ACK_WAIT){
                if(g.txCount<MAX_TX) g.retryAt=now;  /* resend now, cap in house */
            }else g.sendReqAt=now|1u;   /* 0 means no request */
        }
    }
    else if(key==APP_KEY_0) openEdit();
    else if(key==APP_KEY_6){     /* always answers: an empty inbox shows
                                    "No message", not a dead key (the inbox
                                    is RAM-only, so it is empty at every
                                    launch until a message arrives) */
        g.screen=g.screen==SCR_MAIN?SCR_INBOX:SCR_MAIN;
        g.dirty=true;
    }
}

/* ---- demodulator (APRS RX) ---- */
/* An APRS frame is a UI frame: the address field ends (bit 0 of an SSID byte)
 * and is followed by control 0x03 and PID 0xF0. Returns the info offset in
 * the FCS-stripped frame, or 0. */
static uint8_t isUI(const uint8_t *f,uint16_t n){
    uint16_t end=(uint16_t)(n-2u), e=13;
    while(!(f[e]&1u) && e+7u<end) e+=7;
    if((f[e]&1u) && e+2u<end && f[e+1]==0x03u && f[e+2]==0xF0u)
        return (uint8_t)(e+3u);
    return 0;
}

/* A good UI frame from a slicer, queued for parsing in the next slot; the
 * other slicers' copies of it find the slot taken and are dropped. The FCS
 * is checked, then stripped. Runs in the sampling loop: copy and go. */
static void accept(const sl_t *m){
    uint16_t n=m->n;
    uint8_t info=isUI(m->buf,n);
    if(!info || g.rxLen) return;
    memcpy(g.rxbuf,m->buf,n-2u);
    g.rxLen=(uint16_t)(n-2u);
    g.rxInfo=info;
}

/* HDLC: one bit after NRZI. A UI frame with a good FCS goes to accept()
 * before the closing flag opens the next frame. Not inlined, as APRS RX. */
__attribute__((noinline))
static void hdlcBit(sl_t *m,uint8_t b){
    if(m->bits<255u) m->bits++;
    m->sr=(uint8_t)((m->sr>>1)|(b<<7));
    if(m->sr==0x7Eu){
        bool ok = m->inframe && m->n>=FRAME_MIN && m->crc==FCS_GOOD;
        m->pre = m->bits==8u;
        m->bits=0;
        if(ok) accept(m);
        m->inframe=1; m->hdr=1; m->n=0; m->crc=0xFFFFu;
        m->ones=m->byte=m->nb=0;
        return;
    }
    if(b){
        if(++m->ones>6u){ m->ones=7; m->inframe=0; return; }
    } else {
        if(m->ones==5u){ m->ones=0; return; }
        m->ones=0;
    }
    if(!m->inframe) return;
    m->byte|=(uint8_t)(b<<m->nb);
    if(++m->nb==8u){
        if(m->n<RX_MAX){
            m->crc=crcByte(m->crc,m->byte);
            if(m->n<6u && ((m->byte&1u) ||
                           (!callChar((char)(m->byte>>1)) && (m->byte>>1)!=' ')))
                m->hdr=0;
            m->buf[m->n++]=m->byte;
        } else m->inframe=0;
        m->byte=m->nb=0;
    }
}

static bool busyAny(const sl_t *sl){
    for(uint8_t k=0;k<NSL;k++){
        const sl_t *m=&sl[k];
        if((m->pre && m->bits<PRE_BITS) || (m->inframe && m->n && m->hdr))
            return true;
    }
    return false;
}

/* |(i, q)| ~ max + 3/8 min */
static int32_t mag(int32_t i,int32_t q){
    if(i<0) i=-i;
    if(q<0) q=-q;
    if(i<q){ int32_t t=i; i=q; q=t; }
    return i+(q>>2)+(q>>3);
}
/* Magnitude of one tone and its peak tracker (AGC). Not inlined: one copy
 * for both tones, two calls per sample (APRS RX). */
__attribute__((noinline))
static int32_t tone(int32_t i,int32_t q,int32_t *pk){
    int32_t mt=mag(i,q), p=*pk;
    p+= mt>p ? (mt-p)>>AGC_ATT : -(p>>AGC_DEC);
    if(p<PK_MIN) p=PK_MIN;
    *pk=p;
    return mt;
}
/* front end, one ADC sample: *a = Mm*Ps, *b = Ms*Pm (each tone over its
 * own peak, without division) */
static void front(dem_t *m,int32_t adc,int32_t *a,int32_t *b){
    m->dc+=((adc<<4)-m->dc)>>6;
    int32_t x=adc-(m->dc>>4);
    int32_t y=(BP_B0*(x-m->x2)-BP_A1*m->y1-BP_A2*m->y2)>>14;
    m->x2=m->x1; m->x1=x; m->y2=m->y1; m->y1=y;
    int16_t *o=m->ring[m->r];
    uint32_t idx[4];
    idx[0]=m->r; idx[1]=(m->r+6u)&7u; idx[2]=m->ks;
    idx[3]=m->ks+12u; if(idx[3]>=48u) idx[3]-=48u;
    for(uint8_t j=0;j<4u;j++){
        int32_t p=(y*(j<2u?m->cm[idx[j]]:m->cs[idx[j]]))>>8;
        m->v[j]+=p-o[j]; o[j]=(int16_t)p;
    }
    m->r=(m->r+1u)&7u;
    if(++m->ks>=48u) m->ks=0;
    int32_t mm=tone(m->v[0],m->v[1],&m->pm), ms=tone(m->v[2],m->v[3],&m->ps);
    *a=mm*m->ps;
    *b=ms*m->pm;
}
static void slice(sl_t *m,int32_t a,int32_t b){
    int32_t d=a*(m->w>>2)-b*(m->w&3u);
    m->phase+=PLL_STEP;
    if((d>0)!=(m->dprev>0)) m->phase+=(PLL_CTR-m->phase)>>PLL_SHIFT;
    m->dprev=d;
    if(m->phase>=65536){
        m->phase-=65536;
        uint8_t lv=d>0;
        hdlcBit(m,lv==m->last);
        m->last=lv;
    }
}

/* ---- receive parsing: APRS messages addressed to us, acks and rejects ---- */
/* The addressee field (9 characters) is us: our callsign, with our SSID or
 * with no SSID at all. A different SSID is a different station. */
static bool addresseeIsUs(const uint8_t *a){
    uint8_t n=0;
    /* callsign characters are all above '-'; the dash and the padding
     * space are not, so one comparison finds the end of the callsign
     * (an invalid character there fails the eqCall / SSID checks below
     * either way). Saves a few bytes. */
    while(n<9u && a[n]>'-') n++;
    if(!eqCall((const char *)a,n,OWN,g.ownLen)) return false;
    if(n>=9u || a[n]==' ') return true;              /* no SSID given */
    uint8_t ssid=0;
    for(uint8_t i=(uint8_t)(n+1u);i<9u && a[i]!=' ';i++){
        if(a[i]<'0'||a[i]>'9') return false;
        ssid=(uint8_t)(ssid*10u+(a[i]-'0'));
    }
    return ssid==g.ownSsid;
}
/* "ackNN" or "rejNN": the number, else -1. Our message numbers are
 * always two digits and a station echoes them as sent. Trailing spaces
 * and carriage returns are trimmed by the caller: Kenwood radios append
 * a CR after the ack ("ack04\r", a known Kenwood bug), which an exact
 * length check would reject and display as a message instead. */
static int16_t ackNumber(const uint8_t *t,uint8_t n,bool *rej){
    if(n!=5u || t[3]<'0' || t[3]>'9' || t[4]<'0' || t[4]>'9') return -1;
    if(t[0]=='a' && t[1]=='c' && t[2]=='k') *rej=false;
    else if(t[0]=='r' && t[1]=='e' && t[2]=='j') *rej=true;
    else return -1;
    return (int16_t)((t[3]-'0')*10+(t[4]-'0'));
}

__attribute__((noinline)) static void parse(void){
    const uint8_t *f=g.rxbuf;
    char src[CALL_MAX];
    uint8_t srcLen=0;
    for(uint8_t i=0;i<6u;i++){
        char c=(char)(f[7+i]>>1);
        if(c!=' ') src[srcLen++]=c;
    }
    uint8_t srcSsid=(uint8_t)((f[13]>>1)&15u);
    if(!g.ownLen) return;
    const uint8_t *info=f+g.rxInfo;
    uint16_t ilen=(uint16_t)(g.rxLen-g.rxInfo);
    if(ilen<11u || info[0]!=':' || info[10]!=':') return;
    if(!addresseeIsUs(info+1)) return;
    const uint8_t *text=info+11;
    uint8_t tlen=(uint8_t)(ilen-11u>MSG_MAX+3u?MSG_MAX+3u:ilen-11u);
    /* Trailing spaces / CR / LF are not part of the text: Kenwood radios
     * append a carriage return after an ack ("ack04\r") and after a
     * message id, which would otherwise defeat both the ack match below
     * and the {NN split. */
    while(tlen && text[tlen-1u]<=' ') tlen--;
    bool rej;
    int16_t num=ackNumber(text,tlen,&rej);
    if(num>=0){                                      /* an ack or a reject */
        if(g.ackState==ACK_WAIT && num==g.ackNum && eqCall(src,srcLen,DST,g.dstLen)){
            g.ackState=rej?ACK_REJ:ACK_OK;
            g.dirty=true;
        }
        return;
    }
    /* Our own frame back through a digipeater: never inbox, never acked.
     * Checked after the ack branch, so an ack from a station sharing our
     * callsign + SSID (a bench test against our own other radio) still
     * counts; our own message echo is not an ackNN and stops here. */
    if(eqCall(src,srcLen,OWN,g.ownLen) && srcSsid==g.ownSsid) return;
    /* a message for us: split off a trailing {NN message number */
    uint8_t dispLen=tlen;
    bool numbered = tlen>=3u && text[tlen-3u]=='{' &&
                    text[tlen-2u]>='0' && text[tlen-2u]<='9' &&
                    text[tlen-1u]>='0' && text[tlen-1u]<='9';
    if(numbered) dispLen=(uint8_t)(tlen-3u);
    if(dispLen>MSG_MAX) dispLen=MSG_MAX;
    /* A retransmit / digipeater copy of the inbox message hashes the
     * same as it (sender SSID/length, number, text) and is not new:
     * no second beep. The hash loop also copies the text to the inbox. */
    uint8_t n = numbered ? (uint8_t)((text[dispLen+1u]-'0')*10+(text[dispLen+2u]-'0')) : 0;
    uint8_t h=(uint8_t)(srcSsid+n+dispLen+srcLen);
    for(uint8_t i=0;i<dispLen;i++){ h=(uint8_t)(h+text[i]); g.inbox[i]=(char)text[i]; }
    bool dup = h==g.inboxHash && g.inboxFromLen;
    g.inboxHash=h;
    g.inboxLen=dispLen;
    memcpy(g.inboxFrom,src,srcLen);
    g.inboxFromLen=srcLen;
    g.inboxSsid=srcSsid;
    g.screen=SCR_INBOX;          /* the only other screen is the main one */
    g.dirty=true;
    if(!dup){                    /* beep once for a new message, never for
                                    an ack/rej (handled above) or a copy */
        const app_api_t *A=g.A;
        A->play_tone(880,150);
        A->tones_off_rx();     /* play_tone leaves TX DSP + AF beep */
        A->set_af(APP_AF_FM);  /* back to listening */
    }
    if(numbered){
        /* ack it, unless the same sender + number was acked within the
         * minute (digipeater copy, sender retry after a lost ack): the
         * sender's next retry, a minute on, is acked again. g.ackTo still
         * holds the last acked station until a new ack is scheduled. */
        uint32_t now=ticksMs();
        if(g.ackedAt && n==g.ackedNum && srcSsid==g.ackToSsid &&
           eqCall(src,srcLen,g.ackTo,g.ackToLen) &&
           (int32_t)(now-g.ackedAt)<ACK_DEDUP_MS)
            return;
        memcpy(g.ackTo,src,srcLen);
        g.ackToLen=srcLen; g.ackToSsid=srcSsid; g.ackPendNum=n;
        /* Rate limit by scheduling, not dropping: an ack due inside the
         * 10 s window goes out when the window ends, so the sender does
         * not have to retry to be acked. g.ackedAt cannot change while
         * an ack is pending (only an auto-ack transmission sets it, and
         * that clears the pending ack first), so house() needs no
         * second rate check. */
        uint32_t at=now+ACK_DELAY_MS;
        if(g.ackedAt && (int32_t)(at-g.ackedAt)<ACK_RATE_MS)
            at=g.ackedAt+ACK_RATE_MS;
        g.ackAt=at;
    }
}

/* ---- sending ---- */
/* Start a new message: build the frame, take the next number, transmit
 * once and arm the ack wait. Refuses (with the reason on screen) when
 * the profile is incomplete or TX is denied. */
static void startSend(void){
    if(g.ownLen*g.dstLen*g.msgLen==0){   /* any of them empty: not set up */
        g.status=ST_SETUP; g.dirty=true; return;
    }
    if(txDenied()){ g.status=ST_DENIED; g.dirty=true; return; }
    build(g.sentFrm,DST,g.dstLen,g.dstSsid,g.msg,g.msgLen,g.nextNum);
    g.sentLen=g.flen;
    g.ackNum=g.nextNum;
    g.nextNum=(uint8_t)(g.nextNum>=99u?1u:g.nextNum+1u);
    cfgSave();
    g.txCount=0;
    if(!transmitMsg()){ g.status=ST_DENIED; g.dirty=true; return; }
    uint32_t now=ticksMs();
    g.ackState=ACK_WAIT;
    g.retryAt=now+RETRY_MS;
    g.dirty=true;
}

/* A timer is due and may act: the channel is clear, or it has been busy
 * for the whole deferral budget. */
static bool dueAct(uint32_t now,uint32_t at,int32_t defer,bool bz){
    int32_t d=(int32_t)(now-at);
    return d>=0 && (!bz || d>=defer);
}

/* ---- housekeeping, between frames: parsing, timers, screen ---- */
__attribute__((noinline)) static void house(bool bz){
    pollKeys();
    if(!g.running) return;
    if(g.rxLen){ parse(); g.rxLen=0; }
    uint32_t now=ticksMs();

    /* a requested send, once the channel is clear (bounded wait) */
    if(g.sendReqAt && dueAct(now,g.sendReqAt,SEND_DEFER_MS,bz)){
        g.sendReqAt=0;
        startSend();
    }
    /* the auto-ack, once due and the channel is clear; dropped if the
     * channel stays busy (parse() already scheduled it outside the
     * rate-limit window) */
    if(g.ackAt && dueAct(now,g.ackAt,ACK_DEFER_MS,bz)){
        bool fresh=(int32_t)(now-g.ackAt)<ACK_DEFER_MS;
        g.ackAt=0;
        if(fresh && !txDenied()){   /* parse() scheduled this only with an
                                       own callsign set, and it cannot
                                       change while the app is open */
            char ack[6]={'a','c','k',0,0,0};
            put2(ack+3,g.ackPendNum);
            build(g.rxbuf,g.ackTo,g.ackToLen,g.ackToSsid,ack,5,0);
            transmit(g.rxbuf,g.flen);
            g.ackedNum=g.ackPendNum;
            g.ackedAt=ticksMs();
        }
    }
    /* retries every 30 s, at most MAX_TX transmissions, then give up.
     * A busy channel defers a retry by at most RETRY_DEFER_MS; a TX
     * denial at a retry counts toward the cap, so the wait is bounded
     * whatever happens (v1.0.1: this replaced a separate give-up timer). */
    if(g.ackState==ACK_WAIT && dueAct(now,g.retryAt,RETRY_DEFER_MS,bz)){
        if(g.txCount>=MAX_TX){
            g.ackState=ACK_GAVEUP;
            g.dirty=true;
        }else if(transmitMsg()){
            g.retryAt=ticksMs()+RETRY_MS;
            g.dirty=true;
        }else{ g.txCount++; g.retryAt=now+5000u; }
    }

    if(g.dirty){ g.dirty=false; draw(); }
}

/* Green = receiving (see the header): light only after four
 * consecutive busy slots, using listen()'s busyFor count of the
 * busy slots before this one (v1.0.1 writes green every busy slot past
 * the fourth; the register write is shorter than a sample period).
 * Noise busy bursts last a few ms (simulated random-bit HDLC state:
 * median burst 8 bits, 99th percentile 24 bits = 20 ms, busy in
 * ~2 % of 50 ms slots for three slicers; APRS RX notes a few
 * percent on air), so isolated busy slots must not light green -
 * v0.3.8 lit on any busy slot and blinked in noise every second or
 * two. A real transmission is busy continuously from its flag
 * preamble through the frame (TX delay plus frame; even a short
 * ack ~10 slots), so the fourth consecutive busy slot arrives
 * ~200 ms in and green stays for the rest of the reception; noise
 * reaches four consecutive busy slots only in a rare long burst
 * that is indistinguishable from a frame (simulated ~1 false light
 * per hour). The 3-slot hold (150 ms) after busy ends bridges a
 * one-slot gap inside a transmission instead of flickering; during
 * a gap busyFor resets, but the hold keeps green lit and busy slots
 * do not run it down, so it refreshes once busyFor climbs back.
 * The write is one BK4819 register write, shorter than a sample
 * period, and next=clk() in listen() skips the slot work as it does
 * for housekeeping, so sampling is not holed. The hold countdown
 * lives in g.ones, the TX bit-stuffing counter: idle outside a
 * transmission, and transmit() clears it (with green). The
 * housekeeping-deferral busy test itself is unchanged; only the
 * LED condition is stricter. */
static inline void rxLed(bool bz,uint8_t busyFor){
    if(bz && busyFor>=3u){
        g.A->led(true);
        g.ones=3u;
    }else if(!bz && g.ones && !--g.ones) g.A->led(false);
}

/* ---- the receiver: PA4 at 9.6 kHz until EXIT ---- */
__attribute__((noinline))
static void listen(void){
    const app_api_t *A=g.A;
    dem_t d;
    sl_t sl[NSL];
    memset(sl,0,sizeof sl);
    assetRead(DEMOD_INIT,&d,sizeof d);  /* initial state, then both cosine tables */
    sl[0].w=2*4+3; sl[1].w=1*4+1; sl[2].w=3*4+2;

    /* The two per-sample services, held in registers: their table slots lie
     * past the ldr immediate range. */
    uint32_t (*const clk)(void)=A->cycles_48mhz;
    uint16_t (*const sample)(void)=A->af_capture_sample;
    g.clk=clk;
    uint32_t next=clk();                /* the first sample at once */
    uint16_t cnt=0;
    uint8_t busyFor=0;
    g.dirty=true;
    while(g.running){
        while((int32_t)(clk()-next)<0){}  /* bounded: next resets each slot,
                                             interrupts are never masked */
        next+=CYC_PER_SAMPLE;
        int32_t a,b;
        front(&d,sample(),&a,&b);
        for(uint8_t k=0;k<NSL;k++) slice(&sl[k],a,b);
        if(++cnt<HOUSE_EVERY) continue;
        cnt=0;
        /* Keys and housekeeping only between frames, as APRS RX: the key
         * scan alone (~400 us, ~4 samples) punches a hole in the sampling
         * every slot, and a hole of 2 samples or more every 50 ms stops
         * the demodulator decoding at all (model_rx.py with periodic
         * gaps: 0/12 frames at gap >= 2, 12/12 deferred). EXIT therefore
         * waits out a frame being received, at most BUSY_MAX slots. */
        bool bz=busyAny(sl);
        rxLed(bz,busyFor);
        if(!bz || ++busyFor>=BUSY_MAX){
            busyFor=0;
            house(bz);                  /* keys first, then the timers */
            if(!g.running) break;
        }
        next=clk();                     /* skip the samples the slot took */
    }
}

__attribute__((section(".text.entry"),used))
void app_main(const app_api_t *api){
    uint8_t sentFrm[FRAME_MAX], rxbuf[RX_MAX];
    char msg[MSG_MAX+1u], inbox[MSG_MAX+1u];
    uint8_t ownDst[14];
    char inboxFrom[CALL_MAX], ackTo[CALL_MAX];
    g.A=api;
    g.sentFrm=sentFrm; g.rxbuf=rxbuf;
    g.msg=msg; g.inbox=inbox; g.ownDst=ownDst;
    g.inboxFrom=inboxFrom; g.ackTo=ackTo;
    g.held_key=APP_KEY_INVALID;  /* the rest of g starts at 0 (overlay zeroed) */
    loadSettings();

    /* Launched by APRS CFG's SEND: transmit once, with the number APRS CFG
     * handed over, then listen. */
    uint8_t req[2];
    char from[APP_NAME_LEN+1u];
    if(api->handoff_read(req,2,from)>=2 && req[0]==MSG_HANDOFF_SEND &&
       g.profileOk){
        if(req[1]>=1u && req[1]<=99u) g.nextNum=req[1];
        g.sendReqAt=api->ticks_ms()|1u;
    }

    api->af_capture_open();      /* PA4 bias and ADC channel 4, restored by close */
    api->backlight_on();
    api->set_af(APP_AF_FM);      /* the BK4829 AF output must be on to decode */
    api->audio_path(false);      /* listen silently; the demodulator taps PA4 */
    g.running=true;
    listen();
    api->led(false);             /* green not left on for the resident UI */
    api->af_capture_close();     /* the resident restores RX registers
                                    (RADIO_SetupRegisters) after the app */
}
