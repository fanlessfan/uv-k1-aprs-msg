# APRS MSG: directed APRS messages from the radio

Sends one APRS message (AX.25 UI frame, Bell 202 AFSK 1200 bauds) to another
callsign on the TX VFO, then listens the whole time the app is open: it shows
the ack, displays replies and acks them automatically, like a proper APRS
messenger. Companion of [APRS TX](../aprstx/README.md), which beacons a
position; this one talks to a station:
`VA3ABC-7>APZK5,WIDE1-1::VA3XYZ-7 :Hello{01`.

Since v0.3 this is a **pair of apps**, split the way APRS TX + APRS Edit are:

| App | Label | Job |
|---|---|---|
| `aprsmsg/` | **APRS MSG** | Transmit and receive only: send, listen, ack/rej, reply display/inbox, auto-ack, retries |
| [`aprscfg/`](../aprscfg/README.md) | **APRS CFG** | Configure everything, no TX/RX: own/destination station (`CALL-SSID` on one line), path, tone level/twist, message number, message text |

The settings live in a profile asset block in APRS MSG, edited by APRS CFG
through the configuration proxy. APRS CFG's SEND saves and hands off here to
transmit; key 0 here hands off to APRS CFG and returns after editing. The
message draft persists in the profile.

| Step | State |
|---|---|
| Host model (`test/msg_model.py`) | **Done**: 34 frames byte-identical to the APRS RX app's AX.25 reference (`ax25.build`, all four paths incl. ARISS), FCS and decoder round-trip checked; 13 profile/proxy checks; 30 receive-parsing cases; 22 send/retry/ack state-machine cases, including exactly four transmissions with no ack ever decoded and the Kenwood trailing-CR ack (below) stopping retries on both send paths; 36 sampling-gap cases (below) |
| Radio apps | **v1.0.1 build** (APRS CFG still v1.0): APRS MSG 4088 of 4096 bytes (APRS CFG 3048 of 4096). v1.0.1 beeps once on a new received message (below), paid for by `-flto`, a one-byte inbox hash for beep dedup, and small trims: the TRANSMIT redraw during a burst, the 500 ms send-key blank after TX (fresh-press requirement kept), and the separate give-up timer (a TX denial at a retry now counts toward the four-transmission cap). v1.0 was renumbered from v0.3.9 (APRS CFG v1.0 from v0.3.2). v0.1 (send-only) was verified on air: a Kenwood TH-D75 received the message. v0.2 hung on air (see below) and was replaced by this split. v0.3.1 transmitted fine on air (TH-D75 received it, no hang) but never heard the ack/reply (see below). v0.3.2 TX/RX both worked on air, but the TH-D75's ack was shown in the inbox as a message and the retries ran on (see below). v0.3.3 fixed the ack (Kenwood trailing CR, verified on air) but a message from the D75 then went unheard: housekeeping was forced after 1 s of busy, inside a longer message frame, punching a sampling hole that destroyed its decode while the short ack frame survived; v0.3.4 defers up to 3 s, as APRS RX / KISS TNC do, and defers (instead of dropping) an auto-ack that falls inside the 10 s rate-limit window, and was verified on air both ways (messages and acks, K1 <-> TH-D75); v0.3.5 makes key 6 answer with an empty inbox too (below); v0.3.6 changes only the factory profile (path `DIRECT`, message `HELLO`) and APRS CFG v0.3.2 edits each station as one `CALL-SSID` line; v0.3.7 adds LED indication (below), paid for by size trims that do not change behaviour (shared TX bit-edge wait, byte-wise ack/rej match, and a few equivalent-condition simplifications); v0.3.8 makes the LEDs pure TX/RX indication - red transmitting, green receiving, nothing else (below) - paid for by a tone-frequency trim and staging only the 2 used local-config bytes; v0.3.9 debounces green against noise (below) at the same size, reusing listen()'s consecutive-busy count |
| On-air test | **To do for v1.0.1**: plan below, including the beep checks, the LED checks and an idle-noise watch (v0.3.4 verified both ways; v0.3.5/v0.3.6 do not touch TX/RX; v0.3.7 LEDs verified mostly working on air; v0.3.8 green blinked in noise with no RX activity, debounced in v0.3.9) |

## Why v0.2 hung, and what v0.3 does about it

v0.2 (single app) transmitted forever with a hung UI and had to be switched
off. Root cause, from the code: it masked interrupts while the AFSK bits
played (as KISS TNC does) but timed the bits with the API cycle clock, which
is built on the 10 ms tick interrupt. With interrupts masked the clock froze
inside one 10 ms window, the bit loop waited forever, and the carrier stayed
on. APRS TX, whose transmitter this is, never masks interrupts; KISS TNC
masks but reads the SysTick counter directly. v0.2 mixed the two.

v0.3 is built so that class of failure cannot recur:

- Interrupts are never masked. The transmit bit loop has an iteration
  guard that aborts the transmission; `tx_mute` + `tx_end` run on every
  path. (The sample-timing wait needs none: the deadline resets every
  slot and interrupts stay on.)
- The message frame is counted in exactly one place with a hard cap of
  **four transmissions per send** (1 + 3 retries), whatever path asks —
  timer, manual resend, busy-channel deferral. Auto-acks are separately
  deduplicated (same sender + number at most once a minute) and rate
  limited (one per 10 s); an ack/rej is never acked, and our own frame
  heard back through a digipeater is ignored.
- Keys are polled in the 50 ms housekeeping slot, deferred while a frame
  is being received (as APRS RX): EXIT waits out a frame, at most 3 s
  (a message frame with TX delay runs past 1 s on the air; forcing
  housekeeping into it destroys the decode).
  v0.3.1 polled keys every slot regardless, and the key scan (~400 µs,
  ~4 samples) punched a hole in the 9.6 kHz sampling every 50 ms —
  mid-frame, that stops the demodulator decoding at all (in the APRS RX
  model, a periodic hole of 2+ samples per 480 decodes 0/12 frames;
  holes only before the frame decode 12/12). That is why v0.3.1
  transmitted fine and never heard the ack. Send keys need a fresh press
  and are blanked briefly after a transmission, so a held or phantom PTT
  cannot retrigger a send.
- No state depends on the receiver decoding anything: with no ack ever
  decoded the app retries three times, gives up, and stays responsive.
  Every deferral (busy channel, TX denied) is bounded.
- Listening is the APRS RX demodulator with its per-tone AGC restored
  (v0.2 dropped it for size): PA4 at 9.6 kHz, band-pass, 1200/2200 Hz
  correlators, 3 slicers with DPLL, NRZI, HDLC, FCS, and the header check
  that keeps noise from deferring housekeeping.

## Messenger behaviour

- **Listen while open**, on the current VFO. The backlight stays on.
- **Ack/rej**: after a send the bottom line shows `wait ack #NN try n/4`.
  An `ackNN` from the addressee (base-callsign match) shows `ACK #NN` and
  stops the retries; a `rejNN` shows `REJ #NN` and also stops them.
  Trailing spaces and carriage returns are trimmed before matching:
  Kenwood radios append a CR after the ack (`ack04\r`, a known Kenwood
  bug), and v0.3.2's exact-five-characters check rejected it, displayed
  it in the inbox as a message, and kept retrying. The same trim covers
  a CR after a reply's `{NN`, so such replies are still auto-acked. An
  ack from a station sharing our own callsign + SSID (bench test against
  our own other radio) also counts; our own message echo is not an
  `ackNN` and is still ignored.
- **Retries**: no ack in 30 s resends the same frame (same number), up to
  3 retries, then it gives up (`no ack #NN`). A retry waits for a clear
  channel, but at most 5 s, then goes anyway. PTT/MENU while waiting
  resends now, within the same four-transmission cap.
- **Replies**: a message addressed to the own callsign (with the own SSID,
  or no SSID) is displayed with its sender (`From VA3XYZ-7` + text). Only
  the most recent is kept, in RAM: it is gone when the app is relaunched
  (including returning from APRS CFG), and there is no message history -
  a multi-message inbox does not fit the 4 KiB overlay beside the
  demodulator. Key 6 toggles between the main screen and the last
  received message; with none received yet this launch it shows
  `No message` instead of doing nothing (v0.3.4 and earlier ignored the
  key while the inbox was empty, which read as a dead key).
- **Beep** (v1.0.1): a new message addressed to the own callsign beeps
  once (880 Hz, 150 ms) when it lands in the inbox. An ack/rej never
  beeps, and neither does a retransmit/digipeater copy of the inbox
  message (recognised by a one-byte hash of sender SSID/length, message
  number and text; a hash collision can only suppress a beep, never the
  inbox display or the auto-ack). The beep runs before the auto-ack is
  scheduled and restores the RX audio path afterwards
  (`tones_off_rx` + AF FM), so listening and acking are unaffected.
- **Auto-ack**: a received message carrying a `{NN` number is acked
  automatically (`:SENDER :ackNN`) about 0.9 s later, once the channel is
  clear, so the sender stops retrying. Digipeater copies and the sender's
  retries within a minute are not re-acked; messages without a number are
  shown but not acked.
- **LEDs** (v0.3.7, TX/RX indication in v0.3.8, noise debounce in
  v0.3.9): **red while transmitting** (send, retries and auto-acks),
  **green while receiving** - nothing else: no ack-success or unread
  latch. Green follows the demodulator's busy state (a slicer inside
  a preamble or a frame whose first bytes look like a callsign, the
  same state that defers housekeeping), checked at each 50 ms slot
  boundary and written only on a change - but only from the fourth
  consecutive busy slot, with a 150 ms hold after reception ends so
  a one-slot gap inside a transmission does not flicker it. Noise
  makes the demodulator busy a few percent of the time in bursts of
  a few ms, which blinked green every second or two in v0.3.8; a
  real transmission is busy continuously (TX delay plus frame, ~0.5 s
  even for a short ack), so it lights green ~200 ms in and stays for
  the rest of the reception, while noise essentially never reaches
  four consecutive busy slots. The app API has no squelch signal
  (the resident firmware lights green on squelch-open), so green
  means APRS frame reception in progress, not any carrier; a rare
  long noise burst that looks like a frame can still blink it, and
  a very short transmission with almost no TX delay may not light
  it at all. Both LEDs are off when idle and on exit, and a
  transmission turns green off (red takes over). The API only drives
  the green LED, so red is set
  by reading the BK4819 GPIO register (REG_33) back and setting its
  bit, exactly as CW Keyer does: the resident drives that register
  from a RAM shadow (high byte `0x90`) that never holds the red bit,
  so the read-back is left alone unless it reads `0x90xx`, and
  `tx_end`'s shadow rewrite (PA off) turns red off with the carrier.
  The blue LED is USB/charging hardware, not firmware-controlled, so
  it stays on while USB is plugged in regardless.

## Install

Needs a UV-K1 or UV-K5 V3 running F4HWN Fusion v7 or Labs v6.3.0 or later
(API level 3). In UV Studio, open Apps and install **both** `APRSMSG.app`
and `APRSCFG.app` into free slots. Build each with `./build.sh` in its
directory (ARM GNU toolchain on the PATH, or the Docker image as for the
other apps). The pair must come from the same build: a profile mismatch
shows `Profile mismatch / Reinstall APRS MSG` here and `CFG/FW MISMATCH`
in APRS CFG, and neither app transmits or saves over it.

**Upgrading from v0.1/v0.2**: settings are **not migrated**. The two-app
split left no room for migration code beside the proven demodulator, so
own/destination/path/number are entered once in APRS CFG (the own callsign
is pre-filled from the boot message when the profile is empty).
Reinstalling APRS MSG resets the profile to factory defaults (empty
callsigns, DIRECT, own SSID 7, dest SSID 0, level 66, twist 0, number 01,
message `HELLO`);
reinstalling APRS CFG changes nothing.

## Settings (in APRS CFG)

| Setting | Default |
|---|---|
| Own station | empty (pre-filled from the boot message), SSID 7 |
| Dest station | empty, SSID 0 |
| Path | `DIRECT` (`DIRECT`, `WIDE1-1`, `WIDE1-1,WIDE2-1`, `ARISS` via the ISS) |
| Level / Twist | 66 / 0, as APRS TX (space gain = level x (8 + twist) / 8) |
| Msg # | `{01` on the first send, incremented after each send, wraps 99 -> 01 |
| Message | `HELLO`, up to 67 characters (the APRS message limit), persisted |

The main screen shows `OWN-SSID>DEST-SSID PATH` (the two-hop path is
shortened to `W1-1,W2-1` to fit), the message, the TX frequency, and the
messenger state on the bottom line. Sending with an incomplete profile is
refused (`Set in APRS CFG`); a firmware TX denial shows `TX denied`.

## Keys (UV-K5 and UV-K1)

| Key | Action |
|---|---|
| PTT or MENU | Send (while waiting for an ack: resend now, within the cap) |
| 0 | Open APRS CFG, return after editing |
| 6 | Show the last message received, or `No message` if none yet this launch (again, MENU, PTT or EXIT: back) |
| EXIT | Quit (from the message view: back to the main screen) |

## How it transmits

Exactly as APRS TX: `tx_set_params` (carrier + PA on the TX VFO), REG_51 = 0
(no CTCSS/DCS under the AFSK), `tx_tone(1200)` (tone path on, mic ADC off,
50 ms settle), then each bit timed to the cycle, 40000 cycles at 48 MHz, the
tone frequency REG_71 (1200 Hz = 12389, 2200 Hz = 22714) rewritten at each
NRZI transition, interrupts left enabled. 40 flags (267 ms), the frame,
3 flags. `tx_mute` + `tx_end` restore RX and the FM audio path goes back on
for listening. A 44-byte example frame is about 0.62 s on the air.

## Test plan

Simplex first, low power, with the TH-D75 (or any APRS radio) as the other
station; then the APRS channel (144.390 MHz in North America, 144.800 in
Europe). Install both apps first.

0. **Idle noise**: open APRS MSG on a quiet channel, USB unplugged,
   and watch for a few minutes: both LEDs should stay off (v0.3.8
   blinked green in noise; a rare single blink is the known caveat
   above).
1. **Configure + send + ack**: open APRS CFG, set own/dest/message, SEND.
   APRS MSG should open, transmit once (**red LED** during the burst,
   `TRANSMIT`, then `wait ack #NN try 1/4`), the D75 should show the
   message and ack it (**green LED** while the ack is on the air,
   off when it ends), and the bottom line should become `ACK #NN`
   with no further transmission 30 s later and both LEDs off when
   idle. Unplug USB first if the blue charging LED would mask the
   colours.
2. **Reply + beep + auto-ack**: send a message from the D75 to the K1's call-SSID.
   APRS MSG should light **green** while the message is on the air,
   **beep once**, display it (`From ...` + text), transmit an ack about a second
   later (**red LED** during it, both LEDs off after), and the D75
   should stop retrying (its message shows
   acknowledged). Key 6 reopens the message after returning to the main
   screen; before any message has been received since launch, key 6
   shows `No message`. EXIT back to the resident UI leaves both LEDs
   off. A retransmit of the same message (e.g. D75 retry after the
   auto-ack is blocked) must not beep again, and receiving an ack for
   a sent message (step 1) must not beep at all.
3. **Retries + cap**: send to a callsign that will not ack (e.g. your own
   callsign with an unused SSID, on simplex). Count the transmissions:
   exactly four, about 30 s apart (`try 1/4` ... `try 4/4`), then
   `no ack #NN` and silence. EXIT must respond throughout the wait.
4. **Edit round trip**: in APRS MSG press 0, change the message in APRS
   CFG, EXIT back (or SEND from APRS CFG) and send again; the new text
   and the next message number should go out.
5. If a hardware TNC misses frames that APRS RX decodes, adjust Level /
   Twist in APRS CFG (defaults 66 / 0 are the proven APRS TX values).
