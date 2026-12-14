# APRS CFG: configure APRS MSG

The configuration companion of [APRS MSG](../aprsmsg/README.md), the directed
APRS messenger. This app configures everything and does **no TX/RX at all**:
own and destination station (callsign and SSID on one line, `CALL-SSID`),
path, tone level and twist, the next message number, and the message text
itself. **SEND** saves and hands off to
APRS MSG to transmit; key 0 in APRS MSG hands off here, and EXIT returns
after editing. The split mirrors APRS TX + APRS Edit.

The settings live in APRS MSG's profile asset block, edited here through
the configuration proxy (see `../aprsmsg_profile.h`): this app's
`cfg_load`/`cfg_save` read and stage that block, the loader commits it when
the app exits, and then launches the hand-off target. The message draft
persists in the profile, so it survives power cycles and app switches.

| Step | State |
|---|---|
| Radio app (`aprscfg_app.c`) | **v1.0 builds** (renumbered from v0.3.2; 3048 of 4096 bytes), label `APRS CFG` (renamed from `MSG Edit` in v0.3; v0.3's text editors never showed or saved typed text — fixed in v0.3.1; v0.3.2 puts callsign and SSID on one line) |
| Host checks | Editor key-sequence tests in `test/editor_host_test.c` (`type`, `nossid`, `invalid`, `boot` scenarios, incl. factory DIRECT + HELLO surviving); profile/proxy descriptor checked in `../aprsmsg/test/msg_model.py` |
| On-air test | With APRS MSG: see its [test plan](../aprsmsg/README.md#test-plan) |

## Install

Needs a UV-K1 or UV-K5 V3 running F4HWN Fusion v7 or Labs v6.3.0 or later
(API level 3). In UV Studio, open Apps and install **both** `APRSCFG.app`
and `APRSMSG.app` into free slots. Build each with `./build.sh` in its
directory. The pair must come from the same build: a profile mismatch shows
`CFG/FW MISMATCH / UPDATE REQUIRED` here, and this app refuses to save over
it (EXIT only). Reinstalling APRS MSG resets the profile to factory
defaults; reinstalling APRS CFG changes nothing.

**Upgrading from v0.3 (`MSG Edit`)**: remove the old `MSG Edit` slot,
install `APRSCFG.app`, and reinstall `APRSMSG.app` (its key-0 hand-off and
status texts name the new label). Reinstalling APRS MSG resets the profile,
so settings are entered once here — v0.3 could not save typed text anyway.
While the profile's own callsign is empty it is pre-filled from the boot
message (shown with its SSID, e.g. `VA3ABC-7`), so a first run usually only
needs the destination: the path defaults to `DIRECT` and the message to
`HELLO`.
Settings from APRS MSG v0.1/v0.2 are likewise not migrated.

## Fields

| Field | Values | Default |
|---|---|---|
| Own | station on one line, `CALL-SSID` (callsign uppercase alphanumeric, up to 6; SSID 0–15, omitted or `-0` = 0) | boot-message call, SSID 7 |
| Dest | station on one line, as Own | empty, SSID 0 |
| Path | `DIRECT`, `WIDE1-1`, `WIDE1-1,WIDE2-1`, `ARISS` (via the ISS) | `DIRECT` |
| Level | tone gain 10–127, step 4 | 66 |
| Twist | −4..+8 (space gain = level × (8 + twist) / 8) | 0 |
| Msg # | next message number 1–99 | 01 |
| Message | up to 67 characters, persisted | `HELLO` |
| SEND | save and hand off to APRS MSG to transmit | — |

SEND with an incomplete profile (no own call, destination, or message)
jumps to the first missing field instead of transmitting. The number shown
is the one the next SEND uses; SEND stores the following number back, so
the pair stays in step. If APRS MSG is not installed, SEND shows
`No APRS MSG app` and keeps the number.

## Keys (UV-K5 and UV-K1)

| Key | Action |
|---|---|
| UP/DOWN (LEFT/RIGHT on UV-K1) | Move in the list / change a value / move the text cursor (hold to repeat) |
| MENU | Edit the field / confirm the edit / SEND on the SEND row |
| PTT | SEND from the list |
| EXIT | In the editor: cancel the field. In the list: save and return to APRS MSG (or quit, when launched from the menu) |
| STAR | Text input mode: `ABC` / `abc` / `123` (stations: `ABC` / `123`) |
| F | Erase before the cursor |
| 0–9 | Multi-tap text (long press types the digit); in a station field key 1 types the `-` before the SSID |

Editing mirrors APRS Edit: opening a field snapshots the profile, EXIT in
the editor restores it, MENU keeps the edit and stages it (kept across a
switch-off). A station is edited as one `CALL-SSID` text — type the
callsign, press 1 for the dash, then the SSID digits (long press, or STAR
to `123`); no dash means SSID 0. MENU parses and validates it: an invalid
station (empty call before the dash, more than 6 call characters, a
missing, non-digit or over-15 SSID) keeps the editor open and the profile
untouched, so fix it or EXIT to cancel; an empty field clears the station.
The message key map cannot produce the APRS delimiters `{`, `|`, `~`, so
the message-number syntax cannot be broken from the keypad.
