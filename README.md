# UV-K1 APRS MSG + APRS CFG

Directed APRS messaging for the Quansheng UV-K1 (and UV-K5 V3) running
[Armel F4HWN's custom firmware](https://github.com/armel/uv-k1-k5v3-firmware-custom).
The stock APRS app beacons a position; these two overlay apps send an APRS
message to another callsign and listen for the reply, like a proper APRS
messenger.

| App | Job |
|---|---|
| **APRS MSG** (`App/apps/aprsmsg/`) | Transmit/receive only: send, listen, ack/rej display, reply inbox, auto-ack, retries (capped at 4 transmissions), red = TX / green = RX LED indication |
| **APRS CFG** (`App/apps/aprscfg/`) | Configure everything, no TX/RX: own/destination station (`CALL-SSID` on one line), path (DIRECT / WIDE1-1 / WIDE1-1,WIDE2-1 / ARISS), tone level/twist, message number, message text |

The split mirrors APRS TX + APRS Edit: settings live in a profile asset
block inside APRS MSG, edited by APRS CFG through the firmware
configuration proxy. APRS CFG's SEND saves and hands off to APRS MSG to
transmit; key 0 in APRS MSG hands off to APRS CFG and returns after editing.

Verified on air against a Kenwood TH-D75: messages and acks both ways
(including the Kenwood quirk of a carriage return appended after ack text,
which the app trims before matching).

## Install

Requires F4HWN Fusion v7 or Labs v6.3+ firmware (overlay API level 3) and
UV Studio. Install **both** apps from `dist/` (`APRSMSG.app`,
`APRSCFG.app`) — the pair must come from the same build. Then open
APRS CFG, set Own and Dest as `CALL-SSID` (the destination must match the
other station's callsign + SSID exactly for it to ack), and press SEND.

Factory defaults: path DIRECT, message `HELLO`, level 66, twist 0.
Reinstalling APRS MSG resets the profile to factory defaults (re-enter
Own/Dest once; own callsign pre-fills from the boot message). Reinstalling
APRS CFG alone does not reset the profile.

Keys in APRS MSG: PTT/MENU send, 6 inbox (last received message),
0 edit (APRS CFG), EXIT quit.

## Build

The apps build inside Armel's firmware tree: copy `App/apps/aprsmsg/`,
`App/apps/aprscfg/` and `App/apps/aprsmsg_profile.h` into a checkout of
[uv-k1-k5v3-firmware-custom](https://github.com/armel/uv-k1-k5v3-firmware-custom)
at the same paths, then build with the tree's `compile-app.sh` (Docker
image `uvk1-uvk5v3`, arm-none-eabi-gcc). Each app must fit the 4 KiB
overlay RAM; `build.sh` enforces it. Current sizes: APRS MSG v1.0.1
4088/4096 bytes, APRS CFG v1.0 3048/4096 bytes.

Host tests (no radio needed) live in each app's `test/` directory:
a Python model of frame construction/parsing/state machine, and C tests
that drive the real app code host-side. See the per-app READMEs for
details, design notes, and the full version history.

## License

Apache License 2.0, same as the upstream firmware. See `LICENSE`.

## Contributors

- **fanlessfan** (VA3EMQ) — project owner, on-air testing with a Kenwood TH-D75
- **Muse** (Meta AI personal agent) — app design and implementation, host test suites, debugging
