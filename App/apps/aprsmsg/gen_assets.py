#!/usr/bin/env python3
# APRS MSG read-only assets: the mutable profile block (edited by APRS CFG
# through the configuration proxy), the screen texts, the fixed part of the
# frame and the demodulator's initial state and cosine tables (APRS RX's,
# per-tone AGC included; keep the two in step).
#
# The profile comes first, at asset offset 0, where APRS CFG's proxy
# descriptor points. The UI texts follow, each padded to a multiple of 4
# bytes: draw() reads profile + texts in one asset_read into a word-aligned
# stack block, so every text costs a 2-byte sp-relative add instead of a
# literal-pool load and a pool word. The frame templates are AX.25-encoded
# here (addresses shifted left, SSID bytes), one per path: the app adds the
# source (own callsign + SSID), the message info field and the FCS.
# Reinstalling APRS MSG restores the profile defaults below.
#
#   ./gen_assets.py aprsmsg_assets.bin aprsmsg_assets.h
import math, os, struct, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from app_assets import Assets, cdefine

PROFILE_MAGIC = cdefine("aprsmsg_profile.h", "APRSMSG_PROFILE_MAGIC")
PROFILE_LEN = cdefine("aprsmsg_profile.h", "APRSMSG_PROFILE_LEN")
MSG_MAX = cdefine("aprsmsg_profile.h", "APRSMSG_MSG_MAX")
CALL_MAX = cdefine("aprsmsg_profile.h", "APRSMSG_CALL_MAX")

# ---- station defaults (APRS CFG changes them on the radio) ----
DEST = "APZK5"                             # APZ = experimental software
WIDE = ["WIDE1-1", "WIDE2-1"]              # path n = the first n entries
ARISS = "ARISS"                            # last path: the ISS digipeater alias
PATHS = ["DIRECT", "WIDE1-1", "W1-1,W2-1", ARISS]  # shown on the radio (short)
PATH = 0                                   # DIRECT
MESSAGE = "HELLO"                          # default message text
OWN_SSID = 7                               # a handheld, as APRS TX's default
LEVEL = 66                                 # BK4819_TransmitTone's tone gain
TWIST = 0                                  # 2200 Hz gain = level x (8 + tw) / 8

UI = [
    ("T_TITLE",    "APRS MSG  PTT send 0 edit"),
    ("T_WAIT",     "wait ack #"),
    ("T_TRY",      " try "),
    ("T_SLASH4",   "/4"),
    ("T_FROM",     "From "),
    ("T_HINT",     "PTT send  0 edit  6 inbox"),
    ("T_HINT_INBOX", "6/EXIT back"),
    ("T_NOOWN",    "No own callsign"),
    ("T_NODST",    "No dest callsign"),
    ("T_NOMSG",    "No message"),
    ("T_MISMATCH", "Profile mismatch"),
    ("T_REINSTALL", "Reinstall APRS MSG"),
]
# Indexed by the app's status / ack-state enums (0 = none, shown as hint).
STATUS = ["", "TX denied", "No APRS CFG", "TX error", "TRANSMIT", "Set in APRS CFG"]
ACKSTATE = ["", "ACK #", "REJ #", "no ack #"]


def addr(call, last=False):
    call, _, ssid = call.upper().partition("-")
    if not (1 <= len(call) <= 6 and call.isalnum()):
        sys.exit(f"bad AX.25 address {call!r}")
    b = bytes(ord(c) << 1 for c in call.ljust(6))
    return b + bytes([0x60 | (int(ssid or 0) << 1) | (1 if last else 0)])


if len(WIDE) != 2 or len(PATHS) != len(WIDE) + 2:
    sys.exit("PATHS lists DIRECT, 1 and 2 WIDE entries (frame buffer), then ARISS")

a = Assets("APRSMSG")
# The mutable profile: magic, msg_len, route (path<<4 | own SSID),
# dest route ((twist+4)<<4 | dest SSID), level, msgnum, reserved, own len +
# call, dest len + call, message. Layout: ../aprsmsg_profile.h.
profile = struct.pack("<IBBBBBBB", PROFILE_MAGIC, len(MESSAGE),
                      PATH << 4 | OWN_SSID, (TWIST + 4) << 4, LEVEL, 1, 0, 0)
profile += (b" " * CALL_MAX + bytes([0]) + b" " * CALL_MAX +
            MESSAGE.encode("ascii").ljust(MSG_MAX, b" "))
if len(profile) != PROFILE_LEN:
    raise ValueError("APRS MSG profile layout changed")
a.prefix("F_PROFILE", profile)
ui_size = PROFILE_LEN
for name, s in UI:
    pad = -(len(s) + 1) % 4                 # keep every offset word-aligned
    a.text(name, s + "\0" * pad)
    ui_size += len(s) + 1 + pad
path_stride = 16                            # power of two: shift, not multiply
a.table("T_PATHS", PATHS, stride=path_stride)
ui_size += len(PATHS) * path_stride
a.table("T_STATUS", STATUS, stride=16)
ui_size += len(STATUS) * 16
a.table("T_ACKSTATE", ACKSTATE, stride=16)  # ditto (assets don't count
ui_size += len(ACKSTATE) * 16               # against the 4 KiB overlay)
a.const("UI_SIZE", ui_size)                 # the block draw() reads from 0
a.const("T_TITLE_CHARS", len("APRS MSG"))
# Frame templates, one per path (32-byte stride): destination, a blank
# source (the app writes the callsign and SSID, keeping the end bit),
# the path entries, control and PID. The app adds the info field and FCS.
def template(path):
    hops = WIDE[:path] if path < 3 else [ARISS]
    src = bytes([0x40] * 6 + [0x60 | (1 if path == 0 else 0)])
    f = addr(DEST) + src + b"".join(addr(h, last=(i == len(hops) - 1))
                                    for i, h in enumerate(hops)) + b"\x03\xf0"
    return f.ljust(32, b"\0")
a.raw("TMPL", b"".join(template(p) for p in range(4)))
a.const("TMPL_STRIDE", 32)
a.text("S_ACK", "ack")
# dem_t prefix: dc, filter/correlator words, pm/ps, r/ks, ring; then the
# cosine tables, so one read initializes the whole front end (as APRS RX).
FS = 9600
def cos_table(f):
    per = FS // math.gcd(FS, f)
    return [int(round(127 * math.cos(2 * math.pi * f * n / FS))) for n in range(per)]
a.u32("DEMOD_INIT", [2048 << 4] + [0] * 8 + [64, 64] + [0] * 18)
a.i8("COS1200", cos_table(1200))            # 8 entries
a.i8("COS2200", cos_table(2200))            # 48 entries

if __name__ == "__main__":
    a.main()
