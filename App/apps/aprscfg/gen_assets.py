#!/usr/bin/env python3
"""APRS CFG texts and the declarative APRS MSG profile proxy.

The profile itself lives in APRS MSG's assets (see ../aprsmsg_profile.h);
the descriptor below redirects this app's cfg_load/cfg_save to that block,
exactly as APRS Edit edits APRS TX's profile. Reinstalling APRS MSG
restores the profile defaults; reinstalling APRS CFG changes nothing.
"""
import os, struct, sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from app_assets import Assets, cdefine

PROXY_MAGIC = cdefine("app_config_proxy.h", "APP_CONFIG_PROXY_MAGIC")
PROFILE_MAGIC = cdefine("aprsmsg_profile.h", "APRSMSG_PROFILE_MAGIC")
PROFILE_LEN = cdefine("aprsmsg_profile.h", "APRSMSG_PROFILE_LEN")
TARGET = b"APRS MSG"

# app_config_proxy_t: magic, padded target name, target asset offset/length,
# reserved byte, then the marker expected at the target offset.
proxy = struct.pack("<I16sHBBI", PROXY_MAGIC, TARGET.ljust(16, b"\0"),
                    0, PROFILE_LEN, 0, PROFILE_MAGIC)
if len(proxy) != 28:
    raise ValueError("configuration proxy descriptor layout changed")

UI = [
    ("T_TITLE", "APRS CFG"),
    ("T_MODE_UP", "ABC"),
    ("T_MODE_LO", "abc"),
    ("T_MODE_NUM", "123"),
    ("T_NONE", "(none)"),
    ("T_EMPTY", "(empty)"),
    ("T_MISSING1", "CFG/FW MISMATCH"),
    ("T_MISSING2", "UPDATE REQUIRED"),
    ("T_NOAPP", "No APRS MSG app"),
    ("T_HINT_INDEX", "MENU edit  PTT send  EXIT"),
    ("T_HINT_EDIT", "MENU ok  EXIT cancel  F del"),
    ("T_HINT_VALUE", "UP/DN change  MENU ok  EXIT"),
    ("T_HINT_EXIT", "EXIT"),
]

MENU = ["Own", "Dest", "Path", "Level", "Twist", "Msg #", "Message", "SEND"]
PATHS = ["DIRECT", "WIDE1-1", "WIDE1-1,WIDE2-1", "ARISS"]   # APRS MSG path order

a = Assets("APRSCFG")
a.prefix("CFG_PROXY", proxy)
ui_size = len(proxy)
for name, value in UI:
    pad = -(len(value) + 1) % 4                 # keep every offset word-aligned
    a.text(name, value + "\0" * pad)
    ui_size += len(value) + 1 + pad
menu_stride = 12
a.table("T_MENU", MENU, stride=menu_stride)
ui_size += len(MENU) * menu_stride
path_stride = 16
a.table("T_PATHS", PATHS, stride=path_stride)
ui_size += len(PATHS) * path_stride
a.const("UI_SIZE", ui_size)
a.const("T_TITLE_CHARS", len("APRS CFG"))
a.const("MENU_COUNT", len(MENU))
# Multi-tap key map, as APRS Edit: key 0 is space, key 1 punctuation,
# keys 2-9 the letters. Entries are NUL-padded to the stride.
KEYS = [" ", ".,?!", "ABC", "DEF", "GHI", "JKL", "MNO", "PQRS", "TUV", "WXYZ"]
a.raw("KEYMAP", b"".join(value.encode("ascii").ljust(5, b"\0") for value in KEYS))
a.const("KEYMAP_STRIDE", 5)

if __name__ == "__main__":
    a.main()
