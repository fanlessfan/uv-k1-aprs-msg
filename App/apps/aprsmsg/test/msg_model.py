#!/usr/bin/env python3
"""Model of the APRS MSG pair (APRS MSG + APRS CFG, v0.3): the frame of
aprsmsg_app.c rebuilt from the real assets (gen_assets.py), checked byte
for byte against the AX.25 reference of the APRS RX app (ax25.py),
round-tripped through its decoder and HDLC bit stream; the receive
parsing (addressee match, ack/rej, inbox, auto-ack scheduling) and the
send/retry/ack state machine replicated from parse()/house()/pollKeys()
and driven with a fake clock, channel-busy flag and TX-denied flag; and
the shared profile asset plus APRS CFG's configuration-proxy descriptor
checked against aprsmsg_profile.h.

The AFSK transmitter and the demodulator are APRS TX / APRS RX's (the
demodulator with its per-tone AGC, restored in v0.3), modelled in
../../aprstx/test/tx_model.py and ../../aprsrx/test/model_rx.py, so this
test covers what is new here: the message info field, the addressee
padding, the message number, the frame assembly around them, the
messenger parsing, and the robustness properties the v0.2 on-air hang
demanded: at most four transmissions per send whatever happens, ack/rej
stop the retries, auto-ack dedup and rate limit, EXIT responsive while
waiting, and an invalid profile never transmits. LED indication
(v0.3.7, TX/RX semantics in v0.3.8: red transmitting, green
receiving; v0.3.9 green debounced against noise) is display-only and is checked against the real C code
in handoff_host_test.c, not modelled here.

  msg_model.py        runs the checks
"""
import os, re, struct, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "aprsrx", "test"))
from ax25 import build, hdlc_bits, crc16, decode, addr as ref_addr

TXDELAY_FLAGS, TAIL_FLAGS = 40, 3
PATHS = [[], ["WIDE1-1"], ["WIDE1-1", "WIDE2-1"], ["ARISS"]]
MSG_MAX = 67
# messenger timing, aprsmsg_app.c
RETRY_MS, MAX_TX, GIVEUP_MS = 30000, 4, 135000
ACK_DELAY_MS, ACK_DEFER_MS, RETRY_DEFER_MS, SEND_DEFER_MS = 900, 5000, 5000, 2000
KEY_BLANK_MS, ACK_DEDUP_MS, ACK_RATE_MS = 500, 60000, 10000


def assets(app="aprsmsg"):
    d = tempfile.mkdtemp()
    b, h = os.path.join(d, "a.bin"), os.path.join(d, "a.h")
    subprocess.run([sys.executable,
                    os.path.join(HERE, "..", "..", app, "gen_assets.py"), b, h],
                   check=True)
    defs = dict(re.findall(r"#define (\w+) (\d+)u", open(h).read()))
    return open(b, "rb").read(), {k: int(v) for k, v in defs.items()}


def put_call(o, call, ssid):
    """aprsmsg_app.c putCall()."""
    o += call.encode()
    if ssid:
        o += b"-"
        if ssid >= 10:
            o += b"1"; ssid -= 10
        o += bytes([ord("0") + ssid])
    return o


def build_c(blob, D, own, own_ssid, dst, dst_ssid, path, text, msgnum):
    """aprsmsg_app.c build(): the template from the assets, the rest as coded.
    msgnum 0 = no {NN (the auto-ack, text "ackNN")."""
    k = 16 + (1 if path == 3 else path) * 7
    f = bytearray(blob[D["TMPL"] + path * D["TMPL_STRIDE"]:
                       D["TMPL"] + path * D["TMPL_STRIDE"] + k])
    for i in range(6):
        f[7 + i] = (ord(own[i]) if i < len(own) else ord(" ")) << 1
    f[13] = (f[13] & 1) | 0x60 | (own_ssid << 1)       # keep the end bit
    info = bytearray(b":")
    info = put_call(info, dst, dst_ssid)
    while len(info) < 10:                              # addressee padded to 9
        info.append(ord(" "))
    info.append(ord(":"))
    info += text.encode("ascii")
    if msgnum:
        tens, ones = 0, msgnum                         # by subtraction, as in C
        while ones >= 10:
            ones -= 10; tens += 1
        info += b"{" + bytes([ord("0") + tens, ord("0") + ones])
    f += info
    c = 0xFFFF                                         # CRC-16/X.25
    for x in f:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    c ^= 0xFFFF
    return bytes(f) + bytes([c & 0xFF, c >> 8])


def reference(own, own_ssid, dst, dst_ssid, path, text, msgnum):
    src = own + ("-%d" % own_ssid if own_ssid else "")
    addressee = dst + ("-%d" % dst_ssid if dst_ssid else "")
    info = ":%-9s:%s" % (addressee, text)
    if msgnum:
        info += "{%02d" % msgnum
    return build(src, "APZK5", PATHS[path], info), info


def check(blob, D, own, own_ssid, dst, dst_ssid, path, text, msgnum):
    got = build_c(blob, D, own, own_ssid, dst, dst_ssid, path, text, msgnum)
    want, info = reference(own, own_ssid, dst, dst_ssid, path, text, msgnum)
    case = (own, own_ssid, dst, dst_ssid, path, text[:12], msgnum)
    assert got == want, (case, got.hex(), want.hex())
    assert got[:7] == ref_addr("APZK5"), case
    src = own + ("-%d" % own_ssid if own_ssid else "")
    assert got[7:14] == ref_addr(src, last=path == 0), case
    hops = len(PATHS[path])
    assert got[14 + 7 * hops:16 + 7 * hops] == b"\x03\xF0", case
    assert got[16 + 7 * hops:-2].decode() == info, case
    assert info[0] == ":" and info[10] == ":" and len(info[:11]) == 11, case
    assert crc16(got[:-2]) == got[-2] | (got[-1] << 8), case
    hop_s = "".join("," + h for h in PATHS[path])
    assert decode(got) == "%s>APZK5%s:%s" % (src, hop_s, info), (case, decode(got))
    bits = hdlc_bits(got)
    flag = [(0x7E >> i) & 1 for i in range(8)]
    assert bits[:8 * TXDELAY_FLAGS] == flag * TXDELAY_FLAGS, case
    assert bits[-8 * TAIL_FLAGS:] == flag * TAIL_FLAGS, case
    body = bits[8 * TXDELAY_FLAGS:-8 * TAIL_FLAGS]
    ones = 0
    for b in body:
        ones = ones + 1 if b else 0
        assert ones < 6, case
    return got


# ---- profile asset + APRS CFG proxy descriptor ----

def profile_checks(blob, D):
    """The factory profile in APRS MSG's assets and APRS CFG's proxy
    descriptor, against ../aprsmsg_profile.h (91 bytes, magic "AMG1")."""
    n = 0
    p = blob[D["F_PROFILE"]:D["F_PROFILE"] + 91]
    magic, msg_len, route, droute, level, msgnum, reserved, own_len = \
        struct.unpack("<IBBBBBBB", p[:11])
    assert magic == 0x31474D41, hex(magic); n += 1          # "AMG1"
    assert (msg_len, own_len, p[17]) == (5, 0, 0); n += 1   # HELLO; calls set in APRS CFG
    assert (route >> 4, route & 15) == (0, 7); n += 1       # DIRECT, own SSID 7
    assert (droute >> 4, droute & 15) == (4, 0); n += 1     # twist 0, dest SSID 0
    assert (level, msgnum, reserved) == (66, 1, 0); n += 1
    assert p[11:17] == b"      " and p[18:24] == b"      "; n += 1
    assert p[24:91] == b"HELLO" + b" " * 62; n += 1

    eblob, E = assets("aprscfg")
    proxy = eblob[E["CFG_PROXY"]:E["CFG_PROXY"] + 28]
    pmagic, name, offset, length, res, target_magic = \
        struct.unpack("<I16sHBBI", proxy)
    assert name.rstrip(b"\0") == b"APRS MSG", name; n += 1
    assert (offset, length, res) == (0, 91, 0); n += 1
    assert target_magic == 0x31474D41; n += 1
    assert pmagic != 0; n += 1
    menu = [eblob[E["T_MENU"] + i * E["T_MENU_STRIDE"]:
                  E["T_MENU"] + (i + 1) * E["T_MENU_STRIDE"]].split(b"\0")[0]
            for i in range(E["MENU_COUNT"])]
    assert menu == [b"Own", b"Dest", b"Path", b"Level", b"Twist",
                    b"Msg #", b"Message", b"SEND"], menu
    n += 1
    paths = [eblob[E["T_PATHS"] + i * E["T_PATHS_STRIDE"]:
                   E["T_PATHS"] + (i + 1) * E["T_PATHS_STRIDE"]].split(b"\0")[0]
             for i in range(4)]
    assert paths == [b"DIRECT", b"WIDE1-1", b"WIDE1-1,WIDE2-1", b"ARISS"], paths
    n += 1
    return n


# ---- receive parsing + send/retry/ack state machine, replicated ----

def is_ui(f):
    """isUI(): info offset in the FCS-stripped frame, or 0."""
    end, e = len(f), 13
    while not (f[e] & 1) and e + 7 < end + 2:
        e += 7
    if (f[e] & 1) and e + 2 < end + 2 and f[e + 1] == 0x03 and f[e + 2] == 0xF0:
        return e + 3
    return 0


class App:
    """aprsmsg_app.c parse()/house()/pollKeys() with a fake clock.

    Transmissions are recorded as (time_ms, kind, frame) with kind "msg"
    (the counted message frame) or "ack" (auto-ack). house() is called
    every 50 ms of fake time; busy/denied are set by the test."""
    def __init__(self, blob, D, own="VA3ABC", own_ssid=7, dst="VA3XYZ",
                 dst_ssid=7, path=1, msg="Hello", next_num=1, profile_ok=True):
        self.blob, self.D = blob, D
        self.own, self.own_ssid = own, own_ssid
        self.dst, self.dst_ssid, self.path, self.msg = dst, dst_ssid, path, msg
        self.next_num, self.profile_ok = next_num, profile_ok
        self.now = 0
        self.busy = False
        self.denied = False
        self.running = True
        self.screen = "main"
        self.status = None
        self.ack_state = None      # None / WAIT / ACK / REJ / GAVEUP
        self.ack_num = 0
        self.tx_count = 0
        self.sent = None
        self.retry_at = self.give_up_at = 0
        self.send_req_at = 0
        self.ack_at = 0
        self.ack_to = None         # (call, ssid, num) scheduled / last acked
        self.acked_num, self.acked_at = 0, 0  # dedup + rate limit share it
        self.inbox = None          # (sender, ssid, text)
        self.held_key = None       # None = released, "MUST_RELEASE", or a key
        self.physical = None       # key physically down right now
        self.blank_until = 0
        self.tx_log = []

    # -- transmit(): one frame on the air, ~1 s, then fresh-press + blanking
    def transmit(self, kind, frame):
        self.tx_log.append((self.now, kind, frame))
        self.now += 1000
        self.held_key = "MUST_RELEASE"
        self.blank_until = self.now + KEY_BLANK_MS
        self.status = None

    def transmit_msg(self):
        """The one counting place: hard cap MAX_TX per send."""
        if self.tx_count >= MAX_TX or self.denied:
            return False
        self.tx_count += 1
        self.transmit("msg", self.sent)
        return True

    def start_send(self):
        if not self.own or not self.dst or not self.msg:
            self.status = "SETUP"; return
        if self.denied:
            self.status = "DENIED"; return
        self.sent = build_c(self.blob, self.D, self.own, self.own_ssid,
                            self.dst, self.dst_ssid, self.path, self.msg,
                            self.next_num)
        self.ack_num = self.next_num
        self.next_num = 1 if self.next_num >= 99 else self.next_num + 1
        self.tx_count = 0
        if not self.transmit_msg():
            self.status = "DENIED"; return
        self.ack_state = "WAIT"
        self.retry_at = self.now + RETRY_MS
        self.give_up_at = self.now + GIVEUP_MS

    @staticmethod
    def due_act(now, at, defer, bz):
        d = now - at
        return d >= 0 and (not bz or d >= defer)

    def house(self):
        now = self.now
        if self.send_req_at and self.due_act(now, self.send_req_at,
                                             SEND_DEFER_MS, self.busy):
            self.send_req_at = 0
            self.start_send()
        if self.ack_at and self.due_act(now, self.ack_at, ACK_DEFER_MS, self.busy):
            fresh = now - self.ack_at < ACK_DEFER_MS
            self.ack_at = 0
            if fresh and self.own and not self.denied:
                call, ssid, num = self.ack_to
                frame = build_c(self.blob, self.D, self.own, self.own_ssid,
                                call, ssid, self.path, "ack%02d" % num, 0)
                self.transmit("ack", frame)
                self.acked_num = num
                self.acked_at = self.now
        if (self.ack_state == "WAIT" and
                self.due_act(now, self.retry_at, RETRY_DEFER_MS, self.busy)):
            if self.tx_count >= MAX_TX or now >= self.give_up_at:
                self.ack_state = "GAVEUP"
            elif self.transmit_msg():
                self.retry_at = self.now + RETRY_MS
            else:
                self.retry_at = now + 5000

    def run(self, until_ms):
        """Advance fake time, housekeeping every 50 ms, as listen() does."""
        while self.now < until_ms and self.running:
            self.now += 50
            self.key(self.physical)   # pollKeys() every slot
            self.house()

    def key(self, key):
        """pollKeys(): press edge, fresh press only, EXIT always answers."""
        self.physical = key
        if key is None:
            self.held_key = None
            return
        if key == self.held_key:
            return
        fresh = self.held_key is None
        self.held_key = key
        if key == "EXIT":
            if self.screen == "inbox":
                self.screen = "main"
            else:
                self.running = False
            return
        if not fresh:
            return
        self.status = None
        if key in ("PTT", "MENU"):
            if self.screen == "inbox":
                self.screen = "main"
            elif self.profile_ok:
                if self.now < self.blank_until:
                    return
                if self.ack_state == "WAIT":
                    if self.tx_count < MAX_TX:
                        self.retry_at = self.now
                else:
                    self.send_req_at = self.now | 1
        elif key == "6":   # always toggles; empty inbox shows "No message"
            self.screen = "inbox" if self.screen == "main" else "main"

    def press(self, key):
        self.key(key); self.key(None)

    # -- parse()
    def addressee_is_us(self, a):
        n = 0
        while n < 9 and a[n:n+1] not in (b" ", b"-"):
            n += 1
        if a[:n] != self.own.encode() or n != len(self.own):
            return False
        if n >= 9 or a[n:n+1] == b" ":
            return True
        ssid = 0
        for i in range(n + 1, 9):
            if a[i:i+1] == b" ":
                break
            if not 48 <= a[i] <= 57:
                return False
            ssid = ssid * 10 + (a[i] - 48)
        return ssid == self.own_ssid

    @staticmethod
    def ack_number(t):
        # trailing spaces/CR/LF already trimmed by parse() (Kenwood CR bug)
        if len(t) != 5 or not (48 <= t[3] <= 57 and 48 <= t[4] <= 57):
            return None
        if t[:3] == b"ack":
            rej = False
        elif t[:3] == b"rej":
            rej = True
        else:
            return None
        return (t[3] - 48) * 10 + (t[4] - 48), rej

    def parse(self, frame):
        f = frame[:-2]
        info_off = is_ui(f)
        assert info_off, frame.hex()
        src = bytes(c >> 1 for c in f[7:13]).decode().replace(" ", "")
        src_ssid = (f[13] >> 1) & 15
        if not self.own:
            return
        info = f[info_off:]
        if len(info) < 11 or info[0:1] != b":" or info[10:11] != b":":
            return
        if not self.addressee_is_us(info[1:10]):
            return
        text = info[11:11 + MSG_MAX + 3]
        while text and text[-1] <= 0x20:   # trailing space/CR/LF (Kenwood CR)
            text = text[:-1]
        ack = self.ack_number(text)
        if ack is not None:
            num, rej = ack
            if self.ack_state == "WAIT" and num == self.ack_num and src == self.dst:
                self.ack_state = "REJ" if rej else "ACK"
            return
        if src == self.own and src_ssid == self.own_ssid:
            return                      # our own frame back via a digipeater
        numbered = (len(text) >= 3 and text[-3:-2] == b"{"
                    and 48 <= text[-2] <= 57 and 48 <= text[-1] <= 57)
        disp = text[:-3] if numbered else text
        disp = disp[:MSG_MAX]
        self.inbox = (src, src_ssid, disp.decode())
        if self.screen == "main":
            self.screen = "inbox"
        if numbered:
            num = (text[len(disp) + 1] - 48) * 10 + (text[len(disp) + 2] - 48)
            if (self.acked_at and num == self.acked_num and
                    self.ack_to and src == self.ack_to[0] and
                    src_ssid == self.ack_to[1] and
                    self.now - self.acked_at < ACK_DEDUP_MS):
                return                  # same sender + number within the minute
            self.ack_to = (src, src_ssid, num)
            # rate limit by scheduling, not dropping (as the C code)
            at = self.now + ACK_DELAY_MS
            if self.acked_at and at - self.acked_at < ACK_RATE_MS:
                at = self.acked_at + ACK_RATE_MS
            self.ack_at = at

    def msg_tx_times(self):
        return [t for t, kind, _ in self.tx_log if kind == "msg"]

    def ack_tx_times(self):
        return [t for t, kind, _ in self.tx_log if kind == "ack"]


def msg_frame(src, addressee, text, path=("WIDE1-1",)):
    return build(src, "APZK5", list(path), ":%-9s:%s" % (addressee, text))


def parse_checks(blob, D):
    n = 0
    def app(waiting=False, ack_num=0):
        a = App(blob, D)
        if waiting:
            a.ack_state, a.ack_num = "WAIT", ack_num
        return a

    a = app(True, 1)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack01"))
    assert a.ack_state == "ACK" and a.inbox is None; n += 1
    # ack with trailing spaces (some stations pad): still an ack
    a = app(True, 1)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack01  "))
    assert a.ack_state == "ACK"; n += 1
    # THE v0.3.2 on-air failure: a Kenwood TH-D75 appends a carriage
    # return after the ack ("ack04\r"). v0.3.2 required exactly five
    # characters, so the ack fell through to the inbox as a message and
    # the retries ran on. Distinct callsigns, waiting on #04.
    a = app(True, 4)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack04\r"))
    assert a.ack_state == "ACK" and a.inbox is None; n += 1
    a = app(True, 4)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "rej04\r"))
    assert a.ack_state == "REJ" and a.inbox is None; n += 1
    a = app(True, 4)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack04\r\n"))
    assert a.ack_state == "ACK"; n += 1
    # same callsign + SSID bench test (own other radio): the ack counts,
    # even though a non-ack frame from our own call-SSID is ignored below
    a = App(blob, D, dst="VA3ABC", dst_ssid=7)
    a.ack_state, a.ack_num = "WAIT", 4
    a.parse(msg_frame("VA3ABC-7", "VA3ABC-7", "ack04\r"))
    assert a.ack_state == "ACK" and a.inbox is None; n += 1
    # a numbered reply with the Kenwood CR after the message id: shown
    # without the {NN, and auto-acked
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hello back{03\r"))
    assert a.inbox == ("VA3XYZ", 7, "Hello back"), a.inbox
    a.run(a.now + 2000)
    assert len(a.ack_tx_times()) == 1; n += 1
    # ack from the addressee's other SSID: base-callsign match accepts
    a = app(True, 1)
    a.parse(msg_frame("VA3XYZ-9", "VA3ABC-7", "ack01"))
    assert a.ack_state == "ACK"; n += 1
    a = app(True, 1)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack02"))
    assert a.ack_state == "WAIT"; n += 1
    a = app(True, 1)
    a.parse(msg_frame("W1AW-7", "VA3ABC-7", "ack01"))
    assert a.ack_state == "WAIT"; n += 1
    a = app(True, 42)
    a.parse(msg_frame("VA3XYZ", "VA3ABC", "rej42"))
    assert a.ack_state == "REJ"; n += 1
    a = app(True, 1)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-9", "ack01"))
    assert a.ack_state == "WAIT"; n += 1

    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hello back{03"))
    assert a.inbox == ("VA3XYZ", 7, "Hello back"), a.inbox
    assert a.screen == "inbox"
    a.run(a.now + 2000)
    want, _ = reference("VA3ABC", 7, "VA3XYZ", 7, 1, "ack03", 0)
    assert [f for _, k, f in a.tx_log if k == "ack"] == [want]
    assert decode(want) == "VA3ABC-7>APZK5,WIDE1-1::VA3XYZ-7 :ack03"
    n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-9", "VA3ABC", "Hi{10"))
    assert a.inbox == ("VA3XYZ", 9, "Hi"), a.inbox
    a.run(a.now + 2000)
    want, _ = reference("VA3ABC", 7, "VA3XYZ", 9, 1, "ack10", 0)
    assert [f for _, k, f in a.tx_log if k == "ack"] == [want]; n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "No number here"))
    assert a.inbox == ("VA3XYZ", 7, "No number here")
    a.run(a.now + 2000)
    assert not a.ack_tx_times(); n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "W1AW-7", "Hello{01"))
    assert a.inbox is None; a.run(a.now + 2000)
    assert not a.ack_tx_times(); n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-9", "Hello{01"))
    assert a.inbox is None; n += 1
    a = app()
    a.parse(build("VA3XYZ-7", "APZK5", ["WIDE1-1"],
                  "!4903.50N/07201.75W-Test"))
    assert a.inbox is None; n += 1
    for info in [":", ":VA3ABC-7", ":VA3ABC-7:", "xVA3ABC-7 :Hi{01",
                 ":VA3ABC-7 xHi{01", ""]:
        a = app()
        a.parse(build("VA3XYZ-7", "APZK5", ["WIDE1-1"], info))
        assert a.inbox is None, info
        n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "{07"))
    assert a.inbox == ("VA3XYZ", 7, ""), a.inbox; n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "A" * 67 + "{05"))
    assert a.inbox == ("VA3XYZ", 7, "A" * 67), a.inbox; n += 1
    a = app()
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Via digi{02",
                      path=("WIDE1-1*", "WIDE2-1")))
    assert a.inbox == ("VA3XYZ", 7, "Via digi"), a.inbox; n += 1
    # our own frame back through a digipeater, even addressed to ourselves:
    # never inbox, never acked (the v0.2 auto-ack loop guard)
    a = app(True, 1)
    a.parse(check(blob, D, "VA3ABC", 7, "VA3XYZ", 7, 1, "Hello", 1))
    assert a.ack_state == "WAIT" and a.inbox is None; n += 1
    a = app()
    a.parse(msg_frame("VA3ABC-7", "VA3ABC-7", "Echo{01"))
    assert a.inbox is None
    a.run(a.now + 2000)
    assert not a.ack_tx_times(); n += 1
    # same base callsign, different SSID: a different station, acked
    a = app()
    a.parse(msg_frame("VA3ABC-9", "VA3ABC-7", "Other radio{04"))
    assert a.inbox == ("VA3ABC", 9, "Other radio"), a.inbox; n += 1
    return n


def state_checks(blob, D):
    n = 0

    # THE v0.2 property: no ack ever decoded -> exactly 4 transmissions
    # (send + 3 retries, 30 s apart), then give up and stay responsive.
    a = App(blob, D)
    a.press("PTT")
    a.run(300000)
    times = a.msg_tx_times()
    assert len(times) == 4, times
    assert all(29000 <= times[i + 1] - times[i] <= 32000 for i in range(3)), times
    assert a.ack_state == "GAVEUP"
    a.press("EXIT")
    assert not a.running; n += 1

    # ack after the first send stops everything
    a = App(blob, D)
    a.press("PTT"); a.run(2000)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack01"))
    a.run(300000)
    assert len(a.msg_tx_times()) == 1 and a.ack_state == "ACK"; n += 1

    # ack after two retries stops the rest
    a = App(blob, D)
    a.press("PTT"); a.run(70000)
    assert len(a.msg_tx_times()) == 3
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack01"))
    a.run(300000)
    assert len(a.msg_tx_times()) == 3 and a.ack_state == "ACK"; n += 1

    # rej stops retries at once
    a = App(blob, D)
    a.press("PTT"); a.run(2000)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "rej01"))
    a.run(300000)
    assert len(a.msg_tx_times()) == 1 and a.ack_state == "REJ"; n += 1

    # THE reported v0.3.2 scenario, both send entry paths: message #04
    # to a Kenwood TH-D75 (different callsign), its "ack04\r" (trailing
    # carriage return) must stop the retries after one transmission.
    a = App(blob, D, next_num=4)                # direct PTT send
    a.press("PTT"); a.run(2000)
    assert a.ack_num == 4 and a.ack_state == "WAIT"
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack04\r"))
    a.run(300000)
    assert len(a.msg_tx_times()) == 1 and a.ack_state == "ACK"
    assert a.inbox is None; n += 1
    a = App(blob, D, next_num=99)               # APRS CFG SEND handoff:
    a.next_num = 4                              # handed-over number adopted,
    a.send_req_at = a.now | 1                   # send requested at launch
    a.run(2000)
    assert a.ack_num == 4 and a.ack_state == "WAIT"
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack04\r"))
    a.run(300000)
    assert len(a.msg_tx_times()) == 1 and a.ack_state == "ACK"; n += 1
    # same callsign + SSID on both radios (bench): ack still stops retries
    a = App(blob, D, dst="VA3ABC", dst_ssid=7, next_num=4)
    a.press("PTT"); a.run(2000)
    a.parse(msg_frame("VA3ABC-7", "VA3ABC-7", "ack04\r"))
    a.run(300000)
    assert len(a.msg_tx_times()) == 1 and a.ack_state == "ACK"; n += 1

    # EXIT during wait-ack quits immediately, no more transmissions
    a = App(blob, D)
    a.press("PTT"); a.run(5000)
    a.press("EXIT")
    assert not a.running
    a.run(300000)
    assert len(a.msg_tx_times()) == 1; n += 1

    # PTT resend-now counts against the same cap of four
    a = App(blob, D)
    a.press("PTT"); a.run(2000)
    for _ in range(6):
        a.run(a.now + 2000)
        a.press("PTT")
        a.run(a.now + 2000)
    a.run(300000)
    assert len(a.msg_tx_times()) == 4, a.msg_tx_times(); n += 1

    # a held / phantom PTT after TX cannot retrigger: fresh press + blanking
    a = App(blob, D)
    a.key("PTT")                    # press and hold through the transmission
    a.run(5000)
    assert len(a.msg_tx_times()) == 1
    a.key(None)                     # release inside the blanking window
    a.press("PTT")                  # fresh press, still blanked if too soon
    a.run(300000)
    assert len(a.msg_tx_times()) <= 4; n += 1

    # busy channel: send defers at most SEND_DEFER, retry at most
    # RETRY_DEFER, then transmits anyway; still exactly four in total
    a = App(blob, D)
    a.busy = True
    a.press("PTT")
    a.run(10000)
    assert len(a.msg_tx_times()) == 1, a.msg_tx_times()   # went anyway
    a.run(400000)
    assert len(a.msg_tx_times()) == 4 and a.ack_state == "GAVEUP"; n += 1

    # TX denied the whole time: nothing transmits, wait still bounded
    a = App(blob, D)
    a.denied = True
    a.press("PTT")
    a.run(300000)
    assert not a.tx_log and a.status == "DENIED"; n += 1

    # TX denied only at retry time: retries re-try on a bounded cadence,
    # give-up deadline ends the wait, transmissions stay within the cap
    a = App(blob, D)
    a.press("PTT"); a.run(2000)
    a.denied = True
    a.run(400000)
    assert len(a.msg_tx_times()) == 1 and a.ack_state == "GAVEUP"; n += 1

    # invalid / incomplete profile refuses to transmit
    for kw in [dict(own=""), dict(dst=""), dict(msg="")]:
        a = App(blob, D, **kw)
        a.press("PTT"); a.run(10000)
        assert not a.tx_log and a.status == "SETUP", kw
        n += 1
    a = App(blob, D, profile_ok=False)
    a.press("PTT"); a.run(10000)
    assert not a.tx_log; n += 1

    # auto-ack dedup: digipeater copies + sender retries within a minute
    # are acked once; a retry after the minute is acked again
    a = App(blob, D)
    for _ in range(5):
        a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hi{03"))
        a.run(a.now + 2000)
    assert len(a.ack_tx_times()) == 1, a.ack_tx_times()
    a.run(a.now + 70000)
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hi{03"))
    a.run(a.now + 2000)
    assert len(a.ack_tx_times()) == 2; n += 1

    # auto-ack rate limit: distinct messages acked at most once per 10 s;
    # an ack due inside the window is deferred to its end, not dropped
    # (the single pending slot keeps only the newest: {03, not {02)
    a = App(blob, D)
    for num in (1, 2, 3):
        a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hi{%02d" % num))
        a.run(a.now + 2000)
    assert len(a.ack_tx_times()) == 1, a.ack_tx_times()
    a.run(a.now + 15000)
    assert len(a.ack_tx_times()) == 2, a.ack_tx_times()  # deferred {03 ack
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hi{04"))
    a.run(a.now + 15000)
    assert len(a.ack_tx_times()) == 3; n += 1

    # auto-ack dropped when the channel stays busy past the deferral
    a = App(blob, D)
    a.busy = True
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hi{03"))
    a.run(a.now + 20000)
    assert not a.ack_tx_times(); n += 1

    # message numbers advance and wrap 99 -> 01
    a = App(blob, D, next_num=99)
    a.press("PTT"); a.run(2000)
    assert a.ack_num == 99 and a.next_num == 1
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "ack99"))
    a.run(a.now + 2000)
    a.press("PTT"); a.run(a.now + 2000)
    assert a.ack_num == 1 and len(a.msg_tx_times()) == 2; n += 1

    # inbox key toggles, EXIT from inbox returns to main, then quits;
    # with an empty inbox (every launch: RAM-only) 6 still opens it
    a = App(blob, D)
    a.press("6"); assert a.screen == "inbox" and a.inbox is None
    a.press("6"); assert a.screen == "main"
    a.parse(msg_frame("VA3XYZ-7", "VA3ABC-7", "Hi"))
    assert a.screen == "inbox"
    a.press("EXIT"); assert a.screen == "main" and a.running
    a.press("6"); assert a.screen == "inbox"
    a.press("6"); assert a.screen == "main"
    a.press("EXIT"); assert not a.running; n += 1
    return n


def gap_checks():
    """Sampling gaps (v0.3.1 RX failure): listen() polls keys in the
    housekeeping slot, deferred while a slicer is busy, as APRS RX.
    Polling every 50 ms slot regardless punched a ~400 us hole in the
    sampling mid-frame; in the APRS RX demod model a periodic hole of
    2+ samples per 480 stops decoding entirely, while holes only before
    the frame (deferred) decode fine. Pin both facts."""
    from model_rx import Demod, sine_wave, channel
    ack = build("VA3XYZ-7", dst="APD75", path=("WIDE1-1",),
                info=":VA3ABC-7 :ack01")
    burst = int(0.150 * 9600)          # channel()'s leading noise gap
    n = 0
    for twist in (0.0, -5.0):
        adc = channel(sine_wave(ack, twist_db=twist), mode="std", seed=3)
        for phase in range(0, 480, 80):
            for gap, when, want in ((4, "periodic", False),
                                    (4, "deferred", True),
                                    (1, "periodic", True)):
                d = Demod()
                for i, s in enumerate(adc):
                    if (i + phase) % 480 >= 480 - gap and \
                            (when == "periodic" or i < burst):
                        continue       # slot hole: sample never fed
                    d.sample(s)
                assert bool(d.frames) == want, (twist, phase, gap, when)
                n += 1
    return n


def main():
    blob, D = assets()
    n = 0
    # every path (ARISS restored), own SSID 0 / 7 / 15
    for path in range(4):
        for own_ssid in (0, 7, 15):
            check(blob, D, "VA3ABC", own_ssid, "VA3XYZ", 7, path, "Hello", 1)
            n += 1
    # addressee padding: 6, 8 and 9 characters before the colon
    for dst, dst_ssid in [("VA3XYZ", 0), ("VA3XYZ", 7), ("VA3XYZ", 9),
                          ("VA3XYZ", 10), ("ABCDEF", 15), ("VA3XY", 15),
                          ("W1AW", 0), ("K7", 3)]:
        check(blob, D, "VA3ABC", 7, dst, dst_ssid, 1, "Hello", 1)
        n += 1
    # message numbers, including the 99 -> 01 wrap endpoints
    for msgnum in (1, 9, 10, 42, 99):
        check(blob, D, "VA3ABC", 7, "VA3XYZ", 7, 2, "Hello", msgnum)
        n += 1
    # text: punctuation the keypad can type, lowercase, the 67-char maximum
    for text in ["Hello", "Meet at 18:30, bring the HT!", "qrp test - pls ack",
                 "73 de VA3ABC", "A" * 67, "x"]:
        check(blob, D, "VA3ABC", 7, "VA3XYZ", 7, 1, text, 1)
        n += 1
    # short own callsign, DIRECT; ARISS; and the auto-ack shape (no {NN)
    check(blob, D, "W1AW", 0, "VA3XYZ", 0, 0, "Hello", 1); n += 1
    check(blob, D, "VA3ABC", 7, "VA3XYZ", 7, 3, "Hello via ISS", 1); n += 1
    check(blob, D, "VA3ABC", 7, "VA3XYZ", 7, 1, "ack01", 0); n += 1

    # the example from the design: :VA3XYZ-7 :Hello{01
    f = check(blob, D, "VA3ABC", 7, "VA3XYZ", 7, 1, "Hello", 1)
    assert decode(f) == "VA3ABC-7>APZK5,WIDE1-1::VA3XYZ-7 :Hello{01", decode(f)
    print("msg_model: %d frames byte-identical to ax25.build, FCS and decode OK" % n)
    print("example:   %s (%d bytes)" % (decode(f), len(f)))
    p = profile_checks(blob, D)
    print("msg_model: %d profile/proxy checks OK (AMG1 defaults, APRS CFG descriptor)" % p)
    m = parse_checks(blob, D)
    print("msg_model: %d receive-parsing cases OK (ack/rej/inbox/auto-ack)" % m)
    s = state_checks(blob, D)
    print("msg_model: %d state-machine cases OK (cap of exactly 4 TX, ack/rej "
          "stop, dedup/rate limit, EXIT in wait, invalid profile)" % s)
    g = gap_checks()
    print("msg_model: %d sampling-gap cases OK (keys deferred while busy; "
          "periodic 4-sample holes kill decode)" % g)


if __name__ == "__main__":
    main()
