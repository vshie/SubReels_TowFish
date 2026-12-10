#!/usr/bin/env python3
"""Exercise app/delphis.py: the Succorfish Delphis (NM3) reply parser, the
range and sound-speed maths, and the serial client against a fake port.

Reply examples are the ones printed in the Delphis User Guide v3.4.

Run with: python3 test_delphis.py
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "app"))

import delphis as d  # noqa: E402

FAILURES: list[str] = []


def check(label, condition, detail=""):
    print(f"  {'ok  ' if condition else 'FAIL'} {label}"
          + (f" {detail}" if detail and not condition else ""))
    if not condition:
        FAILURES.append(label)


print("\nreplies from the guide")
p = d.parse_reply
check("ping range", p(b"#R100T32000") == {"kind": "range", "addr": 100, "counts": 32000})
check("timeout", p(b"#TO")["kind"] == "timeout")
check("error", p(b"E")["kind"] == "error")
st = p(b"#A007V21996R001.001.000B2021-12-08T17:05:16")
check("status: address, volts, firmware",
      st["addr"] == 7 and abs(st["voltage_v"] - 5.034) < 0.001 and st["firmware"] == "1.1.0", str(st))
check("set address", p(b"#A007") == {"kind": "address", "addr": 7})
b = p(b"#B00705HelloQ56D+000")
check("broadcast with LQI", b["src"] == 7 and b["data"] == b"Hello"
      and b["lqi"] == 56 and b["doppler"] == 0, str(b))
u = p(b"#U05HelloQ56D-001")
check("unicast with LQI and negative Doppler", u["data"] == b"Hello" and u["doppler"] == -1)
check("unicast without LQI", p(b"#U05Hello") == {"kind": "unicast", "data": b"Hello"})
n = p(b"#NR000121P001068M000099")
check("noise", n["rms"] == 121 and n["pp"] == 1068 and n["mean"] == 99)
v = p(b"#B10027V21997R000124P001988M000099Q59D+001")
check("$V voltage and noise broadcast", v["src"] == 100 and v["noise_rms"] == 124
      and abs(v["voltage_v"] - 5.035) < 0.001 and v["lqi"] == 59)
check("system time", p(b"#XTE00000004127977") == {"kind": "ext", "ext": "T",
                                                  "enabled": True, "count": 4127977})
check("LQI enabled", p(b"#XQE") == {"kind": "ext", "ext": "Q", "enabled": True})
check("frame beacon", p(b"#F007")["src"] == 7)
check("quality", p(b"$C2") == {"kind": "quality", "corrected": 2})
check("failed decode quality", p(b"$C-")["corrected"] is None)
check("local ack", p(b"$P100") == {"kind": "ack", "echo": "$P100"})
check("unique id", p(b"#DID:0x00290035401151334E45-A8:0x99")["kind"] == "id")

print("\nframing")
buf = bytearray(b"\x00junk$P001\r\n#U04a\r\nbQ10D+002\r\n#R001T00213\r\n#R0")
f1, f2, f3 = d.take_frame(buf), d.take_frame(buf), d.take_frame(buf)
check("leading noise dropped, ack cut", f1 == b"$P001")
check("CR LF inside a payload kept by length", p(f2)["data"] == b"a\r\nb" and p(f2)["lqi"] == 10, repr(f2))
check("next frame intact", f3 == b"#R001T00213")
check("partial frame waits", d.take_frame(buf) is None and buf == bytearray(b"#R0"))

print("\nmaths")
check("guide example: T32000 at 1500 m/s is 1500 m", abs(d.range_m(32000) - 1500.0) < 1e-9)
check("one count is 4.69 cm in water", abs(d.range_m(1, 1500) - 0.046875) < 1e-9)
check("one count is 1.07 cm in air", abs(d.range_m(1, d.sound_speed_air(20)) - 0.0107) < 1e-4)
check("Mackenzie 25 degC 35 PSU surface ~1534.3", abs(d.sound_speed_seawater(25, 35, 0) - 1534.29) < 0.05)
check("Mackenzie 10 degC 35 PSU 1000 m ~1506.7",
      abs(d.sound_speed_seawater(10, 35, 1000) - 1506.7) < 0.5, f"{d.sound_speed_seawater(10, 35, 1000):.2f}")
check("fresh water 20 degC ~1482.3", abs(d.sound_speed_freshwater(20) - 1482.3) < 0.2)
check("air 20 degC ~343.2", abs(d.sound_speed_air(20) - 343.2) < 0.1)
check("medium dispatch", d.sound_speed("sea", 25) == d.sound_speed_seawater(25))
try:
    d.sound_speed("oil", 20)
    check("unknown medium rejected", False)
except ValueError:
    check("unknown medium rejected", True)


class FakeSerial:
    """Answers commands from a script; each write is recorded whole."""

    def __init__(self, answers):
        self.answers = answers          # {cmd bytes: reply bytes}
        self.writes = []
        self.pending = bytearray()
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.pending)

    def write(self, data):
        self.writes.append(bytes(data))
        self.pending.extend(self.answers.get(bytes(data), b""))

    def read(self, n):
        out = bytes(self.pending[:n])
        del self.pending[:n]
        return out

    def close(self):
        self.closed = True


class Clock:
    def __init__(self):
        self.t = 0.0
        self.slept = []

    def __call__(self):
        self.t += 0.01                  # every look at the clock costs 10 ms
        return self.t

    def sleep(self, s):
        self.slept.append(s)
        self.t += s


print("\nclient")
answers = {
    b"$P001": b"$P001\r\n#R001T00213\r\n",
    b"$P009": b"$P009\r\n#TO\r\n",
    b"$P007": b"$P007\r\n",                      # never answers
    b"$?": b"#A002V21996R001.005.000B2023-04-13T10:11:52\r\n",
    b"$A001": b"#A001\r\n",
    b"$N": b"#NR000121P001068M000099\r\n",
    b"$XQE": b"#XQE\r\n",
    b"$Z99": b"E\r\n",
    b"$M00105hello": b"$M00105\r\n#R001T00100\r\n",
}
ser = FakeSerial(answers)
clk = Clock()
c = d.DelphisClient("/dev/fake", serial_factory=lambda port, baud: ser,
                    clock=clk, sleep=clk.sleep)
r = c.ping(1)
check("waits out the 6 s bootloader window before the first command",
      clk.slept and abs(clk.slept[0] - d.BOOT_WINDOW_S) < 0.05, str(clk.slept))
check("ping returns the count", r["kind"] == "range" and r["counts"] == 213)
check("each command is one write", ser.writes == [b"$P001"])
c.ping(1)
check("no second boot wait", len(clk.slept) == 1)
check("modem timeout reported", c.ping(9)["kind"] == "timeout")
lt = c.ping(7, timeout_s=0.2)
check("silent modem times out locally", lt["kind"] == "timeout" and lt.get("local"))
check("status", c.status()["firmware"] == "1.5.0")
check("set address", c.set_address(1)["addr"] == 1)
check("noise", c.noise()["rms"] == 121)
check("LQI on", c.set_lqi(True)["enabled"] is True)
check("message with ack ranges", c.message_ack(1, b"hello")["counts"] == 100)
try:
    c.command(b"$Z99", lambda r: False, 0.5)
    check("E raises", False)
except d.DelphisError:
    check("E raises", True)
for bad in (lambda: c.set_address(300), lambda: c.message_ack(1, b"x")):
    try:
        bad()
        check("bad arguments rejected", False)
    except ValueError:
        check("bad arguments rejected", True)
ser.pending.extend(b"#U02hi\r\n")              # unsolicited data before a command
c.ping(1)
check("unsolicited data kept, not mistaken for a reply",
      c.received and c.received[-1]["data"] == b"hi")

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all delphis checks passed")
