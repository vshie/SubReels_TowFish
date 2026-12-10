"""Succorfish Delphis (NM3 nanomodem) acoustic modem: reply parser and a
small serial client.

The modem speaks ASCII over RS232 at 9600 8N1 (Delphis User Guide v3.4):

* commands start with ``$`` and have no terminator, and must arrive as one
  contiguous burst (a gap over 2 ms between bytes aborts the command);
* a local acknowledgement echoes the command with ``$``, the result arrives
  later with ``#``, and both end in CR LF; ``E`` is an error;
* received data (``#B``/``#U``) carries a length field, and the payload
  may itself contain CR LF, so frames are cut by length, not by line.

Ranging: ``$P<addr>`` pings a modem, which acknowledges on its own (no
host needed at that end). The reply ``#R<addr>T<ttttt>`` carries a 16 kHz
round-trip count; range = T x c x 3.125e-5 m. The modem assumes nothing
about c: the caller supplies it (see ``sound_speed_*``).

Nothing here imports the rest of the extension, so the bench tool and the
tests use it directly.
"""
from __future__ import annotations

import math
import re
import time
from typing import Callable, Optional

BAUD = 9600
# The bootloader listens for 6 s after the modem powers up. Bytes sent then
# go to the bootloader, not the application, so a freshly opened port waits
# this long before its first command.
BOOT_WINDOW_S = 6.0
RANGE_PER_COUNT_S = 3.125e-5      # metres per count per (m/s) of sound speed
DEFAULT_SOUND_SPEED = 1500.0      # what the guide assumes "if no data"
PING_TIMEOUT_S = 1.5              # ~1 km round trip; our ranges are < 100 m
NOISE_TIMEOUT_S = 2.5             # $N samples for 1 s
STATUS_TIMEOUT_S = 1.0

_TAIL = re.compile(rb"^(?:Q(?P<q>\d{2})D(?P<d>[+-]\d{3}))?(?:T(?P<t>\d{14}))?$")


# --- physics -------------------------------------------------------------

def range_m(counts: int, sound_speed: float = DEFAULT_SOUND_SPEED) -> float:
    """Range in metres from the modem's 16 kHz round-trip count."""
    return float(counts) * float(sound_speed) * RANGE_PER_COUNT_S


def sound_speed_seawater(temp_c: float, salinity_psu: float = 35.0,
                         depth_m: float = 0.0) -> float:
    """Mackenzie (1981) nine-term equation, m/s. Valid 2-30 degC, 25-40 PSU,
    0-8000 m; within ~0.1 m/s there."""
    t, s, d = float(temp_c), float(salinity_psu), float(depth_m)
    return (1448.96 + 4.591 * t - 5.304e-2 * t ** 2 + 2.374e-4 * t ** 3
            + 1.340 * (s - 35.0) + 1.630e-2 * d + 1.675e-7 * d ** 2
            - 1.025e-2 * t * (s - 35.0) - 7.139e-13 * t * d ** 3)


def sound_speed_freshwater(temp_c: float) -> float:
    """Pure water near the surface (Marczak 1997 fit), m/s."""
    t = float(temp_c)
    return (1.402385e3 + 5.038813 * t - 5.799136e-2 * t ** 2
            + 3.287156e-4 * t ** 3 - 1.398845e-6 * t ** 4 + 2.787860e-9 * t ** 5)


def sound_speed_air(temp_c: float) -> float:
    """Dry air, m/s."""
    return 331.3 * math.sqrt(1.0 + float(temp_c) / 273.15)


def sound_speed(medium: str, temp_c: float, salinity_psu: float = 35.0,
                depth_m: float = 0.0) -> float:
    if medium == "air":
        return sound_speed_air(temp_c)
    if medium == "fresh":
        return sound_speed_freshwater(temp_c)
    if medium == "sea":
        return sound_speed_seawater(temp_c, salinity_psu, depth_m)
    raise ValueError(f"unknown medium {medium!r}")


def supply_volts(raw: int) -> float:
    return int(raw) * 15.0 / 65536.0


def noise_db(adc_units: float) -> float:
    """Noise level in dB re 1 uPa from ADC units (guide, $N)."""
    v = float(adc_units) * 2.5 / 65536.0
    return 20.0 * math.log10(v) + 145.0 if v > 0 else float("-inf")


# --- framing and parsing -------------------------------------------------

def _parse_tail(tail: bytes) -> dict:
    m = _TAIL.match(tail)
    if not m:
        return {"tail": tail.decode("latin-1")}
    out = {}
    if m.group("q") is not None:
        out["lqi"] = int(m.group("q"))
        out["doppler"] = int(m.group("d"))
    if m.group("t") is not None:
        out["timestamp_us"] = int(m.group("t"))
    return out


def take_frame(buf: bytearray) -> Optional[bytes]:
    """Cut one complete reply off the front of ``buf`` (mutating it), or
    return None if it does not hold one yet. Leading noise is discarded."""
    while buf and buf[0] not in b"#$E":
        del buf[0]
    if not buf:
        return None
    if buf[:2] in (b"#B", b"#U"):
        # Length-prefixed payload: #B<aaa><yy><data>... / #U<yy><data>...
        head = 7 if buf[:2] == b"#B" else 4
        if len(buf) < head:
            return None
        try:
            n = int(buf[head - 2:head])
        except ValueError:
            del buf[0]
            return take_frame(buf)
        end = buf.find(b"\r\n", head + n)
        if end < 0:
            return None
        frame = bytes(buf[:end])
        del buf[:end + 2]
        return frame
    end = buf.find(b"\r\n")
    if end < 0:
        return None
    frame = bytes(buf[:end])
    del buf[:end + 2]
    return frame


def parse_reply(frame: bytes) -> dict:
    """One reply frame (without CR LF) as a dict with a ``kind``."""
    f = bytes(frame)
    s = f.decode("latin-1")
    if f == b"E":
        return {"kind": "error"}
    if f == b"#TO":
        return {"kind": "timeout"}
    if f.startswith(b"#B") and len(f) >= 7:
        addr, n = int(f[2:5]), int(f[5:7])
        data = f[7:7 + n]
        out = {"kind": "broadcast", "src": addr, "data": data}
        out.update(_parse_tail(f[7 + n:]))
        # $V<addr> answers as a broadcast of voltage and noise.
        m = re.match(rb"^V(\d{5})R(\d{6})P(\d{6})M(\d{6})$", data)
        if m:
            out["voltage_v"] = supply_volts(int(m.group(1)))
            out["noise_rms"], out["noise_pp"], out["noise_mean"] = (
                int(m.group(2)), int(m.group(3)), int(m.group(4)))
        return out
    if f.startswith(b"#U") and len(f) >= 4:
        n = int(f[2:4])
        out = {"kind": "unicast", "data": f[4:4 + n]}
        out.update(_parse_tail(f[4 + n:]))
        return out
    m = re.match(r"^#R(\d{3})T(\d{5})$", s)
    if m:
        return {"kind": "range", "addr": int(m.group(1)), "counts": int(m.group(2))}
    m = re.match(r"^#A(\d{3})V(\d{5})R(\d{3})\.(\d{3})\.(\d{3})B(\S+)$", s)
    if m:
        return {"kind": "status", "addr": int(m.group(1)),
                "voltage_v": round(supply_volts(int(m.group(2))), 3),
                "firmware": f"{int(m.group(3))}.{int(m.group(4))}.{int(m.group(5))}",
                "build": m.group(6)}
    m = re.match(r"^#A(\d{3})$", s)
    if m:
        return {"kind": "address", "addr": int(m.group(1))}
    m = re.match(r"^#NR(\d{6})P(\d{6})M(\d{6})$", s)
    if m:
        rms = int(m.group(1))
        return {"kind": "noise", "rms": rms, "pp": int(m.group(2)),
                "mean": int(m.group(3)), "rms_db": round(noise_db(rms), 1)}
    m = re.match(r"^#X([QFT])([ED])(\d{14})?$", s)
    if m:
        out = {"kind": "ext", "ext": m.group(1), "enabled": m.group(2) == "E"}
        if m.group(3):
            out["count"] = int(m.group(3))
        return out
    m = re.match(r"^#F(\d{3})?(?:T(\d{14}))?$", s)
    if m:
        return {"kind": "beacon", "src": int(m.group(1)) if m.group(1) else None}
    if s.startswith("#DID:"):
        return {"kind": "id", "id": s[5:]}
    m = re.match(r"^\$C(\d+|-)$", s)
    if m:
        return {"kind": "quality", "corrected": None if m.group(1) == "-" else int(m.group(1))}
    if s.startswith("$"):
        return {"kind": "ack", "echo": s}
    return {"kind": "unknown", "text": s}


# --- client --------------------------------------------------------------

class DelphisError(RuntimeError):
    pass


class DelphisClient:
    """One modem on a serial port. Not thread-safe: callers serialise.

    ``serial_factory(port, baud)`` returns an object with ``write``,
    ``read(n)`` (non-blocking-ish, honours its own timeout), ``in_waiting``
    and ``close``; pyserial's ``serial.Serial`` by default.
    """

    def __init__(self, port: str, serial_factory: Optional[Callable] = None,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep,
                 boot_wait_s: float = BOOT_WINDOW_S):
        if serial_factory is None:
            import serial  # pyserial
            serial_factory = lambda p, b: serial.Serial(p, b, timeout=0.05)  # noqa: E731
        self.port = port
        self._ser = serial_factory(port, BAUD)
        self._clock, self._sleep = clock, sleep
        self._ready_at = clock() + boot_wait_s
        self._buf = bytearray()
        self.received: list[dict] = []     # unsolicited #B/#U/#F frames

    def close(self):
        try:
            self._ser.close()
        except Exception:
            pass

    def _wait_ready(self):
        wait = self._ready_at - self._clock()
        if wait > 0:
            self._sleep(wait)

    def _pump(self):
        try:
            n = getattr(self._ser, "in_waiting", 0) or 1
            chunk = self._ser.read(n)
        except Exception as e:
            raise DelphisError(f"serial read failed: {e}") from e
        if chunk:
            self._buf.extend(chunk)

    def _frames(self):
        while True:
            fr = take_frame(self._buf)
            if fr is None:
                return
            yield parse_reply(fr)

    def command(self, cmd: bytes, want: Callable[[dict], bool],
                timeout_s: float) -> dict:
        """Send ``cmd`` in one write and return the first reply ``want``
        accepts. ``E`` raises; ``#TO`` and an expired deadline return a
        timeout reply. Unsolicited data is kept in ``received``."""
        self._wait_ready()
        # Drop stale bytes so an old reply cannot answer this command.
        self._pump()
        for r in self._frames():
            if r["kind"] in ("broadcast", "unicast", "beacon"):
                self.received.append(r)
        try:
            self._ser.write(cmd)
        except Exception as e:
            raise DelphisError(f"serial write failed: {e}") from e
        sent = self._clock()
        deadline = sent + timeout_s
        while self._clock() < deadline:
            self._pump()
            for r in self._frames():
                if r["kind"] == "error":
                    raise DelphisError(f"modem rejected {cmd!r}")
                if want(r):
                    r["elapsed_s"] = round(self._clock() - sent, 4)
                    return r
                if r["kind"] == "timeout":
                    return {"kind": "timeout", "elapsed_s": round(self._clock() - sent, 4)}
                if r["kind"] in ("broadcast", "unicast", "beacon"):
                    self.received.append(r)
        return {"kind": "timeout", "elapsed_s": round(self._clock() - sent, 4), "local": True}

    # -- commands ---------------------------------------------------------
    def status(self) -> dict:
        return self.command(b"$?", lambda r: r["kind"] == "status", STATUS_TIMEOUT_S)

    def unique_id(self) -> dict:
        return self.command(b"$D", lambda r: r["kind"] == "id", STATUS_TIMEOUT_S)

    def set_address(self, addr: int) -> dict:
        addr = int(addr)
        if not 0 <= addr <= 255:
            raise ValueError("address must be 0-255")
        return self.command(b"$A%03d" % addr,
                            lambda r: r["kind"] == "address" and r["addr"] == addr,
                            STATUS_TIMEOUT_S)

    def noise(self) -> dict:
        return self.command(b"$N", lambda r: r["kind"] == "noise", NOISE_TIMEOUT_S)

    def set_lqi(self, on: bool) -> dict:
        return self.command(b"$XQE" if on else b"$XQD",
                            lambda r: r["kind"] == "ext" and r["ext"] == "Q",
                            STATUS_TIMEOUT_S)

    def ping(self, addr: int, timeout_s: float = PING_TIMEOUT_S) -> dict:
        """Range to modem ``addr``: a ``range`` reply with ``counts``, or a
        ``timeout`` reply."""
        addr = int(addr)
        return self.command(b"$P%03d" % addr,
                            lambda r: r["kind"] == "range" and r["addr"] == addr,
                            timeout_s)

    def message_ack(self, addr: int, data: bytes,
                    timeout_s: float = PING_TIMEOUT_S + 2.0) -> dict:
        """Unicast with acknowledgement; the ack carries a range like a ping."""
        addr, data = int(addr), bytes(data)
        if not 2 <= len(data) <= 64:
            raise ValueError("payload must be 2-64 bytes")
        return self.command(b"$M%03d%02d" % (addr, len(data)) + data,
                            lambda r: r["kind"] == "range" and r["addr"] == addr,
                            timeout_s)
