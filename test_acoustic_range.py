#!/usr/bin/env python3
"""Exercise main.AcousticRanger: boat-to-fish acoustic range logged
against the tether model's predicted range, plus the bench burst and fit.

The modem, the clock, temperature, depth, the model estimate and the
MAVLink writer are all injected, so no serial port and no network.

Run with: python3 test_acoustic_range.py
"""
from __future__ import annotations

import math
import sys
import time
import types
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "app"))

FAILURES: list[str] = []


def check(label, condition, detail=""):
    print(f"  {'ok  ' if condition else 'FAIL'} {label}"
          + (f" {detail}" if detail and not condition else ""))
    if not condition:
        FAILURES.append(label)


def stub(name, **attrs):
    mod = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(mod, key, value)
    sys.modules[name] = mod
    return mod


stub("flask", Flask=mock.MagicMock(), jsonify=mock.MagicMock(),
     request=mock.MagicMock(), send_file=mock.MagicMock())
stub("requests", get=mock.MagicMock(), post=mock.MagicMock(),
     exceptions=mock.MagicMock(),
     Session=mock.MagicMock(), adapters=mock.MagicMock())
gi = stub("gi", require_version=lambda *a, **k: None)
stub("gi.repository", Gst=mock.MagicMock())
gi.repository = sys.modules["gi.repository"]
stub("websockets", serve=mock.MagicMock())
stub("websockets.exceptions", ConnectionClosed=Exception)
sys.modules["websockets"].exceptions = sys.modules["websockets.exceptions"]
stub("usb_storage", get_base_dir=lambda: None, start_probe=lambda: None)

import main  # noqa: E402
import delphis  # noqa: E402


class FakeModem:
    def __init__(self, counts=None):
        self.counts = counts          # None -> timeout
        self.pings = 0
        self.closed = False

    def ping(self, addr):
        self.pings += 1
        if self.counts is None:
            return {"kind": "timeout", "elapsed_s": 1.5}
        return {"kind": "range", "addr": addr, "counts": self.counts, "elapsed_s": 0.24}

    def status(self):
        return {"kind": "status", "addr": 2, "voltage_v": 5.0, "firmware": "1.5.0"}

    def close(self):
        self.closed = True


class Writer:
    def __init__(self):
        self.nvals = []

    def named_value_float(self, name, value):
        self.nvals.append((name, value))
        return True


BOAT = (19.98, -155.83)


def fish_at(dist_m, bearing_deg=180.0):
    """lat/lon dist_m from the boat."""
    b = math.radians(bearing_deg)
    m_per_deg = 6371000.0 * math.pi / 180.0       # the haversine's sphere
    return (BOAT[0] + dist_m * math.cos(b) / m_per_deg,
            BOAT[1] + dist_m * math.sin(b) / (m_per_deg * math.cos(math.radians(BOAT[0]))))


def rig(modem, armed=True, temp=25.0, depth=3.2, model_dist=19.6):
    w, logged = Writer(), []
    la, lo = fish_at(model_dist)
    est = (0.0, BOAT[0], BOAT[1], {"lat": la, "lon": lo, "uncertainty_m": 1.5,
                                   "turning": False, "slack": False})
    r = main.AcousticRanger(
        client_factory=lambda port: modem, armed_fn=lambda: armed,
        temp_fn=lambda: temp, depth_fn=lambda: depth, estimate_fn=lambda: est,
        writer_fn=lambda: w, log_fn=lambda rec, name=None: logged.append((rec, name)),
        clock=lambda: 100.0)
    return r, w, logged


def configure(port="/dev/serial/by-id/usb-FTDI", peer=1, salinity=35.0, boat_depth=0.2):
    main.delphis_port, main.delphis_peer = port, peer
    main.water_salinity_psu, main.boat_modem_depth_m = salinity, boat_depth


print("\nfield ranging")
configure(port="")
r, w, logged = rig(FakeModem(400))
r.tick(100.0)
check("no port: off, nothing pinged", r.state == "off" and not logged)

configure()
m = FakeModem(400)
r, w, logged = rig(m, armed=False)
r.tick(100.0)
check("disarmed: idle, no ping", r.state == "idle" and m.pings == 0)

c = delphis.sound_speed_seawater(25.0, 35.0, 1.6)
true_slant = 20.0
counts = round(true_slant / (c * delphis.RANGE_PER_COUNT_S))
m = FakeModem(counts)
r, w, logged = rig(m)
r.tick(100.0)
rec = logged[0][0]
check("armed: one ping per tick, logged", m.pings == 1 and len(logged) == 1)
check("c from water temperature, salinity and half the depth",
      rec["c_source"] == "temperature" and abs(rec["sound_speed_mps"] - c) < 0.01)
check("slant range from counts", abs(rec["slant_m"] - counts * c * 3.125e-5) < 1e-3)
dz = 3.2 - 0.2
check("horizontal removes the depth difference",
      abs(rec["horizontal_m"] - math.sqrt(rec["slant_m"] ** 2 - dz ** 2)) < 1e-3)
pred = math.sqrt(19.6 ** 2 + dz ** 2)
check("model slant from the estimate and depth", abs(rec["model_slant_m"] - pred) < 0.002,
      f"{rec['model_slant_m']} vs {pred:.3f}")
check("residual = measured - model", abs(rec["residual_m"] - (rec["slant_m"] - rec["model_slant_m"])) < 1e-3)
check("range and residual written to the fish log",
      [n for n, _ in w.nvals] == ["ACRNG", "ACRES"])
snap = r.snapshot(100.0)
check("snapshot: ranging, last record, 60 s residual mean",
      snap["state"] == "ranging" and snap["last"]["slant_m"] == rec["slant_m"]
      and snap["residual_n_60s"] == 1)
check("stale last record hidden", r.snapshot(110.0)["last"] is None)

r, w, logged = rig(FakeModem(counts), temp=0.0)
r.tick(100.0)
check("no water temperature: falls back to 1500 and says so",
      logged[0][0]["c_source"] == "default" and logged[0][0]["sound_speed_mps"] == 1500.0)

r, w, logged = rig(FakeModem(None))
r.tick(100.0)
r.tick(100.0)
check("timeouts logged and counted, nothing sent to the fish log",
      logged[0][0]["result"] == "timeout" and r.timeout_streak == 2 and not w.nvals)

r, w, logged = rig(FakeModem(counts))
r._estimate_fn = lambda: None
r.tick(100.0)
check("no model estimate: range still logged, no residual",
      logged[0][0]["slant_m"] and logged[0][0].get("residual_m") is None
      and [n for n, _ in w.nvals] == ["ACRNG"])

configure(port="/dev/serial/by-id/usb-FTDI")
bad = main.AcousticRanger(client_factory=lambda p: (_ for _ in ()).throw(OSError("busy")),
                          armed_fn=lambda: True, log_fn=lambda *a, **k: None,
                          clock=lambda: 100.0)
bad.tick(100.0)
check("port that will not open: error state, retried later",
      bad.state == "error" and "busy" in bad.error and bad._next_open > 100.0)

class DeadModem(FakeModem):
    def ping(self, addr):
        raise delphis.DelphisError("serial read failed: [Errno 5] Input/output error")

    def status(self):
        raise delphis.DelphisError("serial read failed: [Errno 5] Input/output error")


configure(port="/dev/serial/by-id/usb-FTDI")
opened = []
fresh = FakeModem(counts)
dead = DeadModem(counts)
re = main.AcousticRanger(client_factory=lambda p: (opened.append(p), dead if len(opened) == 1 else fresh)[1],
                         armed_fn=lambda: True, temp_fn=lambda: 25.0, depth_fn=lambda: 3.0,
                         estimate_fn=lambda: None, writer_fn=Writer,
                         log_fn=lambda *a, **k: None, clock=lambda: 100.0)
try:
    re.bench_command("status")
    check("unplugged adapter: bench command reports the error", False)
except delphis.DelphisError:
    check("unplugged adapter: bench command reports the error", True)
check("...and drops the dead handle", re._client is None and dead.closed and re.state == "error")
re.tick(100.0)
check("next use reopens the port and ranges", len(opened) == 2 and fresh.pings == 1 and re.state == "ranging")

print("\nbench")
air_c = delphis.sound_speed_air(21.0)
m = FakeModem(round(3.0 / (air_c * 3.125e-5)))
r, w, logged = rig(m, armed=False)
r.start_burst(20, distance_m=3.0, medium="air", temp_c=21.0)
for _ in range(200):
    if not r.bench["running"]:
        break
    time.sleep(0.01)
res = r.bench["result"]
check("burst of 20 in air", res["ok"] == 20 and res["timeouts"] == 0, str(res))
check("air sound speed used", abs(res["sound_speed_mps"] - air_c) < 0.01)
check("bias against the tape within one count", abs(res["bias_m"]) < 0.011, str(res))
check("bench pings never reach the fish log", not w.nvals)
check("burst rows go to their own CSV", logged and logged[0][1].startswith("delphis_bench_"))
try:
    r.start_burst(5, 1.0, "air", None)
    check("air burst without a temperature refused", False)
except ValueError:
    check("air burst without a temperature refused", True)

hist = [main.summarize_burst([1.02, 1.03], 2, 1.0, "air", 21, None),
        main.summarize_burst([3.05, 3.04], 2, 3.0, "air", 21, None),
        main.summarize_burst([5.07, 5.06], 2, 5.0, "air", 21, None)]
fit = main.fit_bench(hist)
check("fit: slope and offset over tape distances",
      fit and abs(fit["slope"] - 1.01) < 1e-3 and abs(fit["offset_m"] - 0.015) < 1e-3, str(fit))
check("fit needs two distances", main.fit_bench(hist[:1]) is None)

st = r.bench_command("status")
check("status command stores the modem's reply", r.modem["firmware"] == "1.5.0" and st["addr"] == 2)

print("\nconfig")
clean = main._sanitize_delphis_config({"delphis_port": "COM3", "delphis_peer": 999,
                                       "delphis_rate_hz": 50, "water_salinity_psu": "x",
                                       "boat_modem_depth_m": -1})
check("non-/dev port dropped", clean["delphis_port"] == "")
check("peer clamped to 255", clean["delphis_peer"] == 255)
check("rate clamped to 4 Hz", clean["delphis_rate_hz"] == 4.0)
check("junk salinity -> default 35", clean["water_salinity_psu"] == 35.0)
check("negative boat depth clamped to 0", clean["boat_modem_depth_m"] == 0.0)

configure(port="")
print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all acoustic range checks passed")
