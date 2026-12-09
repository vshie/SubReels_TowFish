#!/usr/bin/env python3
"""Exercise main.AutopilotPositionFeed: the fish's estimated position sent
to its own ArduSub as GPS_INPUT, so the autopilot logs it.

Everything runs synchronously with injected estimate, depth, clock, writer
and mavlink2rest reads, so no thread and no network.

Run with: python3 test_autopilot_position.py
"""
from __future__ import annotations

import sys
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

# 2026-12-08 22:00:00 UTC
UNIX = 1796767200.0


class Writer:
    def __init__(self, ok=True):
        self.sent, self.ok = [], ok

    def send_message(self, msg):
        self.sent.append(msg)
        return self.ok


class Rig:
    """A feed wired to fakes. ``est`` is the sampler's (stamp, blat, blon,
    estimate) tuple or None; ``fish`` maps a mavlink2rest URL to its
    message."""

    def __init__(self):
        self.est = None
        self.depth = 3.2
        self.writer = Writer()
        self.fish = {}
        self.feed = main.AutopilotPositionFeed(
            estimate_fn=lambda: self.est, depth_fn=lambda: self.depth,
            utc_fn=lambda: UNIX, writer_fn=lambda: self.writer,
            read_fn=lambda url: self.fish.get(url), clock=lambda: 0.0)

    def estimate(self, stamp, lat, lon, unc=1.5):
        self.est = (stamp, lat, lon - 0.0002,
                    {"lat": lat, "lon": lon, "uncertainty_m": unc})


def set_globals(feed_on=True, flagged=None):
    main.autopilot_position_feed = feed_on
    main.autopilot_restart_flagged_at = flagged
    main.autopilot_restart_param = "GPS1_TYPE" if flagged else None


persist = mock.patch.object(main, "_persist_config", lambda: None)
persist.start()

# ---------------------------------------------------------------------------
print("\nGPS time")
# ---------------------------------------------------------------------------
week, ms = main.gps_week_ms(UNIX)
gps_s = UNIX - 315964800 + 18
check("week and ms reconstruct the GPS time",
      abs(week * 604800 + ms / 1000.0 - gps_s) < 1e-3, f"{week} {ms}")
check("a week boundary rolls the week, not ms past 604800000",
      main.gps_week_ms(315964800 - 18 + 604800 * 2000 - 1e-5) == (2000, 0))

# ---------------------------------------------------------------------------
print("\nGPS_INPUT content")
# ---------------------------------------------------------------------------
m = main.build_gps_input(19.9812345, -155.8301234, 3.25, 1.7, 0.5, -0.25, UNIX)
check("message type", m["type"] == "GPS_INPUT")
check("lat/lon in degE7", m["lat"] == 199812345 and m["lon"] == -1558301234,
      f"{m['lat']} {m['lon']}")
check("alt is minus depth", m["alt"] == -3.25)
check("hdop and horizontal accuracy are the 1-sigma uncertainty",
      m["hdop"] == 1.7 and m["horiz_accuracy"] == 1.7)
check("3D fix, gps 0", m["fix_type"] == 3 and m["gps_id"] == 0)
check("yaw 0 so the compass stays the only heading", m["yaw"] == 0)
check("no satellites claimed for a modelled position", m["satellites_visible"] == 0)
check("velocity north/east carried", m["vn"] == 0.5 and m["ve"] == -0.25)
bits = m["ignore_flags"]["bits"]
check("vertical velocity, VDOP and vertical accuracy ignored",
      bits & 16 and bits & 4 and bits & 128 and not bits & 1, str(bits))
check("GPS time fields", (m["time_week"], m["time_week_ms"]) == main.gps_week_ms(UNIX))
check("time_usec is UTC", m["time_usec"] == int(UNIX * 1e6))
fields = {"time_usec", "gps_id", "ignore_flags", "time_week_ms", "time_week",
          "fix_type", "lat", "lon", "alt", "hdop", "vdop", "vn", "ve", "vd",
          "speed_accuracy", "horiz_accuracy", "vert_accuracy",
          "satellites_visible", "yaw", "type"}
check("every GPS_INPUT field present (mavlink2rest rejects missing ones)",
      set(m) == fields, str(set(m) ^ fields))
m2 = main.build_gps_input(19.98, -155.83, None, None, 0, 0, UNIX)
check("no depth: altitude flagged as ignored", m2["ignore_flags"]["bits"] & 1)
check("no uncertainty: a 2 m default", m2["hdop"] == 2.0)
check("absurd uncertainty capped", main.build_gps_input(
    19.98, -155.83, 1, 9999, 0, 0, UNIX)["hdop"] == 500.0)

# ---------------------------------------------------------------------------
print("\nsending")
# ---------------------------------------------------------------------------
set_globals()
r = Rig()
r.feed.tick(0.0)
check("nothing sent without an estimate", r.writer.sent == [])
check("state waiting_for_estimate",
      r.feed.snapshot(0.0)["state"] == "waiting_for_estimate")

r.estimate(0.0, 19.98, -155.83)
r.feed.tick(0.05)
check("one message for a new estimate", len(r.writer.sent) == 1)
check("first message has zero velocity",
      r.writer.sent[0]["vn"] == 0 and r.writer.sent[0]["ve"] == 0)
check("stamped back to the estimate's time",
      abs(r.writer.sent[0]["time_usec"] - int((UNIX - 0.05) * 1e6)) <= 1)
r.feed.tick(0.1)
check("the same estimate is not resent", len(r.writer.sent) == 1)

# Steady 1 m/s north at 5 Hz: velocity converges to it.
lat = 19.98
for k in range(1, 26):
    lat += 0.2 / 111320.0
    r.estimate(k * 0.2, lat, -155.83)
    r.feed.tick(k * 0.2)
check("5 Hz estimates -> 5 Hz messages", len(r.writer.sent) == 26)
vn = r.writer.sent[-1]["vn"]
check("smoothed velocity converges to the track's", abs(vn - 1.0) < 0.02, f"{vn:.3f}")
check("no east velocity on a north track", abs(r.writer.sent[-1]["ve"]) < 0.01)
snap = r.feed.snapshot(5.0)
check("state sending", snap["state"] == "sending", snap["state"])
check("sent count reported", snap["sent_count"] == 26)
check("no prompt while sending", snap["prompt"] is None)

r.est = None
r.feed.tick(8.0)
check("estimate gone: back to waiting",
      r.feed.snapshot(8.0)["state"] == "waiting_for_estimate")

w = Rig()
w.writer.ok = False
w.estimate(0.0, 19.98, -155.83)
w.feed.tick(0.0)
check("a failed POST is counted, not reported as sent",
      w.feed.snapshot(0.0)["sent_count"] == 0
      and w.feed.snapshot(0.0)["send_failures"] == 1)

set_globals(feed_on=False)
off = Rig()
off.estimate(0.0, 19.98, -155.83)
off.feed.tick(0.0)
check("switched off: nothing sent", off.writer.sent == [])
check("switched off: state off", off.feed.snapshot(0.0)["state"] == "off")

# ---------------------------------------------------------------------------
print("\nconfirmation from the fish")
# ---------------------------------------------------------------------------
set_globals()
r = Rig()
r.estimate(0.0, 19.98, -155.83)
r.feed.tick(0.0)
r.fish[main._FISH_GPS_RAW_URL] = {
    "fix_type": {"type": "GPS_FIX_TYPE_3D_FIX"}, "time_usec": 1,
    "lat": int(19.98 * 1e7), "lon": int(-155.83 * 1e7)}
r.feed.tick(1.0)
snap = r.feed.snapshot(1.0)
check("matching GPS_RAW_INT -> confirmed", snap["state"] == "confirmed", str(snap))
check("offset reported", snap["fish_offset_m"] is not None and snap["fish_offset_m"] < 1)
check("stale report lapses back to sending",
      r.feed.snapshot(1.0 + main.AUTOPILOT_FEED_FIX_STALE_S + 1)["state"]
      in ("sending", "waiting_for_estimate"))

r = Rig()
r.estimate(0.0, 19.98, -155.83)
r.feed.tick(0.0)
r.fish[main._FISH_GPS_RAW_URL] = {"fix_type": {"type": "GPS_FIX_TYPE_3D_FIX"},
                                  "time_usec": 1, "lat": int(19.99 * 1e7),
                                  "lon": int(-155.83 * 1e7)}
r.feed.tick(1.0)
check("a fix 1 km away is not confirmation",
      r.feed.snapshot(1.0)["state"] != "confirmed")

# GPS1_TYPE already 14 but the autopilot never answers: it needs a restart.
r = Rig()
r.fish[main._FISH_GPS_RAW_URL] = {"fix_type": {"type": "GPS_FIX_TYPE_NO_GPS"},
                                  "time_usec": 0, "lat": 0, "lon": 0}
with mock.patch.object(main, "_gps1_type_reading", return_value=14.0):
    for k in range(0, 100):
        r.estimate(k * 0.2, 19.98, -155.83)
        r.feed.tick(k * 0.2)
    snap = r.feed.snapshot(19.8)
check("sending 15 s with GPS1_TYPE 14 and no fix back -> not_received",
      snap["state"] == "not_received", snap["state"])
check("...and the restart prompt shows", snap["prompt"] == main.AUTOPILOT_RESTART_MESSAGE)
with mock.patch.object(main, "_gps1_type_reading", return_value=1.0):
    check("with GPS1_TYPE still 1 that is just sending (enforcement's job)",
          r.feed.snapshot(19.8)["state"] == "sending")

# ---------------------------------------------------------------------------
print("\nrestart flag")
# ---------------------------------------------------------------------------
set_globals()
with mock.patch.object(main.time, "time", return_value=1000.0):
    main._flag_autopilot_restart("GPS1_TYPE")
check("flag records when and what", main.autopilot_restart_flagged_at == 1000.0
      and main.autopilot_restart_param == "GPS1_TYPE")
r = Rig()
snap = r.feed.snapshot(0.0)
check("flagged -> needs_restart with the prompt",
      snap["state"] == "needs_restart" and snap["prompt"] == main.AUTOPILOT_RESTART_MESSAGE)

# The fish has been up for an hour: booted before the flag.
with mock.patch.object(main.time, "time", return_value=1100.0):
    r.fish[main._FISH_SYSTEM_TIME_URL] = {"time_boot_ms": 3_600_000}
    r.feed.tick(0.0)
    r.fish[main._FISH_SYSTEM_TIME_URL] = {"time_boot_ms": 3_601_000}
    r.feed.tick(1.0)
check("a boot before the flag does not clear it",
      main.autopilot_restart_flagged_at == 1000.0)

# A cached SYSTEM_TIME that never moves must not clear it however old.
r = Rig()
with mock.patch.object(main.time, "time", return_value=5000.0):
    r.fish[main._FISH_SYSTEM_TIME_URL] = {"time_boot_ms": 10_000}
    r.feed.tick(0.0)
    r.feed.tick(1.0)
    r.feed.tick(2.0)
check("a frozen SYSTEM_TIME does not clear it", main.autopilot_restart_flagged_at == 1000.0)

# Restarted 40 s ago, after the flag at 1000.
r = Rig()
with mock.patch.object(main.time, "time", return_value=1100.0):
    r.fish[main._FISH_SYSTEM_TIME_URL] = {"time_boot_ms": 40_000}
    r.feed.tick(0.0)
    r.fish[main._FISH_SYSTEM_TIME_URL] = {"time_boot_ms": 41_000}
    r.feed.tick(1.0)
check("a boot after the flag clears it", main.autopilot_restart_flagged_at is None)
check("...and the prompt goes", r.feed.snapshot(1.0)["prompt"] is None)

with mock.patch.object(main.time, "time", return_value=2000.0):
    main._flag_autopilot_restart("GPS1_TYPE")
r = Rig()
r.estimate(0.0, 19.98, -155.83)
r.feed.tick(0.0)
r.fish[main._FISH_GPS_RAW_URL] = {"fix_type": 3, "time_usec": 5,
                                  "lat": int(19.98 * 1e7), "lon": int(-155.83 * 1e7)}
r.feed.tick(1.0)
check("the autopilot reporting the fed position also clears it",
      main.autopilot_restart_flagged_at is None)

# ---------------------------------------------------------------------------
print("\nconfig")
# ---------------------------------------------------------------------------
import json, os, tempfile  # noqa: E401,E402
with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "cfg.json")
    with mock.patch.object(main, "CONFIG_FILE", path):
        cfg = main.load_config()
        check("no saved config: feed on, no restart pending",
              cfg["autopilot_position_feed"] is True
              and cfg["autopilot_restart_flagged_at"] is None)
        with open(path, "w") as f:
            json.dump({"autopilot_position_feed": False,
                       "autopilot_restart_flagged_at": 1234.5,
                       "autopilot_restart_param": "GPS1_TYPE"}, f)
        cfg = main.load_config()
        check("saved switch and pending restart survive a reload",
              cfg["autopilot_position_feed"] is False
              and cfg["autopilot_restart_flagged_at"] == 1234.5
              and cfg["autopilot_restart_param"] == "GPS1_TYPE")
        with open(path, "w") as f:
            json.dump({"autopilot_restart_flagged_at": "junk"}, f)
        check("a junk flag loads as none",
              main.load_config()["autopilot_restart_flagged_at"] is None)

persist.stop()
set_globals()
print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all autopilot position checks passed")
