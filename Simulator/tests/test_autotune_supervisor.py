#!/usr/bin/env python3
"""Autotune supervisor: the card scheduler, and the field loop against a
fake BlueOS + extension over HTTP.

Run with: python3 Simulator/tests/test_autotune_supervisor.py
"""
from __future__ import annotations

import json
import math
import sys
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

from _check import check, finish

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
import autotune_missions as am  # noqa: E402
import autotune_supervisor as sup  # noqa: E402

check("schedule labels match the mission generator's", [s[0] for s in sup.SCHEDULE] == list(am.LINE_CARDS))

# Six 150 m lines 10 m apart heading north/south from a reference point.
fr = am.Frame(19.72, -156.06)
lines = []
for i in range(6):
    e = -10.0 * i
    a, b = fr.latlon(0.0, e), fr.latlon(150.0, e)
    lines.append((a, b) if i % 2 == 0 else (b, a))
sched = sup.CardScheduler(lines, speed=1.0)

print("scheduler")
acts = []
for i, (a, b) in enumerate(lines):
    pa, pb = fr.ne(*a), fr.ne(*b)
    for s in range(0, 151, 2):                         # the fish moving along line i
        f = s / 150.0
        p = (pa[0] + (pb[0] - pa[0]) * f, pa[1] + (pb[1] - pa[1]) * f)
        acts += [(i, s, x) for x in sched.update(*fr.latlon(*p))]
cards = [x for _, _, x in acts if "card" in x]
check("one card per line, in order", [c["leg"] for c in cards] == [1, 2, 3, 4, 5, 6])
check("cards follow the schedule", [c["card"] for c in cards] == [s[1] for s in sup.SCHEDULE])
check("each starts 20 m into its line", all(s == 20 for _, s, x in acts if "card" in x),
      str([s for _, s, x in acts if "card" in x]))
check("budget ends 20 m before the far end (110 s at 1 m/s)",
      all(abs(c["budget_s"] - 110.0) < 0.1 for c in cards), str([c["budget_s"] for c in cards]))
again = sched.update(*lines[0][0])
check("never repeated", again == [])
check("between lines (in a turn) nothing starts", sup.CardScheduler(lines, 1.0).update(*fr.latlon(-20.0, -5.0)) == [])

short = sup.CardScheduler(lines, speed=1.0)
pa, pb = fr.ne(*lines[0][0]), fr.ne(*lines[0][1])
late = fr.latlon(pa[0] + 120.0, pa[1])                # first seen 120 m in: 10 s left
out = short.update(*late)
check("a window under 20 s is skipped, and said so", out and "skip" in out[0], str(out))

# --- the field loop against a fake BlueOS + extension -----------------------
print("\nfield loop (fake BlueOS and extension)")
state = {"fish": fr.ne(*lines[0][0]), "posts": []}
pa = fr.ne(*lines[0][0])


class Fake(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, obj):
        b = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path.endswith("/mavlink2rest/mavlink/vehicles"):        # what one BlueOS hears
            return self._send({"250": {}, "1": {}, "7": {}, "255": {}})
        if "/messages/HEARTBEAT" in self.path:
            sysid = self.path.split("/vehicles/")[1].split("/")[0]
            kind = {"1": "MAV_TYPE_SUBMARINE", "7": "MAV_TYPE_SURFACE_BOAT"}.get(sysid, "MAV_TYPE_GCS")
            ap = "MAV_AUTOPILOT_ARDUPILOTMEGA" if sysid in ("1", "7") else "MAV_AUTOPILOT_INVALID"
            return self._send({"message": {"autopilot": {"type": ap}, "mavtype": {"type": kind}}})
        n, e = state["fish"]
        lat, lon = fr.latlon(n, e)
        if self.path.endswith("/ATTITUDE"):
            return self._send({"message": {"roll": math.radians(3), "pitch": math.radians(-5), "yaw": 0}})
        if self.path.endswith("/VFR_HUD"):
            return self._send({"message": {"alt": -4.0, "groundspeed": 1.0}})
        if self.path.endswith("/SERVO_OUTPUT_RAW"):
            return self._send({"message": {"servo5_raw": 1520, "servo6_raw": 1480}})
        if self.path.endswith("/GLOBAL_POSITION_INT"):
            return self._send({"message": {"lat": int(lat * 1e7), "lon": int(lon * 1e7)}})
        if self.path.startswith("/status"):
            return self._send({"towed_position": {"lat": lat, "lon": lon},
                               "calibration": {"state": "base", "card": None, "phase": None},
                               "autoright": {"state": "idle"}, "vehicle": {"mode_label": "ALT_HOLD"}})
        self._send({})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])) or b"{}")
        state["posts"].append((self.path, body))
        self._send({"success": True})


srv = HTTPServer(("127.0.0.1", 0), Fake)
port = srv.server_address[1]
threading.Thread(target=srv.serve_forever, daemon=True).start()


def mover():
    import time
    for s in range(0, 60):
        state["fish"] = (pa[0] + s, pa[1])
        time.sleep(0.03)


threading.Thread(target=mover, daemon=True).start()
host = f"127.0.0.1:{port}"
check("boat's system id found by type (7, not 1 or a GCS)",
      sup.detect_sysid(host, ("MAV_TYPE_SURFACE_BOAT", "MAV_TYPE_GROUND_ROVER")) == 7)
check("fish's system id found by type", sup.detect_sysid(host, ("MAV_TYPE_SUBMARINE",)) == 1)
link = sup.FieldLink("127.0.0.1", "127.0.0.1", ext_port=port, fish_sys=1, boat_sys=1)
link._m2r = (lambda host, sysid, msg, _orig=link._m2r:
             sup._get_json(f"http://127.0.0.1:{port}/mavlink2rest/mavlink/vehicles/1/components/1/messages/{msg}")
             .get("message"))
with tempfile.TemporaryDirectory() as td:
    sup.supervise(link, lines, 1.0, td, period=0.02, max_s=2.5)
    logs = sorted(Path(td).iterdir())
    check("telemetry CSV and event log written", any(p.name.startswith("telemetry_") for p in logs)
          and any(p.name.startswith("events_") for p in logs))
srv.shutdown()
paths = [p for p, _ in state["posts"]]
check("session started first", paths and paths[0] == "/vehicle/calibration" and state["posts"][0][1].get("session") is True)
card_posts = [b for p, b in state["posts"] if b.get("card")]
check("line 1's card posted once with its budget", len(card_posts) == 1 and card_posts[0]["card"] == "trim"
      and card_posts[0]["leg"] == 1, str(card_posts))
check("session ended on exit", paths[-1] == "/vehicle/calibration/stop")

finish("autotune supervisor")
