#!/usr/bin/env python3
"""The TowFish Link's map feed: the towfish's estimated position on Cockpit's
maps, over the WebSocket Cockpit connects to (cockpit:setMapOverlay).

Run with: python3 test_link_map.py
"""
from __future__ import annotations

import base64
import json
import math
import os
import re
import socket
import struct
import sys
import tempfile
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
os.environ.setdefault("LINK_DATA_DIR", tempfile.mkdtemp())
sys.path.insert(0, str(ROOT / "link"))
import app as link  # noqa: E402

FAILURES: list[str] = []


def check(label, condition, detail=""):
    print(f"  {'ok  ' if condition else 'FAIL'} {label}" + (f" {detail}" if detail and not condition else ""))
    if not condition:
        FAILURES.append(label)


# Cockpit's rules for an external map overlay (src/libs/map/external-overlay-api.ts).
ID_RE = re.compile(r"^[a-z0-9]+(-[a-z0-9]+)*$")


def valid_position(p):
    return (isinstance(p, list) and len(p) in (2, 3) and -180 <= p[0] <= 180 and -90 <= p[1] <= 90)


def cockpit_problems(msg):
    probs = []
    if msg.get("type") != "cockpit:setMapOverlay":
        return [f"type {msg.get('type')}"]
    ov = msg["overlay"]
    if not ID_RE.match(ov["id"]):
        probs.append("id")
    if not ov.get("name"):
        probs.append("name")
    gj = ov["geojson"]
    if gj.get("type") != "FeatureCollection":
        probs.append("collection")
    for f in gj["features"]:
        g = f["geometry"]
        if g["type"] == "Point":
            if not valid_position(g["coordinates"]):
                probs.append("point")
            r = (f.get("properties") or {}).get("radius")
            if r is not None and not (isinstance(r, (int, float)) and r > 0):
                probs.append("radius")
        elif g["type"] == "LineString":
            if len(g["coordinates"]) < 2 or not all(map(valid_position, g["coordinates"])):
                probs.append("line")
        elif g["type"] == "Polygon":
            for ring in g["coordinates"]:
                if len(ring) < 4 or ring[0] != ring[-1] or not all(map(valid_position, ring)):
                    probs.append("ring")
        else:
            probs.append(g["type"])
    return probs


class FakeFish:
    """The fish extension's /status, moving at 1 m/s from a start point."""

    def __init__(self, clock):
        self.clock, self.lat, self.lon = clock, 19.7280, -155.9890
        self.reachable, self.active = True, True

    def move(self, north_m, east_m):
        self.lat += north_m / link._M_PER_DEG_LAT
        self.lon += east_m / (link._M_PER_DEG_LAT * math.cos(math.radians(self.lat)))

    def status(self):
        if not self.reachable:
            raise OSError("fish unreachable")
        return {"towed_position": {"active": self.active, "lat": round(self.lat, 7), "lon": round(self.lon, 7),
                                   "age_s": 0.2, "uncertainty_m": 2.2, "layback_m": 20.1}}


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def arrow_heading(msg):
    poly = next(f for f in msg["overlay"]["geojson"]["features"] if f["geometry"]["type"] == "Polygon")
    nose = poly["geometry"]["coordinates"][0][0]
    dot = next(f for f in msg["overlay"]["geojson"]["features"]
               if f["geometry"]["type"] == "Point" and "radius" not in f["properties"])
    lon, lat = dot["geometry"]["coordinates"]
    return link._distance_bearing(lat, lon, nose[1], nose[0])[1]


print("overlay")
clock = Clock()
fish = FakeFish(clock)
feed = link.MapFeed(fish.status, clock=clock)
feed.poll()
msg, _ = feed.message()
check("an estimate gives an overlay", msg is not None and not cockpit_problems(msg), str(msg and cockpit_problems(msg)))
check("one overlay, named and live", msg["overlay"]["id"] == "subreels-towfish"
      and msg["overlay"]["name"] == "Towfish (estimated)" and msg["overlay"]["live"] is True)
for _ in range(10):                                   # north at 1 m/s
    clock.t += 1.0
    fish.move(1.0, 0.0)
    feed.poll()
msg, _ = feed.message()
check("passes Cockpit's overlay rules", not cockpit_problems(msg), str(cockpit_problems(msg)))
kinds = [f["geometry"]["type"] for f in msg["overlay"]["geojson"]["features"]]
check("circle, trail, arrow, dot", kinds == ["Point", "LineString", "Polygon", "Point"], str(kinds))
circle = msg["overlay"]["geojson"]["features"][0]
check("circle sized by the estimate's uncertainty", circle["properties"]["radius"] == 2.2)
dot = msg["overlay"]["geojson"]["features"][-1]
check("fixed-size dot", dot["properties"].get("marker-size") == "small" and "radius" not in dot["properties"])
check("arrow points north along the track", abs((arrow_heading(msg) + 180) % 360 - 180) < 1.0,
      f"{arrow_heading(msg):.1f}")
ring = msg["overlay"]["geojson"]["features"][2]["geometry"]["coordinates"][0]
xs = [link._distance_bearing(fish.lat, fish.lon, p[1], p[0])[0] for p in ring]
check("arrow about 1 m long, the towfish's own length", 0.45 < max(xs) < 0.55, f"{max(xs):.2f}")
for _ in range(10):                                   # then east
    clock.t += 1.0
    fish.move(0.0, 1.0)
    feed.poll()
msg, _ = feed.message()
check("arrow turns east with the track", abs(arrow_heading(msg) - 90.0) < 20.0, f"{arrow_heading(msg):.1f}")
for _ in range(200):
    clock.t += 1.0
    fish.move(1.0, 0.0)
    feed.poll()
msg, _ = feed.message()
trail = msg["overlay"]["geojson"]["features"][1]["geometry"]["coordinates"]
check("trail keeps the last two minutes", 115 <= len(trail) <= 122, str(len(trail)))
check("nothing but the fish: one overlay, at most four features",
      len(msg["overlay"]["geojson"]["features"]) <= 4)

print("\nstale and missing")
fish.reachable = False
for _ in range(7):
    clock.t += 1.0
    feed.poll()
msg, _ = feed.message()
check("unreachable fish: grey, named 'no estimate'", msg["overlay"]["name"] == "Towfish (no estimate)"
      and msg["overlay"]["geojson"]["features"][-1]["properties"]["marker-color"] == link.COLOR_STALE)
check("status says stale and unreachable", feed.snapshot()["state"] == "stale"
      and feed.snapshot()["fish_reachable"] is False)
fish.reachable = True
clock.t += 1.0
feed.poll()
check("back to live when the estimate returns", feed.message()[0]["overlay"]["name"] == "Towfish (estimated)")
still = FakeFish(clock)
compass = link.MapFeed(still.status, heading=lambda: 135.0, clock=clock)
compass.poll()
check("standing still, the arrow shows the fish's own heading", abs(arrow_heading(compass.message()[0]) - 135.0) < 1.0,
      f"{arrow_heading(compass.message()[0]):.1f}")


def no_compass():
    raise OSError("mavlink2rest unreachable")


fallback = link.MapFeed(fish.status, heading=no_compass, clock=clock)
for _ in range(6):
    clock.t += 1.0
    fish.move(0.0, -1.0)                                 # west
    fallback.poll()
check("without a compass heading, the arrow follows the track", abs(arrow_heading(fallback.message()[0]) - 270.0) < 20.0,
      f"{arrow_heading(fallback.message()[0]):.1f}")
empty = link.MapFeed(lambda: {"towed_position": {"active": False, "reason": "tether length not set"}}, clock=clock)
empty.poll()
check("never an estimate: no overlay at all", empty.message()[0] is None and empty.snapshot()["state"] == "none")

print("\nCockpit extras and the WebSocket")
extras = link.cockpit_extras("192.168.2.2:5423")
check("extras offer the 'Towfish position' socket",
      extras.get("webSockets") == [{"name": "Towfish position", "path": "/cockpit_ws"}])
check("accept key (RFC 6455 example)", link.ws_accept("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")

link.FEED = feed
srv = ThreadingHTTPServer(("127.0.0.1", 0), link.Handler)
port = srv.server_address[1]
threading.Thread(target=srv.serve_forever, daemon=True).start()


def read_frame(sock):
    head = sock.recv(2, socket.MSG_WAITALL)
    n = head[1] & 0x7F
    if n == 126:
        n = struct.unpack("!H", sock.recv(2, socket.MSG_WAITALL))[0]
    elif n == 127:
        n = struct.unpack("!Q", sock.recv(8, socket.MSG_WAITALL))[0]
    data = b""
    while len(data) < n:
        data += sock.recv(n - len(data))
    return head[0] & 0x0F, data


key = base64.b64encode(os.urandom(16)).decode()
s = socket.create_connection(("127.0.0.1", port), timeout=5)
s.sendall((f"GET /cockpit_ws HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
resp = b""
while b"\r\n\r\n" not in resp:
    resp += s.recv(1)
check("upgrades with HTTP/1.1 101", resp.startswith(b"HTTP/1.1 101"), resp[:40].decode(errors="replace"))
check("correct accept header", f"Sec-WebSocket-Accept: {link.ws_accept(key)}".encode() in resp)
op, data = read_frame(s)
first = json.loads(data)
check("the overlay arrives at once", op == 0x1 and first["overlay"]["id"] == "subreels-towfish"
      and not cockpit_problems(first))
time.sleep(0.3)
check("counted as a connected Cockpit", feed.snapshot()["cockpits"] == 1)
clock.t += 1.0
fish.move(1.0, 0.0)
feed.poll()
op, data = read_frame(s)
check("each update is sent", op == 0x1 and json.loads(data) != first)
mask = os.urandom(4)
payload = struct.pack("!H", 1000)
s.sendall(bytes([0x88, 0x80 | len(payload)]) + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))
op, _ = read_frame(s)
check("close is answered", op == 0x8)
s.close()
for _ in range(20):
    if feed.snapshot()["cockpits"] == 0:
        break
    time.sleep(0.1)
check("the connection's thread ends", feed.snapshot()["cockpits"] == 0)
srv.shutdown()

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all link map checks passed")
