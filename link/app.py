#!/usr/bin/env python3
"""SubReels TowFish Link: puts the towfish in the tow boat's Cockpit.

Cockpit only lists what the BlueOS of the vehicle it is connected to
offers, and that is the boat, while the TowFish extension runs on the fish.
This service runs on the boat's BlueOS and advertises two things:

* the fish's widget: its cockpit_extras.json names an iframe URL on the
  fish (``http://<fish>/widget``), so the widget loads straight from the
  fish over the shared network;
* the fish's estimated position on Cockpit's maps (Cockpit 1.20+): a
  WebSocket Cockpit connects to, carrying one map overlay -- a fish-shaped
  arrow along the fish's heading, a dot, the estimate's uncertainty and a
  two-minute trail -- built from the fish extension's ``towed_position``
  and the fish autopilot's own heading. Only the fish: Cockpit already
  shows the boat.

Standard library only, so the image stays small.
"""
from __future__ import annotations

import base64
import collections
import hashlib
import json
import math
import os
import re
import select
import struct
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PORT = int(os.environ.get("LINK_PORT", "5424"))
DATA_DIR = Path(os.environ.get("LINK_DATA_DIR", "/app/data"))
CONFIG_PATH = DATA_DIR / "link_config.json"
HERE = Path(__file__).resolve().parent

# Where the TowFish extension listens: the fish's IP and the extension's own
# port. The widget fetches root paths (/status, /config), so it has to load
# from that port, not through BlueOS's /extensionv2/ proxy.
DEFAULT_FISH_ADDRESS = "192.168.2.2:5423"
_ADDRESS_RE = re.compile(r"^[A-Za-z0-9.\-]+(:\d{1,5})?$")

# Inlined so the widget menu shows an icon even while the fish is powered off.
ICON_URL = "data:image/png;base64," + base64.b64encode(
    (HERE / "icon.png").read_bytes()).decode()

_lock = threading.Lock()


def _sanitize_address(raw) -> str | None:
    """Accept ``host`` or ``host:port``, dropping any scheme or trailing path."""
    if not isinstance(raw, str):
        return None
    addr = raw.strip()
    addr = re.sub(r"^[a-z]+://", "", addr, flags=re.I).split("/")[0]
    if not _ADDRESS_RE.match(addr):
        return None
    if ":" not in addr:
        addr += ":5423"
    return addr


def load_address() -> str:
    try:
        saved = json.loads(CONFIG_PATH.read_text()).get("fish_address")
    except (OSError, ValueError, AttributeError):
        saved = None
    return _sanitize_address(saved) or DEFAULT_FISH_ADDRESS


def save_address(addr: str) -> None:
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    tmp = CONFIG_PATH.with_suffix(".tmp")
    tmp.write_text(json.dumps({"fish_address": addr}))
    tmp.replace(CONFIG_PATH)


def fish_status(addr: str) -> dict:
    """Ask the fish's extension who it is, so the page can say if it is reachable."""
    try:
        with urllib.request.urlopen(f"http://{addr}/register_service", timeout=2) as r:
            info = json.loads(r.read().decode())
        return {"reachable": True, "name": info.get("name"), "version": info.get("version")}
    except Exception as exc:  # noqa: BLE001 - any failure just means "not reachable"
        return {"reachable": False, "error": str(exc)}


# -- The towfish on Cockpit's maps -----------------------------------------
# Cockpit's overlay commands (bluerobotics/cockpit#3271): GeoJSON styled by
# simplestyle properties. A point is a fixed-size dot (marker-size), or a
# true-scale circle when it carries a `radius` in metres; there are no icons
# or rotation, so the direction arrow is a polygon drawn to scale.
OVERLAY_ID = "subreels-towfish"
OVERLAY_NAME = "Towfish (estimated)"
OVERLAY_NAME_STALE = "Towfish (no estimate)"
WS_PATH = "/cockpit_ws"
POLL_S = 1.0
STALE_S = 5.0              # an estimate older than this is drawn grey
TRAIL_S = 120.0
# The arrow points where the fish's own compass says it is heading (its
# autopilot's ATTITUDE yaw); without that, along its track: the bearing of
# its last HEADING_MIN_M of movement within HEADING_WINDOW_S.
HEADING_MIN_M = 3.0
HEADING_WINDOW_S = 15.0
COLOR = "#ff7a1a"
COLOR_EDGE = "#a33f00"
COLOR_STALE = "#9e9e9e"
# Top-down fish/arrowhead, (forward, right) metres about the estimate: 1 m
# long, the towfish's own length, about half Cockpit's BlueBoat icon at survey
# zoom (owner, 4 Dec; 4 m drew it bigger than the boat). It scales with zoom.
ARROW_SCALE = 0.25
ARROW_SHAPE = [(f * ARROW_SCALE, r * ARROW_SCALE) for f, r in
               [(2.0, 0.0), (0.3, 0.9), (-1.4, 0.35), (-2.0, 0.8), (-1.6, 0.0),
                (-2.0, -0.8), (-1.4, -0.35), (0.3, -0.9)]]
_M_PER_DEG_LAT = 111_320.0


def _offset(lat, lon, north_m, east_m):
    """[lon, lat] of a point north/east metres from (lat, lon)."""
    dlat = north_m / _M_PER_DEG_LAT
    dlon = east_m / (_M_PER_DEG_LAT * math.cos(math.radians(lat)))
    return [round(lon + dlon, 7), round(lat + dlat, 7)]


def _distance_bearing(lat1, lon1, lat2, lon2):
    """Flat-earth distance (m) and bearing (deg from north) from 1 to 2."""
    north = (lat2 - lat1) * _M_PER_DEG_LAT
    east = (lon2 - lon1) * _M_PER_DEG_LAT * math.cos(math.radians(lat1))
    return math.hypot(north, east), math.degrees(math.atan2(east, north)) % 360.0


def arrow_ring(lat, lon, heading_deg):
    """The arrow polygon's closed ring, nose along `heading_deg`."""
    h = math.radians(heading_deg)
    ring = [_offset(lat, lon, f * math.cos(h) - r * math.sin(h), f * math.sin(h) + r * math.cos(h))
            for f, r in ARROW_SHAPE]
    return ring + [ring[0]]


def fetch_fish_status(addr: str) -> dict:
    with urllib.request.urlopen(f"http://{addr}/status", timeout=2) as r:
        return json.loads(r.read().decode())


def _get_json(url: str):
    with urllib.request.urlopen(url, timeout=2) as r:
        return json.loads(r.read().decode())


class FishHeading:
    """The fish autopilot's heading from its BlueOS mavlink2rest.

    The autopilot is found by vehicle type, not assumed to be system 1:
    a BlueOS also hears its ground stations.
    """

    def __init__(self, address):
        self._address = address               # callable -> "host:port" of the fish extension
        self._sysid = None
        self._host = None

    def __call__(self):
        host = self._address().split(":")[0]
        base = f"http://{host}/mavlink2rest/mavlink/vehicles"
        if self._sysid is None or host != self._host:
            self._sysid, self._host = None, host
            for sysid in sorted(_get_json(base) or {}, key=lambda k: int(k) if str(k).isdigit() else 999):
                hb = (_get_json(f"{base}/{sysid}/components/1/messages/HEARTBEAT") or {}).get("message") or {}
                if ((hb.get("autopilot") or {}).get("type") == "MAV_AUTOPILOT_ARDUPILOTMEGA"
                        and (hb.get("mavtype") or {}).get("type") == "MAV_TYPE_SUBMARINE"):
                    self._sysid = sysid
                    break
            if self._sysid is None:
                return None
        att = (_get_json(f"{base}/{self._sysid}/components/1/messages/ATTITUDE") or {}).get("message") or {}
        yaw = att.get("yaw")
        return None if not isinstance(yaw, (int, float)) else math.degrees(yaw) % 360.0


class MapFeed:
    """Polls the fish's estimate and keeps the overlay message Cockpit gets.

    `fetch` returns the fish extension's /status; `heading` the fish's own
    heading in degrees, or None; `clock` is monotonic.
    """

    def __init__(self, fetch, heading=None, clock=time.monotonic):
        self._fetch, self._heading_source, self._clock = fetch, heading, clock
        self._lock = threading.Lock()
        self._trail = collections.deque()       # (t, lat, lon)
        self._fix = None                         # latest fresh estimate dict, with "t"
        self._heading = None
        self._reachable = False
        self._error = None
        self._message = None
        self.revision = 0
        self.clients = 0
        self._thread = None

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="map-feed", daemon=True)
            self._thread.start()

    def _run(self):
        while True:
            t0 = self._clock()
            self.poll()
            time.sleep(max(0.0, POLL_S - (self._clock() - t0)))

    def poll(self):
        now = self._clock()
        try:
            tp = (self._fetch() or {}).get("towed_position") or {}
            reachable, error = True, None
        except Exception as exc:  # noqa: BLE001 - unreachable is a state, not a crash
            tp, reachable, error = {}, False, str(exc)
        yaw = None
        if self._heading_source is not None:
            try:
                yaw = self._heading_source()
            except Exception:  # noqa: BLE001 - no compass heading: use the track
                yaw = None
        fresh = (tp.get("active") and isinstance(tp.get("lat"), (int, float))
                 and isinstance(tp.get("lon"), (int, float))
                 and float(tp.get("age_s") or 0.0) <= STALE_S)
        with self._lock:
            self._reachable, self._error = reachable, error
            if fresh:
                lat, lon = float(tp["lat"]), float(tp["lon"])
                self._fix = {"t": now - float(tp.get("age_s") or 0.0), "lat": lat, "lon": lon,
                             "uncertainty_m": tp.get("uncertainty_m")}
                if not self._trail or (self._trail[-1][1], self._trail[-1][2]) != (lat, lon):
                    self._trail.append((now, lat, lon))
                if yaw is not None:
                    self._heading = yaw
                else:
                    self._update_heading(now, lat, lon)
            while self._trail and now - self._trail[0][0] > TRAIL_S:
                self._trail.popleft()
            self._message = self._build(now)
            self.revision += 1

    def _update_heading(self, now, lat, lon):
        for t, plat, plon in reversed(self._trail):
            if now - t > HEADING_WINDOW_S:
                break
            dist, bearing = _distance_bearing(plat, plon, lat, lon)
            if dist >= HEADING_MIN_M:
                self._heading = bearing
                return

    def _build(self, now):
        fix = self._fix
        if fix is None:
            return None
        live = now - fix["t"] <= STALE_S
        color, edge = (COLOR, COLOR_EDGE) if live else (COLOR_STALE, COLOR_STALE)
        lat, lon = fix["lat"], fix["lon"]
        features = []
        unc = fix.get("uncertainty_m")
        if isinstance(unc, (int, float)) and unc > 0:
            features.append({"type": "Feature", "geometry": {"type": "Point", "coordinates": [round(lon, 7), round(lat, 7)]},
                             "properties": {"radius": round(float(unc), 2), "stroke": color, "stroke-width": 1,
                                            "stroke-opacity": 0.8, "fill": color, "fill-opacity": 0.12}})
        trail = [[round(p[2], 7), round(p[1], 7)] for p in self._trail]
        if len(trail) >= 2:
            features.append({"type": "Feature", "geometry": {"type": "LineString", "coordinates": trail},
                             "properties": {"stroke": color, "stroke-width": 2, "stroke-opacity": 0.6}})
        if self._heading is not None:
            features.append({"type": "Feature",
                             "geometry": {"type": "Polygon", "coordinates": [arrow_ring(lat, lon, self._heading)]},
                             "properties": {"stroke": edge, "stroke-width": 1.5, "stroke-opacity": 1,
                                            "fill": color, "fill-opacity": 0.85}})
        features.append({"type": "Feature", "geometry": {"type": "Point", "coordinates": [round(lon, 7), round(lat, 7)]},
                         "properties": {"marker-color": color, "marker-size": "small"}})
        return {"type": "cockpit:setMapOverlay",
                "overlay": {"id": OVERLAY_ID, "name": OVERLAY_NAME if live else OVERLAY_NAME_STALE,
                            "live": True, "geojson": {"type": "FeatureCollection", "features": features}}}

    def message(self):
        with self._lock:
            return self._message, self.revision

    def snapshot(self):
        with self._lock:
            fix = self._fix
            age = None if fix is None else round(self._clock() - fix["t"], 1)
            state = "none" if fix is None else ("live" if age <= STALE_S else "stale")
            return {"state": state, "estimate_age_s": age, "fish_reachable": self._reachable,
                    "error": self._error, "cockpits": self.clients, "trail_points": len(self._trail)}


FEED = MapFeed(lambda: fetch_fish_status(load_address()), heading=FishHeading(load_address))

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def ws_accept(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + _WS_GUID).encode()).digest()).decode()


def ws_frame(payload: bytes, opcode: int = 0x1) -> bytes:
    """One unmasked, final server frame."""
    n = len(payload)
    if n < 126:
        head = struct.pack("!BB", 0x80 | opcode, n)
    elif n < 1 << 16:
        head = struct.pack("!BBH", 0x80 | opcode, 126, n)
    else:
        head = struct.pack("!BBQ", 0x80 | opcode, 127, n)
    return head + payload


REGISTER_SERVICE = {
    "name": "SubReels: TowFish Link",
    "description": "Runs on the tow boat and adds the SubReels TowFish widget to Cockpit, "
                   "loading it from the towfish over the network, and shows the towfish's "
                   "estimated position on Cockpit's maps.",
    "icon": "mdi-link-variant",
    "company": "Blue Robotics",
    "version": "1.0",
    "webpage": "https://github.com/vshie/SubReels_TowFish",
    "api": "https://github.com/bluerobotics/BlueOS-docker",
    "works_in_relative_paths": True,
    "extras": {"cockpit": "/cockpit_extras.json"},
}


def cockpit_extras(addr: str) -> dict:
    return {
        "targetCockpitApiVersion": "1.0.0",
        "targetSystem": "Cockpit",
        "widgets": [{
            "name": "SubReels TowFish",
            "iframeUrl": f"http://{addr}/widget",
            "iconUrl": ICON_URL,
        }],
        "webSockets": [{"name": "Towfish position", "path": WS_PATH}],
    }


class Handler(BaseHTTPRequestHandler):
    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    def do_GET(self):  # noqa: N802 - http.server naming
        path = self.path.split("?")[0]
        if path == WS_PATH:
            self._websocket()
        elif path == "/register_service":
            self._json(REGISTER_SERVICE)
        elif path == "/cockpit_extras.json":
            self._json(cockpit_extras(load_address()))
        elif path == "/status":
            addr = load_address()
            self._json({"fish_address": addr, "widget_url": f"http://{addr}/widget",
                        **fish_status(addr), "map": FEED.snapshot()})
        elif path in ("/", "/index.html"):
            self._send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):  # noqa: N802
        if self.path.split("?")[0] != "/config":
            self._json({"error": "not found"}, 404)
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
            data = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            self._json({"error": "body must be JSON"}, 400)
            return
        addr = _sanitize_address(data.get("fish_address"))
        if addr is None:
            self._json({"error": "fish_address must be an IP or hostname, optionally with :port"}, 400)
            return
        with _lock:
            save_address(addr)
        self._json({"fish_address": addr})

    def _websocket(self):
        """Serve Cockpit's map connection: the overlay at once, then on each update."""
        key = self.headers.get("Sec-WebSocket-Key")
        if not key or "websocket" not in (self.headers.get("Upgrade") or "").lower():
            self._json({"error": "WebSocket upgrade required"}, 400)
            return
        # Written by hand: send_response would say HTTP/1.0, which browsers
        # refuse for an upgrade.
        self.wfile.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                          "Connection: Upgrade\r\n"
                          f"Sec-WebSocket-Accept: {ws_accept(key)}\r\n\r\n").encode())
        self.wfile.flush()
        self.close_connection = True
        sock = self.connection
        with _lock:
            FEED.clients += 1
        sent = -1
        try:
            while True:
                message, revision = FEED.message()
                if revision != sent and message is not None:
                    self.wfile.write(ws_frame(json.dumps(message).encode()))
                    self.wfile.flush()
                    sent = revision
                readable, _, _ = select.select([sock], [], [], 0.25)
                if readable and not self._ws_read():
                    break
        except OSError:
            pass
        finally:
            with _lock:
                FEED.clients -= 1

    def _ws_read(self) -> bool:
        """Handle one frame from Cockpit. False when the connection is over."""
        head = self.rfile.read(2)
        if len(head) < 2:
            return False
        opcode, n = head[0] & 0x0F, head[1] & 0x7F
        if n == 126:
            n = struct.unpack("!H", self.rfile.read(2))[0]
        elif n == 127:
            n = struct.unpack("!Q", self.rfile.read(8))[0]
        mask = self.rfile.read(4) if head[1] & 0x80 else b"\0\0\0\0"
        data = bytes(b ^ mask[i % 4] for i, b in enumerate(self.rfile.read(n)))
        if opcode == 0x8:                        # close: answer and stop
            self.wfile.write(ws_frame(data[:2], 0x8))
            self.wfile.flush()
            return False
        if opcode == 0x9:                        # ping
            self.wfile.write(ws_frame(data, 0xA))
            self.wfile.flush()
        return True

    def log_message(self, fmt, *args):
        pass


if __name__ == "__main__":
    print(f"TowFish Link on :{PORT}, fish at {load_address()}", flush=True)
    FEED.start()
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
