#!/usr/bin/env python3
"""Autotune test-day supervisor: decides when each calibration card runs.

The tow boat flies a fixed mission (tools/autotune_missions.py); each
transect gets one card, always in the same order, so the three tow speeds
are directly comparable. A card starts once the fish (the extension's own
position estimate) is END_ZONE_M into its transect and must be back at the
base depth END_ZONE_M before the far end, so every turn is flown at 4 m.
Cards are never repeated or skipped for data quality; one only goes
unflown if its line's window is shorter than MIN_BUDGET_S.

`CardScheduler` is pure logic, shared by the field supervisor (part 2 of
this file, over the network) and the simulator rehearsal (towsim/run.py
--autotune), so both fly exactly the same decisions.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

EARTH_R = 6378137.0
END_ZONE_M = 20.0
MIN_BUDGET_S = 20.0
ON_LINE_M = 8.0            # fish within this of a transect counts as on it

# Line number -> (label, card, params); labels match tools/autotune_missions.LINE_CARDS.
SCHEDULE = [
    ("trim 4 m", "trim", {"depth": 4.0}),
    ("steps", "steps", {}),
    ("ramp-dive", "ramp-dive", {}),
    ("coast + steps", "coast+steps", {}),
    ("trim 6 m", "trim", {"depth": 6.0}),
    ("trim 4 m", "trim", {"depth": 4.0}),
]


class _Frame:
    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.k = math.pi / 180.0 * EARTH_R
        self.c = math.cos(math.radians(lat0))

    def ne(self, lat, lon):
        return ((lat - self.lat0) * self.k, (lon - self.lon0) * self.k * self.c)


def load_lines(summary_path):
    """Transects [(start latlon, end latlon)] in flying order, from the
    generator's summary.json."""
    s = json.loads(Path(summary_path).read_text())
    return [(tuple(l["start"]), tuple(l["end"])) for l in s["lines"]]


class CardScheduler:
    def __init__(self, lines, speed, schedule=SCHEDULE, end_zone_m=END_ZONE_M,
                 min_budget_s=MIN_BUDGET_S):
        self.fr = _Frame(*lines[0][0])
        self.lines = []
        for a, b in lines:
            pa, pb = self.fr.ne(*a), self.fr.ne(*b)
            L = math.dist(pa, pb)
            self.lines.append({"a": pa, "u": ((pb[0] - pa[0]) / L, (pb[1] - pa[1]) / L), "L": L})
        self.speed = float(speed)
        self.schedule = schedule
        self.end_zone = end_zone_m
        self.min_budget = min_budget_s
        self.started = set()
        self.skipped = set()
        self.where = None             # (line index, along m) of the fish, or None

    def locate(self, lat, lon):
        p = self.fr.ne(lat, lon)
        best = None
        for i, l in enumerate(self.lines):
            d = (p[0] - l["a"][0], p[1] - l["a"][1])
            along = d[0] * l["u"][0] + d[1] * l["u"][1]
            across = abs(-d[0] * l["u"][1] + d[1] * l["u"][0])
            if -5.0 <= along <= l["L"] + 5.0 and across <= ON_LINE_M:
                if best is None or across < best[2]:
                    best = (i, along, across)
        return None if best is None else (best[0], best[1])

    def update(self, fish_lat, fish_lon):
        """Actions for this moment: [{"card", "params", "budget_s", "leg", "label"}]
        or [{"skip": leg, "reason"}]."""
        self.where = self.locate(fish_lat, fish_lon) if fish_lat is not None else None
        if self.where is None:
            return []
        i, along = self.where
        if i in self.started or i in self.skipped or i >= len(self.schedule):
            return []
        if along < self.end_zone - 1e-6:
            return []
        L = self.lines[i]["L"]
        budget = (L - self.end_zone - along) / self.speed
        label, card, params = self.schedule[i]
        if budget < self.min_budget:
            self.skipped.add(i)
            return [{"skip": i + 1, "reason": f"window {budget:.0f} s < {self.min_budget:.0f} s"}]
        self.started.add(i)
        return [{"card": card, "params": dict(params), "budget_s": round(budget, 1),
                 "leg": i + 1, "label": label}]


# =============================================================================
# Part 2: the field supervisor (network). Standard library only.
#
#   python3 tools/autotune_supervisor.py --summary missions/summary.json \
#       --speed 1.0 --fish 192.168.2.2 --boat 192.168.2.3
#
# Reads both vehicles through BlueOS mavlink2rest and the extension's
# /status, starts the calibration session and each line's card through the
# extension (which flies them on the fish), prints one status line a second
# plus event lines (for a live monitor), and logs everything to CSV.
# =============================================================================
import argparse  # noqa: E402
import csv  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
import urllib.request  # noqa: E402

EXT_PORT = 5423
ROLLOVER_DEG = 45.0


def _get_json(url, timeout=1.0):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:
        return None


def _post_json(url, body, timeout=2.0):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception as e:
        return {"success": False, "message": str(e)}


def detect_sysid(host, mavtypes):
    """The MAVLink system id of the ArduPilot autopilot of one of
    `mavtypes` that this host's mavlink2rest sees. Each BlueOS also hears
    other systems (its GCS links, and over the tether the other vehicle),
    and boats are not always system 1, so match on the vehicle type."""
    vehicles = _get_json(f"http://{host}/mavlink2rest/mavlink/vehicles", timeout=3.0)
    for sysid in sorted(vehicles or {}, key=lambda k: int(k) if str(k).isdigit() else 999):
        hb = _get_json(f"http://{host}/mavlink2rest/mavlink/vehicles/{sysid}/components/1/messages/HEARTBEAT")
        m = (hb or {}).get("message") if isinstance(hb, dict) else None
        if (m and (m.get("autopilot") or {}).get("type") == "MAV_AUTOPILOT_ARDUPILOTMEGA"
                and (m.get("mavtype") or {}).get("type") in mavtypes):
            return int(sysid)
    return None


class FieldLink:
    """Telemetry from both vehicles' BlueOS, commands to the fish's extension.
    System ids left as None are detected from each host."""

    def __init__(self, fish_host, boat_host, ext_port=EXT_PORT, fish_sys=None, boat_sys=None):
        self.fish_host, self.boat_host = fish_host, boat_host
        self.ext = f"http://{fish_host}:{ext_port}"
        if fish_sys is None:
            fish_sys = detect_sysid(fish_host, ("MAV_TYPE_SUBMARINE",)) or 1
        if boat_sys is None:
            boat_sys = detect_sysid(boat_host, ("MAV_TYPE_SURFACE_BOAT", "MAV_TYPE_GROUND_ROVER")) or 1
        self.fish_sys, self.boat_sys = fish_sys, boat_sys

    def _m2r(self, host, sysid, msg):
        d = _get_json(f"http://{host}/mavlink2rest/mavlink/vehicles/{sysid}/components/1/messages/{msg}")
        return (d or {}).get("message") if isinstance(d, dict) else None

    def telemetry(self):
        f = lambda m: self._m2r(self.fish_host, self.fish_sys, m)  # noqa: E731
        b = lambda m: self._m2r(self.boat_host, self.boat_sys, m)  # noqa: E731
        att, hud, srv = f("ATTITUDE") or {}, f("VFR_HUD") or {}, f("SERVO_OUTPUT_RAW") or {}
        batt, bhud, gpi = b("ATTITUDE") or {}, b("VFR_HUD") or {}, b("GLOBAL_POSITION_INT") or {}
        imu = b("SCALED_IMU2") or b("RAW_IMU") or {}
        status = _get_json(self.ext + "/status", timeout=1.5) or {}
        tp = status.get("towed_position") or {}
        s5, s6 = srv.get("servo5_raw"), srv.get("servo6_raw")
        deg = lambda r: None if r is None else math.degrees(r)  # noqa: E731
        return {
            "t": time.time(),
            "fish_depth": (-hud["alt"] if isinstance(hud.get("alt"), (int, float)) else None),
            "fish_roll": deg(att.get("roll")), "fish_pitch": deg(att.get("pitch")),
            "collective_us": (((s5 - 1500) + (1500 - s6)) / 2 if s5 and s6 else None),
            "fish_lat": tp.get("lat"), "fish_lon": tp.get("lon"),
            "boat_speed": bhud.get("groundspeed"),
            "boat_lat": gpi.get("lat", 0) / 1e7 if gpi.get("lat") else None,
            "boat_lon": gpi.get("lon", 0) / 1e7 if gpi.get("lon") else None,
            "boat_pitch": deg(batt.get("pitch")), "boat_roll": deg(batt.get("roll")),
            "boat_zacc": imu.get("zacc"),
            "cal": status.get("calibration") or {}, "autoright": status.get("autoright") or {},
            "mode": (status.get("vehicle") or {}).get("mode_label"),
        }

    def start_session(self, speed):
        return _post_json(self.ext + "/vehicle/calibration", {"session": True, "mission_speed": speed})

    def start_card(self, act, speed):
        return _post_json(self.ext + "/vehicle/calibration",
                          {"card": act["card"], "params": act["params"], "budget_s": act["budget_s"],
                           "leg": act["leg"], "mission_speed": speed})

    def end_session(self):
        return _post_json(self.ext + "/vehicle/calibration/stop", {"session": False})


def _fmt(v, f="{:.2f}"):
    return "--" if v is None else f.format(v)


def supervise(link, lines, speed, log_dir, dry_run=False, period=0.1, max_s=None):
    sched = CardScheduler(lines, speed)
    log_dir = Path(log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tel_f = open(log_dir / f"telemetry_{stamp}.csv", "w", newline="")
    ev_f = open(log_dir / f"events_{stamp}.jsonl", "w")
    tw = None

    def event(kind, **kw):
        rec = {"t": round(time.time(), 2), "event": kind, **kw}
        ev_f.write(json.dumps(rec) + "\n")
        ev_f.flush()
        print("EVENT " + kind + " " + " ".join(f"{k}={v}" for k, v in kw.items()), flush=True)

    if not dry_run:
        r = link.start_session(speed)
        event("session", ok=r.get("success"), message=r.get("message", ""))
    t0 = time.time()
    last_print, last_cal, rolled = 0.0, None, False
    try:
        while max_s is None or time.time() - t0 < max_s:
            tel = link.telemetry()
            row = {k: v for k, v in tel.items() if not isinstance(v, dict)}
            row.update({"cal_state": tel["cal"].get("state"), "cal_card": tel["cal"].get("card"),
                        "cal_phase": tel["cal"].get("phase"), "ar_state": tel["autoright"].get("state")})
            if tw is None:
                tw = csv.DictWriter(tel_f, fieldnames=list(row))
                tw.writeheader()
            tw.writerow(row)
            for act in sched.update(tel["fish_lat"], tel["fish_lon"]):
                if "card" in act:
                    r = {"success": True} if dry_run else link.start_card(act, speed)
                    event("card", leg=act["leg"], card=act["card"], budget_s=act["budget_s"],
                          ok=r.get("success"), message=r.get("message", ""))
                else:
                    event("skip", leg=act["skip"], reason=act["reason"])
            cal = (tel["cal"].get("state"), tel["cal"].get("card"), tel["cal"].get("phase"))
            if cal != last_cal:
                event("cal", state=cal[0], card=cal[1], phase=cal[2],
                      result=json.dumps(tel["cal"].get("result") or {}))
                last_cal = cal
            r_ = tel["fish_roll"]
            if r_ is not None and abs(r_) > ROLLOVER_DEG and not rolled:
                event("rollover", roll=round(r_, 1), depth=tel["fish_depth"])
                rolled = True
            elif r_ is not None and abs(r_) < 20:
                rolled = False
            if time.time() - last_print >= 1.0:
                last_print = time.time()
                where = sched.where
                print(f"STATUS line {where[0] + 1 if where else '-'} along {_fmt(where[1] if where else None, '{:.0f}')} m | "
                      f"cal {cal[0]}/{cal[1] or '-'}/{cal[2] or '-'} | depth {_fmt(tel['fish_depth'])} "
                      f"roll {_fmt(tel['fish_roll'], '{:.0f}')} pitch {_fmt(tel['fish_pitch'], '{:.0f}')} "
                      f"coll {_fmt(tel['collective_us'], '{:.0f}')} | boat {_fmt(tel['boat_speed'])} m/s "
                      f"pitch {_fmt(tel['boat_pitch'], '{:.0f}')}", flush=True)
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        if not dry_run:
            event("session_end", ok=link.end_session().get("success"))
        tel_f.close()
        ev_f.close()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Autotune test-day supervisor")
    ap.add_argument("--summary", required=True, type=Path, help="summary.json from autotune_missions.py")
    ap.add_argument("--speed", required=True, type=float, help="this mission's tow speed, m/s")
    ap.add_argument("--fish", required=True, help="fish BlueOS host/IP")
    ap.add_argument("--boat", required=True, help="boat BlueOS host/IP")
    ap.add_argument("--ext-port", type=int, default=EXT_PORT)
    # Detected from each host's mavlink2rest unless given.
    ap.add_argument("--fish-sys", type=int, help="fish MAVLink system id (default: detect)")
    ap.add_argument("--boat-sys", type=int, help="boat MAVLink system id (default: detect)")
    ap.add_argument("--log-dir", type=Path, default=Path("autotune_live"))
    ap.add_argument("--dry-run", action="store_true", help="read and decide, send nothing")
    ap.add_argument("--max-s", type=float, help="stop after this many seconds")
    args = ap.parse_args(argv)
    link = FieldLink(args.fish, args.boat, args.ext_port, fish_sys=args.fish_sys, boat_sys=args.boat_sys)
    print(f"fish {args.fish}: MAVLink system {link.fish_sys}; boat {args.boat}: system {link.boat_sys}", flush=True)
    supervise(link, load_lines(args.summary), args.speed, args.log_dir, args.dry_run, max_s=args.max_s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
