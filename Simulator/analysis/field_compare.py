#!/usr/bin/env python3
"""Score a closed-loop re-fly against the field day it re-flies.

A re-fly (run.py --boat-log ... --logged-track --mission ... --autotune)
moves the boat exactly as logged, so the sim and the field share the boat's
clock and every line and turn can be compared like for like:
  * depth error over the whole run and per line (rms and bias, sim - field);
  * deepest point, and roll-over episodes (|roll| > 45 deg);
  * per turn: depth range, peak roll, whether auto-righting ran;
  * per turn: heading lag, the shift (s) that best lines the sim's heading
    up with the fish's compass (+ = the sim turns later than the fish).

    python3 analysis/field_compare.py runs/sw_F4_asbuilt runs/sw_F4_fitted \
        --fish-log runs/autotune/live/fish_00000107.BIN \
        --boat-log runs/autotune/live/boat_00000254.BIN --site-sg 1.025
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

from analysis.sweep import rollover_episodes  # noqa: E402

TURN_PAD = (15.0, 50.0)          # the fish trails the boat by ~20 m
RESCUE_MODES = ("MANUAL", "STABILIZE")


def wrap180(a):
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def load_field(fish_log: Path, boat_log: Path, site_sg=1.0, set_sg=1.0) -> dict:
    """The fish's depth, attitude and auto-righting starts, and the boat's
    waypoint times, all on the boat's boot clock."""
    from towsim import logs
    logs.BOAT_BIN = boat_log.resolve()
    logs.FISH_BIN = fish_log.resolve()
    fish = logs.read_bin(fish_log, {"CTUN": ["Alt"], "ATT": ["Roll", "Pitch", "Yaw"],
                                    "NVAL": ["Name", "Value"], "RTC": ["Epoch"]})
    boat = logs.load_boat()
    off = logs.fish_to_boat_offset(boat, fish)
    nv = fish["NVAL"]
    ar_t = np.array([t for t, n in zip(nv["t"], nv["Name"]) if n == "AR_STATE"]) + off
    ar_v = np.array([v for v, n in zip(nv["Value"], nv["Name"]) if n == "AR_STATE"])
    rescues = [float(ar_t[i]) for i in range(1, len(ar_v)) if ar_v[i] == 2 and ar_v[i - 1] != 2]
    msg = boat.get("MSG", {"t": [], "Message": []})
    import re
    wps = sorted((float(t), int(re.search(r"#(\d+)", str(m)).group(1)))
                 for t, m in zip(msg["t"], msg["Message"]) if re.match(r"Reached waypoint #\d+", str(m)))
    return {"ct_t": np.asarray(fish["CTUN"]["t"]) + off,
            "depth": -np.asarray(fish["CTUN"]["Alt"], float) * (set_sg / site_sg),
            "at_t": np.asarray(fish["ATT"]["t"]) + off,
            "roll": np.asarray(fish["ATT"]["Roll"], float),
            "yaw": np.degrees(np.unwrap(np.radians(np.asarray(fish["ATT"]["Yaw"], float)))),
            "rescues": rescues, "wp": wps}


def load_sim(run: Path) -> dict:
    rows = [r for r in csv.DictReader(open(run / "truth.csv")) if r.get("jig", "0") == "0"]
    t = np.array([float(r["t_boat"]) for r in rows])
    modes = [r.get("sitl_mode", "") for r in rows]
    cards = [r.get("cal_card", "") for r in rows]
    rescues = [float(t[i]) for i in range(1, len(rows))
               if modes[i] in RESCUE_MODES and modes[i - 1] == "ALT_HOLD" and "coast" not in cards[i]]
    return {"t": t, "depth": np.array([float(r["depth"]) for r in rows]),
            "roll": np.array([float(r["roll"]) for r in rows]),
            "yaw": np.degrees(np.unwrap(np.radians([float(r["yaw"]) for r in rows]))),
            "rescues": rescues}


def windows(wp):
    """Lines and turns from consecutive (time, waypoint number) pairs: a gap
    under 60 s is a turn (line end to next line start), a longer one a line,
    labelled by the waypoint it starts from."""
    lines, turns = [], []
    for (a, na), (b, _) in zip(wp, wp[1:]):
        if 3.0 < b - a < 60.0:
            turns.append((a + TURN_PAD[0], b + TURN_PAD[1], round(b - a, 1)))
        elif b - a >= 60.0:
            lines.append((f"wp{na}", a + 20.0, b + 20.0))
    return lines, turns


def heading_lag(sim, field, a, b, max_lag=12.0):
    tt = np.arange(a, b, 0.5)
    fy = np.interp(tt, field["at_t"], field["yaw"])
    best = None
    for lag in np.arange(-max_lag, max_lag + 0.01, 0.5):
        sy = np.interp(tt + lag, sim["t"], sim["yaw"])
        e = wrap180(sy - fy)
        e = e - np.mean(e)                     # a steady heading offset is not lag
        v = float(np.sqrt(np.mean(e ** 2)))
        if best is None or v < best[1]:
            best = (float(lag), v)
    return best


def compare(run: Path, field: dict) -> dict:
    sim = load_sim(run)
    lo = max(sim["t"][0] + 5.0, field["ct_t"][0])
    hi = min(sim["t"][-1], field["ct_t"][-1])
    tt = np.arange(lo, hi, 0.5)
    fd = np.interp(tt, field["ct_t"], field["depth"])
    sd = np.interp(tt, sim["t"], sim["depth"])
    err = sd - fd
    lines, turns = windows(field["wp"])
    out = {"run": run.name, "window_s": round(hi - lo, 1),
           "depth_rms": round(float(np.sqrt(np.mean(err ** 2))), 2), "depth_bias": round(float(np.mean(err)), 2),
           "deepest": {"sim": round(float(sd.max()), 2), "field": round(float(fd.max()), 2),
                       "sim_t": round(float(tt[np.argmax(sd)] - lo), 1), "field_t": round(float(tt[np.argmax(fd)] - lo), 1)},
           "rollovers": {"sim": len(rollover_episodes(tt, np.interp(tt, sim["t"], sim["roll"]))),
                         "field": len(rollover_episodes(tt, np.interp(tt, field["at_t"], field["roll"])))},
           "rescues": {"sim": [round(float(r - lo), 1) for r in sim["rescues"] if lo <= r <= hi],
                       "field": [round(float(r - lo), 1) for r in field["rescues"] if lo <= r <= hi]},
           "lines": [], "turns": []}
    for k, a, b in lines:
        m = (tt >= a) & (tt < b)
        if m.sum() < 20:
            continue
        out["lines"].append({"line": k, "depth_rms": round(float(np.sqrt(np.mean(err[m] ** 2))), 2),
                             "depth_bias": round(float(np.mean(err[m])), 2),
                             "field_median": round(float(np.median(fd[m])), 2),
                             "sim_median": round(float(np.median(sd[m])), 2)})
    for a, b, boat_s in turns:
        m = (tt >= a) & (tt < b)
        if m.sum() < 10:
            continue
        sr = np.abs(np.interp(tt[m], sim["t"], sim["roll"]))
        fr = np.abs(np.interp(tt[m], field["at_t"], field["roll"]))
        lag = heading_lag(sim, field, a, b)
        out["turns"].append({"boat_s": boat_s,
                             "field": {"depth": [round(float(fd[m].min()), 2), round(float(fd[m].max()), 2)],
                                       "roll": round(float(fr.max())), "rescued": any(a <= r <= b for r in field["rescues"])},
                             "sim": {"depth": [round(float(sd[m].min()), 2), round(float(sd[m].max()), 2)],
                                     "roll": round(float(sr.max())), "rescued": any(a <= r <= b for r in sim["rescues"])},
                             "heading_lag_s": lag[0], "heading_rms_deg": round(lag[1], 1)})
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--fish-log", type=Path, required=True)
    ap.add_argument("--boat-log", type=Path, required=True)
    ap.add_argument("--site-sg", type=float, default=1.0)
    ap.add_argument("--set-sg", type=float, default=1.0)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    field = load_field(a.fish_log, a.boat_log, a.site_sg, a.set_sg)
    results = [compare(r, field) for r in a.runs]
    for r in results:
        print(f"\n{r['run']}: depth rms {r['depth_rms']} m, bias {r['depth_bias']:+} m over {r['window_s']} s; "
              f"deepest sim {r['deepest']['sim']} / field {r['deepest']['field']}; "
              f"roll-overs sim {r['rollovers']['sim']} / field {r['rollovers']['field']}; "
              f"rescues sim {r['rescues']['sim']} / field {r['rescues']['field']}")
        for ln in r["lines"]:
            print(f"  line from {ln['line']}: field {ln['field_median']} m, sim {ln['sim_median']} m, "
                  f"rms {ln['depth_rms']}, bias {ln['depth_bias']:+}")
        for tu in r["turns"]:
            f, s = tu["field"], tu["sim"]
            print(f"  turn ({tu['boat_s']} s): field {f['depth'][0]}-{f['depth'][1]} m {f['roll']}°{' R' if f['rescued'] else ''}"
                  f" | sim {s['depth'][0]}-{s['depth'][1]} m {s['roll']}°{' R' if s['rescued'] else ''}"
                  f" | heading lag {tu['heading_lag_s']:+.1f} s ({tu['heading_rms_deg']}°)")
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(results, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
