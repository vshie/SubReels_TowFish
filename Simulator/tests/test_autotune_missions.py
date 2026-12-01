#!/usr/bin/env python3
"""Autotune mission generator (tools/autotune_missions.py).

Run with: python3 Simulator/tests/test_autotune_missions.py
"""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

from _check import check, finish

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
import autotune_missions as am  # noqa: E402

# A synthetic 150 x 100 m area at the owner's site, long axis 138 deg, as a
# Cockpit file with two lead-in waypoints and a survey (no real file needed).
fr0 = am.Frame(19.7213, -156.0589)
u = (math.cos(math.radians(138)), math.sin(math.radians(138)))
v = (-u[1], u[0])                                     # 48 deg: towards the north-east


def ne(p):
    return fr0.latlon(*p)


A = (0.0, 0.0)
B = (A[0] + 150 * u[0], A[1] + 150 * u[1])
C = (B[0] - 100 * v[0], B[1] - 100 * v[1])
D = (A[0] - 100 * v[0], A[1] - 100 * v[1])
poly = [ne(A), ne(B), ne(C), ne(D)]
wp = lambda lat, lon, i: {"id": f"w{i}", "coordinates": [lat, lon], "altitude": 0,  # noqa: E731
                          "altitudeReferenceType": "Relative to home",
                          "commands": [{"type": "MAVLINK_NAV_COMMAND", "command": "MAV_CMD_NAV_WAYPOINT",
                                        "param1": 0, "param2": 5, "param3": 0, "param4": 999}]}
lead = [wp(*ne((40.0, 60.0)), 0), wp(*ne((5.0, 5.0)), 1)]
survey_wps = [wp(*ne(A), 2), wp(*ne(B), 3)]
cmp = {"version": 0, "settings": {"cruiseSpeed": 1, "defaultCruiseSpeed": 1, "mapCenter": [0, 0]},
       "waypoints": lead + survey_wps,
       "surveys": [{"id": "s", "polygonCoordinates": [list(p) for p in poly], "distanceBetweenLines": 10,
                    "surveyLinesAngle": 138, "entryCorner": 0, "waypoints": survey_wps}],
       "name": "autotune", "vehicleType": "MAV_TYPE_SURFACE_BOAT", "extraKey": {"kept": True}}

with tempfile.TemporaryDirectory() as td:
    src = Path(td) / "area.cmp"
    src.write_text(json.dumps(cmp))
    base = am.load_cmp(src)
    check("lead-in waypoints found", [w["id"] for w in base["lead_in"]] == ["w0", "w1"])
    fr, lines, width = am.transects(base["polygon"], start_near=base["lead_in"][-1]["coordinates"])
    check("area measured 100 m across", abs(width - 100) < 0.5, f"{width:.1f}")

    print("\ntransects")
    _, pts, uu, vv, (ea, _eb) = am.area_frame(base["polygon"])
    offs = [((s[0] - ea[0]) * vv[0] + (s[1] - ea[1]) * vv[1]) for s, _ in lines]
    check("offsets 75/50/30/15/5/0 m from the shore edge, far side first",
          all(abs(o - t) < 0.05 for o, t in zip(offs, am.OFFSETS_M)), str([round(o, 2) for o in offs]))
    spac = [offs[i] - offs[i + 1] for i in range(5)]
    check("spacings 25, 20, 15, 10, 5 m", all(abs(s - t) < 0.05 for s, t in zip(spac, (25, 20, 15, 10, 5))))
    east_mean = sum(p[1] for p in (lines[-1][0], lines[-1][1])) / 2
    west_mean = sum(p[1] for p in (lines[0][0], lines[0][1])) / 2
    check("last line on the eastern (shore) edge", east_mean > west_mean)
    check("full-length lines (edge to edge, no inset)",
          all(abs(math.dist(s, e) - 150) < 0.1 for s, e in lines), str([round(math.dist(s, e), 1) for s, e in lines]))
    inside = all(min(math.dist(p, q) for q in pts) >= 0 and
                 all(((pts[(i + 1) % 4][0] - pts[i][0]) * (p[1] - pts[i][1])
                      - (pts[(i + 1) % 4][1] - pts[i][1]) * (p[0] - pts[i][0])) * 1 >= -1e-6
                     for i in range(4)) or
                 all(((pts[(i + 1) % 4][0] - pts[i][0]) * (p[1] - pts[i][1])
                      - (pts[(i + 1) % 4][1] - pts[i][1]) * (p[0] - pts[i][0])) <= 1e-6
                     for i in range(4))
                 for l in lines for p in l)
    check("every waypoint inside or on the area", inside)
    check("boustrophedon: each line starts at the previous line's end edge",
          all(math.dist(lines[i - 1][1], lines[i][0]) < math.dist(lines[i - 1][1], lines[i][1]) for i in range(1, 6)))
    lead_ne = fr.ne(*base["lead_in"][-1]["coordinates"])
    check("first line starts at the end nearest the lead-in",
          math.dist(lead_ne, lines[0][0]) <= math.dist(lead_ne, lines[0][1]))

    print("\nwritten missions")
    out = Path(td) / "out"
    am.main(["--in", str(src), "--out-dir", str(out), "--speeds", "0.8", "1.0", "1.2"])
    files = sorted(out.glob("*.cmp"))
    check("three files, one per speed", [f.name for f in files] ==
          ["autotune_v0p8.cmp", "autotune_v1p0.cmp", "autotune_v1p2.cmp"])
    m = json.loads(files[0].read_text())
    check("cruise speed set", m["settings"]["cruiseSpeed"] == 0.8 and m["settings"]["defaultCruiseSpeed"] == 0.8)
    check("survey block dropped (Cockpit cannot regenerate its lines)", m["surveys"] == [])
    check("lead-in kept, then 12 line waypoints", len(m["waypoints"]) == 2 + 12
          and [w["id"] for w in m["waypoints"][:2]] == ["w0", "w1"])
    check("3 m acceptance radius on the line waypoints",
          all(w["commands"][0]["param2"] == 3.0 for w in m["waypoints"][2:]))
    check("unknown keys preserved", m.get("extraKey") == {"kept": True})
    check("generated file is valid JSON with unique ids",
          len({w["id"] for w in m["waypoints"]}) == len(m["waypoints"]))

# The owner's real files, when present on this machine.
for p in (Path.home() / "Downloads").glob("autotune_2026-11-30_*.cmp"):
    b = am.load_cmp(p)
    try:
        _, ls, w = am.transects(b["polygon"])
        check(f"{p.name}: transects fit ({w:.0f} m across)", len(ls) == 6)
    except SystemExit as e:
        check(f"{p.name}: too narrow is reported, not silently clipped", "does not fit" in str(e))

finish("autotune missions")
