#!/usr/bin/env python3
"""Autotune test-day missions for the tow boat, from a Cockpit mission (.cmp).

The owner draws the operational area in Cockpit as a survey polygon; this
replaces Cockpit's evenly spaced survey lines with the autotune transects:

  * six full-length lines along the polygon's long axis, turning along its
    short edges (no inset);
  * offset 75, 50, 30, 15, 5 and 0 m from the shore-side (eastern) long
    edge, i.e. line spacings of 25, 20, 15, 10 and 5 m from the far side in
    towards shore;
  * flown far side first, boustrophedon, starting from the end nearest the
    mission's lead-in waypoints (kept as they are).

One .cmp per tow speed (settings.cruiseSpeed); the survey block is dropped
so Cockpit cannot regenerate its own lines over these.

    python3 tools/autotune_missions.py --in area.cmp --out-dir out/ --speeds 0.8 1.0 1.2
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import time
import uuid
from pathlib import Path

EARTH_R = 6378137.0
OFFSETS_M = (75.0, 50.0, 30.0, 15.0, 5.0, 0.0)
ACCEPT_RADIUS_M = 3.0
END_ZONE_M = 20.0
# Card flown on each line (same order at every speed); see the autotune plan.
# Coast + steps on line 4, trim at 6 m on line 5: the 10 m and 5 m turns
# tend to surface and roll the fish (rehearsal, 1 Dec), costing the start
# of lines 5 and 6, and a trim card loses least from a late start.
LINE_CARDS = ("trim 4 m", "steps", "ramp-dive", "coast + steps", "trim 6 m", "trim 4 m")


class Frame:
    """Flat north/east metres about a reference point."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.k = math.pi / 180.0 * EARTH_R
        self.c = math.cos(math.radians(lat0))

    def ne(self, lat, lon):
        return ((lat - self.lat0) * self.k, (lon - self.lon0) * self.k * self.c)

    def latlon(self, n, e):
        return (self.lat0 + n / self.k, self.lon0 + e / (self.k * self.c))


def load_cmp(path):
    raw = json.loads(Path(path).read_text())
    if not raw.get("surveys"):
        raise SystemExit(f"{path}: no survey polygon to take the area from")
    survey = raw["surveys"][0]
    survey_ids = {w["id"] for w in survey.get("waypoints", [])}
    lead_in = []
    for w in raw["waypoints"]:
        if w["id"] in survey_ids:
            break
        lead_in.append(w)
    return {"raw": raw, "polygon": [tuple(p) for p in survey["polygonCoordinates"]],
            "lead_in": lead_in, "settings": raw.get("settings", {})}


def area_frame(polygon):
    """Frame, the polygon in NE metres, the long-axis unit vector and the
    shore (eastern) long edge as two NE points."""
    lat0 = sum(p[0] for p in polygon) / len(polygon)
    lon0 = sum(p[1] for p in polygon) / len(polygon)
    fr = Frame(lat0, lon0)
    pts = [fr.ne(*p) for p in polygon]
    edges = [(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]
    length = lambda e: math.dist(*e)  # noqa: E731
    longest = sorted(edges, key=length, reverse=True)[:2]
    east = max(longest, key=lambda e: (e[0][1] + e[1][1]) / 2)
    (an, ae), (bn, be) = east
    L = math.hypot(bn - an, be - ae)
    u = ((bn - an) / L, (be - ae) / L)
    # Inward normal: from the shore edge towards the polygon's centroid.
    v = (-u[1], u[0])
    cn = sum(p[0] for p in pts) / len(pts)
    ce = sum(p[1] for p in pts) / len(pts)
    if (cn - an) * v[0] + (ce - ae) * v[1] < 0:
        v = (-v[0], -v[1])
    return fr, pts, u, v, east


def _clip(p0, u, poly):
    """Parameters (t_min, t_max) where the line p0 + t u crosses the polygon."""
    ts = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        d = (b[0] - a[0], b[1] - a[1])
        den = u[0] * d[1] - u[1] * d[0]
        if abs(den) < 1e-12:
            continue
        w = (a[0] - p0[0], a[1] - p0[1])
        t = (w[0] * d[1] - w[1] * d[0]) / den
        s = (w[0] * u[1] - w[1] * u[0]) / den
        if -1e-9 <= s <= 1 + 1e-9:
            ts.append(t)
    if len(ts) < 2:
        raise ValueError("transect does not cross the area")
    return min(ts), max(ts)


def transects(polygon, offsets=OFFSETS_M, start_near=None):
    """Lines as [(start NE, end NE)] in flying order, plus the frame."""
    fr, pts, u, v, (a, _b) = area_frame(polygon)
    width = max(abs((p[0] - a[0]) * v[0] + (p[1] - a[1]) * v[1]) for p in pts)
    if max(offsets) > width:
        raise SystemExit(f"area is {width:.0f} m across; the {max(offsets):.0f} m offset "
                         "does not fit. Use a wider area or fewer spacings.")
    lines = []
    for off in offsets:
        p0 = (a[0] + v[0] * off, a[1] + v[1] * off)
        t0, t1 = _clip(p0, u, pts)
        lines.append([(p0[0] + u[0] * t0, p0[1] + u[1] * t0), (p0[0] + u[0] * t1, p0[1] + u[1] * t1)])
    # First line starts at the end nearest the lead-in; then boustrophedon.
    if start_near is not None:
        s = fr.ne(*start_near)
        if math.dist(s, lines[0][1]) < math.dist(s, lines[0][0]):
            lines[0].reverse()
    for i in range(1, len(lines)):
        prev_end = lines[i - 1][1]
        if math.dist(prev_end, lines[i][1]) < math.dist(prev_end, lines[i][0]):
            lines[i].reverse()
    return fr, [tuple(l) for l in lines], width


def mission_length(lines):
    total = 0.0
    for i, (s, e) in enumerate(lines):
        total += math.dist(s, e)
        if i:
            total += math.dist(lines[i - 1][1], s)
    return total


def write_cmp(base, fr, lines, speed, path):
    raw = copy.deepcopy(base["raw"])
    template = copy.deepcopy(base["lead_in"][0] if base["lead_in"] else raw["waypoints"][0])
    wps = [copy.deepcopy(w) for w in base["lead_in"]]
    for s, e in lines:
        for p in (s, e):
            w = copy.deepcopy(template)
            w["id"] = str(uuid.uuid4())
            lat, lon = fr.latlon(*p)
            w["coordinates"] = [lat, lon]
            for c in w.get("commands", []):
                if c.get("command") == "MAV_CMD_NAV_WAYPOINT":
                    c["param2"] = ACCEPT_RADIUS_M
            wps.append(w)
    raw["waypoints"] = wps
    raw["surveys"] = []
    raw["settings"]["cruiseSpeed"] = speed
    raw["settings"]["defaultCruiseSpeed"] = speed
    raw["name"] = f"autotune {speed:g} m/s"
    length = mission_length(lines)
    secs = length / speed
    raw.setdefault("estimates", {})
    raw["estimates"].update({"pathLength": f"{length / 1000:.2f} km",
                             "duration": f"{int(secs // 60)}m {int(secs % 60)}s"})
    now = int(time.time() * 1000)
    raw["createdAt"] = raw["updatedAt"] = now
    Path(path).write_text(json.dumps(raw, indent=2))
    return {"path": str(path), "speed": speed, "length_m": round(length, 1),
            "duration_min": round(secs / 60, 1), "waypoints": len(wps)}


def summary(base, fr, lines, width):
    out = {"area_across_m": round(width, 1), "lines": []}
    for i, ((s, e), off) in enumerate(zip(lines, OFFSETS_M)):
        out["lines"].append({
            "line": i + 1, "offset_from_shore_edge_m": off,
            "spacing_to_next_m": (OFFSETS_M[i] - OFFSETS_M[i + 1]) if i + 1 < len(OFFSETS_M) else None,
            "length_m": round(math.dist(s, e), 1), "card": LINE_CARDS[i],
            "start": [round(x, 7) for x in fr.latlon(*s)], "end": [round(x, 7) for x in fr.latlon(*e)],
            "card_window_m": round(math.dist(s, e) - 2 * END_ZONE_M, 1)})
    return out


def write_preview(base, fr, lines, summ, path):
    """A to-scale drawing of the area and transects, long axis horizontal,
    shore-side edge at the bottom, plus per-speed timings."""
    _, pts, u, v, (a, _b) = area_frame(base["polygon"])
    # Local axes: x along the lines (u), y across them away from shore (v).
    to_xy = lambda p: ((p[0] - a[0]) * u[0] + (p[1] - a[1]) * u[1],  # noqa: E731
                       (p[0] - a[0]) * v[0] + (p[1] - a[1]) * v[1])
    P = [to_xy(q) for q in pts]
    xs, ys = [q[0] for q in P], [q[1] for q in P]
    x0, x1, y1 = min(xs), max(xs), max(ys)
    S = 5.0                                   # px per metre
    W, H = (x1 - x0) * S + 260, y1 * S + 150
    X = lambda x: 70 + (x - x0) * S          # noqa: E731
    Y = lambda y: 60 + (y1 - y) * S          # noqa: E731
    svg = [f'<svg viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="Autotune transects: six lines, '
           'spacings 25 to 5 m, shore-side edge at the bottom">']
    svg.append('<polygon points="' + " ".join(f"{X(x):.1f},{Y(y):.1f}" for x, y in P)
               + '" fill="var(--water)" stroke="var(--ink-2)" stroke-width="1.5"/>')
    svg.append(f'<line x1="{X(x0):.1f}" y1="{Y(0):.1f}" x2="{X(x1):.1f}" y2="{Y(0):.1f}" '
               'stroke="var(--shore)" stroke-width="5"/>')
    svg.append(f'<text x="{X((x0 + x1) / 2):.1f}" y="{Y(0) + 26:.1f}" text-anchor="middle" class="lab">'
               'shore-side (eastern) edge</text>')
    for i, ((s_, e_), info) in enumerate(zip(lines, summ["lines"])):
        (sx, sy), (ex, ey) = to_xy(s_), to_xy(e_)
        d = 1 if ex > sx else -1
        z0, z1 = sx + d * END_ZONE_M, ex - d * END_ZONE_M
        svg.append(f'<line x1="{X(sx):.1f}" y1="{Y(sy):.1f}" x2="{X(ex):.1f}" y2="{Y(ey):.1f}" '
                   'stroke="var(--zone)" stroke-width="7" stroke-linecap="butt"/>')
        svg.append(f'<line x1="{X(z0):.1f}" y1="{Y(sy):.1f}" x2="{X(z1):.1f}" y2="{Y(ey):.1f}" '
                   'stroke="var(--line)" stroke-width="7"/>')
        ax = X(ex) - d * 14
        svg.append(f'<path d="M{ax:.1f},{Y(ey) - 7:.1f} L{X(ex):.1f},{Y(ey):.1f} L{ax:.1f},{Y(ey) + 7:.1f}" '
                   'fill="none" stroke="var(--ink)" stroke-width="2"/>')
        svg.append(f'<text x="{X(x1) + 12:.1f}" y="{Y(sy) + 4:.1f}" class="lab">{i + 1} · {info["card"]}</text>')
        svg.append(f'<text x="{X(x0) - 10:.1f}" y="{Y(sy) + 4:.1f}" text-anchor="end" class="num">{info["offset_from_shore_edge_m"]:g}</text>')
    for i in range(len(lines) - 1):
        ya, yb = to_xy(lines[i][0])[1], to_xy(lines[i + 1][0])[1]
        svg.append(f'<text x="{X((x0 + x1) / 2):.1f}" y="{Y((ya + yb) / 2) + 4:.1f}" text-anchor="middle" '
                   f'class="sp">{ya - yb:.0f} m</text>')
    svg.append(f'<text x="{X(x0) - 10:.1f}" y="{Y(y1) - 18:.1f}" text-anchor="end" class="num">m from shore edge</text>')
    svg.append('</svg>')
    rows = "".join(
        f"<tr><td>{m['speed']:g} m/s</td><td class='n'>{m['length_m']:.0f} m</td><td class='n'>{m['duration_min']:.1f} min</td>"
        f"<td class='n'>{summ['lines'][0]['card_window_m'] / m['speed']:.0f} s</td><td><code>{Path(m['path']).name}</code></td></tr>"
        for m in summ["missions"])
    cards = "".join(f"<tr><td>{l['line']}</td><td class='n'>{l['offset_from_shore_edge_m']:g} m</td>"
                    f"<td class='n'>{'' if l['spacing_to_next_m'] is None else str(int(l['spacing_to_next_m'])) + ' m'}</td>"
                    f"<td>{l['card']}</td></tr>" for l in summ["lines"])
    html = f"""<title>Autotune Missions</title>
<meta name="claude:viewport-fit-sides" content="cover">
<style>
/* Layout: one drawing of the area, then two small tables. */
:root {{ --bg:#eef2f3; --sheet:#fbfcfc; --ink:#17242b; --ink-2:#55656c; --rule:#d3dcdf; --water:#dcecf2;
  --line:#0a8aa8; --zone:#9fb5bd; --shore:#b08b4f;
  --mono:"JetBrains Mono",ui-monospace,Menlo,monospace; --body:"Source Sans 3","Segoe UI",system-ui,sans-serif; }}
@media (prefers-color-scheme: dark) {{ :root:not([data-theme="light"]) {{ --bg:#0e1417; --sheet:#141d21; --ink:#dde7ea;
  --ink-2:#a2b2b9; --rule:#263339; --water:#12313d; --line:#3cc4d0; --zone:#4c6670; --shore:#c9a46a; color-scheme:dark }} }}
:root[data-theme="dark"] {{ --bg:#0e1417; --sheet:#141d21; --ink:#dde7ea; --ink-2:#a2b2b9; --rule:#263339; --water:#12313d;
  --line:#3cc4d0; --zone:#4c6670; --shore:#c9a46a; color-scheme:dark }}
body {{ background:var(--bg); color:var(--ink); font:16px/1.5 var(--body);
  padding-left:max(16px,env(safe-area-inset-left,0px)); padding-right:max(16px,env(safe-area-inset-right,0px)); }}
main {{ max-width:1100px; margin:0 auto; padding-block:24px 48px; display:grid; gap:18px; }}
h1 {{ margin:0; font-size:1.8rem; }} p {{ margin:0; color:var(--ink-2); max-width:78ch; }}
figure {{ margin:0; background:var(--sheet); border:1px solid var(--rule); border-radius:4px; padding:10px; overflow-x:auto; }}
svg {{ width:100%; min-width:680px; height:auto; display:block; }}
svg .lab {{ font:13px var(--body); fill:var(--ink); }} svg .num {{ font:12px var(--mono); fill:var(--ink-2); }}
svg .sp {{ font:600 12px var(--mono); fill:var(--ink-2); }}
.two {{ display:grid; grid-template-columns:1fr 1fr; gap:18px; }} @media (max-width:820px) {{ .two {{ grid-template-columns:1fr; }} }}
.tw {{ overflow-x:auto; background:var(--sheet); border:1px solid var(--rule); border-radius:4px; }}
table {{ border-collapse:collapse; width:100%; font-size:.92rem; }} th,td {{ padding:7px 10px; border-bottom:1px solid var(--rule); text-align:left; }}
th {{ font-size:.75rem; text-transform:uppercase; letter-spacing:.06em; color:var(--ink-2); }}
td.n {{ font-family:var(--mono); text-align:right; white-space:nowrap; }} tr:last-child td {{ border-bottom:0; }}
code {{ font:.85em var(--mono); }}
</style>
<main>
  <h1>Autotune missions</h1>
  <p>Six full-length transects ({summ['lines'][0]['length_m']:.1f} m) in the {summ['area_across_m']:.0f} m-wide area from <code>{Path(summ['source']).name}</code>, flown far side first and closing on the shore-side edge: spacings 25, 20, 15, 10, 5 m. Turns run along the short edges. Grey ends are the 20 m zones held at 4 m depth; the card for each line runs in the blue middle.</p>
  <figure>{''.join(svg)}</figure>
  <div class="two">
    <div class="tw"><table><tr><th>Speed</th><th>Path</th><th>Time</th><th>Card window</th><th>File</th></tr>{rows}</table></div>
    <div class="tw"><table><tr><th>Line</th><th>From shore edge</th><th>To next</th><th>Card</th></tr>{cards}</table></div>
  </div>
  <p>Speed is set through the mission's cruise speed. Check the boat's <code>WP_SPEED</code> after loading each mission in Cockpit.</p>
</main>
"""
    Path(path).write_text(html)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--in", dest="inp", required=True, type=Path)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.8, 1.0, 1.2])
    args = ap.parse_args(argv)
    base = load_cmp(args.inp)
    start = base["lead_in"][-1]["coordinates"] if base["lead_in"] else None
    fr, lines, width = transects(base["polygon"], start_near=start)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    made = [write_cmp(base, fr, lines, v, args.out_dir / (f"autotune_v{v:.1f}".replace(".", "p") + ".cmp"))
            for v in args.speeds]
    summ = summary(base, fr, lines, width) | {"missions": made, "source": str(args.inp)}
    (args.out_dir / "summary.json").write_text(json.dumps(summ, indent=1))
    write_preview(base, fr, lines, summ, args.out_dir / "preview.html")
    for m in made:
        print(f"{m['path']}: {m['length_m']} m, {m['duration_min']} min at {m['speed']} m/s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
