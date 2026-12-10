#!/usr/bin/env python3
"""How much does a boat-to-fish acoustic range improve the towfish position
estimate? Two modes.

Simulator (``--run``): replay the extension's estimator
(app/towed_position.py) at 5 Hz over a simulator run that logged its cable
(the top node is the boat's tow point). Score it against the true fish
position, split into along-range and cross-range error, in straights and
turns. Then add a simulated range (and optionally a bearing) and score
again.

    python3 Simulator/analysis/range_aiding.py --run sw_C4_C1_cablefull

Field (``--range-log``): summarise the extension's acoustic_range_*.csv
logs: measured slant range minus the model's predicted one, overall and in
straights, turns and slack.

    python3 Simulator/analysis/range_aiding.py --range-log /path/acoustic_range_*.csv

The simulator result (C1 model on the 4 Dec track, 20 m tether): the
model's error is >90% cross-range, which a single range cannot see, so
range alone improves the estimate only ~5% rms. Range plus a 1 deg bearing
would bring it to ~0.3 m rms.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "app"))
import towed_position as tp  # noqa: E402

RUNS = ROOT / "Simulator" / "runs"
TURN_RATE_DEG_S = 3.0        # boat turn rate (5 s mean) above which a sample is "turning"


def _col(rows, k):
    return np.array([float(r[k]) if r.get(k) not in ("", None) else np.nan for r in rows])


def replay(run, tether_m):
    T = list(csv.DictReader(open(RUNS / run / "truth.csv")))
    C = list(csv.DictReader(open(RUNS / run / "cable.csv")))
    t = _col(T, "t_sim")
    fn, fe, fd, yaw = _col(T, "north"), _col(T, "east"), _col(T, "depth"), _col(T, "yaw")
    if np.nanmax(np.abs(yaw)) < 7:
        yaw = np.degrees(yaw)
    bn, be = _col(C, "n0"), _col(C, "e0")
    dt = np.gradient(t)
    vn, ve = np.gradient(bn) / dt, np.gradient(be) / dt
    spd = np.hypot(vn, ve)
    crs = np.degrees(np.arctan2(ve, vn)) % 360
    rate = np.degrees(np.gradient(np.unwrap(np.radians(crs))) / dt)
    est = tp.TowedPositionEstimator(tether_m, method="drag")
    step = max(1, int(round(0.2 / np.median(dt))))
    I = np.arange(0, len(t), step)
    en, ee = [], []
    for i in I:
        est.update_ne(t[i], bn[i], be[i], float(crs[i]), float(spd[i]), float(fd[i]), float(yaw[i] % 360))
        en.append(est.fish[0])
        ee.append(est.fish[1])
    turning = np.abs(np.convolve(rate[I], np.ones(25) / 25, "same")) > TURN_RATE_DEG_S
    ok = (spd[I] > 0.3) & (t[I] > t[I][0] + 60)
    return dict(bn=bn[I], be=be[I], tn=fn[I], te=fe[I], td=fd[I],
                en=np.array(en), ee=np.array(ee), turning=turning, ok=ok)


def row(name, m, e):
    e = e[m]
    return (f"  {name:34s} rms {np.sqrt(np.mean(e ** 2)):5.2f}  median {np.median(e):5.2f}  "
            f"p95 {np.percentile(e, 95):5.2f}  max {e.max():5.2f}")


def sim(a):
    r = replay(a.run, a.tether)
    rng = np.random.default_rng(a.seed)
    bn, be, tn, te, td, en, ee = (r[k] for k in ("bn", "be", "tn", "te", "td", "en", "ee"))
    ok, turn = r["ok"], r["turning"]
    groups = (("all", ok), ("straight", ok & ~turn), ("turning", ok & turn))
    ux, uy = tn - bn, te - be
    L = np.hypot(ux, uy)
    ux, uy = ux / L, uy / L
    dn, de = en - tn, ee - te
    err = np.hypot(dn, de)
    along, cross = np.abs(dn * ux + de * uy), np.abs(-dn * uy + de * ux)
    print(f"{a.run}: {ok.sum()} samples at 5 Hz, {np.mean(turn[ok]):.0%} turning; tether {a.tether} m")
    print("model alone")
    for lab, m in groups:
        print(row(lab, m, err))
    print(row("all: along-range part", ok, along))
    print(row("all: cross-range part", ok, cross))

    dz = td - a.boat_depth
    true_R = np.sqrt(L ** 2 + dz ** 2)
    Rm = true_R * (1 + a.c_error) + rng.normal(0, a.range_sigma, len(L))
    h = np.sqrt(np.maximum(Rm ** 2 - dz ** 2, 0))
    vx, vy = en - bn, ee - be
    Lm = np.hypot(vx, vy)
    cn, ce = bn + vx / Lm * h, be + vy / Lm * h
    e2 = np.hypot(cn - tn, ce - te)
    print(f"+ range (sigma {a.range_sigma} m, sound-speed error {a.c_error * 100:.1f}%), model bearing kept")
    for lab, m in groups:
        print(row(lab, m, e2))

    if a.bearing_sigma:
        true_b = np.arctan2(te - be, tn - bn)
        b = true_b + np.radians(rng.normal(0, a.bearing_sigma, len(L)))
        mb = np.arctan2(ee - be, en - bn)
        w = a.model_cross_sigma ** 2 / (a.model_cross_sigma ** 2 + (L * math.radians(a.bearing_sigma)) ** 2)
        bb = mb + w * np.angle(np.exp(1j * (b - mb)))
        e3 = np.hypot(bn + h * np.cos(bb) - tn, be + h * np.sin(bb) - te)
        print(f"+ range + bearing (sigma {a.bearing_sigma} deg), blended with the model")
        for lab, m in groups:
            print(row(lab, m, e3))


def field(paths):
    rows = []
    for p in paths:
        rows += list(csv.DictReader(open(p)))
    field_rows = [r for r in rows if r.get("label") == "field"]
    n = len(field_rows)
    if not n:
        print("no field rows")
        return
    got = [r for r in field_rows if r["result"] == "range"]
    print(f"{n} pings, {len(got)} ranges ({len(got) / n:.0%}), "
          f"sound speed from temperature in {sum(r['c_source'] == 'temperature' for r in got)}")
    res = [r for r in got if r.get("residual_m")]

    def summ(name, sel):
        x = np.array([float(r["residual_m"]) for r in sel])
        if not len(x):
            print(f"  {name:10s} none")
            return
        print(f"  {name:10s} n {len(x):5d}  mean {x.mean():+.3f} m  sd {x.std():.3f}  "
              f"median {np.median(x):+.3f}  p5 {np.percentile(x, 5):+.3f}  p95 {np.percentile(x, 95):+.3f}")

    print("measured slant range minus model prediction:")
    summ("all", res)
    summ("straight", [r for r in res if r.get("turning") in ("False", "") and r.get("slack") in ("False", "")])
    summ("turning", [r for r in res if r.get("turning") == "True"])
    summ("slack", [r for r in res if r.get("slack") == "True"])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", help="simulator run with truth.csv and cable.csv")
    ap.add_argument("--tether", type=float, default=20.0)
    ap.add_argument("--range-sigma", type=float, default=0.10, help="m")
    ap.add_argument("--c-error", type=float, default=0.003, help="fractional sound-speed error")
    ap.add_argument("--bearing-sigma", type=float, default=0.0, help="deg; 0 = no bearing")
    ap.add_argument("--model-cross-sigma", type=float, default=1.6, help="m, for the bearing blend")
    ap.add_argument("--boat-depth", type=float, default=0.2, help="boat transducer depth, m")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--range-log", nargs="+", help="the extension's acoustic_range_*.csv")
    a = ap.parse_args(argv)
    if a.range_log:
        field(a.range_log)
    elif a.run:
        sim(a)
    else:
        ap.error("give --run or --range-log")


if __name__ == "__main__":
    main()
