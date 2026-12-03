#!/usr/bin/env python3
"""Fit the simulator to an autotune test day ("autotune").

Cuts the calibration cards out of the fish's log (NVAL CAL_* markers),
replays each card's logged wing commands and boat motion through the
physics (towsim/servo_replay.py, no SITL), and adjusts the uncertain
model values until the predicted depth, pitch and roll match what the fish
logged. Straight-line cards only; the hairpins are kept out of the fit and
used afterwards to judge it.

Field logs:
    python3 analysis/autotune_fit.py --fish-log fish.BIN --boat-log boat.BIN \
        --geometry asbuilt --tether 20 --out runs/autotune/fit
A simulator rehearsal (fish = its SITL log, boat = its mission):
    python3 analysis/autotune_fit.py --rehearsal runs/sw_AT_v1p0 --out ...
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

from towsim.servo_replay import Servos, replay  # noqa: E402

# name, how it is applied, start, lower, upper, residual scale for the step
# ("scale": multiply the config value; "set": replace it; "add": add to it;
#  "obs": not physics -- added to the predicted pitch, the flight
#  controller's mounting/level offset).
PARAMS = [
    ("body.axial_cda", "scale", 1.0, 0.5, 2.0),
    # Bench, 2 Dec: 0.090 deg/us on both wings, so only a small trim.
    ("wings.deflection_per_us", "scale", 1.0, 0.9, 1.1),
    ("foil.stall_alpha", "set", 12.0, 9.0, 16.0),
    ("cable.cd_normal", "set", 1.2, 1.0, 1.8),
    ("buoyancy.extra_volume", "set", 0.0, -150.0, 150.0),
    # CG height. Open-loop servo replay cannot go much higher: the replayed
    # wings do not correct roll, so a model CG above its CB rolls over and
    # the fit has nothing smooth to follow. (The 2 Dec hang test read 50 mm
    # above the housing axis, the components about -10 mm; settling that
    # needs a re-test, or a replay that holds roll, or the closed-loop pass.)
    ("cg.x_mm", "add", 0.0, -15.0, 15.0),
    ("added_mass.scale", "set", 1.0, 0.6, 1.5),
    # Accelerometers calibrated level on 2 Dec (it read -5.2 deg before).
    ("pitch_offset_deg", "obs", 0.0, -2.0, 2.0),
]
SIGMA = {"depth": 0.05, "pitch": 0.5, "roll": 1.5}     # m, deg, deg per sample
SAMPLE_HZ = 2.0


# --------------------------------------------------------------------------
# Segments from the fish's log
# --------------------------------------------------------------------------
def _series(nval, name):
    t = np.array([t for t, n in zip(nval["t"], nval["Name"]) if n == name])
    v = np.array([v for v, n in zip(nval["Value"], nval["Name"]) if n == name])
    return t, v


def card_segments(fish, max_s=60.0):
    """[{card, leg, t0, t1}] in the fish log's own time, one per card run,
    from the first phase after the opening seek to where the card ended."""
    from towsim.extension_bridge import import_extension
    main = import_extension()
    codes = {v: k for k, v in main.CAL_CARD_CODES.items()}
    nval = fish["NVAL"]
    ts, st = _series(nval, "CAL_ST")
    ti, ci = _series(nval, "CAL_ID")
    tp, ph = _series(nval, "CAL_PH")
    tl, lg = _series(nval, "CAL_LEG")
    segs, i = [], 0
    while i < len(ts):
        if st[i] != main.CAL_STATE_CODES["card"]:
            i += 1
            continue
        j = i
        while j < len(ts) and st[j] in (main.CAL_STATE_CODES["card"], main.CAL_STATE_CODES["paused"]):
            j += 1
        t0, t1 = ts[i], ts[min(j, len(ts) - 1)]
        card = codes.get(int(np.interp(t0 + 0.5, ti, ci)) if len(ti) else 0)
        # Skip the opening seek: start at the first phase index >= 1.
        k = np.flatnonzero((tp >= t0) & (tp <= t1) & (ph >= 1))
        if len(k):
            t0 = tp[k[0]]
        if card and t1 - t0 > 10.0:
            segs.append({"card": card, "leg": int(round(np.interp(t0, tl, lg))) if len(tl) else None,
                         "t0": float(t0), "t1": float(min(t1, t0 + max_s))})
        i = j
    return segs


# --------------------------------------------------------------------------
# Model evaluation
# --------------------------------------------------------------------------
def overrides_for(base: dict, base_cfg: dict, x) -> tuple[dict, float]:
    ov = dict(base)
    off = 0.0
    for (name, kind, *_), v in zip(PARAMS, x):
        if kind == "obs":
            off = float(v)
        elif kind == "scale":
            ov[name] = base_cfg[name] * float(v)
        elif kind == "add":
            ov[name] = base_cfg[name] + float(v)
        else:
            ov[name] = float(v)
    return ov, off


def _predict(args):
    ov, off, seg, track, servos, logged, settle_s, dt = args
    r = replay(ov, track, servos, seg["t0b"], seg["t1b"], init_depth=seg["depth0"], settle_s=settle_s,
               dt=dt, sample_s=1.0 / SAMPLE_HZ)
    if r.get("diverged") or len(r["t"]) < 2:
        n = len(logged["t"])
        return np.full(3 * n, 50.0)
    out = []
    for key in ("depth", "pitch", "roll"):
        pred = np.interp(logged["t"], r["t"], r[key]) + (off if key == "pitch" else 0.0)
        out.append((pred - logged[key]) / SIGMA[key])
    return np.concatenate(out)


class Problem:
    def __init__(self, base_ov, base_cfg, segs, track, servos, logged, settle_s, dt, workers, free):
        self.base_ov, self.base_cfg = base_ov, base_cfg
        self.segs, self.track, self.servos, self.logged = segs, track, servos, logged
        self.settle_s, self.dt, self.workers = settle_s, dt, workers
        self.free = free                      # indices of PARAMS being fitted
        self.x_fixed = np.array([p[2] for p in PARAMS], dtype=float)
        self.calls = 0

    def full(self, xf):
        x = self.x_fixed.copy()
        x[self.free] = xf
        return x

    def residuals(self, xf):
        self.calls += 1
        ov, off = overrides_for(self.base_ov, self.base_cfg, self.full(xf))
        jobs = [(ov, off, s, self.track, self.servos, self.logged[i], self.settle_s, self.dt)
                for i, s in enumerate(self.segs)]
        if self.workers > 1:
            with ProcessPoolExecutor(self.workers) as ex:
                parts = list(ex.map(_predict, jobs))
        else:
            parts = [_predict(j) for j in jobs]
        return np.concatenate(parts)


def fit(problem, max_nfev=40):
    from scipy.optimize import least_squares
    x0 = problem.x_fixed[problem.free]
    lo = np.array([PARAMS[i][3] for i in problem.free])
    hi = np.array([PARAMS[i][4] for i in problem.free])
    scale = np.maximum(np.abs(hi - lo) / 4.0, 1e-3)
    r0 = problem.residuals(x0)
    res = least_squares(problem.residuals, x0, bounds=(lo, hi), x_scale=scale, diff_step=0.02,
                        max_nfev=max_nfev, method="trf")
    # 1-sigma from the Jacobian, scaled by the residual variance.
    J = res.jac
    dof = max(1, len(res.fun) - len(x0))
    s2 = float(res.fun @ res.fun) / dof
    try:
        cov = np.linalg.inv(J.T @ J) * s2
        sig = np.sqrt(np.clip(np.diag(cov), 0, None))
    except np.linalg.LinAlgError:
        sig = np.full(len(x0), np.nan)
    return {"x": res.x, "sigma": sig, "cost0": float(0.5 * r0 @ r0), "cost": float(res.cost),
            "rms0": float(np.sqrt(np.mean(r0 ** 2))), "rms": float(np.sqrt(np.mean(res.fun ** 2))),
            "nfev": int(res.nfev), "status": int(res.status)}


# --------------------------------------------------------------------------
# Inputs: field logs or a simulator rehearsal
# --------------------------------------------------------------------------
def _fish_fields():
    return {"NVAL": ["Name", "Value"], "RCOU": ["C5", "C6"], "CTUN": ["Alt"],
            "ATT": ["Roll", "Pitch", "Yaw"], "RTC": ["Epoch"]}


def inputs_rehearsal(run: Path, max_seg_s):
    """Fish = the run's SITL log; boat = its mission track; time base = the
    sim clock (SITL log seconds), aligned to the truth's servo record."""
    import csv
    from towsim.boat_track import load_track, parse_time, track_from_waypoints
    from towsim.logs import load_boat, read_bin, utc_offset
    sys.path.insert(0, str(SIM.parent / "tools"))
    from autotune_supervisor import load_lines
    meta = json.loads((run / "meta.json").read_text())
    a = meta["args"]
    fish = read_bin(run / "sitl.BIN", _fish_fields())
    rows = [r for r in csv.DictReader(open(run / "truth.csv"))]
    t_sim = np.array([float(r["t_sim"]) for r in rows])
    t_boat = np.array([float(r["t_boat"]) for r in rows])
    # Align the SITL log clock to t_sim by the servo record (RCOU vs truth servo5).
    rc_t = np.asarray(fish["RCOU"]["t"])
    rc5 = np.asarray(fish["RCOU"]["C5"], dtype=float)
    s5 = np.array([float(r["servo5"]) for r in rows])
    best, lag_best = None, 0.0
    for lag in np.arange(-2.0, 2.01, 0.05):
        e = np.interp(t_sim, rc_t + lag, rc5) - s5
        v = float(np.mean(e[s5 > 0] ** 2)) if (s5 > 0).any() else 1e9
        if best is None or v < best:
            best, lag_best = v, lag
    to_boat = lambda tl: np.interp(tl + lag_best, t_sim, t_boat)  # noqa: E731
    off = utc_offset(load_boat())
    ts = parse_time(a["start"], off)
    mission = Path(a["mission"]) if Path(a["mission"]).is_absolute() else SIM / a["mission"]
    lines = load_lines(mission.parent / "summary.json")
    real = load_track(ts, 0.1)
    speed = float(a["mission_speed"])
    warm = float(a["warmup"])
    track = track_from_waypoints(real, ts - warm - 5, [p for l in lines for p in l], speed,
                                 run_in_m=(warm + 5) * speed + 60.0)
    return fish, to_boat, track, meta, max_seg_s


def inputs_field(fish_log: Path, boat_log: Path, max_seg_s):
    from towsim import logs
    from towsim.boat_track import load_track
    logs.BOAT_BIN = boat_log.resolve()
    logs.FISH_BIN = fish_log.resolve()
    fish = logs.read_bin(fish_log, _fish_fields())
    boat = logs.load_boat()
    off = logs.fish_to_boat_offset(boat, fish)
    to_boat = lambda tl: np.asarray(tl) + off  # noqa: E731
    g = boat["GPS"]
    track = load_track(float(np.median(g["t"])), 0.1, motion=True)
    return fish, to_boat, track, {"args": {}}, max_seg_s


def build(fish, to_boat, track, max_seg_s, settle_s):
    segs = card_segments(fish, max_seg_s)
    rc_t = to_boat(np.asarray(fish["RCOU"]["t"]))
    servos = Servos(rc_t, np.asarray(fish["RCOU"]["C5"], float), np.asarray(fish["RCOU"]["C6"], float))
    ct = to_boat(np.asarray(fish["CTUN"]["t"]))
    depth = -np.asarray(fish["CTUN"]["Alt"], float)
    at = to_boat(np.asarray(fish["ATT"]["t"]))
    roll, pitch = np.asarray(fish["ATT"]["Roll"], float), np.asarray(fish["ATT"]["Pitch"], float)
    logged = []
    for s in segs:
        s["t0b"], s["t1b"] = float(to_boat(s["t0"])), float(to_boat(s["t1"]))
        s["depth0"] = float(np.interp(s["t0b"] - settle_s, ct, depth))
        tt = np.arange(s["t0b"], s["t1b"], 1.0 / SAMPLE_HZ)
        logged.append({"t": tt, "depth": np.interp(tt, ct, depth), "pitch": np.interp(tt, at, pitch),
                       "roll": np.interp(tt, at, roll)})
    return segs, servos, logged


def base_config(geometry: str, tether: float, link_m: float = 2.0):
    """Overrides for the vehicle as built, and the config values the
    'scale'/'add' parameters act on."""
    from towsim.fish import TowfishPhysics
    from towsim.frames import Config
    # 2 m links and 20 ms steps replay identically to 1 m / 2.5 ms (checked
    # on a 25 m hold: same depth and pitch to the millimetre and 0.01 deg)
    # and run ~14x faster, which is what makes the fit affordable.
    ov = {"cable.length": float(tether), "cable.segments": max(4, int(round(tether / link_m))),
          "cable.model": "inextensible"}
    if geometry in ("spine", "asbuilt"):
        import analysis.sweep as sw
        sets, _ = sw._asbuilt_sets(sw.ASBUILT_3DEC) if geometry == "asbuilt" else sw._compact_sets("spine", arm=668, k=1.0)
        for i in range(0, len(sets), 2):
            k, v = sets[i + 1].split("=", 1)
            try:
                ov[k] = json.loads(v)
            except ValueError:
                ov[k] = v
    cfg = Config(overrides=ov)
    phys = TowfishPhysics(cfg)
    base = {"body.axial_cda": float(cfg["body.axial_cda"]),
            "wings.deflection_per_us": float(cfg["wings.deflection_per_us"]),
            "cg.x_mm": float(phys.cg_mm[0])}
    ov.setdefault("cg.x_mm", base["cg.x_mm"])
    return ov, base


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rehearsal", type=Path, help="a simulator autotune run directory")
    ap.add_argument("--fish-log", type=Path)
    ap.add_argument("--boat-log", type=Path)
    ap.add_argument("--geometry", choices=["asbuilt", "spine", "default"], default="asbuilt")
    ap.add_argument("--tether", type=float, default=20.0)
    ap.add_argument("--free", nargs="*", help="parameter names to fit (default: all)")
    ap.add_argument("--max-seg-s", type=float, default=40.0)
    ap.add_argument("--settle-s", type=float, default=15.0)
    ap.add_argument("--dt", type=float, default=0.02)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--max-nfev", type=int, default=40)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    if args.rehearsal:
        fish, to_boat, track, meta, _ = inputs_rehearsal(args.rehearsal, args.max_seg_s)
    elif args.fish_log and args.boat_log:
        fish, to_boat, track, meta, _ = inputs_field(args.fish_log, args.boat_log, args.max_seg_s)
    else:
        raise SystemExit("give --rehearsal, or --fish-log and --boat-log")
    segs, servos, logged = build(fish, to_boat, track, args.max_seg_s, args.settle_s)
    print(f"{len(segs)} card segments:", ", ".join(f"{s['leg']}:{s['card']}" for s in segs))
    if not segs:
        raise SystemExit("no calibration cards in the fish log (no CAL_* markers)")
    base_ov, base_cfg = base_config(args.geometry, args.tether)
    names = [p[0] for p in PARAMS]
    free = [names.index(n) for n in (args.free or names)]
    prob = Problem(base_ov, base_cfg, segs, track, servos, logged, args.settle_s, args.dt, args.workers, free)
    res = fit(prob, args.max_nfev)
    out = {"segments": [{k: s[k] for k in ("card", "leg", "t0b", "t1b")} for s in segs],
           "params": {names[i]: {"value": round(float(v), 4), "sigma": round(float(sg), 4),
                                 "kind": PARAMS[i][1], "start": PARAMS[i][2]}
                      for i, v, sg in zip(free, res["x"], res["sigma"])},
           "rms_before": round(res["rms0"], 3), "rms_after": round(res["rms"], 3),
           "evaluations": res["nfev"], "status": res["status"]}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "fit.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out["params"], indent=1))
    print(f"normalised residual rms {out['rms_before']} -> {out['rms_after']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
