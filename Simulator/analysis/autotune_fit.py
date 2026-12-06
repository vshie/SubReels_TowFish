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
    # 4 Dec: every field fit wanted ~2.2 (unfaired, possibly strumming tether).
    ("cable.cd_normal", "set", None, 1.0, 3.0),
    ("buoyancy.extra_volume", "set", 0.0, -150.0, 150.0),
    # CG height. Open-loop servo replay cannot go much higher: the replayed
    # wings do not correct roll, so a model CG above its CB rolls over and
    # the fit has nothing smooth to follow. (The 2 Dec hang test read 50 mm
    # above the housing axis, the components about -10 mm; settling that
    # needs a re-test, or a replay that holds roll, or the closed-loop pass.)
    ("cg.x_mm", "add", 0.0, -15.0, 15.0),
    # CG along the spine (fore-aft balance), mm. Opt-in: the 4 Dec slack rise
    # (fish nose-up, model nose-down) and the observed float trim point here.
    ("cg.y_mm", "add", 0.0, -25.0, 25.0),
    ("added_mass.scale", "set", 1.0, 0.6, 1.5),
    # Accelerometers calibrated level on 2 Dec (it read -5.2 deg before).
    ("pitch_offset_deg", "obs", 0.0, -2.0, 2.0),
    # ---- calibration study (4 Dec): opt-in with --free; start None = the
    # configured value.
    # Water current, constant over the run (m/s north / east). The logs give
    # only the boat's speed over ground; the lines alternate direction, which
    # is what separates a current from drag.
    ("current_n", "current", 0.0, -0.4, 0.4),
    ("current_e", "current", 0.0, -0.4, 0.4),
    ("cable.wet_weight", "set", None, -0.015, 0.05),
    ("cable.cd_tangent", "set", None, 0.005, 0.1),
    ("cable.boat_attach_height", "set", 0.1, 0.0, 0.6),
    ("water.density", "set", None, 998.0, 1030.0),
    # Tow point (rigid, the soft shackle) moved in the body frame, mm:
    # x = height, y = along the spine.
    ("tow_point.x_mm", "tow", 0.0, -20.0, 20.0),
    ("tow_point.y_mm", "tow", 0.0, -20.0, 20.0),
    ("wings.incidence", "add", 0.0, -2.0, 2.0),
    ("foil.ar_wing", "set", None, 2.5, 6.0),
    # Observation offsets: compass (declination, mounting) and depth sensor.
    # Drag across the body and foils (what resists rising or sinking with no
    # tow): every body element's cross-flow Cd and the foils' flat-plate Cd
    # at 90 deg, scaled together. Best seen when the tether is slack.
    ("cross_drag_scale", "xdrag", 1.0, 0.3, 2.5),
    ("yaw_offset_deg", "obs_yaw", 0.0, -25.0, 25.0),
    ("depth_offset_m", "obs_depth", 0.0, -0.3, 0.3),
]
#: What a fit frees when --free isn't given: the original eight.
DEFAULT_FREE = ["body.axial_cda", "wings.deflection_per_us", "foil.stall_alpha", "cable.cd_normal",
                "buoyancy.extra_volume", "cg.x_mm", "added_mass.scale", "pitch_offset_deg"]
SIGMA = {"depth": 0.05, "pitch": 0.5, "roll": 1.5, "yaw": 3.0}     # m, deg, deg per sample
#: Pressure port relative to the CG, body axes (m forward, right, down). Set
#: with --sensor-pos once measured; zero = the sim's CG depth as before.
SENSOR_POS = (0.0, 0.0, 0.0)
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
    """Config overrides for parameter vector `x`, and the pitch offset.

    The other observation offsets travel in ``ov["_obs"]`` and the boat
    attach height in ``ov["cable.boat_attach_height"]``; _predict takes both
    out before the physics sees the overrides."""
    ov = dict(base)
    off = 0.0
    obs = {"yaw": 0.0, "depth": 0.0}
    cur = list(base.get("water.current_ned", base_cfg.get("water.current_ned", [0.0, 0.0, 0.0])))
    tow = list(base.get("tow_point.pos", base_cfg.get("tow_point.pos", [0.0, 0.0, 0.0])))
    moved = set()
    for (name, kind, *_), v in zip(PARAMS, x):
        if kind == "obs":
            off = float(v)
        elif kind == "obs_yaw":
            obs["yaw"] = float(v)
        elif kind == "obs_depth":
            obs["depth"] = float(v)
        elif kind == "xdrag":
            if float(v) != 1.0:
                ov["body.elements"] = [dict(e, cd_cross=float(e["cd_cross"]) * float(v))
                                       for e in base.get("body.elements", base_cfg["body.elements"])]
                ov["foil.flat_plate_cd90"] = base_cfg["foil.flat_plate_cd90"] * float(v)
        elif kind == "current":
            if float(v) != 0.0:
                cur[0 if name.endswith("_n") else 1] += float(v)
                moved.add("cur")
        elif kind == "tow":
            if float(v) != 0.0:
                tow[0 if name.endswith("x_mm") else 1] += float(v)
                moved.add("tow")
        elif kind == "scale":
            ov[name] = base_cfg[name] * float(v)
        elif kind == "add":
            ov[name] = base_cfg[name] + float(v)
        else:
            ov[name] = float(v)
    if "cur" in moved:
        ov["water.current_ned"] = cur
    if "tow" in moved:
        ov["tow_point.pos"] = tow
    ov["_obs"] = obs
    return ov, off


def sensor_depth(depth, roll_deg, pitch_deg, sensor=None):
    """Depth of the pressure port given the CG's depth and attitude."""
    x, y, z = sensor if sensor is not None else SENSOR_POS
    if not (x or y or z):
        return depth
    r, p = np.radians(roll_deg), np.radians(pitch_deg)
    return depth - np.sin(p) * x + np.sin(r) * np.cos(p) * y + np.cos(r) * np.cos(p) * z


def wrap180(a):
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def _predict(args):
    ov, off, seg, track, servos, logged, settle_s, dt = args[:8]
    sensor = args[8] if len(args) > 8 else None
    ov = dict(ov)
    obs = ov.pop("_obs", {"yaw": 0.0, "depth": 0.0})
    attach = ov.pop("cable.boat_attach_height", None)
    track = seg.get("track", track)
    if attach is not None and abs(float(attach) - track.attach_height) > 1e-9:
        import dataclasses
        track = dataclasses.replace(track, attach_height=float(attach))
    keys = seg.get("obs", ("depth", "pitch", "roll"))
    r = replay(ov, track, servos, seg["t0b"], seg["t1b"], init_depth=seg["depth0"], settle_s=seg.get("settle", settle_s),
               dt=dt, sample_s=1.0 / SAMPLE_HZ)
    if r.get("diverged") or len(r["t"]) < 2:
        n = len(logged["t"])
        return np.full(len(keys) * n, 50.0)
    out = []
    for key in keys:
        if key == "yaw":
            yaw = np.degrees(np.unwrap(np.radians(r["yaw"])))
            pred = np.interp(logged["t"], r["t"], yaw) + obs["yaw"]
            out.append(wrap180(pred - logged["yaw"]) / SIGMA["yaw"])
            continue
        pred = np.interp(logged["t"], r["t"], r[key])
        if key == "depth":
            pred = sensor_depth(pred, np.interp(logged["t"], r["t"], r["roll"]),
                                np.interp(logged["t"], r["t"], r["pitch"]), sensor) + obs["depth"]
        elif key == "pitch":
            pred = pred + off
        out.append((pred - logged[key]) / SIGMA[key])
    return np.concatenate(out)


class Problem:
    def __init__(self, base_ov, base_cfg, segs, track, servos, logged, settle_s, dt, workers, free):
        self.base_ov, self.base_cfg = base_ov, base_cfg
        self.segs, self.track, self.servos, self.logged = segs, track, servos, logged
        self.settle_s, self.dt, self.workers = settle_s, dt, workers
        self.free = free                      # indices of PARAMS being fitted
        self.x_fixed = start_vector(base_cfg)
        self.sensor = SENSOR_POS
        self.calls = 0

    def full(self, xf):
        x = self.x_fixed.copy()
        x[self.free] = xf
        return x

    def _jobs(self, xf):
        ov, off = overrides_for(self.base_ov, self.base_cfg, self.full(xf))
        return [(ov, off, s, self.track, self.servos, self.logged[i], self.settle_s, self.dt, self.sensor)
                for i, s in enumerate(self.segs)]

    def _map(self, jobs):
        if self.workers <= 1:
            return [_predict(j) for j in jobs]
        if getattr(self, "_pool", None) is None:
            self._pool = ProcessPoolExecutor(self.workers)
        return list(self._pool.map(_predict, jobs))

    def close(self):
        if getattr(self, "_pool", None) is not None:
            self._pool.shutdown()
            self._pool = None

    def residuals(self, xf):
        self.calls += 1
        return np.concatenate(self._map(self._jobs(xf)))

    def jacobian(self, xf, rel_step=0.02):
        """Forward differences, every (parameter, segment) replay at once: a
        step of 2 % of each parameter's range, away from its nearer bound."""
        xf = np.asarray(xf, float)
        steps, jobs = [], self._jobs(xf)
        for k, i in enumerate(self.free):
            lo, hi = PARAMS[i][3], PARAMS[i][4]
            h = rel_step * (hi - lo)
            if xf[k] + h > hi:
                h = -h
            xk = xf.copy()
            xk[k] += h
            steps.append(h)
            jobs += self._jobs(xk)
        parts = self._map(jobs)
        n = len(self.segs)
        r0 = np.concatenate(parts[:n])
        cols = [(np.concatenate(parts[n * (k + 1):n * (k + 2)]) - r0) / h for k, h in enumerate(steps)]
        return np.column_stack(cols) if cols else np.zeros((len(r0), 0))


def start_vector(base_cfg: dict) -> np.ndarray:
    """Each parameter's starting value: as declared, or (None) the configured
    value the vehicle is built with."""
    return np.array([base_cfg.get(name, 0.0) if start is None else start
                     for name, _, start, *_ in PARAMS], dtype=float)


def identifiability(J, names):
    """Correlations and singular values of a Jacobian whose columns are in
    the fit's own scaling: which parameters, and which combinations, the
    data pins down."""
    J = np.asarray(J, float)
    sens = np.linalg.norm(J, axis=0)
    sv = np.linalg.svd(J / np.where(sens > 0, sens, 1.0), compute_uv=False) if J.size else np.array([])
    try:
        cov = np.linalg.pinv(J.T @ J)
        d = np.sqrt(np.clip(np.diag(cov), 1e-300, None))
        corr = cov / np.outer(d, d)
    except np.linalg.LinAlgError:
        corr = np.full((len(names), len(names)), np.nan)
    pairs = sorted(((abs(corr[i, j]), names[i], names[j], round(float(corr[i, j]), 3))
                    for i in range(len(names)) for j in range(i + 1, len(names))), reverse=True)
    return {"sensitivity": {n: round(float(v), 3) for n, v in zip(names, sens)},
            "singular_values": [round(float(v), 4) for v in sv],
            "condition": round(float(sv[0] / sv[-1]), 1) if len(sv) and sv[-1] > 0 else None,
            "correlated_pairs": [{"a": a, "b": b, "r": r} for _, a, b, r in pairs if abs(r) >= 0.8]}


def fit(problem, max_nfev=40):
    from scipy.optimize import least_squares
    x0 = problem.x_fixed[problem.free]
    lo = np.array([PARAMS[i][3] for i in problem.free])
    hi = np.array([PARAMS[i][4] for i in problem.free])
    x0 = np.clip(x0, lo, hi)
    scale = np.maximum(np.abs(hi - lo) / 4.0, 1e-3)
    r0 = problem.residuals(x0)
    try:
        res = least_squares(problem.residuals, x0, jac=problem.jacobian, bounds=(lo, hi), x_scale=scale,
                            max_nfev=max_nfev, method="trf")
    finally:
        problem.close()
    # 1-sigma from the Jacobian, scaled by the residual variance.
    J = res.jac
    dof = max(1, len(res.fun) - len(x0))
    s2 = float(res.fun @ res.fun) / dof
    try:
        cov = np.linalg.inv(J.T @ J) * s2
        sig = np.sqrt(np.clip(np.diag(cov), 0, None))
    except np.linalg.LinAlgError:
        sig = np.full(len(x0), np.nan)
    names = [PARAMS[i][0] for i in problem.free]
    ident = identifiability(J * scale, names)
    at_bound = [n for n, v, a, b in zip(names, res.x, lo, hi) if min(v - a, b - v) <= 0.01 * (b - a)]
    n = len(res.fun)
    return {"x": res.x, "sigma": sig, "cost0": float(0.5 * r0 @ r0), "cost": float(res.cost),
            "rms0": float(np.sqrt(np.mean(r0 ** 2))), "rms": float(np.sqrt(np.mean(res.fun ** 2))),
            "nfev": int(res.nfev), "status": int(res.status), "identifiability": ident,
            "at_bound": at_bound, "n_residuals": n,
            # Bayesian information criterion with the residuals already in
            # sigma units: chi^2 + k ln n. Lower is better; compares the
            # nested hypotheses of the calibration study.
            "bic": float(res.fun @ res.fun + len(x0) * math.log(max(n, 1)))}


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


def turn_segments(track, t_lo, t_hi, max_s=90.0):
    """Turns from the boat's 'Reached waypoint' times: a line's far end and
    the next line's start reached less than 60 s apart. The window runs from
    15 s after the first (the fish trails ~20 m) to 50 s after the second,
    on the boat's clock, as the 4 Dec report judged them."""
    wp = sorted(t for t in track.wp_times if t_lo <= t <= t_hi)
    segs = []
    for a, b in zip(wp, wp[1:]):
        if 3.0 < b - a < 60.0:
            segs.append({"card": "turn", "leg": None, "t0b": a + 15.0, "t1b": min(b + 50.0, a + 15.0 + max_s),
                         "boat_s": round(b - a, 1)})
    return segs


def build(fish, to_boat, track, max_seg_s, settle_s, segments="cards", site_sg=1.0, set_sg=1.0,
          yaw=False, windows=(), window_settle=None):
    """Segments and their logged values on the boat's clock.

    `segments`: "cards" (the calibration cards, as before), "turns" (the
    hairpins between lines), or "all". `site_sg` / `set_sg`: the water's
    specific gravity and the one the fish's depth reading assumed
    (BARO_SPEC_GRAV); logged depth is rescaled by set/site. `yaw` adds the
    fish's heading to every segment's residuals."""
    segs = card_segments(fish, max_seg_s) if segments in ("cards", "all") else []
    # Hand-picked windows, (t0, t1) on the boat's clock: e.g. a slack-tether rise.
    rc_t = to_boat(np.asarray(fish["RCOU"]["t"]))
    servos = Servos(rc_t, np.asarray(fish["RCOU"]["C5"], float), np.asarray(fish["RCOU"]["C6"], float))
    ct = to_boat(np.asarray(fish["CTUN"]["t"]))
    depth = -np.asarray(fish["CTUN"]["Alt"], float) * (set_sg / site_sg)
    at = to_boat(np.asarray(fish["ATT"]["t"]))
    roll, pitch = np.asarray(fish["ATT"]["Roll"], float), np.asarray(fish["ATT"]["Pitch"], float)
    yaw_u = np.degrees(np.unwrap(np.radians(np.asarray(fish["ATT"]["Yaw"], float))))
    for s in segs:
        s["t0b"], s["t1b"] = float(to_boat(s["t0"])), float(to_boat(s["t1"]))
    if segments in ("turns", "all"):
        segs += turn_segments(track, float(ct[0]) + settle_s, float(ct[-1]))
    for a, b in windows:
        seg = {"card": "window", "leg": None, "t0b": float(a), "t1b": float(b)}
        if window_settle is not None:
            seg["settle"] = float(window_settle)
        segs.append(seg)
    logged = []
    for s in segs:
        s["depth0"] = float(np.interp(s["t0b"] - s.get("settle", settle_s), ct, depth))
        if yaw:
            s["obs"] = ("depth", "pitch", "roll", "yaw")
        tt = np.arange(s["t0b"], s["t1b"], 1.0 / SAMPLE_HZ)
        logged.append({"t": tt, "depth": np.interp(tt, ct, depth), "pitch": np.interp(tt, at, pitch),
                       "roll": np.interp(tt, at, roll), "yaw": np.interp(tt, at, yaw_u) % 360.0})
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
            "cg.x_mm": float(phys.cg_mm[0]), "cg.y_mm": float(phys.cg_mm[1])}
    for name, kind, *_ in PARAMS:
        if kind in ("set", "add", "scale") and name not in base and name != "cable.boat_attach_height":
            try:
                base[name] = float(cfg[name])
            except (KeyError, TypeError, ValueError):
                pass
    base["water.current_ned"] = [float(v) for v in cfg["water.current_ned"]]
    base["tow_point.pos"] = [float(v) for v in cfg["tow_point.pos"]]
    base["body.elements"] = [dict(e) for e in cfg["body.elements"]]
    base["foil.flat_plate_cd90"] = float(cfg["foil.flat_plate_cd90"])
    ov.setdefault("cg.x_mm", base["cg.x_mm"])
    ov.setdefault("cg.y_mm", base["cg.y_mm"])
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
    ap.add_argument("--window", action="append", default=[], metavar="HH:MM:SS-HH:MM:SS",
                    help="fit this stretch (UTC, the boat log's day); with --segments none, only windows")
    ap.add_argument("--window-settle-s", type=float,
                    help="start-up time for --window segments (default: --settle-s); short when the window starts at a known state")
    ap.add_argument("--segments", choices=["cards", "turns", "all", "none"], default="cards",
                    help="what to fit: the calibration cards (default), the turns, or both")
    ap.add_argument("--yaw", action="store_true", help="also fit the fish's heading (compass)")
    ap.add_argument("--site-sg", type=float, default=1.0,
                    help="the water's specific gravity (seawater ~1.025); logged depth is rescaled")
    ap.add_argument("--set-sg", type=float, default=1.0, help="the fish's BARO_SPEC_GRAV on the day")
    ap.add_argument("--sensor-pos", type=lambda v: tuple(float(x) for x in v.split(",")),
                    help="pressure port from the CG, m forward,right,down (body axes)")
    ap.add_argument("--bounds", nargs="*", default=[], metavar="NAME=LO,HI",
                    help="override a parameter's allowed range for this fit")
    ap.add_argument("--fix", nargs="*", default=[], metavar="NAME=VALUE",
                    help="hold a parameter at a value (e.g. a previous fit's result)")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    global SENSOR_POS
    if args.sensor_pos:
        SENSOR_POS = args.sensor_pos
    for item in args.bounds:
        k, v = item.split("=", 1)
        lo, hi = (float(x) for x in v.split(","))
        i = [p[0] for p in PARAMS].index(k)
        PARAMS[i] = (*PARAMS[i][:3], lo, hi)
    if args.rehearsal:
        fish, to_boat, track, meta, _ = inputs_rehearsal(args.rehearsal, args.max_seg_s)
    elif args.fish_log and args.boat_log:
        fish, to_boat, track, meta, _ = inputs_field(args.fish_log, args.boat_log, args.max_seg_s)
    else:
        raise SystemExit("give --rehearsal, or --fish-log and --boat-log")
    windows = []
    if args.window:
        import datetime
        from towsim import logs
        off_b = logs.utc_offset(logs.load_boat())
        day = datetime.datetime.fromtimestamp(off_b + float(track.t[len(track.t) // 2]), datetime.timezone.utc).date()
        for w in args.window:
            a, b = (datetime.datetime.combine(day, datetime.time.fromisoformat(x), datetime.timezone.utc).timestamp() - off_b
                    for x in w.split("-"))
            windows.append((a, b))
    segs, servos, logged = build(fish, to_boat, track, args.max_seg_s, args.settle_s, args.segments,
                                 args.site_sg, args.set_sg, args.yaw, windows, args.window_settle_s)
    print(f"{len(segs)} segments:", ", ".join(f"{s['leg']}:{s['card']}" for s in segs))
    if not segs:
        raise SystemExit("no segments (no CAL_* markers, or no turns)")
    base_ov, base_cfg = base_config(args.geometry, args.tether)
    names = [p[0] for p in PARAMS]
    free = [names.index(n) for n in (args.free or DEFAULT_FREE)]
    prob = Problem(base_ov, base_cfg, segs, track, servos, logged, args.settle_s, args.dt, args.workers, free)
    for item in args.fix:
        k, v = item.split("=", 1)
        prob.x_fixed[names.index(k)] = float(v)
    res = fit(prob, args.max_nfev)
    out = {"segments": [{k: s.get(k) for k in ("card", "leg", "t0b", "t1b")} for s in segs],
           "params": {names[i]: {"value": round(float(v), 4), "sigma": round(float(sg), 4),
                                 "kind": PARAMS[i][1], "start": round(float(prob.x_fixed[i]), 4),
                                 "bounds": [PARAMS[i][3], PARAMS[i][4]]}
                      for i, v, sg in zip(free, res["x"], res["sigma"])},
           "fixed": {k.split("=")[0]: float(k.split("=")[1]) for k in args.fix},
           "options": {"segments": args.segments, "yaw": args.yaw, "site_sg": args.site_sg,
                       "set_sg": args.set_sg, "sensor_pos": list(SENSOR_POS)},
           "rms_before": round(res["rms0"], 3), "rms_after": round(res["rms"], 3),
           "bic": round(res["bic"], 1), "n_residuals": res["n_residuals"], "at_bound": res["at_bound"],
           "identifiability": res["identifiability"],
           "evaluations": res["nfev"], "status": res["status"]}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "fit.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out["params"], indent=1))
    print(f"normalised residual rms {out['rms_before']} -> {out['rms_after']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
