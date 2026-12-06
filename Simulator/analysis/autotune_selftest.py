#!/usr/bin/env python3
"""Self-test of the autotune fitter: can it recover known model errors?

Synthetic "logs" come from the servo replay itself with deliberately wrong
values (drag x1.3, wing effectiveness x0.95, a +1 deg pitch offset; inside the
as-built bounds), on a
straight 1 m/s tow with step-like wing commands; the fit starts from the
nominal values and must land within its own stated uncertainty (or 5 %).

    python3 Simulator/analysis/autotune_selftest.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

import analysis.autotune_fit as af  # noqa: E402
from towsim.boat_track import load_track, parse_time, synthetic_straight_track  # noqa: E402
from towsim.logs import load_boat, utc_offset  # noqa: E402
from towsim.servo_replay import Servos, replay  # noqa: E402

HOLD_US = 55.0
TRUTH = {"body.axial_cda": 1.3, "wings.deflection_per_us": 0.95, "pitch_offset_deg": 1.0}
# Not here: the CG height. Open-loop replay does not recover it (2 Dec: a
# seeded +5 mm fitted as -13 mm; with the pitch offset free the two trade
# off). It needs a replay that holds roll, or the closed-loop pass.


# The calibration study's question: with lines run both ways, can the fit
# tell a water current from tether drag and wing gain? Seeded inside bounds;
# the heading residual carries the cross-current (crab).
TRUTH_CURRENT = {"current_n": 0.12, "current_e": -0.08, "cable.cd_normal": 1.9,
                 "wings.deflection_per_us": 0.95}


def _reversed(track):
    import dataclasses
    return dataclasses.replace(track, n=2 * track.n[0] - track.n, e=2 * track.e[0] - track.e,
                               vn=-track.vn, ve=-track.ve, heading0_deg=(track.heading0_deg + 180) % 360)


def current_case(ts, track, servos, base_ov, base_cfg, names) -> bool:
    print("current, tether drag and wing gain, lines both ways:")
    x_true = af.start_vector(base_cfg)
    for k, v in TRUTH_CURRENT.items():
        x_true[names.index(k)] = v
    ov_true, off_true = af.overrides_for(base_ov, base_cfg, x_true)
    segs, logged = [], []
    for tr in (track, _reversed(track)):
        for a, b in ((50, 120), (190, 265)):
            seg = {"t0b": ts + a, "t1b": ts + b, "depth0": 4.0, "track": tr,
                   "obs": ("depth", "pitch", "roll", "yaw")}
            r = replay({k: v for k, v in ov_true.items() if k != "_obs"}, tr, servos, seg["t0b"], seg["t1b"],
                       4.0, settle_s=15.0, dt=0.02, sample_s=1.0 / af.SAMPLE_HZ)
            tt = np.arange(seg["t0b"], seg["t1b"], 1.0 / af.SAMPLE_HZ)
            yaw = np.degrees(np.unwrap(np.radians(r["yaw"])))
            logged.append({"t": tt, "depth": np.interp(tt, r["t"], r["depth"]),
                           "pitch": np.interp(tt, r["t"], r["pitch"]) + off_true,
                           "roll": np.interp(tt, r["t"], r["roll"]),
                           "yaw": np.interp(tt, r["t"], yaw) % 360})
            segs.append(seg)
    free = [names.index(k) for k in TRUTH_CURRENT]
    prob = af.Problem(base_ov, base_cfg, segs, track, servos, logged, 15.0, 0.02, 4, free)
    res = af.fit(prob, max_nfev=30)
    ok = True
    for i, v, s in zip(free, res["x"], res["sigma"]):
        want = TRUTH_CURRENT[names[i]]
        tol = max(3 * s if np.isfinite(s) else 0, 0.05 * abs(want), 0.02)
        good = abs(v - want) <= tol
        ok &= good
        print(f"  {'ok  ' if good else 'FAIL'} {names[i]}: fitted {v:.3f} +- {s:.3f}, true {want}")
    print(f"residual rms {res['rms0']:.2f} -> {res['rms']:.3f} in {res['nfev']} evaluations; "
          f"condition {res['identifiability']['condition']}")
    return ok


def main() -> int:
    off = utc_offset(load_boat())
    ts = parse_time("10:31:30", off)
    track = synthetic_straight_track(load_track(ts, 0.1), ts - 10, 1.0)
    t = np.arange(ts - 10, ts + 400, 0.1)
    # Held near 4 m, as the autopilot's collective holds the real fish (the
    # as-built fish left hands-off rises and porpoises at the surface, which
    # no logged card does), with steps on top.
    coll = np.full_like(t, HOLD_US)                    # wing collective, us (+ = down)
    for a, b, c in ((60, 75, 60), (90, 105, -60), (200, 215, 80), (240, 255, -80)):
        coll[(t >= ts + a) & (t < ts + b)] += c
    servos = Servos(t, 1500 + coll, 1500 - coll)
    base_ov, base_cfg = af.base_config("asbuilt", 20.0)
    names = [p[0] for p in af.PARAMS]
    x_true = af.start_vector(base_cfg)
    for k, v in TRUTH.items():
        x_true[names.index(k)] = v
    ov_true, off_true = af.overrides_for(base_ov, base_cfg, x_true)
    segs, logged = [], []
    for a, b in ((50, 120), (190, 265)):
        seg = {"t0b": ts + a, "t1b": ts + b, "depth0": 4.0}
        r = replay(ov_true, track, servos, seg["t0b"], seg["t1b"], 4.0, settle_s=15.0, dt=0.02,
                   sample_s=1.0 / af.SAMPLE_HZ)
        tt = np.arange(seg["t0b"], seg["t1b"], 1.0 / af.SAMPLE_HZ)
        logged.append({"t": tt, "depth": np.interp(tt, r["t"], r["depth"]),
                       "pitch": np.interp(tt, r["t"], r["pitch"]) + off_true,
                       "roll": np.interp(tt, r["t"], r["roll"])})
        segs.append(seg)
    free = [names.index(k) for k in TRUTH]
    prob = af.Problem(base_ov, base_cfg, segs, track, servos, logged, 15.0, 0.02, 2, free)
    res = af.fit(prob, max_nfev=30)
    ok = True
    for i, v, s in zip(free, res["x"], res["sigma"]):
        want = TRUTH[names[i]]
        tol = max(3 * s if np.isfinite(s) else 0, 0.05 * abs(want) if want else 0.15)
        good = abs(v - want) <= tol
        ok &= good
        print(f"  {'ok  ' if good else 'FAIL'} {names[i]}: fitted {v:.3f} +- {s:.3f}, true {want}")
    print(f"residual rms {res['rms0']:.2f} -> {res['rms']:.3f} in {res['nfev']} evaluations")
    ok &= current_case(ts, track, servos, base_ov, base_cfg, names)
    print("self-test passed" if ok else "self-test FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
