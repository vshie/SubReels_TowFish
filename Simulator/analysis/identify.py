#!/usr/bin/env python3
"""Which model parameters can a test day's logs actually pin down?

Before fitting many parameters at once, measure how each one moves the
replayed depth, pitch, roll (and heading) of every segment, at a chosen
operating point, and how those effects overlap. From the Jacobian:
  * sensitivity: how far the residuals move for a quarter of the
    parameter's allowed range (the fit's own scaling);
  * 1-sigma: the uncertainty the data would leave on it, with the residual
    level at that point;
  * correlated pairs (|r| >= 0.8): parameters the data cannot tell apart;
  * singular values: how many independent combinations are resolvable.
Optionally also scan a clock offset between the fish and boat logs.

    python3 analysis/identify.py --fish-log runs/autotune/live/fish_00000107.BIN \
        --boat-log runs/autotune/live/boat_00000254.BIN \
        --at runs/autotune/fit_run2_physical/fit.json --site-sg 1.025 --yaw \
        --out runs/calib_4dec/identify
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

import analysis.autotune_fit as af  # noqa: E402


def jacobian(prob, idx, x, rel_step=0.02):
    """Forward differences in each parameter's quarter-range units."""
    names = [af.PARAMS[i][0] for i in idx]
    prob.free = list(idx)
    r0 = prob.residuals(x)
    cols = []
    for k, i in enumerate(idx):
        lo, hi = af.PARAMS[i][3], af.PARAMS[i][4]
        q = (hi - lo) / 4.0
        h = rel_step * (hi - lo)
        xk = x.copy()
        xk[k] = x[k] + h if x[k] + h <= hi else x[k] - h
        d = xk[k] - x[k]
        cols.append((prob.residuals(xk) - r0) / d * q)
        print(f"  {names[k]:28s} |dr| per quarter-range {np.linalg.norm(cols[-1]):9.2f}", flush=True)
    return r0, np.column_stack(cols), names


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fish-log", type=Path, required=True)
    ap.add_argument("--boat-log", type=Path, required=True)
    ap.add_argument("--at", type=Path, help="a fit.json whose values are the operating point")
    ap.add_argument("--params", nargs="*", help="candidates (default: every PARAMS entry)")
    ap.add_argument("--segments", choices=["cards", "turns", "all"], default="cards")
    ap.add_argument("--yaw", action="store_true")
    ap.add_argument("--site-sg", type=float, default=1.0)
    ap.add_argument("--set-sg", type=float, default=1.0)
    ap.add_argument("--geometry", default="asbuilt")
    ap.add_argument("--tether", type=float, default=20.0)
    ap.add_argument("--max-seg-s", type=float, default=40.0)
    ap.add_argument("--settle-s", type=float, default=15.0)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--clock-scan", nargs="*", type=float, default=[],
                    help="fish-to-boat clock offsets to try, s (e.g. -2 -1 0 1 2)")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)

    fish, to_boat, track, _, _ = af.inputs_field(a.fish_log, a.boat_log, a.max_seg_s)
    segs, servos, logged = af.build(fish, to_boat, track, a.max_seg_s, a.settle_s, a.segments,
                                    a.site_sg, a.set_sg, a.yaw)
    print(f"{len(segs)} segments:", ", ".join(f"{s['leg']}:{s['card']}" for s in segs))
    base_ov, base_cfg = af.base_config(a.geometry, a.tether)
    names = [p[0] for p in af.PARAMS]
    prob = af.Problem(base_ov, base_cfg, segs, track, servos, logged, a.settle_s, 0.02, a.workers, [])
    if a.at:
        for k, v in json.loads(a.at.read_text())["params"].items():
            prob.x_fixed[names.index(k)] = v["value"]
    cands = [names.index(n) for n in (a.params or names)]
    x = np.array([np.clip(prob.x_fixed[i], af.PARAMS[i][3], af.PARAMS[i][4]) for i in cands])
    prob.x_fixed[cands] = x
    print("Jacobian at the operating point:")
    r0, J, cnames = jacobian(prob, cands, x)
    ident = af.identifiability(J, cnames)
    dof = max(1, len(r0) - len(cands))
    s2 = float(r0 @ r0) / dof
    try:
        cov = np.linalg.pinv(J.T @ J) * s2
        sig_q = np.sqrt(np.clip(np.diag(cov), 0, None))      # in quarter-ranges
    except np.linalg.LinAlgError:
        sig_q = np.full(len(cands), np.nan)
    rows = []
    for k, i in enumerate(cands):
        q = (af.PARAMS[i][4] - af.PARAMS[i][3]) / 4.0
        rows.append({"param": cnames[k], "at": round(float(x[k]), 4),
                     "sensitivity": ident["sensitivity"][cnames[k]],
                     "sigma": round(float(sig_q[k] * q), 4),
                     "sigma_frac_of_range": round(float(sig_q[k] / 4.0), 3)})
    rows.sort(key=lambda r: r["sigma_frac_of_range"])
    out = {"segments": len(segs), "options": vars(a) | {"fish_log": str(a.fish_log), "boat_log": str(a.boat_log),
                                                        "at": str(a.at), "out": str(a.out)},
           "rms_at_point": round(float(np.sqrt(np.mean(r0 ** 2))), 3), "params": rows, **ident}
    if a.clock_scan:
        prob.free = []
        scan = []
        for off in a.clock_scan:
            sh = lambda tl, o=off: to_boat(tl) + o  # noqa: E731
            sg, sv, lg = af.build(fish, sh, track, a.max_seg_s, a.settle_s, a.segments, a.site_sg, a.set_sg, a.yaw)
            p2 = af.Problem(base_ov, base_cfg, sg, track, sv, lg, a.settle_s, 0.02, a.workers, [])
            p2.x_fixed = prob.x_fixed.copy()
            r = p2.residuals(np.array([]))
            scan.append({"offset_s": off, "rms": round(float(np.sqrt(np.mean(r ** 2))), 3)})
            print(f"  clock offset {off:+.1f} s: rms {scan[-1]['rms']}", flush=True)
        out["clock_scan"] = scan
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "identify.json").write_text(json.dumps(out, indent=1, default=str))
    print(f"\nrms at the point {out['rms_at_point']}; condition {ident['condition']}")
    print(f"{'parameter':28s} {'at':>9s} {'1-sigma':>9s} {'of range':>8s}")
    for r in rows:
        print(f"{r['param']:28s} {r['at']:9.3f} {r['sigma']:9.4f} {r['sigma_frac_of_range']:8.3f}")
    print("strongly correlated pairs:")
    for p in ident["correlated_pairs"]:
        print(f"  {p['a']} ~ {p['b']}: r = {p['r']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
