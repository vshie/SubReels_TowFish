#!/usr/bin/env python3
"""Calibration study: fit nested model hypotheses to a test day and compare.

Each hypothesis frees a set of parameters in the servo-replay fitter
(analysis/autotune_fit.py); all share the same segments, observation model
and options, so their residuals and BIC are directly comparable. The pick is
the simplest hypothesis with no parameter at a bound that beats the next
simpler one by more than its BIC penalty.

Parameters the 4 Dec identifiability scan could not resolve (tether wet
weight and tangential drag, boat attach height, water density, tow-point
position) stay at their nominal or measured values.

    python3 analysis/calib_hypotheses.py --fish-log runs/autotune/live/fish_00000107.BIN \
        --boat-log runs/autotune/live/boat_00000254.BIN --out runs/calib_4dec
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

import analysis.autotune_fit as af  # noqa: E402

BASE = ["body.axial_cda", "wings.deflection_per_us", "cable.cd_normal", "pitch_offset_deg", "yaw_offset_deg"]
CURRENT = ["current_n", "current_e"]
HYPOTHESES = {
    "H0": ("drag, wing gain, tether drag (today's physical set)", BASE),
    "H1": ("H0 + water current", BASE + CURRENT),
    "H2": ("H1 + wing incidence and lift slope", BASE + CURRENT + ["wings.incidence", "foil.ar_wing"]),
    "H3": ("H1 + wing stall and added mass", BASE + CURRENT + ["foil.stall_alpha", "added_mass.scale"]),
    "H4": ("H1 + CG height and buoyancy", BASE + CURRENT + ["cg.x_mm", "buoyancy.extra_volume"]),
    # 4 Dec: H2 and H3 both drove wing gain to 0.6, so the wings deliver far
    # less than the bench travel predicts. Open that range; hold the pitch
    # offset near the 2 Dec level calibration.
    "H5": ("H1 + wing stall, wing gain free to 0.3", BASE + CURRENT + ["foil.stall_alpha"]),
    "H6": ("H5 + wing incidence", BASE + CURRENT + ["foil.stall_alpha", "wings.incidence"]),
    # H5/H6: with the wing gain free it lands at ~0.46, the tether drag
    # falls back to ~1.46, the current to ~0.02 m/s and the stall angle stops
    # mattering. The base set alone, wing gain free, and that plus current:
    "H7": ("drag, wing gain free to 0.3, tether drag", BASE),
    "H8": ("H7 + water current", BASE + CURRENT),
    # H7 and H8 started from the bench values and stopped in the old local
    # minimum (gain 0.93, tether 2.3, rms 6.4). Started from H5's answer, the
    # same five parameters reach rms 4.07 with none at a bound: the pick.
    "H9": ("H7 started from H5's values (weak wings, tether 1.46)", BASE),
}
#: Starting values (via --fix) where the default start finds a local minimum.
STARTS = {"H9": ["body.axial_cda=0.80", "wings.deflection_per_us=0.46", "cable.cd_normal=1.47",
                 "pitch_offset_deg=1.0", "yaw_offset_deg=-1.4"]}
#: Per-hypothesis ranges on top of STUDY_BOUNDS.
EXTRA_BOUNDS = {"H5": ["wings.deflection_per_us=0.3,1.1", "pitch_offset_deg=-1,1"],
                "H6": ["wings.deflection_per_us=0.3,1.1", "pitch_offset_deg=-1,1"],
                "H7": ["wings.deflection_per_us=0.3,1.1", "pitch_offset_deg=-2.5,2.5"],
                "H8": ["wings.deflection_per_us=0.3,1.1", "pitch_offset_deg=-2.5,2.5"],
                "H9": ["wings.deflection_per_us=0.3,1.1", "pitch_offset_deg=-2.5,2.5"]}
#: Study ranges wider than the fitter's defaults where the bench value may
#: not hold at sea: servo compliance under load can cut the wing's travel.
STUDY_BOUNDS = ["wings.deflection_per_us=0.6,1.1"]


def summarise(out: Path, names) -> list[dict]:
    rows = []
    for h in names:
        f = out / h / "fit.json"
        if not f.exists():
            continue
        d = json.loads(f.read_text())
        rows.append({"h": h, "what": HYPOTHESES[h][0], "k": len(d["params"]), "rms": d["rms_after"],
                     "bic": d["bic"], "at_bound": d["at_bound"],
                     "params": {k: (v["value"], v["sigma"]) for k, v in d["params"].items()},
                     "condition": d["identifiability"]["condition"],
                     "correlated": d["identifiability"]["correlated_pairs"]})
    return rows


def pick(rows):
    """Simplest clean hypothesis that beats the simpler one it extends."""
    by = {r["h"]: r for r in rows}
    best = None
    for r in sorted(rows, key=lambda r: r["k"]):
        if r["at_bound"]:
            continue
        if best is None or r["bic"] < best["bic"]:
            best = r
    return best["h"] if best else None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fish-log", type=Path, required=True)
    ap.add_argument("--boat-log", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--only", nargs="*", help="hypotheses to run (default: all)")
    ap.add_argument("--site-sg", type=float, default=1.025)
    ap.add_argument("--max-nfev", type=int, default=15)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args(argv)
    names = a.only or list(HYPOTHESES)
    if not a.summary_only:
        for h in names:
            if (a.out / h / "fit.json").exists():
                print(f"{h}: already fitted", flush=True)
                continue
            print(f"\n=== {h}: {HYPOTHESES[h][0]}", flush=True)
            af.main(["--fish-log", str(a.fish_log), "--boat-log", str(a.boat_log), "--yaw",
                     "--site-sg", str(a.site_sg), "--segments", "cards", "--workers", str(a.workers),
                     "--max-nfev", str(a.max_nfev), "--bounds", *STUDY_BOUNDS, *EXTRA_BOUNDS.get(h, []),
                     "--free", *HYPOTHESES[h][1], "--fix", *STARTS.get(h, []), "--out", str(a.out / h)])
    rows = summarise(a.out, list(HYPOTHESES))
    choice = pick(rows)
    (a.out / "hypotheses.json").write_text(json.dumps({"rows": rows, "pick": choice}, indent=1))
    print(f"\n{'':4s} {'k':>2s} {'rms':>6s} {'BIC':>9s}  at bound")
    for r in rows:
        print(f"{r['h']:4s} {r['k']:2d} {r['rms']:6.2f} {r['bic']:9.0f}  {', '.join(r['at_bound']) or '-'}   {r['what']}")
    print(f"pick: {choice}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
