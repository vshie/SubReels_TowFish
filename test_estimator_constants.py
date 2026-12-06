#!/usr/bin/env python3
"""The extension's towfish position estimate (app/towed_position.py) runs its
own copy of the simulator's tether model. When a calibration changes the
simulator's tether or water values (Simulator/config/towfish.yaml), the
estimate has to change with them, or the map shows the old model. This
fails until both agree."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "app"))
sys.path.insert(0, str(ROOT / "Simulator"))

import towed_position as tp  # noqa: E402
from towsim.frames import Config  # noqa: E402

cfg = Config()
PAIRS = [
    ("water density", tp.RHO_WATER, float(cfg["water.density"])),
    ("tether diameter (m)", tp.TETHER_D_M, float(cfg["cable.diameter"]) / 1000.0),
    ("tether normal drag coefficient", tp.TETHER_CN, float(cfg["cable.cd_normal"])),
    ("tether tangential drag coefficient", tp.TETHER_CT, float(cfg["cable.cd_tangent"])),
    ("tether mass (kg/m, without added mass)",
     tp.TETHER_NODE_KG_PER_M - tp.RHO_WATER * 3.141592653589793 * tp.TETHER_D_M ** 2 / 4.0,
     float(cfg["cable.linear_mass"])),
    ("boat tow point height (m)", tp.BOAT_TOW_POINT_HEIGHT_M, float(cfg["cable.boat_attach_height"])),
]
failures = []
for label, app, sim in PAIRS:
    ok = abs(app - sim) <= 1e-6 * max(1.0, abs(sim))
    print(f"  {'ok  ' if ok else 'FAIL'} {label}: estimator {app:g}, simulator {sim:g}")
    if not ok:
        failures.append(label)
print()
if failures:
    print(f"{len(failures)} FAILED: {', '.join(failures)}")
    sys.exit(1)
print("estimator and simulator agree")
