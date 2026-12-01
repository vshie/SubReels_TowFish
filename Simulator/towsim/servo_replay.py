"""Replay logged wing servo outputs through the physics, without SITL.

The autotune fitter's fast inner loop: the boat moves as it did (its
logged track, optionally with wave heave), the wings move as the fish's
autopilot moved them (RCOU), and the physics predicts the fish's depth and
attitude for comparison with what the fish logged. No autopilot means no
closed loop, so a short settle period from the logged state comes first;
segments should be the calibration cards' straight-line stretches.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .fish import TowfishPhysics
from .frames import Config, euler_from_quat, quat_from_euler


@dataclass
class Servos:
    """Logged wing PWMs, zero-order hold, on the replay's time base."""
    t: np.ndarray
    s5: np.ndarray
    s6: np.ndarray

    def at(self, t):
        i = max(0, int(np.searchsorted(self.t, t, side="right")) - 1)
        return [0, 0, 0, 0, int(self.s5[i]), int(self.s6[i])]


def replay(overrides: dict, track, servos: Servos, t_from: float, t_to: float,
           init_depth: float, settle_s: float = 30.0, dt: float = 0.0025,
           sample_s: float = 0.1) -> dict:
    """Run the physics from t_from - settle_s to t_to (track times).

    Returns arrays sampled every `sample_s` over [t_from, t_to]: t, depth,
    roll, pitch, yaw (deg), tension (N).
    """
    phys = TowfishPhysics(Config(overrides=overrides))
    t0 = t_from - settle_s
    top, vtop = track.state(t0)
    hdg = math.atan2(vtop[1], vtop[0])
    L = phys.cable.length
    reach = math.sqrt(max(1.0, L * L - init_depth * init_depth)) * 0.97
    back = np.array([math.cos(hdg), math.sin(hdg), 0.0])
    pos = top - back * reach
    pos[2] = init_depth
    phys.place(pos, quat_from_euler(0.0, 0.0, hdg), vtop)
    phys.cable.lay_straight(top, phys.tow_point_ned(), vtop)
    phys.jig = False
    out = {k: [] for k in ("t", "depth", "roll", "pitch", "yaw", "tension")}
    t, next_s = t0, t_from
    while t < t_to:
        phys.set_servos(servos.at(t))
        top, vtop = track.state(t)
        phys.step(dt, top, vtop)
        t += dt
        if t >= next_s:
            next_s += sample_s
            r, p, y = (math.degrees(a) for a in euler_from_quat(phys.q))
            out["t"].append(t)
            out["depth"].append(float(phys.pos[2]))
            out["roll"].append(r)
            out["pitch"].append(p)
            out["yaw"].append(y % 360)
            out["tension"].append(phys.cable.fish_end_tension)
        if not np.isfinite(phys.pos).all():
            out["diverged"] = True
            break
    return {k: np.asarray(v) if isinstance(v, list) else v for k, v in out.items()}
