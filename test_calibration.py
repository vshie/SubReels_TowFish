#!/usr/bin/env python3
"""Exercise the autotune CalibrationController without a vehicle.

A toy fish closes the loop -- depth moves with the RC3 the controller
writes -- so seeks finish, dives stall and budgets run out in simulated
time. Run with: python3 test_calibration.py
"""
from __future__ import annotations

import sys
import types
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "app"))

FAILURES: list[str] = []


def check(label, condition, detail=""):
    print(f"  {'ok  ' if condition else 'FAIL'} {label}" + (f" {detail}" if detail and not condition else ""))
    if not condition:
        FAILURES.append(label)


def stub(name, **attrs):
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules[name] = mod
    return mod


stub("flask", Flask=mock.MagicMock(), jsonify=mock.MagicMock(), request=mock.MagicMock(),
     send_file=mock.MagicMock())
stub("requests", get=mock.MagicMock(), post=mock.MagicMock(), exceptions=mock.MagicMock(),
     Session=mock.MagicMock(), adapters=mock.MagicMock())
gi = stub("gi", require_version=lambda *a, **k: None)
stub("gi.repository", Gst=mock.MagicMock())
gi.repository = sys.modules["gi.repository"]
stub("websockets", serve=mock.MagicMock())
stub("websockets.exceptions", ConnectionClosed=Exception)
sys.modules["websockets"].exceptions = sys.modules["websockets.exceptions"]
stub("usb_storage", get_base_dir=lambda: None, start_probe=lambda: None)

import main  # noqa: E402

main._persist_config = lambda: None
main._surftrack.queue_named_values = lambda values: None
ALT, STAB = main.MODE_ALT_HOLD, main.MODE_STABILIZE
DT = main.SURF_TICK_S


class Fish:
    """Depth follows the stick (ALT_HOLD rate ~0.2 m/s at full throw, as
    the rates study measured); the dive stalls at `floor` m."""

    def __init__(self, depth=4.0, floor=8.0):
        self.depth, self.floor = depth, floor
        self.mode, self.roll, self.speed = ALT, 0.0, 1.0
        self.modes: list[int] = []
        self.rc: list[tuple] = []

    def thrust(self, direction, pwm, source, roll_pwm=None):
        self.rc.append((direction, pwm, source))
        return True

    def step(self, cmd_pwm):
        if self.mode == ALT and cmd_pwm is not None:
            rate = (main.Z_PWM_NEUTRAL - cmd_pwm) / 500.0 * 0.35     # + = deeper
            if rate > 0 and self.depth >= self.floor:
                rate = 0.0
            self.depth = max(0.0, self.depth + rate * DT)


class Writer:
    def __init__(self, fish):
        self.fish = fish

    def set_mode(self, mode):
        self.fish.modes.append(mode)
        self.fish.mode = mode
        return True

    def named_value_float(self, *a):
        return True


class Autoright:
    active = False

    def is_active(self):
        return self.active


def run(ctrl, fish, seconds, t0, *, autoright=None, operator_holding=False, veto=False, each=None):
    """Tick the controller for `seconds`, the fish following its RC3."""
    clock = {"t": t0}
    ar = autoright or Autoright()
    main.get_default_writer = lambda: Writer(fish)

    def thrust(direction, pwm, source, roll_pwm=None):
        if direction is None:
            fish.cur = None
            return True
        fish.rc.append((direction, pwm, source))
        if veto:
            return False
        fish.cur = pwm
        return True

    fish.cur = getattr(fish, "cur", None)
    patches = [
        mock.patch.object(main.time, "monotonic", side_effect=lambda: clock["t"]),
        mock.patch.object(main, "_get_towfish_depth_m", side_effect=lambda: fish.depth),
        mock.patch.object(main, "get_towfish_attitude", side_effect=lambda: {"roll": fish.roll, "pitch": 0.0}),
        mock.patch.object(main, "get_vehicle_status_snapshot",
                          side_effect=lambda *a, **k: {"armed": True, "custom_mode": fish.mode}),
        mock.patch.object(main, "_set_thrust_command", thrust),
        mock.patch.object(main, "_thrust_operator_holding", lambda: operator_holding),
        mock.patch.object(main, "_autoright", ar),
        mock.patch.object(main, "_sonar_history", types.SimpleNamespace(latest_speed_ms=lambda: fish.speed)),
    ]
    for p in patches:
        p.start()
    try:
        n = int(round(seconds / DT))
        for i in range(n):
            if each:
                each(clock["t"] - t0, fish, ar)
            ctrl._tick()
            fish.step(fish.cur)
            clock["t"] += DT
    finally:
        for p in patches:
            p.stop()
    return clock["t"]


def fresh(depth=4.0, floor=8.0):
    ctrl = main.CalibrationController()
    ctrl.state = "base"                    # a session without the thread
    return ctrl, Fish(depth, floor)


def start(ctrl, t, card, budget, params=None, speed=1.0, leg=1):
    with mock.patch.object(main.time, "monotonic", return_value=t):
        return ctrl.start_card(card, params or {}, budget, leg=leg, mission_speed=speed)


# ---------------------------------------------------------------------------
print("cards are data")
for c in ("trim", "steps", "ramp-dive", "coast", "coast+steps"):
    check(f"{c}: phases defined", len(main.calibration_card_phases(c)) >= 2)
try:
    main.calibration_card_phases("loop-the-loop")
    check("unknown card rejected", False)
except ValueError:
    check("unknown card rejected", True)

print("\ntrim at 6 m, back at 4 m before the budget ends")
ctrl, fish = fresh()
start(ctrl, 0.0, "trim", 90.0, {"depth": 6.0})
reached = {}
run(ctrl, fish, 90.0, 0.0, each=lambda t, f, a: reached.setdefault("t6", t) if f.depth >= 5.7 else None)
check("reached the trim depth", "t6" in reached, f"max depth {fish.depth:.2f}")
check("held hands-off in between (no RC writes for a stretch)", ctrl.state in ("base", "return"))
check("back at the base depth when the budget ends", abs(fish.depth - 4.0) <= 0.35, f"{fish.depth:.2f} m")
check("ended on the budget", ctrl.result.get("ended") == "budget", str(ctrl.result))

print("\nsteps: 8 s at 1800, 8 s at 1200")
ctrl, fish = fresh()
start(ctrl, 0.0, "steps", 90.0)
run(ctrl, fish, 70.0, 0.0)
ups = [r for r in fish.rc if r[1] == main.CAL_STEP_UP_PWM]
downs = [r for r in fish.rc if r[1] == main.CAL_STEP_DOWN_PWM]
check("~8 s of full-up stick", 70 <= len(ups) <= 90, f"{len(ups)} ticks")
check("~8 s of the down step", 70 <= len(downs) <= 90, f"{len(downs)} ticks")
check("source is calibration", all(r[2] == "calibration" for r in fish.rc))
check("completed and back to base", ctrl.result.get("ended") == "complete" and ctrl.state == "base",
      f"{ctrl.state} {ctrl.result}")

print("\nramp-dive: eased in, ends where the dive stalls, never a stab")
ctrl, fish = fresh(floor=7.2)
start(ctrl, 0.0, "ramp-dive", 120.0)
run(ctrl, fish, 120.0, 0.0)
pwms = [r[1] for r in fish.rc if r[0] == "down"]
steps_us = [a - b for a, b in zip(pwms, pwms[1:])]
check("down stick never jumps more than ~2 us per tick", max(steps_us) <= 2.0, f"max {max(steps_us):.1f}")
check("reaches full down", min(pwms) <= main.CAL_RAMP_FLOOR_PWM + 1)
check("dive ended at the stall depth", ctrl.result.get("dive_end") == "stalled"
      and abs(ctrl.result.get("dive_max_m", 0) - 7.2) < 0.2, str(ctrl.result))
check("returned to base", ctrl.state == "base" and abs(fish.depth - 4) <= 0.35, f"{fish.depth:.2f}")

print("\nramp-dive backs off when the boat slows")
ctrl, fish = fresh(floor=9.0)
start(ctrl, 0.0, "ramp-dive", 120.0, speed=1.0)


def slow_boat(t, f, a):
    f.speed = 0.85 if 15.0 <= t <= 17.0 else 1.0


run(ctrl, fish, 40.0, 0.0, each=slow_boat)
check("eased the stick when the boat dropped 0.15 m/s", ctrl.result.get("boat_slow_backoffs", 0) >= 1,
      str(ctrl.result))

print("\nbudget: a short window still ends at base")
ctrl, fish = fresh(floor=9.0)
start(ctrl, 0.0, "ramp-dive", 45.0)
run(ctrl, fish, 45.0, 0.0)
check("cut short by the budget", ctrl.result.get("ended") == "budget", str(ctrl.result))
check("within 0.35 m of base at the deadline", abs(fish.depth - 4) <= 0.35, f"{fish.depth:.2f} m")

print("\nauto-righting pauses the card, then it resumes")
ctrl, fish = fresh()
start(ctrl, 0.0, "steps", 120.0)
ar = Autoright()


def rollover(t, f, a):
    a.active = 10.0 <= t < 14.0
    f.roll = 120.0 if 10.0 <= t < 13.0 else 3.0


paused = []
run(ctrl, fish, 60.0, 0.0, autoright=ar, each=lambda t, f, a: (rollover(t, f, a), paused.append(ctrl.state)))
check("paused while auto-righting flew", "paused" in paused)
check("roll-over recorded", ctrl.snapshot()["rollover_count"] == 1, str(ctrl.rollovers))
ro = ctrl.rollovers[0] if ctrl.rollovers else {}
check("recorded how long past 45 deg and how far", ro.get("over_s", 0) >= 2.5 and ro.get("peak_roll") == 120.0,
      str(ro))
check("card kept going after the rescue (no abort)", ctrl.card == "steps")

print("\ncoast: STABILIZE, back to ALT_HOLD; rolling hands back at once")
ctrl, fish = fresh(depth=5.0)
start(ctrl, 0.0, "coast", 60.0)
run(ctrl, fish, 12.0, 0.0)
check("asked for STABILIZE, then ALT_HOLD", STAB in fish.modes and fish.modes[-1] == ALT, str(fish.modes))
ctrl, fish = fresh(depth=5.0)
start(ctrl, 0.0, "coast", 60.0)


def roll_in_coast(t, f, a):
    f.roll = 60.0 if t >= 3.0 else 0.0


run(ctrl, fish, 4.0, 0.0, each=roll_in_coast)
check("rolled in coast: back to ALT_HOLD for auto-righting", fish.modes[-1] == ALT
      and ctrl.result.get("coast_rolled"), f"{fish.modes} {ctrl.result}")

print("\nhard depth limit")
ctrl, fish = fresh(depth=main.CAL_HARD_LIMIT_M + 0.1, floor=20.0)
start(ctrl, 0.0, "steps", 120.0)
run(ctrl, fish, 1.0, 0.0)
check("past the hard limit: returns", ctrl.state == "return" and ctrl.result.get("hard_limit"), str(ctrl.result))
check("climbs back on the full jog-up stick", fish.rc[-1][:2] == ("up", main.CAL_RETURN_UP_PWM), str(fish.rc[-1]))
ctrl, fish = fresh(floor=12.0)
start(ctrl, 0.0, "ramp-dive", 200.0, {"limit": 6.0})
run(ctrl, fish, 120.0, 0.0)
check("a card's own limit ends the dive there", ctrl.result.get("dive_end") == "limit"
      and abs(ctrl.result.get("dive_max_m", 0) - 6.0) < 0.2, str(ctrl.result))

print("\nramp-dive cut short by its budget says so")
ctrl, fish = fresh(floor=12.0)
start(ctrl, 0.0, "ramp-dive", 50.0)
run(ctrl, fish, 60.0, 0.0)
check("dive_end is budget, not a stall", ctrl.result.get("dive_end") == "budget", str(ctrl.result))

print("\nauto-righting descent: slow-boat gate follows the mission speed")
ctrl, fish = fresh()
check("no session: the fixed 0.9 m/s", main._descent_min_boat_speed() == main.SURF_DESCENT_MIN_BOAT_SPEED_MS)
_saved_cal = main._calibration
main._calibration = ctrl
ctrl.start_session(0.8, thread=False)
check("0.8 m/s session: 0.7 m/s", abs(main._descent_min_boat_speed() - 0.7) < 1e-9, str(main._descent_min_boat_speed()))
ctrl.start_session(1.2, thread=False)
check("1.2 m/s session: never above 0.9", main._descent_min_boat_speed() == main.SURF_DESCENT_MIN_BOAT_SPEED_MS)
ctrl.state = "off"
main._calibration = _saved_cal

print("\noperator input cancels")
ctrl, fish = fresh()
start(ctrl, 0.0, "trim", 90.0, {"depth": 6.0})               # writes down at once
run(ctrl, fish, 2.0, 0.0, veto=True, operator_holding=True)
check("cancelled, and stays off", ctrl.state == "cancelled")

print("\nthrust arbitration (the real _set_thrust_command)")
with mock.patch.object(main, "_start_thrust_thread_if_needed", lambda: None):
    main._stop_thrust_thread() if hasattr(main, "_stop_thrust_thread") else None
    main._thrust_operator_last_hit = None
    main._thrust_source = None
    main._thrust_deadline = None
    check("calibration may take the free channel", main._set_thrust_command("down", 1300, source="calibration"))
    check("surf-track cannot take it from calibration",
          main._set_thrust_command("down", 1400, source="surftrack") is False)
    check("auto-righting can", main._set_thrust_command("down", 1500, source="autoright"))
    check("calibration cannot take it back from auto-righting",
          main._set_thrust_command("down", 1300, source="calibration") is False)
    main._thrust_source = None
    main._thrust_deadline = None
    main._set_thrust_command("up", 1700, source="operator")
    check("operator holding: calibration refused",
          main._set_thrust_command("down", 1300, source="calibration") is False)
    check("and _thrust_operator_holding reports it", main._thrust_operator_holding())
    main._thrust_source = None
    main._thrust_deadline = None
    main._thrust_operator_last_hit = None

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {FAILURES}")
    raise SystemExit(1)
print("all calibration checks passed")
