#!/usr/bin/env python3
"""Exercise main.py's surf-track controller without a vehicle.

The SurfTrackController's ``_tick`` is the whole loop -- everything the
thread does per tick lives there -- so driving it directly with stubbed
sensors is enough to cover the interesting behaviour: deadband,
proportional shape, direction sign, each hold reason, resume debounce,
slew-limit and the config clamps. Actually spinning up the thread would
just add sleep noise.

Run with: python3 test_surftrack.py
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
    print(f"  {'ok  ' if condition else 'FAIL'} {label}"
          + (f" {detail}" if detail and not condition else ""))
    if not condition:
        FAILURES.append(label)


def stub(name, **attrs):
    mod = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(mod, key, value)
    sys.modules[name] = mod
    return mod


stub("flask", Flask=mock.MagicMock(), jsonify=mock.MagicMock(),
     request=mock.MagicMock(), send_file=mock.MagicMock())
stub("requests", get=mock.MagicMock(), post=mock.MagicMock(),
     exceptions=mock.MagicMock(),
     Session=mock.MagicMock(), adapters=mock.MagicMock())

gi = stub("gi", require_version=lambda *a, **k: None)
stub("gi.repository", Gst=mock.MagicMock())
gi.repository = sys.modules["gi.repository"]
stub("websockets", serve=mock.MagicMock())
stub("websockets.exceptions", ConnectionClosed=Exception)
sys.modules["websockets"].exceptions = sys.modules["websockets.exceptions"]
stub("usb_storage", get_base_dir=lambda: None, start_probe=lambda: None)

import main  # noqa: E402

# The bottom-following switches as shipped. The proportional-command
# tests below were written for a stick that scales from 1500, so they
# run with that mapping; the bottom-following section restores these.
SHIPPED_SWITCHES = (main.surf_resume_from_surface, main.surf_lookahead,
                    main.surf_stick_skip_deadzone)
main.surf_stick_skip_deadzone = False

# ---------------------------------------------------------------------------
# Fake sonar and command-capture harness
# ---------------------------------------------------------------------------


class FakeSonar:
    """Stands in for main._sonar_history during a tick.

    ``latest_speed_ms()`` and ``latest(max_age_s)`` are what the loop
    reads; ``depth_at_tow_delay`` is only used for the reported present
    altitude, so a static value there is fine for control tests.
    ``last_update_id`` returns a monotonic counter so the surf-track
    tick sees each call as a fresh sounding -- keeps the terrain half
    firing on every _tick just like the pre-split loop did, so existing
    assertions on _target_depth_m still apply.
    """

    def __init__(self, latest=(10.0, 0.5), speed=1.2, delayed=(10.5, 5.8, 0.2)):
        self._latest = latest
        self._speed = speed
        self._delayed = delayed
        self._id = 0

    def latest(self, max_age_s):
        if self._latest is None:
            return None
        depth, age = self._latest
        if age > max_age_s:
            return None
        return (depth, age)

    def latest_speed_ms(self):
        return self._speed

    def shallowest_ahead(self, pad_s=0.0):
        # Nothing shallower ahead than the newest sounding.
        return None

    def depth_at_tow_delay(self):
        return self._delayed

    def last_update_id(self):
        # Advance on every read so the loop treats each tick as a
        # fresh sounding. ``None`` when the previous ``latest`` was
        # None (nothing accepted into the ring buffer), mirroring
        # ``SonarHistory.last_update_id``.
        if self._latest is None:
            return None
        self._id += 1
        return self._id


def install_thrust_capture():
    """Replace main._set_thrust_command with a capture, returning it."""
    calls: list[tuple] = []

    def fake(direction, pwm, source):
        calls.append((direction, pwm, source))
        return True

    main._set_thrust_command = fake  # type: ignore[assignment]
    return calls


def install_thrust_operator_veto():
    """Simulate the operator owning the stick -- surf-track writes fail."""
    calls: list[tuple] = []

    def fake(direction, pwm, source):
        calls.append((direction, pwm, source))
        return source != "surftrack"  # surf-track blocked, operator ok

    main._set_thrust_command = fake  # type: ignore[assignment]
    return calls


def fresh_controller(sonar=None):
    """Return a controller in 'tracking' with sane globals + captured writes.

    Bypasses ``.enable`` so no thread is started; the harness drives
    ``_tick`` synchronously.
    """
    main._sonar_history = sonar if sonar is not None else FakeSonar()
    main.altitude_offset_m = 0.0
    main.surf_target_altitude_m = 4.0
    main.surf_deadband_m = 0.1
    main.surf_full_scale_error_m = 1.0
    main.surf_max_depth_m = 50.0
    main.tether_length_m = 0.0
    main.jog_up_pwm = 1600
    main.jog_down_pwm = 1400
    ctrl = main.SurfTrackController()
    ctrl.state = "tracking"
    ctrl.hold_reason = None
    ctrl._target_depth_m = None
    ctrl._raw_target_depth_m = None
    ctrl._last_sounding_id = None
    ctrl._last_tick_ts = None
    return ctrl


def default_vehicle(armed=True, mode=main.MODE_ALT_HOLD):
    return {"armed": armed, "custom_mode": mode, "mode_label": "ALT_HOLD",
            "depth_m": 5.0}


class FakeWriter:
    """Captures any mode changes the loop asks for (it should ask none)."""

    def __init__(self):
        self.modes: list[int] = []

    def set_mode(self, mode):
        self.modes.append(mode)
        return True

    def named_value_float(self, name, value):
        return True


WRITER = FakeWriter()
main.get_default_writer = lambda: WRITER  # type: ignore[assignment]


def servo_msg(collective_us):
    """SERVO_OUTPUT_RAW with the wings at a given collective (+ = down)."""
    return {f"servo{main.SURF_WING_SERVO_A}_raw": 1500 + collective_us,
            f"servo{main.SURF_WING_SERVO_B}_raw": 1500 - collective_us}


def drive(ctrl, *, fish_depth=5.5, sonar=None, vehicle=None,
          now=None, dt=0.5, attitude=None, servo=None, veto=False):
    """Run one _tick with the given inputs. Returns captured RC3 writes.

    ``attitude`` is ``None`` to leave ``get_towfish_attitude`` alone
    (defaults to an empty dict via the requests stub), or a dict like
    ``{"roll": 25.0, "pitch": 0.0}`` to inject a specific attitude.
    ``servo`` is a SERVO_OUTPUT_RAW dict (see :func:`servo_msg`); the
    default ``{}`` means the wing collective is unknown. ``veto`` makes
    surf-track RC3 writes fail as if the operator held the stick.
    """
    if sonar is not None:
        main._sonar_history = sonar
    if vehicle is None:
        vehicle = default_vehicle()
    calls = (install_thrust_operator_veto() if veto
             else install_thrust_capture())
    tstart = now if now is not None else 100.0
    patches = [
        mock.patch.object(main.time, "monotonic", return_value=tstart),
        mock.patch.object(main, "_get_towfish_depth_m",
                          return_value=fish_depth),
        mock.patch.object(main, "get_vehicle_status_snapshot",
                          return_value=vehicle),
        mock.patch.object(main, "_servo_output_message",
                          return_value=servo or {}),
    ]
    if attitude is not None:
        patches.append(mock.patch.object(main, "get_towfish_attitude",
                                         return_value=attitude))
    for p in patches:
        p.start()
    try:
        ctrl._tick()
    finally:
        for p in patches:
            p.stop()
    return calls


# ---------------------------------------------------------------------------
# Deadband + proportional shape
# ---------------------------------------------------------------------------
print("deadband and proportional command")

# Bottom ahead 10 m, offset 0, target alt 4 m -> commanded depth = 6 m.
# Fish already at 6 m: error 0 -> deadband -> RC3 released, no command.
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
calls = drive(ctrl, fish_depth=6.0)
check("in-deadband release", calls == [(None, main.Z_PWM_NEUTRAL, "surftrack")],
      f"got {calls}")
check("in-deadband command is None", ctrl._last_command is None)

# 1.0 m error -> full authority. Bottom 10, target alt 4, so commanded
# depth converges to 6 m; pre-seed _target_depth_m past the slew ramp so
# these tests exercise the control law, not the slew (which has its own
# test below).
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
calls = drive(ctrl, fish_depth=5.0)
check("full-scale error commands down at jog_down_pwm=1400",
      calls == [("down", main.jog_down_pwm, "surftrack")], f"got {calls}")

# Error just larger than deadband but well below full-scale should be
# clamped up to the SURF_MIN_FRAC floor rather than nearly-neutral.
# With the recovery-item tuning the floor is 0.08 and full-scale is
# wider, so the test uses a smaller deadband and a correspondingly
# small error to keep the "raw frac < floor" condition realisable.
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
main.surf_deadband_m = 0.02
main.surf_full_scale_error_m = 1.0
calls = drive(ctrl, fish_depth=5.97)  # error 0.03 m, frac would be 0.03
check("small-error frac is floored at SURF_MIN_FRAC",
      len(calls) == 1 and calls[0][0] == "down"
      and calls[0][1] == round(main.Z_PWM_NEUTRAL
                               + (main.jog_down_pwm - main.Z_PWM_NEUTRAL)
                               * main.SURF_MIN_FRAC),
      f"got {calls}")

# Direction sign: fish deeper than target -> want to go up.
# Bottom 10, target 4, cmd depth 6. Fish at 7 -> error -1 -> up, at jog_up_pwm.
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
calls = drive(ctrl, fish_depth=7.0)
check("fish deeper than commanded depth commands up",
      calls == [("up", main.jog_up_pwm, "surftrack")], f"got {calls}")

# Asymmetric authority: retune jog_up_pwm to 1700 before the tick and
# expect the tick to use the new number.
main.jog_up_pwm = 1700
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
main.jog_up_pwm = 1700
ctrl._target_depth_m = 6.0
calls = drive(ctrl, fish_depth=7.0)
check("mid-run change to jog_up_pwm takes effect next tick",
      calls == [("up", 1700, "surftrack")], f"got {calls}")

# Down authority also independent.
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
main.jog_up_pwm = 1700
main.jog_down_pwm = 1300
ctrl._target_depth_m = 6.0
calls = drive(ctrl, fish_depth=5.0)
check("asymmetric jog_down_pwm reaches the command",
      calls == [("down", 1300, "surftrack")], f"got {calls}")

# ---------------------------------------------------------------------------
# Wider deadband tolerates a bigger error before writing
# ---------------------------------------------------------------------------
print("\nreconfigurable deadband")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
main.surf_deadband_m = 0.5
calls = drive(ctrl, fish_depth=6.3)  # error +0.3 m
check("error inside larger deadband releases",
      calls == [(None, main.Z_PWM_NEUTRAL, "surftrack")], f"got {calls}")

# ---------------------------------------------------------------------------
# Hold conditions
# ---------------------------------------------------------------------------
print("\nhold conditions and their reasons")

# fish_depth = None
ctrl = fresh_controller()
drive(ctrl, fish_depth=None)
check("no depth -> 'no_depth'", ctrl.state == "holding"
      and ctrl.hold_reason == "no_depth")

# fish_depth <= SURF_SURFACE_DEPTH_M over a bottom too shallow to track
# below the surface (3.0 m bottom, 4 m target altitude)
ctrl = fresh_controller(FakeSonar(latest=(3.0, 0.5)))
drive(ctrl, fish_depth=0.3)
check("at surface over shallow water -> 'at_surface'", ctrl.state == "holding"
      and ctrl.hold_reason == "at_surface")

# disarmed
ctrl = fresh_controller()
drive(ctrl, fish_depth=5.5, vehicle=default_vehicle(armed=False))
check("disarmed -> 'disarmed'", ctrl.state == "holding"
      and ctrl.hold_reason == "disarmed")

# mode not ALT_HOLD
ctrl = fresh_controller()
drive(ctrl, fish_depth=5.5, vehicle=default_vehicle(mode=main.MODE_STABILIZE))
check("mode != ALT_HOLD -> 'mode_not_alt_hold'",
      ctrl.state == "holding"
      and ctrl.hold_reason == "mode_not_alt_hold")

# sonar stale
ctrl = fresh_controller(FakeSonar(latest=None))
drive(ctrl, fish_depth=5.5)
check("no in-range sonar -> 'sonar_stale'",
      ctrl.state == "holding" and ctrl.hold_reason == "sonar_stale")

# not underway
ctrl = fresh_controller(FakeSonar(speed=0.05))
drive(ctrl, fish_depth=5.5)
check("boat drifting -> 'not_underway'",
      ctrl.state == "holding" and ctrl.hold_reason == "not_underway")

# geometry insane: bottom shallower than fish depth
ctrl = fresh_controller(FakeSonar(latest=(4.0, 0.5)))
drive(ctrl, fish_depth=5.5)
check("bottom above fish -> 'geometry_insane'",
      ctrl.state == "holding" and ctrl.hold_reason == "geometry_insane")

# Holding releases RC3 and records no command.
ctrl = fresh_controller(FakeSonar(latest=None))
calls = drive(ctrl, fish_depth=5.5)
check("holding releases surf-track RC3",
      calls == [(None, main.Z_PWM_NEUTRAL, "surftrack")], f"got {calls}")
check("holding clears the last commanded depth",
      ctrl._target_depth_m is None)

# ---------------------------------------------------------------------------
# Resume debounce: 2 s of good conditions before tracking resumes
# ---------------------------------------------------------------------------
print("\nresume debounce")
ctrl = fresh_controller(FakeSonar(latest=None))
drive(ctrl, fish_depth=5.5, now=100.0)  # -> holding sonar_stale
check("holding entered", ctrl.state == "holding")

# Conditions clear; first tick should stay in holding while debounce runs.
good_sonar = FakeSonar(latest=(10.0, 0.5))
drive(ctrl, fish_depth=6.0, sonar=good_sonar, now=101.0)
check("still holding partway through debounce", ctrl.state == "holding")
check("debounce clock is running",
      ctrl._hold_ok_since is not None)

# After SURF_RESUME_DEBOUNCE_S the loop promotes itself.
drive(ctrl, fish_depth=6.0, sonar=good_sonar,
      now=101.0 + main.SURF_RESUME_DEBOUNCE_S + 0.01)
check("promoted to tracking after debounce", ctrl.state == "tracking")

# A flicker back to bad resets the clock -- no cumulative credit.
ctrl = fresh_controller(FakeSonar(latest=None))
drive(ctrl, fish_depth=5.5, now=100.0)
drive(ctrl, fish_depth=6.0, sonar=good_sonar, now=101.5)
drive(ctrl, fish_depth=5.5, sonar=FakeSonar(latest=None), now=102.0)
drive(ctrl, fish_depth=6.0, sonar=good_sonar, now=102.5)
# Only 0.5 s of good time -- must still be holding.
check("bad flicker resets the debounce clock", ctrl.state == "holding")

# ---------------------------------------------------------------------------
# Slew limit on the commanded depth
# ---------------------------------------------------------------------------
print("\ntarget-depth slew limit")
# Bottom = 30, target alt = 4 -> raw_target = 26. Fish at 5. First tick's
# commanded depth starts from fish_depth (5) and can only step
# SURF_TARGET_SLEW_MPS * dt in that tick.
ctrl = fresh_controller(FakeSonar(latest=(30.0, 0.5)))
drive(ctrl, fish_depth=5.0, now=200.0)
first_target = ctrl._target_depth_m
# On the first tick dt defaults to SURF_TICK_S (no prior tick).
expected_first = 5.0 + main.SURF_TARGET_SLEW_MPS * main.SURF_TICK_S
check("first tick slews from fish depth by <= tick*slew",
      abs(first_target - expected_first) < 1e-6,
      f"got {first_target} expected {expected_first}")

# Second tick: 0.5 s later, another slew step (bounded, not 21 m).
drive(ctrl, fish_depth=5.0, now=200.5)
check("second tick continues the ramp",
      abs(ctrl._target_depth_m - (first_target
                                  + main.SURF_TARGET_SLEW_MPS * 0.5)) < 1e-6,
      f"got {ctrl._target_depth_m}")

# ---------------------------------------------------------------------------
# Config clamps
# ---------------------------------------------------------------------------
print("\nconfig clamps")
check("target 0.5 -> min 1.0",
      main._sanitize_surf_target_altitude_m(0.5)
      == main.SURF_TARGET_ALTITUDE_MIN_M)
check("target 9 -> max 6.0",
      main._sanitize_surf_target_altitude_m(9.0)
      == main.SURF_TARGET_ALTITUDE_MAX_M)
check("deadband 0.001 -> min",
      main._sanitize_surf_deadband_m(0.001)
      == main.SURF_DEADBAND_MIN_M)
check("deadband 10 -> max",
      main._sanitize_surf_deadband_m(10.0)
      == main.SURF_DEADBAND_MAX_M)
check("full-scale 0.05 -> min",
      main._sanitize_surf_full_scale_error_m(0.05)
      == main.SURF_FULL_SCALE_ERROR_MIN_M)
check("full-scale 100 -> max",
      main._sanitize_surf_full_scale_error_m(100.0)
      == main.SURF_FULL_SCALE_ERROR_MAX_M)
check("max depth 1 -> min",
      main._sanitize_surf_max_depth_m(1.0)
      == main.SURF_MAX_DEPTH_MIN_M)
check("max depth 999 -> max",
      main._sanitize_surf_max_depth_m(999.0)
      == main.SURF_MAX_DEPTH_MAX_M)
check("jog up 1500 clamped up to 1501",
      main._sanitize_jog_up_pwm(1500) == main.JOG_UP_PWM_MIN)
check("jog up 2000 clamped down to 1900",
      main._sanitize_jog_up_pwm(2000) == main.JOG_UP_PWM_MAX)
check("jog down 1500 clamped down to 1499",
      main._sanitize_jog_down_pwm(1500) == main.JOG_DOWN_PWM_MAX)
check("jog down 100 clamped up to 1100",
      main._sanitize_jog_down_pwm(100) == main.JOG_DOWN_PWM_MIN)
check("NaN falls back to the default (up)",
      main._sanitize_jog_up_pwm(float("nan"))
      == main.DEFAULT_JOG_UP_PWM)
check("default jog up is 1800, clear of the THR_DZ deadzone",
      main.DEFAULT_JOG_UP_PWM == 1800)

# ---------------------------------------------------------------------------
# Operator veto: surf-track write refused, snapshot records suspension
# ---------------------------------------------------------------------------
print("\noperator veto")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
# Preseed the target past the slew ramp so this tick actually issues a
# command (raw_target = 6, fish = 5, deadband = 0.1). Without the
# preseed the first-tick slew at SURF_TICK_S puts us inside deadband
# and the write we want to see vetoed never happens.
ctrl._target_depth_m = 6.0
ctrl._raw_target_depth_m = 6.0
calls = install_thrust_operator_veto()
with mock.patch.object(main.time, "monotonic", return_value=100.0), \
     mock.patch.object(main, "_get_towfish_depth_m", return_value=5.0), \
     mock.patch.object(main, "get_vehicle_status_snapshot",
                       return_value=default_vehicle()):
    ctrl._tick()
check("surf-track write was attempted",
      any(c[2] == "surftrack" and c[0] == "down" for c in calls))
check("controller notices the veto and clears last_command",
      ctrl._last_command is None)
check("last_event says 'suspended: operator'",
      ctrl.last_event == "suspended: operator")

# ---------------------------------------------------------------------------
# Depth clamp: max_depth caps the commanded raw target
# ---------------------------------------------------------------------------
print("\nmax-depth clamp on commanded target")
main.surf_max_depth_m = 8.0
ctrl = fresh_controller(FakeSonar(latest=(30.0, 0.5)))
main.surf_max_depth_m = 8.0
# Ramp for many ticks; the target must plateau at 8, never exceed.
now = 500.0
for i in range(200):
    drive(ctrl, fish_depth=5.0, sonar=FakeSonar(latest=(30.0, 0.5)),
          now=now + i * 0.5)
check("commanded depth clamped by surf_max_depth_m",
      ctrl._target_depth_m is not None and ctrl._target_depth_m <= 8.0 + 1e-6,
      f"got {ctrl._target_depth_m}")

# ---------------------------------------------------------------------------
# Tether ceiling: 0.7 * tether_length caps the commanded raw target
# ---------------------------------------------------------------------------
print("\ntether-length ceiling")
# tether = 5 m gives an effective ceiling of 0.7 * 5 = 3.5 m even
# though surf_max_depth_m is 50 m. Sonar reads 20 m ahead, target alt
# 4 m -> raw target 16 m -> must clamp to 3.5.
ctrl = fresh_controller(FakeSonar(latest=(20.0, 0.5)))
main.surf_max_depth_m = 50.0
main.tether_length_m = 5.0
# Ramp for many ticks so the slew catches up to the raw target.
now = 700.0
for i in range(200):
    drive(ctrl, fish_depth=3.0, sonar=FakeSonar(latest=(20.0, 0.5)),
          now=now + i * 0.5)
snap = ctrl.snapshot()
check("tether ceiling clamps _target_depth_m at 0.7 * tether",
      ctrl._target_depth_m is not None and ctrl._target_depth_m <= 3.5 + 1e-6,
      f"got _target_depth_m={ctrl._target_depth_m}")
check("snapshot exposes effective depth_ceiling_m",
      snap.get("depth_ceiling_m") == 3.5,
      f"got depth_ceiling_m={snap.get('depth_ceiling_m')}")
check("snapshot flags ceiling_limited",
      snap.get("ceiling_limited") is True)
# Undo global for the tests below so they use the plain surf_max_depth_m cap.
main.tether_length_m = 0.0

# ---------------------------------------------------------------------------
# No recovery: attitude excursions never climb, and pitch is ignored
# ---------------------------------------------------------------------------
print("\nno recovery: a 25 deg roll does not climb")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
ctrl._raw_target_depth_m = 6.0
calls = drive(ctrl, fish_depth=6.0, now=800.0,
              attitude={"roll": 25.0, "pitch": 0.0})
check("still tracking on a 25 deg roll", ctrl.state == "tracking",
      f"got state={ctrl.state}")
check("no up command on a 25 deg roll",
      not any(c[0] == "up" for c in calls), f"got {calls}")
check("no recovery attributes remain",
      not any(k.startswith("_recovery") for k in vars(ctrl)))

print("\npitch never changes a decision")


def run_with_pitch(pitch):
    c = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
    c._target_depth_m = 5.0
    c._raw_target_depth_m = 5.0
    out = []
    for i in range(6):
        out.append(drive(c, fish_depth=4.0, now=850.0 + i * 0.5,
                         attitude={"roll": 0.0, "pitch": pitch}))
    return c.state, c._last_down_gate_reason, out


baseline = run_with_pitch(0.0)
same = all(run_with_pitch(p) == baseline
           for p in (-60.0, -38.0, -14.0, 25.0, 60.0))
check("state, gate and RC3 identical across pitch -60..+60", same)

# ---------------------------------------------------------------------------
# Dive gates: only ever block down
# ---------------------------------------------------------------------------
print("\ndive gate: roll past 35 deg blocks down only")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
ctrl._raw_target_depth_m = 6.0
calls = drive(ctrl, fish_depth=5.0, now=900.0,
              attitude={"roll": 40.0, "pitch": 0.0})
check("down refused while rolled",
      not any(c[0] == "down" for c in calls), f"got {calls}")
check("gate is roll_dive_block",
      ctrl._last_down_gate_reason == "roll_dive_block",
      f"got {ctrl._last_down_gate_reason}")
check("commanded depth pinned to the fish",
      ctrl._target_depth_m <= 5.0 + 1e-6, f"got {ctrl._target_depth_m}")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 3.0
ctrl._raw_target_depth_m = 3.0
calls = drive(ctrl, fish_depth=5.0, now=910.0,
              attitude={"roll": 40.0, "pitch": 0.0})
check("up toward a shallower target still allowed while rolled",
      any(c[0] == "up" for c in calls), f"got {calls}")

print("\ndive gate: saturated wings block down")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
ctrl._raw_target_depth_m = 6.0
calls = drive(ctrl, fish_depth=5.0, now=920.0, servo=servo_msg(420))
check("down refused at 420 us collective",
      not any(c[0] == "down" for c in calls), f"got {calls}")
check("gate is wings_saturated",
      ctrl._last_down_gate_reason == "wings_saturated",
      f"got {ctrl._last_down_gate_reason}")
check("snapshot reports wing_collective_us",
      ctrl.snapshot().get("wing_collective_us") == 420)
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
ctrl._target_depth_m = 6.0
ctrl._raw_target_depth_m = 6.0
calls = drive(ctrl, fish_depth=5.0, now=930.0, servo=servo_msg(200))
check("down allowed at 200 us collective",
      any(c[0] == "down" for c in calls), f"got {calls}")
check("disarmed zero outputs read as unknown, not neutral",
      main._wing_collective_us({"servo5_raw": 0, "servo6_raw": 0}) is None)

print("\nno stall gate: a slow descent keeps its down command")
# Removed 8 Dec 2026: the stall gate froze the descent for 10 s whenever
# 8 s of down command gained under 0.2 m, and tripped ~20 times at sea on
# a fish being nudged onto its target.
check("the stall gate is gone",
      not hasattr(main, "SURF_STALL_WINDOW_S") and not hasattr(main, "SURF_DOWN_HOLDOFF_S")
      and not hasattr(main.SurfTrackController, "_check_stall_locked"))
ctrl = fresh_controller(FakeSonar(latest=(20.0, 0.5)))
ctrl._target_depth_m = 15.0
ctrl._raw_target_depth_m = 15.0
t = 1000.0
calls_all = []
while t <= 1030.0:                 # 30 s of down command, no depth gained
    calls_all += drive(ctrl, fish_depth=5.0, now=t)
    t += 0.5
check("down commanded throughout 30 s without gaining depth",
      calls_all and all(c[0] == "down" for c in calls_all[-10:]), f"got {calls_all[-3:]}")
check("no gate refused it", ctrl._last_down_gate_reason is None,
      f"got {ctrl._last_down_gate_reason}")
check("and nothing commanded up", not any(c[0] == "up" for c in calls_all))

# ---------------------------------------------------------------------------
# Auto-righting hand-off (the drill itself is in test_autoright.py)
# ---------------------------------------------------------------------------
print("\nauto-righting active -> surf-track holds and stays off RC3")
ctrl = fresh_controller(FakeSonar(latest=(10.0, 0.5)))
with mock.patch.object(main._autoright, "is_active", return_value=True):
    calls = drive(ctrl, fish_depth=5.0)
check("holding/autoright", ctrl.state == "holding"
      and ctrl.hold_reason == "autoright",
      f"state={ctrl.state} reason={ctrl.hold_reason}")
check("only a surf-track release (cannot clear the drill's RC3)",
      calls == [(None, main.Z_PWM_NEUTRAL, "surftrack")], f"got {calls}")
check("never asks for a mode", not WRITER.modes, f"got {WRITER.modes}")
drive(ctrl, fish_depth=5.0, now=200.0)
drive(ctrl, fish_depth=5.0, now=200.0 + main.SURF_RESUME_DEBOUNCE_S + 0.1)
check("resumes tracking on its own debounce afterwards",
      ctrl.state == "tracking", f"got {ctrl.state}")

print("\nsnapshot keys")
snap = fresh_controller().snapshot()
check("new keys present",
      all(k in snap for k in ("wing_collective_us", "boat_speed_ms",
                              "down_gate")), f"got {sorted(snap)}")
check("rescue keys moved to auto-righting",
      not any(k.startswith("rescue") for k in snap), f"got {sorted(snap)}")
check("recovery_cooldown_s gone", "recovery_cooldown_s" not in snap)

# ---------------------------------------------------------------------------
# Speed gate: down refused when boat is stalled
# ---------------------------------------------------------------------------
print("\nspeed gate: down blocked when boat < 0.7 m/s")
sonar = FakeSonar(latest=(10.0, 0.5), speed=0.3)
ctrl = fresh_controller(sonar)
# Preseed so the tick would want to command down but the speed gate
# should refuse.
ctrl._target_depth_m = 6.0
ctrl._raw_target_depth_m = 6.0
calls = drive(ctrl, fish_depth=5.0, sonar=sonar, now=1000.0)
check("no down command written while too slow",
      not any(c[0] == "down" and c[2] == "surftrack" for c in calls),
      f"got {calls}")
# RC3 must still be released (deadband/no-command shape), and the
# snapshot must expose the reason for the operator.
check("RC3 released on speed gate",
      any(c == (None, main.Z_PWM_NEUTRAL, "surftrack") for c in calls),
      f"got {calls}")
check("_last_down_gate_reason == 'too_slow_to_dive'",
      ctrl._last_down_gate_reason == "too_slow_to_dive",
      f"got {ctrl._last_down_gate_reason}")

# ---------------------------------------------------------------------------
# Speed gate: up commands still allowed while stalled
# ---------------------------------------------------------------------------
print("\nspeed gate: up still allowed while stalled")
sonar = FakeSonar(latest=(10.0, 0.5), speed=0.3)
ctrl = fresh_controller(sonar)
# Preseed target depth shallower than fish so error < 0 -> up.
ctrl._target_depth_m = 3.0
ctrl._raw_target_depth_m = 3.0
calls = drive(ctrl, fish_depth=5.0, sonar=sonar, now=1100.0)
check("up command still issued despite low speed",
      any(c[0] == "up" and c[2] == "surftrack" for c in calls),
      f"got {calls}")

# ---------------------------------------------------------------------------
# Bottom following (8 Nov): diving back from the surface, look-ahead,
# stick mapping past ArduSub's dead zone
# ---------------------------------------------------------------------------
DEFAULT_SWITCHES = SHIPPED_SWITCHES
check("shipped: resume from surface, shallowest look-ahead, stick past the dead zone",
      SHIPPED_SWITCHES == (True, "shallowest", True), f"got {SHIPPED_SWITCHES}")


def restore_switches():
    (main.surf_resume_from_surface, main.surf_lookahead,
     main.surf_stick_skip_deadzone) = DEFAULT_SWITCHES


def park_at_surface(ctrl, sonar):
    """Track over a 3 m bottom (target 4 m above it: above the surface),
    then let the fish reach the surface."""
    sonar._latest = (3.0, 0.2)
    drive(ctrl, fish_depth=1.5, sonar=sonar, now=3000.0)
    drive(ctrl, fish_depth=0.4, sonar=sonar, now=3001.0)


print("\nresume from the surface")
main.surf_resume_from_surface = True
sonar = FakeSonar(latest=(3.0, 0.2))
ctrl = fresh_controller(sonar)
park_at_surface(ctrl, sonar)
check("parked by a too-shallow bottom", ctrl._parked_at_surface)
check("holds at the surface while the bottom stays shallow",
      ctrl.state == "holding" and ctrl.hold_reason == "at_surface",
      f"got {ctrl.state}/{ctrl.hold_reason}")
sonar._latest = (4.6, 0.2)        # wants 0.6 m: not enough margin yet
drive(ctrl, fish_depth=0.4, sonar=sonar, now=3002.0)
drive(ctrl, fish_depth=0.4, sonar=sonar, now=3005.0)
check("still holds when the bottom allows only a marginal depth",
      ctrl.hold_reason == "at_surface", f"got {ctrl.hold_reason}")
sonar._latest = (6.0, 0.2)        # wants 2 m
drive(ctrl, fish_depth=0.4, sonar=sonar, now=3006.0)
calls = drive(ctrl, fish_depth=0.4, sonar=sonar,
              now=3006.0 + main.SURF_RESUME_DEBOUNCE_S + 0.1)
check("resumes tracking once the bottom deepens",
      ctrl.state == "tracking", f"got {ctrl.state}/{ctrl.hold_reason}")
check("and commands down", any(c[0] == "down" for c in calls), f"got {calls}")

# A fish that surfaced by itself (a turn, a slack tether, an overshoot)
# over water deep enough to track in dives again: 8 Dec 2026 it waited
# 90 s at the surface at full tow speed.
sonar = FakeSonar(latest=(6.0, 0.2))
ctrl = fresh_controller(sonar)
drive(ctrl, fish_depth=0.4, sonar=sonar, now=3100.0)
calls = drive(ctrl, fish_depth=0.4, sonar=sonar,
              now=3100.0 + main.SURF_RESUME_DEBOUNCE_S + 0.1)
check("a fish that surfaced by itself over deep water dives again",
      ctrl.state == "tracking" and any(c[0] == "down" for c in calls),
      f"got {ctrl.state}/{ctrl.hold_reason} {calls}")

# The 8 Dec case: commanded just above the surface line over a 3.6 m
# bottom (target 3 m), the fish overshoots to the surface, then the
# bottom deepens to 5.6 m.
main.surf_target_altitude_m = 3.0
sonar = FakeSonar(latest=(3.6, 0.2))
ctrl = fresh_controller(sonar)
main.surf_target_altitude_m = 3.0
drive(ctrl, fish_depth=1.0, sonar=sonar, now=3200.0)
drive(ctrl, fish_depth=0.3, sonar=sonar, now=3201.0)
drive(ctrl, fish_depth=0.3, sonar=sonar, now=3204.0)
check("overshot to the surface over 3.6 m: holds while too shallow",
      ctrl.hold_reason == "at_surface", f"got {ctrl.state}/{ctrl.hold_reason}")
sonar._latest = (5.6, 0.2)
drive(ctrl, fish_depth=0.3, sonar=sonar, now=3205.0)
calls = drive(ctrl, fish_depth=0.3, sonar=sonar,
              now=3205.0 + main.SURF_RESUME_DEBOUNCE_S + 0.1)
check("and dives again once the bottom deepens to 5.6 m",
      ctrl.state == "tracking" and any(c[0] == "down" for c in calls),
      f"got {ctrl.state}/{ctrl.hold_reason} {calls}")
main.surf_target_altitude_m = 4.0

main.surf_resume_from_surface = False
sonar = FakeSonar(latest=(3.0, 0.2))
ctrl = fresh_controller(sonar)
park_at_surface(ctrl, sonar)
sonar._latest = (6.0, 0.2)
drive(ctrl, fish_depth=0.4, sonar=sonar, now=3006.0)
drive(ctrl, fish_depth=0.4, sonar=sonar, now=3010.0)
check("switch off: holds at the surface as before",
      ctrl.hold_reason == "at_surface", f"got {ctrl.hold_reason}")
restore_switches()


print("\nshallow patch: climb to the surface, hold, dive again when it deepens")
# Target 4 m above the bottom. Over 7 m of water the fish tracks at 3 m;
# the bottom shoals to 3 m (no room below the surface for 4 m of
# clearance), so the loop climbs and holds the fish at the surface; the
# bottom deepens to 7 m again and the loop dives back down.
sonar = FakeSonar(latest=(7.0, 0.2))
ctrl = fresh_controller(sonar)
drive(ctrl, fish_depth=3.0, sonar=sonar, now=4000.0)
check("over 7 m: commanded depth 3 m", abs(ctrl._target_depth_m - 3.0) < 0.6,
      f"got {ctrl._target_depth_m}")
sonar._latest = (3.0, 0.2)
calls = []
for k in range(1, 30):
    calls += drive(ctrl, fish_depth=3.0, sonar=sonar, now=4000.0 + k * 0.5)
check("bottom shoals to 3 m: commands up", any(c[0] == "up" for c in calls), f"got {calls[-3:]}")
check("toward the surface line", abs(ctrl._raw_target_depth_m - main.SURF_SURFACE_DEPTH_M) < 1e-6,
      f"got {ctrl._raw_target_depth_m}")
drive(ctrl, fish_depth=0.3, sonar=sonar, now=4020.0)
calls = drive(ctrl, fish_depth=0.3, sonar=sonar, now=4025.0)
check("at the surface over the shoal: holds, no down command",
      ctrl.hold_reason == "at_surface" and not any(c[0] == "down" for c in calls),
      f"got {ctrl.state}/{ctrl.hold_reason} {calls}")
sonar._latest = (7.0, 0.2)
drive(ctrl, fish_depth=0.3, sonar=sonar, now=4026.0)
calls = drive(ctrl, fish_depth=0.3, sonar=sonar, now=4026.0 + main.SURF_RESUME_DEBOUNCE_S + 0.1)
check("bottom deepens to 7 m: dives again",
      ctrl.state == "tracking" and any(c[0] == "down" for c in calls),
      f"got {ctrl.state}/{ctrl.hold_reason} {calls}")


class AheadSonar(FakeSonar):
    def __init__(self, ahead, **kw):
        super().__init__(**kw)
        self._ahead = ahead

    def shallowest_ahead(self, pad_s=0.0):
        return self._ahead


print("\nlook-ahead: newest vs shallowest between fish and boat")
for mode, want in (("newest", 3.0), ("shallowest", main.SURF_SURFACE_DEPTH_M)):
    main.surf_lookahead = mode
    sonar = AheadSonar(4.0, latest=(7.0, 0.2))
    ctrl = fresh_controller(sonar)
    drive(ctrl, fish_depth=3.0, sonar=sonar, now=3200.0)
    check(f"{mode}: raw target {want} m", abs(ctrl._raw_target_depth_m - want) < 1e-6,
          f"got {ctrl._raw_target_depth_m}")
restore_switches()

hist = main.SonarHistory()
with mock.patch.object(main.time, "monotonic", side_effect=[100.0, 104.0, 108.0, 110.0]):
    hist.sample_once({"distance_m": 4.0, "in_range": True, "signal_quality": 100,
                      "last_update": 1}, 1.0)
    hist.sample_once({"distance_m": 7.0, "in_range": True, "signal_quality": 100,
                      "last_update": 2}, 1.0)
    hist.sample_once({"distance_m": 7.1, "in_range": True, "signal_quality": 100,
                      "last_update": 3}, 1.0)
    with mock.patch.object(hist, "tow_delay_s", return_value=6.0):
        got = hist.shallowest_ahead(pad_s=2.0)     # window from 102 s
check("shallowest_ahead covers the fish-to-boat window only",
      got == 7.0, f"got {got}")
with mock.patch.object(main.time, "monotonic", return_value=110.0), \
        mock.patch.object(hist, "tow_delay_s", return_value=8.0):
    got = hist.shallowest_ahead(pad_s=2.0)         # window from 100 s
check("and includes a coral head the fish has not passed", got == 4.0, f"got {got}")
with mock.patch.object(main.time, "monotonic", return_value=111.0):
    hist.sample_once({"distance_m": 85.0, "in_range": True, "signal_quality": 40,
                      "last_update": 4}, 1.0)
check("low-quality packets never reach the buffer",
      len(hist._samples) == 3 and all(s[1] < 30 for s in hist._samples),
      f"got {list(hist._samples)}")

print("\nstick mapping past the dead zone")
for skip, up_want, dn_want in ((False, 1650, 1400), (True, 1700, 1350)):
    main.surf_stick_skip_deadzone = skip
    sonar = FakeSonar(latest=(10.0, 0.2))
    ctrl = fresh_controller(sonar)
    main.jog_up_pwm, main.jog_down_pwm = 1800, 1300
    ctrl._target_depth_m = ctrl._raw_target_depth_m = 6.0
    calls = drive(ctrl, fish_depth=6.5, sonar=sonar, now=3300.0)   # 0.5 m too deep
    up = [c[1] for c in calls if c[0] == "up"]
    check(f"skip={skip}: half error up -> {up_want}", up == [up_want], f"got {calls}")
    ctrl = fresh_controller(sonar)
    main.jog_up_pwm, main.jog_down_pwm = 1800, 1300
    ctrl._target_depth_m = ctrl._raw_target_depth_m = 6.0
    calls = drive(ctrl, fish_depth=5.5, sonar=sonar, now=3400.0)   # 0.5 m too shallow
    dn = [c[1] for c in calls if c[0] == "down"]
    check(f"skip={skip}: half error down -> {dn_want}", dn == [dn_want], f"got {calls}")
restore_switches()

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {FAILURES}")
    raise SystemExit(1)
print("all checks passed")
