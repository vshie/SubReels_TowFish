#!/usr/bin/env python3
"""Exercise the towfish parameter targets and the enforcement pass.

Two things are worth testing here and neither needs a vehicle.

The specs are data, so the tests assert the properties that make the data
safe rather than restating the numbers: every target inside its own
envelope, no duplicates, every towfish spec explaining itself, and the
sanitiser clamping anything a hand-edited config could contain.

The enforcement pass is a state machine over a mocked ParamClient. The
behaviour that matters is what mission 241 lacked: a parameter found off
target gets rewritten, one already on target is left alone (an EEPROM
cycle is not free), an armed fish defers the whole pass rather than
moving the wings mid-tow, and an unreachable autopilot is a failure the
worker will retry rather than a success it reports.

Run with: python3 test_towfish_params.py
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
from mavlink_params import ParamReadError  # noqa: E402


# ---------------------------------------------------------------------------
# Fake ParamClient
# ---------------------------------------------------------------------------


class FakeClient:
    """Mimics ParamClient over an in-memory parameter store.

    ``vehicle_values`` is the autopilot's side of the wire, so a write
    mutates it and the next read sees the new value -- which is what lets
    a test assert that enforcement converged rather than merely issued a
    POST. ``writes`` records the order so "did not rewrite an
    already-correct parameter" is checkable.
    """

    def __init__(self, vehicle_values, reachable=True, fail=()):
        self.vehicle_values = dict(vehicle_values)
        self.reachable = reachable
        self.fail = set(fail)
        self.writes = []
        self.reads = []

    def is_reachable(self, timeout_s=1.5):
        return self.reachable

    def read(self, name, timeout_s=3.0):
        self.reads.append(name)
        if name in self.fail:
            raise ParamReadError(f"no PARAM_VALUE for {name}")
        return {"name": name, "value": self.vehicle_values.get(name),
                "type": "MAV_PARAM_TYPE_REAL32", "index": 0, "count": 1}

    def write(self, name, value, param_type=None, timeout_s=5.0):
        self.writes.append((name, value))
        if name in self.fail:
            raise ParamReadError(f"no PARAM_VALUE ack for {name}")
        self.vehicle_values[name] = float(value)
        return {"name": name, "value": float(value),
                "type": "MAV_PARAM_TYPE_REAL32", "index": 0, "count": 1}


def towfish_names():
    return [s["name"] for s in main.PARAM_SPECS if s["vehicle"] == "towfish"]


def run_worker(kind, names, client, armed=False):
    """Drive _param_worker synchronously with a faked vehicle."""
    with mock.patch.object(main, "_param_client", return_value=client), \
         mock.patch.object(main, "_cached_heartbeat_snapshot",
                           return_value={"armed": armed, "custom_mode": 2,
                                         "mode_label": "ALT_HOLD"}):
        main._param_worker(kind, names)
    return dict(main._param_job)


def reset_param_state():
    with main._param_lock:
        main._param_readings.clear()
        main._param_job.update({
            "running": False, "kind": None, "total": 0, "done": 0,
            "current": None, "started_at": None, "finished_at": None,
            "message": None, "corrections": [], "deferred": False,
            "failures": 0,
        })
        main._param_enforce_last.update({
            "state": "pending", "checked": 0, "corrections": [],
            "failures": 0, "message": None, "finished_at": None,
        })


# ---------------------------------------------------------------------------
print("\nspec envelope")
# ---------------------------------------------------------------------------

names = [s["name"] for s in main.PARAM_SPECS]
check("no duplicate parameter names", len(names) == len(set(names)),
      f"dupes: {[n for n in names if names.count(n) > 1]}")

for spec in main.PARAM_SPECS:
    name = spec["name"]
    check(f"{name}: target within [min, max]",
          spec["min"] <= spec["default"] <= spec["max"],
          f"{spec['min']} <= {spec['default']} <= {spec['max']}")
    check(f"{name}: vehicle is known", spec["vehicle"] in main.PARAM_VEHICLES)
    check(f"{name}: has a description", bool(spec.get("desc", "").strip()))
    presets = spec.get("presets")
    if presets:
        check(f"{name}: presets within envelope",
              all(spec["min"] <= p <= spec["max"] for p in presets),
              f"{presets} vs [{spec['min']}, {spec['max']}]")

check("DEFAULT_PARAM_TARGETS covers every spec",
      set(main.DEFAULT_PARAM_TARGETS) == set(names))

# ---------------------------------------------------------------------------
print("\ncontrol-surface corrections are present and point away from stock")
# ---------------------------------------------------------------------------

# The stock ArduSub value each of these is correcting, straight off the
# mission 241 parameter dump. The test is that the target actually
# differs -- a spec whose target equals the stock value corrects nothing.
# Values the survey itself arrived at: we hold these rather than change
# them, so target == as-flown is correct and the console shows no arrow.
PRESERVED = {"ATC_RAT_RLL_P", "RNGFND1_MAX", "THR_DZ",
             # Already where the logged-position feed needs them on 8 Dec.
             "EK3_SRC1_POSXY", "EK3_SRC1_VELZ", "ARMING_SKIPCHK"}

for name, flown in main.PARAM_AS_FLOWN.items():
    spec = main.PARAM_SPECS_BY_NAME.get(name)
    check(f"{name}: spec exists", spec is not None)
    if spec is None:
        continue
    check(f"{name}: as-flown value is carried on the spec",
          spec.get("as_flown") == flown)
    same = main._param_matches(spec, flown, spec["default"])
    if name in PRESERVED:
        check(f"{name}: preserved at the value the survey reached",
              same is True, f"target {spec['default']:g} != flown {flown:g}")
    else:
        check(f"{name}: target differs from the {flown:g} it flew",
              same is False, f"target {spec['default']:g} == flown")

check("every towfish spec records what it flew",
      all(s.get("as_flown") is not None
          for s in main.PARAM_SPECS if s["vehicle"] == "towfish"),
      "missing: " + ", ".join(s["name"] for s in main.PARAM_SPECS
                              if s["vehicle"] == "towfish"
                              and s.get("as_flown") is None))

# ---------------------------------------------------------------------------
print("\nenforcement scope")
# ---------------------------------------------------------------------------

check("every towfish parameter is enforced",
      all(s["enforce"] for s in main.PARAM_SPECS
          if s["vehicle"] == "towfish"))
check("RNGFND1_MAX is enforced even though it lives on the boat",
      main.PARAM_SPECS_BY_NAME["RNGFND1_MAX"]["enforce"] is True)
check("the boat's survey preferences are not enforced",
      all(s["enforce"] is False for s in main.PARAM_SPECS
          if s["vehicle"] == "boat" and s["name"] != "RNGFND1_MAX"),
      "enforced: " + ", ".join(s["name"] for s in main.PARAM_SPECS
                               if s["vehicle"] == "boat" and s["enforce"]
                               and s["name"] != "RNGFND1_MAX"))
check("ATC_RAT_RLL_P is managed so a reflash cannot undo the field tuning",
      "ATC_RAT_RLL_P" in main.PARAM_SPECS_BY_NAME)
check("ATC_RAT_RLL_P holds the value the survey ended on",
      main.PARAM_SPECS_BY_NAME["ATC_RAT_RLL_P"]["default"] == 0.04)

# The two that caused the mission-241 dive behaviour specifically.
check("PILOT_SPEED_DN is set explicitly, not left at 0",
      main.PARAM_SPECS_BY_NAME["PILOT_SPEED_DN"]["default"] > 0)
check("PILOT_SPEED_DN target is no faster than the wing can manage",
      main.PARAM_SPECS_BY_NAME["PILOT_SPEED_DN"]["default"] <= 30.0)
check("MOT_THST_EXPO target linearises the servo",
      main.PARAM_SPECS_BY_NAME["MOT_THST_EXPO"]["default"] == 0.0)

# Retired on evidence: the servos take out-of-range PWM without
# complaint and have no end stops, so capping MOT_PWM would only be a
# blunt gain cut; and throttle_hover measured nearer 0.31 than the 0.5
# mixer neutral would imply, so pinning it is worse than letting the
# autopilot learn it.
for name in ("MOT_PWM_MIN", "MOT_PWM_MAX", "MOT_HOVER_LEARN",
             "MOT_THST_HOVER"):
    check(f"{name} is not enforced", name not in main.PARAM_SPECS_BY_NAME)

# ---------------------------------------------------------------------------
print("\ntarget sanitisation")
# ---------------------------------------------------------------------------

clamped = main._sanitize_param_targets({"PILOT_SPEED_DN": 999.0})
check("over-max target is clamped to the spec max",
      clamped["PILOT_SPEED_DN"] == main.PARAM_SPECS_BY_NAME["PILOT_SPEED_DN"]["max"],
      f"got {clamped['PILOT_SPEED_DN']}")

clamped = main._sanitize_param_targets({"MOT_THST_EXPO": -5.0})
check("under-min target is clamped to the spec min",
      clamped["MOT_THST_EXPO"] == main.PARAM_SPECS_BY_NAME["MOT_THST_EXPO"]["min"],
      f"got {clamped['MOT_THST_EXPO']}")

clamped = main._sanitize_param_targets({"NOT_A_PARAM": 1.0})
check("unknown name is dropped", "NOT_A_PARAM" not in clamped)

clamped = main._sanitize_param_targets({"PSC_D_JERK": "not a number"})
check("non-numeric falls back to the shipped default",
      clamped["PSC_D_JERK"] == main.PARAM_SPECS_BY_NAME["PSC_D_JERK"]["default"])

check("garbage input yields the full default map",
      main._sanitize_param_targets(None) == main.DEFAULT_PARAM_TARGETS)

# ---------------------------------------------------------------------------
print("\nsaved targets reconcile against the shipped recommendations")
# ---------------------------------------------------------------------------

# The bug this guards: the config persists the whole target map, so a
# saved value used to shadow the shipped default forever. A saved
# ATC_RAT_RLL_D of 0 outlived a shipped 0.0072 and was written to the
# vehicle as 0, leaving no roll rate damping at all.
SHIPPED = main.DEFAULT_PARAM_TARGETS

# 1. Legacy config: no baseline, so intent is unknowable and the shipped
#    set wins. This is the exact map that was on the vehicle.
legacy = dict(SHIPPED)
legacy.update({"ATC_ANG_RLL_P": 3.0, "ATC_RAT_RLL_D": 0.0,
               "ATC_RAT_RLL_FLTE": 0.0, "ATC_RAT_RLL_FLTD": 2.0,
               "TURN_RADIUS": 3.5})
got = main._reconcile_saved_targets(legacy, None)
check("legacy: stale roll targets do not survive",
      got["ATC_RAT_RLL_D"] == SHIPPED["ATC_RAT_RLL_D"],
      f"got {got['ATC_RAT_RLL_D']}")
check("legacy: every shipped recommendation is adopted",
      all(got[n] == SHIPPED[n] for n in SHIPPED),
      "differs: " + ", ".join(n for n in SHIPPED if got[n] != SHIPPED[n]))
sup = {s["name"]: s for s in main._param_supersessions}
check("legacy: superseded values are recorded, not silently dropped",
      set(sup) == {"ATC_ANG_RLL_P", "ATC_RAT_RLL_D", "ATC_RAT_RLL_FLTE",
                   "ATC_RAT_RLL_FLTD", "TURN_RADIUS"},
      str(sorted(sup)))
check("legacy: a superseded record keeps the value that was lost",
      sup["TURN_RADIUS"]["saved"] == 3.5
      and sup["TURN_RADIUS"]["shipped"] == SHIPPED["TURN_RADIUS"])

# 2. Config saved against a known baseline: a value equal to the default
#    of its day was never edited, so a newer default supersedes it.
prior = dict(SHIPPED)
prior["ATC_RAT_RLL_D"] = 0.0001          # what we used to recommend
saved = dict(SHIPPED)
saved["ATC_RAT_RLL_D"] = 0.0001          # operator never touched it
got = main._reconcile_saved_targets(saved, prior)
check("untouched value adopts the newer recommendation",
      got["ATC_RAT_RLL_D"] == SHIPPED["ATC_RAT_RLL_D"],
      f"got {got['ATC_RAT_RLL_D']}")

# 3. Same baseline, but the operator did edit it: that survives.
saved = dict(SHIPPED)
saved["ATC_RAT_RLL_D"] = 0.0055          # deliberate, differs from prior
got = main._reconcile_saved_targets(saved, prior)
check("deliberate edit survives an upgrade",
      got["ATC_RAT_RLL_D"] == 0.0055, f"got {got['ATC_RAT_RLL_D']}")
check("a surviving edit is not reported as superseded",
      "ATC_RAT_RLL_D" not in {s["name"] for s in main._param_supersessions})

# 4. An edit made against the current shipped set survives untouched.
saved = dict(SHIPPED)
saved["PILOT_SPEED_DN"] = 12.0
got = main._reconcile_saved_targets(saved, dict(SHIPPED))
check("edit against the current baseline survives",
      got["PILOT_SPEED_DN"] == 12.0, f"got {got['PILOT_SPEED_DN']}")

# 5. Out-of-envelope saved values are still clamped on the way through.
saved = dict(SHIPPED)
saved["PILOT_SPEED_DN"] = 9999.0
got = main._reconcile_saved_targets(saved, dict(SHIPPED))
check("a surviving edit is still clamped to the envelope",
      got["PILOT_SPEED_DN"] == main.PARAM_SPECS_BY_NAME["PILOT_SPEED_DN"]["max"],
      f"got {got['PILOT_SPEED_DN']}")

check("no saved map at all yields the shipped set",
      main._reconcile_saved_targets(None, None) == SHIPPED)
check("nothing is reported superseded when there was nothing saved",
      main._param_supersessions == [])

# ---------------------------------------------------------------------------
print("\nenforcement corrects drift")
# ---------------------------------------------------------------------------

reset_param_state()
tf = towfish_names()
# Vehicle is on target everywhere except the two that mattered.
on_target = {n: main.param_targets[n] for n in tf}
drifted = dict(on_target)
drifted["PILOT_SPEED_DN"] = 0.0
drifted["ATC_RAT_RLL_D"] = 0.0004

client = FakeClient(drifted)
job = run_worker("enforce", tf, client)

corrected = {c["name"] for c in job["corrections"]}
check("both drifted parameters were corrected",
      corrected == {"PILOT_SPEED_DN", "ATC_RAT_RLL_D"},
      f"got {sorted(corrected)}")
check("only the drifted parameters were written",
      {n for n, _ in client.writes} == {"PILOT_SPEED_DN", "ATC_RAT_RLL_D"},
      f"wrote {sorted(n for n, _ in client.writes)}")
check("every towfish parameter was read",
      set(client.reads) == set(tf))
check("vehicle converged on the targets",
      all(main._param_matches(main.PARAM_SPECS_BY_NAME[n],
                              client.vehicle_values[n],
                              main.param_targets[n]) for n in tf))
check("correction records the before value",
      next(c for c in job["corrections"]
           if c["name"] == "ATC_RAT_RLL_D")["was"] == 0.0004)
check("no failures reported", job["failures"] == 0, str(job["failures"]))
check("enforce snapshot state is ok",
      main._param_enforce_snapshot()["state"] == "ok")

# ---------------------------------------------------------------------------
print("\nenforcement leaves a correct vehicle alone")
# ---------------------------------------------------------------------------

reset_param_state()
client = FakeClient(on_target)
job = run_worker("enforce", tf, client)
check("nothing written when already on target", client.writes == [],
      f"wrote {client.writes}")
check("message says so", "already on target" in (job["message"] or ""),
      job["message"] or "")
check("snapshot still ok", main._param_enforce_snapshot()["state"] == "ok")

# ---------------------------------------------------------------------------
print("\nenforcement stands down on an armed fish")
# ---------------------------------------------------------------------------

reset_param_state()
client = FakeClient(drifted)
job = run_worker("enforce", tf, client, armed=True)
check("armed fish is never written to", client.writes == [],
      f"wrote {client.writes}")
check("armed fish is not even read", client.reads == [])
check("job reports deferred", job["deferred"] is True)
check("message names the reason", "armed" in (job["message"] or "").lower(),
      job["message"] or "")
check("snapshot state is deferred",
      main._param_enforce_snapshot()["state"] == "deferred")
check("deferred pass reports failures so the worker retries",
      job["failures"] == len(tf), str(job["failures"]))

# An apply triggered by the operator is a deliberate act, so the armed
# gate must not silently swallow it.
reset_param_state()
client = FakeClient(drifted)
run_worker("apply", tf, client, armed=True)
check("operator apply still writes while armed",
      len(client.writes) == len(tf), f"wrote {len(client.writes)}")

# The armed gate is about the fish's mixer, so it must not hold up the
# boat's echosounder range.
reset_param_state()
mixed = dict(on_target)
mixed["RNGFND1_MAX"] = 7.0
client = FakeClient(mixed)
job = run_worker("enforce", tf + ["RNGFND1_MAX"], client, armed=True)
check("armed fish defers but the boat's RNGFND1_MAX is still enforced",
      [n for n, _ in client.writes] == ["RNGFND1_MAX"],
      f"wrote {client.writes}")
check("the deferred towfish half is still reported deferred",
      job["deferred"] is True)

# ---------------------------------------------------------------------------
print("\nenforcement treats an unreachable autopilot as a failure")
# ---------------------------------------------------------------------------

reset_param_state()
client = FakeClient(drifted, reachable=False)
job = run_worker("enforce", tf, client)
check("nothing written", client.writes == [])
check("failures equal the batch size", job["failures"] == len(tf),
      str(job["failures"]))
check("not marked deferred", job["deferred"] is False)
check("snapshot state is failed",
      main._param_enforce_snapshot()["state"] == "failed")
check("per-parameter error explains why",
      "not responding" in (main._param_readings[tf[0]]["error"] or ""),
      main._param_readings[tf[0]]["error"] or "")

# ---------------------------------------------------------------------------
print("\na single unreadable parameter does not sink the batch")
# ---------------------------------------------------------------------------

reset_param_state()
client = FakeClient(drifted, fail={"MOT_THST_EXPO"})
job = run_worker("enforce", tf, client)
check("one failure recorded", job["failures"] == 1, str(job["failures"]))
check("the other drifted parameters were still corrected",
      {c["name"] for c in job["corrections"]}
      == {"PILOT_SPEED_DN", "ATC_RAT_RLL_D"},
      f"got {sorted(c['name'] for c in job['corrections'])}")
check("snapshot state is failed", main._param_enforce_snapshot()["state"] == "failed")

# ---------------------------------------------------------------------------
print("\nretries narrow to what is still unconfirmed")
# ---------------------------------------------------------------------------

# The fish is routinely powered before the boat, so a retry must not drag
# the whole set through another pass because one vehicle was late.
reset_param_state()
half = dict(on_target)
half["RNGFND1_MAX"] = 7.0
client = FakeClient(half, fail={"RNGFND1_MAX"})
all_enforced = [s["name"] for s in main.PARAM_SPECS if s["enforce"]]
run_worker("enforce", all_enforced, client)
pending = main._param_enforce_pending(all_enforced)
check("only the unreachable parameter is retried", pending == ["RNGFND1_MAX"],
      f"pending {pending}")

# Once it answers, nothing is pending and the worker stops.
reset_param_state()
client = FakeClient(half)
run_worker("enforce", all_enforced, client)
check("nothing pending once every parameter reads back on target",
      main._param_enforce_pending(all_enforced) == [],
      str(main._param_enforce_pending(all_enforced)))

# A parameter that read back a wrong value counts as pending even when
# no error was raised -- a silent clamp must not look like success.
reset_param_state()


class StubbornClient(FakeClient):
    def write(self, name, value, param_type=None, timeout_s=5.0):
        self.writes.append((name, value))
        # ArduPilot clamped it, or something else owns the parameter.
        self.vehicle_values[name] = 0.0
        return {"name": name, "value": 0.0, "type": None,
                "index": 0, "count": 1}


client = StubbornClient(drifted)
run_worker("enforce", tf, client)
check("a value that would not stick stays pending",
      "ATC_RAT_RLL_D" in main._param_enforce_pending(tf),
      str(main._param_enforce_pending(tf)))

# ---------------------------------------------------------------------------
print("\nsnapshot shape")
# ---------------------------------------------------------------------------

import json  # noqa: E402

snap = main._param_enforce_snapshot()
check("enforce snapshot is JSON-serialisable",
      isinstance(json.dumps(snap), str))
check("enforce snapshot has the expected keys",
      set(snap) == {"state", "checked", "corrections", "failures",
                    "message", "finished_at"},
      str(sorted(snap)))
snap["corrections"].append("mutated")
check("snapshot is a copy, not the live dict",
      main._param_enforce_snapshot()["corrections"] != snap["corrections"])

reset_param_state()
with mock.patch.object(main, "_boat_vehicle_ids", return_value=(1, 1)):
    full = main._param_snapshot()
check("/params still lists every spec",
      len(full["params"]) == len(main.PARAM_SPECS))
check("/params is JSON-serialisable", isinstance(json.dumps(full), str))
check("/params carries as_flown so the console can show the conversion",
      all(row["as_flown"] == main.PARAM_AS_FLOWN[row["name"]]
          for row in full["params"] if row["name"] in main.PARAM_AS_FLOWN))
check("/params says which parameters are enforced",
      {r["name"] for r in full["params"] if r["enforce"]}
      == {s["name"] for s in main.PARAM_SPECS if s["enforce"]})
check("/params exposes superseded saved values",
      isinstance(full.get("superseded"), list))
check("/params flags nothing as overridden when targets are the shipped set",
      all(row["overridden"] is False for row in full["params"]),
      "flagged: " + ", ".join(r["name"] for r in full["params"]
                              if r["overridden"]))

saved_targets = main.param_targets
try:
    main.param_targets = dict(main.DEFAULT_PARAM_TARGETS)
    main.param_targets["PILOT_SPEED_DN"] = 11.0
    with mock.patch.object(main, "_boat_vehicle_ids", return_value=(1, 1)):
        drifted_snap = main._param_snapshot()
    row = next(r for r in drifted_snap["params"]
               if r["name"] == "PILOT_SPEED_DN")
    check("a diverging saved target is flagged overridden",
          row["overridden"] is True)
    check("only the diverging one is flagged",
          sum(1 for r in drifted_snap["params"] if r["overridden"]) == 1)
finally:
    main.param_targets = saved_targets

# ---------------------------------------------------------------------------
print("\nroll angle gain: a softer default and a loud warning at 0")
# ---------------------------------------------------------------------------

# 0 left nothing levelling the fish; the 4 Nov tow rolled it inverted in
# every hairpin turn. The shipped value is now 1.5.
check("ATC_ANG_RLL_P ships at 1.5",
      SHIPPED["ATC_ANG_RLL_P"] == 1.5, f"got {SHIPPED['ATC_ANG_RLL_P']}")

# THR_DZ 0 let SURF TRACK's small corrections act but cost the roll
# controller wing in hairpins (sim, 6 Nov): held at the flown 100, enforced
# so it cannot drift.
dz = next(s for s in main.PARAM_SPECS if s["name"] == "THR_DZ")
check("THR_DZ held at the flown 100 and enforced",
      SHIPPED["THR_DZ"] == 100.0 and dz["enforce"] and dz["as_flown"] == 100.0,
      f"got {SHIPPED.get('THR_DZ')}, enforce={dz.get('enforce')}")

# An install that saved the old 0 untouched picks up the new default.
prior = dict(SHIPPED)
prior["ATC_ANG_RLL_P"] = 0.0
saved = dict(SHIPPED)
saved["ATC_ANG_RLL_P"] = 0.0
got = main._reconcile_saved_targets(saved, prior)
check("an untouched saved 0 adopts 1.5", got["ATC_ANG_RLL_P"] == 1.5,
      f"got {got['ATC_ANG_RLL_P']}")

saved_targets = main.param_targets
saved_watch = dict(main._roll_p_reading)
saved_reading = main._param_readings.get("ATC_ANG_RLL_P")
try:
    main.param_targets = dict(SHIPPED)
    main._roll_p_reading.update({"value": 0.0, "read_at": "t"})
    warn = main.roll_p_warning_snapshot()
    check("fish reading 0 -> danger",
          warn["level"] == "danger" and warn["source"] == "vehicle", str(warn))
    check("warning explains the turn/inversion risk",
          "inverted" in (warn["message"] or ""))

    main._roll_p_reading.update({"value": 1.5})
    warn = main.roll_p_warning_snapshot()
    check("fish reading 1.5 with a 1.5 target -> no warning",
          warn["level"] is None, str(warn))

    main.param_targets = dict(SHIPPED, ATC_ANG_RLL_P=0.0)
    warn = main.roll_p_warning_snapshot()
    check("fish fine but saved target 0 -> danger (boot would write it)",
          warn["level"] == "danger"
          and "enforcement" in (warn["message"] or ""), str(warn))

    main._roll_p_reading.update({"value": None})
    main._param_readings.pop("ATC_ANG_RLL_P", None)
    warn = main.roll_p_warning_snapshot()
    check("no reading falls back to the saved target",
          warn["source"] == "target" and warn["level"] == "danger", str(warn))
finally:
    main.param_targets = saved_targets
    main._roll_p_reading.clear()
    main._roll_p_reading.update(saved_watch)
    if saved_reading is not None:
        main._param_readings["ATC_ANG_RLL_P"] = saved_reading

# ---------------------------------------------------------------------------
print("\nlogged position: bit-wise ARMING_SKIPCHK and the restart flag")
# ---------------------------------------------------------------------------

skip = main.PARAM_SPECS_BY_NAME["ARMING_SKIPCHK"]
check("GPS-lock bit already set counts as on target",
      main._param_matches(skip, 16776767.0, 8.0) is True)
check("-1 (skip everything) counts as on target",
      main._param_matches(skip, -1.0, 8.0) is True)
check("bit missing is off target", main._param_matches(skip, 4.0, 8.0) is False)
check("write keeps the other bits", main._param_write_value(skip, 4.0, 8.0) == 12.0)
check("write from 0 sets just the bit", main._param_write_value(skip, 0.0, 8.0) == 8.0)
try:
    main._param_write_value(skip, float((1 << 25) + 1), 8.0)
    check("a value float32 cannot carry is refused", False)
except ValueError:
    check("a value float32 cannot carry is refused", True)
check("plain specs write the target unchanged",
      main._param_write_value(main.PARAM_SPECS_BY_NAME["GPS1_TYPE"], 1.0, 14.0) == 14.0)
for name in ("GPS1_TYPE", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_VELZ",
             "ARMING_SKIPCHK"):
    check(f"{name} is enforced on the fish",
          main.PARAM_SPECS_BY_NAME[name]["enforce"]
          and main.PARAM_SPECS_BY_NAME[name]["vehicle"] == "towfish")
check("only GPS1_TYPE needs a restart",
      [s["name"] for s in main.PARAM_SPECS if s.get("reboot")] == ["GPS1_TYPE"])

flags = []
saved_targets = main.param_targets
main.param_targets = dict(main.DEFAULT_PARAM_TARGETS)
try:
    with mock.patch.object(main, "_flag_autopilot_restart", side_effect=flags.append):
        reset_param_state()
        # As the fish flew on 8 Dec.
        fish = FakeClient({n: main.PARAM_AS_FLOWN.get(n, main.DEFAULT_PARAM_TARGETS[n])
                           for n in towfish_names()})
        run_worker("enforce", towfish_names(), fish)
        check("enforcement switches GPS1_TYPE to MAVLink",
              fish.vehicle_values["GPS1_TYPE"] == 14.0)
        check("enforcement turns the EKF off GPS velocity",
              fish.vehicle_values["EK3_SRC1_VELXY"] == 0.0)
        check("the fish's other skipped checks are untouched",
              fish.vehicle_values["ARMING_SKIPCHK"] == 16776767.0
              and not any(n == "ARMING_SKIPCHK" for n, _ in fish.writes))
        check("changing GPS1_TYPE raises the restart flag", flags == ["GPS1_TYPE"],
              str(flags))

        flags.clear()
        run_worker("enforce", towfish_names(), fish)
        check("a second pass changes nothing and flags nothing",
              flags == [], str(flags))

        flags.clear()
        armed = FakeClient({"GPS1_TYPE": 1.0})
        run_worker("enforce", ["GPS1_TYPE"], armed, armed=True)
        check("armed: GPS1_TYPE deferred, no flag",
              armed.writes == [] and flags == [])

        flags.clear()
        bare = FakeClient({"ARMING_SKIPCHK": 0.0, "GPS1_TYPE": 14.0})
        run_worker("apply", ["ARMING_SKIPCHK", "GPS1_TYPE"], bare)
        check("apply sets the GPS-lock bit", bare.vehicle_values["ARMING_SKIPCHK"] == 8.0)
        check("apply of an unchanged GPS1_TYPE raises no flag", flags == [], str(flags))
finally:
    main.param_targets = saved_targets
    reset_param_state()

# ---------------------------------------------------------------------------
print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all towfish parameter checks passed")
