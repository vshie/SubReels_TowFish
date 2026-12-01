"""The boat's logged GPS track as a prescribed tow point (NED, metres).

The track is resampled to 10 Hz, converted to a local tangent plane about the
run's home, and smoothed over 1 s so 5-10 Hz GPS steps do not hit the cable
as impulses. Velocity is the derivative of the smoothed track.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone

import numpy as np

from .frames import ll_to_ne
from .logs import load_boat, utc_offset

HST = timezone(timedelta(hours=-10))


@dataclass
class BoatTrack:
    t: np.ndarray          # boat boot seconds
    n: np.ndarray
    e: np.ndarray
    vn: np.ndarray
    ve: np.ndarray
    speed: np.ndarray
    lat0: float
    lon0: float
    heading0_deg: float
    utc_off: float
    attach_height: float
    # Boat times at which ArduRover reached a mission waypoint (its
    # MISSION_CURRENT advanced). Drives the boat-navigation stub the
    # extension's auto-righting reads.
    wp_times: list = field(default_factory=list)
    # Wave motion of the tow point from the boat's IMU (load_track(...,
    # motion=True)): heave (m, + down) and its rate, on the track's time
    # base. None = a flat sea.
    heave: np.ndarray | None = None
    heave_rate: np.ndarray | None = None

    def state(self, t_boat: float):
        """(pos NED, vel NED) of the boat tow point at a boat boot time."""
        z, w = -self.attach_height, 0.0
        if self.heave is not None:
            z += float(np.interp(t_boat, self.t, self.heave))
            w = float(np.interp(t_boat, self.t, self.heave_rate))
        pos = np.array([np.interp(t_boat, self.t, self.n),
                        np.interp(t_boat, self.t, self.e), z])
        vel = np.array([np.interp(t_boat, self.t, self.vn),
                        np.interp(t_boat, self.t, self.ve), w])
        return pos, vel

    def hst(self, t_boat: float) -> str:
        return datetime.fromtimestamp(t_boat + self.utc_off, HST).strftime("%H:%M:%S")


# The day 'HH:MM' times refer to (HST); run.py --date changes it for other logs.
LOG_DATE = (2026, 11, 4)


def parse_time(s: str, utc_off: float) -> float:
    """'HH:MM[:SS]' (HST, on LOG_DATE), 'YYYY-MM-DD HH:MM[:SS]' (HST), or plain
    boat boot seconds -> boot seconds."""
    if ":" not in s:
        return float(s)
    day = LOG_DATE
    if " " in s.strip():
        d, s = s.strip().split(" ", 1)
        day = tuple(int(x) for x in d.split("-"))
    parts = [int(p) for p in s.split(":")]
    hh, mm = parts[0], parts[1]
    ss = parts[2] if len(parts) > 2 else 0
    dt = datetime(*day, hh, mm, ss, tzinfo=HST)
    return dt.timestamp() - utc_off


def boat_heave(boat_bin=None, band=(0.15, 1.0)):
    """(t, heave m + down, heave rate m/s) of the boat from its IMU.

    Vertical specific force, gravity removed, band-passed to wave periods
    of 1-6.7 s and integrated twice in the frequency domain. Small-angle:
    the boat's z-axis is taken as vertical. The low edge matters: double
    integration amplifies anything slower without bound, and on 4 Nov a
    0.05 Hz edge turned ~1 % of the acceleration power into +-1.4 m of
    fictitious heave; at 0.15 Hz it is 9 cm rms. Longer swell, which the
    boat and fish ride together, is left out.
    """
    from .logs import BOAT_BIN, read_bin
    d = read_bin(boat_bin or BOAT_BIN, {"IMU": ["I", "AccZ"]})["IMU"]
    t = np.asarray(d["t"])
    inst = np.asarray(d["I"])
    k = inst == inst.min()
    t, az = t[k], np.asarray(d["AccZ"], dtype=float)[k]
    dt = 0.02
    tu = np.arange(t[0], t[-1], dt)
    a = np.interp(tu, t, az) + 9.80665                 # + down, gravity removed
    a -= a.mean()
    f = np.fft.rfftfreq(len(a), dt)
    A = np.fft.rfft(a)
    keep = (f >= band[0]) & (f <= band[1])
    w = 2 * np.pi * f
    V = np.where(keep, A / (1j * np.where(w > 0, w, 1)), 0)
    X = np.where(keep, A / -(np.where(w > 0, w, 1) ** 2), 0)
    return tu, np.fft.irfft(X, len(a)), np.fft.irfft(V, len(a))


def load_track(t_home: float, attach_height: float, motion: bool = False) -> BoatTrack:
    """The logged boat track; `motion` adds its wave heave from the IMU."""
    boat = load_boat()
    g = boat["GPS"]
    t = np.asarray(g["t"])
    ok = (np.asarray(g["Status"]) >= 3) & (np.asarray(g["Lat"]) != 0)
    t, lat, lon = t[ok], np.asarray(g["Lat"])[ok], np.asarray(g["Lng"])[ok]
    lat0 = float(np.interp(t_home, t, lat))
    lon0 = float(np.interp(t_home, t, lon))
    tr = np.arange(t[0], t[-1], 0.1)
    n, e = ll_to_ne(np.interp(tr, t, lat), np.interp(tr, t, lon), lat0, lon0)
    k = np.ones(10) / 10.0
    n_s = np.convolve(n, k, mode="same")
    e_s = np.convolve(e, k, mode="same")
    vn = np.gradient(n_s, 0.1)
    ve = np.gradient(e_s, 0.1)
    i = int(np.searchsorted(tr, t_home))
    heading = math.degrees(math.atan2(ve[i], vn[i])) % 360
    msg = boat.get("MSG", {"t": [], "Message": []})
    wps = [float(t) for t, m in zip(msg["t"], msg["Message"])
           if str(m).startswith("Reached waypoint")]
    heave = heave_rate = None
    if motion:
        th, hz, hw = boat_heave()
        heave, heave_rate = np.interp(tr, th, hz), np.interp(tr, th, hw)
    return BoatTrack(t=tr, n=n_s, e=e_s, vn=vn, ve=ve, speed=np.hypot(vn, ve),
                     lat0=lat0, lon0=lon0, heading0_deg=heading,
                     utc_off=utc_offset(boat), attach_height=attach_height,
                     wp_times=wps, heave=heave, heave_rate=heave_rate)


# --- synthetic turns ---------------------------------------------------------
# The boat's TURN_RADIUS on 4 Nov (towboat_00000110.BIN PARM).
BOAT_TURN_RADIUS_M = 3.5


# The boat's own speed-change limits on 4 Nov (ATC_ACCEL_MAX / ATC_DECEL_MAX).
BOAT_ACCEL_MPS2 = 0.7
BOAT_DECEL_MPS2 = 1.0


def synthetic_turn_track(real: BoatTrack, t_from: float, t_turn: float, turn_sign: float,
                         spacing_m: float, radius_m: float = BOAT_TURN_RADIUS_M,
                         turn_speed: float | None = None,
                         turn_speed_hold_s: float = 0.0) -> BoatTrack:
    """The logged hairpin rebuilt with a different lane spacing.

    Geometry: a straight approach on the logged heading, a 90-degree arc of
    the boat's TURN_RADIUS, a crosslink of (spacing - 2R), a second 90-degree
    arc, and a long return leg -- the shape ArduRover flew between the 7.6 m
    lines. Timing: the boat moves along this path at the logged speed at each
    instant, so its slowdowns in the turn are kept. Only the spacing differs
    between runs, which is the point.

    `turn_speed` holds the boat at that speed from the start of the first
    arc to the end of the second, or for `turn_speed_hold_s` from the start
    of the first arc if that is longer (the fish turns ~layback/speed after
    the boat does). Speed changes stay within the boat's ATC_ACCEL_MAX /
    ATC_DECEL_MAX; elsewhere the logged speed.
    """
    i0 = int(np.searchsorted(real.t, t_from))
    it = int(np.searchsorted(real.t, t_turn))
    # Approach heading: the logged course over the 20 s before the turn.
    j = max(i0, it - 200)
    hdg = math.atan2(real.e[it] - real.e[j], real.n[it] - real.n[j])
    r = min(radius_m, spacing_m / 2.0)
    cross = max(0.0, spacing_m - 2 * r)

    # Arc-length parametrised path, sampled every 5 cm.
    pts = []
    pos = np.array([real.n[i0], real.e[i0]])
    h = hdg
    step = 0.05

    def go_straight(length, pos, h):
        for _ in range(int(length / step)):
            pos = pos + step * np.array([math.cos(h), math.sin(h)])
            pts.append(pos.copy())
        return pos

    def go_arc(angle, pos, h):
        n = int(abs(angle) * r / step)
        dh = angle / max(1, n)
        for _ in range(n):
            h += dh
            pos = pos + step * np.array([math.cos(h), math.sin(h)])
            pts.append(pos.copy())
        return pos, h

    pts.append(pos.copy())
    approach = float(np.sum(real.speed[i0:it]) * 0.1)
    pos = go_straight(approach, pos, h)
    s_turn0 = (len(pts) - 1) * step
    pos, h = go_arc(turn_sign * math.pi / 2, pos, h)
    pos = go_straight(cross, pos, h)
    pos, h = go_arc(turn_sign * math.pi / 2, pos, h)
    s_turn1 = (len(pts) - 1) * step
    go_straight(400.0, pos, h)
    path = np.array(pts)
    s_path = np.arange(len(path)) * step

    t = real.t[i0:].copy()
    logged_v = real.speed[i0:]
    if turn_speed is None:
        s = np.concatenate([[0.0], np.cumsum(logged_v[:-1] * 0.1)])
    else:
        s = np.zeros(len(t))
        v = float(logged_v[0])
        t_boost = None
        for k in range(1, len(t)):
            in_turn = s_turn0 <= s[k - 1] <= s_turn1
            if in_turn and t_boost is None:
                t_boost = t[k - 1]
            holding = t_boost is not None and t[k - 1] - t_boost < turn_speed_hold_s
            target = turn_speed if (in_turn or holding) else float(logged_v[k - 1])
            v += float(np.clip(target - v, -BOAT_DECEL_MPS2 * 0.1, BOAT_ACCEL_MPS2 * 0.1))
            s[k] = s[k - 1] + v * 0.1
    s = np.minimum(s, s_path[-1])
    n = np.interp(s, s_path, path[:, 0])
    e = np.interp(s, s_path, path[:, 1])
    vn = np.gradient(n, 0.1)
    ve = np.gradient(e, 0.1)
    # ArduRover reaches each corner waypoint as it starts that corner.
    wps = [float(np.interp(sw, s, t)) for sw in (s_turn0, s_turn0 + abs(math.pi / 2) * r + cross)]
    return BoatTrack(t=t, n=n, e=e, vn=vn, ve=ve, speed=np.hypot(vn, ve),
                     lat0=real.lat0, lon0=real.lon0,
                     heading0_deg=math.degrees(hdg) % 360,
                     utc_off=real.utc_off, attach_height=real.attach_height,
                     wp_times=wps)


def synthetic_straight_track(real: BoatTrack, t_from: float, speed: float,
                             wobble_std: float = 0.0, seed: int = 0) -> BoatTrack:
    """A straight tow on the logged heading at `t_from`.

    For steady-state checks (e.g. the deepest the fish can fly on a given
    tether): no turns. Constant speed unless `wobble_std` > 0, which adds
    slow random speed changes of that standard deviation (m/s): 1 Hz noise
    smoothed over 5 s, seeded so every design sees the same wobble. The
    4 Nov straight legs varied by ~0.04-0.08 m/s.
    """
    i0 = int(np.searchsorted(real.t, t_from))
    j = min(len(real.t) - 1, i0 + 200)
    hdg = math.atan2(real.e[j] - real.e[i0], real.n[j] - real.n[i0])
    t = real.t[i0:].copy()
    v = np.full(len(t), float(speed))
    if wobble_std > 0:
        rng = np.random.default_rng(seed)
        tk = np.arange(t[0], t[-1] + 1.0, 1.0)
        raw = np.convolve(rng.normal(0.0, 1.0, len(tk) + 4), np.ones(5) / 5, mode="valid")[:len(tk)]
        v = v + np.interp(t, tk, raw / raw.std() * wobble_std)
    s = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * np.diff(t))])
    n = real.n[i0] + s * math.cos(hdg)
    e = real.e[i0] + s * math.sin(hdg)
    vn = v * math.cos(hdg)
    ve = v * math.sin(hdg)
    return BoatTrack(t=t, n=n, e=e, vn=vn, ve=ve, speed=np.hypot(vn, ve),
                     lat0=real.lat0, lon0=real.lon0,
                     heading0_deg=math.degrees(hdg) % 360,
                     utc_off=real.utc_off, attach_height=real.attach_height)


def track_from_waypoints(real: BoatTrack, t_from: float, latlon: list, speed: float,
                         radius_m: float = BOAT_TURN_RADIUS_M, run_in_m: float = 60.0,
                         run_out_m: float = 40.0, slow: tuple | None = None) -> BoatTrack:
    """A boat track through mission waypoints at a constant speed.

    Straight legs between waypoints with each corner rounded to the boat's
    turn radius (smaller where a short crossing leaves no room), a run-in
    on the first leg's heading so the fish is settled before the first
    waypoint, and a run-out past the last. Home (lat0, lon0) is the first
    waypoint, so the track can be anywhere; `real` supplies only the clock
    (its UTC offset). wp_times are when the boat passes each waypoint's
    corner, for the extension's boat-navigation stub. `slow` = (t0, t1, dv)
    in boat time drops the speed by dv over that window, ramped over 2 s
    (a rehearsal of the boat bogging down).
    """
    lat0, lon0 = float(latlon[0][0]), float(latlon[0][1])
    P = []
    for la, lo in latlon:
        n, e = ll_to_ne(np.array([la]), np.array([lo]), lat0, lon0)
        P.append(np.array([float(n[0]), float(e[0])]))
    step = 0.05
    d0 = (P[1] - P[0]) / np.linalg.norm(P[1] - P[0])
    pts = [P[0] - d0 * run_in_m]
    corner_s = []

    def straight_to(q):
        p = pts[-1]
        L = float(np.linalg.norm(q - p))
        if L < 1e-9:
            return
        d = (q - p) / L
        for k in range(1, int(L / step) + 1):
            pts.append(p + d * k * step)
        pts.append(q.copy())

    for i in range(len(P)):
        if i == 0 or i == len(P) - 1:
            straight_to(P[i])
            corner_s.append((len(pts) - 1) * step)
            continue
        a, b, c = P[i - 1], P[i], P[i + 1]
        din = (b - a) / np.linalg.norm(b - a)
        dout = (c - b) / np.linalg.norm(c - b)
        turn = math.atan2(din[0] * dout[1] - din[1] * dout[0], float(din @ dout))
        if abs(turn) < 1e-3:
            straight_to(b)
            corner_s.append((len(pts) - 1) * step)
            continue
        tl_max = 0.5 * min(np.linalg.norm(b - a), np.linalg.norm(c - b))
        r = min(radius_m, tl_max / math.tan(abs(turn) / 2))
        tl = r * math.tan(abs(turn) / 2)
        straight_to(b - din * tl)
        h = math.atan2(din[1], din[0])
        n_arc = max(1, int(abs(turn) * r / step))
        dh = turn / n_arc
        pos = pts[-1].copy()
        for k in range(n_arc):
            h += dh
            pos = pos + (abs(turn) * r / n_arc) * np.array([math.cos(h), math.sin(h)])
            pts.append(pos.copy())
            if k == n_arc // 2:
                corner_s.append((len(pts) - 1) * step)
        pts[-1] = b + dout * tl
    dl = (P[-1] - P[-2]) / np.linalg.norm(P[-1] - P[-2])
    straight_to(P[-1] + dl * run_out_m)
    path = np.array(pts)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    t = np.arange(t_from, t_from + s[-1] / max(0.2, speed - (slow[2] if slow else 0.0)) + 10.0, 0.1)
    v = np.full(len(t), float(speed))
    if slow:
        t0, t1, dv = slow
        ramp = np.clip(np.minimum(t - t0, t1 - t) / 2.0, 0.0, 1.0)
        v = v - dv * ramp
    s_t = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * 0.1)])
    keep = s_t <= s[-1]
    t, s_t = t[keep], s_t[keep]
    n = np.interp(s_t, s, path[:, 0])
    e = np.interp(s_t, s, path[:, 1])
    vn = np.gradient(n, 0.1)
    ve = np.gradient(e, 0.1)
    return BoatTrack(t=t, n=n, e=e, vn=vn, ve=ve, speed=np.hypot(vn, ve), lat0=lat0, lon0=lon0,
                     heading0_deg=math.degrees(math.atan2(d0[1], d0[0])) % 360,
                     utc_off=real.utc_off, attach_height=real.attach_height,
                     wp_times=[float(np.interp(cs, s_t, t)) for cs in corner_s])
