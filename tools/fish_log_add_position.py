#!/usr/bin/env python3
"""Write a copy of a towfish dataflash log with GPS records added, so its
track shows on plot.ardupilot.org's map.

The towfish has no GPS: its log has no position at all. plot.ardupilot.org
draws its map from the first of POS, AHR2, SIM, GPS whose format is in the
log -- even with no records of that type -- and gives up if that one has no
position. A GPS-less fish log has a POS format but no POS records, and AHR2
records with zero lat/lon, so the map stays empty. This replays the extension's own towed
position model (app/towed_position.py, the method the extension runs
live) from the tow boat's log (GPS track, course, speed) and the fish's
own log (depth from CTUN, compass heading from ATT), and inserts the
result into the fish log as GPS and POS records, in time order, in the
log's own formats, and writes the same position into the existing AHR2
records' Lat/Lng/Alt. That is what the autopilot itself logs when the
extension feeds it the estimate live (GPS_INPUT). Nothing else in the log
changes.

The records are an estimate, not a fix: NSats is 0, HDop is the model's
1-sigma horizontal uncertainty, and Alt is the fish's depth below the
surface (negative). Both logs must carry an RTC record with a UTC time
(the fish's clock is synced to the boat's GPS by the extension).

    python3 tools/fish_log_add_position.py --fish fish.BIN --boat boat.BIN \
        --tether 20 --out fish_with_position.BIN
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np
from pymavlink import DFReader, mavutil

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "app"))
import towed_position as tp  # noqa: E402

HEAD = b"\xa3\x95"
FMT_TYPE = 128
FMT_LEN = 89
GPS_EPOCH = 315964800          # 1980-01-06 UTC
LEAP_S = 18                    # GPS - UTC
RATE_HZ = 5.0


def read(path, types):
    """Selected messages as {type: {field: np.array}} with 't' = boot s, plus the boot->UTC offset."""
    m = mavutil.mavlink_connection(str(path))
    out = {t: {} for t in types}
    utc_off = None
    while True:
        x = m.recv_match(type=list(types) + ["RTC"])
        if x is None:
            break
        d = x.to_dict()
        if x.get_type() == "RTC":
            if utc_off is None and d.get("Epoch"):
                utc_off = d["Epoch"] / 1e6 - d["TimeUS"] / 1e6
            continue
        rec = out[x.get_type()]
        rec.setdefault("t", []).append(d["TimeUS"] / 1e6)
        for k, v in d.items():
            if k not in ("mavpackettype", "TimeUS"):
                rec.setdefault(k, []).append(v)
    if utc_off is None:
        raise SystemExit(f"{path}: no RTC record with a UTC time")
    return {t: {k: np.asarray(v) for k, v in r.items()} for t, r in out.items()}, utc_off


def circ_interp(t, tsrc, deg):
    a = np.radians(deg)
    return np.degrees(np.arctan2(np.interp(t, tsrc, np.sin(a)), np.interp(t, tsrc, np.cos(a)))) % 360


def estimate(fish, fish_off, boat, boat_off, tether_m):
    """Fish position at RATE_HZ over the overlap of both logs, on the fish's boot clock."""
    g = boat["GPS"]
    ok = (g["Status"] >= 3) & (g["Lat"] != 0)
    gt = g["t"][ok] + boat_off                                    # UTC
    lat, lon = g["Lat"][ok], g["Lng"][ok]
    lat = lat * 1e-7 if np.abs(lat).max() > 1000 else lat         # pymavlink scales already; guard
    lon = lon * 1e-7 if np.abs(lon).max() > 1000 else lon
    spd, crs = g["Spd"][ok], g["GCrs"][ok]
    lat0, lon0 = float(lat[0]), float(lon[0])
    k = math.cos(math.radians(lat0))
    ct, depth = fish["CTUN"]["t"] + fish_off, -fish["CTUN"]["Alt"]
    at, yaw = fish["ATT"]["t"] + fish_off, fish["ATT"]["Yaw"]
    t_from, t_to = max(gt[0], ct[0]), min(gt[-1], ct[-1])
    est = tp.TowedPositionEstimator(tether_m, method="drag")
    rows = []
    for t in np.arange(t_from, t_to, 1.0 / RATE_HZ):
        n = (np.interp(t, gt, lat) - lat0) * 111320.0
        e = (np.interp(t, gt, lon) - lon0) * 111320.0 * k
        d = float(np.interp(t, ct, depth))
        r = est.update_ne(t, n, e, float(circ_interp(t, gt, crs)), float(np.interp(t, gt, spd)),
                          d, float(circ_interp(t, at, yaw)))
        fn, fe = est.fish
        rows.append((t, lat0 + fn / 111320.0, lon0 + fe / (111320.0 * k), d,
                     float(circ_interp(t, at, yaw)), float(r.get("uncertainty_m", 2.0) if isinstance(r, dict) else 2.0)))
    rows = np.array(rows)
    # speed, course and vertical speed from the estimated track
    n = (rows[:, 1] - lat0) * 111320.0
    e = (rows[:, 2] - lon0) * 111320.0 * k
    vn, ve = np.gradient(n, rows[:, 0]), np.gradient(e, rows[:, 0])
    vz = np.gradient(rows[:, 3], rows[:, 0])                     # + = going deeper
    return rows, np.hypot(vn, ve), np.degrees(np.arctan2(ve, vn)) % 360, vz


def formats(raw):
    """{type: (length, format, columns)} from the log's FMT records."""
    out, i = {}, 0
    while True:
        i = raw.find(HEAD + bytes([FMT_TYPE]), i)
        if i < 0:
            return out
        typ, length = raw[i + 3], raw[i + 4]
        name = raw[i + 5:i + 9].rstrip(b"\0").decode()
        fmt = raw[i + 9:i + 25].rstrip(b"\0").decode()
        cols = raw[i + 25:i + 89].rstrip(b"\0").decode()
        out[typ] = (length, fmt, cols, name)
        i += FMT_LEN


def struct_fmt(fmt):
    return "<" + "".join(DFReader.FORMAT_TO_STRUCT[c][0] for c in fmt)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fish", type=Path, required=True)
    ap.add_argument("--boat", type=Path, required=True)
    ap.add_argument("--tether", type=float, required=True, help="tether length, m")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)

    fish, fish_off = read(a.fish, ["CTUN", "ATT"])
    boat, boat_off = read(a.boat, ["GPS"])
    rows, spd, crs, vz = estimate(fish, fish_off, boat, boat_off, a.tether)
    print(f"estimated {len(rows)} positions over {(rows[-1, 0] - rows[0, 0]) / 60:.1f} min")

    raw = a.fish.read_bytes()
    fm = formats(raw)
    gps_type = next((t for t, v in fm.items() if v[3] == "GPS"), None)
    if gps_type is None:
        raise SystemExit("the fish log has no GPS format record")
    length, fmt, cols, _ = fm[gps_type]
    cols = cols.split(",")
    sf = struct_fmt(fmt)
    assert struct.calcsize(sf) + 3 == length, "GPS format length mismatch"

    def gps_record(i):
        t_utc, la, lo, d, yaw, unc = rows[i]
        gps_s = t_utc - GPS_EPOCH + LEAP_S
        vals = {"TimeUS": int(round((t_utc - fish_off) * 1e6)), "I": 0, "Status": 3,
                "GMS": int((gps_s % 604800) * 1000), "GWk": int(gps_s // 604800), "NSats": 0,
                "HDop": unc, "Lat": la, "Lng": lo, "Alt": -d, "Spd": spd[i], "GCrs": crs[i],
                "VZ": vz[i], "Yaw": yaw, "U": 1}
        packed = []
        for c, ch in zip(cols, fmt):
            v = vals[c]
            mult = {"c": 100, "C": 100, "e": 100, "E": 100, "L": 1e7}.get(ch, 1)
            v = v * mult
            packed.append(int(round(v)) if ch in "bBhHiIqQcCeELM" else float(v))
        return HEAD + bytes([gps_type]) + struct.pack(sf, *packed)

    # POS: the viewer's first-choice map source, and the format is already in
    # the log with no records. Same estimate, same times as the GPS records.
    pos_type = next((t for t, v in fm.items() if v[3] == "POS"), None)
    if pos_type is not None:
        p_len, p_fmt, p_cols, _ = fm[pos_type]
        p_cols = p_cols.split(",")
        p_sf = struct_fmt(p_fmt)
        assert struct.calcsize(p_sf) + 3 == p_len, "POS format length mismatch"

    def pos_record(i):
        t_utc, la, lo, d = rows[i][:4]
        vals = {"TimeUS": int(round((t_utc - fish_off) * 1e6)), "Lat": la, "Lng": lo,
                "Alt": -d, "RelHomeAlt": -d, "RelOriginAlt": -d}
        packed = []
        for c, ch in zip(p_cols, p_fmt):
            v = vals.get(c, 0) * (1e7 if ch == "L" else 1)
            packed.append(int(round(v)) if ch in "bBhHiIqQcCeELM" else float(v))
        return HEAD + bytes([pos_type]) + struct.pack(p_sf, *packed)

    def position_records(i):
        return gps_record(i) + (pos_record(i) if pos_type is not None else b"")

    # AHR2 (the DCM backup's position) is the map source plot.ardupilot.org
    # picks first when there is no POS; in a GPS-less fish log it is all
    # zeros, which leaves the map empty however many GPS records follow. Fill
    # its Lat/Lng/Alt from the estimate, as a fed GPS would live; attitude
    # and quaternion fields stay as logged.
    ahr2_type = next((t for t, v in fm.items() if v[3] == "AHR2"), None)
    if ahr2_type is not None:
        a_len, a_fmt, a_cols, _ = fm[ahr2_type]
        a_cols = a_cols.split(",")
        a_sf = struct_fmt(a_fmt)
        a_idx = {c: a_cols.index(c) for c in ("TimeUS", "Lat", "Lng", "Alt")}
        assert a_fmt[a_idx["Lat"]] == "L" and a_fmt[a_idx["Lng"]] == "L", "unexpected AHR2 format"

    def fill_ahr2(rec):
        vals = list(struct.unpack(a_sf, rec[3:]))
        t_utc = vals[a_idx["TimeUS"]] / 1e6 + fish_off
        if not rows[0, 0] <= t_utc <= rows[-1, 0]:
            return rec, False
        vals[a_idx["Lat"]] = int(round(np.interp(t_utc, rows[:, 0], rows[:, 1]) * 1e7))
        vals[a_idx["Lng"]] = int(round(np.interp(t_utc, rows[:, 0], rows[:, 2]) * 1e7))
        vals[a_idx["Alt"]] = -float(np.interp(t_utc, rows[:, 0], rows[:, 3]))
        return HEAD + bytes([ahr2_type]) + struct.pack(a_sf, *vals), True

    out = bytearray()
    times = np.round((rows[:, 0] - fish_off) * 1e6).astype(np.int64)
    gi, i, n_in, n_ahr2 = 0, 0, 0, 0
    while i < len(raw):
        if raw[i:i + 2] != HEAD:          # resynchronise on garbage, as readers do
            j = raw.find(HEAD, i + 1)
            out += raw[i:j if j > 0 else len(raw)]
            if j < 0:
                break
            i = j
            continue
        typ = raw[i + 2]
        if typ == FMT_TYPE:
            ln = FMT_LEN
        elif typ in fm:
            ln = fm[typ][0]
        else:                             # unknown type: copy one byte and resync
            out += raw[i:i + 1]
            i += 1
            continue
        rec = raw[i:i + ln]
        if typ != FMT_TYPE and fm[typ][1].startswith("Q") and len(rec) >= 11:
            t_us = struct.unpack_from("<Q", rec, 3)[0]
            while gi < len(times) and times[gi] <= t_us:
                out += position_records(gi)
                gi += 1
                n_in += 1
        if typ == ahr2_type and len(rec) == a_len:
            rec, filled = fill_ahr2(rec)
            n_ahr2 += filled
        out += rec
        i += ln
    while gi < len(times):
        out += position_records(gi)
        gi += 1
        n_in += 1
    a.out.write_bytes(bytes(out))
    print(f"wrote {a.out} with {n_in} GPS and {n_in if pos_type is not None else 0} POS "
          f"records, {n_ahr2} AHR2 positions filled "
          f"({len(raw) / 1e6:.1f} MB -> {len(out) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
