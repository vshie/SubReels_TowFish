#!/usr/bin/env python3
"""Bench-test a pair of Succorfish Delphis modems from a laptop or the Pi
host, without the extension (it does the same from its setup page).

The unit on the serial port pings the other, which needs power only.

    # identify the unit on the port and give it an address
    python3 tools/delphis_bench.py --port /dev/ttyUSB0 status
    python3 tools/delphis_bench.py --port /dev/ttyUSB0 set-address 1

    # in air, faces pointed at each other, tape at 3.00 m, 21 degC
    python3 tools/delphis_bench.py --port /dev/ttyUSB0 burst --peer 1 \\
        --distance 3.0 --medium air --temp 21 --count 50 --csv bench.csv

    # slope and offset over every labelled burst in the CSV
    python3 tools/delphis_bench.py fit bench.csv

Needs pyserial (for everything except ``fit``).
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "app"))
import delphis  # noqa: E402

FIELDS = ["utc", "medium", "temp_c", "sound_speed_mps", "distance_m", "result",
          "counts", "range_m", "elapsed_s"]


def burst(client, peer, count, medium, temp_c, distance, out_csv):
    c = delphis.sound_speed(medium, temp_c)
    ranges, rows = [], []
    for i in range(count):
        r = client.ping(peer)
        row = {"utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
               "medium": medium, "temp_c": temp_c, "sound_speed_mps": round(c, 2),
               "distance_m": distance, "result": r["kind"], "elapsed_s": r.get("elapsed_s")}
        if r["kind"] == "range":
            rng = delphis.range_m(r["counts"], c)
            row.update(counts=r["counts"], range_m=round(rng, 4))
            ranges.append(rng)
        rows.append(row)
        print(f"\r  {i + 1}/{count}  ok {len(ranges)}", end="", flush=True)
    print()
    if out_csv:
        new = not os.path.exists(out_csv) or os.path.getsize(out_csv) == 0
        with open(out_csv, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                w.writeheader()
            w.writerows(rows)
    n = len(ranges)
    print(f"c = {c:.1f} m/s ({medium}, {temp_c} degC); {n}/{count} replies")
    if n:
        mean = sum(ranges) / n
        sd = math.sqrt(sum((x - mean) ** 2 for x in ranges) / (n - 1)) if n > 1 else 0.0
        line = f"mean {mean:.4f} m  sd {sd:.4f} m  min {min(ranges):.4f}  max {max(ranges):.4f}"
        if distance is not None:
            line += f"  bias {mean - distance:+.4f} m vs tape {distance:.3f}"
        print(line)


def fit(paths):
    groups = {}
    for p in paths:
        for row in csv.DictReader(open(p)):
            if row["result"] != "range" or not row["distance_m"]:
                continue
            key = (row["medium"], float(row["distance_m"]))
            groups.setdefault(key, []).append(float(row["range_m"]))
    by_medium = {}
    for (medium, dist), rs in sorted(groups.items()):
        mean = sum(rs) / len(rs)
        sd = math.sqrt(sum((x - mean) ** 2 for x in rs) / (len(rs) - 1)) if len(rs) > 1 else 0.0
        print(f"{medium:5s} tape {dist:6.3f}  n {len(rs):3d}  mean {mean:.4f}  sd {sd:.4f}  bias {mean - dist:+.4f}")
        by_medium.setdefault(medium, []).append((dist, mean))
    for medium, xy in by_medium.items():
        if len(xy) < 2:
            continue
        n = len(xy)
        mx, my = sum(x for x, _ in xy) / n, sum(y for _, y in xy) / n
        sxx = sum((x - mx) ** 2 for x, _ in xy)
        slope = sum((x - mx) * (y - my) for x, y in xy) / sxx
        off = my - slope * mx
        rms = math.sqrt(sum((y - slope * x - off) ** 2 for x, y in xy) / n)
        print(f"{medium}: measured = {slope:.5f} x tape {off:+.4f} m   (rms {rms:.4f} m over {n} distances)")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the modem (e.g. /dev/ttyUSB0)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("id")
    sub.add_parser("noise")
    sa = sub.add_parser("set-address")
    sa.add_argument("addr", type=int)
    b = sub.add_parser("burst")
    b.add_argument("--peer", type=int, default=1)
    b.add_argument("--count", type=int, default=50)
    b.add_argument("--medium", choices=["air", "fresh", "sea"], default="air")
    b.add_argument("--temp", type=float, required=True, help="air or water temperature, degC")
    b.add_argument("--distance", type=float, help="tape distance, m")
    b.add_argument("--csv", help="append rows here")
    f = sub.add_parser("fit")
    f.add_argument("csv", nargs="+")
    a = ap.parse_args(argv)

    if a.cmd == "fit":
        fit(a.csv)
        return
    if not a.port:
        ap.error("--port is required")
    print(f"opening {a.port}; waiting out the modem's {delphis.BOOT_WINDOW_S:.0f} s bootloader window")
    client = delphis.DelphisClient(a.port)
    try:
        if a.cmd == "status":
            print(client.status())
        elif a.cmd == "id":
            print(client.unique_id())
        elif a.cmd == "noise":
            print(client.noise())
        elif a.cmd == "set-address":
            print(client.set_address(a.addr))
        elif a.cmd == "burst":
            burst(client, a.peer, a.count, a.medium, a.temp, a.distance, a.csv)
    finally:
        client.close()


if __name__ == "__main__":
    main()
