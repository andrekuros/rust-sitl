#!/usr/bin/env python3
"""Compare two DataFlash logs message-by-message up to a common sim time.

    python3 scripts/det_compare.py a/logs/00000001.BIN b/logs/00000001.BIN --until 100

Prints, per message type, how many records match exactly and the first
divergence (time and field). Identical logs => deterministic simulation.
"""
import argparse
import sys
from collections import defaultdict

from pymavlink import mavutil

# GPS week/ms are seeded from the wall clock at SITL start, not physics
IGNORE = {"GMS", "GWk"}
TYPES = ["IMU", "BARO", "GPS", "XKF1", "XKF4", "ATT", "RCOU", "CTUN"]


def load(path, until_us):
    log = mavutil.mavlink_connection(path)
    out = defaultdict(list)
    while True:
        m = log.recv_match(type=TYPES)
        if m is None:
            break
        d = m.to_dict()
        t = d.get("TimeUS", 0)
        if t > until_us:
            continue
        d.pop("mavpackettype", None)
        for k in IGNORE:
            d.pop(k, None)
        out[m.get_type()].append(d)
    return out


def rec_equal(x, y):
    """Field-wise equality that treats NaN == NaN (unset log fields)."""
    if x.keys() != y.keys():
        return False
    for k in x:
        a, b = x[k], y[k]
        if a != b and not (isinstance(a, float) and isinstance(b, float) and a != a and b != b):
            return False
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--until", type=float, default=100, help="sim seconds")
    x = ap.parse_args()
    A, B = load(x.a, x.until * 1e6), load(x.b, x.until * 1e6)
    total = same = 0
    first_div = None
    for t in TYPES:
        a, b = A.get(t, []), B.get(t, [])
        n = min(len(a), len(b))
        eq = 0
        for i in range(n):
            if rec_equal(a[i], b[i]):
                eq += 1
            elif first_div is None or a[i]["TimeUS"] < first_div[1]:
                field = next((k for k in a[i] if not rec_equal({k: a[i][k]}, {k: b[i].get(k)})), "?")
                first_div = (t, a[i]["TimeUS"], field, a[i].get(field), b[i].get(field))
        total += max(len(a), len(b))
        same += eq
        if a or b:
            print(f"{t:5s} {eq:7d}/{max(len(a), len(b)):7d} identical")
    print(f"TOTAL {same}/{total} records identical up to t={x.until:.0f}s")
    if first_div:
        t, us, f, va, vb = first_div
        print(f"first divergence: {t}.{f} at t={us / 1e6:.3f}s: {va} vs {vb}")
        return 1
    print("DETERMINISTIC: logs identical")
    return 0


if __name__ == "__main__":
    sys.exit(main())
