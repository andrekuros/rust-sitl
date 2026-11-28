#!/usr/bin/env python3
"""Compare two truth traces (e.g. flight vs simulation, or true vs fitted
model) over a time window: altitude, climb rate, battery, motor output.

    python3 scripts/compare_traces.py ref.csv test.csv [--from 60 --to 110]
"""
import argparse
import csv
import math


def load(p):
    return list(csv.DictReader(open(p)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ref")
    ap.add_argument("test")
    ap.add_argument("--from", dest="t0", type=float, default=60)
    ap.add_argument("--to", dest="t1", type=float, default=110)
    a = ap.parse_args()
    A, B = load(a.ref), load(a.test)
    n = min(len(A), len(B))
    rows = [(A[i], B[i]) for i in range(n) if a.t0 <= float(A[i]["t"]) <= a.t1]
    sig = {
        "altitude (m)": lambda r: -float(r["d"]),
        "climb rate (m/s)": lambda r: -float(r["vd"]),
        "battery (V)": lambda r: float(r["volt"]),
        "current (A)": lambda r: float(r["amp"]),
        "motor 1 PWM": lambda r: float(r["pwm1"]),
    }
    print(f"{len(rows)} samples, t={a.t0:.0f}..{a.t1:.0f}s")
    print(f"  {'signal':18s} {'rms diff':>10s} {'max diff':>10s} {'ref range':>16s}")
    for name, f in sig.items():
        d = [f(x) - f(y) for x, y in rows]
        rng = [f(x) for x, _ in rows]
        rms = math.sqrt(sum(v * v for v in d) / len(d))
        print(f"  {name:18s} {rms:10.3f} {max(abs(v) for v in d):10.3f}   {min(rng):7.2f}..{max(rng):7.2f}")


if __name__ == "__main__":
    main()
