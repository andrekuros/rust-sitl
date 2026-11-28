#!/usr/bin/env python3
"""Print key moments of a scenario truth trace (CSV from examples/scenario).

    python3 scripts/trace_summary.py truth.csv [t1 t2 ...]
"""
import csv
import sys


def main():
    rows = list(csv.DictReader(open(sys.argv[1])))

    def at(t):
        return min(rows, key=lambda x: abs(float(x["t"]) - t))

    times = [float(a) for a in sys.argv[2:]] or [55, 61, 63, 66, 70.8, 75.8, 80.5, 82.5, 90, 99, 105, 114]
    for t in times:
        x = at(t)
        print(f"t={t:6.1f}  alt={-float(x['d']):6.2f}  n={float(x['n']):6.2f}  e={float(x['e']):6.2f}  "
              f"V={float(x['volt']):5.2f}  I={float(x['amp']):5.1f}  pwm1={x['pwm1']}  "
              f"rc3={x['rc3']} rc5={x['rc5']} rc7={x['rc7']}")


if __name__ == "__main__":
    main()
