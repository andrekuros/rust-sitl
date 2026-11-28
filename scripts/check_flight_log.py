#!/usr/bin/env python3
"""Check that a DataFlash log contains a complete flight: X frame, armed,
climbed above --min-alt, disarmed again. Exit code 0 on success.

    python3 scripts/check_flight_log.py sim-work/logs/00000001.BIN [--min-alt 3]
"""
import argparse
import sys

from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--min-alt", type=float, default=3.0)
    a = ap.parse_args()

    log = mavutil.mavlink_connection(a.log)
    frame, armed, disarmed, max_alt = None, False, False, 0.0
    while True:
        m = log.recv_match(type=["MSG", "CTUN"])
        if m is None:
            break
        if m.get_type() == "CTUN":
            max_alt = max(max_alt, m.Alt)
        elif m.Message.startswith("Frame:"):
            frame = m.Message
        elif "Arming motors" in m.Message:
            armed = True
        elif "Disarming motors" in m.Message and armed:
            disarmed = True

    checks = [
        ("frame is QUAD/X", frame == "Frame: QUAD/X", frame),
        ("armed", armed, ""),
        (f"climbed above {a.min_alt} m", max_alt > a.min_alt, f"max {max_alt:.2f} m"),
        ("landed and disarmed", disarmed, ""),
    ]
    for name, ok, detail in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
    return 0 if all(ok for _, ok, _ in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
