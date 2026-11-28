#!/usr/bin/env python3
"""Automated takeoff / hover / land check for PX4 over MAVLink.

    python3 scripts/px4_flight_test.py --conn udpin:0.0.0.0:14550 --alt 5 --hold 15
"""
import argparse
import sys
import time

from pymavlink import mavutil


def log(msg):
    print(f"[px4_flight_test {time.strftime('%H:%M:%S')}] {msg}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--conn", default="udpin:0.0.0.0:14550")
    ap.add_argument("--alt", type=float, default=5.0)
    ap.add_argument("--hold", type=float, default=15.0, help="sim seconds")
    ap.add_argument("--timeout", type=float, default=600.0)
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.conn, source_system=255)
    hb = m.wait_heartbeat(timeout=180)
    log(f"heartbeat from sys {m.target_system}, autopilot={hb.autopilot} (12 = PX4)")
    deadline = time.time() + a.timeout

    last_boot = [None]

    def rel_alt():
        # PX4 doesn't stream SYSTEM_TIME on the GCS link: take sim time from here
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        if not msg:
            return None
        last_boot[0] = msg.time_boot_ms / 1000.0
        return msg.relative_alt / 1000.0

    def boot_s():
        return last_boot[0]

    # PX4 takeoff altitude is a parameter
    m.mav.param_set_send(m.target_system, m.target_component, b"MIS_TAKEOFF_ALT", a.alt,
                         mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    armed = False
    while time.time() < deadline and not armed:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, float("nan"),
                                float("nan"), float("nan"), float("nan"))
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        t_end = time.time() + 2
        while time.time() < t_end:
            msg = m.recv_match(type=["COMMAND_ACK", "STATUSTEXT", "HEARTBEAT"], blocking=True, timeout=1)
            if msg is None:
                continue
            if msg.get_type() == "STATUSTEXT":
                log(f"FC: {msg.text}")
            elif msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == m.target_system and \
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                armed = True
                break
    if not armed:
        log("FAIL: could not arm")
        return 2
    log(f"armed at boot t={boot_s()}")

    reached, t0 = False, None
    lo, hi = 1e9, -1e9
    while time.time() < deadline:
        alt = rel_alt()
        if alt is None:
            continue
        now = boot_s() or 0
        if not reached and alt >= a.alt * 0.95:
            reached, t0 = True, now
            log(f"reached {alt:.2f} m at boot t={now:.1f}s")
        if reached:
            lo, hi = min(lo, alt), max(hi, alt)
            if now - t0 >= a.hold:
                break
    if not reached:
        log("FAIL: never reached takeoff altitude")
        return 3
    log(f"hover band over {a.hold:.0f}s: {lo:.2f}..{hi:.2f} m (target {a.alt})")

    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, float("nan"), float("nan"), float("nan"), 0)
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
        if hb and hb.get_srcSystem() == m.target_system and \
                not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            log("landed and disarmed")
            ok = abs(lo - a.alt) < 0.6 and abs(hi - a.alt) < 0.6
            log("PASS" if ok else "FAIL: hover band too wide")
            return 0 if ok else 4
    log("FAIL: timeout")
    return 5


if __name__ == "__main__":
    sys.exit(main())
