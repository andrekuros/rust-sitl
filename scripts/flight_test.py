#!/usr/bin/env python3
"""Automated takeoff / hover / land check over MAVLink.

Works against either stock SITL or the embedded build:
    python3 scripts/flight_test.py --conn udpin:0.0.0.0:14550 --alt 5 --hold 10
Exit code 0 = vehicle reached and held altitude, then landed and disarmed.
"""
import argparse
import sys
import time

from pymavlink import mavutil


def log(msg):
    print(f"[flight_test {time.strftime('%H:%M:%S')}] {msg}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--conn", default="udpin:0.0.0.0:14550")
    ap.add_argument("--alt", type=float, default=5.0)
    ap.add_argument("--hold", type=float, default=10.0, help="sim seconds to hover")
    ap.add_argument("--timeout", type=float, default=600.0, help="wall seconds")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.conn, source_system=255)
    m.wait_heartbeat(timeout=120)
    log(f"heartbeat from sys {m.target_system}")
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
    deadline = time.time() + a.timeout

    def boot_s():
        msg = m.recv_match(type="SYSTEM_TIME", blocking=True, timeout=5)
        return msg.time_boot_ms / 1000.0 if msg else None

    def rel_alt():
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        return msg.relative_alt / 1000.0 if msg else None

    # wait until ArduPilot reports pre-arm checks passing (EKF + GPS settled)
    PREARM = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
    t_wait = time.time()
    while time.time() < deadline:
        ss = m.recv_match(type="SYS_STATUS", blocking=True, timeout=5)
        if ss and (ss.onboard_control_sensors_health & PREARM):
            break
    log(f"pre-arm checks OK after {time.time() - t_wait:.1f}s wall, boot t={boot_s()}")
    m.set_mode("GUIDED")
    armed = False
    while time.time() < deadline and not armed:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM and ack.result == 0:
            armed = True
            break
        st = m.recv_match(type="STATUSTEXT", blocking=False)
        if st:
            log(f"FC: {st.text}")
        time.sleep(0.2)
    if not armed:
        log("FAIL: could not arm")
        return 2
    log("armed")

    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, a.alt)
    t0 = None
    reached = False
    min_hold, max_hold = 1e9, -1e9
    while time.time() < deadline:
        alt = rel_alt()
        if alt is None:
            continue
        now = boot_s() or 0
        if not reached and alt >= a.alt * 0.95:
            reached, t0 = True, now
            log(f"reached {alt:.2f} m at boot t={now:.1f}s")
        if reached:
            min_hold, max_hold = min(min_hold, alt), max(max_hold, alt)
            if now - t0 >= a.hold:
                break
    if not reached:
        log("FAIL: never reached takeoff altitude")
        return 3
    log(f"hover band over {a.hold:.0f}s: {min_hold:.2f}..{max_hold:.2f} m (target {a.alt})")

    m.set_mode("LAND")
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
        if hb and hb.get_srcSystem() == m.target_system and \
                not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            log("landed and disarmed")
            ok = abs(min_hold - a.alt) < 0.5 and abs(max_hold - a.alt) < 0.5
            log("PASS" if ok else "FAIL: hover band too wide")
            return 0 if ok else 4
    log("FAIL: timeout")
    return 5


if __name__ == "__main__":
    sys.exit(main())
