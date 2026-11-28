#!/usr/bin/env python3
"""Measure how fast each simulator setup runs flat out (sim-seconds per
wall-second), using the firmware's own clock seen over MAVLink.

    python3 scripts/bench.py --ardupilot ~/ardupilot --embed target/release/examples/hover \
        --json target/release/examples/json_hover --wall 20 --repeats 2

Setups:
  stock   arducopter --model quad           (ArduPilot's built-in C++ physics)
  json    arducopter --model JSON  + Rust json_hover over UDP
  embed   Rust hover example with ArduCopter linked in (--model embed)
All run ArduCopter with copter.parm, disarmed on the ground, SIM_SPEEDUP=1000.
"""
import argparse
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from pymavlink import mavutil

PORT = 14560


def measure(conn_str, warmup_sim_s, wall_s):
    m = mavutil.mavlink_connection(conn_str)
    m.wait_heartbeat(timeout=60)
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    def boot():
        while True:
            msg = m.recv_match(type="SYSTEM_TIME", blocking=True, timeout=10)
            if msg is None:
                raise RuntimeError("no SYSTEM_TIME")
            return msg.time_boot_ms / 1000.0

    while boot() < warmup_sim_s:
        pass
    t0w, t0s = time.time(), boot()
    while time.time() - t0w < wall_s:
        s = boot()
    t1w = time.time()
    m.close()
    return (s - t0s) / (t1w - t0w)


def run(setup, args):
    ap = args.ardupilot
    binary = os.path.join(ap, "build/sitl/bin/arducopter")
    parm = os.path.join(ap, "Tools/autotest/default_params/copter.parm")
    common = ["--defaults", parm, "-w", "--speedup", "1000",
              "--serial0", f"udpclient:127.0.0.1:{PORT}",
              "--home", "-23.2096,-45.8758,600,0"]
    cwd = tempfile.mkdtemp(prefix=f"bench_{setup}_")
    procs = []
    try:
        if setup == "stock":
            procs.append(subprocess.Popen([binary, "--model", "quad"] + common, cwd=cwd,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        elif setup == "json":
            procs.append(subprocess.Popen([args.json, "127.0.0.1:9002", "127.0.0.1:0"], cwd=cwd,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
            time.sleep(0.5)
            procs.append(subprocess.Popen([binary, "--model", "JSON"] + common, cwd=cwd,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        elif setup == "embed":
            procs.append(subprocess.Popen([args.embed, "--web", "off"] + common, cwd=cwd,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        return measure(f"udpin:0.0.0.0:{PORT}", args.warmup, args.wall)
    finally:
        for p in procs:
            p.send_signal(signal.SIGKILL)
            p.wait()
        shutil.rmtree(cwd, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ardupilot", required=True)
    ap.add_argument("--embed", required=True)
    ap.add_argument("--json", required=True)
    ap.add_argument("--wall", type=float, default=20)
    ap.add_argument("--warmup", type=float, default=30, help="sim seconds before measuring")
    ap.add_argument("--repeats", type=int, default=2)
    ap.add_argument("--setups", default="stock,json,embed")
    a = ap.parse_args()
    results = {}
    for setup in a.setups.split(","):
        rs = []
        for i in range(a.repeats):
            r = run(setup, a)
            rs.append(r)
            print(f"{setup:6s} run {i + 1}: {r:7.1f}x real time", flush=True)
        results[setup] = rs
    print("\nsetup   mean x real time")
    for k, v in results.items():
        print(f"{k:6s}  {sum(v) / len(v):7.1f}   ({', '.join(f'{x:.1f}' for x in v)})")


if __name__ == "__main__":
    sys.exit(main())
