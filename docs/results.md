# Results

All runs were on a 2-core cloud VM (2026-11-27/28), with ArduPilot master `caa5f0d` plus the patch series, PX4 main `91e37e39` and Rust 1.97.

| # | Result | How to reproduce |
|---|---|---|
| 1 | **Embedded flight:** GUIDED takeoff to 5 m, 15 s hover 4.82–5.04 m, LAND, disarm, PASS | `hover` + `scripts/flight_test.py` |
| 2 | **JSON link, stock ArduPilot:** PASS, hover 4.78–5.05 m | `json_hover` + `arducopter --model JSON` |
| 3 | **PX4:** PASS, holds 5.00 m | `px4_hover` + `scripts/px4_flight_test.py` |
| 4 | **Browser:** boots, arms, takes off, holds 2.6 m at 1.0× in headless Chrome | `scripts/link_wasm.sh` + `serve_wasm.py` |
| 5 | **HITL transport:** 777,402 frames over a TCP serial stream, lockstep; ArduPilot autotest `EmbedSerialPhysics` PASSED; `OpticalFlow` and `MAV_CMD_NAV_RETURN_TO_LAUNCH` regression PASSED | `hitl_bridge --tcp`, `autotest.py test.Copter.EmbedSerialPhysics` |
| 6 | **Hardware build:** CubeOrange-SimOnHW-Embed, 1.48 MB flash, `EmbedSerial` symbols present | `./waf configure --board CubeOrange-SimOnHW-Embed` |
| 7 | **Gymnasium:** agent holds 3.000 ± 0.003 m; replay identical (max diff 0.0) | `python/demo_gym.py` |
| 8 | **Windows, no WSL** (GitHub `windows-latest`, release workflow): patched ArduCopter built with Cygwin in 18 min. On the packaged zip: scripted flight over JSON with frame QUAD/X, armed, peak 6.55 m, landed and disarmed; Gymnasium holds 3.004 ± 0.003 m, replay identical; `serve_web.exe` serves the 3.2 MB wasm with COOP/COEP | `.github/workflows/release.yml` (*Fly the Windows package on Windows*) |

## Throughput

Flat out, disarmed on the ground, firmware clock read over MAVLink, 20 s wall windows, 2 runs each (`scripts/bench.py`):

| Setup | × real time |
|---|---|
| Stock SITL, built-in C++ quad | 117 (115–119) |
| Stock SITL + Rust physics, JSON/UDP | 52 (47–57) |
| **Firmware + Rust physics in one process** | **127 (123–131)** |

An earlier run (before the final code) measured 108 / 43 / 122. Run-to-run variance on a shared VM is about ±10%.

The firmware itself, mostly EKF3, dominates the cost. Embedding removes the inter-process overhead, so it beats the JSON link by ~2.4×. The rest of the gap to stock SITL partly reflects the simpler model.

## Determinism

The full `hop` scenario run twice (arm, climb, roll/pitch doublets, throttle steps, yaw, LAND):
- ground-truth traces byte-identical, 5,752 rows;
- DataFlash records identical, **15,803 / 15,803** (IMU, BARO, GPS, XKF1, XKF4, ATT, RCOU, CTUN);
- GPS week time excluded, because it's seeded from the wall clock.

Ground idle over 300 s: 43,063 / 43,063 identical (embedded); stock SITL is identical too.

## System identification

See [System identification](system-identification.md):
- R −0.0%, K −1.0%, expo −2.3%, linear drag +11.6%, quadratic drag −27.5% (≈1σ);
- fitted model vs truth on an unseen flight: altitude 2 mm, voltage 1 mV, PWM 0.9 µs RMS.

## Indoor, GPS-denied

See [Indoor flight](indoor-flight.md):
- LOITER on optical flow holds position;
- EKF height error ≤ 4 cm;
- surface tracking over a 0.75 m table: 2.19 → 2.87 m absolute.

## Bugs found by these tests

These are fixed, and listed because they'll bite anyone writing a host:
- **Frame type.** ArduPilot's `copter.parm` sets a PLUS frame, but the models are X. Flights still "worked" with cross-coupled axes. The firmware now reports `Frame: QUAD/X` with `quad_x.parm`.
- **FP traps.** A divide-by-zero in the ground-effect clamp aborted the firmware under SITL's floating-point traps. There's now a regression test.
- **Reboot.** The first version aborted serial-transport SITL on reboot instead of re-executing it. The fix distinguishes in-process hosts from transports.
