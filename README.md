# ap-embed — real autopilot firmware, Rust physics

A modern, research-oriented alternative to ArduPilot SITL's physics side, which keeps the real flight code.

The ArduPilot firmware (EKF3, controllers, modes, MAVLink, parameters, SITL sensor models) is compiled unchanged. The vehicle physics is in Rust, and the same physics drives:

| Target | How | Verified |
|---|---|---|
| **ArduPilot, in-process** | firmware linked into the Rust program (C ABI, `--model embed`) | takeoff/hover/land; full scripted flight bit-identical across runs |
| **ArduPilot, separate process** | stock binary over the JSON/UDP backend (`JsonLink`) | takeoff/hover/land, no patch needed |
| **PX4** | PX4's simulator MAVLink, lockstep TCP 4560 (`Px4Link`) | takeoff/hover/land on PX4 main |
| **Browser** | ArduPilot `wasm` board + Rust physics in **one WebAssembly module** | boots, arms, takes off, holds 2.6 m at 1× real time in Chrome |
| **Real flight controller (HITL)** | `EmbedSerial` backend on a Simulation-on-Hardware board ↔ `hitl_bridge` on the PC | CubeOrange firmware builds (1.48 MB); protocol tested over a serial stream; ArduPilot autotest passes |
| **Python / RL** | host-driven stepping as a Gymnasium environment | agent holds 3.000 ± 0.003 m; replay bit-identical |

Status, 2026-11-27: ArduPilot master `caa5f0d` plus the patch series in `ardupilot/patches/` (5 commits, +897 lines), and PX4 main `91e37e39`. **Not yet run on physical hardware.**

![GPS-denied flight UI](docs/ui-hover.png)

## Results (2-core cloud VM)

**Speed**, flat out, disarmed (`scripts/bench.py`, 2 runs each):

| Setup | × real time |
|---|---|
| Stock SITL, built-in C++ quad | 117 (115–119) |
| Stock SITL + Rust physics over JSON/UDP | 52 (47–57) |
| **Firmware + Rust physics in one process** | **127 (123–131)** |

Embedding is ~2.4× faster than the JSON link and slightly faster than stock SITL; the firmware (mostly EKF3) dominates the cost.

**Determinism.** A full scripted flight (arm, climb, roll/pitch doublets, throttle steps, yaw, LAND), driven by RC at sim timestamps with no ground station, run twice:
- the 5,752-row ground-truth traces are byte-identical;
- all 15,803 DataFlash records match: IMU, BARO, GPS, XKF1/4, ATT, RCOU, CTUN.

GPS week time is excluded because SITL seeds it from the wall clock.

**System identification** (`scripts/sysid.py`). The method was validated on simulated logs, where the true parameters are known:

| Parameter | True | Fitted | Error |
|---|---|---|---|
| pack resistance | 20.00 mΩ | 19.99 mΩ | −0.0% |
| thrust coefficient K | 0.10603 | 0.10501 | −1.0% |
| thrust expo | 0.650 | 0.635 | −2.3% |
| vertical drag, linear | 0.100 | 0.112 | +11.6% |
| vertical drag, quadratic | 0.033 | 0.024 ± 0.011 | −27.5% (≈1σ) |

ArduPilot's own learned hover throttle came out at 0.390, the model's design value.

Re-flying an unseen scenario with the fitted parameters reproduces the true model. RMS differences: altitude 2 mm, battery 1 mV, motor PWM 0.9 µs. A 10%-wrong model shows 84 mm, 0.59 V and 28.6 µs.

So when validating against real flights, **compare motor outputs and battery voltage, not just trajectory**. The controller hides model error in the trajectory.

**Indoor quad, GPS-denied** (`params/indoor_flow.parm`: optical flow plus downward rangefinder, emulated by SITL from the Rust world):
- LOITER holds position after stick nudges;
- EKF height error ≤ 4 cm against truth;
- over a 0.75 m table (`--box`), surface tracking climbs to keep distance, then descends after leaving it.

## How it works

ArduPilot's firmware owns its loop. Physics is stepped from inside the scheduler's sleep:

`delay_microseconds → wait_clock → _fdm_input_step → sitl_model->update()`

and the sim clock is set from the physics timestamp. `SITL::Embed` is a backend like `SIM_JSON`, minus the socket and parser: it calls the host synchronously through `ap_embed.h`.

`main()` is the macro `AP_MAIN`. `scripts/make_embed_lib.sh` renames the symbol in one object file (`objcopy`), so one normal `./waf copter` build serves both stock and embedded use.

```
 one Rust process
 ┌─────────────────────────────────────────────────────────────────────┐
 │ ap_main()  ← ArduCopter, unmodified flight code                      │
 │   loop() → scheduler sleeps → SITL::Embed::update(servos)            │
 │                                └─ vtable.step() ─► Rust Physics      │
 │                                ◄─ ground truth + RC + height AGL ─┘  │
 │   SITL sensor layer (noise/bias/lag/flow/rangefinder) → EKF3 → PWM   │
 │   MAVLink as usual → QGroundControl / Mission Planner                │
 └─────────────────────────────────────────────────────────────────────┘
```

**C ABI v2** (`include/ap_embed.h`) has three callbacks and two plain structs, append-only and versioned:
- Firmware → host: servo PWM and wind.
- Host → firmware: position, velocity, quaternion, gyro, specific force; optional rangefinders, battery, RPM, airspeed and wind.
- New in v2: the **RC receiver input**, which enables scripted, reproducible flights.
- New in v2: **height above the surface below**, which feeds flow and rangefinder over tables and boxes.

`tests/abi_layout.rs` checks C and Rust `sizeof`/`offsetof`.

**Pitfall, documented and tested.** SITL enables floating-point exception traps for the whole process. Host physics that would silently produce inf/NaN in plain Rust *aborts the firmware*. `tests/fpe_clean.rs` runs every model under those traps.

## Repository layout

```
include/ap_embed.h                     C ABI v2
ardupilot/patches/0001..0005-*.patch   ArduPilot series (one subsystem per commit, each builds)
ardupilot/PR_DESCRIPTION.md            draft upstream PR text (not submitted)
ardupilot/libraries/...                copies of the new ArduPilot files, for reading
params/                                quad_x, scenario, sysid, indoor_18650, indoor_flow
rust/ap-embed/src/
  lib.rs           Physics trait, run_firmware (callback), Stepper (host-driven), register_physics
  ffi.rs           #[repr(C)] mirror of ap_embed.h
  quad.rs          Quad: 18650 pack (OCV, R, capacity), V-dependent thrust, ESC lag, ground effect,
                   drag, indoor World with boxes; presets sitl_default / indoor_18650; apply_params
  models.rs        SimpleQuad (minimal reference)
  scenario.rs      RC timelines at sim time (hop, sysid, flow); text format
  json_link.rs     JsonLink: stock ArduPilot over UDP
  px4_link.rs      Px4Link: PX4 lockstep + sensor set (IMU, mag, ISA baro, GPS, ground truth), seeded noise
  mavlink_min.rs   dependency-free MAVLink v2 (byte-identical to pymavlink, tested)
  hitl_link.rs     HitlLink: PC side of EmbedSerial (firmware-time sub-stepping)
  web.rs, web/     zero-dependency HTTP/SSE UI with bundled three.js (works offline)
rust/ap-embed/examples/
  hover            embedded firmware + web UI          scenario     scripted flights, traces, --box, --params
  json_hover       physics for stock ArduPilot (JSON)  px4_hover    physics for PX4
  gym_server       host-driven stepping over pipes     hitl_bridge  physics for a real board (--serial) or SITL (--tcp)
rust/ap-embed-wasm/                    staticlib linked into the ArduPilot wasm build
web-wasm/index.html                    browser app (3D view, arm/takeoff/land/modes/sticks, MAVLink console)
python/ap_embed_env.py, demo_gym.py    Gymnasium environment + demo agent
scripts/
  make_embed_lib.sh  link_wasm.sh  serve_wasm.py
  flight_test.py  px4_flight_test.py  bench.py  det_compare.py
  sysid.py  compare_traces.py  trace_summary.py
docs/                                  screenshots
```

## Quick start

```bash
# ArduPilot with the series
git clone --recursive https://github.com/ArduPilot/ardupilot && cd ardupilot
git checkout caa5f0d && git am /path/to/ap-embed/ardupilot/patches/*.patch
./waf configure --board sitl && ./waf copter

# library + Rust
/path/to/ap-embed/scripts/make_embed_lib.sh . /tmp/embed-lib
cd /path/to/ap-embed/rust/ap-embed
AP_EMBED_LIB=/tmp/embed-lib/libarducopter_embed.a cargo build --release --features link --examples
cargo test                      # 33 tests, no ArduPilot needed

P=/path/to/ap-embed/params; D=$ARDUPILOT/Tools/autotest/default_params/copter.parm
# 1. interactive: UI on http://127.0.0.1:8080, GCS on UDP 14550
target/release/examples/hover --defaults $D,$P/quad_x.parm --serial0 udpclient:127.0.0.1:14550
# 2. scripted, reproducible flight (no GCS); also --timeline sysid|flow|file, --model indoor, --box ...
target/release/examples/scenario --timeline hop --trace truth.csv -- --defaults $D,$P/scenario.parm --speedup 1000
# 3. GPS-denied indoor quad on optical flow
target/release/examples/scenario --model indoor --timeline flow -- \
    --defaults $D,$P/scenario.parm,$P/indoor_18650.parm,$P/indoor_flow.parm --speedup 1000
# 4. fit a model from a log (real or simulated), then fly with it
python3 ../../scripts/sysid.py logs/00000001.BIN --mass 0.6 --out fitted.params
target/release/examples/scenario --params fitted.params ...
# 5. PX4
target/release/examples/px4_hover &
(cd $PX4/build/px4_sitl_default/rootfs && PX4_SIM_MODEL=gazebo-classic_iris ../bin/px4 -d ../etc)
# 6. Python / RL
python3 ../../python/demo_gym.py --ardupilot $ARDUPILOT
# 7. HITL: flash CubeOrange-SimOnHW-Embed, USB-serial adapter on TELEM1
target/release/examples/hitl_bridge --serial /dev/ttyUSB0
```

**Browser build:**
1. `./waf configure --board wasm && ./waf copter` with emsdk active.
2. Build `rust/ap-embed-wasm` with nightly: `RUSTFLAGS="-C target-feature=+atomics,+bulk-memory,+mutable-globals" cargo +nightly build -Zbuild-std=std,panic_abort --target wasm32-unknown-emscripten --release`.
3. Run `scripts/link_wasm.sh <ardupilot> out/`, then `scripts/serve_wasm.py out/`.

The page needs cross-origin isolation (COOP/COEP headers) for WebAssembly threads, so it can't be opened as a plain file.

## Known constraints

1. **One vehicle per process** (ArduPilot singletons). For swarms, use one process per vehicle.
2. **No in-process reboot.** The host gets `on_exit(-1)` and restarts the process; the Gymnasium env does this per episode.
3. **HITL is untested on a physical board.**
   - Real-time timing comes from firmware-time sub-stepping, which needs to be checked on hardware.
   - Latency budget: USB round trips must stay well under a frame.
   - Only Copter quad-X models so far.
4. **Licence.** Binaries with ArduPilot linked in, and the browser build, are GPLv3 when you distribute them. `JsonLink`, `Px4Link` and `hitl_bridge` keep the simulator separable.
5. **Model parameters for the indoor quad are estimates.** Fit them from real flights with `sysid.py`. Motor time constant and inertia need faster logging than the 10 Hz RCOU used here.
6. The browser build needs nightly Rust (atomics std) and COOP/COEP hosting.

## Next steps

1. Fly real logs from the drone through `sysid.py` and validate with `compare_traces.py` (motor PWM, voltage).
2. Bench-test HITL on a CubeOrange (or a Matek/Pixhawk with a SimOnHW hwdef), and measure USB latency.
3. Add motor time constant and inertia identification from high-rate logs (`INS_LOG_BAT_*`, raw IMU).
4. Submit the ArduPilot series (see `ardupilot/PR_DESCRIPTION.md` for the open questions).
5. Make PX4 determinism and multi-vehicle runs reproducible; add a gym wrapper for PX4.
