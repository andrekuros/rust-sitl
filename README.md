# ap-embed — ArduPilot firmware in-process with Rust physics

Prototype for a modern, Rust-based alternative to ArduPilot SITL that keeps the
real flight code. The ArduPilot firmware (EKF3, controllers, modes, MAVLink,
parameters, SITL sensor models) is compiled unchanged into a library and runs
**inside a Rust process**, with vehicle physics written in Rust and a browser UI.

Status (2026-11-27, ArduPilot master `caa5f0d`): **working end to end.**
ArduCopter linked into Rust arms, takes off, holds 5 m and lands under an
automated MAVLink test. The same Rust physics also flies a stock, unmodified
ArduCopter over the JSON/UDP link.

![browser UI during hover](docs/ui-hover.png)

## Results

All runs on a 2-core cloud VM, ArduCopter with `copter.parm`.

**Flight test** (`scripts/flight_test.py`: GUIDED, arm, takeoff to 5 m, hold, LAND, disarm)

| Setup | Result | Hover band (target 5.0 m) |
|---|---|---|
| Embedded (firmware linked into Rust, `--model embed`) | PASS | 4.80 – 5.04 m (15 s hold); 4.78 – 5.04 m (40 s hold) |
| Stock ArduCopter + Rust physics over JSON/UDP | PASS | 4.78 – 5.05 m |

**Throughput** (`scripts/bench.py`: running flat out, disarmed, firmware clock measured over MAVLink, 2 runs each)

| Setup | × real time |
|---|---|
| Stock SITL, built-in C++ quad model | 108 |
| Stock SITL + Rust physics over JSON/UDP | 43 |
| **Embedded: firmware + Rust physics, one process** | **122** |

How to read this: embedding is **~2.8× faster than the JSON link** (no UDP, no
JSON encode/parse, no second process), and slightly faster than stock SITL with
its own model. The remaining cost is the firmware itself (mostly EKF3). The
reference Rust model is also simpler than `SIM_Multicopter`, so that margin
partly reflects the model, not only the plumbing.

**Determinism** (`scripts/det_compare.py`: two identical runs, 300 sim-s, on the ground)

| Setup | Identical log records (IMU, BARO, GPS, XKF1/4, ATT, RCOU, CTUN) |
|---|---|
| Embedded | 43 063 / 43 063 |
| Stock SITL | 43 062 / 43 062 |

GPS week-time fields are excluded because SITL seeds them from the wall clock.
Embedding **keeps** SITL's lockstep determinism with external physics. It doesn't
create it: stock SITL's internal model was already deterministic. Flights driven
by a GCS stay non-deterministic, because commands arrive at wall-clock times.
Scripted inputs at sim times would be needed (see next steps).

**Pacing:** `--speedup 2` measured 2.0×, `--speedup 5` measured 5.0×. Use a large
speedup for flat-out batch runs.

## How it works

Findings from the ArduPilot source that made this a small patch (+333 lines, 6 files):

| Finding | Where | Consequence |
|---|---|---|
| `main()` is the macro `AP_MAIN`, guarded by `#ifndef` | `AP_HAL/AP_HAL_Main.h` | The vehicle becomes a library. We just rename the symbol in one object file with `objcopy`, so **one normal build serves both stock and embedded use.** |
| The firmware owns its loop; physics is stepped **from inside the scheduler's sleep** (`delay_microseconds → wait_clock → _fdm_input_step → sitl_model->update()`) | `AP_HAL_SITL/Scheduler.cpp`, `SITL_State.cpp` | Plug in *below* the firmware as a new `SITL::Aircraft` model (`SIM_Embed`, a sibling of `SIM_JSON` without the socket or parser). Rust is called synchronously, on the firmware thread. |
| Sim clock = physics timestamp (`stop_clock`) | `SITL_State.cpp` | Lockstep by construction. |
| Sensor noise, bias, lag and failures are applied by SITL *after* the model | `SITL_State_common`, `SIM_*` params | Rust supplies ground truth only; every `SIM_IMU_*`/`SIM_GPS_*`/`SIM_BARO_*` param keeps working. |
| `exit(0)` on shutdown, `execv()` on reboot | `HAL_SITL_Class.cpp` | Patched: when a Rust host is registered, the firmware returns or reports instead of killing or re-executing the host. Stock behaviour is unchanged. |
| A `wasm` board (Emscripten) already exists upstream | `hwdef/wasm`, `boards.py: WASMBoard` | The in-browser path is partly built already (next steps). |

```
 one Rust process
 ┌───────────────────────────────────────────────────────────────────┐
 │ ap_main()  ← ArduCopter, unmodified flight code                    │
 │   loop() → scheduler sleeps → SITL::Embed::update(servos)          │
 │                                 └─ vtable.step() ─► Rust Physics   │
 │                                 ◄─ ground-truth state ─┘           │
 │   SITL sensor layer (noise/bias/lag) → EKF3 → controllers → PWM    │
 │   MAVLink on UDP/TCP as usual  →  QGroundControl / Mission Planner │
 │ web thread: HTTP + Server-Sent Events → browser 3D UI (offline)    │
 └───────────────────────────────────────────────────────────────────┘
```

### Repository layout

```
include/ap_embed.h                         C ABI: one vtable (init/step/on_exit), two POD structs
ardupilot/0001-SITL-add-embed-physics-backend.patch   git diff vs ArduPilot caa5f0d (verified)
ardupilot/libraries/SITL/SIM_Embed.{h,cpp} the backend, also contained in the patch
scripts/make_embed_lib.sh                  waf build → libarducopter_embed{,_libs}.a
scripts/flight_test.py                     automated takeoff/hover/land over MAVLink
scripts/bench.py                           throughput: stock vs JSON vs embedded
scripts/det_compare.py                     log-level determinism check
rust/ap-embed/
  src/lib.rs        Physics trait, run_firmware (callback mode), Stepper (host-driven mode)
  src/ffi.rs        #[repr(C)] mirror of ap_embed.h
  src/json_link.rs  JsonLink: drive stock ArduPilot over UDP (no linking, no GPL coupling)
  src/models.rs     SimpleQuad: rigid body + motor lag, matches SITL default quad; indoor_18650 preset
  src/web.rs        dependency-free HTTP/SSE server + WebTap physics wrapper
  src/web/          index.html (three.js 3D view, telemetry, motor bars, altitude plot), bundled three.js
  examples/hover.rs       embedded firmware + SimpleQuad + web UI
  examples/json_hover.rs  JSON link server + SimpleQuad + web UI
```

### Two ways to drive the firmware

- **Callback mode** (`run_firmware`): physics runs on the firmware thread. There is no hand-off between threads. This is what was benchmarked.
- **Host-driven mode** (`Stepper`): firmware on its own thread, rendezvous channel per frame, so the host owns the loop (RL environments, co-simulation, step debugging). Tested with a fake firmware; not yet flown with the real one.

## Quick start

```bash
# 1. ArduPilot with the patch
git clone --recursive https://github.com/ArduPilot/ardupilot && cd ardupilot
git checkout caa5f0d      # or try master; the patch is small
git apply /path/to/ap-embed/ardupilot/0001-SITL-add-embed-physics-backend.patch
./waf configure --board sitl && ./waf copter

# 2. Library + Rust
/path/to/ap-embed/scripts/make_embed_lib.sh . /tmp/embed-lib
cd /path/to/ap-embed/rust/ap-embed
AP_EMBED_LIB=/tmp/embed-lib/libarducopter_embed.a cargo build --release --features link --examples

# 3. Fly (UI on http://127.0.0.1:8080)
target/release/examples/hover --defaults $ARDUPILOT/Tools/autotest/default_params/copter.parm \
    --serial0 udpclient:127.0.0.1:14550 --speedup 2
python3 ../../scripts/flight_test.py --conn udpin:0.0.0.0:14550 --alt 5 --hold 15
# or connect QGroundControl / Mission Planner to UDP 14550

# Stock ArduPilot via JSON instead (no patch, no linking):
target/release/examples/json_hover            # physics on UDP 9002, UI on :8080
arducopter --model JSON --defaults copter.parm --serial0 udpclient:127.0.0.1:14550
```

`cargo test` (without `--features link`) runs the 11 unit/integration tests with no ArduPilot needed.

## Known constraints

1. **One vehicle per process.** ArduPilot uses global singletons (`AP::ahrs()`, …). For swarms, run one process per vehicle, with shared memory to a central Rust world.
2. **No in-process reboot.** On a reboot request the firmware reports `on_exit(-1)` and aborts. The host restarts the process.
3. **Linux x86-64 only so far.** macOS needs the same objcopy step plus different link flags (no `--wrap,malloc`). Windows native SITL isn't supported upstream (use WSL).
4. **License.** A binary with ArduPilot linked in is GPLv3 when you distribute it. `JsonLink` keeps a license-independent path: the Rust simulator alone talks to any stock ArduPilot.
5. **The reference model is deliberately simple** (constant battery voltage, no ground effect, no aero beyond linear drag). Fidelity comes next, from your own flight logs.

## Next steps

1. **Fidelity for the indoor quad:** 18650 voltage sag, ground effect, optical-flow and downward-rangefinder models, prop/motor curves. Fit them to real DataFlash logs (system identification) and validate sim against flight. This is the publishable contribution.
2. **Deterministic scenarios:** a Rust-side mission/RC script injected at sim timestamps, so whole flights are bit-for-bit reproducible (regression tests, Monte Carlo).
3. **Fly `Stepper` with the real firmware**, and wrap it as a Python/gym environment.
4. **PX4 support** through its simulator MAVLink interface (`HIL_SENSOR`/`HIL_ACTUATOR_CONTROLS`) with the same `Physics` trait.
5. **Browser-only:** build the same ABI for the upstream `wasm` board, compile the Rust physics to WebAssembly, and run firmware + physics + UI in one tab.
6. **HITL bridge for your Phase 2 PCB:** feed the same Rust physics to a real flight controller over USB/serial.
7. **Upstream:** propose `SIM_Embed` to ArduPilot. It's small, optional and mirrors `SIM_JSON`.
