# Architecture

## The key observation

ArduPilot SITL is three things bundled together:
1. the real firmware compiled for a PC;
2. built-in C++ physics models;
3. tooling (`sim_vehicle.py`, MAVProxy).

Only part 1 must stay exactly as it is: rewriting the flight code would invalidate results for anyone flying real ArduPilot. This project keeps part 1 unchanged and replaces part 2, then adds new ways to run it.

The ArduPilot source made that cheap:

| Finding | Where | Consequence |
|---|---|---|
| `main()` is the macro `AP_MAIN`, under `#ifndef` | `AP_HAL/AP_HAL_Main.h` | The vehicle becomes a library entry point (`ap_main`); the build script renames the symbol with `objcopy`. |
| The firmware owns its loop. Physics is stepped **from inside the scheduler's sleep**: `delay_microseconds → wait_clock → _fdm_input_step → sitl_model->update()` | `AP_HAL_SITL/Scheduler.cpp`, `SITL_State.cpp` | The hook is a new physics *model*, called synchronously on the firmware's main thread. |
| The sim clock is set from the physics timestamp (`stop_clock`) | `SITL_State.cpp` | Lockstep, and determinism, come for free. |
| Sensor noise, bias, lag and failures are applied by SITL *after* the model | `SIM_*` parameters | The host supplies ground truth only. ArduPilot's sensor models keep working. |
| On Simulation-on-Hardware boards the model class is a compile-time define | `AP_HAL/SIMState.cpp` | The HITL transport plugs in the same way. |

## Components

```
                         ┌──────────────── rust/ap-embed ────────────────┐
                         │  Physics trait ── Quad / SimpleQuad / your own │
                         │  Scenario (RC timeline)   WebTap (UI)          │
                         └───┬───────────┬───────────┬───────────┬────────┘
         in-process (C ABI)  │   UDP     │   TCP     │  serial   │  pipes
                             ▼           ▼           ▼           ▼
                    SITL::Embed     SIM_JSON    PX4 simulator  SITL::EmbedSerial
                    (ArduPilot)    (ArduPilot)   _mavlink      (ArduPilot, SITL or FC)
                             │                                    │
                    ArduCopter in the same            gym_server (Stepper) ↔ Python
                    process / same wasm module
```

| Piece | File | Role |
|---|---|---|
| C ABI | `include/ap_embed.h` | `init` / `step` / `on_exit` plus two plain structs; see [C ABI](c-abi.md) |
| ArduPilot backend | `SIM_Embed.{h,cpp}` | calls the host each physics frame, sets the clock, applies RC and height above ground |
| HITL transport | `SIM_EmbedSerial.{h,cpp}` | the same structs framed over a UART (CRC, sequence numbers) |
| Rust core | `rust/ap-embed/src/lib.rs` | `Physics` trait, `run_firmware`, `Stepper`, `register_physics` |
| Links | `json_link.rs`, `px4_link.rs`, `hitl_link.rs` | the other connection types, sharing the same `Physics` |
| UI | `web.rs`, `web/index.html` | zero-dependency HTTP + Server-Sent Events, with three.js bundled |

## Two ways to drive the firmware

- **Callback mode** (`run_firmware`). The firmware runs on the calling thread and calls `Physics::step` synchronously; there are no hand-offs. Use it for interactive and batch runs; it's the mode that was benchmarked.
- **Host-driven mode** (`Stepper`). The firmware runs on its own thread and blocks on a zero-capacity channel every frame, so the host owns time. Use it for reinforcement learning, co-simulation and step-debugging. `examples/gym_server` is built on it.

## Threads and processes

- ArduPilot keeps global singletons, so there is **one vehicle per process**. For swarms, run one process per vehicle and connect them to a shared world.
- SITL starts a few helper threads (scripting, some simulated devices). Physics callbacks always run on the firmware main thread.
- Reboot is `execv()` in stock SITL. With an in-process host, the firmware reports `on_exit(-1)` and aborts instead, and the host restarts the process. `EmbedSerial` keeps normal reboots, because its host lives in another process.

## Licensing boundary

ArduPilot is GPLv3. Linking it into a program, whether in-process or in the browser build, makes the distributed binary GPLv3.

The JSON, PX4 and HITL links communicate across a process or device boundary, so a simulator built only on those can be licensed independently. That's why the separate links exist next to the in-process path.
