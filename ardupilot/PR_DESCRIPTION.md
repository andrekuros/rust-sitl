# SITL: Embed / EmbedSerial physics backends (in-process hosts and HITL)

**Draft, not yet submitted.** It's based on master `caa5f0d` (2026-11-27). The series is in `patches/`: five commits, one subsystem each, and every commit builds.

## What this adds

1. **`--model embed`**: the vehicle physics comes from a *host program* through a small, versioned C ABI (`libraries/SITL/ap_embed.h`).
   - Build a vehicle with `-DAP_MAIN=ap_main` (or rename `main` in the vehicle object) and link it into the host.
   - The backend is called exactly where `SIM_JSON` is (`SITL_State::_fdm_input_local`), just without the socket and parser.
   - The firmware clock follows the host's timestamps, so runs are lockstep. With scripted RC input (ABI v2) whole flights are bit-for-bit reproducible.
   - All of SITL's sensor models, failure injection and `SIM_*` parameters still apply on top of the host's ground truth.
2. **`--model embed-serial:N`**: the same structs over a UART, framed with a CRC.
   - In SITL it lets another process supply the physics through a serial port.
   - On a Simulation-on-Hardware board it gives **hardware-in-the-loop with external physics**: `AP_SIM_FRAME_CLASS EmbedSerial`, plus an example `CubeOrange-SimOnHW-Embed` hwdef.
3. **`Aircraft::height_agl_override()`**: a backend that knows the true height above the surface below the vehicle can report it (e.g. a table under an indoor copter). SITL's optical-flow and downward-rangefinder emulation then use it instead of the flat-earth estimate.
4. `libraries/SITL/examples/Embed/embed_serial_host.py`: a dependency-free Python host, and the new Copter autotest `EmbedSerialPhysics` uses it.

## Why

- **Fast, deterministic external physics.** Linked in-process, a Rust host runs ArduCopter at ~122× real time on a 2-core VM. That is against ~108× for stock SITL with `SIM_Multicopter` and ~43× for the same Rust physics over the JSON backend.
- **Reproducibility.** Two runs of a scripted flight (arm, climb, doublets, throttle steps, LAND; no GCS) give byte-identical DataFlash logs. GPS week time is excluded because it's seeded from the wall clock.
- **Research and teaching.** The same physics serves ArduPilot in-process, PX4 (over its simulator MAVLink) and the browser: the `wasm` board plus the host linked into one WebAssembly module.
- **HITL** with a PC-side physics model on real flight controllers, using the existing Simulation-on-Hardware infrastructure.

## Design notes

- **No behaviour change for existing users.**
  - The new models are opt-in.
  - The HAL exit/reboot change applies only when a host has registered in-process via `ap_embed_register()`.
  - `EmbedSerial` registers through an internal function and keeps normal reboot behaviour.
  - `height_agl_override()` defaults to `false`.
- `embed-serial` is placed before `embed` in `model_constructors`, because names are matched by prefix.
- In SITL, `EmbedSerial` counts its reply timeout in wall time, because the SITL clock is stopped while the physics steps. If the host stops answering for 5 s it panics, rather than letting the firmware crawl at one frame per timeout. On hardware it holds the last state.
- A host's floating-point code runs under SITL's FP exception traps. That's worth stating in the docs, since it surprised the first host implementation (a divide-by-zero in a clamped ground-effect formula).

## Testing done

- `Tools/autotest/autotest.py test.Copter.EmbedSerialPhysics`: **PASSED**.
- Regression checks: `test.Copter.OpticalFlow` and `test.Copter.MAV_CMD_NAV_RETURN_TO_LAUNCH` **PASSED**.
- `CubeOrange-SimOnHW-Embed` builds (arm-none-eabi-gcc 13.3.1). Flash use is 1.48 MB; `EmbedSerial` is in the image. **Not flown on a physical board yet.**
- Each commit builds for `sitl`; flake8 is clean for the touched Python files.
- Out of tree (ap-embed, Rust):
  - takeoff/hover/land via MAVLink on `embed`, `JSON` and `embed-serial`
  - GPS-denied optical-flow LOITER on `embed`, with EKF height error ≤ 4 cm against truth
  - surface tracking over a box via `height_agl_override`

## Open questions for reviewers

- Is `SIM_Embed` welcome in-tree as an extension point, or should only `EmbedSerial` and the height override go in?
- Should `-DAP_MAIN=ap_main` become a documented waf option, e.g. `--embed-lib` producing a static library?
- ABI policy: the structs are append-only with `abi_version`. Is that enough, or should there be a size field per struct?
