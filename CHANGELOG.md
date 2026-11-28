# Changelog

## Unreleased

### Added
- **Documentation site** (mdBook, `.github/workflows/site.yml`): deployed to GitHub Pages on every push to `main`. It includes:
  - eight tutorials whose example code is pulled from tested files;
  - Rust API docs;
  - the latest Windows and browser packages;
  - the live browser simulator (cross-origin isolation through `coi-serviceworker`).

  Pushes to `main` that touch packaged files now also rebuild the packages.
- `examples/gust.rs`: wind-gust disturbance rejection in LOITER, using the new `Quad::ext_force_ned` and `Quad::time()`.
- `python/examples/tune_hover_cem.py`: cross-entropy-method tuning of a hover controller against the real firmware.
- `params/scenario.parm`: `FLTMODE2 5` (LOITER on mode PWM 1231–1360).
- **Windows support without WSL:**
  - a release zip with ArduCopter SITL built for Windows (Cygwin, with the patch series), the Rust tools as `.exe`s, the browser build, and one-click launchers;
  - built and flight-tested on Windows by `.github/workflows/release.yml`.
- **RC input over the JSON link** (12 channels): scripted flights and the Gymnasium environment work with a stock or Windows SITL binary.
- `gym_server --sitl <binary>`: a JSON backend that works on any OS. The Python env picks it automatically on Windows.
- `serial.rs`: COM ports on Windows (SetCommState) for `hitl_bridge --serial COM5`.
- `serve_web`: dependency-free static server with COOP/COEP headers, for the browser build.
- `json_hover --model/--timeline`; `scripts/check_flight_log.py`.
- CI runs on Linux, Windows and macOS.

## 0.1.0 — 2026-11-28

First version: the ArduPilot firmware in-process with Rust physics, and the same physics on five more targets.

### Added

**ArduPilot side**
- C ABI `ap_embed.h` v2: servo/wind → state, plus RC input and height above ground.
- ArduPilot `SITL::Embed` backend; firmware as a library via `make_embed_lib.sh`.
- Patch series for ArduPilot (5 commits) with the `EmbedSerialPhysics` autotest, and a draft PR.

**Physics models**
- `Quad` model: 18650 pack (OCV, R, capacity), voltage-dependent thrust, ESC lag, ground effect, drag, indoor world with boxes; `SimpleQuad` reference model.

**Links**
- `JsonLink` for stock ArduPilot.
- `Px4Link` for PX4 lockstep, with a dependency-free MAVLink v2 codec that's byte-identical to pymavlink.
- HITL: `SITL::EmbedSerial` on the board, `HitlLink` / `hitl_bridge` on the PC; `CubeOrange-SimOnHW-Embed` board definition.

**Tools**
- Scenarios: RC timelines at sim time, giving bit-identical flights; `det_compare.py`.
- System identification (`sysid.py`), `compare_traces.py`, and `--params` / `--box` on `scenario`.
- Host-driven `Stepper`, `gym_server` and a Gymnasium environment.
- Web UI with zero dependencies (HTTP + Server-Sent Events, bundled three.js).
- Browser build: ArduCopter and the Rust physics in one WebAssembly module.

### Known limits

- One vehicle per process.
- HITL not yet run on a physical board.
- Indoor-quad parameters are estimates.
