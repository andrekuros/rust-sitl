# rust-sitl

**Real autopilot firmware, Rust vehicle physics.** This is a modern, research-oriented alternative to the physics side of ArduPilot SITL. It keeps the real flight code: EKF3, controllers, modes, MAVLink, parameters and SITL's sensor models all run unchanged. The vehicle physics is written in Rust (crate `ap-embed`), and the same physics drives every target below.

| Target | How it connects | Status |
|---|---|---|
| ArduPilot, in-process | firmware linked into the Rust program (C ABI, `--model embed`) | flies; scripted flights bit-identical |
| ArduPilot, separate process | stock binary over the JSON/UDP backend | flies, no patch needed |
| PX4 | PX4's simulator MAVLink, lockstep TCP 4560 | flies |
| Browser | ArduCopter + Rust physics in one WebAssembly module | flies at 1× in Chrome |
| Real flight controller (HITL) | `EmbedSerial` backend ↔ `hitl_bridge` on the PC | firmware builds; **not yet run on a board** |
| Python / RL | host-driven stepping as a Gymnasium env | works; replay bit-identical |

**Platforms:** Linux and macOS (everything); **Windows without WSL**, via a one-click release zip with ArduCopter built for Windows, the Rust tools, the browser build and launchers ([docs/windows.md](docs/windows.md)).

![Live UI during a hover](docs/images/ui-hover.png)

## Headline results

These were measured on a 2-core cloud VM. Methods are in [docs/results.md](docs/results.md).

- **Speed:** 127× real time with the firmware and physics in one process. Stock SITL ran at 117× and the JSON link at 52×.
- **Determinism:** a full scripted flight, run twice, gives byte-identical ground truth and 15,803 of 15,803 identical DataFlash records.
- **System identification:** recovers pack resistance (−0.0%), thrust coefficient (−1.0%) and thrust expo (−2.3%) from a flight log.
- **Indoor GPS-denied flight:** optical-flow LOITER holds position, with EKF height error ≤ 4 cm, and surface tracking works over a table.

## Quick start

```bash
# 1. ArduPilot with the patch series
git clone --recursive https://github.com/ArduPilot/ardupilot && cd ardupilot
git checkout caa5f0d && git am /path/to/rust-sitl/ardupilot/patches/*.patch
./waf configure --board sitl && ./waf copter

# 2. firmware library + Rust
/path/to/rust-sitl/scripts/make_embed_lib.sh . /tmp/embed-lib
cd /path/to/rust-sitl/rust/ap-embed
cargo test                                   # 33 tests, no ArduPilot needed
AP_EMBED_LIB=/tmp/embed-lib/libarducopter_embed.a cargo build --release --features link --examples

# 3. fly: browser UI on http://127.0.0.1:8080, ground station on UDP 14550
target/release/examples/hover \
  --defaults $ARDUPILOT/Tools/autotest/default_params/copter.parm,../../params/quad_x.parm \
  --serial0 udpclient:127.0.0.1:14550
```

[docs/getting-started.md](docs/getting-started.md) walks through this with prerequisites and a first automated flight.

## Documentation

**Documentation site, with tutorials, downloads and a live in-browser simulator: <https://andrekuros.github.io/rust-sitl/>** (rebuilt on every push to `main`; source in `docs/`).

| Guide | What's in it |
|---|---|
| [Getting started](docs/getting-started.md) | prerequisites, builds, first flight, the web UI |
| [Windows](docs/windows.md) | the Windows package, launchers, what differs from Linux |
| [Architecture](docs/architecture.md) | how the firmware and physics share a process, driving modes, licensing |
| [C ABI](docs/c-abi.md) | `ap_embed.h` structs, flags, conventions, versioning |
| [Physics models](docs/physics-models.md) | `Quad` (18650 pack, ground effect, indoor world), `SimpleQuad`, parameter files |
| [Scenarios & determinism](docs/scenarios.md) | RC timelines at sim time, reproducible flights, log comparison |
| [System identification](docs/system-identification.md) | fitting a model from DataFlash logs and validating it |
| [Indoor flight](docs/indoor-flight.md) | the 18650 indoor quad, optical flow without GPS, obstacles |
| [Python / Gymnasium](docs/python-gym.md) | the RL environment and its protocol |
| Targets: [ArduPilot](docs/targets/ardupilot.md) · [PX4](docs/targets/px4.md) · [Browser](docs/targets/browser.md) · [HITL](docs/targets/hitl.md) | per-target setup |
| [Results](docs/results.md) | every measurement and how to reproduce it |
| [Troubleshooting](docs/troubleshooting.md) | known pitfalls and their fixes |
| [ArduPilot upstream](docs/ardupilot-upstream.md) | the patch series and the draft PR |

## Repository layout

```
include/ap_embed.h        C ABI shared with ArduPilot (v2)
ardupilot/                patch series for ArduPilot + copies of the new files + draft PR text
rust/ap-embed/            the Rust crate: physics, links (JSON, PX4, HITL), scenarios, web UI, examples
rust/ap-embed-wasm/       glue for the browser build (linked into ArduPilot's wasm board)
web-wasm/                 the browser app
python/                   Gymnasium environment + demo
params/                   ArduPilot parameter files (X frame, scenarios, sysid, indoor quad, optical flow)
scripts/                  build helpers, flight tests, benchmark, determinism, sysid, trace tools
windows/                  Windows launchers (.bat) and README for the release zip
docs/                     guides and images
```

## Status and limits

- **One vehicle per process,** because ArduPilot uses global singletons. Run one process per vehicle for swarms.
- **No in-process reboot.** The host is told and restarts the process.
- **HITL is built and tested over a serial stream, but not yet on a physical board.**
- **Indoor quad parameters are estimates** until fitted from real flights.
- **Licence:** GPL-3.0-or-later ([LICENSE](LICENSE)). Binaries with ArduPilot linked in are GPLv3. The JSON, PX4 and HITL links keep the simulator separable from the firmware.

## Citing

If you use this in academic work, see [CITATION.cff](CITATION.cff).
