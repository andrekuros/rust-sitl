# Windows

rust-sitl runs on plain Windows: no WSL, no Linux VM and no compiler. Download the release zip, unzip it anywhere and double-click a launcher.

## What you get

`rust-sitl-windows-x64.zip`, built and flight-tested on Windows by the release workflow:

| Launcher | What it does |
|---|---|
| `1-Fly-with-Mission-Planner.bat` | ArduCopter + Rust physics + the 3D view; fly it from Mission Planner or QGroundControl on UDP 14550 |
| `2-Scripted-flight.bat` | a complete automatic flight (arm, climb, doublets, throttle steps, LAND), no ground station needed |
| `3-Browser-simulator.bat` | ArduCopter + physics compiled to WebAssembly, running in your browser |
| `4-HITL-bridge.bat` | physics for a real flight controller over a COM port |
| `5-Python-gym-demo.bat` | the Gymnasium environment (needs Python: `pip install numpy gymnasium`) |

Inside the zip:

| Folder | Contents |
|---|---|
| `ardupilot\` | `ArduCopter.elf.exe`, ArduPilot SITL built for Windows with the rust-sitl patches, plus the Cygwin DLLs it needs. This is the same kind of build ArduPilot's CI produces and Mission Planner's simulator downloads. |
| `bin\` | `json_hover.exe` (physics + 3D view), `gym_server.exe`, `hitl_bridge.exe`, `px4_hover.exe`, `serve_web.exe` |
| `params\` | `copter.parm` and the rust-sitl parameter files |
| `web-wasm\` | the browser build |
| `python\` | Gymnasium environment, `sysid.py`, `compare_traces.py`, `check_flight_log.py`, flight-test scripts |

Windows Firewall may ask about network access the first time. Everything talks over 127.0.0.1, so allowing private networks is enough.

## How it differs from Linux

| | Linux / macOS | Windows |
|---|---|---|
| Firmware ↔ physics | in one process (C ABI), or JSON | two programs over JSON/UDP |
| Speed, flat out | ~127× real time in-process | ~50× (JSON link; measured on Linux) |
| Scripted flights, Gym | in-process or JSON | JSON (RC goes over JSON too) |
| Browser build | yes | yes, identical |
| HITL | `/dev/ttyUSB0` | `COM5` |
| PX4 | yes | `px4_hover.exe` runs; PX4 itself needs WSL/Linux |
| Building from source | waf + cargo | Rust tools: `cargo build --release --examples`; ArduPilot: Cygwin (see the release workflow) |

**Why no in-process mode on Windows?** ArduPilot's Windows build relies on Cygwin's POSIX layer. Linking that into a native Windows program isn't practical. The JSON link gives the same flight behaviour in two processes, and ArduPilot waits for every reply, so it's still lockstep.

## Using it from Python on Windows

```python
from ap_embed_env import ApEmbedHoverEnv
env = ApEmbedHoverEnv(sitl_exe=r"ardupilot\ArduCopter.elf.exe", copter_parm=r"params\copter.parm")
```

On Windows the environment always uses the JSON backend: `gym_server.exe --sitl ArduCopter.elf.exe` starts SITL and holds each reply until you step. Runs are deterministic: replaying the same actions gives identical observations.

## Building the Windows package yourself

The workflow `.github/workflows/release.yml` builds everything on GitHub's Windows runners:
1. ArduPilot at the series' base commit, with `ardupilot/patches/*.patch` applied.
2. Built with Cygwin (`--toolchain x86_64-pc-cygwin`), the same toolchain as ArduPilot's `cygwin_build.yml`.
3. The Rust tools.
4. The browser build (on Linux).

It then flight-tests the assembled zip on Windows:
- a scripted flight, checked with `check_flight_log.py`;
- the Gymnasium demo;
- the web server's isolation headers.

Run it from the Actions tab (*Release packages → Run workflow*), or push a `v*` tag to attach the zips to a GitHub release.

For the Rust tools alone:

```powershell
cd rust\ap-embed
cargo build --release --examples      # json_hover, gym_server, hitl_bridge, px4_hover, serve_web
```

## Troubleshooting

| Symptom | Fix |
|---|---|
| A window opens and closes immediately | run the `.bat` from a Command Prompt to read the error; check that nothing was blocked by antivirus |
| Mission Planner doesn't connect | connect manually: UDP, port 14550 |
| Browser page says it needs cross-origin isolation | open it via `3-Browser-simulator.bat` (it starts `serve_web.exe`), not by double-clicking `index.html` |
| HITL: "Access is denied" on the COM port | close Mission Planner or any other program using that port |
