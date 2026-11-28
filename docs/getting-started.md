# Getting started

> **On Windows?** You don't need any of this: download `rust-sitl-windows-x64.zip` from the releases and see [Windows](windows.md). This guide builds everything from source on Linux or macOS.

This guide takes you from a clean Linux machine to an automated takeoff, hover and landing. The firmware runs inside the Rust process.

## Prerequisites

| Tool | Why | Tested with |
|---|---|---|
| Linux x86-64 | ArduPilot SITL host | Ubuntu 24.04 |
| ArduPilot build deps | `./waf` | see ArduPilot's `Tools/environment_install/install-prereqs-ubuntu.sh` |
| Rust (stable) | the crate | 1.97 |
| Python 3 + `pymavlink` | flight-test scripts | 3.13, pymavlink 2.4 |
| `numpy` | system identification | 2.x |

Optional extras:
- **PX4:** PX4-Autopilot and its Python requirements.
- **Browser build:** Emscripten SDK, plus nightly Rust with `rust-src`.
- **HITL:** `arm-none-eabi-gcc`.
- **RL:** `gymnasium`.

## 1. Build ArduPilot with the patch series

```bash
git clone --recursive https://github.com/ArduPilot/ardupilot
cd ardupilot
git checkout caa5f0d                     # the series is based here; newer master may need a rebase
git am /path/to/rust-sitl/ardupilot/patches/*.patch
./waf configure --board sitl
./waf copter
export ARDUPILOT=$PWD
```

The patches add two SITL models, `embed` and `embed-serial`. Nothing changes for existing SITL users; see [ArduPilot upstream](ardupilot-upstream.md).

## 2. Turn the build into a library

```bash
/path/to/rust-sitl/scripts/make_embed_lib.sh $ARDUPILOT /tmp/embed-lib
```

This collects the vehicle objects and renames `main` to `ap_main` in the one object that defines it, so a single normal build serves both stock and embedded use. It produces:
- `libarducopter_embed.a`, the vehicle objects, which are linked whole;
- `libarducopter_embed_libs.a`, ArduPilot's library archive, which is linked normally.

## 3. Build and test the Rust crate

```bash
cd /path/to/rust-sitl/rust/ap-embed
cargo test                                # 33 tests; no ArduPilot needed
AP_EMBED_LIB=/tmp/embed-lib/libarducopter_embed.a \
  cargo build --release --features link --examples
```

Without `--features link`, everything except the embedded examples builds and runs. That includes the JSON, PX4 and HITL links, the models, scenarios and the web UI.

## 4. First flight

Run these in two terminals:

```bash
P=/path/to/rust-sitl/params
D=$ARDUPILOT/Tools/autotest/default_params/copter.parm

# terminal 1: ArduCopter inside the Rust process, at 5x real time
target/release/examples/hover --defaults $D,$P/quad_x.parm \
    --serial0 udpclient:127.0.0.1:14550 --speedup 5

# terminal 2: automated GUIDED takeoff to 5 m, 15 s hover, LAND
python3 /path/to/rust-sitl/scripts/flight_test.py --conn udpin:0.0.0.0:14550 --alt 5 --hold 15
```

You should see `PASS` and a hover band of about 4.8–5.05 m.

While it runs, open **http://127.0.0.1:8080** for the live 3D view, telemetry, motor bars and altitude plot. Disable the UI with `--web off`.

You can also connect QGroundControl or Mission Planner to UDP 14550 instead of running the script.

> Always load `params/quad_x.parm` (or `scenario.parm`, which includes it). The Rust models are X-frame quads, and ArduPilot's `copter.parm` defaults to a PLUS mixer. See [Troubleshooting](troubleshooting.md).

## 5. A flight with no ground station at all

```bash
target/release/examples/scenario --timeline hop --end 115 --trace truth.csv -- \
    --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
python3 /path/to/rust-sitl/scripts/trace_summary.py truth.csv
```

The vehicle arms on an RC switch at 60 s, climbs, flies doublets and throttle steps, and lands. Run it twice and compare: the two runs are identical ([Scenarios](scenarios.md)).

## Where next

- [Indoor flight](indoor-flight.md): the 18650 quad on optical flow, with no GPS.
- [System identification](system-identification.md): fit the model to your own flight logs.
- [PX4](targets/px4.md), [Browser](targets/browser.md), [HITL](targets/hitl.md).
