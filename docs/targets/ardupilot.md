# Target: ArduPilot

There are three ways to connect the Rust physics to ArduPilot.

## 1. In-process (`--model embed`): fastest and deterministic

The firmware is linked into the Rust program. See [Getting started](../getting-started.md) for the build.

```bash
hover    --defaults $D,$P/quad_x.parm --serial0 udpclient:127.0.0.1:14550 [--speedup N] [--web addr|off]
scenario --timeline hop ... -- --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
```

In Rust:

```rust
use ap_embed::{quad::Quad, run_firmware};
run_firmware(Quad::sitl_default(), &["--defaults", "copter.parm,quad_x.parm", "--speedup", "1000"]);
```

- `--speedup` paces wall time through SITL's own `SIM_SPEEDUP` (2 → 2.0× measured). A large value runs flat out.
- The firmware writes `eeprom.bin`, `logs/` and `terrain/` into the working directory, so use one directory per run.

## 2. Separate process over JSON/UDP: no patch needed

Use this with any stock ArduPilot binary, including the Windows one. It's also the licence-independent path.

```bash
json_hover [--listen 0.0.0.0:9002] [--web 127.0.0.1:8080] [--model simple|sitl|indoor] [--timeline hop|sysid|flow|file]
arducopter --model JSON --defaults $D,$P/quad_x.parm --serial0 udpclient:127.0.0.1:14550
```

- RC input travels over JSON as well (up to 12 channels), so `--timeline` scripted flights and the Gymnasium environment (`gym_server --sitl <binary>`) work over this link. That's what the Windows package uses.

`JsonLink` (`src/json_link.rs`) parses ArduPilot's binary servo packet (16 or 32 channels) and answers with the JSON state line. Duplicate frames are answered with the previous state.

It runs about 2.4× slower than in-process: UDP, JSON encoding and parsing, and two processes.

## 3. Over a serial stream (`--model embed-serial:N`)

This is the [HITL](hitl.md) transport. In SITL, a TCP port stands in for the UART:

```bash
arducopter --model embed-serial:5 --serial5 tcp:5765 --defaults $D,$P/quad_x.parm ...
hitl_bridge --tcp 127.0.0.1:5765            # or: libraries/SITL/examples/Embed/embed_serial_host.py
```

## Notes

- Load `quad_x.parm`: ArduPilot's `copter.parm` defaults to a PLUS frame.
- Each process runs one vehicle.
- MAVLink, parameters, logs and every `SIM_*` sensor parameter work as in normal SITL.
