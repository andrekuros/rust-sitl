# 7. Hardware in the loop

**Goal:** run the flight code on a real flight controller while the world is simulated on the PC. The board runs its real scheduler, drivers and timing; only the sensors and motors are virtual.

> **Status:** the firmware builds for Cube Orange and the bridge has been tested end to end against a SITL stand-in that speaks the same serial protocol. It has **not yet been run on a physical board**. Reports are welcome.

## How it works

```text
flight controller (EmbedSerial backend)  ── servo frames ──▶  hitl_bridge on the PC
          ▲                                                    (Rust physics, 1200 Hz)
          └────────────── vehicle state ◀──────────────────────┘
            framed 0xA5 0x5A, CRC-16/X25, over USB or a UART
```

ArduPilot's `SimOnHardware` mode runs SITL's sensor models on the board. rust-sitl adds the `EmbedSerial` backend, which exchanges the same C ABI structs as the in-process mode, over a serial port.

## 1. Rehearse with no hardware

The SITL binary can play the board's role over TCP, so you can test the whole chain first:

```bash
$ARDUPILOT/build/sitl/bin/arducopter --model embed-serial:5 --serial5 tcp:5765 \
    --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000 &
cd rust/ap-embed && target/release/examples/hitl_bridge --tcp 127.0.0.1:5765 --timeline hop --trace truth.csv
```

## 2. Build and flash the board firmware

Create a hwdef that includes your board's and enables the backend (patch 0004 adds a Cube Orange example, see [Hardware in the loop](../targets/hitl.md)):

```text
define AP_SIM_EMBED_SERIAL_ENABLED 1
define AP_SIM_FRAME_CLASS EmbedSerial
define AP_SIM_FRAME_STRING "embed-serial:1"      # SERIAL1 = TELEM1
```

```bash
./waf configure --board CubeOrange-SimOnHW-Embed && ./waf copter
```

Flash `build/CubeOrange-SimOnHW-Embed/bin/arducopter.apj` with Mission Planner or QGroundControl. **Remove the propellers**: the board drives its real outputs.

## 3. Connect and fly

Wire TELEM1 to a USB-serial adapter (2 Mbaud capable, e.g. FTDI FT232H or CP2102N):

```bash
hitl_bridge --serial /dev/ttyUSB0 --baud 2000000 --web 127.0.0.1:8080        # Linux/macOS
```

```bat
bin\hitl_bridge.exe --serial COM5 --baud 2000000 --web 127.0.0.1:8080        rem Windows (4-HITL-bridge.bat)
```

Connect the ground station to the board's USB port as usual and fly. The 3D view shows the simulated vehicle.

## What to measure

- **Link throughput** at the bridge: on exit it prints the frames exchanged and the largest number of physics substeps per frame. More than one substep means the link fell behind the physics rate.
- **Timing differences** between SITL and the board for the same `hop` timeline (`--timeline hop --trace truth.csv` on both, then `compare_traces.py`).
