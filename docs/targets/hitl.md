# Target: Hardware-in-the-loop

A real flight controller runs the real flight code with simulated sensors. This is ArduPilot's **Simulation-on-Hardware**. The vehicle physics runs on a PC: every physics frame, the board sends its motor outputs over a serial port and the PC answers with the vehicle state.

> **Status:** the firmware builds for CubeOrange (1.48 MB of 2 MB flash), and the transport is tested end to end over a serial byte stream in SITL (777k frames, plus ArduPilot's autotest). It has **not yet been run on a physical board**.

## Firmware

`libraries/AP_HAL_ChibiOS/hwdef/CubeOrange-SimOnHW-Embed/hwdef.dat` builds on upstream's `CubeOrange-SimOnHardWare`:

```
define AP_SIM_EMBED_ENABLED 1
define AP_SIM_EMBED_SERIAL_ENABLED 1
define AP_SIM_FRAME_CLASS EmbedSerial
define AP_SIM_FRAME_STRING "embed-serial:1"      # SERIAL1 = TELEM1
```

```bash
./waf configure --board CubeOrange-SimOnHW-Embed && ./waf copter
# flash build/CubeOrange-SimOnHW-Embed/bin/arducopter.apj with Mission Planner / QGroundControl
```

Other boards: copy the pattern onto any board that has (or gets) a SimOnHW variant.

## PC side

```bash
hitl_bridge --serial /dev/ttyUSB0 [--baud 2000000] [--model sitl|indoor] [--web 127.0.0.1:8080]
```

- Use a USB-serial adapter on TELEM1. `hitl_bridge` sets the port to raw mode with `stty`.
- Use `--timeline` only for unattended tests. On a bench you'd normally fly with the board's own receiver.
- The physics steps cover the **firmware time elapsed** since the previous frame, sub-stepped at the model's dt, because the board's clock is real.

## Behaviour on the board

| Situation | Behaviour |
|---|---|
| Boot before the PC is ready | the board waits and re-announces every second |
| A reply is late (200 ms) | the last state is held, with its clock advanced, and counted in `timeouts` |
| Stale or corrupt reply | dropped (sequence number, CRC); counted in `crc_errors` |

In SITL, a host that stops answering for 5 s triggers a panic, rather than leaving the firmware crawling at one frame per timeout.

## Testing without hardware

```bash
arducopter --model embed-serial:5 --serial5 tcp:5765 --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000 &
hitl_bridge --tcp 127.0.0.1:5765 --timeline hop --trace truth.csv
```

There's also a dependency-free Python host: `libraries/SITL/examples/Embed/embed_serial_host.py --tcp 127.0.0.1:5765`. ArduPilot's autotest `test.Copter.EmbedSerialPhysics` uses it.

## On real hardware, check

- **Round-trip latency.** USB polling means ~1 ms, so it should stay well under one physics frame at the chosen `SIM_RATE_HZ`.
- **Throughput.** 88 + 272 bytes per frame plus framing is ≈ 0.45 MB/s at 1.2 kHz. Lower the rate if the UART can't sustain it.
- **Props off on the bench.** In Simulation-on-Hardware the outputs can still drive real ESCs.
