# Scenarios and determinism

## Why scenarios

A ground station sends commands at **wall-clock** times, so two runs never see a command at the same simulated instant. A `Scenario` feeds the firmware's RC receiver (ABI `HAS_RC`) from a timeline keyed on **physics time** instead. The whole flight then replays bit-for-bit: arming, mode changes and stick inputs.

## Timeline format

```text
# t_s   channel   pwm          (# starts a comment)
60.0    arm       1900         # names: roll pitch throttle yaw mode arm, or 1..16
62.0    throttle  1850
66.0    throttle  1500
98.0    mode      1900         # LAND
```

- Defaults before the first event: sticks centred, throttle 1000, mode slot 1, arm switch off.
- Built-in timelines: `hop` (doublets and throttle steps), `sysid` (fast climbs and descents), `flow` (indoor LOITER).

Load `params/scenario.parm` so the channels mean what the timeline expects:

| Parameter | Value | Meaning |
|---|---|---|
| `FRAME_TYPE` | 1 | X frame (the Rust models are X) |
| `FLTMODE_CH` | 5 | mode on channel 5 |
| `FLTMODE1` | 2 | ALT_HOLD at PWM ≤ 1230 |
| `FLTMODE2` | 5 | LOITER at PWM 1231–1360 (GPS position hold) |
| `FLTMODE6` | 9 | LAND at PWM ≥ 1750 |
| `RC7_OPTION` | 153 | arm/disarm switch |
| `LOG_DISARMED` | 1 | log from boot (for comparison) |

`params/indoor_flow.parm` sets the same LOITER slot for flow-based flight.

## Running

```bash
scenario [--model sitl|indoor] [--timeline hop|sysid|flow|file.txt] [--end 120]
         [--trace truth.csv] [--params fitted.params] [--box ...] [--web addr|off] -- <SITL args>
```

- `--trace` writes 50 Hz ground truth: position, velocity, attitude, battery, height above ground, motor PWM and RC.
- The run exits at `--end` sim-seconds.

## Checking determinism

```bash
for r in a b; do mkdir -p $r && (cd $r && scenario --timeline hop --end 115 --trace truth.csv -- \
    --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000); done
cmp a/truth.csv b/truth.csv                                    # byte-identical
python3 scripts/det_compare.py a/logs/00000001.BIN b/logs/00000001.BIN --until 112
```

`det_compare.py` compares IMU, BARO, GPS, XKF1, XKF4, ATT, RCOU and CTUN record by record. NaN counts as equal to NaN. It ignores `GPS.GMS`/`GWk`, which SITL seeds from the wall clock at start.

Result: **15,803 / 15,803 identical records**, and ground-truth traces identical byte for byte.

Stock SITL with its built-in model is also deterministic on the ground. Embedding *keeps* that property while the physics comes from outside.
