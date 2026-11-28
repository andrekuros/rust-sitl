# 4. Identify a quad from its flight log

**Goal:** estimate battery and thrust parameters from a DataFlash log, load them into the model and check that the simulator now behaves like the vehicle. First on a simulated log, where the truth is known, then on yours.

## 1. Fly an identification flight

The `sysid` timeline does fast climbs and descents, throttle steps across the range and attitude doublets. `params/sysid.parm` allows 5 m/s climbs, because drag is only observable with real vertical speed.

```bash
cd rust/ap-embed
target/release/examples/scenario --timeline sysid --end 150 --trace reference.csv -- \
    --defaults $D,$P/scenario.parm,$P/sysid.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
```

## 2. Fit

```bash
python3 ../../scripts/sysid.py logs/00000001.BIN --mass 0.6 --out fitted.params --truth sitl_default
```

It fits three relations by least squares:

| Quantity | Model | Log messages |
|---|---|---|
| pack resistance R, open-circuit voltage | `V = E0 − k_ah·Ah − R·I` | BAT |
| thrust coefficient K, curve expo e | `−AccZ = K · mean[(1−e)c + e·c²] · V² + …` | IMU, RCOU, BAT |
| vertical drag | `… + dl·vz + dq·vz|vz|` | XKF1 |

Our result against the known truth:

| Parameter | True | Fitted | Error |
|---|---|---|---|
| pack resistance | 20.00 mΩ | 19.99 mΩ | −0.0% |
| K | 0.10603 | 0.10501 | −1.0% |
| expo | 0.650 | 0.635 | −2.3% |
| drag, linear | 0.100 | 0.112 | +11.6% |

## 3. Close the loop

Fly a *different* timeline with the fitted model and compare against the reference model:

```bash
target/release/examples/scenario --timeline hop --end 115 --trace ref_hop.csv -- --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
target/release/examples/scenario --timeline hop --end 115 --params fitted.params --trace fit_hop.csv -- \
    --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
python3 ../../scripts/compare_traces.py ref_hop.csv fit_hop.csv --from 60 --to 110
```

| Signal | Fitted model, RMS diff | A 10%-wrong model, RMS diff |
|---|---|---|
| altitude | 0.002 m | 0.084 m |
| battery voltage | 0.001 V | 0.59 V |
| motor PWM | 0.9 µs | 28.6 µs |

The lesson: **compare motor outputs and battery voltage, not just the trajectory.** The flight controller hides model error by working harder, so both models hold altitude.

## 4. Your own drone

Fly the same pattern in ALT_HOLD with enough room, set `LOG_DISARMED 1`, weigh the vehicle and run `sysid.py` on the log. Samples below 1 m are skipped to avoid ground effect. Windows users: `python\sysid.py` is in the package.

More in [System identification](../system-identification.md).
