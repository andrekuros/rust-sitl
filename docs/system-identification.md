# System identification

`scripts/sysid.py` fits the vehicle model from an ArduPilot DataFlash log. That can be a log from your real drone or from the simulator. Validate the method on a simulated log, where the truth is known, before trusting it on hardware.

## What it estimates

| Quantity | Model | Log messages |
|---|---|---|
| Pack resistance R, open-circuit voltage E0 and its slope | `V = E0 − k_ah·Ah − R·I` (under load) | BAT |
| Thrust coefficient K and curve expo e | `−AccZ = K · mean_i[(1−e)c_i + e·c_i²] · V² + …` | IMU, RCOU, BAT, PARM |
| Vertical drag (linear, quadratic) per mass | `… + dl·vz + dq·vz|vz|` | XKF1 |

- Thrust is along body z and the IMU measures specific force on body z, so **no tilt correction is needed** for thrust.
- Only the ratio thrust/mass is observable from IMU data. Pass `--mass` to get newtons.
- Samples below `--min-alt` (default 1 m) are skipped to avoid ground effect.

```bash
python3 scripts/sysid.py flight.BIN --mass 0.6 --out fitted.params [--truth sitl_default]
```

## The flight to fly

Drag is only observable with real vertical speed. The `sysid` timeline (with `params/sysid.parm`: 5 m/s climb, 4 m/s descent) does fast climbs and descents, throttle steps across the range, and attitude doublets.

On a real vehicle, fly the same pattern in ALT_HOLD with enough room.

## Validation on simulated logs

| Parameter | True | Fitted | Error |
|---|---|---|---|
| pack resistance | 20.00 mΩ | 19.99 mΩ | −0.0% |
| K | 0.10603 | 0.10501 | −1.0% |
| expo | 0.650 | 0.635 | −2.3% |
| drag, linear | 0.100 | 0.112 | +11.6% |
| drag, quadratic | 0.033 | 0.024 ± 0.011 | −27.5% (≈1σ) |

On a gentle flight (≤ 2 m/s vertical) the drag terms are not identifiable; they come out with the wrong sign. That's a property of the data, not a bug.

Independently, ArduPilot's own learned hover throttle (`CTUN.ThH`) converged to 0.390, the model's design value.

## Closing the loop

Load the fitted parameters into the model, fly a *different* scenario, and compare with the reference:

```bash
scenario --timeline hop --params fitted.params --trace fit.csv ...
python3 scripts/compare_traces.py reference.csv fit.csv --from 60 --to 110
```

| Signal | Fitted model, RMS diff | A 10%-wrong model, RMS diff |
|---|---|---|
| altitude | 0.002 m | 0.084 m |
| battery voltage | 0.001 V | 0.59 V |
| motor PWM | 0.9 µs | 28.6 µs |

**Compare motor outputs and battery voltage, not just the trajectory.** The flight controller compensates for model error, so both models hold altitude. The mismatch shows up in what the controller had to do.

## Not yet covered

The motor time constant and inertia need faster logging than the default 10 Hz RCOU. Use the batch IMU sampler (`INS_LOG_BAT_*`) and faster output logging.
