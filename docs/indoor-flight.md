# Indoor flight: the 18650 quad without GPS

## Vehicle

`Quad::indoor_18650()` is about 600 g, 0.16 m diagonal, 3" props, with a 2S1P 18650 pack. Load its parameters on top of the defaults:

```
params/indoor_18650.parm   X frame, MOT_THST_HOVER 0.45, MOT_THST_EXPO 0.6, MOT_SPIN_MIN 0.12,
                           MOT_BAT_VOLT_MAX/MIN 8.4/6.0 (sag compensation),
                           BATT_LOW/CRT/ARM_VOLT 6.6/6.2/7.0, BATT_CAPACITY 3000
```

Without these, the 2S pack trips failsafe thresholds meant for 4S, and arming fails with "Battery low voltage failsafe".

ArduCopter's stock gains fly this model, but a real airframe needs tuning.

## Optical flow, no GPS

```
params/indoor_flow.parm    GPS1_TYPE 0, SIM_FLOW_ENABLE 1, FLOW_TYPE 10,
                           RNGFND1_TYPE 100 (down, 0.05-8 m),
                           EK3_SRC1_POSXY 0, EK3_SRC1_VELXY 5 (flow), EK3_SRC1_POSZ 1 (baro),
                           EK3_SRC1_YAW 1, FLTMODE2 5 (LOITER)
```

SITL computes the flow and rangefinder readings from the Rust state, using the height above the surface the Rust world reports (ABI v2). So obstacles are seen.

```bash
scenario --model indoor --timeline flow --trace truth.csv -- \
  --defaults $D,$P/scenario.parm,$P/indoor_18650.parm,$P/indoor_flow.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
```

The `flow` timeline takes off in ALT_HOLD to about 2 m, switches to LOITER, nudges right and forward, then lets go. Results:
- after each nudge the vehicle brakes and holds; east stays within 3 cm, and north drifts ~14 cm over 5 s, which is realistic for flow-only navigation;
- EKF height error is ≤ 4 cm against truth over the whole flight.

**Don't loiter below about 1 m.** Near the ground ArduCopter's takeoff and touchdown ground-effect handling de-weights the barometer, and the EKF height drifts. That's real ArduPilot behaviour, and the simulator reproduces it.

## Obstacles

```bash
scenario ... --box 2,4,-0.75,4,5.6,0       # a 0.75 m table under the flight path
```

When the vehicle crosses the table, the rangefinder distance drops, and ArduCopter's surface tracking climbs to keep its height above the surface: 2.19 → 2.87 m absolute, back down after leaving it.
