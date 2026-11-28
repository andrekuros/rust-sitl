# 5. Indoor flight: optical flow and obstacles

**Goal:** fly a small 2S 18650 quad with no GPS, holding position on optical flow and a downward rangefinder, and see surface tracking react to a table.

## The vehicle

`--model indoor` is a 2S2P 18650 quad: real pack sag under load, voltage-dependent thrust and ground effect. Two parameter files configure ArduCopter:

| File | What it sets |
|---|---|
| `params/indoor_18650.parm` | X frame, hover throttle 0.45, battery failsafe voltages for 2S, voltage compensation |
| `params/indoor_flow.parm` | GPS off, simulated flow sensor, rangefinder down (0.05–8 m), EKF3 sources: velocity from flow, height from baro, LOITER on mode slot 2 |

## Fly it

```bash
cd rust/ap-embed
target/release/examples/scenario --model indoor --timeline flow --end 110 --trace truth.csv -- \
  --defaults $D,$P/scenario.parm,$P/indoor_18650.parm,$P/indoor_flow.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
python3 ../../scripts/trace_summary.py truth.csv
```

The `flow` timeline takes off in ALT_HOLD to about 2 m, switches to LOITER, nudges right and forward and lets go. What we saw:

- after each nudge the vehicle brakes and holds; east stays within 3 cm, north drifts about 14 cm over 5 s (realistic for flow-only navigation);
- EKF height error stays ≤ 4 cm against the ground truth.

## Add a table

Obstacles are axis-aligned boxes, `--box n1,e1,d1,n2,e2,d2` in metres (NED, so a 0.75 m high top is `d = −0.75`):

```bash
target/release/examples/scenario --model indoor --timeline flow --box 2,4,-0.75,4,5.6,0 --trace truth.csv -- \
  --defaults $D,$P/scenario.parm,$P/indoor_18650.parm,$P/indoor_flow.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
```

When the quad crosses it, the rangefinder distance drops and ArduCopter's surface tracking climbs to keep height above the surface: from about 2.2 m to 2.7–2.9 m absolute, then back down after it. Add `--web 127.0.0.1:8080` to see the box in 3D.

## Watch out

- **Don't loiter below about 1 m.** Near the ground ArduCopter de-weights the barometer (takeoff/touchdown ground-effect handling) and EKF height drifts. That is real ArduPilot behaviour.
- The battery failsafe in the default parameters assumes 3S+; on 2S it triggers immediately unless you use `indoor_18650.parm`.

## Exercises

1. Lower the flow sensor quality (`SIM_FLOW_RND`) and watch position hold degrade.
2. Put several boxes along the path and log `RFND.Dist` against truth.
3. Change `--model indoor` mass or pack capacity in `quad.rs` and see the hover throttle ArduPilot learns (`CTUN.ThH`).

Details in [Indoor flight](../indoor-flight.md).
