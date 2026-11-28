# 3. Add a disturbance: a wind gust

**Goal:** write your own `Physics`, push the quad with a force, and measure how well ArduCopter's LOITER rejects it. This is the pattern for any experiment that needs a custom world.

## The idea

A physics model is anything that implements two methods:

```rust,ignore
pub trait Physics {
    fn init(&mut self, home: Home) -> Result<(), String>;
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String>;
}
```

We wrap the built-in `Quad` and, before each step, set `Quad::ext_force_ned` (an external force in newtons, north–east–down) to a standard "1-cosine" gust:

```text
F(t) = F_peak/2 · (1 − cos(2π (t − t0) / T))     for t0 ≤ t ≤ t0 + T, zero otherwise
```

The force enters the equations of motion like gravity, so the accelerometers feel it and the EKF and position controller must fight it.

## The code

From `rust/ap-embed/examples/gust.rs`:

```rust,ignore
{{#include ../../rust/ap-embed/examples/gust.rs:gust}}
```

The rest of `step` records the position LOITER was holding just before the gust, then the largest displacement and the time the quad is back within 0.25 m.

## Run it

The example uses the JSON link, so it works with the stock SITL binary on every platform. Start the firmware, then the physics:

```bash
$ARDUPILOT/build/sitl/bin/arducopter --model JSON -w --defaults $D,$P/scenario.parm \
    --serial0 udpclient:127.0.0.1:14550 --speedup 20 &
cd rust/ap-embed && cargo run --release --example gust -- --peak 8 --duration 2 --dir-deg 90
```

On Windows: `start ardupilot\ArduCopter.elf.exe --model JSON -w --defaults params\copter.parm,params\scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 20`, then `bin\gust.exe --peak 8 --duration 2 --dir-deg 90` (in the Windows package).

The timeline arms at 60 s, climbs in ALT_HOLD, switches to LOITER at 67 s, and the gust hits from the east at 75 s.

## Results

Our runs, 0.6 kg quad, 2 s gust:

| Peak force | Max displacement | Back within 0.25 m after the gust ends |
|---|---|---|
| 4 N | 0.35 m | 0.2 s |
| 8 N | 0.70 m | 0.5 s |
| 16 N | 1.47 m | 0.8 s |

Displacement is almost linear in the force: the position loop behaves like a linear system at these amplitudes.

## Exercises

1. Raise `PSC_POSXY_P` or `PSC_VELXY_P` in a copy of `scenario.parm` and rerun. Which halves the displacement, and what does it cost in overshoot?
2. Make the gust vertical (`ext_force_ned[2]`) and fly in ALT_HOLD instead of LOITER.
3. Replace the gust with a Dryden turbulence model: same struct, a different `force_at`.
4. Add `--web 127.0.0.1:8080` and watch the quad get pushed in 3D.
