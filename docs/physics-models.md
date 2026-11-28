# Physics models

Every model implements one trait:

```rust
pub trait Physics: Send {
    fn init(&mut self, home: Home) -> Result<(), String> { Ok(()) }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String>;
    fn on_exit(&mut self, code: i32) {}
}
```

Wrappers compose: `Scenario<WebTap<Quad>>` adds scripted RC and the web UI to a quad.

## `Quad` (`src/quad.rs`): the research model

| Effect | Model |
|---|---|
| Battery | series × parallel Li-ion cells. Open-circuit voltage vs state of charge (18650 curve, 3.0–4.2 V/cell), internal resistance, capacity. Terminal voltage solves `V = OCV − I·R` with `I = P/V`. |
| Thrust vs voltage | rotor speed ∝ pack voltage, so thrust ∝ V². This is the dominant 18650 effect: a sagging pack loses thrust. |
| ESC / motor | first-order rotor-speed lag. The command map follows ArduPilot's `MOT_SPIN_MIN/MAX` and thrust ∝ `(1−e)c + e·c²` (`MOT_THST_EXPO`). |
| Power → current | momentum theory, `T^1.5 / √(2ρA)`, divided by an efficiency, plus avionics load |
| Ground effect | Cheeseman–Bennett `T / (1 − (R/4z)²)`, with z at the rotor plane, clamped at z = R/2 (factor 4/3) |
| Drag | linear plus quadratic, per body axis |
| Indoor world | floor plus axis-aligned boxes (tables, crates). Contact with box tops; reports true height above ground (ABI `HAS_HEIGHT_AGL`). |
| Downward rangefinder | slant range along body z |

### Presets

| Preset | Vehicle | Pack | Use |
|---|---|---|---|
| `Quad::sitl_default()` | 3 kg, 0.35 m diagonal, hover at 39% | 4S4P 18650 | matches ArduPilot's default SITL quad, so stock parameters fly it |
| `Quad::indoor_18650()` | 0.6 kg, 0.16 m, 3" props | 2S1P 18650 | the indoor research drone; load `params/indoor_18650.parm` |

The indoor preset's parameters are **estimates** until fitted from real flights ([System identification](system-identification.md)). With them, a 2S1P pack sags to about 7.5 V at the ~20 A needed to hover; 2S2P halves the sag.

### Parameter files

`Quad::apply_params` reads `key = value` lines, which is what `scripts/sysid.py --out` writes:

```
pack_resistance_ohm = 0.019994
thrust_expo         = 0.6350
k_thrust            = 0.105009      # = 4 Tmax / (m Vref^2)
drag_lin_z_per_kg   = 0.111620
drag_quad_z_per_kg  = 0.024156
mass_kg / motor_tau_s / prop_radius_m   (optional)
```

Unknown keys are an error, so typos don't pass silently. Use them with `examples/scenario --params fitted.params`.

### Obstacles

```bash
scenario --box n0,e0,d0,n1,e1,d1 ...      # NED metres from home; repeatable
# a 0.75 m table 2-4 m north:  --box 2,4,-0.75,4,5.6,0
```

### External forces

`Quad::ext_force_ned` is a force in newtons (north, east, down) added to the equations of motion at every step, so the accelerometers feel it and the EKF and controllers must reject it. Set it from a wrapper `Physics` before calling `Quad::step`. `Quad::time()` gives the simulated time. `examples/gust.rs` uses this for a 1-cosine wind gust ([Tutorial 3](tutorials/03-wind-gust.md)).

## `SimpleQuad` (`src/models.rs`)

A minimal rigid body with motor lag and constant battery voltage. It exists to pin down frames, units and the specific-force convention, and it's the model used by the quickstart `hover` example.

## Writing your own

1. Integrate your dynamics at a fixed `dt` and return truth in the [C ABI conventions](c-abi.md). Specific force, not acceleration.
2. Make `timestamp_s` strictly increase.
3. Keep the code free of floating-point exceptions: add your model to `tests/fpe_clean.rs`.
4. Check the motor order and spin directions against ArduCopter's quad-X: motor 1 front-right (CCW), 2 back-left (CCW), 3 front-left (CW), 4 back-right (CW). The unit tests in `quad.rs` check roll and yaw signs.
