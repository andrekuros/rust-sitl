# C ABI (`include/ap_embed.h`, version 2)

The interface between ArduPilot and a physics host is deliberately small: one table of three callbacks and two plain structs. The same structs are shared in-process and sent raw over serial for HITL.

## Lifecycle

```c
ap_embed_vtable_t vt = { AP_EMBED_ABI_VERSION, user_ptr, my_init, my_step, my_on_exit };
ap_embed_register(&vt);            // before ap_main()
ap_main(argc, argv);               // argv includes --model embed; runs the vehicle
```

| Callback | When | Return |
|---|---|---|
| `init(user, lat, lng, alt, yaw)` | once, before the first step, on the firmware thread | 0 = OK |
| `step(user, in, out)` | every physics frame (≈1.2 kHz by default) | 0 = OK; non-zero stops the firmware |
| `on_exit(user, code)` | shutdown (`0`) or reboot request (`-1`) | — (optional) |

`step` must not call back into the firmware. In Rust, panics are caught and turned into an error code, because unwinding into C++ is undefined behaviour.

## Structs

**`ap_servo_frame_t`** (firmware → host, 88 bytes):
- `firmware_time_us`
- `servos_pwm[32]`, where 0 means the channel isn't output
- wind: speed, direction, turbulence, vertical direction (from `SIM_WIND_*`)

**`ap_vehicle_state_t`** (host → firmware, 272 bytes):

| Field | Units / frame | Required |
|---|---|---|
| `timestamp_s` | s, strictly increasing; becomes the firmware clock | yes |
| `pos_ned_m[3]` | m, NED, relative to home | yes |
| `vel_ned_mps[3]` | m/s, NED | yes |
| `quat_wxyz[4]` | body (FRD) → NED | yes |
| `gyro_body_rps[3]` | rad/s, body | yes |
| `accel_body_mps2[3]` | **specific force**, m/s², body | yes |
| `rangefinder_m[6]` | m | `HAS_RANGEFINDER(i)` |
| `battery_voltage_v`, `battery_current_a` | V, A | `HAS_BATTERY` |
| `rpm[12]` | rpm | `HAS_RPM` |
| `airspeed_mps` | m/s EAS | `HAS_AIRSPEED` |
| `wind_ned_mps[3]` | m/s | `HAS_WIND` |
| `rc_pwm[16]` *(v2)* | µs per channel, 0 = absent | `HAS_RC` |
| `height_agl_m` *(v2)* | m above the surface below the vehicle | `HAS_HEIGHT_AGL` |

## Conventions that bite

- **Specific force:** `accel_body` is what an accelerometer reads. A vehicle sitting level reads `(0, 0, −9.80665)`, not zero.
- **Frames:** NED earth, FRD body, quaternion body→NED, SI units, radians.
- **Sensor layer:** ArduPilot's sensor layer adds noise, bias, lag and dropouts (`SIM_IMU_*`, `SIM_GPS_*`, `SIM_BARO_*`, `SIM_FLOW_*`) on top of your truth. Supply clean state.
- **RC input (v2):** what the firmware's receiver sees. This is how scripted scenarios arm and fly without a ground station.
- **Height above ground (v2):** overrides SITL's flat-earth estimate for optical flow and the downward rangefinder (`Aircraft::height_agl_override()`).
- **Floating-point traps:** SITL enables floating-point exception traps for the **whole process**. Any division by zero, invalid operation or overflow in host code aborts the firmware. `rust/ap-embed/tests/fpe_clean.rs` runs every model under the same traps.

## Versioning

The structs are append-only. `abi_version` must equal `AP_EMBED_ABI_VERSION`, otherwise `ap_embed_register` returns −1.

`tests/abi_layout.rs` compiles a C program against the header and compares every `sizeof` and `offsetof` with the Rust mirror (`src/ffi.rs`).

For HITL the structs travel raw. Both ends are little-endian with the same alignment rules (x86-64, ARMv7/ARMv8 EABI).

## Serial framing (EmbedSerial / HITL)

```
0xA5 0x5A  type:u8  seq:u8  len:u16le  payload[len]  crc16le
type 1 = ap_servo_frame_t (FC → PC)    type 2 = ap_vehicle_state_t (PC → FC)
crc = CRC-16/MCRF4XX (MAVLink "x25") over type..payload
```

Each reply carries the sequence number of the frame it answers, so stale replies are ignored.
