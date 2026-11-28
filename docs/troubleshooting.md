# Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Flies, but axes feel coupled; firmware log says `Frame: QUAD/PLUS` | `copter.parm` sets `FRAME_TYPE 0` (plus), but the models are X | load `params/quad_x.parm` (or `scenario.parm`) |
| `ERROR: Floating point exception - aborting` | SITL traps FE_DIVBYZERO / INVALID / OVERFLOW for the **whole process**, including your physics | find it with `gdb -ex "handle SIGFPE stop" -ex run -ex bt`, fix the maths, and add the model to `tests/fpe_clean.rs` |
| `Arm: Battery 1 low voltage failsafe` on the indoor quad | 4S thresholds on a 2S pack | load `params/indoor_18650.parm` |
| Arms but barely climbs and the EKF height drifts near the floor | below ~1 m ArduCopter de-weights the baro for ground effect | climb above 1 m before loitering |
| Small throttle actions have no effect in ALT_HOLD | throttle deadzone `THR_DZ` (±100 µs) | command outside the deadzone |
| Linking the embedded example: duplicate `main` / `fwver` | the library archive linked with `--whole-archive` pulls in tools like luac | use `make_embed_lib.sh`'s two archives (vehicle objects whole, libraries normal) |
| `embed-serial:5` behaves like `embed` | model names are matched by prefix in table order | (fixed in the series: `embed-serial` is listed first) |
| Firmware stuck at `bind failed on port 5762` | another SITL instance still holds the ports | stop it. A SITL blocked waiting for physics ignores SIGTERM, so use `kill -9` on that PID |
| Browser page: "needs cross-origin isolation" | no COOP/COEP headers | serve with `scripts/serve_wasm.py`, or set the headers on your host |
| Browser: firmware stops after `setsockopt failed` | serial ports default to TCP; there are no sockets in a browser | pass `--serial0 wasm: --serial1 none: --serial2 none:` (the page does) |
| Browser: no status text in the console | ArduPilot only sends it once it has heard from a GCS | send a GCS heartbeat on SERIAL0 (the page does, once a second) |
| Browser link: undefined `__cxa_*` / `ap_picolibc_*` | linked with `emcc`, or picolibc missing | use `em++` and add `modules/picolibc-sitl/libpicolibc.a` (the script does) |
| Rust wasm link: "not compiled with atomics" | std prebuilt without atomics | nightly with `-Zbuild-std` and `+atomics,+bulk-memory,+mutable-globals` |
| PX4 test script never finishes hovering | PX4 doesn't stream SYSTEM_TIME on the GCS link | use `GLOBAL_POSITION_INT.time_boot_ms` (the script does) |
| A rebuild doesn't change SITL behaviour | waf is still configured for another board (wasm or CubeOrange) | `./waf configure --board sitl` before `./waf copter` |
| Autotest with a new model: "3D Accel calibration needed" | no vehicleinfo defaults for that model name | `customise_SITL_commandline(..., defaults_filepath=self.model_defaults_filepath("quad"))` |
