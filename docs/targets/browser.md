# Target: Browser (WebAssembly)

ArduCopter and the Rust physics compile into **one WebAssembly module** and run in a browser tab at 1× real time. There's no server-side simulation; the page only needs a static host.

![browser build](../images/browser-wasm.png)

## Build

```bash
# 1. ArduPilot's upstream wasm board (Emscripten), with the patch series applied
source emsdk/emsdk_env.sh
cd $ARDUPILOT && ./waf configure --board wasm && ./waf copter

# 2. Rust physics for Emscripten. The module uses threads (shared memory), so
#    std must be rebuilt with atomics: nightly + rust-src
cd rust/ap-embed-wasm
RUSTFLAGS="-C target-feature=+atomics,+bulk-memory,+mutable-globals" \
  cargo +nightly build -Zbuild-std=std,panic_abort --target wasm32-unknown-emscripten --release

# 3. link both into one module, and serve
scripts/link_wasm.sh $ARDUPILOT out/
python3 scripts/serve_wasm.py out/            # http://127.0.0.1:8000/
```

`link_wasm.sh` links:
- ArduPilot's wasm objects, the library archive and picolibc;
- the Rust static library;
- the exported functions (`_ap_embed_wasm_register`, `_ap_embed_set_rc`, `_ap_embed_get_state`, and upstream's `_ardupilot_serial_*`).

It must use `em++`, not `emcc`.

## Hosting

WebAssembly threads need `SharedArrayBuffer`, which needs **cross-origin isolation**: the headers `Cross-Origin-Opener-Policy: same-origin` and `Cross-Origin-Embedder-Policy: require-corp`.

`serve_wasm.py` sets them. On other hosts (GitHub Pages, a university web server), configure those headers or use a COOP/COEP service-worker shim. The page tells you when it isn't isolated.

## How the page works

- **Parameters:** `copter.parm`, `scenario.parm` (and `indoor_18650.parm` with `?model=1`) are written into Emscripten's in-memory filesystem in `preRun`. The Rust physics is registered there too, before `main`.
- **Serial ports:** `--serial0 wasm:` makes SERIAL0 an in-memory port. The page reads MAVLink from it and sends a GCS heartbeat once a second. ArduPilot only sends status text to a port once it has heard from a GCS. The other ports are set to `none:`, since browsers have no sockets.
- **Controls:** the arm switch, ALT_HOLD/LOITER/LAND and the stick sliders reach the firmware as RC input through the physics (ABI v2). Keys: W/S throttle, A/D yaw, arrows for pitch and roll.
- **3D view:** reads the latest state from the physics thread's shared memory every animation frame.

URL options:
- `?model=1`: the indoor 18650 quad.
- `?speed=N`: N× real time.
