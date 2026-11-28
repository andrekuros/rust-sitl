#!/usr/bin/env bash
# Link ArduCopter (ArduPilot `wasm` board build, with the SIM_Embed patch) and
# the Rust physics (rust/ap-embed-wasm) into one WebAssembly module.
#
# usage: link_wasm.sh <ardupilot-dir> <out-dir>
# prereqs: emsdk activated (source emsdk_env.sh);
#   (cd <ardupilot> && ./waf configure --board wasm && ./waf copter)
#   (cd rust/ap-embed-wasm && RUSTFLAGS="-C target-feature=+atomics,+bulk-memory,+mutable-globals" \
#      cargo +nightly build -Zbuild-std=std,panic_abort --target wasm32-unknown-emscripten --release)
set -euo pipefail
AP=${1:?ardupilot dir}; OUT=${2:?out dir}
HERE=$(cd "$(dirname "$0")/.." && pwd)
B="$AP/build/wasm"
RUSTLIB="$HERE/rust/ap-embed-wasm/target/wasm32-unknown-emscripten/release/libap_embed_wasm.a"
[ -f "$RUSTLIB" ] || { echo "build the Rust wasm lib first (see header)"; exit 1; }
mapfile -t OBJS < <(find "$B/ArduCopter" -name '*.o' | sort)
mkdir -p "$OUT"
em++ "${OBJS[@]}" "$B/lib/libArduCopter_libs.a" "$B/modules/picolibc-sitl/libpicolibc.a" "$RUSTLIB" \
  -fno-exceptions -Wl,--gc-sections -pthread -sPROXY_TO_PTHREAD=1 -sPTHREAD_POOL_SIZE=4 \
  -sEXPORT_ES6=1 \
  '-sINCOMING_MODULE_JS_API=["arguments","locateFile","mainScriptUrlOrBlob","preRun","print","printErr","wasmBinary","wasmMemory"]' \
  '-sEXPORTED_RUNTIME_METHODS=["cwrap","HEAPU8","FS"]' \
  '-sEXPORTED_FUNCTIONS=["_main","_ap_embed_wasm_register","_ap_embed_set_rc","_ap_embed_get_state","_ardupilot_serial_read","_ardupilot_serial_write","_ardupilot_serial_read_available","_ardupilot_malloc","_ardupilot_free"]' \
  -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=134217728 -fno-builtin \
  -Wl,--wrap,malloc -Wl,--wrap=atof -Wl,--wrap=strtod -Wl,--wrap=strtof -lm -O2 \
  -o "$OUT/arducopter.js"
cp "$HERE/rust/ap-embed/src/web/three.module.min.js" "$OUT/"
cp "$AP/Tools/autotest/default_params/copter.parm" "$OUT/copter.parm"
cp "$HERE/params/scenario.parm" "$HERE/params/indoor_18650.parm" "$OUT/"
cp "$HERE/web-wasm/index.html" "$OUT/index.html"
ls -la "$OUT"
