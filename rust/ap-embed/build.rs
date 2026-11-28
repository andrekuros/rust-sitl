// Links the ArduPilot firmware library when the `link` feature is on.
//
//   AP_EMBED_LIB=/path/to/libarducopter_embed.a cargo run --features link --example hover
//
// The archive is produced by scripts/make_embed_lib.sh from a normal
// `./waf configure --board sitl && ./waf copter` build.
use std::env;

fn main() {
    println!("cargo:rerun-if-env-changed=AP_EMBED_LIB");
    if env::var_os("CARGO_FEATURE_LINK").is_none() {
        return;
    }
    // In the browser build the firmware and this crate are linked by emcc
    // into one module (see web-wasm/), not by cargo.
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("emscripten") {
        return;
    }
    let lib = env::var("AP_EMBED_LIB").expect(
        "set AP_EMBED_LIB to the path of libarducopter_embed.a (see scripts/make_embed_lib.sh)",
    );
    println!("cargo:rerun-if-changed={lib}");

    // vehicle objects go in whole (as waf links them); the libraries archive
    // is searched normally so unused objects (e.g. luac's main) stay out.
    // the libraries archive sits next to it (see make_embed_lib.sh)
    let libs = lib.replace("_embed.a", "_embed_libs.a");
    println!("cargo:rerun-if-changed={libs}");
    println!("cargo:rustc-link-arg=-Wl,--whole-archive");
    println!("cargo:rustc-link-arg={lib}");
    println!("cargo:rustc-link-arg=-Wl,--no-whole-archive");
    println!("cargo:rustc-link-arg={libs}");
    // same link flags as ArduPilot's SITL board (build/c4che/sitl_cache.py)
    println!("cargo:rustc-link-arg=-Wl,--wrap,malloc");
    println!("cargo:rustc-link-arg=-pthread");
    println!("cargo:rustc-link-arg=-lstdc++");
    println!("cargo:rustc-link-arg=-lm");
}
