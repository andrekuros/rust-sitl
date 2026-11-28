//! The C ABI structs are shared byte-for-byte with C++ (in-process) and sent
//! raw over serial (HITL). Compile a tiny C program against include/ap_embed.h
//! and compare sizeof/offsetof with the Rust mirror.
use ap_embed::ffi::{ApServoFrame, ApVehicleState};
use std::mem::{offset_of, size_of};
use std::process::Command;

#[test]
fn rust_mirror_matches_c_header() {
    let hdr = concat!(env!("CARGO_MANIFEST_DIR"), "/../../include");
    let dir = std::env::temp_dir().join(format!("abi_layout_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let src = dir.join("l.c");
    std::fs::write(
        &src,
        r#"#include <stdio.h>
#include <stddef.h>
#include "ap_embed.h"
int main(void) {
  printf("%zu %zu %zu %zu %zu %zu %zu %zu\n", sizeof(ap_servo_frame_t), sizeof(ap_vehicle_state_t),
    offsetof(ap_vehicle_state_t, valid_mask), offsetof(ap_vehicle_state_t, rangefinder_m),
    offsetof(ap_vehicle_state_t, rpm), offsetof(ap_vehicle_state_t, wind_ned_mps),
    offsetof(ap_vehicle_state_t, rc_pwm), offsetof(ap_vehicle_state_t, height_agl_m));
  return 0;
}"#,
    )
    .unwrap();
    let exe = dir.join("l");
    let Ok(st) = Command::new("cc")
        .args(["-I", hdr])
        .arg(&src)
        .arg("-o")
        .arg(&exe)
        .status()
    else {
        eprintln!("no C compiler; skipping");
        return;
    };
    assert!(st.success());
    let out = String::from_utf8(Command::new(&exe).output().unwrap().stdout).unwrap();
    let c: Vec<usize> = out.split_whitespace().map(|x| x.parse().unwrap()).collect();
    let rust = vec![
        size_of::<ApServoFrame>(),
        size_of::<ApVehicleState>(),
        offset_of!(ApVehicleState, valid_mask),
        offset_of!(ApVehicleState, rangefinder_m),
        offset_of!(ApVehicleState, rpm),
        offset_of!(ApVehicleState, wind_ned_mps),
        offset_of!(ApVehicleState, rc_pwm),
        offset_of!(ApVehicleState, height_agl_m),
    ];
    assert_eq!(c, rust, "C vs Rust layout");
}
