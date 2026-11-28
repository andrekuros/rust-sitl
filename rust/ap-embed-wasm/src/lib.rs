//! Browser glue: the Rust quad physics, registered with ArduPilot's
//! `SIM_Embed` backend inside the same WebAssembly module, plus three
//! functions for JavaScript:
//!
//! * `ap_embed_wasm_register(model)` — call from Emscripten `preRun`
//!   (before `main`); model 0 = SITL-default quad, 1 = indoor 18650 quad;
//! * `ap_embed_set_rc(ch, pwm)` — on-screen sticks/switches, 1-based channel;
//! * `ap_embed_get_state(out, n)` — latest state for the 3D view.
//!
//! The firmware runs on an Emscripten pthread; JS reads/writes these
//! atomics from the main thread (shared memory), so nothing blocks the UI.
use ap_embed::{ffi, quad::Quad, register_physics, Home, Physics, ServoFrame, VehicleState};
use std::sync::atomic::{AtomicU16, AtomicU64, Ordering::Relaxed};

const NSTATE: usize = 26;
static STATE: [AtomicU64; NSTATE] = [const { AtomicU64::new(0) }; NSTATE];
static RC: [AtomicU16; 16] = [const { AtomicU16::new(0) }; 16];

struct BrowserPhysics {
    quad: Quad,
}

impl Physics for BrowserPhysics {
    fn init(&mut self, home: Home) -> Result<(), String> {
        self.quad.init(home)
    }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let mut s = self.quad.step(input)?;
        for (i, r) in RC.iter().enumerate() {
            s.rc_pwm[i] = r.load(Relaxed);
        }
        s.valid_mask |= ffi::HAS_RC;
        let (_, _, soc) = self.quad.battery_state();
        let vals: [f64; NSTATE] = [
            s.timestamp_s,
            s.pos_ned_m[0],
            s.pos_ned_m[1],
            s.pos_ned_m[2],
            s.vel_ned_mps[0],
            s.vel_ned_mps[1],
            s.vel_ned_mps[2],
            s.quat_wxyz[0],
            s.quat_wxyz[1],
            s.quat_wxyz[2],
            s.quat_wxyz[3],
            s.gyro_body_rps[0],
            s.gyro_body_rps[1],
            s.gyro_body_rps[2],
            s.battery_voltage_v as f64,
            s.battery_current_a as f64,
            soc,
            s.height_agl_m as f64,
            input.servos_pwm[0] as f64,
            input.servos_pwm[1] as f64,
            input.servos_pwm[2] as f64,
            input.servos_pwm[3] as f64,
            s.rc_pwm[2] as f64,
            s.rc_pwm[4] as f64,
            s.rc_pwm[6] as f64,
            1.0, // "has stepped" flag
        ];
        for (a, v) in STATE.iter().zip(vals) {
            a.store(v.to_bits(), Relaxed);
        }
        Ok(s)
    }
}

#[no_mangle]
pub extern "C" fn ap_embed_wasm_register(model: u32) -> i32 {
    let mut rc = [1500u16; 16];
    rc[2] = 1000; // throttle low
    rc[4] = 1000; // mode slot 1 (ALT_HOLD with params/scenario.parm)
    rc[6] = 1000; // arm switch off
    for (a, v) in RC.iter().zip(rc) {
        a.store(v, Relaxed);
    }
    let quad = if model == 1 {
        Quad::indoor_18650()
    } else {
        Quad::sitl_default()
    };
    match register_physics(Box::new(BrowserPhysics { quad })) {
        Ok(()) => 0,
        Err(_) => -1,
    }
}

#[no_mangle]
pub extern "C" fn ap_embed_set_rc(ch: u32, pwm: u32) {
    if (1..=16).contains(&ch) {
        RC[(ch - 1) as usize].store(pwm.clamp(800, 2200) as u16, Relaxed);
    }
}

/// Copies up to `n` doubles of the latest state into `out`; returns count.
/// Layout: t, pos[3], vel[3], q[4], gyro[3], volt, amp, soc, hagl,
/// motor pwm[4], rc throttle, rc mode, rc arm, stepped.
///
/// # Safety
/// `out` must point to `n` writable doubles.
#[no_mangle]
pub unsafe extern "C" fn ap_embed_get_state(out: *mut f64, n: u32) -> u32 {
    let n = (n as usize).min(NSTATE);
    for (i, a) in STATE.iter().take(n).enumerate() {
        *out.add(i) = f64::from_bits(a.load(Relaxed));
    }
    n as u32
}
