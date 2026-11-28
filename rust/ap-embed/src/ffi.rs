//! `#[repr(C)]` mirrors of `include/ap_embed.h`. Keep in sync with the header
//! (a later step would generate this with bindgen).

use std::os::raw::{c_char, c_int, c_void};

pub const AP_EMBED_ABI_VERSION: u32 = 2;
pub const MAX_SERVOS: usize = 32;
pub const MAX_RANGEFINDERS: usize = 6;
pub const MAX_RPM: usize = 12;
pub const MAX_RC: usize = 16;

pub const HAS_BATTERY: u32 = 1 << 8;
pub const HAS_RPM: u32 = 1 << 9;
pub const HAS_AIRSPEED: u32 = 1 << 10;
pub const HAS_WIND: u32 = 1 << 11;
pub const HAS_RC: u32 = 1 << 12;
pub const HAS_HEIGHT_AGL: u32 = 1 << 13;
pub const fn has_rangefinder(i: u32) -> u32 {
    1 << i
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApServoFrame {
    pub firmware_time_us: u64,
    pub servos_pwm: [u16; MAX_SERVOS],
    pub wind_speed_mps: f32,
    pub wind_dir_deg: f32,
    pub wind_turbulence: f32,
    pub wind_dir_z_deg: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApVehicleState {
    pub timestamp_s: f64,
    pub pos_ned_m: [f64; 3],
    pub vel_ned_mps: [f64; 3],
    pub quat_wxyz: [f64; 4],
    pub gyro_body_rps: [f64; 3],
    pub accel_body_mps2: [f64; 3],

    pub valid_mask: u32,
    pub rangefinder_m: [f32; MAX_RANGEFINDERS],
    pub battery_voltage_v: f32,
    pub battery_current_a: f32,
    pub rpm: [f32; MAX_RPM],
    pub airspeed_mps: f32,
    pub wind_ned_mps: [f32; 3],

    /// v2: RC receiver PWM per channel (0 = absent); needs HAS_RC
    pub rc_pwm: [u16; MAX_RC],
    /// v2: true height above the surface below; needs HAS_HEIGHT_AGL
    pub height_agl_m: f32,
}

pub type InitFn = unsafe extern "C" fn(*mut c_void, f64, f64, f32, f32) -> c_int;
pub type StepFn =
    unsafe extern "C" fn(*mut c_void, *const ApServoFrame, *mut ApVehicleState) -> c_int;
pub type ExitFn = unsafe extern "C" fn(*mut c_void, c_int);

#[repr(C)]
pub struct ApEmbedVtable {
    pub abi_version: u32,
    pub user: *mut c_void,
    pub init: Option<InitFn>,
    pub step: Option<StepFn>,
    pub on_exit: Option<ExitFn>,
}

#[cfg(feature = "link")]
extern "C" {
    pub fn ap_embed_register(vtable: *const ApEmbedVtable) -> c_int;
    pub fn ap_main(argc: c_int, argv: *const *const c_char) -> c_int;
}

// Silence the unused import when the firmware is not linked.
#[allow(dead_code)]
type _CChar = c_char;
