//! In-process ArduPilot SITL with Rust physics.
//!
//! Two ways to drive it:
//!
//! * [`run_firmware`] — *callback mode*. The firmware runs on the calling
//!   thread and calls your [`Physics::step`] synchronously each frame. Fastest
//!   path: no threads, no copies beyond the two structs.
//! * [`Stepper`] — *host-driven mode*. The firmware runs on its own thread
//!   and blocks at every frame until the host hands back a state. This gives a
//!   gym-style `servos = recv(); send(state)` loop for RL, Monte Carlo and
//!   co-simulation, at the cost of one thread hand-off per frame.
//!
//! Either way the run is lockstep: the firmware clock is the physics
//! timestamp, so identical inputs give identical flights.

pub mod ffi;
pub mod hitl_link;
pub mod json_link;
pub mod mavlink_min;
pub mod models;
pub mod px4_link;
pub mod quad;
pub mod scenario;
pub mod serial;
pub mod web;

use ffi::{ApEmbedVtable, ApServoFrame, ApVehicleState, AP_EMBED_ABI_VERSION};
use std::os::raw::{c_int, c_void};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};

pub use ffi::{ApServoFrame as ServoFrame, ApVehicleState as VehicleState};

/// Home location the firmware starts from (from `--home` / defaults).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Home {
    pub lat_deg: f64,
    pub lng_deg: f64,
    pub alt_m: f32,
    pub yaw_deg: f32,
}

/// A vehicle physics model. Called on the firmware's main thread.
pub trait Physics: Send {
    fn init(&mut self, _home: Home) -> Result<(), String> {
        Ok(())
    }
    /// Advance one frame given the firmware's actuator outputs.
    /// `timestamp_s` in the result must strictly increase.
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String>;
    fn on_exit(&mut self, _code: i32) {}
}

// ---------------------------------------------------------------- vtable glue
// (only reachable with the `link` feature, plus tests)

#[cfg_attr(not(feature = "link"), allow(dead_code))]
struct Host {
    physics: Box<dyn Physics>,
}

#[cfg_attr(not(feature = "link"), allow(dead_code))]
unsafe extern "C" fn tramp_init(
    user: *mut c_void,
    lat: f64,
    lng: f64,
    alt: f32,
    yaw: f32,
) -> c_int {
    let host = &mut *(user as *mut Host);
    let home = Home {
        lat_deg: lat,
        lng_deg: lng,
        alt_m: alt,
        yaw_deg: yaw,
    };
    match catch_unwind(AssertUnwindSafe(|| host.physics.init(home))) {
        Ok(Ok(())) => 0,
        Ok(Err(e)) => {
            eprintln!("ap-embed: init failed: {e}");
            -1
        }
        Err(_) => -1, // never unwind across the C++ boundary
    }
}

#[cfg_attr(not(feature = "link"), allow(dead_code))]
unsafe extern "C" fn tramp_step(
    user: *mut c_void,
    input: *const ApServoFrame,
    out: *mut ApVehicleState,
) -> c_int {
    let host = &mut *(user as *mut Host);
    match catch_unwind(AssertUnwindSafe(|| host.physics.step(&*input))) {
        Ok(Ok(state)) => {
            *out = state;
            0
        }
        Ok(Err(e)) => {
            eprintln!("ap-embed: step failed: {e}");
            -1
        }
        Err(_) => -1,
    }
}

#[cfg_attr(not(feature = "link"), allow(dead_code))]
unsafe extern "C" fn tramp_exit(user: *mut c_void, code: c_int) {
    let host = &mut *(user as *mut Host);
    let _ = catch_unwind(AssertUnwindSafe(|| host.physics.on_exit(code)));
}

/// Build the vtable. Leaked on purpose: the firmware may call it until the
/// process exits, and only one firmware instance can exist per process.
#[cfg_attr(not(feature = "link"), allow(dead_code))]
fn make_vtable(physics: Box<dyn Physics>) -> &'static ApEmbedVtable {
    let host = Box::into_raw(Box::new(Host { physics }));
    Box::leak(Box::new(ApEmbedVtable {
        abi_version: AP_EMBED_ABI_VERSION,
        user: host as *mut c_void,
        init: Some(tramp_init),
        step: Some(tramp_step),
        on_exit: Some(tramp_exit),
    }))
}

/// Register `physics` as the firmware's vehicle model without starting the
/// firmware (for hosts that start it themselves, e.g. the browser build,
/// where Emscripten calls `main`).
#[cfg(feature = "link")]
pub fn register_physics(physics: Box<dyn Physics>) -> Result<(), String> {
    let vt = make_vtable(physics);
    match unsafe { ffi::ap_embed_register(vt) } {
        0 => Ok(()),
        _ => Err("ap_embed ABI mismatch".into()),
    }
}

/// Callback mode: register `physics` and run the firmware on this thread.
/// `args` are SITL command-line options; `--model embed` is added for you.
/// Does not return while the vehicle runs.
#[cfg(feature = "link")]
pub fn run_firmware(physics: impl Physics + 'static, args: &[&str]) -> i32 {
    use std::ffi::CString;
    register_physics(Box::new(physics)).expect("register physics");

    let mut argv_s: Vec<CString> = vec![CString::new("ap-embed").unwrap()];
    argv_s.extend(
        ["--model", "embed"]
            .iter()
            .map(|s| CString::new(*s).unwrap()),
    );
    argv_s.extend(args.iter().map(|s| CString::new(*s).unwrap()));
    let mut argv: Vec<*const std::os::raw::c_char> = argv_s.iter().map(|s| s.as_ptr()).collect();
    argv.push(std::ptr::null());
    // argv_s must outlive ap_main; leak it, as the firmware may keep pointers.
    std::mem::forget(argv_s);
    unsafe { ffi::ap_main((argv.len() - 1) as c_int, argv.as_ptr()) }
}

// ------------------------------------------------------- host-driven stepping

/// What the firmware thread tells the host.
#[derive(Debug)]
pub enum FirmwareEvent {
    Init(Home),
    Servos(ServoFrame),
    Exit(i32),
}

/// [`Physics`] implementation that forwards every frame to a [`Stepper`].
pub struct ChannelPhysics {
    to_host: SyncSender<FirmwareEvent>,
    from_host: Receiver<VehicleState>,
}

impl Physics for ChannelPhysics {
    fn init(&mut self, home: Home) -> Result<(), String> {
        self.to_host
            .send(FirmwareEvent::Init(home))
            .map_err(|e| e.to_string())
    }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        self.to_host
            .send(FirmwareEvent::Servos(*input))
            .map_err(|_| "host gone".to_string())?;
        self.from_host.recv().map_err(|_| "host gone".to_string())
    }
    fn on_exit(&mut self, code: i32) {
        let _ = self.to_host.send(FirmwareEvent::Exit(code));
    }
}

/// Host side of host-driven mode.
pub struct Stepper {
    from_fw: Receiver<FirmwareEvent>,
    to_fw: SyncSender<VehicleState>,
    _thread: std::thread::JoinHandle<()>,
}

impl Stepper {
    /// Start a "firmware" on its own thread. `firmware` receives the
    /// [`ChannelPhysics`] it must call; in production that is
    /// `|p| { run_firmware(p, args); }`, in tests a fake loop.
    pub fn with_firmware<F>(firmware: F) -> Self
    where
        F: FnOnce(ChannelPhysics) + Send + 'static,
    {
        // capacity 0 = rendezvous: the firmware is blocked whenever the host
        // is computing, so the two never run ahead of each other.
        let (to_host, from_fw) = sync_channel(0);
        let (to_fw, from_host) = sync_channel(0);
        let physics = ChannelPhysics { to_host, from_host };
        let thread = std::thread::Builder::new()
            .name("ardupilot".into())
            .stack_size(64 << 20) // SITL fills large stacks; be generous
            .spawn(move || firmware(physics))
            .expect("spawn firmware thread");
        Stepper {
            from_fw,
            to_fw,
            _thread: thread,
        }
    }

    /// Start the real firmware (only one per process).
    #[cfg(feature = "link")]
    pub fn spawn(args: Vec<String>) -> Self {
        Self::with_firmware(move |p| {
            let a: Vec<&str> = args.iter().map(String::as_str).collect();
            run_firmware(p, &a);
        })
    }

    /// Block until the firmware needs the next physics frame.
    /// Returns `None` once the firmware thread has gone away.
    pub fn next_event(&self) -> Option<FirmwareEvent> {
        self.from_fw.recv().ok()
    }

    /// Answer the pending `Servos` event.
    pub fn submit(&self, state: VehicleState) -> Result<(), String> {
        self.to_fw
            .send(state)
            .map_err(|_| "firmware gone".to_string())
    }
}

// ----------------------------------------------------------------------- tests

#[cfg(test)]
mod tests {
    use super::*;
    use models::SimpleQuad;

    /// A stand-in for ArduPilot: init, then N frames at fixed hover PWM.
    fn fake_firmware(mut p: ChannelPhysics, frames: usize, pwm: u16) {
        p.init(Home {
            lat_deg: -23.2,
            lng_deg: -45.86,
            alt_m: 600.0,
            yaw_deg: 0.0,
        })
        .unwrap();
        let mut f = ServoFrame::default();
        for i in 0..frames {
            f.firmware_time_us = i as u64 * 2500;
            f.servos_pwm[..4].fill(pwm);
            if p.step(&f).is_err() {
                return;
            }
        }
        p.on_exit(0);
    }

    #[test]
    fn host_driven_lockstep_round_trip() {
        let stepper = Stepper::with_firmware(|p| fake_firmware(p, 400, 1500));
        let mut quad = SimpleQuad::default();
        let mut frames = 0;
        let mut last_t = -1.0;
        while let Some(ev) = stepper.next_event() {
            match ev {
                FirmwareEvent::Init(h) => quad.init(h).unwrap(),
                FirmwareEvent::Servos(f) => {
                    let s = quad.step(&f).unwrap();
                    assert!(s.timestamp_s > last_t, "time must increase");
                    last_t = s.timestamp_s;
                    stepper.submit(s).unwrap();
                    frames += 1;
                }
                FirmwareEvent::Exit(code) => {
                    assert_eq!(code, 0);
                    break;
                }
            }
        }
        assert_eq!(frames, 400);
    }

    #[test]
    fn deterministic() {
        let run = || {
            let stepper = Stepper::with_firmware(|p| fake_firmware(p, 2000, 1750));
            let mut quad = SimpleQuad::default();
            let mut last = VehicleState::default();
            while let Some(ev) = stepper.next_event() {
                match ev {
                    FirmwareEvent::Init(h) => quad.init(h).unwrap(),
                    FirmwareEvent::Servos(f) => {
                        last = quad.step(&f).unwrap();
                        stepper.submit(last).unwrap();
                    }
                    FirmwareEvent::Exit(_) => break,
                }
            }
            last
        };
        let (a, b) = (run(), run());
        assert_eq!(a.pos_ned_m, b.pos_ned_m, "bit-for-bit identical");
        assert!(
            a.pos_ned_m[2] < -1.0,
            "1750 PWM should climb: {:?}",
            a.pos_ned_m
        );
    }

    #[test]
    fn vtable_trampoline_catches_panics() {
        struct Boom;
        impl Physics for Boom {
            fn step(&mut self, _: &ServoFrame) -> Result<VehicleState, String> {
                panic!("model bug")
            }
        }
        let vt = make_vtable(Box::new(Boom));
        let mut out = VehicleState::default();
        let rc = unsafe { (vt.step.unwrap())(vt.user, &ServoFrame::default(), &mut out) };
        assert_eq!(
            rc, -1,
            "panic must become an error code, not unwind into C++"
        );
    }
}
