//! Run ArduCopter in-process with the Rust `SimpleQuad` physics.
//!
//!   AP_EMBED_LIB=.../libarducopter_embed.a \
//!   cargo run --release --features link --example hover -- \
//!       --defaults $ARDUPILOT/Tools/autotest/default_params/copter.parm \
//!       --serial0 udpclient:127.0.0.1:14550 --speedup 10
//!
//! Any arguments are passed to SITL (`--model embed` is added for you).
//! Then fly it with QGroundControl / MAVProxy / pymavlink on UDP 14550.

use ap_embed::{models::SimpleQuad, run_firmware, web, Home, Physics, ServoFrame, VehicleState};
use std::time::Instant;

/// Wraps a model and prints a status line once per simulated second.
struct Logged<P> {
    inner: P,
    frames: u64,
    started: Instant,
}

impl<P: Physics> Physics for Logged<P> {
    fn init(&mut self, home: Home) -> Result<(), String> {
        eprintln!(
            "[ap-embed] init home {:.6},{:.6} alt {:.1}",
            home.lat_deg, home.lng_deg, home.alt_m
        );
        self.started = Instant::now();
        self.inner.init(home)
    }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let s = self.inner.step(input)?;
        self.frames += 1;
        if self.frames % 1200 == 0 {
            let wall = self.started.elapsed().as_secs_f64();
            eprintln!(
                "[ap-embed] t={:7.1}s alt={:6.2}m pwm={:?} rtf={:5.1}x",
                s.timestamp_s,
                -s.pos_ned_m[2],
                &input.servos_pwm[..4],
                s.timestamp_s / wall.max(1e-9)
            );
        }
        Ok(s)
    }
    fn on_exit(&mut self, code: i32) {
        eprintln!(
            "[ap-embed] firmware exit code {code} after {} frames",
            self.frames
        );
    }
}

fn main() {
    // --web <addr> starts the browser UI (default 127.0.0.1:8080, "off" to disable)
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut ui = "127.0.0.1:8080".to_string();
    if let Some(i) = args.iter().position(|a| a == "--web") {
        ui = args.get(i + 1).cloned().unwrap_or_default();
        args.drain(i..(i + 2).min(args.len()));
    }
    let mut sitl_args: Vec<&str> = vec!["--home", "-23.2096,-45.8758,600,0", "-w"];
    sitl_args.extend(args.iter().map(String::as_str));
    let shared = web::Shared::default();
    if ui != "off" {
        web::serve(&ui, shared.clone()).expect("start web UI");
    }
    let model = web::WebTap::new(SimpleQuad::default(), shared);
    let physics = Logged {
        inner: model,
        frames: 0,
        started: Instant::now(),
    };
    let rc = run_firmware(physics, &sitl_args);
    std::process::exit(rc);
}
