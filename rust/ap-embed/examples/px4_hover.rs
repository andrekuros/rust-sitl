//! Serve the Rust quad physics to PX4 SITL (lockstep, TCP 4560), with the
//! browser UI.
//!
//!   px4_hover [--web 127.0.0.1:8080|off] [--seed 1] [--until 300]
//!   # then, in PX4-Autopilot:
//!   PX4_SIM_MODEL=gazebo-classic_iris ./build/px4_sitl_default/bin/px4
use ap_embed::{px4_link::Px4Link, quad::Quad, web, Physics};

fn main() -> std::io::Result<()> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut take = |flag: &str| -> Option<String> {
        let i = args.iter().position(|a| a == flag)?;
        let v = args.get(i + 1).cloned();
        args.drain(i..(i + 2).min(args.len()));
        v
    };
    let ui = take("--web").unwrap_or_else(|| "127.0.0.1:8080".into());
    let seed: u64 = take("--seed").map(|s| s.parse().unwrap()).unwrap_or(1);
    let until: Option<f64> = take("--until").map(|s| s.parse().unwrap());
    let addr = take("--listen").unwrap_or_else(|| "127.0.0.1:4560".into());

    // PX4's outputs are thrust commands 0..1 that already include idle, and
    // its default rotor model (THR_MDL_FAC = 0) assumes thrust is linear in
    // the command: configure the motor model to match.
    let mut quad = Quad::sitl_default();
    quad.p.spin_min = 0.0;
    quad.p.spin_max = 1.0;
    quad.p.thrust_expo = 0.0;
    quad.p.dt_s = 0.004; // 250 Hz, the rate PX4's Gazebo models run at
    let dt = quad.p.dt_s;

    let shared = web::Shared::default();
    if ui != "off" {
        web::serve(&ui, shared.clone())?;
    }
    let mut physics = web::WebTap::new(quad, shared);
    let mut link = Px4Link::accept(&addr, seed)?;
    let mut next_log = 0.0;
    let r = link.run(&mut physics as &mut dyn Physics, dt, until, |s, f| {
        if s.timestamp_s >= next_log {
            next_log += 5.0;
            eprintln!(
                "[px4_hover] t={:6.1}s alt={:6.2} m  motors={:?}",
                s.timestamp_s,
                -s.pos_ned_m[2],
                &f.servos_pwm[..4]
            );
        }
    });
    eprintln!(
        "[px4_hover] {} frames, {} actuator messages: {:?}",
        link.frames, link.actuator_msgs, r
    );
    r
}
