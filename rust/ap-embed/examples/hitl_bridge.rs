//! Hardware-in-the-loop bridge: Rust physics for a flight controller running
//! ArduPilot's `EmbedSerial` backend (Simulation-on-Hardware).
//!
//!   hitl_bridge --serial /dev/ttyACM1 [--baud 2000000]     # real board
//!   hitl_bridge --tcp 127.0.0.1:5765                        # SITL stand-in
//!   options: [--model sitl|indoor] [--timeline hop|sysid|flow|file]
//!            [--web addr|off] [--trace truth.csv]
//!
//! With --timeline, RC comes from the scripted scenario (for unattended
//! tests); on a real bench you'd normally fly with the board's own receiver.
use ap_embed::{
    hitl_link::HitlLink,
    quad::Quad,
    scenario::{parse_timeline, Scenario, FLOW_LOITER_TIMELINE, HOP_TIMELINE, SYSID_TIMELINE},
    web, Physics, ServoFrame, VehicleState,
};
use std::io::Write;

struct NoRc<P>(P);
impl<P: Physics> Physics for NoRc<P> {
    fn init(&mut self, h: ap_embed::Home) -> Result<(), String> {
        self.0.init(h)
    }
    fn step(&mut self, f: &ServoFrame) -> Result<VehicleState, String> {
        self.0.step(f)
    }
}

fn main() -> std::io::Result<()> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut take = |flag: &str| -> Option<String> {
        let i = args.iter().position(|a| a == flag)?;
        let v = args.get(i + 1).cloned();
        args.drain(i..(i + 2).min(args.len()));
        v
    };
    let tcp = take("--tcp");
    let serial = take("--serial");
    let baud = take("--baud").unwrap_or_else(|| "2000000".into());
    let model = take("--model").unwrap_or_else(|| "sitl".into());
    let timeline = take("--timeline");
    let ui = take("--web").unwrap_or_else(|| "127.0.0.1:8080".into());
    let trace = take("--trace");

    let quad = if model == "indoor" {
        Quad::indoor_18650()
    } else {
        Quad::sitl_default()
    };
    let dt = quad.p.dt_s;
    let shared = web::Shared::default();
    if ui != "off" {
        web::serve(&ui, shared.clone())?;
    }
    let tapped = web::WebTap::new(quad, shared);
    let mut physics: Box<dyn Physics> = match timeline.as_deref() {
        None => Box::new(NoRc(tapped)),
        Some(t) => {
            let text = match t {
                "hop" => HOP_TIMELINE.to_string(),
                "sysid" => SYSID_TIMELINE.to_string(),
                "flow" => FLOW_LOITER_TIMELINE.to_string(),
                f => std::fs::read_to_string(f)?,
            };
            Box::new(Scenario::new(
                tapped,
                parse_timeline(&text).map_err(std::io::Error::other)?,
            ))
        }
    };

    let mut out = trace.map(|p| std::io::BufWriter::new(std::fs::File::create(p).unwrap()));
    if let Some(o) = out.as_mut() {
        writeln!(o, "t,n,e,d,volt,amp,pwm1")?;
    }
    let mut next = 0.0;
    let mut log = |s: &VehicleState, f: &ServoFrame| {
        if s.timestamp_s >= next {
            next += 0.1;
            if let Some(o) = out.as_mut() {
                let _ = writeln!(
                    o,
                    "{:.3},{:.4},{:.4},{:.4},{:.3},{:.2},{}",
                    s.timestamp_s,
                    s.pos_ned_m[0],
                    s.pos_ned_m[1],
                    s.pos_ned_m[2],
                    s.battery_voltage_v,
                    s.battery_current_a,
                    f.servos_pwm[0]
                );
                if ((s.timestamp_s * 10.0).round() as u64).is_multiple_of(50) {
                    let _ = o.flush();
                }
            }
        }
    };

    if let Some(addr) = tcp {
        eprintln!("[hitl_bridge] connecting to {addr}");
        let stream = std::net::TcpStream::connect(&addr)?;
        stream.set_nodelay(true)?;
        let mut link = HitlLink::new(stream);
        let r = link.run(physics.as_mut(), dt, &mut log);
        eprintln!(
            "[hitl_bridge] {} frames (max substeps {}), {:?}",
            link.frames, link.max_substeps, r
        );
        r
    } else if let Some(dev) = serial {
        // raw 8N1 at the requested baud (USB CDC ignores the baud)
        let st = std::process::Command::new("stty")
            .args(["-F", &dev, &baud, "raw", "-echo", "-hupcl"])
            .status()?;
        if !st.success() {
            eprintln!("[hitl_bridge] warning: stty failed; is {dev} a serial device?");
        }
        let port = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&dev)?;
        eprintln!("[hitl_bridge] serving physics on {dev}");
        let mut link = HitlLink::new(port);
        let r = link.run(physics.as_mut(), dt, &mut log);
        eprintln!(
            "[hitl_bridge] {} frames (max substeps {}), {:?}",
            link.frames, link.max_substeps, r
        );
        r
    } else {
        eprintln!(
            "usage: hitl_bridge --serial /dev/ttyACM1 | --tcp host:port  (see source header)"
        );
        std::process::exit(2);
    }
}
