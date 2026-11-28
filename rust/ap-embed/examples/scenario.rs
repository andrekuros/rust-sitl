//! Fly a scripted scenario with the embedded firmware — no ground station.
//!
//!   scenario [--model sitl|indoor] [--timeline file.txt] [--end 120]
//!            [--trace truth.csv] [--web addr|off] -- <SITL args...>
//!
//! Writes a 50 Hz ground-truth trace (CSV) and exits at `--end` sim seconds.
//! With SITL logging on (params/scenario.parm) the DataFlash log in ./logs
//! is reproducible bit-for-bit between runs (see scripts/det_compare.py).
use ap_embed::{
    quad::{Box3, Quad, World},
    run_firmware,
    scenario::{parse_timeline, Scenario, FLOW_LOITER_TIMELINE, HOP_TIMELINE, SYSID_TIMELINE},
    web, Home, Physics, ServoFrame, VehicleState,
};
use std::fs::File;
use std::io::{BufWriter, Write};

struct Recorder<P> {
    inner: P,
    out: Option<BufWriter<File>>,
    end_s: f64,
    next_sample: f64,
}

impl<P: Physics> Physics for Recorder<P> {
    fn init(&mut self, home: Home) -> Result<(), String> {
        if let Some(o) = self.out.as_mut() {
            writeln!(o, "t,n,e,d,vn,ve,vd,qw,qx,qy,qz,volt,amp,hagl,pwm1,pwm2,pwm3,pwm4,rc1,rc2,rc3,rc4,rc5,rc7")
                .map_err(|e| e.to_string())?;
        }
        self.inner.init(home)
    }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let s = self.inner.step(input)?;
        if s.timestamp_s >= self.next_sample {
            self.next_sample += 0.02;
            if let Some(o) = self.out.as_mut() {
                let p = &s.pos_ned_m;
                let v = &s.vel_ned_mps;
                let q = &s.quat_wxyz;
                let pw = &input.servos_pwm;
                let rc = &s.rc_pwm;
                writeln!(o, "{:.4},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.6},{:.6},{:.6},{:.6},{:.4},{:.3},{:.4},{},{},{},{},{},{},{},{},{},{}",
                    s.timestamp_s, p[0], p[1], p[2], v[0], v[1], v[2], q[0], q[1], q[2], q[3],
                    s.battery_voltage_v, s.battery_current_a, s.height_agl_m,
                    pw[0], pw[1], pw[2], pw[3], rc[0], rc[1], rc[2], rc[3], rc[4], rc[6]).map_err(|e| e.to_string())?;
            }
        }
        if s.timestamp_s >= self.end_s {
            if let Some(o) = self.out.as_mut() {
                let _ = o.flush();
            }
            eprintln!("[scenario] reached t={:.1}s, exiting", s.timestamp_s);
            // give the firmware's logger a moment of wall time, then leave
            std::thread::sleep(std::time::Duration::from_millis(500));
            std::process::exit(0);
        }
        Ok(s)
    }
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut take = |flag: &str| -> Option<String> {
        let i = args.iter().position(|a| a == flag)?;
        let v = args.get(i + 1).cloned();
        args.drain(i..(i + 2).min(args.len()));
        v
    };
    let model = take("--model").unwrap_or_else(|| "sitl".into());
    let timeline = take("--timeline");
    let end_s: f64 = take("--end")
        .map(|s| s.parse().expect("--end"))
        .unwrap_or(120.0);
    let trace = take("--trace");
    let ui = take("--web").unwrap_or_else(|| "off".into());
    let params = take("--params");
    // --box n0,e0,d0,n1,e1,d1 (NED metres from home; repeatable), e.g. a
    // 0.75 m table: --box 1,-0.5,-0.75,2,0.5,0
    let mut boxes = Vec::new();
    while let Some(b) = take("--box") {
        let v: Vec<f64> = b
            .split(',')
            .map(|x| x.trim().parse().expect("--box numbers"))
            .collect();
        assert_eq!(v.len(), 6, "--box needs n0,e0,d0,n1,e1,d1");
        boxes.push(Box3 {
            min: [v[0], v[1], v[2]],
            max: [v[3], v[4], v[5]],
        });
    }
    args.retain(|a| a != "--");

    let text = match &timeline {
        Some(p) if p == "hop" => HOP_TIMELINE.to_string(),
        Some(p) if p == "sysid" => SYSID_TIMELINE.to_string(),
        Some(p) if p == "flow" => FLOW_LOITER_TIMELINE.to_string(),
        Some(p) => std::fs::read_to_string(p).expect("read timeline"),
        None => HOP_TIMELINE.to_string(),
    };
    let events = parse_timeline(&text).expect("timeline");
    let mut quad = match model.as_str() {
        "indoor" => Quad::indoor_18650(),
        _ => Quad::sitl_default(),
    };
    if !boxes.is_empty() {
        eprintln!("[scenario] world: {} box(es)", boxes.len());
        quad = quad.with_world(World { boxes });
    }
    if let Some(p) = &params {
        quad.apply_params(&std::fs::read_to_string(p).expect("read --params"))
            .expect("--params");
        eprintln!("[scenario] applied fitted params from {p}");
    }
    let shared = web::Shared::default();
    if ui != "off" {
        web::serve(&ui, shared.clone()).expect("web UI");
    }
    let physics = Recorder {
        inner: Scenario::new(web::WebTap::new(quad, shared), events),
        out: trace.map(|p| BufWriter::new(File::create(p).expect("trace file"))),
        end_s,
        next_sample: 0.0,
    };
    let mut sitl: Vec<&str> = vec!["--home", "-23.2096,-45.8758,600,0", "-w"];
    sitl.extend(args.iter().map(String::as_str));
    std::process::exit(run_firmware(physics, &sitl));
}
