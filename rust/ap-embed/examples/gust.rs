//! Disturbance-rejection test: a "1-cosine" wind gust hits a quad holding
//! position in LOITER, and we measure how far it is pushed and how fast it
//! recovers. Works with any ArduCopter SITL binary (Linux, macOS, Windows).
//!
//!   gust [--peak 8] [--duration 2] [--dir-deg 90] [--at 75] [--web 127.0.0.1:8080|off]
//!   ArduCopter --model JSON --defaults copter.parm,params/scenario.parm -w --serial0 udpclient:127.0.0.1:14550 --speedup 20
//!
//! The RC timeline arms, climbs in ALT_HOLD, switches to LOITER (mode slot 2)
//! and lands; the gust is a force on the airframe through `Quad::ext_force_ned`.
use ap_embed::{
    json_link::JsonLink, quad::Quad, scenario::parse_timeline, scenario::Scenario, web, Home,
    Physics, ServoFrame, VehicleState,
};

const TIMELINE: &str = "
60.0  arm       1900
62.0  throttle  1850   # climb in ALT_HOLD
65.0  throttle  1500
67.0  mode      1300   # LOITER: hold position (GPS)
95.0  mode      1900   # LAND
";

// ANCHOR: gust
/// The model, plus a gust: F(t) = peak/2 * (1 - cos(2*pi*(t - t0)/T)) for t0 <= t <= t0 + T.
struct Gust {
    quad: Quad,
    t0: f64,
    duration: f64,
    peak_n: f64,
    dir: [f64; 2], // unit vector, north/east
    // measurements
    hold: Option<[f64; 2]>,
    max_dev: f64,
    t_max_dev: f64,
    recovered_at: Option<f64>,
    end_s: f64,
}

impl Gust {
    fn force_at(&self, t: f64) -> f64 {
        if t < self.t0 || t > self.t0 + self.duration {
            return 0.0;
        }
        0.5 * self.peak_n
            * (1.0 - (2.0 * std::f64::consts::PI * (t - self.t0) / self.duration).cos())
    }
}

impl Physics for Gust {
    fn init(&mut self, h: Home) -> Result<(), String> {
        self.quad.init(h)
    }

    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        // time of the step about to be taken
        let t = self.quad.time() + self.quad.p.dt_s;
        let f = self.force_at(t);
        self.quad.ext_force_ned = [f * self.dir[0], f * self.dir[1], 0.0];
        let s = self.quad.step(input)?;
        // ANCHOR_END: gust

        let p = [s.pos_ned_m[0], s.pos_ned_m[1]];
        if t < self.t0 {
            self.hold = Some(p); // position LOITER was holding just before the gust
        } else if let Some(h) = self.hold {
            let dev = ((p[0] - h[0]).powi(2) + (p[1] - h[1]).powi(2)).sqrt();
            if dev > self.max_dev {
                self.max_dev = dev;
                self.t_max_dev = t;
                self.recovered_at = None;
            } else if self.recovered_at.is_none() && t > self.t0 + self.duration && dev < 0.25 {
                self.recovered_at = Some(t);
            }
        }
        if t >= self.end_s {
            println!(
                "gust: {:.1} N peak for {:.1} s at t={:.0} s",
                self.peak_n, self.duration, self.t0
            );
            println!(
                "max displacement: {:.2} m at t={:.1} s",
                self.max_dev, self.t_max_dev
            );
            match self.recovered_at {
                Some(r) => println!(
                    "back within 0.25 m of the hold point {:.1} s after the gust ended",
                    r - (self.t0 + self.duration)
                ),
                None => println!("did not get back within 0.25 m before the end of the test"),
            }
            std::process::exit(0);
        }
        Ok(s)
    }
}

fn main() -> std::io::Result<()> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut take = |flag: &str, default: &str| -> String {
        match args.iter().position(|a| a == flag) {
            Some(i) => {
                let v = args.get(i + 1).cloned().unwrap_or_default();
                args.drain(i..(i + 2).min(args.len()));
                v
            }
            None => default.to_string(),
        }
    };
    let num = |s: String| s.parse::<f64>().expect("number");
    let peak = num(take("--peak", "8"));
    let duration = num(take("--duration", "2"));
    let dir = num(take("--dir-deg", "90")).to_radians(); // 90 = blowing towards east
    let at = num(take("--at", "75"));
    let ui = take("--web", "127.0.0.1:8080");

    let shared = web::Shared::default();
    if ui != "off" {
        web::serve(&ui, shared.clone())?;
    }
    let gust = Gust {
        quad: Quad::sitl_default(),
        t0: at,
        duration,
        peak_n: peak,
        dir: [dir.cos(), dir.sin()],
        hold: None,
        max_dev: 0.0,
        t_max_dev: 0.0,
        recovered_at: None,
        end_s: 93.0,
    };
    let timeline = parse_timeline(TIMELINE).map_err(std::io::Error::other)?;
    let mut physics = Scenario::new(web::WebTap::new(gust, shared), timeline);
    let mut link = JsonLink::bind("0.0.0.0:9002")?;
    eprintln!("[gust] waiting for ArduCopter --model JSON on UDP 9002");
    link.run(&mut physics)
}
