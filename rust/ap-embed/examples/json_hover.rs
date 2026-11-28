//! Serve the Rust physics to a stock ArduCopter SITL binary over the JSON
//! link, with the browser UI. Works on Linux, macOS and Windows.
//!
//!   json_hover [--listen 0.0.0.0:9002] [--web 127.0.0.1:8080|off]
//!              [--model simple|sitl|indoor] [--timeline hop|sysid|flow|file.txt]
//!   ArduCopter --model JSON --defaults copter.parm,quad_x.parm ...   # stock binary
//!
//! With --timeline the RC receiver is driven from the scripted scenario
//! (needs params/scenario.parm on the ArduPilot side), so a whole flight runs
//! without a ground station.
use ap_embed::{
    json_link::JsonLink,
    models::SimpleQuad,
    quad::Quad,
    scenario::{parse_timeline, Scenario, FLOW_LOITER_TIMELINE, HOP_TIMELINE, SYSID_TIMELINE},
    web, Home, Physics, ServoFrame, VehicleState,
};

/// Lets a boxed model be wrapped by a generic adapter.
struct BoxPhysics(Box<dyn Physics>);
impl Physics for BoxPhysics {
    fn init(&mut self, h: Home) -> Result<(), String> {
        self.0.init(h)
    }
    fn step(&mut self, f: &ServoFrame) -> Result<VehicleState, String> {
        self.0.step(f)
    }
    fn on_exit(&mut self, c: i32) {
        self.0.on_exit(c)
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
    let listen = take("--listen");
    let ui = take("--web");
    let model = take("--model");
    let timeline = take("--timeline");
    // also accept the older positional form: json_hover [listen] [ui]
    let mut rest = args.into_iter();
    let listen = listen
        .or_else(|| rest.next())
        .unwrap_or_else(|| "0.0.0.0:9002".into());
    let ui = ui
        .or_else(|| rest.next())
        .unwrap_or_else(|| "127.0.0.1:8080".into());

    let shared = web::Shared::default();
    if ui != "off" {
        web::serve(&ui, shared.clone())?;
    }
    let base: Box<dyn Physics> = match model.as_deref() {
        Some("indoor") => Box::new(web::WebTap::new(Quad::indoor_18650(), shared)),
        Some("sitl") => Box::new(web::WebTap::new(Quad::sitl_default(), shared)),
        _ => Box::new(web::WebTap::new(SimpleQuad::default(), shared)),
    };
    let mut physics: Box<dyn Physics> = match timeline.as_deref() {
        None => base,
        Some(t) => {
            let text = match t {
                "hop" => HOP_TIMELINE.to_string(),
                "sysid" => SYSID_TIMELINE.to_string(),
                "flow" => FLOW_LOITER_TIMELINE.to_string(),
                f => std::fs::read_to_string(f)?,
            };
            let events = parse_timeline(&text).map_err(std::io::Error::other)?;
            Box::new(Scenario::new(BoxPhysics(base), events))
        }
    };
    let mut link = JsonLink::bind(&listen)?;
    eprintln!("[json_hover] physics listening on {listen}");
    link.run(physics.as_mut())
}
