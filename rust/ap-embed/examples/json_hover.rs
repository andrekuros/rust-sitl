//! Serve `SimpleQuad` physics to a stock ArduCopter SITL over the JSON link,
//! with the browser UI.
//!
//!   cargo run --release --example json_hover [-- 0.0.0.0:9002 127.0.0.1:8080]
//!   arducopter --model JSON --defaults copter.parm ...   # stock binary
use ap_embed::{json_link::JsonLink, models::SimpleQuad, web};

fn main() -> std::io::Result<()> {
    let mut a = std::env::args().skip(1);
    let addr = a.next().unwrap_or_else(|| "0.0.0.0:9002".into());
    let ui = a.next().unwrap_or_else(|| "127.0.0.1:8080".into());
    let shared = web::Shared::default();
    web::serve(&ui, shared.clone())?;
    let mut link = JsonLink::bind(&addr)?;
    eprintln!("[json_hover] physics listening on {addr}");
    let mut quad = web::WebTap::new(SimpleQuad::default(), shared);
    link.run(&mut quad)
}
