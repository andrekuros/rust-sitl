//! Browser UI with zero dependencies: a tiny HTTP server that serves one
//! page and streams vehicle state as Server-Sent Events (`/events`).
//!
//! Wrap any physics in [`WebTap`] and call [`serve`]; open http://host:port/.

use crate::{Home, Physics, ServoFrame, VehicleState};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const PAGE: &str = include_str!("web/index.html");
/// three.js r160 (MIT, see web/THREE_LICENSE), bundled so the UI works offline.
const THREE_JS: &[u8] = include_bytes!("web/three.module.min.js");

#[derive(Clone, Copy, Default)]
struct Snapshot {
    state: VehicleState,
    servos: [u16; 8],
    home: Option<(f64, f64, f32)>,
    frames: u64,
}

/// Shared latest state, written by the physics thread, read by the server.
#[derive(Clone, Default)]
pub struct Shared(Arc<Mutex<Snapshot>>);

/// Physics wrapper that publishes state for the web UI.
pub struct WebTap<P> {
    pub inner: P,
    shared: Shared,
}

impl<P> WebTap<P> {
    pub fn new(inner: P, shared: Shared) -> Self {
        Self { inner, shared }
    }
}

impl<P: Physics> Physics for WebTap<P> {
    fn init(&mut self, home: Home) -> Result<(), String> {
        if let Ok(mut s) = self.shared.0.lock() {
            s.home = Some((home.lat_deg, home.lng_deg, home.alt_m));
        }
        self.inner.init(home)
    }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let st = self.inner.step(input)?;
        // try_lock: never stall the physics for the UI
        if let Ok(mut s) = self.shared.0.try_lock() {
            s.state = st;
            s.servos.copy_from_slice(&input.servos_pwm[..8]);
            s.frames += 1;
        }
        Ok(st)
    }
    fn on_exit(&mut self, code: i32) {
        self.inner.on_exit(code)
    }
}

fn snapshot_json(s: &Snapshot) -> String {
    let st = &s.state;
    format!(
        "{{\"t\":{:.4},\"pos\":[{:.4},{:.4},{:.4}],\"vel\":[{:.3},{:.3},{:.3}],\"q\":[{:.6},{:.6},{:.6},{:.6}],\"gyro\":[{:.4},{:.4},{:.4}],\"rng\":{:.3},\"volt\":{:.2},\"amp\":{:.2},\"pwm\":{:?},\"frames\":{}}}",
        st.timestamp_s,
        st.pos_ned_m[0], st.pos_ned_m[1], st.pos_ned_m[2],
        st.vel_ned_mps[0], st.vel_ned_mps[1], st.vel_ned_mps[2],
        st.quat_wxyz[0], st.quat_wxyz[1], st.quat_wxyz[2], st.quat_wxyz[3],
        st.gyro_body_rps[0], st.gyro_body_rps[1], st.gyro_body_rps[2],
        st.rangefinder_m[0], st.battery_voltage_v, st.battery_current_a,
        s.servos, s.frames
    )
}

fn handle(mut conn: TcpStream, shared: Shared) -> std::io::Result<()> {
    let mut first = String::new();
    BufReader::new(conn.try_clone()?).read_line(&mut first)?;
    if first.starts_with("GET /events") {
        conn.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\nAccess-Control-Allow-Origin: *\r\n\r\n")?;
        loop {
            let snap = *shared
                .0
                .lock()
                .map_err(|_| std::io::Error::other("poisoned"))?;
            conn.write_all(format!("data: {}\n\n", snapshot_json(&snap)).as_bytes())?;
            std::thread::sleep(Duration::from_millis(33)); // ~30 Hz to the browser
        }
    } else if first.starts_with("GET /three.module.js") {
        respond(&mut conn, "text/javascript", THREE_JS)
    } else if first.starts_with("GET / ") || first.starts_with("GET /index.html") {
        respond(&mut conn, "text/html; charset=utf-8", PAGE.as_bytes())
    } else {
        conn.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
    }
}

fn respond(conn: &mut TcpStream, ctype: &str, body: &[u8]) -> std::io::Result<()> {
    let hdr = format!(
        "HTTP/1.1 200 OK\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    );
    conn.write_all(hdr.as_bytes())?;
    conn.write_all(body)
}

/// Start the UI server on a background thread.
pub fn serve(addr: &str, shared: Shared) -> std::io::Result<()> {
    let listener = TcpListener::bind(addr)?;
    eprintln!("[web] UI on http://{addr}/");
    std::thread::Builder::new()
        .name("web".into())
        .spawn(move || {
            for conn in listener.incoming().flatten() {
                let sh = shared.clone();
                std::thread::spawn(move || {
                    let _ = handle(conn, sh);
                });
            }
        })?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    #[test]
    fn serves_page_and_events() {
        let shared = Shared::default();
        let mut tap = WebTap::new(crate::models::SimpleQuad::default(), shared.clone());
        tap.step(&ServoFrame::default()).unwrap();
        // pick a free port
        let port = TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let addr = format!("127.0.0.1:{port}");
        serve(&addr, shared).unwrap();

        let mut c = TcpStream::connect(&addr).unwrap();
        c.write_all(b"GET / HTTP/1.1\r\n\r\n").unwrap();
        let mut page = String::new();
        c.read_to_string(&mut page).unwrap();
        assert!(page.contains("<canvas") || page.contains("<html"));

        let mut e = TcpStream::connect(&addr).unwrap();
        e.write_all(b"GET /events HTTP/1.1\r\n\r\n").unwrap();
        e.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let mut buf = [0u8; 2048];
        let mut got = String::new();
        while !got.contains("\"frames\":1") {
            let n = e.read(&mut buf).unwrap();
            got.push_str(&String::from_utf8_lossy(&buf[..n]));
        }
        assert!(got.contains("data: {\"t\":"));
    }
}
