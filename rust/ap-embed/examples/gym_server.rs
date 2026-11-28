//! Host-driven server for reinforcement learning and co-simulation: the
//! firmware only advances when the client steps it.
//!
//! Two backends, same protocol:
//! * `--sitl <ArduCopter binary>` (any OS, incl. Windows): starts the stock or
//!   patched SITL binary with `--model JSON` and holds each JSON reply until the
//!   client asks for the next frame. ArduPilot waits for every reply, so this
//!   is lockstep too.
//! * in-process (Linux/macOS, `--features link`, no `--sitl`): the firmware is
//!   linked into this program and driven through `Stepper`.
//!
//! Protocol: newline-delimited JSON on stdin/stdout (stderr = logs).
//!   server -> {"ready":true,"dt":0.000833}
//!   client -> {"rc":[1500,1500,1000,1500,1000,1500,1000,1500],"frames":24}
//!   server -> {"t":..,"pos":[n,e,d],"vel":[..],"q":[w,x,y,z],"gyro":[..],
//!              "volt":..,"amp":..,"hagl":..,"pwm":[m1..m4],"frames":N}
//!   client -> {"quit":true}
//!
//!   gym_server [--model sitl|indoor] [--sitl path/to/ArduCopter] -- <SITL args>
use ap_embed::{ffi, quad::Quad, Home, Physics, ServoFrame, VehicleState};
use std::io::{BufRead, Write};

fn parse_u16_array(s: &str, key: &str) -> Option<Vec<u16>> {
    let i = s.find(&format!("\"{key}\""))?;
    let rest = &s[i..];
    let a = rest.find('[')? + 1;
    let b = rest[a..].find(']')? + a;
    rest[a..b]
        .split(',')
        .map(|x| x.trim().parse::<u16>().ok())
        .collect()
}

fn parse_uint(s: &str, key: &str) -> Option<u64> {
    let i = s.find(&format!("\"{key}\""))?;
    let rest = &s[i + key.len() + 2..];
    let rest = rest.trim_start().strip_prefix(':')?.trim_start();
    let end = rest
        .find(|c: char| !c.is_ascii_digit())
        .unwrap_or(rest.len());
    rest[..end].parse().ok()
}

fn observation(s: &VehicleState, pwm: &[u16; 4], frames: u64) -> String {
    format!(
        "{{\"t\":{:.6},\"pos\":[{:.6},{:.6},{:.6}],\"vel\":[{:.6},{:.6},{:.6}],\"q\":[{:.8},{:.8},{:.8},{:.8}],\"gyro\":[{:.6},{:.6},{:.6}],\"volt\":{:.4},\"amp\":{:.3},\"hagl\":{:.4},\"pwm\":[{},{},{},{}],\"frames\":{}}}",
        s.timestamp_s,
        s.pos_ned_m[0],
        s.pos_ned_m[1],
        s.pos_ned_m[2],
        s.vel_ned_mps[0],
        s.vel_ned_mps[1],
        s.vel_ned_mps[2],
        s.quat_wxyz[0],
        s.quat_wxyz[1],
        s.quat_wxyz[2],
        s.quat_wxyz[3],
        s.gyro_body_rps[0],
        s.gyro_body_rps[1],
        s.gyro_body_rps[2],
        s.battery_voltage_v,
        s.battery_current_a,
        s.height_agl_m,
        pwm[0],
        pwm[1],
        pwm[2],
        pwm[3],
        frames
    )
}

/// The model plus the RC the client last asked for; records what it saw.
struct Driven {
    quad: Quad,
    rc: [u16; ffi::MAX_RC],
    last: VehicleState,
    pwm: [u16; 4],
}

impl Physics for Driven {
    fn init(&mut self, h: Home) -> Result<(), String> {
        self.quad.init(h)
    }
    fn step(&mut self, f: &ServoFrame) -> Result<VehicleState, String> {
        let mut s = self.quad.step(f)?;
        s.rc_pwm = self.rc;
        s.valid_mask |= ffi::HAS_RC;
        self.pwm.copy_from_slice(&f.servos_pwm[..4]);
        self.last = s;
        Ok(s)
    }
}

/// Advance `n` physics frames; returns how many were stepped.
trait Backend {
    fn advance(&mut self, d: &mut Driven, n: u64) -> std::io::Result<u64>;
}

struct JsonBackend {
    link: ap_embed::json_link::JsonLink,
    child: std::process::Child,
}

impl Backend for JsonBackend {
    fn advance(&mut self, d: &mut Driven, n: u64) -> std::io::Result<u64> {
        let mut done = 0;
        while done < n {
            if self.link.serve_one(d)? {
                done += 1;
            }
        }
        Ok(done)
    }
}

impl Drop for JsonBackend {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[cfg(all(feature = "link", unix))]
mod embedded {
    use super::*;
    use ap_embed::{FirmwareEvent, Stepper};

    pub struct EmbedBackend(pub Stepper);

    impl Backend for EmbedBackend {
        fn advance(&mut self, d: &mut Driven, n: u64) -> std::io::Result<u64> {
            let mut done = 0;
            while done < n {
                match self.0.next_event() {
                    Some(FirmwareEvent::Init(h)) => d.init(h).map_err(std::io::Error::other)?,
                    Some(FirmwareEvent::Servos(f)) => {
                        let s = d.step(&f).map_err(std::io::Error::other)?;
                        self.0.submit(s).map_err(std::io::Error::other)?;
                        done += 1;
                    }
                    Some(FirmwareEvent::Exit(code)) => {
                        return Err(std::io::Error::other(format!(
                            "firmware exited with code {code}"
                        )))
                    }
                    None => return Err(std::io::Error::other("firmware thread ended")),
                }
            }
            Ok(done)
        }
    }

    /// The protocol gets a private copy of stdout, then fd 1 is pointed at
    /// stderr so the in-process firmware's printf()s can't corrupt it.
    pub fn private_stdout() -> std::fs::File {
        use std::os::fd::FromRawFd;
        extern "C" {
            fn dup(fd: i32) -> i32;
            fn dup2(old: i32, new: i32) -> i32;
        }
        unsafe {
            let proto = dup(1);
            assert!(proto >= 0 && dup2(2, 1) >= 0, "fd setup");
            std::fs::File::from_raw_fd(proto)
        }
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
    let model = take("--model").unwrap_or_else(|| "sitl".into());
    let sitl_exe = take("--sitl");
    args.retain(|a| a != "--");

    let quad = if model == "indoor" {
        Quad::indoor_18650()
    } else {
        Quad::sitl_default()
    };
    let dt = quad.p.dt_s;
    let mut rc = [0u16; ffi::MAX_RC];
    rc[..8].copy_from_slice(&[1500, 1500, 1000, 1500, 1000, 1500, 1000, 1500]);
    let mut driven = Driven {
        quad,
        rc,
        last: VehicleState::default(),
        pwm: [0; 4],
    };
    let home = [
        "--home".to_string(),
        "-23.2096,-45.8758,600,0".into(),
        "-w".into(),
    ];

    let (mut backend, mut out): (Box<dyn Backend>, Box<dyn Write>) = match sitl_exe {
        Some(exe) => {
            // separate process: its output can't reach our stdout
            let link = ap_embed::json_link::JsonLink::bind("127.0.0.1:9002")?;
            let workdir =
                std::env::temp_dir().join(format!("rust-sitl-gym-{}", std::process::id()));
            std::fs::create_dir_all(&workdir)?;
            let child = std::process::Command::new(&exe)
                .args(["--model", "JSON:127.0.0.1"])
                .args(&home)
                .args(&args)
                .current_dir(&workdir)
                .stdin(std::process::Stdio::null())
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .spawn()
                .map_err(|e| std::io::Error::other(format!("starting {exe}: {e}")))?;
            (
                Box::new(JsonBackend { link, child }),
                Box::new(std::io::stdout()),
            )
        }
        None => {
            #[cfg(all(feature = "link", unix))]
            {
                let out = embedded::private_stdout();
                let mut sitl: Vec<String> = home.to_vec();
                sitl.extend(args.iter().cloned());
                (
                    Box::new(embedded::EmbedBackend(ap_embed::Stepper::spawn(sitl))),
                    Box::new(std::io::BufWriter::new(out)),
                )
            }
            #[cfg(not(all(feature = "link", unix)))]
            {
                eprintln!(
                    "gym_server: pass --sitl <ArduCopter binary> (in-process mode needs Linux/macOS and --features link)"
                );
                std::process::exit(2);
            }
        }
    };

    writeln!(out, "{{\"ready\":true,\"dt\":{dt}}}")?;
    out.flush()?;
    let mut frames_total: u64 = 0;
    for line in std::io::stdin().lock().lines() {
        let line = line?;
        if line.contains("\"quit\"") {
            break;
        }
        if let Some(v) = parse_u16_array(&line, "rc") {
            for (i, p) in v.iter().take(ffi::MAX_RC).enumerate() {
                driven.rc[i] = *p;
            }
        }
        let n = parse_uint(&line, "frames").unwrap_or(1);
        frames_total += backend.advance(&mut driven, n)?;
        writeln!(
            out,
            "{}",
            observation(&driven.last, &driven.pwm, frames_total)
        )?;
        out.flush()?;
    }
    Ok(())
}
