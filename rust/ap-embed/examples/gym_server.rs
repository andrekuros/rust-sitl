//! Host-driven ("Stepper") server for reinforcement learning and
//! co-simulation: the firmware runs on its own thread and only advances when
//! the host steps it, so an external agent controls time.
//!
//! Protocol: newline-delimited JSON on stdin/stdout (stderr = logs).
//!   server -> {"ready":true,"dt":0.000833}
//!   client -> {"rc":[1500,1500,1000,1500,1000,1500,1000,1500],"frames":12}
//!   server -> {"t":..,"pos":[n,e,d],"vel":[..],"q":[w,x,y,z],"gyro":[..],
//!              "volt":..,"amp":..,"hagl":..,"pwm":[m1..m4],"frames":N}
//!   client -> {"quit":true}
//! RC values are PWM per channel, applied from the next frame on (as from a
//! radio). Same actions in => identical observations out (lockstep).
//!
//!   gym_server [--model sitl|indoor] -- <SITL args>
use ap_embed::{ffi, quad::Quad, FirmwareEvent, Physics, Stepper};
use std::io::{BufRead, Write};
use std::os::fd::FromRawFd;

extern "C" {
    fn dup(fd: i32) -> i32;
    fn dup2(old: i32, new: i32) -> i32;
}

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

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut model = "sitl".to_string();
    if let Some(i) = args.iter().position(|a| a == "--model") {
        model = args.get(i + 1).cloned().unwrap_or(model);
        args.drain(i..(i + 2).min(args.len()));
    }
    args.retain(|a| a != "--");
    let mut sitl = vec![
        "--home".to_string(),
        "-23.2096,-45.8758,600,0".into(),
        "-w".into(),
    ];
    sitl.extend(args);

    let mut quad = if model == "indoor" {
        Quad::indoor_18650()
    } else {
        Quad::sitl_default()
    };
    let dt = quad.p.dt_s;
    // The protocol gets a private copy of stdout; fd 1 is then pointed at
    // stderr so the firmware's printf()s can never interleave with it.
    let mut out = unsafe {
        let proto = dup(1);
        assert!(proto >= 0 && dup2(2, 1) >= 0, "fd setup");
        std::io::BufWriter::new(std::fs::File::from_raw_fd(proto))
    };
    let stepper = Stepper::spawn(sitl);
    let stdin = std::io::stdin();
    writeln!(out, "{{\"ready\":true,\"dt\":{dt}}}").unwrap();
    out.flush().unwrap();

    let mut rc = [0u16; ffi::MAX_RC];
    rc[..8].copy_from_slice(&[1500, 1500, 1000, 1500, 1000, 1500, 1000, 1500]);
    let mut frames_total: u64 = 0;
    let mut last = ap_embed::VehicleState::default();
    let mut pwm = [0u16; 4];

    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        if line.contains("\"quit\"") {
            break;
        }
        if let Some(v) = parse_u16_array(&line, "rc") {
            for (i, p) in v.iter().take(ffi::MAX_RC).enumerate() {
                rc[i] = *p;
            }
        }
        let n = parse_uint(&line, "frames").unwrap_or(1);
        let mut done = 0;
        while done < n {
            match stepper.next_event() {
                Some(FirmwareEvent::Init(h)) => quad.init(h).unwrap(),
                Some(FirmwareEvent::Servos(f)) => {
                    let mut s = quad.step(&f).unwrap();
                    s.rc_pwm = rc;
                    s.valid_mask |= ffi::HAS_RC;
                    pwm.copy_from_slice(&f.servos_pwm[..4]);
                    stepper.submit(s).unwrap();
                    last = s;
                    done += 1;
                    frames_total += 1;
                }
                Some(FirmwareEvent::Exit(code)) => {
                    eprintln!("[gym_server] firmware exited with code {code}");
                    return;
                }
                None => {
                    eprintln!("[gym_server] firmware thread ended");
                    return;
                }
            }
        }
        let s = &last;
        writeln!(
            out,
            "{{\"t\":{:.6},\"pos\":[{:.6},{:.6},{:.6}],\"vel\":[{:.6},{:.6},{:.6}],\"q\":[{:.8},{:.8},{:.8},{:.8}],\"gyro\":[{:.6},{:.6},{:.6}],\"volt\":{:.4},\"amp\":{:.3},\"hagl\":{:.4},\"pwm\":[{},{},{},{}],\"frames\":{}}}",
            s.timestamp_s, s.pos_ned_m[0], s.pos_ned_m[1], s.pos_ned_m[2],
            s.vel_ned_mps[0], s.vel_ned_mps[1], s.vel_ned_mps[2],
            s.quat_wxyz[0], s.quat_wxyz[1], s.quat_wxyz[2], s.quat_wxyz[3],
            s.gyro_body_rps[0], s.gyro_body_rps[1], s.gyro_body_rps[2],
            s.battery_voltage_v, s.battery_current_a, s.height_agl_m,
            pwm[0], pwm[1], pwm[2], pwm[3], frames_total
        )
        .unwrap();
        out.flush().unwrap();
    }
}
