//! `JsonLink`: drive a **stock** ArduPilot SITL binary (`--model JSON`) over
//! UDP with any [`Physics`]. No linking, so the Rust simulator stays
//! license-independent from ArduPilot and works with any released firmware.
//!
//! Wire format (libraries/SITL/SIM_JSON.h): ArduPilot sends a little-endian
//! binary servo packet to UDP 9002; we reply with one line of JSON.

use crate::{Home, Physics, ServoFrame, VehicleState};
use std::fmt::Write as _;
use std::io;
use std::net::{SocketAddr, UdpSocket};

const MAGIC_16: u16 = 18458;
const MAGIC_32: u16 = 29569;

/// A decoded servo packet.
#[derive(Clone, Debug, PartialEq)]
pub struct ServoPacket {
    pub frame_rate: u16,
    pub frame_count: u32,
    pub pwm: Vec<u16>,
}

pub fn parse_servo_packet(buf: &[u8]) -> Option<ServoPacket> {
    if buf.len() < 8 {
        return None;
    }
    let magic = u16::from_le_bytes([buf[0], buf[1]]);
    let n = match magic {
        MAGIC_16 => 16,
        MAGIC_32 => 32,
        _ => return None,
    };
    if buf.len() < 8 + 2 * n {
        return None;
    }
    let pwm = (0..n)
        .map(|i| u16::from_le_bytes([buf[8 + 2 * i], buf[9 + 2 * i]]))
        .collect();
    Some(ServoPacket {
        frame_rate: u16::from_le_bytes([buf[2], buf[3]]),
        frame_count: u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]),
        pwm,
    })
}

/// Encode a state as the JSON line SIM_JSON expects.
pub fn encode_state(s: &VehicleState) -> String {
    let v3 = |v: &[f64; 3]| format!("[{},{},{}]", v[0], v[1], v[2]);
    let mut out = String::with_capacity(400);
    let _ = write!(
        out,
        "\n{{\"timestamp\":{},\"imu\":{{\"gyro\":{},\"accel_body\":{}}},\"position\":{},\"velocity\":{},\"quaternion\":[{},{},{},{}]",
        s.timestamp_s,
        v3(&s.gyro_body_rps),
        v3(&s.accel_body_mps2),
        v3(&s.pos_ned_m),
        v3(&s.vel_ned_mps),
        s.quat_wxyz[0], s.quat_wxyz[1], s.quat_wxyz[2], s.quat_wxyz[3],
    );
    for i in 0..crate::ffi::MAX_RANGEFINDERS {
        if s.valid_mask & crate::ffi::has_rangefinder(i as u32) != 0 {
            let _ = write!(out, ",\"rng_{}\":{}", i + 1, s.rangefinder_m[i]);
        }
    }
    if s.valid_mask & crate::ffi::HAS_BATTERY != 0 {
        let _ = write!(
            out,
            ",\"battery\":{{\"voltage\":{},\"current\":{}}}",
            s.battery_voltage_v, s.battery_current_a
        );
    }
    if s.valid_mask & crate::ffi::HAS_AIRSPEED != 0 {
        let _ = write!(out, ",\"airspeed\":{}", s.airspeed_mps);
    }
    // RC receiver input (SIM_JSON takes up to 12 channels, in PWM)
    if s.valid_mask & crate::ffi::HAS_RC != 0 {
        let n = s.rc_pwm.iter().take(12).take_while(|&&p| p != 0).count();
        if n > 0 {
            out.push_str(",\"rc\":{");
            for (i, p) in s.rc_pwm[..n].iter().enumerate() {
                let _ = write!(
                    out,
                    "{}\"rc_{}\":{}",
                    if i > 0 { "," } else { "" },
                    i + 1,
                    p
                );
            }
            out.push('}');
        }
    }
    out.push_str("}\n");
    out
}

pub struct JsonLink {
    sock: UdpSocket,
    peer: Option<SocketAddr>,
    last_frame: Option<u32>,
    last_reply: Vec<u8>,
    pub frames: u64,
}

impl JsonLink {
    /// Bind the physics port (ArduPilot's default target is 127.0.0.1:9002).
    pub fn bind(addr: &str) -> io::Result<Self> {
        Ok(Self {
            sock: UdpSocket::bind(addr)?,
            peer: None,
            last_frame: None,
            last_reply: Vec::new(),
            frames: 0,
        })
    }

    /// Serve one servo packet. Returns `Ok(true)` if the physics stepped.
    pub fn serve_one<P: Physics + ?Sized>(&mut self, physics: &mut P) -> io::Result<bool> {
        let mut buf = [0u8; 128];
        let (n, from) = self.sock.recv_from(&mut buf)?;
        let Some(pkt) = parse_servo_packet(&buf[..n]) else {
            return Ok(false);
        };
        if self.peer != Some(from) {
            if self.peer.is_some() {
                eprintln!("[json_link] new ArduPilot instance at {from}");
            }
            self.peer = Some(from);
            self.last_frame = None;
            physics
                .init(Home {
                    lat_deg: f64::NAN,
                    lng_deg: f64::NAN,
                    alt_m: f32::NAN,
                    yaw_deg: 0.0,
                })
                .map_err(io::Error::other)?;
        }
        match self.last_frame {
            // duplicate (ArduPilot resends while waiting): repeat our answer
            Some(f) if pkt.frame_count == f => {
                self.sock.send_to(&self.last_reply, from)?;
                return Ok(false);
            }
            Some(f) if pkt.frame_count < f => {
                eprintln!(
                    "[json_link] ArduPilot restarted (frame {} < {f})",
                    pkt.frame_count
                );
            }
            _ => {}
        }
        let mut frame = ServoFrame::default();
        frame.servos_pwm[..pkt.pwm.len()].copy_from_slice(&pkt.pwm);
        let state = physics.step(&frame).map_err(io::Error::other)?;
        self.last_reply = encode_state(&state).into_bytes();
        self.sock.send_to(&self.last_reply, from)?;
        self.last_frame = Some(pkt.frame_count);
        self.frames += 1;
        Ok(true)
    }

    /// Serve forever.
    pub fn run<P: Physics + ?Sized>(&mut self, physics: &mut P) -> io::Result<()> {
        loop {
            self.serve_one(physics)?;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_16_channel_packet() {
        let mut b = vec![];
        b.extend(MAGIC_16.to_le_bytes());
        b.extend(400u16.to_le_bytes());
        b.extend(7u32.to_le_bytes());
        for i in 0..16u16 {
            b.extend((1000 + i).to_le_bytes());
        }
        let p = parse_servo_packet(&b).unwrap();
        assert_eq!(
            (p.frame_rate, p.frame_count, p.pwm.len(), p.pwm[3]),
            (400, 7, 16, 1003)
        );
        assert!(parse_servo_packet(&b[..20]).is_none());
    }

    #[test]
    fn encodes_required_fields() {
        let mut s = VehicleState {
            timestamp_s: 1.5,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        };
        s.valid_mask = crate::ffi::has_rangefinder(0);
        s.rangefinder_m[0] = 2.5;
        let j = encode_state(&s);
        for key in [
            "\"timestamp\":1.5",
            "\"gyro\"",
            "\"accel_body\"",
            "\"position\"",
            "\"velocity\"",
            "\"quaternion\":[1,0,0,0]",
            "\"rng_1\":2.5",
        ] {
            assert!(j.contains(key), "missing {key} in {j}");
        }
        assert!(j.ends_with("}\n"));
    }

    #[test]
    fn encodes_rc_channels() {
        let mut s = VehicleState {
            valid_mask: crate::ffi::HAS_RC,
            ..Default::default()
        };
        s.rc_pwm[..3].copy_from_slice(&[1500, 1400, 1000]);
        let j = encode_state(&s);
        assert!(
            j.contains("\"rc\":{\"rc_1\":1500,\"rc_2\":1400,\"rc_3\":1000}"),
            "{j}"
        );
    }

    #[test]
    fn udp_round_trip_with_fake_ardupilot() {
        let mut link = JsonLink::bind("127.0.0.1:0").unwrap();
        let addr = link.sock.local_addr().unwrap();
        let ap = UdpSocket::bind("127.0.0.1:0").unwrap();
        let mut quad = crate::models::SimpleQuad::default();
        for frame in 0..3u32 {
            let mut b = vec![];
            b.extend(MAGIC_16.to_le_bytes());
            b.extend(1200u16.to_le_bytes());
            b.extend(frame.to_le_bytes());
            b.extend([0u8; 32]);
            ap.send_to(&b, addr).unwrap();
            assert!(link.serve_one(&mut quad).unwrap());
            let mut r = [0u8; 1024];
            let n = ap.recv(&mut r).unwrap();
            assert!(std::str::from_utf8(&r[..n])
                .unwrap()
                .contains("\"timestamp\""));
        }
        assert_eq!(link.frames, 3);
    }
}
