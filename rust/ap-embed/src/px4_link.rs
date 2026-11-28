//! `Px4Link`: fly **PX4** SITL with any [`Physics`], over PX4's simulator
//! MAVLink interface (the one Gazebo-classic and jMAVSim use).
//!
//! PX4 (`simulator_mavlink`) connects to TCP 4560. In lockstep, PX4's clock
//! is set by the `time_usec` of every HIL_SENSOR we send, and it answers with
//! HIL_ACTUATOR_CONTROLS (motor commands 0..1). Unlike ArduPilot SITL, PX4
//! adds **no** sensor errors in this mode, so this link generates the sensor
//! set (IMU, magnetometer, barometer, GPS) from the physics' ground truth and
//! adds noise from a seeded generator — runs stay reproducible.

use crate::mavlink_min::*;
use crate::{Home, Physics, ServoFrame, VehicleState};
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::time::Duration;

const R_EARTH: f64 = 6_378_137.0;

/// PX4's default SITL home (Zurich) and the field jMAVSim uses there, with
/// WMM-like declination so PX4's EKF2 heading checks pass.
#[derive(Clone, Copy, Debug)]
pub struct Px4Home {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
    /// earth magnetic field NED, gauss
    pub mag_ned_gauss: [f64; 3],
}

impl Default for Px4Home {
    fn default() -> Self {
        let h = 0.21523_f64;
        let decl = 3.3_f64.to_radians();
        Self {
            lat_deg: 47.397742,
            lon_deg: 8.545594,
            alt_m: 488.0,
            mag_ned_gauss: [h * decl.cos(), h * decl.sin(), 0.42741],
        }
    }
}

/// Sensor noise (1σ). Defaults are of the order Gazebo's PX4 models use.
#[derive(Clone, Copy, Debug)]
pub struct Noise {
    pub accel: f64,
    pub gyro: f64,
    pub mag: f64,
    pub baro_hpa: f64,
    pub gps_pos_m: f64,
    pub gps_vel_mps: f64,
}

impl Default for Noise {
    fn default() -> Self {
        Self {
            accel: 0.02,
            gyro: 0.002,
            mag: 0.0005,
            baro_hpa: 0.005,
            gps_pos_m: 0.05,
            gps_vel_mps: 0.02,
        }
    }
}

/// xorshift64* + Box–Muller: deterministic Gaussian noise.
pub struct Rng(u64, Option<f64>);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.max(1), None)
    }
    fn next_f64(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.1.take() {
            return v;
        }
        let (u1, u2) = (self.next_f64().max(1e-300), self.next_f64());
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * u2;
        self.1 = Some(r * a.sin());
        r * a.cos()
    }
}

fn rot_t(q: &[f64; 4], v: [f64; 3]) -> [f64; 3] {
    // earth -> body (q is body -> NED)
    let [w, x, y, z] = *q;
    let (x, y, z) = (-x, -y, -z);
    [
        (1.0 - 2.0 * (y * y + z * z)) * v[0]
            + 2.0 * (x * y - w * z) * v[1]
            + 2.0 * (x * z + w * y) * v[2],
        2.0 * (x * y + w * z) * v[0]
            + (1.0 - 2.0 * (x * x + z * z)) * v[1]
            + 2.0 * (y * z - w * x) * v[2],
        2.0 * (x * z - w * y) * v[0]
            + 2.0 * (y * z + w * x) * v[1]
            + (1.0 - 2.0 * (x * x + y * y)) * v[2],
    ]
}

/// ISA pressure (hPa) at geometric altitude `h` metres AMSL.
pub fn isa_pressure_hpa(h: f64) -> f64 {
    1013.25 * (1.0 - 2.25577e-5 * h).powf(5.25588)
}

/// Build the sensor messages for one state.
pub struct SensorModel {
    pub home: Px4Home,
    pub noise: Noise,
    pub rng: Rng,
}

impl SensorModel {
    pub fn hil_sensor(&mut self, time_usec: u64, s: &VehicleState) -> HilSensor {
        let n = self.noise;
        let mut g = || self.rng.gauss();
        let acc = [0, 1, 2].map(|i| (s.accel_body_mps2[i] + n.accel * g()) as f32);
        let gyro = [0, 1, 2].map(|i| (s.gyro_body_rps[i] + n.gyro * g()) as f32);
        let mb = rot_t(&s.quat_wxyz, self.home.mag_ned_gauss);
        let mag = [0, 1, 2].map(|i| (mb[i] + n.mag * g()) as f32);
        let alt = self.home.alt_m - s.pos_ned_m[2];
        let p = isa_pressure_hpa(alt) + n.baro_hpa * g();
        HilSensor {
            time_usec,
            acc,
            gyro,
            mag,
            abs_pressure: p as f32,
            diff_pressure: 0.0,
            pressure_alt: alt as f32,
            temperature: (15.0 - 0.0065 * alt) as f32,
            fields_updated: 0x1FFF,
            id: 0,
        }
    }

    pub fn latlon(&self, n: f64, e: f64) -> (f64, f64) {
        let lat = self.home.lat_deg + (n / R_EARTH).to_degrees();
        let lon =
            self.home.lon_deg + (e / (R_EARTH * self.home.lat_deg.to_radians().cos())).to_degrees();
        (lat, lon)
    }

    pub fn hil_gps(&mut self, time_usec: u64, s: &VehicleState) -> HilGps {
        let n = self.noise;
        let pn = s.pos_ned_m[0] + n.gps_pos_m * self.rng.gauss();
        let pe = s.pos_ned_m[1] + n.gps_pos_m * self.rng.gauss();
        let pd = s.pos_ned_m[2] + 1.5 * n.gps_pos_m * self.rng.gauss();
        let v = [0, 1, 2].map(|i| s.vel_ned_mps[i] + n.gps_vel_mps * self.rng.gauss());
        let (lat, lon) = self.latlon(pn, pe);
        let gs = (v[0] * v[0] + v[1] * v[1]).sqrt();
        let cog = if gs > 0.1 {
            (v[1].atan2(v[0]).to_degrees().rem_euclid(360.0) * 100.0) as u16
        } else {
            0
        };
        HilGps {
            time_usec,
            lat: (lat * 1e7).round() as i32,
            lon: (lon * 1e7).round() as i32,
            alt_mm: ((self.home.alt_m - pd) * 1000.0).round() as i32,
            eph: 30,
            epv: 40,
            vel: (gs * 100.0).round() as u16,
            vn: (v[0] * 100.0).round() as i16,
            ve: (v[1] * 100.0).round() as i16,
            vd: (v[2] * 100.0).round() as i16,
            cog,
            fix_type: 3,
            satellites_visible: 12,
            id: 0,
            yaw: 0,
        }
    }

    pub fn ground_truth(&self, time_usec: u64, s: &VehicleState) -> HilStateQuaternion {
        let (lat, lon) = self.latlon(s.pos_ned_m[0], s.pos_ned_m[1]);
        let acc_e = [0, 1, 2].map(|i| (s.accel_body_mps2[i] / 9.80665 * 1000.0) as i16);
        HilStateQuaternion {
            time_usec,
            q: s.quat_wxyz.map(|v| v as f32),
            rates: s.gyro_body_rps.map(|v| v as f32),
            lat: (lat * 1e7).round() as i32,
            lon: (lon * 1e7).round() as i32,
            alt_mm: ((self.home.alt_m - s.pos_ned_m[2]) * 1000.0).round() as i32,
            vel_cms: s.vel_ned_mps.map(|v| (v * 100.0).round() as i16),
            ind_airspeed: 0,
            true_airspeed: 0,
            acc_mg: acc_e,
        }
    }
}

/// Map PX4 motor commands (0..1, NaN/negative = off) to the PWM the
/// [`Physics`] trait takes (1000..2000). Configure the physics with
/// spin_min = 0 / spin_max = 1, as PX4's outputs already include idle.
pub fn controls_to_servo_frame(c: &[f32; 16], motors: usize) -> ServoFrame {
    let mut f = ServoFrame::default();
    for (pwm, &ci) in f.servos_pwm.iter_mut().zip(c.iter()).take(motors.min(16)) {
        let v = if ci.is_finite() {
            ci.clamp(0.0, 1.0)
        } else {
            0.0
        };
        *pwm = 1000 + (v * 1000.0).round() as u16;
    }
    f
}

pub struct Px4Link {
    stream: TcpStream,
    parser: Parser,
    seq: u8,
    pub sensors: SensorModel,
    pub motors: usize,
    last_controls: [f32; 16],
    got_first_controls: bool,
    pub frames: u64,
    pub actuator_msgs: u64,
}

impl Px4Link {
    /// Listen on `addr` (PX4 default target 127.0.0.1:4560) and wait for PX4.
    pub fn accept(addr: &str, seed: u64) -> io::Result<Self> {
        let l = TcpListener::bind(addr)?;
        eprintln!("[px4_link] waiting for PX4 on {addr}");
        let (stream, peer) = l.accept()?;
        stream.set_nodelay(true)?;
        eprintln!("[px4_link] PX4 connected from {peer}");
        Ok(Self {
            stream,
            parser: Parser::default(),
            seq: 0,
            sensors: SensorModel {
                home: Px4Home::default(),
                noise: Noise::default(),
                rng: Rng::new(seed),
            },
            motors: 4,
            last_controls: [0.0; 16],
            got_first_controls: false,
            frames: 0,
            actuator_msgs: 0,
        })
    }

    fn send(&mut self, msgid: u32, payload: &[u8]) -> io::Result<()> {
        let f = encode(self.seq, 1, 51, msgid, payload);
        self.seq = self.seq.wrapping_add(1);
        self.stream.write_all(&f)
    }

    /// Read until a HIL_ACTUATOR_CONTROLS arrives (or, before PX4 has sent
    /// its first one, whatever is already buffered).
    fn receive_controls(&mut self) -> io::Result<()> {
        let blocking = self.got_first_controls;
        self.stream.set_read_timeout(Some(if blocking {
            Duration::from_secs(5)
        } else {
            Duration::from_millis(1)
        }))?;
        let mut buf = [0u8; 4096];
        loop {
            while let Some(fr) = self.parser.next_frame() {
                if fr.msgid == MSG_HIL_ACTUATOR_CONTROLS {
                    self.last_controls = HilActuatorControls::decode(&fr.payload).controls;
                    self.got_first_controls = true;
                    self.actuator_msgs += 1;
                    return Ok(());
                }
            }
            match self.stream.read(&mut buf) {
                Ok(0) => {
                    return Err(io::Error::new(
                        io::ErrorKind::ConnectionAborted,
                        "PX4 disconnected",
                    ))
                }
                Ok(n) => self.parser.push(&buf[..n]),
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) =>
                {
                    if blocking {
                        return Err(io::Error::new(
                            io::ErrorKind::TimedOut,
                            "PX4 stopped answering (lockstep stall)",
                        ));
                    }
                    return Ok(());
                }
                Err(e) => return Err(e),
            }
        }
    }

    /// Run lockstep until `until_s` sim seconds (None = forever).
    /// `on_state` sees every state (UI, logging, scenario control).
    pub fn run<P: Physics + ?Sized>(
        &mut self,
        physics: &mut P,
        dt_s: f64,
        until_s: Option<f64>,
        mut on_state: impl FnMut(&VehicleState, &ServoFrame),
    ) -> io::Result<()> {
        let h = self.sensors.home;
        physics
            .init(Home {
                lat_deg: h.lat_deg,
                lng_deg: h.lon_deg,
                alt_m: h.alt_m as f32,
                yaw_deg: 0.0,
            })
            .map_err(io::Error::other)?;
        let mut frame = ServoFrame::default();
        let mut state = physics.step(&frame).map_err(io::Error::other)?;
        let dt_us = (dt_s * 1e6).round() as u64;
        let mut t_us: u64 = dt_us;
        let (mut next_gps, mut next_gt, mut next_hb) = (0u64, 0u64, 0u64);
        loop {
            let hs = self.sensors.hil_sensor(t_us, &state);
            self.send(MSG_HIL_SENSOR, &hs.payload())?;
            if t_us >= next_gps {
                next_gps += 100_000; // 10 Hz
                let g = self.sensors.hil_gps(t_us, &state);
                self.send(MSG_HIL_GPS, &g.payload())?;
            }
            if t_us >= next_gt {
                next_gt += 20_000; // 50 Hz ground truth
                let gt = self.sensors.ground_truth(t_us, &state);
                self.send(MSG_HIL_STATE_QUATERNION, &gt.payload())?;
            }
            if t_us >= next_hb {
                next_hb += 1_000_000;
                self.send(MSG_HEARTBEAT, &heartbeat_payload(0, 8))?; // generic, "invalid" autopilot = a simulator
            }
            self.receive_controls()?;
            frame = controls_to_servo_frame(&self.last_controls, self.motors);
            state = physics.step(&frame).map_err(io::Error::other)?;
            self.frames += 1;
            on_state(&state, &frame);
            t_us += dt_us;
            if let Some(u) = until_s {
                if t_us as f64 * 1e-6 >= u {
                    return Ok(());
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isa_pressure_reference_points() {
        assert!((isa_pressure_hpa(0.0) - 1013.25).abs() < 1e-9);
        assert!((isa_pressure_hpa(1000.0) - 898.75).abs() < 0.1);
    }

    #[test]
    fn level_vehicle_sees_earth_field_and_minus_g() {
        let mut sm = SensorModel {
            home: Px4Home::default(),
            noise: Noise {
                accel: 0.0,
                gyro: 0.0,
                mag: 0.0,
                baro_hpa: 0.0,
                gps_pos_m: 0.0,
                gps_vel_mps: 0.0,
            },
            rng: Rng::new(1),
        };
        let s = VehicleState {
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            accel_body_mps2: [0.0, 0.0, -9.80665],
            ..Default::default()
        };
        let h = sm.hil_sensor(4000, &s);
        assert!((h.mag[0] as f64 - sm.home.mag_ned_gauss[0]).abs() < 1e-6);
        assert!((h.mag[2] as f64 - 0.42741).abs() < 1e-6);
        assert!((h.acc[2] + 9.80665).abs() < 1e-5);
        assert!((h.pressure_alt - 488.0).abs() < 1e-3);
        // yawed 90 deg right: north field now appears on body -y
        let c = std::f64::consts::FRAC_PI_4;
        let s2 = VehicleState {
            quat_wxyz: [c.cos(), 0.0, 0.0, c.sin()],
            ..s
        };
        let h2 = sm.hil_sensor(4000, &s2);
        assert!(
            (h2.mag[1] as f64 + sm.home.mag_ned_gauss[0]).abs() < 1e-4,
            "{:?}",
            h2.mag
        );
    }

    #[test]
    fn gps_position_round_trip() {
        let mut sm = SensorModel {
            home: Px4Home::default(),
            noise: Noise {
                gps_pos_m: 0.0,
                gps_vel_mps: 0.0,
                ..Noise::default()
            },
            rng: Rng::new(1),
        };
        let s = VehicleState {
            pos_ned_m: [100.0, -50.0, -10.0],
            vel_ned_mps: [0.0, 3.0, 0.0],
            ..Default::default()
        };
        let g = sm.hil_gps(0, &s);
        let dn = (g.lat as f64 * 1e-7 - sm.home.lat_deg).to_radians() * R_EARTH;
        assert!((dn - 100.0).abs() < 0.02, "{dn}");
        assert_eq!(g.alt_mm, 498_000);
        assert_eq!(g.cog, 9000);
    }

    #[test]
    fn controls_mapping_handles_nan_and_range() {
        let mut c = [0f32; 16];
        c[..4].copy_from_slice(&[0.5, f32::NAN, -1.0, 2.0]);
        let f = controls_to_servo_frame(&c, 4);
        assert_eq!(&f.servos_pwm[..5], &[1500, 1000, 1000, 2000, 0]);
    }

    #[test]
    fn rng_is_deterministic_and_unit_variance() {
        let (mut a, mut b) = (Rng::new(42), Rng::new(42));
        let xs: Vec<f64> = (0..20000).map(|_| a.gauss()).collect();
        assert!(xs
            .iter()
            .zip((0..20000).map(|_| b.gauss()))
            .all(|(x, y)| *x == y));
        let m = xs.iter().sum::<f64>() / xs.len() as f64;
        let v = xs.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / xs.len() as f64;
        assert!(m.abs() < 0.03 && (v - 1.0).abs() < 0.05, "mean {m} var {v}");
    }
}
