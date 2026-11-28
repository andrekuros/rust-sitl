#![allow(clippy::needless_range_loop)] // index loops mirror the maths
//! Minimal reference model: rigid-body X-quad with first-order motors.
//! Deliberately simple — it exists to pin down frames, units and the
//! specific-force convention, not to be realistic.

use crate::{ffi, Home, Physics, ServoFrame, VehicleState};

const G: f64 = 9.80665;

#[derive(Clone, Debug)]
pub struct SimpleQuad {
    pub mass_kg: f64,
    pub max_thrust_per_motor_n: f64,
    /// thrust = max * ((1-expo)*c + expo*c^2), as SITL/AP_Motors assume
    pub thrust_expo: f64,
    /// PWM->command mapping, same as MOT_SPIN_MIN / MOT_SPIN_MAX
    pub spin_min: f64,
    pub spin_max: f64,
    pub drag_n_per_mps: f64,
    pub battery_v: f64,
    pub motor_tau_s: f64,
    pub yaw_torque_coeff: f64, // N·m per N of thrust
    pub arm_m: f64,
    pub inertia: [f64; 3], // kg·m² (diagonal)
    pub dt_s: f64,

    t: f64,
    pos: [f64; 3],
    vel: [f64; 3],
    q: [f64; 4],     // w x y z, body->NED
    w: [f64; 3],     // body rates
    motor: [f64; 4], // 0..1
}

impl Default for SimpleQuad {
    /// Matches ArduPilot's default SITL quad (SIM_Frame defaults: 3 kg,
    /// 0.35 m diagonal, hover 0.39, expo 0.65), so stock ArduCopter
    /// parameters fly it without tuning.
    fn default() -> Self {
        let mass = 3.0;
        let diag: f64 = 0.35;
        let hover = 0.39;
        let r2 = (diag * 0.5).powi(2);
        Self {
            mass_kg: mass,
            max_thrust_per_motor_n: mass * G / 4.0 / hover,
            thrust_expo: 0.65,
            spin_min: 0.15,
            spin_max: 0.95,
            drag_n_per_mps: 0.6,
            battery_v: 12.6,
            motor_tau_s: 0.02,
            yaw_torque_coeff: 0.02,
            arm_m: diag * 0.5,
            // SIM_Frame's estimate: 50% of mass on a ring
            inertia: [mass * 0.25 * r2, mass * 0.25 * r2, mass * 0.5 * r2],
            dt_s: 1.0 / 1200.0,
            t: 0.0,
            pos: [0.0; 3],
            vel: [0.0; 3],
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            motor: [0.0; 4],
        }
    }
}

impl SimpleQuad {
    /// A small 18650-powered indoor quad (~550 g, 160 mm). Needs its own
    /// ArduCopter tuning (lower PIDs, MOT_THST_HOVER ~0.5).
    pub fn indoor_18650() -> Self {
        let mass = 0.55;
        let diag: f64 = 0.16;
        let r2 = (diag * 0.5).powi(2);
        Self {
            mass_kg: mass,
            max_thrust_per_motor_n: mass * G / 4.0 / 0.5,
            drag_n_per_mps: 0.12,
            battery_v: 8.4, // 2S 18650
            arm_m: diag * 0.5,
            inertia: [mass * 0.25 * r2, mass * 0.25 * r2, mass * 0.5 * r2],
            yaw_torque_coeff: 0.012,
            ..Self::default()
        }
    }

    /// Start in the air, `alt_m` above home (for tests and drop scenarios).
    pub fn at_altitude(mut self, alt_m: f64) -> Self {
        self.pos[2] = -alt_m;
        self
    }
}

fn rotate(q: &[f64; 4], v: [f64; 3]) -> [f64; 3] {
    // body -> earth
    let [w, x, y, z] = *q;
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

impl Physics for SimpleQuad {
    fn init(&mut self, _home: Home) -> Result<(), String> {
        Ok(())
    }

    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let dt = self.dt_s;
        // ArduCopter quad-X motor order: 1 front-right(CCW), 2 back-left(CCW),
        // 3 front-left(CW), 4 back-right(CW)
        let pos_xy = [[1.0, 1.0], [-1.0, -1.0], [1.0, -1.0], [-1.0, 1.0]]; // [x fwd, y right] signs
        let spin = [1.0, 1.0, -1.0, -1.0]; // CCW props (1,2) push the body to +yaw, as in AP_MotorsMatrix
        let mut thrust = [0.0; 4];
        for i in 0..4 {
            let pwm = input.servos_pwm[i] as f64;
            let cmd = if pwm < 1000.0 + self.spin_min * 1000.0 {
                0.0
            } else {
                let lo = 1000.0 + self.spin_min * 1000.0;
                let hi = 1000.0 + self.spin_max * 1000.0;
                ((pwm - lo) / (hi - lo)).clamp(0.0, 1.0)
            };
            self.motor[i] += (cmd - self.motor[i]) * (dt / self.motor_tau_s).min(1.0);
            let c = self.motor[i];
            let e = self.thrust_expo;
            thrust[i] = self.max_thrust_per_motor_n * ((1.0 - e) * c + e * c * c);
        }
        let total: f64 = thrust.iter().sum();
        let a = self.arm_m * std::f64::consts::FRAC_1_SQRT_2;
        let mut tau = [0.0; 3];
        for i in 0..4 {
            // thrust acts along -z body; torque = r × F
            tau[0] += -pos_xy[i][1] * a * thrust[i]; // roll: right motors push right side up -> negative roll
            tau[1] += pos_xy[i][0] * a * thrust[i]; // pitch: front motors up -> nose up (+pitch)
            tau[2] += spin[i] * self.yaw_torque_coeff * thrust[i];
        }

        // rotational dynamics (diagonal inertia, gyroscopic term)
        let [ix, iy, iz] = self.inertia;
        let [p, qq, r] = self.w;
        let wdot = [
            (tau[0] - (iz - iy) * qq * r) / ix,
            (tau[1] - (ix - iz) * p * r) / iy,
            (tau[2] - (iy - ix) * p * qq) / iz,
        ];
        for k in 0..3 {
            self.w[k] += wdot[k] * dt;
        }

        // attitude integration
        let [w0, x, y, z] = self.q;
        let [p, qq, r] = self.w;
        let dq = [
            0.5 * (-x * p - y * qq - z * r),
            0.5 * (w0 * p + y * r - z * qq),
            0.5 * (w0 * qq + z * p - x * r),
            0.5 * (w0 * r + x * qq - y * p),
        ];
        for k in 0..4 {
            self.q[k] += dq[k] * dt;
        }
        let n = self.q.iter().map(|v| v * v).sum::<f64>().sqrt();
        self.q.iter_mut().for_each(|v| *v /= n);

        // translational: specific force in body = thrust/m along -z (+ drag)
        let drag = self.drag_n_per_mps;
        let vb = {
            // earth->body via conjugate
            let qc = [self.q[0], -self.q[1], -self.q[2], -self.q[3]];
            rotate(&qc, self.vel)
        };
        let f_body = [
            -drag * vb[0] / self.mass_kg,
            -drag * vb[1] / self.mass_kg,
            -total / self.mass_kg - drag * vb[2] / self.mass_kg,
        ];
        let f_earth = rotate(&self.q, f_body);
        let mut acc = [f_earth[0], f_earth[1], f_earth[2] + G];

        let on_ground = self.pos[2] >= 0.0;
        if on_ground && acc[2] >= 0.0 {
            // resting on the floor: no motion, IMU still reads the normal force
            acc = [0.0; 3];
            self.vel = [0.0; 3];
            self.w = [0.0; 3];
            self.pos[2] = 0.0;
        }
        for k in 0..3 {
            self.vel[k] += acc[k] * dt;
            self.pos[k] += self.vel[k] * dt;
        }
        if self.pos[2] > 0.0 {
            self.pos[2] = 0.0;
            self.vel[2] = self.vel[2].min(0.0);
        }

        // IMU specific force = kinematic accel - gravity, in body frame
        let qc = [self.q[0], -self.q[1], -self.q[2], -self.q[3]];
        let sf_body = rotate(&qc, [acc[0], acc[1], acc[2] - G]);

        self.t += dt;
        let mut s = VehicleState {
            timestamp_s: self.t,
            pos_ned_m: self.pos,
            vel_ned_mps: self.vel,
            quat_wxyz: self.q,
            gyro_body_rps: self.w,
            accel_body_mps2: sf_body,
            ..Default::default()
        };
        // downward rangefinder (flat floor), useful for indoor work
        s.rangefinder_m[0] = (-self.pos[2]).max(0.0) as f32;
        s.valid_mask |= ffi::has_rangefinder(0);
        // crude battery: constant voltage, current ~ thrust^1.5
        let tmax = 4.0 * self.max_thrust_per_motor_n;
        s.battery_voltage_v = self.battery_v as f32;
        s.battery_current_a = (60.0 * (total / tmax).powf(1.5)) as f32;
        s.valid_mask |= ffi::HAS_BATTERY;
        Ok(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn at_rest_imu_reads_minus_g() {
        let mut m = SimpleQuad::default();
        let s = m.step(&ServoFrame::default()).unwrap();
        assert!(
            (s.accel_body_mps2[2] + G).abs() < 1e-9,
            "{:?}",
            s.accel_body_mps2
        );
        assert_eq!(s.pos_ned_m, [0.0; 3]);
    }

    #[test]
    fn full_throttle_climbs_level() {
        let mut m = SimpleQuad::default();
        let mut f = ServoFrame::default();
        f.servos_pwm[..4].fill(2000);
        let mut s = VehicleState::default();
        for _ in 0..1200 {
            s = m.step(&f).unwrap();
        }
        assert!(s.pos_ned_m[2] < -1.0, "should climb: {:?}", s.pos_ned_m);
        assert!(
            s.gyro_body_rps.iter().all(|w| w.abs() < 1e-9),
            "symmetric thrust: no rotation"
        );
    }

    #[test]
    fn yaw_sign_matches_ardupilot() {
        // more thrust on CCW motors (1,2) -> positive yaw rate
        let mut m = SimpleQuad::default().at_altitude(10.0);
        let mut f = ServoFrame::default();
        f.servos_pwm[..4].copy_from_slice(&[1600, 1600, 1500, 1500]);
        let s = (0..50).map(|_| m.step(&f).unwrap()).last().unwrap();
        assert!(s.gyro_body_rps[2] > 0.0, "{:?}", s.gyro_body_rps);
    }

    #[test]
    fn roll_sign_matches_ardupilot() {
        // more thrust on left motors (2,3) -> roll right (positive roll rate)
        let mut m = SimpleQuad::default().at_altitude(10.0);
        let mut f = ServoFrame::default();
        f.servos_pwm[..4].copy_from_slice(&[1500, 1600, 1600, 1500]);
        let s = (0..50).map(|_| m.step(&f).unwrap()).last().unwrap();
        assert!(s.gyro_body_rps[0] > 0.0, "{:?}", s.gyro_body_rps);
    }
}
