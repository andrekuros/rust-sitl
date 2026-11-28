//! Higher-fidelity quad model for indoor research vehicles.
//!
//! Over [`crate::models::SimpleQuad`] this adds:
//! * **battery**: series/parallel Li-ion cells (18650 OCV curve), internal
//!   resistance and capacity, so voltage sags under load and with discharge;
//! * **voltage-dependent thrust**: rotor speed scales with pack voltage, so a
//!   sagging pack loses thrust (thrust ∝ V²) — the dominant 18650 effect;
//! * **ESC/motor**: first-order rotor-speed lag, ArduPilot's thrust-expo
//!   command map, momentum-theory power → current;
//! * **ground effect**: Cheeseman–Bennett, `T / (1 - (R/4z)²)`;
//! * **drag**: linear + quadratic, per body axis;
//! * **indoor world**: floor plus axis-aligned boxes (tables, crates). The
//!   true height above the surface underneath is reported to the firmware
//!   (`HAS_HEIGHT_AGL`) so SITL's optical-flow and rangefinder see it.
//!
//! Frames: NED earth, FRD body, quaternion body→NED, as in the C ABI.
#![allow(clippy::needless_range_loop)]

use crate::{ffi, Home, Physics, ServoFrame, VehicleState};

pub const G: f64 = 9.80665;
const RHO: f64 = 1.225; // air density, kg/m³

/// Typical 18650 (e.g. 30Q / VTC6 class) open-circuit voltage vs state of
/// charge, 0..=100 % in 10 % steps.
pub const OCV_18650: [f64; 11] = [
    3.00, 3.45, 3.55, 3.62, 3.68, 3.73, 3.80, 3.88, 3.97, 4.07, 4.20,
];

#[derive(Clone, Debug)]
pub struct Battery {
    pub series: u32,
    pub parallel: u32,
    pub cell_capacity_ah: f64,
    pub cell_resistance_ohm: f64,
    pub ocv_curve: [f64; 11],
    /// state of charge 0..1
    pub soc: f64,
}

impl Battery {
    pub fn li_ion_18650(series: u32, parallel: u32) -> Self {
        Self {
            series,
            parallel,
            cell_capacity_ah: 3.0,
            cell_resistance_ohm: 0.020,
            ocv_curve: OCV_18650,
            soc: 1.0,
        }
    }
    pub fn ocv(&self) -> f64 {
        let x = (self.soc.clamp(0.0, 1.0)) * 10.0;
        let i = (x.floor() as usize).min(9);
        let f = x - i as f64;
        let cell = self.ocv_curve[i] * (1.0 - f) + self.ocv_curve[i + 1] * f;
        cell * self.series as f64
    }
    pub fn resistance(&self) -> f64 {
        self.cell_resistance_ohm * self.series as f64 / self.parallel as f64
    }
    pub fn capacity_ah(&self) -> f64 {
        self.cell_capacity_ah * self.parallel as f64
    }
    /// Terminal voltage and current for an electrical power draw `p_w`.
    /// Solves V = OCV - I·R with I = P/V (takes the high-voltage root).
    pub fn solve(&self, p_w: f64) -> (f64, f64) {
        let (e, r) = (self.ocv(), self.resistance());
        let disc = e * e - 4.0 * r * p_w.max(0.0);
        let v = if disc > 0.0 {
            0.5 * (e + disc.sqrt())
        } else {
            0.5 * e
        }; // collapse: cap at max power
        (v, p_w.max(0.0) / v)
    }
    pub fn drain(&mut self, current_a: f64, dt: f64) {
        self.soc -= current_a * dt / 3600.0 / self.capacity_ah();
        self.soc = self.soc.max(0.0);
    }
}

/// Axis-aligned box in NED metres relative to home (an obstacle / table).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Box3 {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[derive(Clone, Debug, Default)]
pub struct World {
    /// floor at D = 0; boxes stand on it (their `max[2]` is usually 0)
    pub boxes: Vec<Box3>,
}

impl World {
    /// Down-coordinate of the highest surface under (n, e) that is below
    /// `d` (a vehicle at d=-1.5 over a 0.75 m table sees surface d=-0.75).
    pub fn surface_below(&self, n: f64, e: f64, d: f64) -> f64 {
        let mut surf = 0.0f64; // floor
        for b in &self.boxes {
            if n >= b.min[0]
                && n <= b.max[0]
                && e >= b.min[1]
                && e <= b.max[1]
                && b.min[2] >= d - 1e-9
            {
                surf = surf.min(b.min[2]); // top face (more negative = higher)
            }
        }
        surf
    }
}

#[derive(Clone, Debug)]
pub struct QuadParams {
    pub mass_kg: f64,
    pub arm_m: f64,
    pub inertia: [f64; 3],
    pub prop_radius_m: f64,
    /// thrust per motor at full command and reference voltage, N
    pub max_thrust_n: f64,
    pub ref_voltage: f64,
    pub thrust_expo: f64,
    pub spin_min: f64,
    pub spin_max: f64,
    pub motor_tau_s: f64,
    /// yaw reaction torque per newton of thrust, m
    pub yaw_coeff_m: f64,
    /// prop figure of merit × motor/ESC efficiency
    pub efficiency: f64,
    pub avionics_w: f64,
    pub drag_lin: [f64; 3],
    pub drag_quad: [f64; 3],
    pub ground_effect: bool,
    /// rotor plane height above the skids, m (ground-effect distance)
    pub rotor_height_m: f64,
    pub dt_s: f64,
}

impl QuadParams {
    /// ArduPilot's default SITL quad (3 kg, 0.35 m diag, hover 0.39, expo
    /// 0.65) with a 4S pack, so stock ArduCopter parameters fly it.
    pub fn sitl_default() -> Self {
        let mass = 3.0;
        let diag: f64 = 0.35;
        let r2 = (diag * 0.5).powi(2);
        Self {
            mass_kg: mass,
            arm_m: diag * 0.5,
            inertia: [mass * 0.25 * r2, mass * 0.25 * r2, mass * 0.5 * r2],
            prop_radius_m: 0.127,
            max_thrust_n: mass * G / 4.0 / 0.39,
            ref_voltage: 4.0 * 3.85,
            thrust_expo: 0.65,
            spin_min: 0.15,
            spin_max: 0.95,
            motor_tau_s: 0.03,
            yaw_coeff_m: 0.02,
            efficiency: 0.5,
            avionics_w: 3.0,
            drag_lin: [0.3, 0.3, 0.3],
            drag_quad: [0.05, 0.05, 0.1],
            ground_effect: true,
            rotor_height_m: 0.10,
            dt_s: 1.0 / 1200.0,
        }
    }

    /// Small indoor quad: ~600 g, 3-inch props, 2S1P 18650. Needs its own
    /// ArduCopter tuning (see params/indoor_18650.parm).
    pub fn indoor_18650() -> Self {
        let mass = 0.60;
        let diag: f64 = 0.16;
        let r2 = (diag * 0.5).powi(2);
        Self {
            mass_kg: mass,
            arm_m: diag * 0.5,
            inertia: [mass * 0.3 * r2, mass * 0.3 * r2, mass * 0.55 * r2],
            prop_radius_m: 0.038,
            max_thrust_n: mass * G / 4.0 / 0.45,
            ref_voltage: 2.0 * 3.85,
            thrust_expo: 0.6,
            spin_min: 0.12,
            spin_max: 0.95,
            motor_tau_s: 0.02,
            yaw_coeff_m: 0.012,
            efficiency: 0.45,
            avionics_w: 1.5,
            drag_lin: [0.08, 0.08, 0.1],
            drag_quad: [0.02, 0.02, 0.03],
            ground_effect: true,
            rotor_height_m: 0.04,
            dt_s: 1.0 / 1200.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Quad {
    pub p: QuadParams,
    pub battery: Battery,
    pub world: World,
    /// External force on the airframe, NED newtons (wind gusts, a tether,
    /// a payload, contact...). It's an aerodynamic/contact force, so the
    /// accelerometer feels it. Set it between steps; see examples/gust.rs.
    pub ext_force_ned: [f64; 3],
    t: f64,
    pos: [f64; 3],
    vel: [f64; 3],
    q: [f64; 4],
    w: [f64; 3],
    /// normalised rotor speed 0..1 (ω/ω_max at ref voltage)
    rotor: [f64; 4],
    last_v: f64,
    last_i: f64,
}

fn rot(q: &[f64; 4], v: [f64; 3]) -> [f64; 3] {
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
fn conj(q: &[f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

impl Quad {
    pub fn new(p: QuadParams, battery: Battery) -> Self {
        let v0 = battery.ocv();
        Self {
            p,
            battery,
            world: World::default(),
            t: 0.0,
            pos: [0.0; 3],
            vel: [0.0; 3],
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            ext_force_ned: [0.0; 3],
            rotor: [0.0; 4],
            last_v: v0,
            last_i: 0.0,
        }
    }
    pub fn sitl_default() -> Self {
        Self::new(QuadParams::sitl_default(), Battery::li_ion_18650(4, 4))
    }
    pub fn indoor_18650() -> Self {
        Self::new(QuadParams::indoor_18650(), Battery::li_ion_18650(2, 1))
    }
    /// Apply a fitted-parameter file (`key = value`, as written by
    /// scripts/sysid.py). Unknown keys are an error, so typos don't pass.
    pub fn apply_params(&mut self, text: &str) -> Result<(), String> {
        let m = self.p.mass_kg;
        let vref = self.p.ref_voltage;
        for (ln, raw) in text.lines().enumerate() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let (k, v) = line
                .split_once('=')
                .ok_or(format!("line {}: expected key = value", ln + 1))?;
            let v: f64 = v
                .trim()
                .parse()
                .map_err(|_| format!("line {}: bad number", ln + 1))?;
            match k.trim() {
                "pack_resistance_ohm" => {
                    self.battery.cell_resistance_ohm =
                        v * self.battery.parallel as f64 / self.battery.series as f64
                }
                "thrust_expo" => self.p.thrust_expo = v,
                // K = 4 Tmax / (m Vref^2)
                "k_thrust" => self.p.max_thrust_n = v * m * vref * vref / 4.0,
                "drag_lin_z_per_kg" => self.p.drag_lin[2] = v * m,
                "drag_quad_z_per_kg" => self.p.drag_quad[2] = v * m,
                "mass_kg" => self.p.mass_kg = v,
                "motor_tau_s" => self.p.motor_tau_s = v,
                "prop_radius_m" => self.p.prop_radius_m = v,
                other => return Err(format!("line {}: unknown parameter `{other}`", ln + 1)),
            }
        }
        Ok(())
    }

    pub fn with_world(mut self, w: World) -> Self {
        self.world = w;
        self
    }
    pub fn at(mut self, pos_ned: [f64; 3]) -> Self {
        self.pos = pos_ned;
        self
    }
    /// Simulated time of the last step, seconds.
    pub fn time(&self) -> f64 {
        self.t
    }

    pub fn battery_state(&self) -> (f64, f64, f64) {
        (self.last_v, self.last_i, self.battery.soc)
    }

    /// command 0..1 from PWM, ArduPilot's MOT_SPIN_MIN/MAX convention
    fn command(&self, pwm: u16) -> f64 {
        let lo = 1000.0 + self.p.spin_min * 1000.0;
        let hi = 1000.0 + self.p.spin_max * 1000.0;
        if (pwm as f64) < lo {
            0.0
        } else {
            ((pwm as f64 - lo) / (hi - lo)).clamp(0.0, 1.0)
        }
    }

    /// Ground-effect thrust multiplier at rotor-plane height `z` above the
    /// surface. Cheeseman–Bennett is singular at z = R/4; we clamp at R/2
    /// (factor 4/3), roughly where measured multirotor data levels off.
    pub fn ground_effect_factor(&self, z: f64) -> f64 {
        if !self.p.ground_effect {
            return 1.0;
        }
        let r = self.p.prop_radius_m;
        let z = z.max(0.5 * r);
        let k = (r / (4.0 * z)).powi(2); // <= 0.25
        1.0 / (1.0 - k)
    }
}

impl Physics for Quad {
    fn init(&mut self, _home: Home) -> Result<(), String> {
        Ok(())
    }

    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let p = self.p.clone();
        let dt = p.dt_s;
        let vscale = self.last_v / p.ref_voltage; // rotor speed ∝ voltage

        // rotor speed command: thrust ∝ ω², and ArduPilot assumes
        // thrust ∝ (1-e)c + e c²  =>  ω_cmd = sqrt((1-e)c + e c²) · vscale
        let mut thrust = [0.0; 4];
        let surface = self
            .world
            .surface_below(self.pos[0], self.pos[1], self.pos[2]);
        let h_agl = surface - self.pos[2];
        let ge = self.ground_effect_factor(h_agl + p.rotor_height_m);
        let mut p_elec = p.avionics_w;
        for i in 0..4 {
            let c = self.command(input.servos_pwm[i]);
            let w_cmd = ((1.0 - p.thrust_expo) * c + p.thrust_expo * c * c).sqrt() * vscale;
            self.rotor[i] += (w_cmd - self.rotor[i]) * (dt / p.motor_tau_s).min(1.0);
            let t_free = p.max_thrust_n * self.rotor[i] * self.rotor[i];
            thrust[i] = t_free * ge;
            // ideal induced power T^1.5/sqrt(2ρA), divided by efficiency
            let area = std::f64::consts::PI * p.prop_radius_m * p.prop_radius_m;
            p_elec += t_free.powf(1.5) / (2.0 * RHO * area).sqrt() / p.efficiency;
        }
        let (v, i) = self.battery.solve(p_elec);
        self.battery.drain(i, dt);
        self.last_v = v;
        self.last_i = i;

        // torques (quad-X, ArduCopter motor order 1 FR, 2 BL, 3 FL, 4 BR)
        let pos_xy = [[1.0, 1.0], [-1.0, -1.0], [1.0, -1.0], [-1.0, 1.0]];
        let spin = [1.0, 1.0, -1.0, -1.0];
        let a = p.arm_m * std::f64::consts::FRAC_1_SQRT_2;
        let mut tau = [0.0; 3];
        let mut total = 0.0;
        for k in 0..4 {
            tau[0] += -pos_xy[k][1] * a * thrust[k];
            tau[1] += pos_xy[k][0] * a * thrust[k];
            tau[2] += spin[k] * p.yaw_coeff_m * thrust[k];
            total += thrust[k];
        }
        let [ix, iy, iz] = p.inertia;
        let [wx, wy, wz] = self.w;
        let wdot = [
            (tau[0] - (iz - iy) * wy * wz) / ix,
            (tau[1] - (ix - iz) * wx * wz) / iy,
            (tau[2] - (iy - ix) * wx * wy) / iz,
        ];

        // body-frame aerodynamic drag
        let vb = rot(&conj(&self.q), self.vel);
        let mut f_body = [0.0; 3];
        for k in 0..3 {
            f_body[k] = -p.drag_lin[k] * vb[k] - p.drag_quad[k] * vb[k] * vb[k].abs();
        }
        f_body[2] -= total;
        let sf_kin = [
            f_body[0] / p.mass_kg,
            f_body[1] / p.mass_kg,
            f_body[2] / p.mass_kg,
        ];
        let f_e = rot(&self.q, sf_kin);
        let m = p.mass_kg;
        let mut acc = [
            f_e[0] + self.ext_force_ned[0] / m,
            f_e[1] + self.ext_force_ned[1] / m,
            f_e[2] + self.ext_force_ned[2] / m + G,
        ];

        // contact with the surface below (floor or box top)
        let on_surface = self.pos[2] >= surface - 1e-6;
        if on_surface && acc[2] >= 0.0 {
            acc = [0.0; 3];
            self.vel = [0.0; 3];
            self.w = [0.0; 3];
            self.pos[2] = surface;
        } else {
            for k in 0..3 {
                self.w[k] += wdot[k] * dt;
            }
        }

        // attitude
        let [w0, x, y, z] = self.q;
        let [p_, q_, r_] = self.w;
        let dq = [
            0.5 * (-x * p_ - y * q_ - z * r_),
            0.5 * (w0 * p_ + y * r_ - z * q_),
            0.5 * (w0 * q_ + z * p_ - x * r_),
            0.5 * (w0 * r_ + x * q_ - y * p_),
        ];
        for k in 0..4 {
            self.q[k] += dq[k] * dt;
        }
        let n = self.q.iter().map(|v| v * v).sum::<f64>().sqrt();
        self.q.iter_mut().for_each(|v| *v /= n);

        for k in 0..3 {
            self.vel[k] += acc[k] * dt;
            self.pos[k] += self.vel[k] * dt;
        }
        let surface = self
            .world
            .surface_below(self.pos[0], self.pos[1], self.pos[2] - 0.05);
        if self.pos[2] > surface {
            self.pos[2] = surface;
            self.vel[2] = self.vel[2].min(0.0);
        }

        let sf_body = rot(&conj(&self.q), [acc[0], acc[1], acc[2] - G]);
        self.t += dt;

        let h = (surface - self.pos[2]).max(0.0);
        // downward rangefinder: slant range along body z
        let cz = 1.0 - 2.0 * (self.q[1] * self.q[1] + self.q[2] * self.q[2]); // dcm.c.z
        let mut s = VehicleState {
            timestamp_s: self.t,
            pos_ned_m: self.pos,
            vel_ned_mps: self.vel,
            quat_wxyz: self.q,
            gyro_body_rps: self.w,
            accel_body_mps2: sf_body,
            battery_voltage_v: v as f32,
            battery_current_a: i as f32,
            height_agl_m: h as f32,
            ..Default::default()
        };
        s.rangefinder_m[0] = if cz > 0.1 { (h / cz) as f32 } else { f32::NAN };
        let w_max_rpm = 30000.0; // display only
        for k in 0..4 {
            s.rpm[k] = (self.rotor[k] * w_max_rpm) as f32;
        }
        s.valid_mask |=
            ffi::has_rangefinder(0) | ffi::HAS_BATTERY | ffi::HAS_RPM | ffi::HAS_HEIGHT_AGL;
        Ok(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pwm(v: u16) -> ServoFrame {
        let mut f = ServoFrame::default();
        f.servos_pwm[..4].fill(v);
        f
    }

    #[test]
    fn apply_params_round_trip() {
        let mut q = Quad::sitl_default();
        let k_true = 4.0 * q.p.max_thrust_n / (q.p.mass_kg * q.p.ref_voltage.powi(2));
        q.apply_params(&format!(
            "k_thrust = {k_true}\npack_resistance_ohm = 0.05 # x\nthrust_expo=0.5"
        ))
        .unwrap();
        assert!((q.p.max_thrust_n - QuadParams::sitl_default().max_thrust_n).abs() < 1e-9);
        assert!((q.battery.resistance() - 0.05).abs() < 1e-12);
        assert_eq!(q.p.thrust_expo, 0.5);
        assert!(q.apply_params("thrust_exp = 1").is_err());
    }

    #[test]
    fn external_force_moves_and_is_felt() {
        // hovering-ish quad pushed east with 3 N: accelerates east, and the
        // IMU's specific force shows the push (it's not gravity)
        let mut q = Quad::sitl_default().at([0.0, 0.0, -5.0]);
        q.ext_force_ned = [0.0, 3.0, 0.0];
        let mut s = VehicleState::default();
        for _ in 0..600 {
            s = q.step(&pwm(1500)).unwrap();
        }
        assert!(s.vel_ned_mps[1] > 0.3, "{:?}", s.vel_ned_mps);
        assert!(
            s.accel_body_mps2[1] > 0.5,
            "felt by the IMU: {:?}",
            s.accel_body_mps2
        );
    }

    #[test]
    fn ocv_curve_endpoints() {
        let mut b = Battery::li_ion_18650(2, 1);
        assert!((b.ocv() - 8.4).abs() < 1e-9);
        b.soc = 0.0;
        assert!((b.ocv() - 6.0).abs() < 1e-9);
        b.soc = 0.55;
        assert!((b.ocv() - 2.0 * 3.765).abs() < 1e-9);
    }

    #[test]
    fn battery_sags_under_load() {
        let b = Battery::li_ion_18650(2, 1);
        let (v0, _) = b.solve(0.0);
        let (v1, i1) = b.solve(80.0);
        assert!((v0 - 8.4).abs() < 1e-9);
        assert!(v1 < v0 - 0.3, "80 W should sag a 2S1P pack: {v1}");
        assert!((v0 - v1 - i1 * b.resistance()).abs() < 1e-9, "V = OCV - IR");
    }

    #[test]
    fn ground_effect_only_near_surface() {
        let q = Quad::indoor_18650();
        let r = q.p.prop_radius_m;
        assert!(q.ground_effect_factor(0.5 * r) > 1.2);
        assert!(q.ground_effect_factor(0.0).is_finite());
        assert!((q.ground_effect_factor(10.0 * r) - 1.0).abs() < 0.001);
    }

    #[test]
    fn hover_command_near_design_point() {
        // design: hover at 45 % thrust => find PWM that gives ~0 vertical accel
        let mut best = (0u16, f64::MAX);
        for p in (1300..1800).step_by(5) {
            let mut q = Quad::indoor_18650().at([0.0, 0.0, -2.0]);
            let mut s = VehicleState::default();
            for _ in 0..240 {
                s = q.step(&pwm(p)).unwrap();
            }
            let az = s.accel_body_mps2[2] + G; // ~0 at hover (specific force = -g)
            if az.abs() < best.1 {
                best = (p, az.abs());
            }
        }
        assert!(best.1 < 0.3, "no hover found: {best:?}");
        assert!((1450..1700).contains(&best.0), "hover PWM {best:?}");
    }

    #[test]
    fn sagging_pack_loses_thrust() {
        let mut full = Quad::indoor_18650().at([0.0, 0.0, -2.0]);
        let mut low = Quad::indoor_18650().at([0.0, 0.0, -2.0]);
        low.battery.soc = 0.1;
        let (mut a, mut b) = (VehicleState::default(), VehicleState::default());
        for _ in 0..240 {
            a = full.step(&pwm(1600)).unwrap();
            b = low.step(&pwm(1600)).unwrap();
        }
        assert!(b.battery_voltage_v < a.battery_voltage_v - 0.5);
        assert!(
            -b.accel_body_mps2[2] < -a.accel_body_mps2[2],
            "less thrust on a low pack"
        );
    }

    #[test]
    fn table_changes_height_agl_and_is_landable() {
        let world = World {
            boxes: vec![Box3 {
                min: [-0.5, -0.5, -0.75],
                max: [0.5, 0.5, 0.0],
            }],
        };
        let mut q = Quad::indoor_18650().with_world(world).at([0.0, 0.0, -1.5]);
        let s = q.step(&pwm(0)).unwrap();
        assert!((s.height_agl_m - 0.75).abs() < 0.01, "{}", s.height_agl_m);
        assert!(s.valid_mask & ffi::HAS_HEIGHT_AGL != 0);
        // fall onto the table and stop there
        let mut s = s;
        for _ in 0..2400 {
            s = q.step(&pwm(0)).unwrap();
        }
        assert!(
            (s.pos_ned_m[2] + 0.75).abs() < 0.01,
            "rests on table top: {:?}",
            s.pos_ned_m
        );
        assert!((s.accel_body_mps2[2] + G).abs() < 1e-6);
    }
}
