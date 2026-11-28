//! SITL turns on floating-point exception traps for the whole process
//! (FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW), so host physics that would
//! quietly produce inf/NaN in plain Rust *aborts the firmware*. Run every
//! model under the same traps. A failure shows up as SIGFPE in this test.
#![cfg(all(target_os = "linux", target_env = "gnu"))]

use ap_embed::{
    models::SimpleQuad,
    quad::{Box3, Quad, World},
    Physics, ServoFrame,
};

extern "C" {
    fn feenableexcept(excepts: i32) -> i32;
}
const FE_INVALID: i32 = 0x01;
const FE_DIVBYZERO: i32 = 0x04;
const FE_OVERFLOW: i32 = 0x08;

fn exercise(p: &mut dyn Physics) {
    let mut f = ServoFrame::default();
    // ground idle, spin-up, full power, cut, spin-min edges, asymmetric
    for (pwm, n) in [
        (0u16, 600),
        (1000, 600),
        (1150, 600),
        (1500, 1200),
        (2000, 2400),
        (1000, 4800),
        (1200, 600),
    ] {
        f.servos_pwm[..4].fill(pwm);
        for _ in 0..n {
            p.step(&f).unwrap();
        }
    }
    f.servos_pwm[..4].copy_from_slice(&[2000, 1000, 2000, 1000]);
    for _ in 0..1200 {
        p.step(&f).unwrap();
    }
}

#[test]
fn models_are_fpe_clean() {
    unsafe { feenableexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW) };
    exercise(&mut SimpleQuad::default());
    exercise(&mut Quad::sitl_default());
    exercise(&mut Quad::indoor_18650());
    let world = World {
        boxes: vec![Box3 {
            min: [-0.5, -0.5, -0.75],
            max: [0.5, 0.5, 0.0],
        }],
    };
    exercise(&mut Quad::indoor_18650().with_world(world).at([0.0, 0.0, -1.0]));
    let mut flat = Quad::indoor_18650();
    flat.battery.soc = 0.0; // empty pack
    exercise(&mut flat);
}
