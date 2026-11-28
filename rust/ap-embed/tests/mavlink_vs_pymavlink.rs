//! Our MAVLink encoder must produce exactly the bytes pymavlink produces for
//! the same messages (tests/pymavlink_ref.bin, generated with pymavlink 2.4,
//! see the PX4 section of the README for the generating snippet).
use ap_embed::mavlink_min::*;

#[test]
fn byte_identical_to_pymavlink() {
    let reference = include_bytes!("pymavlink_ref.bin");
    let mut ours = Vec::new();
    ours.extend(encode(0, 1, 1, MSG_HEARTBEAT, &heartbeat_payload(2, 12)));
    let s = HilSensor {
        time_usec: 1234567,
        acc: [0.1, -0.2, -9.8],
        gyro: [0.01, 0.02, 0.03],
        mag: [0.21, 0.0, 0.43],
        abs_pressure: 1013.2,
        diff_pressure: 0.0,
        pressure_alt: 488.0,
        temperature: 25.0,
        fields_updated: 0x1FFF,
        id: 0,
    };
    ours.extend(encode(1, 1, 1, MSG_HIL_SENSOR, &s.payload()));
    let g = HilGps {
        time_usec: 1234567,
        lat: 473977420,
        lon: 85455940,
        alt_mm: 488000,
        eph: 30,
        epv: 30,
        vel: 12,
        vn: 10,
        ve: -5,
        vd: 1,
        cog: 9000,
        fix_type: 3,
        satellites_visible: 10,
        id: 0,
        yaw: 0,
    };
    ours.extend(encode(2, 1, 1, MSG_HIL_GPS, &g.payload()));
    assert_eq!(ours.len(), reference.len(), "length");
    assert_eq!(&ours[..], &reference[..]);
}
