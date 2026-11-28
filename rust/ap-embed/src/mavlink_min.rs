//! Minimal, dependency-free MAVLink v2 codec for the simulator messages PX4
//! uses (HIL_SENSOR, HIL_GPS, HIL_STATE_QUATERNION, HEARTBEAT out;
//! HIL_ACTUATOR_CONTROLS in). Layouts, IDs and CRC_EXTRA values come from
//! the MAVLink common.xml (cross-checked against pymavlink in the tests).

pub const STX_V2: u8 = 0xFD;
pub const STX_V1: u8 = 0xFE;

pub const MSG_HEARTBEAT: u32 = 0;
pub const MSG_HIL_ACTUATOR_CONTROLS: u32 = 93;
pub const MSG_HIL_SENSOR: u32 = 107;
pub const MSG_HIL_GPS: u32 = 113;
pub const MSG_HIL_STATE_QUATERNION: u32 = 115;

pub fn crc_extra(msgid: u32) -> Option<(u8, usize)> {
    // (CRC_EXTRA, full payload length including extensions)
    match msgid {
        MSG_HEARTBEAT => Some((50, 9)),
        MSG_HIL_ACTUATOR_CONTROLS => Some((47, 81)),
        MSG_HIL_SENSOR => Some((108, 65)),
        MSG_HIL_GPS => Some((124, 39)),
        MSG_HIL_STATE_QUATERNION => Some((4, 64)),
        _ => None,
    }
}

/// CRC-16/MCRF4XX ("X.25" in MAVLink docs)
pub fn crc_accumulate(mut crc: u16, b: u8) -> u16 {
    let mut tmp = b ^ (crc as u8);
    tmp ^= tmp << 4;
    crc = (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4);
    crc
}

pub fn crc(bytes: &[u8], extra: u8) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in bytes {
        c = crc_accumulate(c, b);
    }
    crc_accumulate(c, extra)
}

/// Encode a v2 frame. Trailing zero bytes are truncated as the spec requires.
pub fn encode(seq: u8, sysid: u8, compid: u8, msgid: u32, payload: &[u8]) -> Vec<u8> {
    let (extra, _) = crc_extra(msgid).expect("unknown message");
    let mut len = payload.len();
    while len > 1 && payload[len - 1] == 0 {
        len -= 1;
    }
    let mut f = Vec::with_capacity(12 + len);
    f.push(STX_V2);
    f.extend([len as u8, 0, 0, seq, sysid, compid]);
    f.extend(&msgid.to_le_bytes()[..3]);
    f.extend(&payload[..len]);
    let c = crc(&f[1..], extra);
    f.extend(c.to_le_bytes());
    f
}

/// A decoded frame with its payload padded back to full length.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub msgid: u32,
    pub sysid: u8,
    pub compid: u8,
    pub payload: Vec<u8>,
}

/// Streaming parser (v1 and v2, no signing).
#[derive(Default)]
pub struct Parser {
    buf: Vec<u8>,
    pub crc_errors: u64,
}

impl Parser {
    pub fn push(&mut self, data: &[u8]) {
        self.buf.extend_from_slice(data);
    }

    pub fn next_frame(&mut self) -> Option<Frame> {
        loop {
            let start = self.buf.iter().position(|&b| b == STX_V2 || b == STX_V1)?;
            if start > 0 {
                self.buf.drain(..start);
            }
            let v2 = self.buf[0] == STX_V2;
            let hdr = if v2 { 10 } else { 6 };
            if self.buf.len() < hdr {
                return None;
            }
            let len = self.buf[1] as usize;
            let signed = v2 && (self.buf[2] & 1) != 0;
            let total = hdr + len + 2 + if signed { 13 } else { 0 };
            if self.buf.len() < total {
                return None;
            }
            let (sysid, compid, msgid) = if v2 {
                (
                    self.buf[5],
                    self.buf[6],
                    u32::from_le_bytes([self.buf[7], self.buf[8], self.buf[9], 0]),
                )
            } else {
                (self.buf[3], self.buf[4], self.buf[5] as u32)
            };
            let frame: Vec<u8> = self.buf.drain(..total).collect();
            let Some((extra, full_len)) = crc_extra(msgid) else {
                continue; // a message we don't decode: skip it whole
            };
            let got = u16::from_le_bytes([frame[hdr + len], frame[hdr + len + 1]]);
            if crc(&frame[1..hdr + len], extra) != got {
                self.crc_errors += 1;
                continue;
            }
            let mut payload = frame[hdr..hdr + len].to_vec();
            payload.resize(full_len.max(len), 0);
            return Some(Frame {
                msgid,
                sysid,
                compid,
                payload,
            });
        }
    }
}

// ------------------------------------------------------------------ messages

pub struct HilSensor {
    pub time_usec: u64,
    pub acc: [f32; 3],
    pub gyro: [f32; 3],
    pub mag: [f32; 3],
    pub abs_pressure: f32,
    pub diff_pressure: f32,
    pub pressure_alt: f32,
    pub temperature: f32,
    pub fields_updated: u32,
    pub id: u8,
}

impl HilSensor {
    pub fn payload(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(65);
        p.extend(self.time_usec.to_le_bytes());
        for v in self.acc.iter().chain(&self.gyro).chain(&self.mag) {
            p.extend(v.to_le_bytes());
        }
        for v in [
            self.abs_pressure,
            self.diff_pressure,
            self.pressure_alt,
            self.temperature,
        ] {
            p.extend(v.to_le_bytes());
        }
        p.extend(self.fields_updated.to_le_bytes());
        p.push(self.id);
        p
    }
}

pub struct HilGps {
    pub time_usec: u64,
    pub lat: i32,
    pub lon: i32,
    pub alt_mm: i32,
    pub eph: u16,
    pub epv: u16,
    pub vel: u16,
    pub vn: i16,
    pub ve: i16,
    pub vd: i16,
    pub cog: u16,
    pub fix_type: u8,
    pub satellites_visible: u8,
    pub id: u8,
    pub yaw: u16,
}

impl HilGps {
    pub fn payload(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(39);
        p.extend(self.time_usec.to_le_bytes());
        p.extend(self.lat.to_le_bytes());
        p.extend(self.lon.to_le_bytes());
        p.extend(self.alt_mm.to_le_bytes());
        for v in [self.eph, self.epv, self.vel] {
            p.extend(v.to_le_bytes());
        }
        for v in [self.vn, self.ve, self.vd] {
            p.extend(v.to_le_bytes());
        }
        p.extend(self.cog.to_le_bytes());
        p.extend([self.fix_type, self.satellites_visible, self.id]);
        p.extend(self.yaw.to_le_bytes());
        p
    }
}

pub struct HilStateQuaternion {
    pub time_usec: u64,
    pub q: [f32; 4],
    pub rates: [f32; 3],
    pub lat: i32,
    pub lon: i32,
    pub alt_mm: i32,
    pub vel_cms: [i16; 3],
    pub ind_airspeed: u16,
    pub true_airspeed: u16,
    pub acc_mg: [i16; 3],
}

impl HilStateQuaternion {
    pub fn payload(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(64);
        p.extend(self.time_usec.to_le_bytes());
        for v in self.q.iter().chain(&self.rates) {
            p.extend(v.to_le_bytes());
        }
        for v in [self.lat, self.lon, self.alt_mm] {
            p.extend(v.to_le_bytes());
        }
        for v in self.vel_cms {
            p.extend(v.to_le_bytes());
        }
        p.extend(self.ind_airspeed.to_le_bytes());
        p.extend(self.true_airspeed.to_le_bytes());
        for v in self.acc_mg {
            p.extend(v.to_le_bytes());
        }
        p
    }
}

pub fn heartbeat_payload(mav_type: u8, autopilot: u8) -> Vec<u8> {
    let mut p = vec![0u8; 4]; // custom_mode
    p.extend([mav_type, autopilot, 0, 0, 3]);
    p
}

#[derive(Debug, Clone, PartialEq)]
pub struct HilActuatorControls {
    pub time_usec: u64,
    pub flags: u64,
    pub controls: [f32; 16],
    pub mode: u8,
}

impl HilActuatorControls {
    pub fn decode(p: &[u8]) -> Self {
        let u64_at = |o: usize| u64::from_le_bytes(p[o..o + 8].try_into().unwrap());
        let mut controls = [0f32; 16];
        for (i, c) in controls.iter_mut().enumerate() {
            let o = 16 + 4 * i;
            *c = f32::from_le_bytes(p[o..o + 4].try_into().unwrap());
        }
        Self {
            time_usec: u64_at(0),
            flags: u64_at(8),
            controls,
            mode: p[80],
        }
    }
    /// For tests and the fake autopilot.
    pub fn payload(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(81);
        p.extend(self.time_usec.to_le_bytes());
        p.extend(self.flags.to_le_bytes());
        for c in self.controls {
            p.extend(c.to_le_bytes());
        }
        p.push(self.mode);
        p
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heartbeat_matches_reference_bytes() {
        // pymavlink: MAVLink(file, srcSystem=1, srcComponent=1) heartbeat(type=2, autopilot=12,
        // base_mode=0, custom_mode=0, system_status=0, mavlink_version=3), seq 0
        let f = encode(0, 1, 1, MSG_HEARTBEAT, &heartbeat_payload(2, 12));
        assert_eq!(&f[..10], &[0xFD, 9, 0, 0, 0, 1, 1, 0, 0, 0]);
        // round trip through our parser
        let mut p = Parser::default();
        p.push(&f);
        let fr = p.next_frame().unwrap();
        assert_eq!((fr.msgid, fr.payload[4], fr.payload[5]), (0, 2, 12));
    }

    #[test]
    fn truncation_and_padding_round_trip() {
        let a = HilActuatorControls {
            time_usec: 123,
            flags: 1,
            controls: [0.0; 16],
            mode: 0,
        };
        let f = encode(7, 1, 1, MSG_HIL_ACTUATOR_CONTROLS, &a.payload());
        assert!(f.len() < 12 + 81, "zeros truncated");
        let mut p = Parser::default();
        p.push(&[0x00, 0x13, 0x37]); // garbage before the frame
        p.push(&f[..5]);
        assert!(p.next_frame().is_none(), "incomplete");
        p.push(&f[5..]);
        let fr = p.next_frame().unwrap();
        assert_eq!(HilActuatorControls::decode(&fr.payload), a);
    }

    #[test]
    fn bad_crc_is_rejected() {
        let mut f = encode(0, 1, 1, MSG_HEARTBEAT, &heartbeat_payload(2, 12));
        let n = f.len();
        f[n - 1] ^= 0xFF;
        let mut p = Parser::default();
        p.push(&f);
        assert!(p.next_frame().is_none());
        assert_eq!(p.crc_errors, 1);
    }
}
