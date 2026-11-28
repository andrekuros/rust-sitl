//! `HitlLink`: the PC side of hardware-in-the-loop. A flight controller
//! running ArduPilot with the `EmbedSerial` backend (Simulation-on-Hardware)
//! sends its motor outputs over USB/UART every physics frame; we step the
//! physics and answer with the vehicle state. Same structs as the in-process
//! C ABI, framed (see SIM_EmbedSerial.h):
//!
//! `0xA5 0x5A type seq len_lo len_hi payload crc_lo crc_hi`
//! (type 1 = servo frame FC→PC, 2 = vehicle state PC→FC, CRC = MAVLink x25)
//!
//! Timing: the FC's clock is real on hardware, so each frame's physics step
//! covers the firmware time elapsed since the previous frame (sub-stepped at
//! the model's dt). In SITL the clock follows our timestamps, so this
//! degenerates to one step per frame — lockstep — which is how it is tested.

use crate::mavlink_min::crc_accumulate;
use crate::{Home, Physics, ServoFrame, VehicleState};
use std::io::{self, Read, Write};

pub const TYPE_SERVO: u8 = 1;
pub const TYPE_STATE: u8 = 2;
const MAGIC: [u8; 2] = [0xA5, 0x5A];

fn crc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xFFFF, |c, &b| crc_accumulate(c, b))
}

fn as_bytes<T: Copy>(v: &T) -> &[u8] {
    // ap_embed structs are #[repr(C)] POD mirrored from the C header
    unsafe { std::slice::from_raw_parts(v as *const T as *const u8, std::mem::size_of::<T>()) }
}

pub fn encode(kind: u8, seq: u8, payload: &[u8]) -> Vec<u8> {
    let len = payload.len() as u16;
    let mut f = Vec::with_capacity(8 + payload.len());
    f.extend(MAGIC);
    f.extend([kind, seq]);
    f.extend(len.to_le_bytes());
    f.extend(payload);
    let c = crc(&f[2..]);
    f.extend(c.to_le_bytes());
    f
}

/// Streaming decoder for servo frames.
#[derive(Default)]
pub struct Decoder {
    buf: Vec<u8>,
    pub crc_errors: u64,
}

impl Decoder {
    pub fn push(&mut self, d: &[u8]) {
        self.buf.extend_from_slice(d);
    }
    /// Next (seq, servo frame).
    pub fn next_frame(&mut self) -> Option<(u8, ServoFrame)> {
        let want = std::mem::size_of::<ServoFrame>();
        loop {
            let i = self.buf.windows(2).position(|w| w == MAGIC)?;
            self.buf.drain(..i);
            if self.buf.len() < 6 {
                return None;
            }
            let len = u16::from_le_bytes([self.buf[4], self.buf[5]]) as usize;
            if self.buf[2] != TYPE_SERVO || len != want {
                self.buf.drain(..2); // not a servo frame of our ABI: resync
                continue;
            }
            if self.buf.len() < 6 + len + 2 {
                return None;
            }
            let frame: Vec<u8> = self.buf.drain(..6 + len + 2).collect();
            let got = u16::from_le_bytes([frame[6 + len], frame[7 + len]]);
            if crc(&frame[2..6 + len]) != got {
                self.crc_errors += 1;
                continue;
            }
            let mut sf = ServoFrame::default();
            unsafe {
                std::ptr::copy_nonoverlapping(
                    frame[6..].as_ptr(),
                    &mut sf as *mut ServoFrame as *mut u8,
                    want,
                );
            }
            return Some((frame[3], sf));
        }
    }
}

pub struct HitlLink<S: Read + Write> {
    io: S,
    dec: Decoder,
    last_fw_us: Option<u64>,
    /// a 0-byte read is a timeout (Windows COM ports), not end of stream
    zero_read_is_timeout: bool,
    pub frames: u64,
    pub max_substeps: u32,
}

impl<S: Read + Write> HitlLink<S> {
    /// For streams where a 0-byte read means the peer closed (TCP, Unix serial).
    pub fn new(io: S) -> Self {
        Self {
            io,
            dec: Decoder::default(),
            last_fw_us: None,
            zero_read_is_timeout: false,
            frames: 0,
            max_substeps: 0,
        }
    }

    /// For Windows COM ports, whose reads return 0 bytes on timeout.
    pub fn new_serial(io: S) -> Self {
        Self {
            zero_read_is_timeout: cfg!(windows),
            ..Self::new(io)
        }
    }

    /// Serve until the stream closes. `model_dt` is the physics model's
    /// fixed step; `on_state` sees each answered state.
    pub fn run<P: Physics + ?Sized>(
        &mut self,
        physics: &mut P,
        model_dt: f64,
        mut on_state: impl FnMut(&VehicleState, &ServoFrame),
    ) -> io::Result<()> {
        physics
            .init(Home {
                lat_deg: f64::NAN,
                lng_deg: f64::NAN,
                alt_m: f32::NAN,
                yaw_deg: 0.0,
            })
            .map_err(io::Error::other)?;
        let mut buf = [0u8; 4096];
        loop {
            while let Some((seq, frame)) = self.dec.next_frame() {
                let n = match self.last_fw_us {
                    None => 1,
                    Some(prev) => {
                        let dt = frame.firmware_time_us.saturating_sub(prev) as f64 * 1e-6;
                        ((dt / model_dt).round() as u32).clamp(1, 200) // cap at 200 substeps
                    }
                };
                self.last_fw_us = Some(frame.firmware_time_us);
                self.max_substeps = self.max_substeps.max(n);
                let mut state = VehicleState::default();
                for _ in 0..n {
                    state = physics.step(&frame).map_err(io::Error::other)?;
                }
                self.io
                    .write_all(&encode(TYPE_STATE, seq, as_bytes(&state)))?;
                self.io.flush()?;
                self.frames += 1;
                on_state(&state, &frame);
            }
            let k = match self.io.read(&mut buf) {
                Ok(0) if self.zero_read_is_timeout => continue,
                Ok(0) => return Ok(()),
                Ok(k) => k,
                Err(e) if e.kind() == io::ErrorKind::TimedOut && self.zero_read_is_timeout => {
                    continue
                }
                Err(e) => return Err(e),
            };
            self.dec.push(&buf[..k]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn struct_sizes_match_the_c_header() {
        // checked against `sizeof` in C on x86-64 and ARMv7/ARMv8 EABI
        // (same alignment rules for these types); see tests/abi_layout.rs
        assert_eq!(std::mem::size_of::<ServoFrame>(), 88);
        assert_eq!(
            std::mem::size_of::<VehicleState>(),
            std::mem::size_of::<crate::ffi::ApVehicleState>()
        );
    }

    #[test]
    fn decoder_round_trip_and_resync() {
        let mut sf = ServoFrame {
            firmware_time_us: 42,
            ..Default::default()
        };
        sf.servos_pwm[2] = 1500;
        let f = encode(TYPE_SERVO, 9, as_bytes(&sf));
        let mut d = Decoder::default();
        d.push(&[0x00, 0xA5, 0x01, 0xA5]); // junk incl. a false magic
        d.push(&f[..7]);
        assert!(d.next_frame().is_none());
        d.push(&f[7..]);
        let (seq, got) = d.next_frame().unwrap();
        assert_eq!(
            (seq, got.firmware_time_us, got.servos_pwm[2]),
            (9, 42, 1500)
        );
        // corrupted CRC is dropped
        let mut bad = f.clone();
        let n = bad.len();
        bad[n - 1] ^= 0xFF;
        d.push(&bad);
        assert!(d.next_frame().is_none());
        assert_eq!(d.crc_errors, 1);
    }
}
