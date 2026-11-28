//! Deterministic scripted scenarios: RC input driven from sim time.
//!
//! A ground station sends commands at wall-clock times, so two runs never
//! see them at the same simulated instant. A [`Scenario`] instead feeds the
//! firmware's RC receiver (C ABI v2, `HAS_RC`) from a timeline keyed on
//! physics time, so a whole flight — arming, mode changes, stick inputs —
//! replays bit-for-bit.
//!
//! Timeline text format (one event per line, `#` comments):
//! ```text
//! # t_s   channel   pwm
//! 60.0    arm       1900     # names: roll pitch throttle yaw mode arm, or 1..16
//! 62.0    throttle  1800
//! ```

use crate::{ffi, Home, Physics, ServoFrame, VehicleState};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcEvent {
    pub t_s: f64,
    /// 0-based channel index
    pub ch: usize,
    pub pwm: u16,
}

/// Channel names used in timelines, matching ArduCopter defaults
/// (AETR on 1-4, flight mode on 5, our arm switch on 7 — see params/scenario.parm).
pub fn channel_index(name: &str) -> Option<usize> {
    match name {
        "roll" => Some(0),
        "pitch" => Some(1),
        "throttle" => Some(2),
        "yaw" => Some(3),
        "mode" => Some(4),
        "arm" => Some(6),
        n => n
            .parse::<usize>()
            .ok()
            .filter(|c| (1..=ffi::MAX_RC).contains(c))
            .map(|c| c - 1),
    }
}

pub fn parse_timeline(text: &str) -> Result<Vec<RcEvent>, String> {
    let mut ev = Vec::new();
    for (ln, raw) in text.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.len() != 3 {
            return Err(format!("line {}: expected `t channel pwm`", ln + 1));
        }
        let t_s: f64 = f[0]
            .parse()
            .map_err(|_| format!("line {}: bad time", ln + 1))?;
        let ch = channel_index(f[1])
            .ok_or_else(|| format!("line {}: unknown channel {}", ln + 1, f[1]))?;
        let pwm: u16 = f[2]
            .parse()
            .map_err(|_| format!("line {}: bad pwm", ln + 1))?;
        if !(800..=2200).contains(&pwm) {
            return Err(format!("line {}: pwm {pwm} out of range", ln + 1));
        }
        ev.push(RcEvent { t_s, ch, pwm });
    }
    ev.sort_by(|a, b| a.t_s.total_cmp(&b.t_s)); // stable: same-time events keep file order
    Ok(ev)
}

/// Physics wrapper that adds scripted RC input to every state it returns.
pub struct Scenario<P> {
    pub inner: P,
    events: Vec<RcEvent>,
    next: usize,
    rc: [u16; ffi::MAX_RC],
    channels: usize,
}

impl<P> Scenario<P> {
    pub fn new(inner: P, events: Vec<RcEvent>) -> Self {
        let mut rc = [1500u16; ffi::MAX_RC];
        rc[2] = 1000; // throttle low
        rc[4] = 1000; // mode slot 1
        rc[6] = 1000; // arm switch off
        Self {
            inner,
            events,
            next: 0,
            rc,
            channels: 8,
        }
    }
    pub fn rc(&self) -> &[u16] {
        &self.rc[..self.channels]
    }
    pub fn finished(&self) -> bool {
        self.next >= self.events.len()
    }
}

impl<P: Physics> Physics for Scenario<P> {
    fn init(&mut self, home: Home) -> Result<(), String> {
        self.inner.init(home)
    }
    fn step(&mut self, input: &ServoFrame) -> Result<VehicleState, String> {
        let mut s = self.inner.step(input)?;
        while self.next < self.events.len() && self.events[self.next].t_s <= s.timestamp_s {
            let e = self.events[self.next];
            self.rc[e.ch] = e.pwm;
            self.channels = self.channels.max(e.ch + 1);
            self.next += 1;
        }
        s.rc_pwm[..self.channels].copy_from_slice(&self.rc[..self.channels]);
        s.valid_mask |= ffi::HAS_RC;
        Ok(s)
    }
    fn on_exit(&mut self, code: i32) {
        self.inner.on_exit(code)
    }
}

/// The reference "hop" used for determinism and sysid runs: arm in
/// ALT_HOLD, climb, hold, roll and pitch doublets, throttle steps, LAND.
pub const HOP_TIMELINE: &str = "\
# t_s  channel  pwm      ALT_HOLD on mode slot 1, LAND on slot 6 (params/scenario.parm)
60.0   arm       1900    # RC7 = arm/disarm switch
62.0   throttle  1850    # climb
66.0   throttle  1500    # hold (mid-stick)
70.0   roll      1700    # roll doublet
70.6   roll      1300
71.2   roll      1500
75.0   pitch     1300    # pitch doublet
75.6   pitch     1700
76.2   pitch     1500
80.0   throttle  1800    # throttle steps excite thrust/voltage for sysid
82.0   throttle  1250
84.0   throttle  1700
86.0   throttle  1300
88.0   throttle  1500
92.0   yaw       1800    # yaw step
94.0   yaw       1500
98.0   mode      1900    # LAND
";

/// System-identification manoeuvre: fast climbs and descents (needs
/// params/sysid.parm for 5 m/s climb rate) so vertical drag becomes
/// observable, plus throttle steps across the whole range for the thrust
/// curve and battery sag.
pub const SYSID_TIMELINE: &str = "\
60.0   arm       1900
62.0   throttle  2000    # climb at PILOT_SPEED_UP (5 m/s)
67.0   throttle  1500
70.0   throttle  1000    # descend at PILOT_SPEED_DN (4 m/s)
74.0   throttle  1500
77.0   throttle  2000
81.0   throttle  1500
84.0   throttle  1000
88.0   throttle  1500
90.0   throttle  1800    # medium steps
92.0   throttle  1200
94.0   throttle  1750
96.0   throttle  1250
98.0   throttle  1500
100.0  roll      1750    # attitude doublets (for later inertia/rate fits)
100.5  roll      1250
101.0  roll      1500
103.0  pitch     1250
103.5  pitch     1750
104.0  pitch     1500
108.0  mode      1900    # LAND
";

/// GPS-denied indoor test (params/indoor_flow.parm): take off in ALT_HOLD,
/// switch to LOITER on optical flow, nudge right and forward, then let go —
/// with working flow the vehicle stops and holds position.
pub const FLOW_LOITER_TIMELINE: &str = "\
60.0   arm       1900
62.0   throttle  1850    # climb to ~2 m (below 1 m ArduCopter de-weights baro
65.0   throttle  1500    #  for ground effect, so don't loiter that low)
67.0   mode      1300    # LOITER (slot 2)
70.0   roll      1700    # move right
72.0   roll      1500    # release: should brake and hold
78.0   pitch     1300    # move forward
80.0   pitch     1500    # release
92.0   mode      1900    # LAND
";

#[cfg(test)]
mod tests {
    use super::*;
    use crate::models::SimpleQuad;

    #[test]
    fn parses_names_numbers_and_comments() {
        let ev = parse_timeline("# hi\n 2.0 throttle 1800\n1.0 arm 1900 # x\n3 12 1200\n").unwrap();
        assert_eq!(
            ev[0],
            RcEvent {
                t_s: 1.0,
                ch: 6,
                pwm: 1900
            }
        );
        assert_eq!(ev[1].ch, 2);
        assert_eq!(
            ev[2],
            RcEvent {
                t_s: 3.0,
                ch: 11,
                pwm: 1200
            }
        );
        assert!(parse_timeline("1 nope 1500").is_err());
        assert!(parse_timeline("1 roll 3000").is_err());
        assert!(parse_timeline(HOP_TIMELINE).unwrap().len() > 10);
        assert!(parse_timeline(SYSID_TIMELINE).unwrap().len() > 15);
        assert_eq!(parse_timeline(FLOW_LOITER_TIMELINE).unwrap()[3].pwm, 1300);
    }

    #[test]
    fn applies_events_at_sim_time() {
        let ev = parse_timeline("0.01 throttle 1700\n0.02 arm 1900").unwrap();
        let mut sc = Scenario::new(SimpleQuad::default(), ev);
        let f = ServoFrame::default();
        let s0 = sc.step(&f).unwrap(); // t = 1/1200
        assert_eq!(s0.rc_pwm[2], 1000);
        assert!(s0.valid_mask & ffi::HAS_RC != 0);
        let mut last = s0;
        for _ in 0..30 {
            last = sc.step(&f).unwrap();
        }
        assert_eq!((last.rc_pwm[2], last.rc_pwm[6]), (1700, 1900));
        assert!(sc.finished());
    }
}
