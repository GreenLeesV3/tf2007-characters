//! Kill slow motion (research/notes/fight-live.md): the record at 0x7705e0 (inside the object at
//! 0x7705d0), armed by the kill feedback 0x438660 through 0x50c610 and stepped once per frame by
//! 0x50c640 with the raw frame time. It drives the game clock's frame-rate override 0x718828
//! (dt = 1 / override when > 0, producer 0x4ab260), so the game runs at
//! `raw dt / (1 + strength * e)`: e rises to the cap 0.9 at `rate` (one frame for 10000), holds for
//! `hold` seconds, then decays as 2^(-decay t) until below 0.01, when 0x4f81a0 clears the override.
//! Measured live: a punch kill slows the game to ~0.36 for 0.5 s, back to normal ~1.1 s later.

/// The four values 0x438660 passes to 0x50c610: +0x00 rate, +0x04 decay, +0x08 hold, +0x14 strength.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    pub rate: f32,
    pub decay: f32,
    pub hold: f32,
    pub strength: f32,
}

/// Cap of the rising phase (0x682358) and the end threshold of the decay (0x686c40).
pub const CAP: f32 = f32::from_bits(0x3f66_6666);
pub const END: f32 = f32::from_bits(0x3c23_d70a);

/// Kill feedback 0x438660 (victim category, body flag `+0xa9 & 2`, current impact `A+0x5d8`, strong):
/// EnergonDrone (category 0x11) and bodies without the flag give nothing; MELEENORMAL / MELEECOMBO
/// (21..26) and MELEESLAM (30..32) slow only a strong kill (rate 10000, decay 6, hold 0.5, strength 2);
/// MELEEWEAPON (27..29) always (hold 0, strength 12); other impacts nothing.
pub fn kill_feedback(category: u8, body_flag: bool, impact: u8, strong: bool) -> Option<Params> {
    if category == 0x11 || !body_flag {
        return None;
    }
    let punch = Params { rate: 10000.0, decay: 6.0, hold: 0.5, strength: 2.0 };
    match impact {
        21..=26 | 30..=32 => strong.then_some(punch),
        27..=29 => Some(Params { rate: 10000.0, decay: 6.0, hold: 0.0, strength: 12.0 }),
        _ => None,
    }
}

/// The record's state +0x18 (0 idle, 1 armed, 2 rising, 3 holding, 4 decaying, 5 ending), clock +0x10,
/// hold timer +0x0c, and the override it last wrote (as a game-time scale; 1 = no override).
#[derive(Debug, Clone, Copy)]
pub struct SlowMo {
    pub params: Params,
    pub state: u8,
    pub t: f32,
    pub hold: f32,
    pub scale: f32,
    pub armed: u32,
}

impl Default for SlowMo {
    fn default() -> Self {
        Self { params: Params { rate: 0.0, decay: 0.0, hold: 0.0, strength: 0.0 }, state: 0, t: 0.0, hold: 0.0, scale: 1.0, armed: 0 }
    }
}

impl SlowMo {
    /// 0x50c610: store the parameters and arm (state 1); a running slow motion restarts.
    pub fn arm(&mut self, p: Params) {
        self.params = p;
        self.state = 1;
        self.armed += 1;
    }

    /// 0x50c640 for one frame of raw (unscaled) time; returns the game-time scale for the frame
    /// (the override written now, or the last one when this state writes none).
    pub fn update(&mut self, raw: f32) -> f32 {
        let p = self.params;
        let scale = |e: f32| 1.0 / (1.0 + e * p.strength);
        match self.state {
            1 => {
                self.state = 2;
                self.t = 0.0;
            }
            2 => {
                self.t += raw * p.rate;
                let mut e = 1.0 - 1.0 / 2f32.powf(self.t);
                if e > CAP {
                    e = CAP;
                    self.state = 3;
                    self.hold = p.hold;
                }
                self.scale = scale(e);
            }
            3 => {
                self.scale = scale(CAP);
                self.hold -= raw;
                if self.hold <= 0.0 {
                    self.state = 4;
                    self.t = 0.0;
                }
            }
            4 => {
                self.t += raw * p.decay;
                let e = 1.0 / 2f32.powf(self.t);
                self.scale = scale(e);
                if e < END {
                    self.state = 5;
                }
            }
            5 => {
                // 0x4f81a0: the override is cleared.
                self.scale = 1.0;
                self.state = 0;
            }
            _ => {}
        }
        self.scale
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn punch_kill_profile() {
        let mut s = SlowMo::default();
        let p = kill_feedback(20, true, 22, true).unwrap();
        assert_eq!(kill_feedback(20, true, 22, false), None);
        assert_eq!(kill_feedback(0x11, true, 22, true), None);
        assert_eq!(kill_feedback(20, true, 28, false).unwrap().strength, 12.0);
        s.arm(p);
        let dt = 1.0 / 60.0;
        assert_eq!(s.update(dt), 1.0); // armed -> rising, no override yet
        let held = s.update(dt);
        assert!((held - 1.0 / 2.8).abs() < 1e-6, "{held}");
        assert_eq!(s.state, 3);
        // 0.5 s hold, then the decay (e = 2^(-6t)) ends below 0.01: ~1.1 s.
        let mut frames = 1;
        while s.state != 0 && frames < 1000 {
            s.update(dt);
            frames += 1;
        }
        let secs = frames as f32 * dt;
        assert!((1.55..1.75).contains(&secs), "{secs}");
        assert_eq!(s.scale, 1.0);
    }
}
