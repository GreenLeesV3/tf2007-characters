//! Camera shake block `G+0x98` (research camera-shake.md): eight sine channels with a cubic fade,
//! summed into a pitch and a roll of the rendered view (after the rig, its collision and the aim
//! ray, so aiming never sees it), and the trigger front ends the game uses.
use glam::Vec3;

/// One channel (0x1c bytes): elapsed t, duration, amplitude and frequency in 16-bit angle units,
/// this frame's output, the 16-bit phase and the axis (pitch or roll).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Channel {
    pub t: f32,
    pub dur: f32,
    pub amp: f32,
    pub freq: f32,
    pub out: f32,
    pub phase: u16,
    pub roll: bool,
}

impl Default for Channel {
    /// The constructor 0x4ac3a0 leaves every channel finished (t = dur = 100).
    fn default() -> Self {
        Self { t: 100.0, dur: 100.0, amp: 0.0, freq: 0.0, out: 0.0, phase: 0, roll: false }
    }
}

/// The block. Scales: `floor` +0xe4 (FLOORIMPACT events), `spare` +0xe8 (no reader), `world` +0xec
/// (explosions and scripted world events), `own` +0xf0 (the player's impacts), `others` +0xf4 (other
/// actors' impacts). The shipped values are the constructor's (no saved option).
#[derive(Debug, Clone, PartialEq)]
pub struct CameraShake {
    pub channels: [Channel; 8],
    pub roll_sign: f32,
    pub floor: f32,
    pub spare: f32,
    pub world: f32,
    pub own: f32,
    pub others: f32,
    /// Channels added (diagnostics).
    pub added: u32,
}

impl Default for CameraShake {
    fn default() -> Self {
        Self { channels: [Channel::default(); 8], roll_sign: 1.0, floor: 1.0, spare: 0.25, world: 1.0, own: 1.0, others: 1.0, added: 0 }
    }
}

/// Uniform draw in [lo, hi) from a host RNG value r in [0, 1) (0x4abf10).
fn uniform(lo: f32, hi: f32, r: f32) -> f32 {
    lo + r * (hi - lo)
}

impl CameraShake {
    /// 0x402c60: take the first finished channel, else the one closest to completion (strictly
    /// smallest remaining fraction, ties to the lower index); freq = (10000 + 90000 y) U and then
    /// amp = (1 - 201 x) U, U from (0.9, 1.1) for pitch and (0.75, 1.25) for roll, in that RNG order.
    pub fn add_channel(&mut self, dur: f32, x: f32, y: f32, roll: bool, rng: &mut impl FnMut() -> f32) {
        let mut best = (2.0f32, None);
        for (i, c) in self.channels.iter().enumerate() {
            let rem = 1.0 - (c.t / c.dur).clamp(0.0, 1.0);
            if rem < best.0 {
                best = (rem, Some(i));
                if rem <= 0.0 {
                    break;
                }
            }
        }
        let Some(i) = best.1 else { return };
        let (lo, hi) = if roll { (0.75, 1.25) } else { (0.9, 1.1) };
        let freq = (10000.0 + 90000.0 * y) * uniform(lo, hi, rng());
        let amp = (1.0 - 201.0 * x) * uniform(lo, hi, rng());
        self.channels[i] = Channel { t: 0.0, dur, amp, freq, out: 0.0, phase: 0, roll };
        self.added += 1;
    }

    /// 0x402d20 (time, amp, freq, roll weight): pitch (1.5 t, 1.5 a, 2.5 f); with w > 0 also roll
    /// (2 t w, 8 a sign w, 0.5 f w); the roll sign always flips.
    pub fn add(&mut self, time: f32, amp: f32, freq: f32, roll: f32, rng: &mut impl FnMut() -> f32) {
        self.add_channel(1.5 * time, 1.5 * amp, 2.5 * freq, false, rng);
        if roll > 0.0 {
            self.add_channel(2.0 * time * roll, 8.0 * amp * self.roll_sign * roll, 0.5 * freq * roll, true, rng);
        }
        self.roll_sign = -self.roll_sign;
    }

    /// 0x462300: a player-controlled actor's impact scales by its `A+0x4cc` x own; others by the
    /// distance falloff x `A+0x4cc` x others, skipped at <= 0.01.
    pub fn impact(&mut self, player: bool, actor_scale: f32, falloff: f32, c: [f32; 4], rng: &mut impl FnMut() -> f32) {
        let k = if player {
            actor_scale * self.own
        } else {
            if falloff <= 0.01 {
                return;
            }
            falloff * actor_scale * self.others
        };
        self.add(c[0], k * c[1], c[2], c[3], rng);
    }

    /// 0x4623a0: the same with the amplitude also scaled by the fall speed, s = clamp(-0.04 v, 0, 1)
    /// for v < 0 (v = the lower of the body's vertical speed and the pre-step copy `A+0x504`).
    pub fn impact_by_fall(&mut self, player: bool, actor_scale: f32, falloff: f32, vy: f32, c: [f32; 4], rng: &mut impl FnMut() -> f32) {
        let s = if vy < 0.0 { (-0.04 * vy).clamp(0.0, 1.0) } else { 0.0 };
        self.impact(player, actor_scale, falloff, [c[0], c[1] * s, c[2], c[3]], rng);
    }

    /// Explosions (0x505810) and scripted world events (0x4be230): F x world, skipped at <= 0.01.
    pub fn world_event(&mut self, falloff: f32, time: f32, amp: f32, freq: f32, roll: f32, rng: &mut impl FnMut() -> f32) {
        if falloff > 0.01 {
            self.add(time, falloff * amp * self.world, freq, roll, rng);
        }
    }

    /// FLOORIMPACT (actor tick 0x46cab4): s = the event's second number x the emitter's `A+0x4cc`;
    /// pitch (1.5, 0.75 s floor, 1.5) and roll (2.0, 4 s floor sign, 0.25), then the sign flips.
    pub fn floor_impact(&mut self, s: f32, rng: &mut impl FnMut() -> f32) {
        self.add_channel(1.5, 0.75 * s * self.floor, 1.5, false, rng);
        self.add_channel(2.0, 4.0 * s * self.floor * self.roll_sign, 0.25, true, rng);
        self.roll_sign = -self.roll_sign;
    }

    /// 0x4ac420 / 0x4ac300: for each live channel (t < dur): f = 1 - clamp(t/dur) with t before the
    /// step, phase += trunc(dt freq) (16-bit), out = SIN(phase) amp f^3, t = min(t + dt, dur). Returns
    /// the truncated (pitch, roll) sums in 16-bit units.
    pub fn update(&mut self, dt: f32) -> (i32, i32) {
        let table = crate::rotation::sine_table();
        let (mut pitch, mut roll) = (0.0f32, 0.0f32);
        for c in &mut self.channels {
            if !(c.t < c.dur) {
                continue;
            }
            let f = 1.0 - (c.t / c.dur).clamp(0.0, 1.0);
            c.phase = c.phase.wrapping_add((dt * c.freq).trunc() as i32 as u16);
            c.out = table[usize::from(c.phase >> 1) & 0x7fff] * c.amp * f * f * f;
            c.t = (c.t + dt).min(c.dur);
            if c.roll { roll += c.out } else { pitch += c.out }
        }
        (pitch.trunc() as i32, roll.trunc() as i32)
    }
}

/// A shake trigger from an actor (queued by the actor tick, applied by the camera).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    /// 0x462300 with a (time, amp, freq, roll) tuple.
    Impact([f32; 4]),
    /// 0x4623a0: the tuple and the vertical speed at the landing.
    ImpactByFall([f32; 4], f32),
    /// FLOORIMPACT: the event's second number and FORCECAMSHAKE.
    Floor { number: f32, force: bool },
    /// Explosions / world events (time, amp, freq, roll) with the distance falloff.
    World([f32; 4]),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Request {
    pub kind: Kind,
    pub at: Vec3,
    /// The emitter is player-controlled (`A+0x62c` bit 14).
    pub player: bool,
    /// The emitter's `A+0x4cc`.
    pub actor_scale: f32,
}

impl CameraShake {
    /// Apply one request against the player's position and form. FLOORIMPACT from another actor
    /// needs FORCECAMSHAKE and either the player in robot form (any distance) or within 30 m.
    pub fn request(&mut self, r: &Request, player_at: Vec3, player_vehicle: bool, rng: &mut impl FnMut() -> f32) {
        let f = falloff(r.at, player_at);
        match r.kind {
            Kind::Impact(c) => self.impact(r.player, r.actor_scale, f, c, rng),
            Kind::ImpactByFall(c, vy) => self.impact_by_fall(r.player, r.actor_scale, f, vy, c, rng),
            Kind::Floor { number, force } => {
                if r.player || (force && (!player_vehicle || (r.at - player_at).length_squared() < 900.0)) {
                    self.floor_impact(number * r.actor_scale, rng);
                }
            }
            Kind::World(c) => self.world_event(f, c[0], c[1], c[2], c[3], rng),
        }
    }
}

/// Distance falloff 0x462230: full to 25 m, none from 75 m.
pub fn falloff(at: Vec3, player: Vec3) -> f32 {
    1.0 - (((at - player).length() - 25.0) * 0.02).clamp(0.0, 1.0)
}

/// `A+0x4cc` by character (actor setup 0x4709c1..0x47167b; default 1.0). Bonus skins take their base.
pub fn actor_scale(name: &str) -> f32 {
    match crate::ai::category(name) {
        1 | 7 | 8 | 9 | 10 | 14 | 15 | 16 => 2.0,
        2 => 1.3,
        11 => 1.2,
        24 | 25 => 1.8,
        26 | 27 | 22 | 23 => 1.6,
        30 | 31 => 1.4,
        _ => 1.0,
    }
}

/// The standard impact tuple (climb attach, landings, recoil starts, flyback wall hits).
pub const IMPACT: [f32; 4] = [1.0, 1.0, 0.7, 0.75];
/// The jump-slam touchdown tuple (0x46786a).
pub const SLAM: [f32; 4] = [0.4, 2.5, 1.5, 0.5];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels_and_envelope() {
        let mut s = CameraShake::default();
        let mut r = || 0.5;
        // U = 1 at r = 0.5: pitch freq 10000 + 90000 * 1.75 = 167500, amp 1 - 201 * 1.5 = -300.5.
        s.add(1.0, 1.0, 0.7, 0.75, &mut r);
        assert_eq!(s.channels[0].freq, 167500.0);
        assert_eq!(s.channels[0].amp, -300.5);
        assert!(s.channels[1].roll && s.channels[1].dur == 1.5 && s.roll_sign == -1.0);
        let (p, _) = s.update(1.0 / 60.0);
        assert!(p != 0);
        // Runs out after its duration.
        for _ in 0..200 {
            s.update(1.0 / 60.0);
        }
        assert_eq!(s.update(1.0 / 60.0), (0, 0));
        // Nine adds: the ninth replaces the channel closest to completion.
        let mut s = CameraShake::default();
        for k in 0..8 {
            s.add_channel(1.0 + k as f32, 0.0, 0.0, false, &mut r);
        }
        s.update(0.5);
        s.add_channel(5.0, 0.0, 0.0, false, &mut r);
        assert_eq!(s.channels[0].dur, 5.0);
        assert!((falloff(Vec3::new(50.0, 0.0, 0.0), Vec3::ZERO) - 0.5).abs() < 1e-6);
        assert_eq!(actor_scale("OptimusPrime"), 2.0);
        assert_eq!(actor_scale("BumbleBee"), 1.0);
    }
}
