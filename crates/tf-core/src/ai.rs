//! AI actor rules the creature brain uses besides the script interpreter (ai-brain-survey.md):
//! hit memory and aggression (0x407980, 0x465430), the melee planner (0x456f80), EngageOpponent's
//! timing (0x4575e0) and the AI stick (0x405d90). Pure functions over plain state; the host feeds the
//! actor facts and applies the outputs to the actor's input word.
use crate::firing::Lcg;

/// AI memory M (`A+0x6c0`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Memory {
    /// `M+0x78`: aggression timer (set to 10 in own heavy recoil, capped 15, decays by dt).
    pub aggression_timer: f32,
    /// `M+0x84`: melee thrash accumulator (+4 per melee hit, capped 6).
    pub melee: f32,
    /// `M+0x88`: +0.6 per melee hit [role OPEN].
    pub melee_b: f32,
    /// `M+0x90`: physics thrash (+1.3 per physics hit, decays by dt).
    pub physics: f32,
    /// `M+0xe4`: hit count [cap OPEN].
    pub hits: u32,
    /// Outputs: `A+0x734` aggression, `M+0x80` ThrashedMelee, `M+0x8c` ThrashedPhys.
    pub aggression: f32,
    pub thrashed_melee: f32,
    pub thrashed_phys: f32,
    /// `A+0x73c` SetMinAggression.
    pub min_aggression: f32,
}

impl Memory {
    /// 0x407980(damage, kind): melee kinds 3/4, physics kinds 1/2.
    pub fn on_hit(&mut self, kind: u8) {
        match kind {
            3 | 4 => {
                self.melee += 4.0;
                self.melee_b += 0.6;
            }
            1 | 2 => self.physics += 1.3,
            _ => {}
        }
        self.hits += 1;
    }

    /// 0x465430 each sense tick. `own_heavy_recoil` (`A+0x634 & 0x80`), `target_heavy_recoil`,
    /// `countering` (attacking + blocking: melee counters reset).
    pub fn update(&mut self, dt: f32, own_heavy_recoil: bool, target_heavy_recoil: bool, countering: bool) {
        self.aggression_timer = (self.aggression_timer - dt).max(0.0);
        // 0x4023e0 (REA decompile, fight-live.md): the melee hit memory decays by dt.
        self.melee = (self.melee - dt).max(0.0);
        self.melee_b = if self.melee_b - dt > 0.0 { self.melee_b - dt } else { 0.0 };
        if target_heavy_recoil {
            self.aggression_timer = 0.0;
        }
        if own_heavy_recoil {
            self.aggression_timer = 10.0;
        }
        self.aggression_timer = self.aggression_timer.min(15.0);
        self.aggression = (self.aggression_timer * 0.1).clamp(0.0, 1.0);
        if countering {
            self.melee = 0.0;
            self.melee_b = 0.0;
        }
        self.melee = self.melee.min(6.0);
        self.thrashed_melee = (self.melee * 0.25).clamp(0.0, 1.0);
        self.physics = (self.physics - dt).max(0.0);
        self.thrashed_phys = (self.physics.min(1.95) * 0.769).clamp(0.0, 1.0);
    }

    /// Script `Aggression` = clamp(max(`A+0x734`, `A+0x73c`), 0, 1).
    pub fn script_aggression(&self) -> f32 {
        self.aggression.max(self.min_aggression).clamp(0.0, 1.0)
    }
}

/// A melee plan (plan word `R+0xb2`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MeleePlan {
    pub hits: u8,
    pub kick: bool,
    pub jump_attack: bool,
    /// Plan bits 0x20 and 0x40 (two separate rolls): written and never read [Observed, AI-1]; only their LCG
    /// draws matter (RNG order).
    pub extra: bool,
    pub extra2: bool,
}

/// Planner 0x456f80 (new plan). `height_diff` = |own - opponent position y|.
pub fn plan_melee(aggression: f32, has_kick: bool, height_diff: f32, rng: &mut Lcg) -> MeleePlan {
    if has_kick && height_diff > 1.5 {
        return MeleePlan { hits: 1, kick: true, ..MeleePlan::default() };
    }
    // 0x456f80 (REA decompile + disassembly 0x457081..0x4570e7): one roll for the length, one each
    // for bits 0x20 and 0x40; at aggression >= 1: 3 hits, bit 0x40, and a jump attack when a fourth
    // roll is below 0.9.
    let a = aggression + rng.next();
    let mut hits = if a >= 1.1 { 3 } else if a >= 0.4 { 2 } else { 1 };
    let extra = aggression * 0.5 + rng.next() >= 0.5;
    let mut extra2 = aggression * 0.5 + rng.next() >= 0.5;
    let mut jump_attack = false;
    if aggression >= 1.0 {
        hits = 3;
        extra2 = true;
        jump_attack = rng.next() < 0.9;
    }
    MeleePlan { hits, kick: false, jump_attack, extra, extra2 }
}

/// AI stick 0x405d90: toward the move target, magnitude min(distance / 0.5, 1).
pub fn stick(from: glam::Vec3, to: glam::Vec3) -> (glam::Vec3, f32) {
    let d = (to - from).with_y(0.0);
    let len = d.length();
    if len < 1e-4 {
        return (glam::Vec3::ZERO, 0.0);
    }
    (d / len, (len / 0.5).min(1.0))
}

/// EngageOpponent arguments (0x4575e0 parser).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Engage {
    pub goal_range: f32,
    /// `firerange=` (default: the goal range).
    pub fire_range: f32,
    pub interval: f32,
    pub interval_min: Option<f32>,
    pub interval_max: Option<f32>,
    pub instant: bool,
    pub numshots: Option<u32>,
    pub chain_delay: Option<f32>,
    pub spread: f32,
    pub jink_time: Option<f32>,
    pub retreat: bool,
    pub walk: bool,
}

impl Engage {
    /// Parse the action words; `value` evaluates an expression argument (`fireinterval=(2.5-x)/y`).
    pub fn parse(args: &[String], mut value: impl FnMut(&str) -> f32) -> Engage {
        let mut e = Engage {
            goal_range: 0.01,
            fire_range: -1.0,
            interval: 1.0,
            interval_min: None,
            interval_max: None,
            instant: false,
            numshots: None,
            chain_delay: None,
            spread: 0.0,
            jink_time: None,
            retreat: false,
            walk: false,
        };
        for a in args {
            let l = a.to_ascii_lowercase();
            let v = |p: &str| a.get(p.len()..).unwrap_or("").to_string();
            if let Some(rest) = l.strip_prefix("goalrange=") {
                let _ = rest;
                e.goal_range = value(&v("goalrange=")).max(0.01);
            } else if l.starts_with("firerange=") {
                e.fire_range = value(&v("firerange="));
            } else if l.starts_with("fireintervalmin=") {
                e.interval_min = Some(value(&v("fireintervalmin=")));
            } else if l.starts_with("fireintervalmax=") {
                e.interval_max = Some(value(&v("fireintervalmax=")));
            } else if l.starts_with("fireinterval=") {
                e.interval = value(&v("fireinterval="));
            } else if l.starts_with("numshots=") {
                e.numshots = Some(value(&v("numshots=")).max(0.0) as u32);
            } else if l.starts_with("chainwithdelay=") {
                e.chain_delay = Some(value(&v("chainwithdelay=")).max(0.01));
            } else if l.starts_with("spread=") {
                e.spread = value(&v("spread="));
            } else if l.starts_with("jinktime=") {
                e.jink_time = Some(value(&v("jinktime=")));
            } else if l == "instant" {
                e.instant = true;
            } else if l == "retreat" {
                e.retreat = true;
            } else if l == "walk" {
                e.walk = true;
            } else if l == "static" {
                e.goal_range = 10000.0;
            }
        }
        if e.fire_range < 0.0 {
            e.fire_range = e.goal_range;
        }
        e
    }

    /// Delay before the first shot (first call) or between shots.
    pub fn delay(&self, first: bool, rng: &mut Lcg) -> f32 {
        if first {
            if self.instant { 0.0 } else { self.interval * rng.next() }
        } else {
            match (self.interval_min, self.interval_max) {
                (Some(a), Some(b)) => a + (b - a) * rng.next(),
                _ => self.interval,
            }
        }
    }
}

/// Base permission mask `A+0x5a0` [Observed]: written once, unconditionally, by the actor setup
/// (0x47233f, the field's only writer); the active mask `A+0x59c` is restored from it.
pub const BASE_PERMISSIONS: u32 = 0x7ff;

/// Which campaign side a bonus skin is offered on (0x4797b0 tests the game-state bit 0x7183a8+0xbe0 & 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Autobot,
    Decepticon,
}

/// Bonus skins [Observed: 0x4797b0, table 0x6b7328]: (base name, skin name, side), in the order the lookup
/// tries them; each has an unlock byte at 0x6b7391 + 0x22 i (0 in the image). With a skin unlocked and its
/// side active, the name lookup 0x50d7b0 replaces the base name by the skin's, so every by-name test of the
/// actor setup (0x40ae90: "is this actor's definition the one named X") passes for the skin's definition:
/// a skin takes its base character's whole setup (category, size class, team, shake scale, ...). The
/// player-character slot 0x414fa0 maps the skin names to the base slot too. The first unlocked match wins
/// (G1OptimusPrime before OptimusPrime01).
pub const BONUS_SKINS: [(&str, &str, Side); 5] = [
    ("OptimusPrime", "G1OptimusPrime", Side::Autobot),
    ("OptimusPrime", "OptimusPrime01", Side::Autobot),
    ("Megatron", "G1Megatron", Side::Decepticon),
    ("Jazz", "Jazz01", Side::Autobot),
    ("Starscream", "Starscream01", Side::Decepticon),
];

/// The base character a bonus skin stands in for (None: not a skin).
pub fn skin_base(name: &str) -> Option<&'static str> {
    BONUS_SKINS.iter().find(|(_, skin, _)| skin.eq_ignore_ascii_case(name)).map(|(base, _, _)| *base)
}

/// Actor category `A+0x5e4` by character name (assigned 0x470aae..0x47172b; actor-states.md 1);
/// `_a` drone variants are the base + 1; OptimusPrime 1 (0x470a1f); anything else 0 (0x4713e6).
/// Bonus skins take their base character's category ([`BONUS_SKINS`], Observed).
pub fn category(name: &str) -> u8 {
    let n = skin_base(name).unwrap_or(name).to_ascii_lowercase();
    let (base, alt) = match n.strip_suffix("_a") {
        Some(b) => (b.to_string(), 1),
        None => (n.clone(), 0),
    };
    let c = match base.as_str() {
        "optimusprime" => 1,
        "brawl" => 2,
        "bumblebee" => 3,
        "bumblebee07" => 4,
        "jazz" => 5,
        "ratchet" => 6,
        "ironhide" => 7,
        "megatron" => 8,
        "starscream" => 9,
        "blackout" => 10,
        "barricade" => 11,
        "scorponok" => 12,
        "frenzy" => 13,
        "bonecrusher" => 14,
        "triplec" => 15,
        "triplecturret" => 16,
        "energondrone" => 17,
        "dronedefault" => 18,
        "droneforklift" => 20,
        "dronemig" => 22,
        "dronecement" => 24,
        "dronepickuptruck" => 26,
        "dronearmouredcar" => 28,
        "dronetowtruck" => 30,
        _ => return 0,
    };
    if c >= 18 { c + alt } else { c }
}

/// The G1 Megatron bonus skin (`[0x6b73d5]` set): category 8 treated as 1 by the shield placement
/// 0x439570 and the twist callback 0x407290.
pub fn g1_megatron(name: &str) -> bool {
    name.eq_ignore_ascii_case("G1Megatron")
}

/// Yaw of a direction in 16-bit units (atan2(x, z); 0 faces +Z).
pub fn yaw_units(d: glam::Vec3) -> u16 {
    ((d.x.atan2(d.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16
}

/// A move request (0x54bc10): goal, own radius r1, ring r2, mode (1 path, 2 keep-away ring, 7 direct).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveRequest {
    pub goal: glam::Vec3,
    pub r1: f32,
    pub r2: f32,
    pub mode: u8,
}

/// Mode dispatch 0x54c180 with a nav network present -> (steer point, stop radius). LAB: mode 1's
/// node walk is a straight path (the lab course has no nav network; node traversal not decoded); its
/// final-leg rule is the native one (on path).
pub fn steer(req: Option<MoveRequest>, pos: glam::Vec3) -> (glam::Vec3, f32) {
    let Some(r) = req else { return (pos, 0.0) };
    match r.mode {
        1 => {
            let d = (r.goal - pos).with_y(0.0);
            let len = d.length();
            if r.r2 != 0.0 && len > 1e-6 {
                let s = r.goal - d * (r.r2 / len);
                (glam::Vec3::new(s.x, r.goal.y, s.z), if r.r2 > r.r1 { 0.0 } else { r.r1 })
            } else {
                (r.goal, r.r1)
            }
        }
        2 => {
            let v = (pos - r.goal).with_y(0.0);
            let d = v.length();
            let v = if d > 1e-6 { v * (r.r2 / d) } else { glam::Vec3::new(r.r2, 0.0, 0.0) };
            let mut s = r.goal + v;
            // Clamped to at most 0.5 from the actor (the nav snap is not ported).
            let step = s - pos;
            if step.length() > 0.5 {
                s = pos + step.normalize() * 0.5;
            }
            (s, 0.0)
        }
        7 => {
            if r.r2 > 0.0 && (r.goal - pos).length_squared() < r.r2 * r.r2 { (pos, 0.0) } else { (r.goal, 0.0) }
        }
        _ => (pos, 0.0),
    }
}

/// Mode dispatch 0x54c180 without a nav network (`E+0x150`/`E+0x154` null, ai-movement.md 2.2):
/// modes 1, 6 and 7 steer straight at the goal with stop r1; every other mode stands. The caller
/// keeps the last request (the mode bits are not cleared without nav).
pub fn steer_no_nav(req: Option<MoveRequest>, pos: glam::Vec3) -> (glam::Vec3, f32) {
    match req {
        Some(r) if matches!(r.mode, 1 | 6 | 7) => (r.goal, r.r1),
        _ => (pos, 0.0),
    }
}

/// StuckTime 0x423940 (robot form, ai-navigation.md 4.1): grows while the requested flat speed is
/// above 1.0 and the body's flat speed is below half of it (both strict), else resets to 0.
pub fn stuck_time(previous: f32, requested_speed: f32, body_speed: f32, dt: f32) -> f32 {
    if requested_speed > 1.0 && body_speed < 0.5 * requested_speed { previous + dt } else { 0.0 }
}

/// Locomotion tail of 0x54e7d0: the move target from steer S, stop g and own radius r.
pub fn move_target(pos: glam::Vec3, s: glam::Vec3, g: f32, r: f32) -> glam::Vec3 {
    let u = s - pos;
    let d = u.length();
    let r0 = if g != 0.0 { r } else { 0.0 };
    if d > r0 + r + g {
        if d <= 0.0 || r <= 0.0 { pos } else { pos + u * (r / d) }
    } else if d > 1e-6 {
        s - u * ((r0 + g) / d)
    } else {
        s
    }
}

/// Ring point 0x410de0: within ~41 deg of the slot angle the attacker heads for the target; beyond it
/// aims up to 15 units out along the slot direction (slot angle in 16-bit units).
pub fn ring_point(pa: glam::Vec3, pb: glam::Vec3, slot: u16) -> glam::Vec3 {
    let yaw = yaw_units(pa - pb);
    let delta = crate::melee::wrap16(i32::from(yaw) - i32::from(slot)).abs() as f32;
    let mut s = delta / 32768.0 * 70.0 - 8.0;
    if s < 8.0 {
        s = 0.0;
    }
    s = s.min(15.0);
    let th = f32::from(slot) * (std::f32::consts::TAU / 65536.0);
    pb + glam::Vec3::new(th.sin(), 0.0, th.cos()) * s
}

/// CloseStrafe circle point (0x459590): the opponent position plus Range along the actor's bearing
/// rotated by +-dt x 32768 units (180 deg/s lead).
pub fn close_strafe_point(pa: glam::Vec3, pb: glam::Vec3, range: f32, clockwise: bool, dt: f32) -> glam::Vec3 {
    let v = (pa - pb).with_y(0.0);
    let a = (if clockwise { dt } else { -dt }) * std::f32::consts::PI;
    let r = glam::Quat::from_rotation_y(a) * v;
    pb + r.normalize_or_zero() * range
}

#[cfg(test)]
mod nav_tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn no_nav_dispatch() {
        let pos = Vec3::new(1.0, 0.0, 1.0);
        let goal = Vec3::new(10.0, 0.0, 0.0);
        for mode in [1, 6, 7] {
            assert_eq!(steer_no_nav(Some(MoveRequest { goal, r1: 3.0, r2: 9.0, mode }), pos), (goal, 3.0));
        }
        for mode in [0, 2, 3, 4, 5] {
            assert_eq!(steer_no_nav(Some(MoveRequest { goal, r1: 3.0, r2: 9.0, mode }), pos), (pos, 0.0));
        }
        assert_eq!(steer_no_nav(None, pos), (pos, 0.0));
    }

    #[test]
    fn stuck_edges() {
        // v = 1.0 exactly is not "moving"; w = 0.5 v exactly is not stuck.
        assert_eq!(stuck_time(0.3, 1.0, 0.0, 0.1), 0.0);
        assert_eq!(stuck_time(0.3, 4.0, 2.0, 0.1), 0.0);
        assert!((stuck_time(0.3, 4.0, 1.9, 0.1) - 0.4).abs() < 1e-6);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bonus_skins_take_the_base_setup() {
        for (base, skin, _) in BONUS_SKINS {
            assert_eq!(skin_base(skin), Some(base));
            assert_eq!(category(skin), category(base), "{skin}");
            assert_eq!(crate::damage::size_class(skin), crate::damage::size_class(base), "{skin}");
        }
        assert_eq!(category("G1OptimusPrime"), 1);
        assert_eq!(category("Starscream01"), 9);
        assert_eq!(skin_base("Optimusprime"), None);
        // Not a skin: the old "01" suffix strip no longer turns arbitrary names into base characters.
        assert_eq!(category("Bumblebee01"), 0);
    }

    #[test]
    fn movement_requests_and_carrot_target() {
        let pos = glam::Vec3::ZERO;
        // Path mode toward a goal 10 away with ring 2: steer on the ring, carrot one radius ahead.
        let (s, g) = steer(Some(MoveRequest { goal: glam::Vec3::new(0.0, 0.0, 10.0), r1: 1.4, r2: 2.0, mode: 1 }), pos);
        assert!((s.z - 8.0).abs() < 1e-5 && g == 0.0);
        let t = move_target(pos, s, g, 1.4);
        assert!((t.z - 1.4).abs() < 1e-5);
        // Keep-away ring 100 around a point 3 away: steps 0.5 away.
        let (s, _) = steer(Some(MoveRequest { goal: glam::Vec3::new(0.0, 0.0, 3.0), r1: 1.4, r2: 100.0, mode: 2 }), pos);
        assert!((s.z + 0.5).abs() < 1e-4);
        // Direct mode inside r2: stand.
        assert_eq!(steer(Some(MoveRequest { goal: glam::Vec3::new(0.5, 0.0, 0.0), r1: 10.0, r2: 1.0, mode: 7 }), pos).0, pos);
        // Ring point: on the slot -> the target itself.
        let pb = glam::Vec3::new(0.0, 0.0, 5.0);
        let slot = yaw_units(pos - pb);
        assert!((ring_point(pos, pb, slot) - pb).length() < 1e-4);
    }

    #[test]
    fn memory_aggression_and_thrash() {
        let mut m = Memory::default();
        m.on_hit(3);
        m.update(0.1, true, false, false);
        assert!((m.aggression - 1.0).abs() < 1e-6);
        // 4 from the hit, minus the 0.1 s decay (0x4023e0), x 0.25.
        assert!((m.thrashed_melee - 0.975).abs() < 1e-6);
        for _ in 0..50 {
            m.update(0.1, false, false, false);
        }
        assert!((m.aggression - 0.5).abs() < 1e-3);
        m.on_hit(1);
        m.update(0.0, false, false, false);
        assert!((m.thrashed_phys - 1.3 * 0.769).abs() < 1e-4);
    }

    #[test]
    fn planner_kicks_on_height_and_scales_with_aggression() {
        let mut rng = Lcg::new(1);
        assert!(plan_melee(0.0, true, 2.0, &mut rng).kick);
        let p = plan_melee(1.0, true, 0.0, &mut rng);
        assert_eq!(p.hits, 3);
        let p = plan_melee(0.0, false, 0.0, &mut rng);
        assert!((1..=3).contains(&p.hits));
    }

    #[test]
    fn engage_parses_combat_scp_words() {
        let args: Vec<String> = ["goalrange=1", "fireinterval=(2.5-ThrashedMelee)/FIRERATE", "firerange=70", "jinktime=2", "spread=0.2"].iter().map(|s| s.to_string()).collect();
        let e = Engage::parse(&args, |t| if t.contains("FIRERATE") { 2.5 } else { t.parse().unwrap_or(0.0) });
        assert_eq!(e.goal_range, 1.0);
        assert_eq!(e.fire_range, 70.0);
        assert_eq!(e.interval, 2.5);
        assert_eq!(e.jink_time, Some(2.0));
        let m: Vec<String> = ["goalrange=1", "firerange=2", "instant", "chainwithdelay=0.8", "numshots=1"].iter().map(|s| s.to_string()).collect();
        let e = Engage::parse(&m, |t| t.parse().unwrap_or(0.0));
        assert!(e.instant && e.chain_delay == Some(0.8) && e.numshots == Some(1));
        assert_eq!(e.delay(true, &mut Lcg::new(1)), 0.0);
    }
}
