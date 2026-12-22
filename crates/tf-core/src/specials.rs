//! Native special states (private special-states.md): the stick-locomotion helper family (0.2),
//! special flail 0x1b, special charge 0x1d and sonic boom 0x1f. Natively AI/boss-only; hosts that
//! expose them to a player say so. Hits come from FLAIL clip events (host combat), not from here.
use crate::melee::{Anim, Step, state};
use glam::Vec3;

/// Locomotion helper 0x40efb0 / 0x40f310 / 0x40f5b0: constant speed along the stick direction
/// (magnitude only gates at 0.5), 0.2 s hold after release.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Locomotion {
    pub linger: f32,
    pub last_move: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Variant {
    /// Flail: holds the last move into the idle request, moves only while the walk clip is
    /// primary, and ignores the stick when `hold` (player close) is set.
    Flail { hold: bool },
    /// Charge / mad man / sonic: idle outputs zero.
    Plain,
}

impl Locomotion {
    /// Returns the move direction and speed for the mover (None = no velocity locomotion).
    pub fn step(
        &mut self,
        anim: &mut impl Anim,
        stick: Vec3,
        magnitude: f32,
        walk: &str,
        idle: &str,
        speed: f32,
        variant: Variant,
        dt: f32,
    ) -> Option<(Vec3, f32)> {
        if self.linger > 0.0 {
            self.linger -= dt;
        }
        let mut v = Vec3::new(stick.x, 0.0, stick.z) * magnitude;
        if let Variant::Flail { hold: true } = variant {
            v = Vec3::ZERO;
        }
        let moving = v.x * v.x + v.z * v.z >= 0.25;
        let mv = if moving {
            self.linger = 0.2;
            anim.request(walk);
            v
        } else if self.linger > 0.0 {
            anim.request(walk);
            self.last_move
        } else {
            anim.request(idle);
            match variant {
                Variant::Plain => return None,
                Variant::Flail { .. } => self.last_move,
            }
        };
        if let Variant::Flail { .. } = variant {
            if !anim.active(walk) {
                self.last_move = mv;
                return None;
            }
        }
        self.last_move = mv;
        let dir = mv.normalize_or_zero();
        (dir != Vec3::ZERO).then_some((dir, speed))
    }
}

/// Special flail 0x1b (spin hook).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Flail {
    first_tick: bool,
    pub started: bool,
    pub loco: Locomotion,
    pub speed: f32,
    /// C+0x78 bit 4: wary mode (Barricade, or health fraction below 0.99 at init).
    pub wary: bool,
    /// C+0x78 bit 8: ignore the stick (stand in place, flail spinning); set by the proximity test.
    pub hold: bool,
    /// C+0x74: the wary stand / steer timer.
    pub wary_timer: f32,
}

impl Flail {
    /// Init 0x452b30 (SpecialFlailSpeed def+0x1cc; the block permission is removed - host). Wary mode
    /// (C+0x78 |= 4) for Barricade (category 11) or a health fraction (0x445110) below 0.99.
    pub fn init(speed: f32) -> Self {
        Self { first_tick: true, started: false, loco: Locomotion::default(), speed, ..Self::default() }
    }

    pub fn with_wary(mut self, category: u8, health_fraction: f32) -> Self {
        self.wary = category == 11 || health_fraction < 0.99;
        self
    }

    /// Tick B 0x466150: spin_hook_start until done, then the flail locomotion (step 4, reading bit 8 as
    /// the previous tick left it), then the player-proximity test 0x452ba0 (step 5). `gap` = max(0,
    /// |player - actor| - (r_player + r_actor)), None without a player.
    pub fn tick(&mut self, anim: &mut impl Anim, stick: Vec3, magnitude: f32, gap: Option<f32>, dt: f32) -> Option<(Vec3, f32)> {
        if std::mem::take(&mut self.first_tick) {
            anim.request("spin_hook_start");
        }
        let mut out = None;
        if !self.started && (!anim.has("spin_hook_start") || (anim.active("spin_hook_start") && anim.progress() >= 1.0)) {
            self.started = true;
        }
        if self.started {
            out = self.loco.step(anim, stick, magnitude, "spin_hook_walk", "spin_hook_idle", self.speed, Variant::Flail { hold: self.hold }, dt);
        }
        if let Some(g) = gap {
            self.proximity(g * g, dt);
        }
        out
    }

    /// 0x452ba0 on g^2: normal mode stops steering within 20 units (g^2 < 400); wary mode clears outside 30
    /// (g^2 >= 900), and inside 30 sets bit 8 when the timer is exactly 0, then alternates 3 s standing /
    /// 3 s steering (each time the timer reaches 3.0 it toggles bit 8 and restarts at 2^-23).
    pub fn proximity(&mut self, g2: f32, dt: f32) {
        if !self.wary {
            self.hold = g2 < 400.0;
            return;
        }
        if g2 >= 900.0 {
            self.wary_timer = 0.0;
            self.hold = false;
            return;
        }
        if self.wary_timer == 0.0 {
            self.hold = true;
        }
        self.wary_timer += dt;
        if self.wary_timer >= 3.0 {
            self.hold = !self.hold;
            self.wary_timer = f32::EPSILON;
        }
    }
}

/// Special charge 0x1d.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Charge {
    pub loco: Locomotion,
    pub speed: f32,
}

impl Charge {
    /// Init 0x40f2e0 (SpecialChargeSpeed def+0x1d0). Status bit 0x100 (charging) is host state.
    pub fn init(speed: f32) -> Self {
        Self { loco: Locomotion::default(), speed }
    }
    pub fn tick(&mut self, anim: &mut impl Anim, stick: Vec3, magnitude: f32, dt: f32) -> Option<(Vec3, f32)> {
        self.loco.step(anim, stick, magnitude, "charge_run", "charge_idle", self.speed, Variant::Plain, dt)
    }
}

/// Sonic boom 0x1f: approach -> charge -> release + boom -> 1 s recover -> approach (loops).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SonicBoom {
    pub sub: u8,
    timer: f32,
    fired: bool,
    pub loco: Locomotion,
    pub walk_speed: f32,
    pub booms: u32,
}

/// What a sonic boom tick asks of the host.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SonicOut {
    pub movement: Option<(Vec3, f32)>,
    /// Fire the boom at the actor position this tick (0x43e550 -> 0x429800).
    pub boom: bool,
}

impl SonicBoom {
    /// Init 0x40f590: walk speed = WalkSpeed (def+0x1c8).
    pub fn init(walk_speed: f32) -> Self {
        Self { sub: 0, timer: 0.0, fired: false, loco: Locomotion::default(), walk_speed, booms: 0 }
    }

    /// Tick B 0x453010. `in_range` = the categories 3/4 range test (opponent within 75 + radii).
    pub fn tick(&mut self, anim: &mut impl Anim, stick: Vec3, magnitude: f32, in_range: bool, walk: &str, idle: &str, dt: f32) -> SonicOut {
        let mut out = SonicOut::default();
        match self.sub {
            0 => self.sub = 1,
            1 => self.sub = 2,
            2 => {
                out.movement = self.loco.step(anim, stick, magnitude, walk, idle, self.walk_speed, Variant::Plain, dt);
                if in_range {
                    self.sub = 3;
                }
            }
            3 => {
                self.timer = 0.0;
                anim.request("sonic_charge");
                if anim.active("sonic_charge") {
                    self.sub = 4;
                }
            }
            4 => {
                if !(anim.active("sonic_charge") && anim.progress() < 1.0) {
                    self.sub = 5;
                }
            }
            5 => {
                self.fired = false;
                self.timer = 0.0;
                anim.request("sonic_release");
                if anim.active("sonic_release") {
                    self.sub = 6;
                }
            }
            6 => {
                let old = self.timer;
                self.timer += dt;
                let done = !anim.active("sonic_release") || anim.progress() >= 1.0;
                if (old <= 0.0 && self.timer > 0.0) || done {
                    if !self.fired {
                        self.fired = true;
                        self.booms += 1;
                        out.boom = true;
                    }
                }
                if done {
                    self.sub = 7;
                }
            }
            7 => {
                self.timer = 0.0;
                anim.request("sonic_recover");
                if anim.active("sonic_recover") {
                    self.sub = 8;
                }
            }
            _ => {
                self.timer += dt;
                if self.timer >= 1.0 {
                    self.sub = 1;
                }
            }
        }
        out
    }
}

/// The sonic boom area effect (manager 0x429800 / 0x429660): 5 pulses of EFX_SonicBoom at
/// radius 18 k + 10, one each time `fmod(timer, 0.16)` wraps while the 0.8 s timer runs down.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BoomRing {
    pub centre: Vec3,
    pub timer: f32,
    pub pulses: u32,
    pub active: bool,
    first: bool,
}

impl BoomRing {
    pub fn start(centre: Vec3) -> Self {
        Self { centre, timer: 0.8, pulses: 0, active: true, first: true }
    }

    /// Returns the radius of the pulse fired this frame, if any.
    pub fn tick(&mut self, dt: f32) -> Option<f32> {
        if !self.active {
            return None;
        }
        if self.pulses >= 5 || self.timer <= 0.0 {
            self.active = false;
            return None;
        }
        let first = std::mem::take(&mut self.first);
        let a = self.timer % 0.16;
        self.timer = (self.timer - dt).max(0.0);
        let b = self.timer % 0.16;
        if b > a || first {
            let r = 18.0 * self.pulses as f32 + 10.0;
            self.pulses += 1;
            return Some(r);
        }
        None
    }
}

/// A shot the special asks of the host's shot routine 0x44f490(actor, slot, flag10, mode 1, 1.0).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShotRequest {
    pub slot: u8,
    /// flag10: skip the reticle rule (aim at the lock target, else heading + pitch).
    pub lock_aim: bool,
    /// Mad man: no canFire/cooldown gate; slot 2 is never consumed; projectile modifiers apply.
    pub mad_man: bool,
}

/// What a weapon special asks of the host this tick.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WeaponOut {
    pub movement: Option<(Vec3, f32)>,
    /// Flame: shoot slot 0 then slot 1, both inside slot 0's canFire gate (ammo >= 1, cooldown <= 0),
    /// each consumed on success. Mad man: one ungated shot request.
    pub flame: bool,
    pub shot: Option<ShotRequest>,
    /// Flame sounds (fire_md + veh_megatron_jet_afterburn_lp) while special_flame is primary.
    pub flame_sound: bool,
    /// Target aim pitch A+0x5f8 in angle units (flame attack only).
    pub pitch_target: Option<i32>,
    /// Slow heading seek while flaming (A+0x62c |= 0x800: exponent 4 instead of 8.89).
    pub slow_turn: bool,
    /// Spawn the "ChargeBB" effect at the actor (mad man weapons_up).
    pub charge_effect: bool,
    pub exit: bool,
}

/// Special flame attack 0x1c (DroneMig): hold input 0x40000 to keep flaming.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FlameAttack {
    first_tick: bool,
    /// C+0x58 (accumulates while held; unused elsewhere).
    pub timer: f32,
}

impl FlameAttack {
    /// Init 0x40ee80: request special_flame, A+0x630 |= 0x8000 (host), timer 0.
    pub fn init() -> Self {
        Self { first_tick: true, timer: 0.0 }
    }

    /// Tick A 0x4528d0 then tick B 0x4529c0. `held` = input 0x40000; `to_player` = player - actor.
    pub fn tick(&mut self, anim: &mut impl Anim, held: bool, to_player: Option<Vec3>, dt: f32) -> WeaponOut {
        let mut out = WeaponOut::default();
        if std::mem::take(&mut self.first_tick) {
            anim.request("special_flame");
        }
        let has = anim.has("special_flame");
        out.flame_sound = !has || anim.active("special_flame");
        // Exit test: no clip -> never; finished loop this tick -> skip; else release exits.
        if has && !(anim.active("special_flame") && anim.progress() >= 1.0) {
            if !held {
                out.exit = true;
                return out;
            }
            self.timer += dt;
        }
        out.flame = true;
        if let Some(u) = to_player.map(Vec3::normalize_or_zero) {
            let degrees = (90.0 * u.y).clamp(-45.0, 45.0);
            out.pitch_target = Some((degrees * 182.044) as i32);
        }
        out.slow_turn = true;
        out
    }
}

/// Megatron flame 0x20: slots 0/1 hold MegatronFlame records while active (host swaps them).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MegatronFlame {
    /// Release timer C+0x5c.
    pub release: f32,
}

impl MegatronFlame {
    pub fn init() -> Self {
        Self { release: 0.0 }
    }

    /// Tick B 0x453360 (tick A's phase test is the host's boss phase). `held` = input 0x800000.
    pub fn tick(&mut self, anim: &mut impl Anim, held: bool, dt: f32) -> WeaponOut {
        let mut out = WeaponOut::default();
        anim.request("special_flame");
        out.flame_sound = !anim.has("special_flame") || anim.active("special_flame");
        out.flame = true;
        if held {
            self.release = 0.0;
        } else {
            self.release += dt;
        }
        out.exit = self.release > 0.2;
        out
    }
}

/// Shoot like a mad man 0x1e (Ironhide boss): run, weapons up, fire, weapons down.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MadMan {
    /// C+0x74.
    pub sub: u8,
    /// Leave flag C+0x78 bit 0.
    pub leave: bool,
    pub loco: Locomotion,
    pub run_speed: f32,
    pub shots: u32,
}

impl MadMan {
    /// Init 0x40f540: groups walk/run/idle, speeds WalkSpeed/RunSpeed, sub 1 (weapons up).
    pub fn init(run_speed: f32) -> Self {
        Self { sub: 1, leave: false, loco: Locomotion::default(), run_speed, shots: 0 }
    }

    /// Tick B 0x452cc0. `boss` = actor category 7 (else the state ends at once); `phase_zero` =
    /// boss phase A+0x7c0 == 0; `fire1`/`fire2` = inputs 0x08 / 0x10.
    #[allow(clippy::too_many_arguments)]
    pub fn tick(&mut self, anim: &mut impl Anim, boss: bool, phase_zero: bool, fire1: bool, fire2: bool, stick: Vec3, magnitude: f32, dt: f32) -> WeaponOut {
        let mut out = WeaponOut::default();
        if !boss {
            out.exit = true;
            return out;
        }
        match self.sub {
            0 => {
                anim.request("idle");
                if fire1 || fire2 {
                    self.sub = 1;
                } else {
                    out.movement = self.loco.step(anim, stick, magnitude, "run", "idle", self.run_speed, Variant::Plain, dt);
                }
                if !phase_zero {
                    out.exit = true;
                }
            }
            1 => {
                anim.request("weapons_up");
                if anim.active("weapons_up") {
                    out.charge_effect = true;
                    if anim.progress() >= 1.0 {
                        self.sub = 2;
                    }
                }
            }
            2 => {
                anim.request("weapons_fire");
                let slot = match (fire1, fire2) {
                    (true, false) => Some(0),
                    (false, true) => Some(1),
                    (true, true) => Some(2),
                    (false, false) => None,
                };
                match slot {
                    Some(slot) => out.shot = Some(ShotRequest { slot, lock_aim: false, mad_man: true }),
                    None => self.sub = 3,
                }
                if !phase_zero {
                    self.leave = true;
                    self.sub = 3;
                }
            }
            _ => {
                anim.request("weapons_down");
                if anim.active("weapons_down") && anim.progress() >= 1.0 {
                    if self.leave {
                        out.exit = true;
                    } else {
                        self.sub = 0;
                    }
                }
            }
        }
        out
    }
}

/// A candidate victim for the electrocute search (entity type 6 with the targetable team bit).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElectroCandidate {
    pub id: u32,
    pub position: Vec3,
    /// Victim height +0xa48.
    pub height: f32,
}

/// Victim validity 0x44c760(victim, attacker, mode 1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElectroVictim {
    pub can_be_electrocuted: bool,
    pub airborne: bool,
    /// Victim state id (0x16 electrocuted, 0x0c block, 0x0a dodge refuse).
    pub state: u8,
    pub yaw_units: u16,
    pub position: Vec3,
    pub height: f32,
}

/// Wrapped bearing (angle units, 0 = +Z, quarter turn = +X) from `from` to `to`.
pub fn bearing_units(from: Vec3, to: Vec3) -> u16 {
    let d = to - from;
    ((d.x.atan2(d.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16
}

/// Both face each other within +-45 degrees (0x2000) and the victim may be electrocuted.
pub fn victim_valid(attacker_yaw: u16, attacker: Vec3, v: &ElectroVictim) -> bool {
    let facing = |yaw: u16, from: Vec3, to: Vec3| (bearing_units(from, to).wrapping_sub(yaw) as i16).unsigned_abs() < 0x2000;
    v.can_be_electrocuted
        && !v.airborne
        && facing(attacker_yaw, attacker, v.position)
        && facing(v.yaw_units, v.position, attacker)
        && !matches!(v.state, 0x16 | 0x0c | 0x0a)
}

/// What the victim is told this tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VictimCommand {
    /// Enter 0x16 (electrocuted) with the attacker in +0x524.
    Electrocuted,
    /// +0x490 = 100.0, +0x5d0 = 0, enter 0xf (recoil); re-issued each tick until End is primary.
    Recoil,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ElectroOut {
    /// The point written to A+0x300 this tick (None = unset): the mover moves the actor by the whole
    /// gap to it and turns gravity off (0x406850, look-target-0x300.md). Not a look target.
    pub point: Option<Vec3>,
    pub victim: Option<VictimCommand>,
    pub exit: bool,
}

/// Electrocute attacker 0x15 (DroneForkLift).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Electrocute {
    /// Abort flag C+0x58 (tick A returns to state 0).
    pub abort: bool,
    /// Main timer C+0x80.
    pub main: f32,
    /// Start position C+0x70.
    pub start: Vec3,
    /// Victim C+0x84.
    pub victim: Option<u32>,
    pub main_entered: bool,
    /// Entry-tick lunge (init 0x455b52..0x455c0d) [Observed]: move direction A+0x690 = facing A+0x6a0 = d = victim
    /// position - body point, NOT normalised, speed fraction A+0x6b0 = 1.0; acts in the entry tick only (the next
    /// tick's zeroing ends it). The mover's facing copy 0x406c70 then sets the heading target A+0x600 to the full
    /// bearing toward the victim (`bearing`), which the heading seek follows on every ungated tick.
    pub lunge: Option<Vec3>,
    pub bearing: Option<u16>,
}

impl Electrocute {
    /// Init 0x4556d0. `body` = body point p (0x4026f0), `forward` = the actor's facing direction
    /// (the query centre is 3.5 units BEHIND it [Observed sign]), `candidates` from the radius-36
    /// sphere query (mask 0x200). Returns the state and the new actual yaw (the one-tick turn of at
    /// most dt*15360 units toward the victim; the unit-speed one-tick lunge is left to the host).
    pub fn init(anim: &mut impl Anim, position: Vec3, body: Vec3, forward: Vec3, yaw: u16, candidates: &[ElectroCandidate], dt: f32) -> (Self, u16) {
        let mut e = Self { start: position, ..Self::default() };
        anim.request("electric_start");
        let q = body + forward.normalize_or_zero() * -3.5 + Vec3::new(0.0, 3.0, 0.0);
        let mut best = (1e9f32, None);
        for c in candidates {
            if (c.position - q).length() > 36.0 {
                continue;
            }
            let d2 = (c.position - body).length_squared();
            if d2 < best.0 {
                best = (d2, Some(*c));
            }
        }
        let Some(v) = best.1 else {
            e.abort = true;
            return (e, yaw);
        };
        e.victim = Some(v.id);
        let want = bearing_units(body, v.position);
        e.lunge = Some(v.position - body);
        e.bearing = Some(want);
        let step = (dt * 15360.0) as i32;
        let delta = (want.wrapping_sub(yaw) as i16) as i32;
        let turned = yaw.wrapping_add(delta.clamp(-step, step) as i16 as u16);
        (e, turned)
    }

    /// Tick B 0x455d40 (tick A is the dispatcher, then the abort flag). `victim` = the victim now;
    /// `position` = the attacker position.
    pub fn tick(&mut self, anim: &mut impl Anim, attacker_yaw: u16, position: Vec3, victim: &ElectroVictim, dt: f32) -> ElectroOut {
        let mut out = ElectroOut::default();
        if self.abort {
            out.exit = true;
            return out;
        }
        let centre = victim.position + Vec3::new(0.0, victim.height * 0.75, 0.0);
        let t = centre - (centre - self.start).normalize_or_zero() * 0.5;
        if !self.main_entered {
            let has = anim.has("electric_start");
            // Until electric_start is the primary clip (its blend-in, ~0.2 s) the tick does nothing at all
            // [Observed, special-states.md "Electrocute details" (COMB-22)].
            if has && !anim.active("electric_start") {
                return out;
            }
            let progress = if has { anim.progress() } else { 1.0 };
            let w = if !has { 1.0 } else if progress < 0.5 { 0.0 } else { (progress - 0.5) * 2.0 };
            let m = self.start + (t - self.start) * progress;
            // Written only while Start is the primary clip (or requested without a clip).
            if !has || anim.active("electric_start") {
                out.point = Some(m * w + position * (1.0 - w));
            }
            if !victim_valid(attacker_yaw, position, victim) {
                self.abort = true;
                return out;
            }
            if !has || progress >= 1.0 {
                out.victim = Some(VictimCommand::Electrocuted);
                anim.request("electric_main");
                self.main_entered = true;
            }
            return out;
        }
        let main_primary = anim.active("electric_main");
        // Main: re-snapped to t each tick while Main is primary (or requested without a clip); End
        // writes nothing, so the point is unset and gravity returns.
        if main_primary || (self.main < 2.0 && !anim.has("electric_main")) {
            out.point = Some(t);
        }
        if self.main < 2.0 {
            if main_primary {
                self.main += dt;
            }
            return out;
        }
        if main_primary {
            // 0x456283: End is requested (and the victim told) only while Main is the primary clip.
            anim.request("electric_end");
            out.victim = Some(VictimCommand::Recoil);
        } else if anim.active("electric_end") && anim.progress() >= 1.0 {
            self.abort = true;
        }
        out
    }
}

/// Electrocuted victim 0x16 tick B 0x455660: face the attacker (factor 1 - 2^(-6.667 dt)).
pub fn electrocuted_heading(current: u16, attacker_yaw: u16, dt: f32) -> u16 {
    let alpha = 1.0 - 2.0f32.powf(-6.666_667 * dt);
    crate::facing::seek(current, attacker_yaw.wrapping_add(0x8000), alpha).unwrap_or(current)
}

/// Exit for every special without a self-exit (flail, charge, sonic, mad man): LAB hosts that
/// drive them from a player key leave when it is released.
pub fn lab_release_exit(held: bool) -> Step {
    if held { Step::default() } else { Step { next: Some(state::NORMAL), rewind: None } }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FakeAnim {
        active: &'static str,
        progress: f32,
        requested: Vec<String>,
    }

    impl Anim for FakeAnim {
        fn request(&mut self, group: &str) {
            self.requested.push(group.to_string());
        }
        fn force(&mut self, group: &str) {
            self.requested.push(group.to_string());
        }
        fn has(&self, _group: &str) -> bool {
            true
        }
        fn active(&self, group: &str) -> bool {
            self.active == group
        }
        fn progress(&self) -> f32 {
            self.progress
        }
        fn lock_before(&self) -> f32 {
            0.0
        }
    }

    #[test]
    fn flame_pitch_clamps_and_release_waits_at_the_loop_boundary() {
        let mut anim = FakeAnim { active: "special_flame", progress: 0.25, requested: vec![] };
        let mut attack = FlameAttack::init();
        let dt = 1.0 / 60.0;
        for (direction, pitch) in [(Vec3::Y, 8191), (Vec3::Z, 0), (-Vec3::Y, -8191)] {
            let out = attack.tick(&mut anim, true, Some(direction), dt);
            assert_eq!(out.pitch_target, Some(pitch));
            assert!(out.flame && out.slow_turn && out.flame_sound && !out.exit);
        }
        let elapsed = attack.timer;
        anim.progress = 1.0;
        let boundary = attack.tick(&mut anim, false, None, dt);
        assert!(boundary.flame && !boundary.exit);
        assert_eq!(boundary.pitch_target, None);
        assert_eq!(attack.timer, elapsed);
        anim.progress = 0.0;
        let released = attack.tick(&mut anim, false, Some(Vec3::Y), dt);
        assert!(released.exit && !released.flame && !released.slow_turn);
        assert_eq!(released.pitch_target, None);
        assert_eq!(anim.requested, ["special_flame"]);
    }

    #[test]
    fn megatron_flame_exits_after_a_fifth_of_a_second_released() {
        let mut a = FakeAnim { active: "special_flame", progress: 0.3, requested: vec![] };
        let mut m = MegatronFlame::init();
        assert!(m.tick(&mut a, true, 0.1).flame);
        let mut exits = 0;
        for i in 0..20 {
            if m.tick(&mut a, false, 0.03).exit {
                exits = i + 1;
                break;
            }
        }
        assert_eq!(exits, 7);
    }

    #[test]
    fn mad_man_slot_choice_and_leave() {
        let mut a = FakeAnim { active: "weapons_up", progress: 1.0, requested: vec![] };
        let mut m = MadMan::init(10.0);
        let o = m.tick(&mut a, true, true, true, false, Vec3::ZERO, 0.0, 0.016);
        assert!(o.charge_effect);
        assert_eq!(m.sub, 2);
        a.active = "weapons_fire";
        let shot = |m: &mut MadMan, a: &mut FakeAnim, f1, f2| m.tick(a, true, true, f1, f2, Vec3::ZERO, 0.0, 0.016).shot.map(|s| s.slot);
        assert_eq!(shot(&mut m, &mut a, true, false), Some(0));
        assert_eq!(shot(&mut m, &mut a, false, true), Some(1));
        assert_eq!(shot(&mut m, &mut a, true, true), Some(2));
        assert_eq!(shot(&mut m, &mut a, false, false), None);
        assert_eq!(m.sub, 3);
        a.active = "weapons_down";
        assert!(!m.tick(&mut a, true, true, false, false, Vec3::ZERO, 0.0, 0.016).exit);
        assert_eq!(m.sub, 0);
        // Not the boss category: ends at once.
        assert!(MadMan::init(1.0).tick(&mut a, false, true, false, false, Vec3::ZERO, 0.0, 0.016).exit);
    }

    #[test]
    fn electrocute_runs_start_main_end_and_recoils_the_victim() {
        let mut a = FakeAnim { active: "electric_start", progress: 0.0, requested: vec![] };
        let victim_pos = Vec3::new(0.0, 0.0, 6.0);
        let candidates = [ElectroCandidate { id: 7, position: victim_pos, height: 4.0 }];
        let (mut e, yaw) = Electrocute::init(&mut a, Vec3::ZERO, Vec3::ZERO, Vec3::Z, 0, &candidates, 1.0 / 60.0);
        assert_eq!(e.victim, Some(7));
        assert_eq!(yaw, 0);
        // Victim faces the attacker (yaw 0x8000 looks down -Z).
        let v = ElectroVictim { can_be_electrocuted: true, airborne: false, state: 0, yaw_units: 0x8000, position: victim_pos, height: 4.0 };
        a.progress = 0.4;
        // First half of Start: the point is the drone itself (gap 0, gravity off).
        assert_eq!(e.tick(&mut a, 0, Vec3::ZERO, &v, 0.016).point, Some(Vec3::ZERO));
        a.progress = 1.0;
        assert_eq!(e.tick(&mut a, 0, Vec3::ZERO, &v, 0.016).victim, Some(VictimCommand::Electrocuted));
        a.active = "electric_main";
        let mut ticks = 0;
        while e.main < 2.0 {
            assert_eq!(e.tick(&mut a, 0, Vec3::ZERO, &v, 0.25).victim, None);
            ticks += 1;
        }
        assert_eq!(ticks, 8);
        assert_eq!(e.tick(&mut a, 0, Vec3::ZERO, &v, 0.1).victim, Some(VictimCommand::Recoil));
        a.active = "electric_end";
        a.progress = 1.0;
        e.tick(&mut a, 0, Vec3::ZERO, &v, 0.1);
        assert!(e.tick(&mut a, 0, Vec3::ZERO, &v, 0.1).exit);
        // A victim facing away is refused during Start.
        let away = ElectroVictim { yaw_units: 0, ..v };
        assert!(!victim_valid(0, Vec3::ZERO, &away));
        // Nobody in range: abort.
        let (e, _) = Electrocute::init(&mut a, Vec3::ZERO, Vec3::ZERO, Vec3::Z, 0, &[ElectroCandidate { id: 1, position: Vec3::new(0.0, 0.0, 60.0), height: 1.0 }], 0.016);
        assert!(e.abort);
    }

    #[test]
    fn boom_ring_fires_five_growing_pulses() {
        let mut r = BoomRing::start(Vec3::ZERO);
        let mut radii = Vec::new();
        for _ in 0..120 {
            if let Some(x) = r.tick(1.0 / 60.0) {
                radii.push(x);
            }
        }
        assert_eq!(radii, vec![10.0, 28.0, 46.0, 64.0, 82.0]);
        assert!(!r.active);
    }
}

#[cfg(test)]
mod flail_proximity_tests {
    use super::Flail;

    #[test]
    fn normal_mode_stands_within_20_units() {
        let mut f = Flail::init(108.0).with_wary(8, 1.0);
        f.proximity(19.9 * 19.9, 1.0 / 60.0);
        assert!(f.hold);
        f.proximity(20.0 * 20.0, 1.0 / 60.0);
        assert!(!f.hold);
    }

    #[test]
    fn wary_mode_alternates_three_seconds_inside_30() {
        let mut f = Flail::init(51.65).with_wary(11, 1.0);
        assert!(f.wary);
        let dt = 1.0 / 60.0;
        f.proximity(25.0 * 25.0, dt);
        assert!(f.hold, "stands on entering 30");
        let mut flips = Vec::new();
        let mut last = f.hold;
        for k in 1..=600 {
            f.proximity(25.0 * 25.0, dt);
            if f.hold != last {
                flips.push(k);
                last = f.hold;
            }
        }
        assert_eq!(flips.len(), 3, "{flips:?}");
        assert!((flips[1] - flips[0]) as i32 - 180 <= 1);
        f.proximity(31.0 * 31.0, dt);
        assert!(!f.hold && f.wary_timer == 0.0);
        assert!(Flail::init(108.0).with_wary(8, 0.5).wary);
    }
}
