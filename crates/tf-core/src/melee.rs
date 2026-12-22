//! Native actor melee states (private actor-states.md 1-2 and 6): the player input word bits
//! these states read, the double-flick dodge detector, the end threshold T, melee combo (state 4),
//! block (0xc) and its counter (0xd), dodge (0xa) and light recoil (0xf: recoil1 / recoil2).
//! Engine-free: the host supplies the animation queries through [`Anim`] and owns movement,
//! heading, sounds, hit events (GENERAL events in the clips) and the dispatcher order.
use crate::firing::Lcg;

/// Actor input word `A+0x684` bits used here (player builder 0x446da0).
pub mod input {
    /// Attack press (pad mask 0x80).
    pub const ATTACK: u32 = 0x02;
    pub const FIRE1: u32 = 0x08;
    pub const FIRE2: u32 = 0x10;
    /// Double-flick of the stick ([`FlickDetector`]).
    pub const DODGE: u32 = 0x100;
    /// Block held (both bits come from the same held button for the player).
    pub const BLOCK: u32 = 0x200;
    pub const BLOCK_HELD: u32 = 0x400;
    /// Kick request: set by AI only (player kicks are contextual).
    pub const KICK: u32 = 0x2000;
    pub const JUMP: u32 = 0x8000;
}

/// Ability bits in definition +0x1b4 (EnableAbility parser 0x4084c0).
pub mod ability {
    pub const BLOCK: u32 = 0x20;
    pub const KICK: u32 = 0x80;
    pub const PUNCH: u32 = 0x100;
    pub const DODGE: u32 = 0x2000;
    pub const KICK_TO_PUNCH: u32 = 0x20_0000;
    pub const PREVENT_RECOIL: u32 = 0x2000_0000;
}

/// Actor state ids (factory 0x4263d0).
pub mod state {
    pub const NORMAL: u8 = 0;
    pub const MELEE: u8 = 4;
    pub const DODGE: u8 = 0xa;
    pub const BLOCK: u8 = 0xc;
    pub const COUNTER: u8 = 0xd;
    pub const RECOIL: u8 = 0xf;
    pub const DEATH: u8 = 0x10;
    pub const FALL: u8 = 0x14;
}

/// Combo node array 0x6b5cc0 as a binary heap: hit 1 -> 2a | 2b; 2a -> 3a | 3b; 2b -> 3c | 3d.
pub const COMBO: [&str; 7] = [
    "punchcombo1", "punchcombo2a", "punchcombo2b", "punchcombo3a", "punchcombo3b", "punchcombo3c", "punchcombo3d",
];
pub const KICK1: &str = "kick1";
pub const KICK_TO_COMBO: &str = "kick1tocombo2a";
pub const DODGE_GROUP: &str = "strafe_dodge_n";

/// Animation queries of the robot controller.
pub trait Anim {
    /// Request a group, honouring the animation lock (0x402460).
    fn request(&mut self, group: &str);
    /// Force-request (flags 5, lock ignored).
    fn force(&mut self, group: &str);
    fn has(&self, group: &str) -> bool;
    /// 0x4027e0 without blend: requested with no clip, or the group's clip is primary.
    fn active(&self, group: &str) -> bool;
    /// 0x402880: primary progress (1.0 when the requested group has no clip).
    fn progress(&self) -> f32;
    /// Primary entry LOCKBEFORE as a fraction of the clip (0x40e830), <= 0 when unset.
    fn lock_before(&self) -> f32;
}

/// End threshold T: 1.0, or the entry's LOCKBEFORE when the stick is pushed past 0.5 (so pushing
/// the stick cancels a move at its lock point; an idle stick plays it out).
pub fn end_threshold(stick: f32, lock_before: f32) -> f32 {
    if stick > 0.5 && lock_before > 0.0 { lock_before } else { 1.0 }
}

/// 16-bit signed angle difference (0x4abf30).
pub fn wrap16(v: i32) -> i32 {
    let v = v & 0xffff;
    if v > 0x8000 { v - 0x10000 } else { v }
}

/// Player dodge detector (0x4471c0.., globals timer 0x6faf60 and last direction 0x6faf64): a
/// flick past 0.75 arms -0.3 s; releasing below 0.2 inside that window arms +0.3 s; a second flick
/// within it and within +-45 degrees (0x2000 units) of the first sets the dodge bit.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FlickDetector {
    pub timer: f32,
    pub last: i32,
}

impl FlickDetector {
    /// `direction` = atan2(stick x, stick z) in 16-bit units (0x61dd10). Returns the dodge bit.
    pub fn update(&mut self, magnitude: f32, direction: i32, dt: f32) -> bool {
        if self.timer > 0.0 {
            self.timer -= dt;
            if self.timer < 0.0 {
                self.timer = 0.0;
            }
        } else if self.timer < 0.0 {
            self.timer += dt;
            if self.timer > 0.0 {
                self.timer = 0.0;
            }
        }
        let mut dodge = false;
        if magnitude > 0.75 {
            if self.timer > 0.0 {
                let d = wrap16(self.last - direction);
                dodge = d > -0x2000 && d < 0x2000;
            }
            self.last = direction;
            self.timer = f32::from_bits(0xbe99_999a);
        } else if self.timer < 0.0 && magnitude < 0.2 {
            self.timer = f32::from_bits(0x3e99_999a);
        }
        dodge
    }
}

/// Per-tick inputs common to the states.
pub struct Ctx<'a> {
    pub input: u32,
    /// Stick magnitude `A+0x660`.
    pub stick: f32,
    pub dt: f32,
    /// Definition +0x1b4 ability bits.
    pub abilities: u32,
    pub player: bool,
    pub holding: bool,
    /// `A+0x628 & 0x20000000`: toggled by each combo, chooses 2a (set) or 2b.
    pub alternate: &'a mut bool,
    /// The game's shared random generator 0x618540.
    pub rng: &'a mut Lcg,
}

impl Ctx<'_> {
    fn has(&self, bit: u32) -> bool {
        self.abilities & bit != 0
    }
    fn pressed(&self, bit: u32) -> bool {
        self.input & bit != 0
    }
}

/// Result of a tick: a state switch request and/or a clip rewind (dodge roll chain).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Step {
    pub next: Option<u8>,
    /// New progress for the primary clip.
    pub rewind: Option<f32>,
}

impl Step {
    fn to(state: u8) -> Self {
        Self { next: Some(state), rewind: None }
    }
}

/// Melee combo state 4 (vtable 0x680cc0).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Melee {
    pub first: &'static str,
    pub started: bool,
    pub kick: bool,
    pub pending: Option<&'static str>,
    pub buffered: Option<&'static str>,
    pub third_hits: u32,
}

impl Melee {
    /// Init 0x43afc0. `auto_kick` is the host's result of the contextual kick test (kickable
    /// object ahead and no live enemy actor near), consulted only for Punch + Kick on attack.
    pub fn init(ctx: &Ctx, auto_kick: bool) -> Self {
        let kick = ctx.has(ability::KICK)
            && (ctx.pressed(input::KICK) || !ctx.has(ability::PUNCH) || (ctx.pressed(input::ATTACK) && auto_kick));
        let first = if ctx.pressed(input::ATTACK) && kick { KICK1 } else { COMBO[0] };
        Self { first, started: false, kick, pending: None, buffered: None, third_hits: 0 }
    }

    /// Tick A 0x40e930: request the first group until it is primary.
    pub fn tick_a(&mut self, anim: &mut impl Anim) {
        if !self.started {
            if anim.active(self.first) {
                self.started = true;
            } else {
                anim.request(self.first);
            }
        }
    }

    fn third(after: &str, rng: &mut Lcg) -> &'static str {
        let high = rng.next() > 0.5;
        match (after == COMBO[1], high) {
            (true, true) => COMBO[3],
            (true, false) => COMBO[4],
            (false, true) => COMBO[5],
            (false, false) => COMBO[6],
        }
    }

    /// Tick B 0x451930 (homing/turn is host work).
    pub fn tick_b(&mut self, ctx: &mut Ctx, anim: &mut impl Anim) -> Step {
        if ctx.has(ability::BLOCK) && ctx.pressed(input::BLOCK) && !ctx.holding {
            return Step::to(state::BLOCK);
        }
        if !self.started {
            return Step::default();
        }
        let t = end_threshold(ctx.stick, anim.lock_before());
        let press = ctx.pressed(input::ATTACK);
        if self.kick {
            if self.pending.is_none() && anim.progress() >= t {
                return Step::to(state::NORMAL);
            }
            if press {
                if ctx.has(ability::PUNCH) && ctx.has(ability::KICK_TO_PUNCH) && anim.active(KICK1) {
                    self.pending = Some(KICK_TO_COMBO);
                } else if anim.active(KICK_TO_COMBO) {
                    self.pending = Some(COMBO[1]);
                    self.kick = false;
                }
            }
        } else {
            let hit2_pending = self.pending.is_some_and(|p| (p == COMBO[1] || p == COMBO[2]) && !anim.active(p));
            if hit2_pending {
                if press && self.buffered.is_none() {
                    self.buffered = Some(Self::third(self.pending.unwrap(), ctx.rng));
                    self.third_hits += 1;
                }
            } else if self.pending.is_none() {
                if let Some(b) = self.buffered.take() {
                    self.pending = Some(b);
                } else if anim.progress() >= t {
                    return Step::to(state::NORMAL);
                } else if press {
                    if anim.active(COMBO[0]) {
                        self.pending = Some(if *ctx.alternate { COMBO[1] } else { COMBO[2] });
                        *ctx.alternate = !*ctx.alternate;
                    } else if anim.active(COMBO[1]) || anim.active(COMBO[2]) {
                        let after = if anim.active(COMBO[1]) { COMBO[1] } else { COMBO[2] };
                        self.pending = Some(Self::third(after, ctx.rng));
                        self.third_hits += 1;
                    }
                }
            }
        }
        if let Some(p) = self.pending {
            if anim.active(p) {
                self.pending = None;
            } else {
                anim.request(p);
            }
        }
        Step::default()
    }
}

/// Block 0xc (and special block 0x19 with `special`), vtable 0x680d60. Blocking switches the body to
/// the blocking susceptibility set (blocked hits deal zero damage) — host side.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Block {
    /// Start-up timer `C+0x64` (0.3 s): hits in it still knock the blocker.
    pub startup: f32,
    pub counter: Option<&'static str>,
    first_tick: bool,
    pub special: bool,
    /// Block-recoil sub-state `C+0x5c` (init: 1 for DroneCement, category 24, else 0; only DroneCement moves it).
    pub sub: u8,
}

impl Block {
    /// Init 0x4545f0 (the host force-requests the idle group and plays the block sound).
    pub fn init(special: bool) -> Self {
        Self { startup: 0.3, counter: None, first_tick: true, special, sub: 0 }
    }

    /// Init with the category: DroneCement (24) starts its block-recoil sub-state machine at 1.
    pub fn init_for(special: bool, category: u8) -> Self {
        Self { sub: u8::from(category == 24), ..Self::init(special) }
    }

    /// Hit notify 0x410740 with flag 1 (a blocked, zero-damage hit) [Observed, byte map 0x41077c]: sub 1/2/7/8/9 ->
    /// 3 (blockrecoil1), 3..6 -> 7 (blockrecoil2), so successive blocked hits alternate. Sub 0 never moves.
    pub fn notify(&mut self) {
        self.sub = match self.sub {
            1 | 2 | 7 | 8 | 9 => 3,
            3..=6 => 7,
            s => s,
        };
    }

    /// Tick A 0x4105a0 (player counter request on any attack press).
    pub fn tick_a(&mut self, ctx: &Ctx) {
        self.startup -= ctx.dt;
        if ctx.player && ctx.pressed(input::ATTACK) {
            self.counter = Some(if self.special { "specialmove_block_counter" } else { "blockcounter" });
        } else if !ctx.player && self.sub != 0 {
            // AI DroneCement: the counter request C+0x2c is always set (0xf); tick B still needs an attack press.
            self.counter = Some("blockcounter");
        }
    }

    /// Tick B 0x410790 [Observed]. After the first tick, sub 0 requests block (special: specialmove_block). The
    /// DroneCement sub-state machine (jump table 0x410a0c): 1 requests blockidle; 3 requests blockrecoil1 and goes to
    /// 4 once it is the primary clip; 4 keeps it until progress >= 1.0, then 6 and blockidle; 7 / 8 the same with
    /// blockrecoil2, ending in 2; 2, 5, 6 request nothing. Then, only while a block clip (block,
    /// specialmove_block, blockidle) is primary or the requested one has no clip: block released -> state 0;
    /// special block and input 0x40000 -> state 0; a counter request -> DroneCement needs an attack press (0x02),
    /// other normal blocks counter at once, special block never.
    pub fn tick_b(&mut self, ctx: &Ctx, anim: &mut impl Anim) -> Step {
        let group = if self.special { "specialmove_block" } else { "block" };
        if std::mem::take(&mut self.first_tick) {
            // First tick: the init's idle request stands.
        } else if self.sub == 0 {
            anim.request(group);
        }
        match self.sub {
            1 => anim.request("blockidle"),
            3 | 7 => {
                let g = if self.sub == 3 { "blockrecoil1" } else { "blockrecoil2" };
                anim.request(g);
                if anim.active(g) {
                    self.sub += 1;
                }
            }
            4 | 8 => {
                let g = if self.sub == 4 { "blockrecoil1" } else { "blockrecoil2" };
                anim.request(g);
                if anim.progress() >= 1.0 {
                    self.sub = if self.sub == 4 { 6 } else { 2 };
                    anim.request("blockidle");
                }
            }
            _ => {}
        }
        let in_block = anim.active(group) || anim.active("blockidle") || !anim.has(group);
        if in_block {
            if !ctx.pressed(input::BLOCK_HELD) {
                return Step::to(state::NORMAL);
            }
            if self.counter.is_some() && !self.special {
                if self.sub == 0 || ctx.pressed(input::ATTACK) {
                    return Step::to(state::COUNTER);
                }
            }
        }
        Step::default()
    }

    /// Hit query 0x4106c0: 1 = take the reaction, 3 = take it only for kinds 1/2, 0 = none.
    /// `heavy` = the pending reaction is recoilveryhard / recoilhitwall / flybackinair.
    pub fn hit_query(&self, kind: u32, heavy: bool, prevent_recoil: bool, forced: bool) -> u8 {
        let r = heavy || self.startup > 0.0;
        if (2..=4).contains(&kind) && !prevent_recoil {
            if forced || r { 1 } else { 0 }
        } else if r {
            3
        } else {
            0
        }
    }
}

/// Block counter 0xd (vtable 0x680d88).
#[derive(Debug, Clone, PartialEq)]
pub struct Counter {
    pub group: &'static str,
}

impl Counter {
    pub fn tick(&mut self, ctx: &Ctx, anim: &mut impl Anim) -> Step {
        if !anim.active(self.group) {
            anim.request(self.group);
            return Step::default();
        }
        if anim.progress() >= end_threshold(ctx.stick, anim.lock_before()) {
            return Step::to(state::NORMAL);
        }
        Step::default()
    }
}

/// Dodge roll 0xa (vtable 0x680d10; SpecialPickup 0x1a uses the same controller).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Dodge {
    pub chained: bool,
    pub rolls: u32,
}

/// Re-entry cooldown written by the dodge exit (`C+0x48`, also gates strafe).
pub const DODGE_COOLDOWN: f32 = 0.3;

impl Dodge {
    /// Tick B 0x410200. `roll_times` = (SetDodgeStartRollTime, SetDodgeEndRollTime) when both are
    /// configured (`def+0x260 == 3`).
    pub fn tick_b(&mut self, ctx: &Ctx, anim: &mut impl Anim, roll_times: Option<(f32, f32)>) -> Step {
        anim.request(DODGE_GROUP);
        if !anim.active(DODGE_GROUP) {
            return Step::default();
        }
        let progress = anim.progress();
        if ctx.pressed(input::DODGE) && progress > 0.3 {
            self.chained = true;
        }
        if let (Some((start, end)), true) = (roll_times, self.chained) {
            if progress >= end {
                self.chained = false;
                self.rolls += 1;
                return Step { next: None, rewind: Some(progress - end + start) };
            }
        }
        if progress >= end_threshold(ctx.stick, anim.lock_before()) {
            return Step::to(state::NORMAL);
        }
        Step::default()
    }
}

/// Recoil group for a reaction level through RecoilTypes (def+0x34, 0x406e40).
pub fn recoil_group(recoil_types: &[i32; 5], level: usize, special_impact: bool) -> Option<&'static str> {
    if special_impact {
        return Some("flybackinair");
    }
    match recoil_types.get(level).copied().unwrap_or(0) {
        1 => Some("recoil1"),
        2 => Some("recoil2"),
        3 | 4 => Some("flybackinair"),
        _ => None,
    }
}

/// Recoil / flyback state 0xf (tick B 0x467ed0 rows).
#[derive(Debug, Clone, PartialEq)]
pub struct Recoil {
    pub group: &'static str,
    /// Re-hit window `C+0x6c`: 0.15 s (recoil1) / 0.1 s (recoil2).
    pub window: f32,
    /// Damage accumulated in the window `C+0x70`.
    pub window_damage: f32,
    /// Minimum flight time `C+0x64` (0.35 s) and lie time `C+0x68`.
    pub min_flight: f32,
    pub lie: f32,
    /// Groups this recoil passed through (diagnostics).
    pub visited: Vec<&'static str>,
    /// AI get-up request `C+0x58 & 4` (recoil query step 3; cleared by init 0x467b96).
    pub get_up: bool,
    /// A wall hit this tick: the new facing (back to the wall, A+0x5fe / A+0x600 from yaw(-n)) and the
    /// camera shake 0x462300 (1, 1, 0.7, 0.75) for the host.
    pub face: Option<glam::Vec3>,
    pub wall_shake: bool,
    /// recoilhitwall: time without a wall (0.8 s -> state 0).
    pub no_wall: f32,
}

/// Host facts the flyback rows read.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FlybackFacts {
    pub grounded: bool,
    /// Physics body speed (airborne-but-stopped test).
    pub body_speed: f32,
    pub alive: bool,
    /// FlyBackLandOnFeet (+0x1b4 0x80000000) and HasFlyBackIntoRecover (+0x1b8 0x8).
    pub land_on_feet: bool,
    pub into_recover: bool,
    /// The flight-direction wall ray (0x467ed0 flyback branch, 0x468924..0x468b4d): from A+0x920 + 3 up
    /// along the flight heading C+0x30 (away from the hit source), length max(2, capsule radius), mask 3,
    /// only while the clip time is in (2, RecoilHitWallEndFrame) and the character has recoilhitwall:
    /// the hit normal when |n.y| < 0.2.
    pub wall: Option<glam::Vec3>,
    /// The flight direction (horizontal unit) the ray used.
    pub flight_dir: glam::Vec3,
    /// recoilhitwall: the clip time against HitWallInterruptFrame (def+0x1fc).
    pub clip_frame: f32,
    pub wall_interrupt_frame: f32,
    /// Horizontal body speed 0x4379c0 (the death rows' "stopped" test, <= 1.0).
    pub horizontal_speed: f32,
    /// Health > 0 (flybackdie's player exit); `alive` is health > 1.0.
    pub health_positive: bool,
    /// Category 24 / 25 (DroneCement): no flybackdie from the air.
    pub no_air_death: bool,
    /// A+0x998 (robot entity +0x68, read only by these rows) [meaning OPEN: flyback-chain.md 4;
    /// LAB: false until measured live].
    pub ground_object: bool,
    /// Body vertical speed A+0xa14 (the fall exit).
    pub body_vy: f32,
}

/// Flyback launch 0x405350 from init 0x467b20: direction (-facing, up) normalized, scaled by the
/// impulse table entry and FLYBACKFORCE (def+0x370); `up` = def+0x374 or 0.5. Returned as the
/// velocity to add to the actor and its body. `facing` is the horizontal unit facing.
pub fn flyback_launch(facing: glam::Vec3, up: Option<f32>, force: f32, table: f32) -> glam::Vec3 {
    let d = glam::Vec3::new(-facing.x, up.unwrap_or(0.5), -facing.z);
    let length = ((d.x * d.x + d.y * d.y) + d.z * d.z).sqrt();
    let unit = if length > 0.0 { d * (1.0 / length) } else { glam::Vec3::ZERO };
    unit * (table * force)
}

impl Recoil {
    /// Init 0x467b20 (light groups; the host force-requests the group and faces the attacker).
    pub fn init(group: &'static str) -> Self {
        let window = match group {
            "recoil1" => 0.15,
            "recoil2" => 0.1,
            _ => 0.0,
        };
        Self { group, window, window_damage: 0.0, min_flight: 0.35, lie: 0.0, visited: vec![group], get_up: false, face: None, wall_shake: false, no_wall: 0.0 }
    }

    fn go(&mut self, group: &'static str, anim: &mut impl Anim) {
        self.group = group;
        self.visited.push(group);
        anim.force(group);
    }

    /// Flyback rows of tick B 0x467ed0 (flyback-chain.md): the flight exits, the flight-time death and
    /// wall tests, the death rows (flybackhitfloor / flybackdie -> state 0x10) and the get-up chain.
    pub fn flyback_tick(&mut self, ctx: &Ctx, anim: &mut impl Anim, facts: FlybackFacts) -> Step {
        if !anim.active(self.group) {
            anim.force(self.group);
            return Step::default();
        }
        let progress = anim.progress();
        match self.group {
            "flybackinair" => {
                // 0x468527..0x468b57: the exits read C+0x64 before this tick's decrement (0x468595);
                // the dead test and the wall ray also run inside the 0.35 s window.
                let mut flying = self.min_flight > 0.0;
                if !flying {
                    if !ctx.player && !facts.alive && facts.ground_object {
                        self.go("flybackhitfloor", anim);
                    } else if facts.grounded {
                        let land = if anim.has("flybackplayerland") && facts.alive && ctx.player {
                            "flybackplayerland"
                        } else {
                            "flybackhitfloor"
                        };
                        self.go(land, anim);
                    } else if facts.body_speed < 1.0 {
                        self.go("flybackrecover", anim);
                    } else {
                        flying = true;
                    }
                }
                if flying {
                    if !facts.alive && !facts.no_air_death {
                        // 0x468900: dead in flight -> flybackdie (C+0x28 = 0x71).
                        self.go("flybackdie", anim);
                    } else if anim.has("recoilhitwall") {
                        if let Some(n) = facts.wall {
                            // Still flying into a wall: face away from it; head-on (n . d < -0.875,
                            // 0x683cec) -> recoilhitwall (0x2a), glancing -> flybackrecover (0x72).
                            let d = facts.flight_dir;
                            let dot = n.x * d.x + n.z * d.z;
                            self.face = Some(glam::Vec3::new(n.x, 0.0, n.z).normalize_or_zero());
                            self.wall_shake = true;
                            if dot < -0.875 {
                                self.go("recoilhitwall", anim);
                            } else {
                                self.go("flybackrecover", anim);
                            }
                        } else if facts.ground_object && facts.body_vy < -1.0 {
                            // 0x468b57: no wall, a ground object and falling faster than 1 m/s -> fall.
                            return Step::to(state::FALL);
                        }
                    }
                }
                if self.min_flight > 0.0 {
                    self.min_flight -= ctx.dt;
                }
            }
            "recoilhitwall" => {
                // Clip time past HitWallInterruptFrame or the clip done -> state 0; 0.8 s without the
                // wall -> state 0 [the forced C+0x1c group OPEN].
                if facts.wall.is_none() {
                    self.no_wall += ctx.dt;
                } else {
                    self.no_wall = 0.0;
                }
                if progress >= 1.0 || facts.clip_frame > facts.wall_interrupt_frame || self.no_wall >= 0.8 {
                    return Step::to(state::NORMAL);
                }
            }
            "flybackhitfloor" => {
                if !ctx.player && !facts.alive {
                    // 0x4680d4: a dead AI dies once on the ground and stopped, or with a ground object
                    // (A+0x62c 0x20 off / 0x40 on, state 0x10); otherwise it stays.
                    if facts.ground_object || (facts.grounded && facts.horizontal_speed <= 1.0) {
                        return Step::to(state::DEATH);
                    }
                    return Step::default();
                }
                let lock = anim.lock_before();
                let t = if lock > 0.0 { lock } else { 1.0 };
                if progress >= t {
                    if ctx.player && !facts.alive {
                        // 0x4681e8: the dead player goes on to flybackdie.
                        self.go("flybackdie", anim);
                        return Step::default();
                    }
                    if facts.land_on_feet {
                        return Step::to(state::NORMAL);
                    }
                    self.lie = if ctx.player { 2.0 } else { 3.0 };
                    let next = if facts.into_recover { "flybackintorecover" } else { "flybackrecover" };
                    self.go(next, anim);
                }
            }
            "flybackintorecover" => {
                // A hit on a lying AI asked to get up: flybackgetup now (0x467ed0).
                if self.get_up && !ctx.player {
                    self.go("flybackgetup", anim);
                } else if progress >= 1.0 {
                    self.go("flybackrecover", anim);
                }
            }
            "flybackrecover" => {
                if ctx.player {
                    self.lie = 0.0;
                }
                if self.get_up {
                    self.go("flybackgetup", anim);
                    return Step::default();
                }
                self.lie -= ctx.dt;
                if self.lie <= 0.0 {
                    self.go("flybackgetup", anim);
                }
            }
            "flybackgetup" => {
                if progress >= 1.0 {
                    return Step::to(state::NORMAL);
                }
            }
            "flybackplayerland" => {
                if progress >= end_threshold(ctx.stick, anim.lock_before()) {
                    return Step::to(state::NORMAL);
                }
            }
            "flybackdie" => {
                // 0x467fd9 (C+0x3c |= 0x10: the host reads the flybackdie clip). Player: the clip done
                // and health > 0. AI: on the ground and stopped, a ground object, or the clip done.
                if ctx.player {
                    if progress >= 1.0 && facts.health_positive {
                        return Step::to(state::DEATH);
                    }
                } else if (facts.grounded && facts.horizontal_speed <= 1.0) || facts.ground_object || progress >= 1.0 {
                    return Step::to(state::DEATH);
                }
            }
            _ => {}
        }
        Step::default()
    }

    pub fn heavy(&self) -> bool {
        matches!(self.group, "recoilveryhard" | "recoilhitwall") || self.group.starts_with("flyback")
    }

    /// Tick A 0x40fe20: window countdown; light recoils can be blocked out of (the player at
    /// any time, others from progress 0.8).
    pub fn tick_a(&mut self, ctx: &Ctx, anim: &impl Anim) -> Step {
        self.window -= ctx.dt;
        if !self.heavy()
            && ctx.has(ability::BLOCK)
            && ctx.pressed(input::BLOCK)
            && (ctx.player || anim.progress() >= 0.8)
        {
            return Step::to(state::BLOCK);
        }
        Step::default()
    }

    /// Tick B rows recoil1 / recoil2 / recoilveryhard: leave at progress >= T.
    pub fn tick_b(&mut self, ctx: &Ctx, anim: &mut impl Anim) -> Step {
        if !anim.active(self.group) {
            anim.force(self.group);
            return Step::default();
        }
        if anim.progress() >= end_threshold(ctx.stick, anim.lock_before()) {
            return Step::to(state::NORMAL);
        }
        Step::default()
    }

    /// Hit query 0x453f20 for a re-hit: returns (code, upgrade to recoil2).
    pub fn hit_query(&mut self, kind: u32, damage: f32, anim: &impl Anim) -> (u8, bool) {
        self.hit_query_active(kind, damage, anim.active(self.group))
    }

    /// 0x453f20 with the group's activity given by the host; on an upgrade the caller switches the
    /// running group (`upgrade`).
    pub fn hit_query_active(&mut self, kind: u32, damage: f32, active: bool) -> (u8, bool) {
        if self.heavy() {
            return (0, false);
        }
        if self.window > 0.0 {
            self.window_damage += damage;
            let upgrade = self.group == "recoil1" && self.window_damage > 60.0 && (3..=4).contains(&kind);
            return (3, upgrade);
        }
        (u8::from(active), false)
    }

    /// Hit notify 0x410020: while the window runs, add this hit's raw damage `A+0x490` (any kind).
    pub fn notify(&mut self, raw: f32) {
        if self.window > 0.0 {
            self.window_damage += raw;
        }
    }

    /// 0x453f20 after the notify (the window sum already holds this hit).
    pub fn query_after_notify(&mut self, kind: u32, active: bool) -> (u8, bool) {
        if self.heavy() {
            return (0, false);
        }
        if self.window > 0.0 {
            let upgrade = self.group == "recoil1" && self.window_damage > 60.0 && (3..=4).contains(&kind);
            return (3, upgrade);
        }
        (u8::from(active), false)
    }

    /// Recoil query 0x453f20 step 3 (0x45404d), after the window / clip tests answered 0: an AI (not
    /// player-controlled) lying in flybackintorecover / flybackrecover (that group active) sets the
    /// get-up request; returns true for melee kinds 3 / 4, whose caller then stores the face-the-player
    /// heading on the actor when the player is within 7.5 (3-D, strict). The hit is refused either way.
    pub fn ai_get_up(&mut self, kind: u32, active: bool, player: bool) -> bool {
        if player || !active || !matches!(self.group, "flybackintorecover" | "flybackrecover") {
            return false;
        }
        self.get_up = true;
        matches!(kind, 3 | 4)
    }

    /// Re-hit upgrade recoil1 -> recoil2 (C+0x28 and the request := 0x24); the tick forces the clip.
    pub fn upgrade(&mut self) {
        self.group = "recoil2";
        self.visited.push("recoil2");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake {
        primary: &'static str,
        requested: Option<String>,
        progress: f32,
        lock: f32,
        groups: Vec<&'static str>,
    }

    impl Anim for Fake {
        fn request(&mut self, group: &str) {
            self.requested = Some(group.to_string());
        }
        fn force(&mut self, group: &str) {
            self.requested = Some(group.to_string());
        }
        fn has(&self, group: &str) -> bool {
            self.groups.contains(&group)
        }
        fn active(&self, group: &str) -> bool {
            self.primary == group
        }
        fn progress(&self) -> f32 {
            self.progress
        }
        fn lock_before(&self) -> f32 {
            self.lock
        }
    }

    fn fake(primary: &'static str) -> Fake {
        Fake { primary, requested: None, progress: 0.0, lock: 1.0, groups: COMBO.to_vec() }
    }

    #[test]
    fn combo_chains_alternates_and_buffers_the_third_hit() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let abilities = ability::PUNCH | ability::KICK | ability::BLOCK;
        let mut ctx = Ctx { input: input::ATTACK, stick: 0.0, dt: 1.0 / 60.0, abilities, player: true, holding: false, alternate: &mut alt, rng: &mut rng };
        let mut m = Melee::init(&ctx, false);
        assert_eq!(m.first, COMBO[0]);
        let mut a = fake("idle");
        m.tick_a(&mut a);
        assert_eq!(a.requested.as_deref(), Some(COMBO[0]));
        a.primary = COMBO[0];
        m.tick_a(&mut a);
        assert!(m.started);
        // Press during hit 1 queues 2b (alternate clear), toggles the alternation.
        ctx.input = input::ATTACK;
        m.tick_b(&mut ctx, &mut a);
        assert_eq!(m.pending, Some(COMBO[2]));
        assert!(*ctx.alternate);
        // A second press while 2b is pending buffers hit 3 (3c or 3d).
        m.tick_b(&mut ctx, &mut a);
        assert!(matches!(m.buffered, Some(g) if g == COMBO[5] || g == COMBO[6]));
        // No exit while something is pending, even at the clip end.
        ctx.input = 0;
        a.progress = 1.0;
        assert_eq!(m.tick_b(&mut ctx, &mut a).next, None);
        // 2b starts: pending clears, the buffered third hit becomes pending.
        a.primary = COMBO[2];
        a.progress = 0.0;
        m.tick_b(&mut ctx, &mut a);
        m.tick_b(&mut ctx, &mut a);
        assert!(m.pending.is_some_and(|g| g == COMBO[5] || g == COMBO[6]));
        // Next combo starts with 2a.
        let mut m2 = Melee::init(&ctx, false);
        m2.started = true;
        let mut b = fake(COMBO[0]);
        ctx.input = input::ATTACK;
        m2.tick_b(&mut ctx, &mut b);
        assert_eq!(m2.pending, Some(COMBO[1]));
    }

    #[test]
    fn stick_cancels_at_lockbefore_and_block_interrupts() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let mut ctx = Ctx { input: 0, stick: 1.0, dt: 1.0 / 60.0, abilities: ability::PUNCH | ability::BLOCK, player: true, holding: false, alternate: &mut alt, rng: &mut rng };
        let mut m = Melee { first: COMBO[0], started: true, ..Default::default() };
        let mut a = fake(COMBO[0]);
        a.lock = 0.6;
        a.progress = 0.61;
        assert_eq!(m.tick_b(&mut ctx, &mut a).next, Some(state::NORMAL));
        ctx.stick = 0.0;
        assert_eq!(m.tick_b(&mut ctx, &mut a).next, None);
        ctx.input = input::BLOCK;
        assert_eq!(m.tick_b(&mut ctx, &mut a).next, Some(state::BLOCK));
    }

    #[test]
    fn double_flick_sets_the_dodge_bit() {
        let mut f = FlickDetector::default();
        let dt = 1.0 / 60.0;
        assert!(!f.update(1.0, 0x1000, dt));
        assert!(!f.update(0.0, 0, dt), "release arms the window");
        assert!(f.timer > 0.0);
        assert!(f.update(1.0, 0x1800, dt), "second flick within 45 degrees");
        // Opposite direction does not dodge.
        let mut g = FlickDetector::default();
        g.update(1.0, 0, dt);
        g.update(0.0, 0, dt);
        assert!(!g.update(1.0, 0x8000, dt));
        // Too slow a release (held > 0.3 s after the last flick frame is fine, but a release
        // more than 0.3 s after the flick does not arm).
        let mut h = FlickDetector::default();
        h.update(1.0, 0, dt);
        for _ in 0..30 {
            h.update(0.5, 0, dt);
        }
        h.update(0.0, 0, dt);
        assert!(!h.update(1.0, 0, dt));
    }

    #[test]
    fn drone_cement_block_recoils_alternate_on_blocked_hits() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let ctx = Ctx { input: input::BLOCK | input::BLOCK_HELD, stick: 0.0, dt: 1.0 / 60.0, abilities: ability::BLOCK, player: false, holding: false, alternate: &mut alt, rng: &mut rng };
        let mut b = Block::init_for(false, 24);
        assert_eq!(b.sub, 1);
        let mut a = fake("blockidle");
        a.groups.extend(["block", "blockidle", "blockrecoil1", "blockrecoil2"]);
        b.tick_a(&ctx);
        b.tick_b(&ctx, &mut a);
        b.tick_b(&ctx, &mut a);
        assert_eq!(a.requested.as_deref(), Some("blockidle"));
        // AI DroneCement always holds a counter request but needs an attack press to counter.
        assert!(b.counter.is_some());
        assert_eq!(b.tick_b(&ctx, &mut a).next, None);
        b.notify();
        assert_eq!(b.sub, 3);
        b.tick_b(&ctx, &mut a);
        assert_eq!(a.requested.as_deref(), Some("blockrecoil1"));
        a.primary = "blockrecoil1";
        b.tick_b(&ctx, &mut a);
        assert_eq!(b.sub, 4);
        a.progress = 1.0;
        b.tick_b(&ctx, &mut a);
        assert_eq!((b.sub, a.requested.as_deref()), (6, Some("blockidle")));
        b.notify();
        assert_eq!(b.sub, 7);
        a.primary = "blockrecoil2";
        b.tick_b(&ctx, &mut a);
        a.progress = 1.0;
        b.tick_b(&ctx, &mut a);
        assert_eq!(b.sub, 2);
        b.notify();
        assert_eq!(b.sub, 3, "recoils alternate 1, 2, 1");
        // Other categories never move.
        let mut c = Block::init_for(false, 3);
        c.notify();
        assert_eq!(c.sub, 0);
    }

    #[test]
    fn block_counters_and_releases() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let mut ctx = Ctx { input: input::BLOCK | input::BLOCK_HELD, stick: 0.0, dt: 0.1, abilities: ability::BLOCK, player: true, holding: false, alternate: &mut alt, rng: &mut rng };
        let mut b = Block::init(false);
        let mut a = fake("block");
        a.groups.push("block");
        b.tick_a(&ctx);
        assert_eq!(b.tick_b(&ctx, &mut a).next, None);
        assert_eq!(b.hit_query(3, false, false, false), 1, "inside the 0.3 s start-up");
        b.tick_a(&ctx);
        b.tick_a(&ctx);
        b.tick_a(&ctx);
        assert_eq!(b.hit_query(3, false, false, false), 0, "light hit absorbed after start-up");
        ctx.input |= input::ATTACK;
        b.tick_a(&ctx);
        assert_eq!(b.tick_b(&ctx, &mut a).next, Some(state::COUNTER));
        let mut c = Block::init(false);
        ctx.input = 0;
        c.tick_a(&ctx);
        c.tick_b(&ctx, &mut a);
        assert_eq!(c.tick_b(&ctx, &mut a).next, Some(state::NORMAL));
    }

    #[test]
    fn dodge_chains_rolls_with_both_roll_times() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let ctx = Ctx { input: input::DODGE, stick: 0.0, dt: 1.0 / 60.0, abilities: ability::DODGE, player: true, holding: false, alternate: &mut alt, rng: &mut rng };
        let mut d = Dodge::default();
        let mut a = fake(DODGE_GROUP);
        a.progress = 0.4;
        d.tick_b(&ctx, &mut a, Some((0.2, 0.7)));
        assert!(d.chained);
        a.progress = 0.75;
        let step = d.tick_b(&ctx, &mut a, Some((0.2, 0.7)));
        assert!((step.rewind.unwrap() - 0.25).abs() < 1e-6);
        assert_eq!(recoil_group(&[0, 1, 2, 3, 4], 2, false), Some("recoil2"));
    }

    #[test]
    fn ai_get_up_on_a_lying_hit() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let ctx = Ctx { input: 0, stick: 0.0, dt: 1.0 / 60.0, abilities: 0, player: false, holding: false, alternate: &mut alt, rng: &mut rng };
        let facts = FlybackFacts { grounded: true, body_speed: 0.0, alive: true, land_on_feet: false, into_recover: false, ..Default::default() };
        // Lying AI: a melee hit asks to get up and to face the player; a kind-1 hit only asks.
        let mut r = Recoil::init("flybackrecover");
        r.lie = 3.0;
        assert!(!r.ai_get_up(3, true, true), "player-controlled: no request");
        assert!(!r.get_up);
        assert!(!r.ai_get_up(1, true, false) && r.get_up);
        let mut r = Recoil::init("flybackrecover");
        r.lie = 3.0;
        assert!(r.ai_get_up(3, true, false));
        let mut a = fake("flybackrecover");
        r.flyback_tick(&ctx, &mut a, facts);
        assert_eq!(r.group, "flybackgetup", "gets up at once instead of lying 3 s");
        // flybackintorecover takes the same request.
        let mut r = Recoil::init("flybackintorecover");
        assert!(r.ai_get_up(4, true, false));
        let mut a = fake("flybackintorecover");
        a.progress = 0.2;
        r.flyback_tick(&ctx, &mut a, facts);
        assert_eq!(r.group, "flybackgetup");
        // Other groups: no request.
        let mut r = Recoil::init("flybackhitfloor");
        assert!(!r.ai_get_up(3, true, false) && !r.get_up);
    }

    #[test]
    fn flyback_wall_angle_selects_recoil_or_recovery_during_minimum_flight() {
        use glam::Vec3;
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let ctx = Ctx { input: 0, stick: 0.0, dt: 1.0 / 60.0, abilities: 0, player: false, holding: false, alternate: &mut alt, rng: &mut rng };
        for (dot, group) in [(-1.0_f32, "recoilhitwall"), (-0.8751, "recoilhitwall"), (-0.875, "flybackrecover"), (-0.5, "flybackrecover")] {
            let n = Vec3::new((1.0 - dot * dot).sqrt(), 0.0, dot);
            let facts = FlybackFacts { alive: true, flight_dir: Vec3::Z, wall: Some(n), ..Default::default() };
            let mut anim = fake("flybackinair");
            let mut recoil = Recoil::init("flybackinair");
            recoil.flyback_tick(&ctx, &mut anim, facts);
            assert_eq!(recoil.group, "flybackinair");
            assert!(!recoil.wall_shake);
            anim.groups.push("recoilhitwall");
            recoil.flyback_tick(&ctx, &mut anim, facts);
            assert!(recoil.min_flight > 0.0);
            assert_eq!(recoil.group, group);
            assert_eq!(anim.requested.as_deref(), Some(group));
            assert!(recoil.wall_shake && recoil.face.unwrap().abs_diff_eq(n, 1e-6));
        }
    }

    #[test]
    fn flyback_death_chain() {
        let (mut alt, mut rng) = (false, Lcg::new(0));
        let ai = Ctx { input: 0, stick: 0.0, dt: 1.0 / 30.0, abilities: 0, player: false, holding: false, alternate: &mut alt, rng: &mut rng };
        // Dead inside the 0.35 s window: flybackdie at once (not after the window), unless DroneCement.
        let flying = FlybackFacts { grounded: false, body_speed: 10.0, alive: false, health_positive: true, ..Default::default() };
        let mut r = Recoil::init("flybackinair");
        let mut a = fake("flybackinair");
        r.flyback_tick(&ai, &mut a, flying);
        assert_eq!(r.group, "flybackdie");
        let mut r = Recoil::init("flybackinair");
        let mut a = fake("flybackinair");
        r.flyback_tick(&ai, &mut a, FlybackFacts { no_air_death: true, ..flying });
        assert_eq!(r.group, "flybackinair");
        assert!((r.min_flight - (0.35 - 1.0 / 30.0)).abs() < 1e-6, "decremented after the tests");
        // AI flybackdie: dies once grounded and stopped.
        let mut a = fake("flybackdie");
        let mut r = Recoil::init("flybackdie");
        a.progress = 0.3;
        assert!(r.flyback_tick(&ai, &mut a, flying).next.is_none());
        let landed = FlybackFacts { grounded: true, horizontal_speed: 0.5, ..flying };
        assert_eq!(r.flyback_tick(&ai, &mut a, landed).next, Some(state::DEATH));
        // A dead AI in flybackhitfloor dies on the ground; a live one lies down.
        let mut r = Recoil::init("flybackhitfloor");
        let mut a = fake("flybackhitfloor");
        assert_eq!(r.flyback_tick(&ai, &mut a, landed).next, Some(state::DEATH));
        let mut r = Recoil::init("flybackhitfloor");
        a.progress = 1.0;
        r.flyback_tick(&ai, &mut a, FlybackFacts { alive: true, ..landed });
        assert_eq!(r.group, "flybackrecover");
        assert_eq!(r.lie, 3.0);
    }
}
