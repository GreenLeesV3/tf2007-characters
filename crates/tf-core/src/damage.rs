//! Creature damage, recoil level and death (private damage-recoil-death.md): the impact
//! registry (impacttypes.cfg), the creature pipeline 0x464e90, the damage handler 0x464960,
//! the one-frame recoil scheduler 0x438da0, group choice 0x406e40, the player mercy timer
//! 0x404ec0 and the terminal death state 0x10.
//!
//! RecoilDamageNeeded / PhysicsRecoilDamageNeeded / PhysicsRecoilTimer are parsed and discarded
//! by the original (0x409ff2): the recoil level is the highest RECOILTYPE of the frame's hits.
use glam::Vec3;

/// Impact type names in id order (name table 0x6bcd20; id = index + 1).
pub const IMPACT_NAMES: [&str; 38] = [
    "IMPACT_COLLISION_MIN", "IMPACT_COLLISION_MED", "IMPACT_COLLISION_MAX",
    "IMPACT_THROWNCOLLISION_MIN", "IMPACT_THROWNCOLLISION_MED", "IMPACT_THROWNCOLLISION_MAX",
    "IMPACT_EXPLOSION_MIN", "IMPACT_EXPLOSION_MED", "IMPACT_EXPLOSION_MAX",
    "IMPACT_PROJECTILE_SHILKA", "IMPACT_PROJECTILE_MIN", "IMPACT_PROJECTILE_MED", "IMPACT_PROJECTILE_MAX",
    "IMPACT_PROJECTILE_IRONHIDEBOSS",
    "IMPACT_ARMOURPENETRATING_MIN", "IMPACT_ARMOURPENETRATING_MED", "IMPACT_ARMOURPENETRATING_MAX",
    "IMPACT_MISSILE_MIN", "IMPACT_MISSILE_MED", "IMPACT_MISSILE_MAX",
    "IMPACT_MELEENORMAL_MIN", "IMPACT_MELEENORMAL_MED", "IMPACT_MELEENORMAL_MAX",
    "IMPACT_MELEECOMBO_MIN", "IMPACT_MELEECOMBO_MED", "IMPACT_MELEECOMBO_MAX",
    "IMPACT_MELEEWEAPON_MIN", "IMPACT_MELEEWEAPON_MED", "IMPACT_MELEEWEAPON_MAX",
    "IMPACT_MELEESLAM_MIN", "IMPACT_MELEESLAM_MED", "IMPACT_MELEESLAM_MAX",
    "IMPACT_RUNOVERCOLLISION_MIN", "IMPACT_RUNOVERCOLLISION_MED", "IMPACT_RUNOVERCOLLISION_MAX",
    "IMPACT_SPECIAL", "IMPACT_SHOCKWAVE", "IMPACT_CREATURETHROWN",
];
pub const IMPACT_SPECIAL: u8 = 36;

/// CREATUREHITPARAM (enum table 0x6bcdd0).
pub mod kind {
    pub const NULL: u8 = 0;
    pub const PHYSICS: u8 = 1;
    pub const PHYSICS_RECOIL: u8 = 2;
    pub const MELEE: u8 = 3;
    pub const MELEE_WEAPON: u8 = 4;
}

/// One impact record (24 bytes at 0x724298 + 24 id).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Impact {
    pub id: u8,
    pub kind: u8,
    /// CREATURERECOILTYPE: 0 none, 1 light wobble, 2 step back, 3 flyback.
    pub recoil: u8,
    pub damage: f32,
    pub velocity: f32,
    pub instant_detonate: bool,
    pub no_player_recoil: bool,
}

impl Impact {
    pub fn is_melee(&self) -> bool {
        (21..=32).contains(&self.id)
    }
}

pub fn impact_id(name: &str) -> Option<u8> {
    IMPACT_NAMES.iter().position(|n| n.eq_ignore_ascii_case(name)).map(|i| i as u8 + 1)
}

/// Parse impacttypes.cfg rows (IMPACT name ... IMPACTEND); missing keys stay zero.
pub fn parse_impacts(rows: &[crate::Directive]) -> Result<Vec<Impact>, String> {
    let mut out = Vec::new();
    let mut current: Option<Impact> = None;
    for row in rows {
        let key = row.key.to_ascii_uppercase();
        let arg = row.arguments.first().map(String::as_str).unwrap_or("");
        match key.as_str() {
            "IMPACT" => current = Some(Impact { id: impact_id(arg).ok_or_else(|| format!("Unknown impact {arg}"))?, ..Impact::default() }),
            "IMPACTEND" => out.extend(current.take()),
            _ => {
                let Some(i) = current.as_mut() else { continue };
                match key.as_str() {
                    "DAMAGE" => i.damage = crate::anim_config::number(arg)?,
                    "IMPACTVELOCITY" => i.velocity = crate::anim_config::number(arg)?,
                    "INSTANTDETONATE" => i.instant_detonate = arg != "0",
                    "NOPLAYERRECOIL" => i.no_player_recoil = arg != "0",
                    "CREATUREHITPARAM" => {
                        i.kind = match arg.to_ascii_uppercase().as_str() {
                            "CANTAKEHITPARAM_PHYSICS" => kind::PHYSICS,
                            "CANTAKEHITPARAM_PHYSICSRECOIL" => kind::PHYSICS_RECOIL,
                            "CANTAKEHITPARAM_MELEE" => kind::MELEE,
                            "CANTAKEHITPARAM_MELEEWEAPON" => kind::MELEE_WEAPON,
                            _ => kind::NULL,
                        }
                    }
                    "CREATURERECOILTYPE" => {
                        i.recoil = match arg.to_ascii_uppercase().as_str() {
                            "RECOILTYPE_LIGHTWOBBLE" => 1,
                            "RECOILTYPE_STEPBACK" => 2,
                            "RECOILTYPE_FLYBACK" => 3,
                            _ => 0,
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    Ok(out)
}

/// Damage factor table 0x6b6f90 [victim + 6 attacker] (rows = attacker class).
pub const SIZE_DAMAGE: [[f32; 6]; 6] = [
    [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    [1.0, 1.0, f32::from_bits(0x3f2b_851f), 0.5, f32::from_bits(0x3ecc_cccd), f32::from_bits(0x3ea8_f5c3)],
    [1.0, 1.5, 1.0, f32::from_bits(0x3f2b_851f), 0.5, f32::from_bits(0x3ecc_cccd)],
    [1.0, 2.0, 1.5, 1.0, f32::from_bits(0x3f2b_851f), 0.5],
    [1.0, 2.5, 2.0, 1.5, 1.0, f32::from_bits(0x3f2b_851f)],
    [1.0, 3.0, 2.5, 2.0, 1.5, 1.0],
];

/// Impulse factor table 0x6b6f00 [victim + 6 attacker].
pub const SIZE_IMPULSE: [[u32; 6]; 6] = [
    [0x3f80_0000; 6],
    [0x3f80_0000, 0x3f80_0000, 0x3f68_ba2e, 0x3f55_5555, 0x3f44_ec4f, 0x3f36_db6e],
    [0x3f80_0000, 0x3f8c_cccd, 0x3f80_0000, 0x3f68_ba2e, 0x3f55_5555, 0x3f44_ec4f],
    [0x3f80_0000, 0x3f99_999a, 0x3f8c_cccd, 0x3f80_0000, 0x3f68_ba2e, 0x3f55_5555],
    [0x3f80_0000, 0x3fa6_6666, 0x3f99_999a, 0x3f8c_cccd, 0x3f80_0000, 0x3f68_ba2e],
    [0x3f80_0000, 0x3fb3_3333, 0x3fa6_6666, 0x3f99_999a, 0x3f8c_cccd, 0x3f80_0000],
];

/// Size class `A+0x5cc` by character name (actor setup 0x4709e5..0x471770) [Observed]: the default 3 is
/// written before the name tests (0x4709e5) and OptimusPrime's branch then writes 5 (0x470a82); Frenzy's
/// branch (0x4710be) jumps into Ratchet's tail (0x470cc1) and gets 3 (0x470cee); Jazz and Scorponok jump
/// into the DroneDefault tail (0x471743) and get 2 (0x471770).
pub fn size_class(name: &str) -> u8 {
    // Actor setup 0x4709c1..0x471770 (A+0x5cc, default 3 written before the name tests): Optimus and
    // Megatron 5; Ironhide, Starscream, Blackout, Bonecrusher, TripleC (+ turret), DroneCement,
    // DroneArmouredCar 4; Jazz, Scorponok, DroneDefault, DronePickupTruck 2 (tail 0x471743 / 0x471770);
    // DroneForkLift, EnergonDrone 1 (0x471583); everyone else 3. Bonus skins take their base.
    match crate::ai::category(name) {
        1 | 8 => 5,
        7 | 9 | 10 | 14 | 15 | 16 | 24 | 25 | 28 | 29 => 4,
        5 | 12 | 18 | 19 | 26 | 27 => 2,
        17 | 20 | 21 => 1,
        _ => 3,
    }
}

/// Melee rounding 0x40e2e0: melee impacts (21..32) with damage > 1 round UP to a multiple of 100.
/// Size-class damage factor 0x407870: table 0x6b6f90[attacker][victim size]; the player's capped at 1.0.
pub fn size_factor(v: &Victim) -> f32 {
    let factor = SIZE_DAMAGE[usize::from(v.attacker_class.min(5))][usize::from(v.size_class.min(5))];
    if v.player { factor.min(1.0) } else { factor }
}

/// Health-floor clamp 0x43af00 (`A+0x4a0`, 0 = none): min(damage, health - floor), then at least 0.
pub fn floor_clamp(v: &Victim, damage: f32) -> f32 {
    if v.floor == 0.0 {
        return damage;
    }
    let d = v.health - v.floor;
    let d = if d > damage { damage } else { d };
    if d <= 0.0 { 0.0 } else { d }
}

/// Melee rounding 0x40e2e0 for impacts 21..=32 above 1.0: (floor((damage - 1) / 100) + 1) * 100, each step an f32
/// (safe divide 0x4bde30, floor 0x616650). So 100.4 rounds to 100, not 200 (EMU, native-damage-helpers-oracle).
pub fn melee_round(id: u8, damage: f32) -> f32 {
    if (21..=32).contains(&id) && damage > 1.0 { (((damage - 1.0) / 100.0).floor() + 1.0) * 100.0 } else { damage }
}

/// RecoilTypes group choice 0x406e40.
pub fn recoil_group(recoil_types: &[u8; 5], level: u8, impact: u8) -> Option<&'static str> {
    // 0x406e40: SPECIAL takes selector 3 without reading RecoilTypes (recoil-and-knockout.md A.3).
    if impact == IMPACT_SPECIAL {
        return Some("flybackinair");
    }
    match recoil_types.get(usize::from(level)).copied().unwrap_or(0) {
        1 => Some("recoil1"),
        2 => Some("recoil2"),
        3 | 4 => Some("flybackinair"),
        _ => None,
    }
}

/// Hit query result (state vtable +0x18): 1 react, 3 react only for physics kinds, 0 refuse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Query {
    React,
    PhysicsOnly,
    Refuse,
}

/// The victim side the handler reads and writes.
#[derive(Debug, Clone, PartialEq)]
pub struct Victim {
    pub health: f32,
    pub max_health: f32,
    /// ENERGY (def+0x20), rounded up to a multiple of 100.
    pub energy: f32,
    /// ENERGY as the definition stores it (integer def+0x20): the mercy tick 0x404ec0 divides by it.
    pub energy_raw: i32,
    pub size_class: u8,
    pub player: bool,
    pub recoil_types: [u8; 5],
    /// Invulnerability `A+0x498` (FLT_MAX = permanent).
    pub invulnerable: f32,
    /// Health floor `A+0x4a0` (0 = none).
    pub floor: f32,
    /// Melee immunity: MELEENORMAL/COMBO/SLAM nibbles all zero, MELEEWEAPON nibble zero.
    pub melee_immune: bool,
    pub melee_weapon_immune: bool,
    /// Pending recoil: level `A+0x5d4`, impact `A+0x5d8`, attacker class `A+0x5dc`.
    pub level: u8,
    pub impact: u8,
    pub attacker_class: u8,
    /// Accumulator `A+0x48c` and timer `A+0x488`.
    pub accumulated: f32,
    pub timer: f32,
    /// Last hit damage `A+0x490`, kind `A+0x5d0`.
    pub last_damage: f32,
    pub last_kind: u8,
    /// Hit source point `A+0x2a0`.
    pub source: Vec3,
    /// In state 0x10 (switch lock `A+0x628 & 0x2000000`).
    pub dead: bool,
    /// Player mercy timer 0x6f9980 and the per-tick damage accumulator 0x6f5024.
    pub mercy: f32,
    pub tick_damage: f32,
    /// Category `A+0x5e4` (0 = no filter) and host facts the category filters read: vehicle form
    /// (`A+0x628` bit 18) and blocking (`A+0x634 & 0x20`).
    pub category: u8,
    pub vehicle_form: bool,
    /// Vehicle form proper (A+0x628 bits 12 and 18): hits go to the vehicle body's health
    /// (vehicle-damage.md 2), the shared health value.
    pub vehicle_body: bool,
    pub blocking: bool,
    /// DroneMig phase machine (ai-dronemig.md): phase `A+0x7c0`, timer `A+0x7c4`, saved health fraction
    /// `A+0x7c8`, last-hit stamp `A+0x7cc` (game time `now` of the last filtered hit).
    pub mig_phase: i32,
    pub mig_timer: f32,
    pub mig_saved: f32,
    pub mig_stamp: f32,
    /// A SHOCKWAVE hit on a blocker (filter tail 0x44f187..0x44f1e8): the host adds the knock-back
    /// `shock_knock_push(position, hit point)` through the additive launch 0x404c80 (push hold `A+0x438` = 0.5 s).
    /// The host takes it after each hit.
    pub shock_knock: bool,
    /// Filters whose detail is still OPEN that passed the hit through (by category).
    pub open_filters: u32,
    /// The requested group is pickedup_thrown (`A+0x1b24` = 0x58): no lethal-in-flyback flag.
    pub pickedup_thrown: bool,
    /// Boss filters / phases (boss-filters.md) and the host facts they read: game time, charging
    /// (status `A+0x634 & 0x100`), the SpecialCharge delay flag, SIZE large, level id 5.
    pub boss: crate::boss::Boss,
    /// Not the original's: no boss filter, he is hurt like anyone (a host game's rule, `plain_bosses`).
    pub plain: bool,
    pub now: f32,
    pub charging: bool,
    pub charge_delay: bool,
    pub size_large: bool,
    pub level_id_5: bool,
    /// The zero-damage path 0x465070 ran this hit: it calls the state's hit notify with flag 1 (the block's
    /// 0x410740 moves DroneCement's block sub-state). The host takes it after each hit.
    pub zero_damage_notify: bool,
}

impl Victim {
    pub fn new(energy: f32, size_class: u8, player: bool, recoil_types: [u8; 5]) -> Self {
        let energy_raw = energy as i32;
        let energy = (energy / 100.0).ceil() * 100.0;
        Self {
            health: energy,
            max_health: energy,
            energy,
            energy_raw,
            size_class,
            player,
            recoil_types,
            invulnerable: 0.0,
            floor: 0.0,
            melee_immune: false,
            melee_weapon_immune: false,
            level: 0,
            impact: 0,
            attacker_class: 0,
            accumulated: 0.0,
            timer: 0.0,
            last_damage: 0.0,
            last_kind: 0,
            source: Vec3::ZERO,
            category: 0,
            vehicle_form: false,
            vehicle_body: false,
            blocking: false,
            mig_phase: 1,
            mig_timer: 0.0,
            mig_saved: 0.0,
            mig_stamp: 0.0,
            shock_knock: false,
            open_filters: 0,
            pickedup_thrown: false,
            boss: crate::boss::Boss::default(),
            plain: false,
            now: 0.0,
            charging: false,
            charge_delay: false,
            size_large: false,
            level_id_5: false,
            zero_damage_notify: false,
            dead: false,
            mercy: 0.0,
            tick_damage: 0.0,
        }
    }
}

/// The outcome of one hit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Outcome {
    /// Invulnerable or melee-immune: no level, no damage.
    Ignored,
    /// Refused by the hit query and not lethal: no health loss.
    Refused,
    /// Applied (final damage); `lethal` = health set to 1.0 and state 0x10 (unless flyback pends).
    Applied { damage: f32, lethal: bool, death: bool },
}

/// One hit through the creature pipeline 0x464e90 and the damage handler 0x464960.
/// `susceptibility` x DAMAGE is the caller's (0x506180); a zero product takes the zero-damage
/// path (level raised, no timer, no damage). `query` is the victim's current state hit query;
/// `flyback_pending` = the group the pending level would choose is flybackinair.
/// Native state ids the hit queries are keyed by (melee-open-items.md 1.1).
pub mod state {
    pub const ORDINARY: u8 = 0;
    pub const PICKUP: u8 = 1;
    pub const PICKED_UP: u8 = 2;
    pub const CLIMB: u8 = 3;
    pub const MELEE: u8 = 4;
    pub const TRANSFORM: u8 = 6;
    pub const STRAFE: u8 = 8;
    pub const DODGE: u8 = 0xa;
    pub const QUICK_TURN: u8 = 0xb;
    pub const BLOCK: u8 = 0xc;
    pub const COUNTER: u8 = 0xd;
    pub const DRIVE: u8 = 0xe;
    pub const RECOIL: u8 = 0xf;
    pub const DEATH: u8 = 0x10;
    pub const DIG: u8 = 0x12;
    pub const JUMP: u8 = 0x13;
    pub const FALL: u8 = 0x14;
    pub const ELECTROCUTE: u8 = 0x15;
    pub const ELECTROCUTED: u8 = 0x16;
    pub const SPECIAL_BLOCK: u8 = 0x19;
    pub const SPECIAL_PICKUP: u8 = 0x1a;
    pub const FLAIL: u8 = 0x1b;
    pub const FLAME: u8 = 0x1c;
    pub const CHARGE: u8 = 0x1d;
    pub const MAD_MAN: u8 = 0x1e;
    pub const SONIC: u8 = 0x1f;
    pub const MEGATRON_FLAME: u8 = 0x20;
    pub const STRAFE_JUMP: u8 = 0x21;
}

/// What a state's hit query reads.
#[derive(Debug, Clone, Copy, Default)]
pub struct QueryInput {
    pub state: u8,
    pub impact: u8,
    pub kind: u8,
    pub player: bool,
    /// PreventRecoil `def+0x1b4 & 0x20000000`.
    pub prevent_recoil: bool,
    /// Holding an object `A+0x590` (state 0 carry mode).
    pub holding: bool,
    /// Guard break `A+0x7f0 & 0x80000` (block).
    pub guard_break: bool,
    /// Block start-up `C+0x64 > 0`.
    pub block_startup: bool,
    /// Picked-up victim landed `C+0x68`.
    pub landed: bool,
}

/// Side effects a query can request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QueryEffect {
    None,
    /// State 0 carry: knock request `C+0x38` = 1 (recoil-and-knockout.md B).
    KnockFromHands,
}

fn code(c: u8) -> Query {
    match c {
        1 => Query::React,
        3 => Query::PhysicsOnly,
        _ => Query::Refuse,
    }
}

/// Default query 0x40e7f0: kinds 2/3/4 -> 1 (3 with PreventRecoil), kinds 0/1 -> 3.
fn default_query(kind: u8, prevent: bool) -> u8 {
    if (2..=4).contains(&kind) { if prevent { 3 } else { 1 } } else { 3 }
}

/// The hit query of a state (vtable +0x18), melee-open-items.md 1.2. `heavy` = the group the pending
/// level selects (including this hit) is recoilveryhard / recoilhitwall / flybackinair. The recoil
/// state 0xf query needs the running recoil (host: tf_core::melee::Recoil).
pub fn state_query(q: &QueryInput, v: &Victim) -> (Query, QueryEffect) {
    let heavy = recoil_group(&v.recoil_types, v.level, v.impact) == Some("flybackinair");
    let d = || default_query(q.kind, q.prevent_recoil);
    let c = match q.state {
        state::ORDINARY if q.holding => {
            // 0x40e750: carrying, melee kinds without PreventRecoil knock the object loose.
            if (3..=4).contains(&q.kind) && !q.prevent_recoil {
                return (Query::PhysicsOnly, QueryEffect::KnockFromHands);
            }
            3
        }
        state::MELEE if q.player => {
            // 0x40e8a0 hyper-armour: table 0x40e910 on impact - 0xe.
            match q.impact {
                0x0e | 0x1b..=0x20 | 0x24 | 0x25 => d(),
                _ => 0,
            }
        }
        state::DODGE | state::SPECIAL_PICKUP => match q.impact {
            0x1b..=0x1d | 0x25 => u8::from(q.player),
            _ => 3,
        },
        state::BLOCK | state::SPECIAL_BLOCK => {
            let r = heavy || q.block_startup;
            if (2..=4).contains(&q.kind) && !q.prevent_recoil {
                if q.guard_break || r { 1 } else { 0 }
            } else if r {
                3
            } else {
                0
            }
        }
        state::COUNTER => u8::from(heavy),
        state::PICKUP => {
            if q.player { if matches!(q.impact, 0x24 | 0x25) { 1 } else { 0 } } else if (2..=4).contains(&q.kind) { 1 } else { 0 }
        }
        state::PICKED_UP => if q.landed { 3 } else { 0 },
        state::TRANSFORM => if q.impact == 0x25 { 1 } else { 3 },
        state::CLIMB | state::DRIVE | state::DIG | state::STRAFE_JUMP => 3,
        state::DEATH | state::ELECTROCUTE | state::ELECTROCUTED => 0,
        state::FLAIL | state::CHARGE | state::MAD_MAN | state::SONIC | state::MEGATRON_FLAME => 1,
        _ => d(),
    };
    (code(c), QueryEffect::None)
}

/// Victim-state callbacks of the damage handler: the state's hit notify (vtable +0x1c) and hit query
/// (+0x18), called by 0x464960 after this hit's impact / level bookkeeping (melee-open-items.md 0.2).
pub trait HitHooks {
    /// Notify with the raw post-susceptibility damage `A+0x490` (every hit past the gates; after the filters and the
    /// flyback grant, 0x464b08).
    fn notify(&mut self, _v: &Victim, _raw: f32) {}
    /// Hit-location bookkeeping 0x44bb30 at 0x464960 step 1 (before the melee immunity gate): the
    /// shield flash when the shield-up bit is set (shield.md 5.2).
    fn bookkeeping(&mut self, _v: &Victim, _hit_point: Vec3) {}
    /// The state's hit query; sees this hit's impact and the raised level.
    fn query(&mut self, v: &Victim) -> Query;
}

struct Fixed(Query);
impl HitHooks for Fixed {
    fn query(&mut self, _: &Victim) -> Query {
        self.0
    }
}

pub fn hit(v: &mut Victim, impact: &Impact, susceptibility: f32, attacker_class: u8, source: Vec3, query: Query, dt: f32) -> Outcome {
    hit_with(v, impact, susceptibility, attacker_class, source, &mut Fixed(query), dt)
}

/// 0x464e90 + 0x464960 with the state callbacks in the native order.
pub fn hit_with(v: &mut Victim, impact: &Impact, susceptibility: f32, attacker_class: u8, source: Vec3, hooks: &mut impl HitHooks, dt: f32) -> Outcome {
    if v.dead {
        return Outcome::Ignored;
    }
    let mut damage = (susceptibility * impact.damage).abs();
    let recoil = if v.player && impact.no_player_recoil { 0 } else { impact.recoil };
    if damage == 0.0 {
        // Zero-damage hit 0x465070, then the category hook 0x44f290 (only Ironhide 0x44ed10).
        v.impact = impact.id;
        v.level = v.level.max(recoil);
        v.zero_damage_notify = true;
        if !v.plain && v.boss.zero_damage(v.category, v.player).is_some() {
            v.impact = 0;
            v.level = 0;
        }
        return Outcome::Ignored;
    }
    // 0x464e90.
    if v.invulnerable > 0.0 {
        return Outcome::Ignored;
    }
    if v.vehicle_body {
        // Vehicle form (vehicle-damage.md 2): the hit source is recorded and the vehicle body's health
        // takes the damage through the setter 0x4f3010 (floor -0.0001, cap the max); no recoil level,
        // filters, class factor, rounding or mercy.
        v.source = source;
        v.health = (v.health - damage).max(-0.0001).min(v.max_health);
        return Outcome::Applied { damage, lethal: false, death: false };
    }
    v.impact = impact.id;
    if recoil > v.level {
        v.level = recoil;
        v.attacker_class = attacker_class;
    }
    v.source = source;
    // 0x464960 step 1.
    hooks.bookkeeping(v, source);
    // 0x464960 step 2-3.
    if (impact.kind == kind::MELEE && v.melee_immune) || (impact.kind == kind::MELEE_WEAPON && v.melee_weapon_immune) {
        return Outcome::Ignored;
    }
    v.last_damage = damage;
    v.last_kind = impact.kind;
    let raw = damage;
    // Step 5: category filter 0x44f060 (damage-recoil-death.md 1.5, ai-dronemig.md). The pass-through filters read
    // record +0x38, the signed susceptibility x DAMAGE the caller 0x506180 stores (0x50632b), not the sign-cleared
    // handler argument.
    damage = category_filter(v, impact.id, damage, susceptibility * impact.damage);
    // Step 6: size class (the player's factor capped at 1.0).
    damage *= size_factor(v);
    damage = melee_round(impact.id, damage);
    damage = floor_clamp(v, damage);
    if v.player {
        if v.mercy > 0.0 {
            damage = 0.0;
        }
        v.tick_damage += damage;
    }
    // Step 11: a pending flyback grants 0.5 s invulnerability.
    let mut lethal_in_flyback = false;
    if recoil_group(&v.recoil_types, v.level, v.impact) == Some("flybackinair") {
        lethal_in_flyback = !v.pickedup_thrown && v.health - raw <= 1.0;
        if v.invulnerable != f32::MAX {
            v.invulnerable = 0.5;
        }
    }
    // Step 12: the state's notify (vtable +0x1c with A+0x490 still the raw damage), after the filters and the
    // flyback grant (0x464b08, EMU native-hit-pipeline-oracle).
    hooks.notify(v, raw);
    // Step 13: reaction decision (the state's query sees this hit's bookkeeping). TripleCTurret (category 16) and
    // kind 0 react without a query and without the accumulation window 0x405040 (0x464b0b / 0x464b3c); kinds 1/2
    // react on 1 or 3 and kinds 3/4 on 1, both through 0x405040.
    let (react, accumulate) = if v.category == 16 {
        (true, false)
    } else {
        match impact.kind {
            kind::NULL => (true, false),
            kind::PHYSICS | kind::PHYSICS_RECOIL => {
                let r = hooks.query(v) != Query::Refuse;
                (r, r)
            }
            kind::MELEE | kind::MELEE_WEAPON => {
                let r = hooks.query(v) == Query::React;
                (r, r)
            }
            _ => (false, false),
        }
    };
    if accumulate {
        // 0x405040: one-frame accumulation window; a player skips the sum when the pending impact A+0x5d8 (which a
        // filter may have cleared) is NOPLAYERRECOIL.
        if !(v.player && v.impact == impact.id && impact.no_player_recoil) {
            v.accumulated += damage;
        }
        v.timer = dt + 0.001;
    }
    if !react && v.health > damage {
        return Outcome::Refused;
    }
    v.last_damage = damage;
    if v.health - damage <= 1.0 {
        v.health = 1.0;
        v.last_damage = 1.0;
        let death = !lethal_in_flyback;
        if death {
            v.dead = true;
        }
        return Outcome::Applied { damage, lethal: true, death };
    }
    v.health -= damage;
    if v.player {
        v.health = v.health.max(0.0);
    }
    Outcome::Applied { damage, lethal: false, death: false }
}

/// A creature knock / recoil sweep from an explosion (0x438af0, weapons.md 5.2): every actor whose
/// proxy (size 4.0) overlaps the sphere and is not the owner is asked its hit query with kind 2; on a
/// reaction (exactly 1) the physics push 0x404f80 raises its level (flybackinair 3 when heavy, else
/// recoil2 2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Knock {
    pub centre: Vec3,
    pub radius: f32,
    pub heavy: bool,
    /// The request's owner is excluded (0x438b42); projectile explosions carry no owner.
    pub owner: Option<usize>,
}

impl Knock {
    /// The sweep an explosion record asks for (0x505c14..0x505c4e): CreatureKnockBackRadius > 0 ->
    /// heavy, nobody excluded; else CreatureRecoilRadius > 0 -> the request's heavy bit (0 for cfg
    /// explosions) and its owner.
    pub fn from_radii(centre: Vec3, knockback: f32, recoil: f32, heavy_bit: bool, owner: Option<usize>) -> Option<Self> {
        if knockback > 0.0 {
            Some(Self { centre, radius: knockback, heavy: true, owner: None })
        } else if recoil > 0.0 {
            Some(Self { centre, radius: recoil, heavy: heavy_bit, owner })
        } else {
            None
        }
    }

    /// Proxy overlap for an actor proxy of size 4.0 at `at` [Observed, COLL-10]: actor proxies register through
    /// 0x4f78e0 with shape byte +0x21 = 0, so the query 0x4f7bd0 runs the plain sphere overlap 0x4ef030,
    /// |centre - proxy|^2 <= (R + size)^2 (inclusive); there is no half-space part (that is 0x4ef5f0, shape 1).
    pub fn reaches(&self, at: Vec3, actor: usize) -> bool {
        self.owner != Some(actor) && (at - self.centre).length_squared() <= (self.radius + 4.0) * (self.radius + 4.0)
    }

    pub fn level(&self) -> u8 {
        if self.heavy { 3 } else { 2 }
    }
}

/// Physics push 0x404f80: raise the pending level and arm the one-frame window (dt + 0.001); no
/// damage and no impact write (the scheduler sees the previous `A+0x5d8`).
pub fn physics_push(v: &mut Victim, level: u8, dt: f32) {
    if level > v.level {
        v.level = level;
        v.timer = dt + 0.001;
    }
}

/// Category filter 0x44f060 (table 0x44f200 by category + 1) and its shared tail. Returns the damage;
/// may rewrite the pending level `v.level` and impact.
pub fn category_filter(v: &mut Victim, impact: u8, mut damage: f32, raw: f32) -> f32 {
    let ai = !v.player;
    let thrown = (4..=6).contains(&impact);
    if v.plain && crate::boss::handles(v.category) {
        // The host's rule: only the shared tail.
    } else if crate::boss::handles(v.category) {
        // Boss filters (boss-filters.md 1-8).
        let f = crate::boss::Facts { player: v.player, now: v.now, health: v.health, raw, charge_delay: v.charge_delay, charging: v.charging, size_large: v.size_large, level_id_5: v.level_id_5 };
        let category = v.category;
        let h = v.boss.filter(category, impact, damage, &f);
        damage = h.damage;
        if let Some(l) = h.level {
            v.level = l;
        }
        if h.clear_impact {
            v.impact = 0;
        }
        if let Some(t) = h.invulnerable {
            // 0x4026c0: overwrites unless the value is FLT_MAX.
            if v.invulnerable != f32::MAX {
                v.invulnerable = t;
            }
        }
        if let Some(m) = h.max_level {
            v.level = v.level.min(m);
        }
    } else {
    match v.category {
        // Optimus: thrown-object impacts at level >= 3 -> level 2 (player too).
        1 if thrown && v.level >= 3 => v.level = 2,
        // Brawl (AI): vehicle form -> damage 0, level cleared; level 3 -> 2.
        2 if ai => {
            if v.vehicle_form {
                damage = 0.0;
                v.impact = 0;
                v.level = 0;
            } else if v.level == 3 {
                v.level = 2;
            }
        }
        // Starscream (AI): jet form -> damage 0, level cleared.
        9 if ai && v.vehicle_form => {
            damage = 0.0;
            v.impact = 0;
            v.level = 0;
        }
        // Blackout 0x426350: the player hit by IRONHIDEBOSS (14) -> level at least 3; an AI in vehicle form -> damage 0,
        // impact and level cleared; then (everyone) a thrown impact at level >= 3 -> level 1.
        10 => {
            if !ai {
                if v.impact == 14 && v.level < 3 {
                    v.level = 3;
                }
            } else if v.vehicle_form {
                damage = 0.0;
                v.impact = 0;
                v.level = 0;
            }
            if (4..=6).contains(&v.impact) && v.level >= 3 {
                v.level = 1;
            }
        }
        // Bonecrusher: damage always 0.
        14 => damage = 0.0,
        // TripleC 0x43abd0: damage := this hit's damage (record +0x38), level capped at 2.
        15 => {
            damage = raw;
            v.level = v.level.min(2);
        }
        // Drones 18..21, 26, 27 (inline): damage := this hit's damage (record +0x38).
        18..=21 | 26 | 27 => damage = raw,
        // EnergonDrone: run-over impacts kill.
        17 if (33..=35).contains(&impact) => damage = 9999.0,
        // DroneMig phase machine 0x44eeb0.
        // (Not gated on AI: the native filter runs for any actor of the category.)
        22 | 23 => {
            v.mig_stamp = v.now;
            match v.mig_phase {
                0 => {
                    damage = raw;
                    v.level = v.level.min(2);
                }
                1 => {
                    v.level = 0;
                    if [5, 6, 28, 29, 34, 35].contains(&impact) {
                        v.mig_saved = health_fraction(v);
                        v.mig_phase = 0;
                        v.level = 2;
                    }
                    damage = 0.0;
                }
                2 => {
                    v.level = 0;
                    damage = 0.0;
                    v.mig_timer = 0.0;
                }
                3 => {
                    v.level = 0;
                    if (21..=32).contains(&impact) || impact == 34 || impact == 35 {
                        if v.mig_timer > 0.5 {
                            v.mig_phase = 0;
                            v.mig_timer = 0.0;
                            damage = 0.0;
                            v.level = if (30..=32).contains(&impact) { 3 } else { 2 };
                        }
                    } else {
                        damage = 0.0;
                    }
                }
                4 => {
                    v.level = 0;
                    damage = 0.0;
                }
                // Any other phase: no change (0x44eeb0 falls through).
                _ => {}
            }
        }
        _ => {}
    }
    }
    // Shared tail 0x44f164, on the pending impact `A+0x5d8` as the filter left it. 0x40e340 (AI: clear `A+0x7f0` bits
    // 20..21 by impact) is not modelled: those bits have no setter (boss-filters.md 10.6). MELEESLAM -> damage 0
    // (level kept); SHOCKWAVE on a blocker -> the knock-back (shock_knock), level 0, damage 0.
    if (30..=32).contains(&v.impact) {
        damage = 0.0;
    } else if v.impact == 37 && v.blocking {
        v.shock_knock = true;
        v.level = 0;
        damage = 0.0;
    }
    damage
}

/// The blocked-shockwave knock-back (0x44f195..0x44f1e3): `2 * unit(position - hit point)` (0x401630, 0x4013b0 with
/// the 0x612700 normalise: a zero vector stays zero), added through 0x404c80(v, 1, 1.0).
pub fn shock_knock_push(position: Vec3, hit: Vec3) -> Vec3 {
    let d = position - hit;
    let len = crate::physics::math::sqrt0(d.x * d.x + d.y * d.y + d.z * d.z);
    let inv = if len > 0.0 { 1.0 / len } else { 0.0 };
    Vec3::new(inv * d.x * 2.0, inv * d.y * 2.0, inv * d.z * 2.0)
}

/// Health fraction 0x445110: health / max, 0 when either is 0.
fn health_fraction(v: &Victim) -> f32 {
    if v.health == 0.0 || v.max_health == 0.0 {
        0.0
    } else {
        v.health / v.max_health
    }
}

/// DroneMig per-frame hook 0x4462a0 (categories 22/23, AI alive).
/// `v.now` must be this tick's game time. Phase 0 -> 4 keeps the timer `A+0x7c4` (EMU, run log 360).
pub fn mig_tick(v: &mut Victim, dt: f32) {
    if !matches!(v.category, 22 | 23) || v.player || v.dead {
        return;
    }
    match v.mig_phase {
        0 => {
            if v.now - v.mig_stamp >= 20.0 || v.mig_saved - health_fraction(v) >= 0.3 {
                v.mig_phase = 4;
            }
        }
        2 | 3 => {
            let limit = if v.mig_phase == 2 { 1.0 } else { 10.0 };
            if v.mig_timer < limit {
                v.mig_timer += dt;
            } else {
                v.mig_phase = 1;
                v.mig_timer = 0.0;
            }
        }
        4 => v.mig_timer += dt,
        _ => {}
    }
}

/// A reaction the scheduler starts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reaction {
    /// None = the "none" group (recoil init leaves at once).
    pub group: Option<&'static str>,
    pub damage: f32,
    /// Impulse (velocity) to add, if the victim's IMPACTVELOCITY for the impact is > 0.
    pub impulse: Option<Vec3>,
    /// Heading toward the hit source (face it).
    pub face: Option<Vec3>,
    /// The native heading word the scheduler writes to both `A+0x5fe` and `A+0x600` (current and target):
    /// 0x61dd10 of (actor - source).xz, i.e. the direction from the hit source to the actor in native units.
    pub heading: Option<u16>,
    /// The recoil init 0x467b20 runs inside the scheduler's state switch, before the scheduler clears
    /// the attacker class `A+0x5dc`: its flyback launch reads 0x6b6f00[victim + 6 attacker] too.
    pub flyback_table: f32,
    /// Hit source `A+0x2a0` (the init faces it: heading = yaw(body - source)).
    pub source: Vec3,
}

/// Recoil scheduler 0x438da0 (actor tick). `velocity_up` = the victim's IMPACTVELOCITY for the
/// recorded impact (def+0x5c + 8 impact: velocity, up-dir); `mass_factor` from body byte +0xab;
/// `flyback_recover` = group 0x72 active.
#[allow(clippy::too_many_arguments)]
pub fn schedule(v: &mut Victim, position: Vec3, airborne: bool, on_wall: bool, velocity_up: Option<(f32, f32)>, mass_factor: f32, flyback_recover: bool, dt: f32) -> Option<Reaction> {
    // Vehicle form or the TripleCTurret (category 16): accumulator and level cleared, nothing else.
    if v.vehicle_form || v.category == 16 {
        v.accumulated = 0.0;
        v.level = 0;
        return None;
    }
    if on_wall {
        v.timer = 0.0;
        v.impact = 0;
        v.attacker_class = 0;
        v.accumulated = 0.0;
        v.level = 0;
        return None;
    }
    if v.timer <= 0.0 {
        return None;
    }
    v.timer = (v.timer - dt).max(0.0);
    if v.timer > 0.0 {
        return None;
    }
    if v.level == 0 {
        // Expired without a level: impact and attacker class cleared, the accumulator kept.
        v.impact = 0;
        v.attacker_class = 0;
        return None;
    }
    let level = if airborne { 3 } else { v.level };
    let group = recoil_group(&v.recoil_types, level, v.impact);
    let damage = v.accumulated;
    v.last_damage = damage;
    v.last_kind = kind::PHYSICS_RECOIL;
    v.accumulated = 0.0;
    v.level = 0;
    let flyback_table = f32::from_bits(SIZE_IMPULSE[usize::from(v.attacker_class.min(5))][usize::from(v.size_class.min(5))]);
    let mut out = Reaction { group, damage, impulse: None, face: None, heading: None, flyback_table, source: v.source };
    if v.impact != 0 {
        if let Some((speed, up)) = velocity_up.filter(|(s, _)| *s > 0.0) {
            let towards = (position - v.source).with_y(0.0).normalize_or_zero();
            out.face = Some(-towards);
            // 0x438ee0..0x438f4e [EMU, run log 361]: heading a = 0x61dd10(dx, dz) of actor - source; the impulse
            // direction is (table sin a, up, table cos a) through the 16-bit sine table, normalised by 0x612700.
            let a = crate::firing::angle_units(position.x - v.source.x, position.z - v.source.z);
            out.heading = Some(a as u16);
            let table = crate::firing::sine_table();
            let (sin, cos) = (table[usize::from((a as u16) >> 1)], table[(((a + 0x4000) >> 1) & 0x7fff) as usize]);
            let (dir, _) = crate::firing::normalise(Vec3::new(sin, up, cos));
            let table = f32::from_bits(SIZE_IMPULSE[usize::from(v.attacker_class.min(5))][usize::from(v.size_class.min(5))]);
            let mut magnitude = table * speed * mass_factor;
            if flyback_recover {
                magnitude = (2.0 * magnitude).clamp(10.0, 20.0);
            }
            out.impulse = Some(dir * magnitude);
        }
    }
    v.impact = 0;
    v.attacker_class = 0;
    Some(out)
}

/// Player mercy timer 0x404ec0 (each player tick).
pub fn mercy_tick(v: &mut Victim, dt: f32) {
    if v.mercy > 0.0 {
        v.mercy -= dt;
    }
    // 0x404ec0 loads ENERGY with fild from the definition's integer (not the rounded-up health).
    let (d, e) = (v.tick_damage, v.energy_raw as f32);
    if d > 0.01 && e > 0.0 {
        let f = d.min(e / 4.0) / e;
        if f > 0.01 {
            v.mercy = (f - 0.01).min(0.24) * f32::from_bits(0x4085_5555) * 4.0;
        }
    }
    v.tick_damage = 0.0;
}

/// Invulnerability decay (actor tick 0x47282f).
pub fn invulnerability_tick(v: &mut Victim, dt: f32) {
    if v.invulnerable > 0.0 && v.invulnerable != f32::MAX {
        v.invulnerable -= dt;
    }
}

/// Vehicle body susceptibility (vehicle-damage.md 3): every factor 1.0 (0x4f3dd0); the player's body
/// MELEEWEAPON 0.25 (0x4fad90 at 0x471860) and SPECIAL 0.1 (0x4fae30 at 0x4717c5).
pub fn vehicle_body_susceptibility(player: bool) -> [u8; 6] {
    if player {
        [0x55, 0x55, 0x55, 0x52, 0x55, 0x51]
    } else {
        [0x55; 6]
    }
}

/// Death state 0x10 tick B 0x4542a0: 0.5 s invulnerability every tick; a flyback death waits for
/// its clip, a normal death plays death1 to its end; returns true at the finish (player health
/// := 0).
pub fn death_tick(v: &mut Victim, flyback_death: bool, clip_done: bool) -> bool {
    if v.invulnerable != f32::MAX {
        v.invulnerable = 0.5;
    }
    let _ = flyback_death;
    if clip_done {
        if v.player {
            v.health = 0.0;
        }
        return true;
    }
    false
}

#[cfg(test)]
mod filter_tests {
    use super::*;

    #[test]
    fn vehicle_body_takes_raw_damage() {
        let combo_max = Impact { id: 5, kind: kind::MELEE, recoil: 4, damage: 225.0, ..Default::default() };
        let mut v = Victim::new(1500.0, 3, true, [0, 1, 2, 3, 4]);
        v.vehicle_body = true;
        // No rounding to 100s, no level, no flyback invulnerability.
        assert_eq!(hit(&mut v, &combo_max, 1.0, 5, Vec3::ZERO, Query::React, 0.016), Outcome::Applied { damage: 225.0, lethal: false, death: false });
        assert_eq!(v.health, 1275.0);
        assert_eq!(v.level, 0);
        assert_eq!(v.invulnerable, 0.0);
        // The setter floors at -0.0001.
        v.health = 10.0;
        hit(&mut v, &combo_max, 1.0, 5, Vec3::ZERO, Query::React, 0.016);
        assert_eq!(v.health, -0.0001);
        let s = vehicle_body_susceptibility(true);
        assert_eq!((s[3] & 0xf, s[5] & 0xf), (2, 1));
    }

    #[test]
    fn slam_damage_is_zeroed_but_the_level_kept() {
        let mut v = Victim::new(600.0, 3, false, [0, 1, 2, 3, 4]);
        v.level = 3;
        // The tail reads the pending impact A+0x5d8 (hit_with sets it before the filter).
        v.impact = 30;
        assert_eq!(category_filter(&mut v, 30, 75.0, 75.0), 0.0);
        assert_eq!(v.level, 3);
        v.category = 14;
        assert_eq!(category_filter(&mut v, 22, 50.0, 50.0), 0.0);
    }

    #[test]
    fn dronemig_phase_cycle() {
        let mut v = Victim::new(1000.0, 3, false, [0, 1, 2, 3, 4]);
        v.category = 22;
        // Phase 1: melee does nothing; a thrown MED drops to phase 0 with a stepback.
        v.level = 2;
        assert_eq!(category_filter(&mut v, 22, 50.0, 50.0), 0.0);
        assert_eq!(v.mig_phase, 1);
        assert_eq!(category_filter(&mut v, 5, 80.0, 80.0), 0.0);
        assert_eq!((v.mig_phase, v.level), (0, 2));
        // Phase 0: 20 s after the last filtered hit -> 4 (fly away).
        for _ in 0..1201 {
            v.now += 1.0 / 60.0;
            mig_tick(&mut v, 1.0 / 60.0);
        }
        assert_eq!(v.mig_phase, 4);
        // A blocked shockwave: knock-back, level 0, damage 0.
        let mut b = Victim::new(1000.0, 3, false, [0, 1, 2, 3, 4]);
        b.blocking = true;
        b.impact = 37;
        b.level = 2;
        assert_eq!(category_filter(&mut b, 37, 100.0, 100.0), 0.0);
        assert!(b.shock_knock && b.level == 0);
        assert_eq!(shock_knock_push(Vec3::new(3.0, 1.0, 4.0), Vec3::new(0.0, 1.0, 0.0)), Vec3::new(1.2, 0.0, 1.6));
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn size_classes_follow_the_actor_setup() {
        // Every name branch of 0x4709c1..0x471770 (research/notes/damage-recoil-death.md 5, item 1).
        for (name, class) in [
            ("OptimusPrime", 5), ("Brawl", 3), ("BumbleBee", 3), ("BumbleBee07", 3), ("Jazz", 2), ("Ratchet", 3),
            ("Ironhide", 4), ("Megatron", 5), ("Starscream", 4), ("Blackout", 4), ("Barricade", 3), ("Scorponok", 2),
            ("Frenzy", 3), ("Bonecrusher", 4), ("TripleC", 4), ("TripleCTurret", 4), ("EnergonDrone", 1),
            ("DroneDefault", 2), ("DroneArmouredCar", 4), ("DroneTowTruck", 3), ("DroneMig", 3), ("DroneForklift", 1),
            ("DroneCement", 4), ("DronePickupTruck", 2),
        ] {
            assert_eq!(size_class(name), class, "{name}");
        }
    }

    use super::*;

    /// Live (flyback-chain.md 6, flyback1.csv): a drone (size 1) punches a jumping BumbleBee (size 3,
    /// FLYBACKFORCE 25, up 0.75, IMPACTVELOCITY 6.0 / 0.3): his velocity gains (21.2, 13.7, -1.7) at
    /// state 0xf. The init launch uses the same 0x6b6f00 entry as the scheduler (0.833), not 1.0.
    #[test]
    fn flyback_kick_uses_the_attacker_size_table_like_the_live_game() {
        let mut v = Victim::new(1500.0, 3, true, [0, 1, 2, 3, 4]);
        v.timer = 0.01;
        v.level = 3;
        v.impact = 24;
        v.attacker_class = 1;
        v.source = Vec3::new(-10.0, 0.0, 0.0);
        let r = schedule(&mut v, Vec3::ZERO, true, false, Some((6.0, 0.3)), 1.0, false, 0.016).unwrap();
        assert!((r.flyback_table - 0.8333333).abs() < 1e-6, "{}", r.flyback_table);
        assert_eq!(v.attacker_class, 0, "cleared after the reaction");
        let launch = crate::melee::flyback_launch(Vec3::NEG_X, Some(0.75), 25.0, r.flyback_table);
        let kick = launch + r.impulse.unwrap();
        let (h, up) = (kick.with_y(0.0).length(), kick.y);
        assert!((h - 21.27).abs() < 0.4 && (up - 13.7).abs() < 0.4, "kick {kick:?} (live 21.27 / 13.7)");
    }

    #[test]
    fn knock_sweeps() {
        let c = Vec3::ZERO;
        // KnockBackRadius wins, heavy, nobody excluded; RecoilRadius keeps the owner and the heavy bit.
        let k = Knock::from_radii(c, 5.0, 10.0, false, Some(2)).unwrap();
        assert!(k.heavy && k.owner.is_none() && k.radius == 5.0 && k.level() == 3);
        let r = Knock::from_radii(c, 0.0, 10.0, false, Some(2)).unwrap();
        assert!(!r.heavy && r.level() == 2 && !r.reaches(Vec3::X, 2) && r.reaches(Vec3::X * 14.0, 1) && !r.reaches(Vec3::X * 14.01, 1)); // inclusive (0x4ef030)
        assert!(Knock::from_radii(c, 0.0, 0.0, true, None).is_none());
        let mut v = Victim::new(1500.0, 3, false, [0; 5]);
        physics_push(&mut v, 2, 1.0 / 60.0);
        assert_eq!(v.level, 2);
        physics_push(&mut v, 2, 1.0 / 60.0);
        physics_push(&mut v, 1, 1.0 / 60.0);
        assert_eq!(v.level, 2);
        physics_push(&mut v, 3, 0.5);
        assert!(v.level == 3 && (v.timer - 0.501).abs() < 1e-6);
    }

    fn imp(name: &str, damage: f32, k: u8, recoil: u8) -> Impact {
        Impact { id: impact_id(name).unwrap(), kind: k, recoil, damage, ..Impact::default() }
    }

    #[test]
    fn worked_examples_from_the_spec() {
        // BumbleBee punches Barricade (3 vs 3) with MELEENORMAL_MED: 50 -> 100, step back -> recoil2.
        let normal_med = imp("IMPACT_MELEENORMAL_MED", 50.0, kind::MELEE, 2);
        let mut barricade = Victim::new(1500.0, 3, false, [0, 1, 2, 3, 4]);
        assert_eq!(hit(&mut barricade, &normal_med, 1.0, 3, Vec3::ZERO, Query::React, 1.0 / 60.0), Outcome::Applied { damage: 100.0, lethal: false, death: false });
        // The window is dt + 0.001: the reaction fires on the second scheduler pass.
        assert_eq!(schedule(&mut barricade, Vec3::Z, false, false, Some((6.0, 0.3)), 1.0, false, 1.0 / 60.0), None);
        let r = schedule(&mut barricade, Vec3::Z, false, false, Some((6.0, 0.3)), 1.0, false, 1.0 / 60.0).unwrap();
        assert_eq!(r.group, Some("recoil2"));
        assert!((r.impulse.unwrap().length() - 6.0).abs() < 1e-5);
        // The 15th such hit kills (1500 -> <= 1): health left at 1.0, state 0x10.
        let mut n = 1;
        loop {
            n += 1;
            if let Outcome::Applied { lethal: true, death, .. } = hit(&mut barricade, &normal_med, 1.0, 3, Vec3::ZERO, Query::React, 0.016) {
                assert!(death);
                break;
            }
        }
        assert_eq!(n, 15);
        assert_eq!(barricade.health, 1.0);
        // Megatron (5) hits the player BumbleBee with MELEECOMBO_MAX: 225 x 2 capped 1 -> 300, flyback.
        let combo_max = imp("IMPACT_MELEECOMBO_MAX", 225.0, kind::MELEE, 3);
        let mut bb = Victim::new(1500.0, 3, true, [0, 1, 2, 3, 4]);
        assert_eq!(hit(&mut bb, &combo_max, 1.0, 5, Vec3::ZERO, Query::React, 0.016), Outcome::Applied { damage: 300.0, lethal: false, death: false });
        assert_eq!(bb.invulnerable, 0.5);
        mercy_tick(&mut bb, 0.016);
        assert!((bb.mercy - 3.1666667).abs() < 1e-3, "{}", bb.mercy);
        // BumbleBee (3) hits Megatron (5) with MELEECOMBO_MAX: 225 x 0.5 = 112.5 -> 200.
        let mut mega = Victim::new(1500.0, 5, false, [0, 1, 2, 3, 4]);
        assert_eq!(hit(&mut mega, &combo_max, 1.0, 3, Vec3::ZERO, Query::React, 0.016), Outcome::Applied { damage: 200.0, lethal: false, death: false });
    }

    #[test]
    fn refused_hits_deal_no_damage_unless_lethal() {
        let normal_max = imp("IMPACT_MELEENORMAL_MAX", 150.0, kind::MELEE, 2);
        let mut v = Victim::new(1500.0, 3, false, [0, 1, 2, 3, 4]);
        assert_eq!(hit(&mut v, &normal_max, 1.0, 3, Vec3::ZERO, Query::Refuse, 0.016), Outcome::Refused);
        assert_eq!(v.health, 1500.0);
        v.health = 150.0;
        assert!(matches!(hit(&mut v, &normal_max, 1.0, 3, Vec3::ZERO, Query::Refuse, 0.016), Outcome::Applied { lethal: true, .. }));
        // Optimus/Starscream RecoilTypes 0 1 1 2 4: flyback -> recoil2; SPECIAL always flyback
        // (the table is skipped).
        assert_eq!(recoil_group(&[0, 1, 1, 2, 4], 3, 0), Some("recoil2"));
        assert_eq!(recoil_group(&[0, 1, 1, 2, 4], 1, IMPACT_SPECIAL), Some("flybackinair"));
        assert_eq!(recoil_group(&[0, 1, 2, 3, 4], 1, IMPACT_SPECIAL), Some("flybackinair"));
        assert_eq!(melee_round(22, 225.0), 300.0);
        assert_eq!(melee_round(11, 225.0), 225.0);
    }

    #[test]
    fn state_queries() {
        let v = Victim::new(1500.0, 3, true, [0, 1, 2, 3, 4]);
        let q = |state, impact, kind| QueryInput { state, impact, kind, player: true, ..QueryInput::default() };
        // Attacking player: punches (0x16) and bullets (0x0b) refused, melee weapons react.
        assert_eq!(state_query(&q(state::MELEE, 0x16, kind::MELEE), &v).0, Query::Refuse);
        assert_eq!(state_query(&q(state::MELEE, 0x0b, kind::PHYSICS), &v).0, Query::Refuse);
        assert_eq!(state_query(&q(state::MELEE, 0x1c, kind::MELEE_WEAPON), &v).0, Query::React);
        // Rolling player: fists refused (3 -> melee needs 1), shockwave reacts; AI refuses weapons.
        assert_eq!(state_query(&q(state::DODGE, 0x15, kind::MELEE), &v).0, Query::PhysicsOnly);
        assert_eq!(state_query(&q(state::DODGE, 0x25, kind::MELEE), &v).0, Query::React);
        assert_eq!(state_query(&QueryInput { player: false, ..q(state::DODGE, 0x1b, kind::MELEE_WEAPON) }, &v).0, Query::Refuse);
        // Counter refuses unless heavy; strafe jump physics-only; specials always react.
        assert_eq!(state_query(&q(state::COUNTER, 0x0b, kind::PHYSICS), &v).0, Query::Refuse);
        assert_eq!(state_query(&q(state::STRAFE_JUMP, 0x15, kind::MELEE), &v).0, Query::PhysicsOnly);
        assert_eq!(state_query(&QueryInput { prevent_recoil: true, ..q(state::SONIC, 0x15, kind::MELEE) }, &v).0, Query::React);
        // Carry: melee knocks the object loose.
        assert_eq!(state_query(&QueryInput { holding: true, ..q(state::ORDINARY, 0x15, kind::MELEE) }, &v), (Query::PhysicsOnly, QueryEffect::KnockFromHands));
        // Heavy pending (flyback level) makes a blocker react.
        let mut heavy = v.clone();
        heavy.level = 3;
        heavy.impact = 0x1a;
        assert_eq!(state_query(&q(state::BLOCK, 0x1a, kind::MELEE), &heavy).0, Query::React);
        assert_eq!(state_query(&q(state::BLOCK, 0x15, kind::MELEE), &v).0, Query::Refuse);
    }

    #[test]
    fn hooks_see_this_hit() {
        // The query sees this hit's impact (D1): a flyback-level punch on a late blocker reacts.
        struct H(Option<(u8, u8)>, f32);
        impl HitHooks for H {
            fn notify(&mut self, _: &Victim, raw: f32) {
                self.1 = raw;
            }
            fn query(&mut self, v: &Victim) -> Query {
                self.0 = Some((v.impact, v.level));
                let q = QueryInput { state: state::BLOCK, impact: v.impact, kind: kind::MELEE, player: true, ..QueryInput::default() };
                state_query(&q, v).0
            }
        }
        let combo_max = imp("IMPACT_MELEECOMBO_MAX", 150.0, kind::MELEE, 3);
        let mut v = Victim::new(1500.0, 3, true, [0, 1, 2, 3, 4]);
        let mut h = H(None, 0.0);
        let out = hit_with(&mut v, &combo_max, 1.0, 3, Vec3::ZERO, &mut h, 0.016);
        assert_eq!(h.0, Some((combo_max.id, 3)));
        assert_eq!(h.1, 150.0);
        assert!(matches!(out, Outcome::Applied { .. }));
    }

    #[test]
    fn scheduler_expiry_and_vehicle_form() {
        // Level-0 expiry clears impact and class, keeps the accumulator.
        let mut v = Victim::new(1500.0, 3, false, [0, 1, 2, 3, 4]);
        v.timer = 0.01;
        v.impact = 7;
        v.attacker_class = 3;
        v.accumulated = 40.0;
        assert!(schedule(&mut v, Vec3::ZERO, false, false, None, 1.0, false, 0.016).is_none());
        assert_eq!((v.impact, v.attacker_class, v.accumulated), (0, 0, 40.0));
        // Vehicle form drops a pending level and the accumulator, timer untouched.
        v.timer = 0.01;
        v.level = 2;
        v.vehicle_form = true;
        assert!(schedule(&mut v, Vec3::ZERO, false, false, None, 1.0, false, 0.016).is_none());
        assert_eq!((v.level, v.accumulated, v.timer), (0, 0.0, 0.01));
    }
}
