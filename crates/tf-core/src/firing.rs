//! Weapon firing, projectile flight and explosion damage (research notes weapons.md
//! §1–§6 and the §10 oracle corrections; oracle-vehicle.md §3).
//!
//! Provenance: addresses are preferred-image VAs of the fingerprinted executable
//! (SHA-256 5aa3bd49…aefd0) and are given only to tie a rule to the routine it describes.
//! Several details the prose spec left open (operation order, the Hellfire wobble point,
//! the orientation basis, the collision-cadence condition, the reflect jitter) were
//! settled by reading the routines statically; they are described here in our own words.
//!
//! Precision: the native oracle ran with x87 control word 0x7f (24-bit precision), so every
//! arithmetic result is a correctly rounded binary32 value. This module therefore computes
//! in plain `f32` and keeps the native operation order wherever it changes the rounding.
//! A port of the extended-precision (0x37f) model is not provided.
//!
//! Scope: data definitions with the native defaults and quirks, the weapon record state
//! machine (canFire/consume/tick), the strafe-state trigger gate (static spec only), projectile
//! spawn/init, the per-tick projectile update (heat seek, Hellfire wobble, speed law, segment
//! test with the parity time slicing, impact precompute, bounce/reflect, detonation) and the
//! explosion area pass with flat damage. Paths that are not ported are reported through
//! [`Diagnostics::unsupported`] every time they would have run; nothing is silently skipped.
use crate::weapons::{Block, Catalog};
use glam::Vec3;
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// The native-code suites' frame step (global 0x7183bc at 60 fps), float32(1/60). Runtime code uses the
/// tick's own step ([`Pool::frame_dt`]).
pub const NATIVE_DT: f32 = 1.0 / 60.0;
/// Projectile enum size; unknown names resolve to this sentinel (0x4f7810).
pub const PROJECTILE_NONE: u8 = 0x46;
/// Explosion (EFX_*) enum size and "none" sentinel (0x4f1bf0).
pub const EFX_NONE: u16 = 0x66;
/// Impact enum size (0x4f3bf0); unknown names resolve to 0 = IMPACT_INVALID.
pub const IMPACT_COUNT: usize = 0x27;
/// Projectile pool size (pool ctor 0x4fd820).
pub const POOL_SLOTS: usize = 32;

/// Projectile definition flags (+0xa0).
pub mod flags {
    pub const BOUNCE: u32 = 0x01;
    pub const EXPLODE_WHEN_DEAD: u32 = 0x02;
    pub const DETONATE_ON_IMPACT: u32 = 0x04;
    pub const TRACK_TARGET_ON_LAUNCH: u32 = 0x08;
    pub const HELLFIRE: u32 = 0x10;
    pub const MORTAR: u32 = 0x20;
    pub const PROCESS_PHYSICS: u32 = 0x40;
    pub const TARGETABLE: u32 = 0x80;
}

/// Projectile enum values with index-specific native code.
pub mod index {
    pub const GRENADE: u8 = 0x05;
    pub const ARTILLERY_SHELL: u8 = 0x0c;
    pub const MORTAR_SHELL: u8 = 0x13;
    pub const FALLING_MORTAR: u8 = 0x14;
    pub const BUMBLEBEE_PLASMA: u8 = 0x16;
    pub const BLACKOUT_DISK: u8 = 0x18;
}

/// Loud bookkeeping for unported paths and data problems.
#[derive(Debug, Default, Clone)]
pub struct Diagnostics {
    /// Unported native path -> number of times it would have run.
    pub unsupported: BTreeMap<&'static str, u64>,
    pub warnings: Vec<String>,
}
impl Diagnostics {
    pub fn unsupported(&mut self, path: &'static str) {
        *self.unsupported.entry(path).or_default() += 1;
    }
    pub fn unsupported_total(&self) -> u64 {
        self.unsupported.values().sum()
    }
}

// ---------------------------------------------------------------------------------------
// Shared primitives: LCG, angle units, sine table, atan lookup, vector helpers.
// ---------------------------------------------------------------------------------------

/// Global LCG (0x618540, seed 0x2bf1a00): seed·1664525 + 1013904223; the result is the
/// float with the low 23 seed bits as mantissa and exponent of 1.0, minus 1 -> [0, 1).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Lcg {
    pub seed: u32,
}
impl Lcg {
    pub fn new(seed: u32) -> Self {
        Self { seed }
    }
    /// 0x618590: advance and return the raw seed.
    pub fn next_raw(&mut self) -> u32 {
        self.seed = self.seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.seed
    }
    pub fn next(&mut self) -> f32 {
        self.seed = self.seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f32::from_bits((self.seed & 0x7f_ffff) | 0x3f80_0000) - 1.0
    }
}

/// Sine table (0x2c2b220, filled by 0x61d880) as produced under 24-bit precision control:
/// the index·step product rounds to float32 before the sine. (Under 0x37f the product is
/// extended; that variant is `rotation::sine_table`. They differ by at most 2.4e-7.)
pub fn sine_table() -> &'static [f32] {
    static TABLE: OnceLock<Vec<f32>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let step = f32::from_bits(0x3949_0fdb);
        (0..32768).map(|i| f64::from(i as f32 * step).sin() as f32).collect()
    })
}
fn sin_units(angle: i32) -> f32 {
    sine_table()[((angle >> 1) & 0x7fff) as usize]
}
fn cos_units(angle: i32) -> f32 {
    sine_table()[((angle.wrapping_add(0x4000) >> 1) & 0x7fff) as usize]
}

/// First-octant arctangent table (0x6f2e78, 513 u16 entries): round(atan(i/512)·32768/π).
/// Recomputed here; verified against all 513 entries of the user's executable.
pub fn atan_table() -> &'static [u16] {
    static TABLE: OnceLock<Vec<u16>> = OnceLock::new();
    TABLE.get_or_init(|| {
        (0..=512)
            .map(|i| (f64::from(i) / 512.0).atan().mul_add(32768.0 / std::f64::consts::PI, 0.0).round() as u16)
            .collect()
    })
}

/// 0x61daf0: angle of (p, q) for p, q >= 0 in the first octant pair.
fn octant(p: f32, q: f32) -> u16 {
    let table = atan_table();
    if p > q {
        let i = ((q * 512.0) / p) as i32;
        0x4000u16.wrapping_sub(table[i.clamp(0, 512) as usize])
    } else {
        let i = ((p * 512.0) / q) as i32;
        table[i.clamp(0, 512) as usize]
    }
}

/// 0x61dd10: full-turn angle (65536 units) of the direction (a, b), atan2(a, b) in shape.
pub fn angle_units(a: f32, b: f32) -> i32 {
    if a == 0.0 {
        return if b < 0.0 { 0x8000 } else { 0 };
    }
    if b == 0.0 {
        return if a < 0.0 { 0xc000 } else { 0x4000 };
    }
    if a < 0.0 {
        if b < 0.0 { i32::from(octant(-a, -b)) + 0x8000 } else { -i32::from(octant(-a, b)) }
    } else if b < 0.0 {
        0x8000 - i32::from(octant(a, -b))
    } else {
        i32::from(octant(a, b))
    }
}

/// 0x61d7f0: square root with a zero result for negative input.
fn sqrt0(v: f32) -> f32 {
    if v < 0.0 { 0.0 } else { v.sqrt() }
}

/// 0x612700: normalise (sum order x², y², z²; zero vector for zero length). Returns length.
pub fn normalise(v: Vec3) -> (Vec3, f32) {
    let len = sqrt0(v.x * v.x + v.y * v.y + v.z * v.z);
    let inv = if len > 0.0 { 1.0 / len } else { 0.0 };
    (Vec3::new(inv * v.x, inv * v.y, inv * v.z), len)
}

/// 0x4abec0: a + b·s with the product rounded first.
fn add_scaled(a: Vec3, b: Vec3, s: f32) -> Vec3 {
    Vec3::new(b.x * s + a.x, b.y * s + a.y, b.z * s + a.z)
}

/// 0x6128d0: t·a + (1 − t)·b.
fn blend(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    let u = 1.0 - t;
    Vec3::new(t * a.x + u * b.x, u * b.y + t * a.y, u * b.z + t * a.z)
}

/// Projectile orientation (0x4f6ef0): yaw from (dir.x, dir.z), pitch from the yaw-free
/// direction, both quantised through the atan lookup and the sine table. Rows X, Y, Z;
/// Z is −dir (up to quantisation), X is horizontal.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Basis {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}
pub fn orientation(dir: Vec3) -> Basis {
    let yaw = angle_units(dir.x, dir.z);
    // 0x612230: rotate about Y by −yaw.
    let (c, s) = (cos_units(yaw.wrapping_neg()), sin_units(yaw.wrapping_neg()));
    let flat_y = dir.y;
    let flat_z = c * dir.z - dir.x * s;
    let pitch = angle_units(flat_y, -flat_z);
    // 0x6130f0 (rotation about X) followed by 0x6139a0 (yaw applied to each row).
    let (cp, sp) = (cos_units(pitch), sin_units(pitch));
    let (cy, sy) = (cos_units(yaw), sin_units(yaw));
    let row = |x: f32, y: f32, z: f32| Vec3::new(x * cy + sy * z, y, cy * z - x * sy);
    Basis { x: row(1.0, 0.0, 0.0), y: row(0.0, cp, sp), z: row(0.0, -sp, cp) }
}

// ---------------------------------------------------------------------------------------
// Enum tables and definitions.
// ---------------------------------------------------------------------------------------

/// Name -> index tables for the three compiled-in enums (projectile 0x68e860, EFX 0x6bcb78,
/// IMPACT 0x6bcd20). They live in the user's executable, so the host supplies them (keys are
/// matched case-insensitively). `complete` = false marks a partial table: names missing from
/// it resolve to the native sentinel and are reported, which is only exact for a full table.
#[derive(Debug, Clone, Default)]
pub struct EnumTables {
    pub projectiles: BTreeMap<String, u8>,
    pub explosions: BTreeMap<String, u16>,
    pub impacts: BTreeMap<String, u8>,
    pub complete: bool,
}
impl EnumTables {
    pub fn projectile(&self, name: &str) -> u8 {
        self.projectiles.get(&name.to_ascii_lowercase()).copied().unwrap_or(PROJECTILE_NONE)
    }
    pub fn explosion(&self, name: &str) -> u16 {
        self.explosions.get(&name.to_ascii_lowercase()).copied().unwrap_or(EFX_NONE)
    }
    pub fn impact(&self, name: &str) -> u8 {
        self.impacts.get(&name.to_ascii_lowercase()).copied().unwrap_or(0)
    }
    pub fn explosion_name(&self, index: u16) -> Option<&str> {
        self.explosions.iter().find(|(_, v)| **v == index).map(|(k, _)| k.as_str())
    }
}

/// A sound / trail / VFX reference: the native fields are indices with a "none" sentinel; a
/// never-defined (all-zero) projectile carries index 0 instead of the sentinel.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum Ref {
    #[default]
    None,
    /// Index 0 of the respective table (all-zero record of an undefined projectile).
    Zero,
    Named(String),
}

fn float(raw: &str) -> Option<f32> {
    crate::anim_config::number(raw)
        .ok()
        .or_else(|| raw.strip_suffix(['f', 'F']).and_then(|r| crate::anim_config::number(r).ok()))
}
/// Integer reader (0x65fba0) model: decimal integer; other text is reported and read as 0.
fn integer(raw: &str, owner: &str, key: &str, issues: &mut Vec<String>) -> i64 {
    match raw.parse::<i64>() {
        Ok(v) => v,
        Err(_) => {
            issues.push(format!("{owner} {key}: non-integer '{raw}' read as 0"));
            0
        }
    }
}
fn first_float(block: &Block, key: &str, values: &[String], issues: &mut Vec<String>) -> Option<f32> {
    let raw = values.first()?;
    let v = float(raw);
    if v.is_none() {
        issues.push(format!("{} {key}: unparsable '{raw}'", block.name));
    }
    v
}

/// weapontypes.cfg record (constructor 0x4152e0, key table 0x6b5018).
#[derive(Debug, Clone, PartialEq)]
pub struct WeaponDef {
    pub name: String,
    pub defined: bool,
    /// 9-bit ClipSize (+0 bits 0-8).
    pub clip: u16,
    /// Current ammo of the stored record (+0 bits 9-17): the constructor sets 1 and ClipSize
    /// only clamps it down, so a freshly copied record holds one round [EMU].
    pub ammo: u16,
    pub post_fire_delay: f32,
    pub reload_time: f32,
    pub fast_reload_time: f32,
    /// Cooldown rate +0x24 (1.0).
    pub rate: f32,
    pub hold_burst: f32,
    pub rotary_radius: f32,
    pub tracer_rate: u8,
    pub bullets_per_shot: u8,
    pub max_active: u8,
    pub close_damage: bool,
    pub close_damage_radius: f32,
    pub close_damage_force: f32,
    pub muzzle_particles: Vec<String>,
    pub muzzle_vfx: Vec<String>,
    pub projectile_vfx: Option<String>,
    /// Projectile enum or [`PROJECTILE_NONE`].
    pub projectile: u8,
}
impl WeaponDef {
    /// Default record (0x4152e0 / the undefined-name copy 0x4292b0). The undefined path leaves
    /// MaxActiveBullets, CloseDamage and +0x04/+0x08/+0x28/+0x3c as stack garbage; they are 0 here.
    pub fn default_record(name: &str) -> Self {
        Self {
            name: name.into(),
            defined: false,
            clip: 1,
            ammo: 1,
            post_fire_delay: 0.0,
            reload_time: 0.0,
            fast_reload_time: 0.0,
            rate: 1.0,
            hold_burst: 0.0,
            rotary_radius: 0.0,
            tracer_rate: 0,
            bullets_per_shot: 1,
            max_active: 0,
            close_damage: false,
            close_damage_radius: 0.0,
            close_damage_force: 0.0,
            muzzle_particles: Vec::new(),
            muzzle_vfx: Vec::new(),
            projectile_vfx: None,
            projectile: PROJECTILE_NONE,
        }
    }
    pub fn parse(block: &Block, tables: &EnumTables, issues: &mut Vec<String>) -> Self {
        let mut w = Self::default_record(&block.name);
        w.defined = true;
        for (key, values) in &block.entries {
            let raw = values.first().map(String::as_str).unwrap_or("");
            match key.to_ascii_lowercase().as_str() {
                "clipsize" => {
                    w.clip = (integer(raw, &block.name, key, issues) as u32 & 0x1ff) as u16;
                    w.ammo = w.ammo.min(w.clip);
                }
                "postfiredelay" => w.post_fire_delay = first_float(block, key, values, issues).unwrap_or(0.0),
                "reloadtime" => w.reload_time = first_float(block, key, values, issues).unwrap_or(0.0),
                "fastreloadtime" => w.fast_reload_time = first_float(block, key, values, issues).unwrap_or(0.0),
                "holdburst" => w.hold_burst = first_float(block, key, values, issues).unwrap_or(0.0),
                "rotaryradius" => w.rotary_radius = first_float(block, key, values, issues).unwrap_or(0.0),
                "tracerrate" => w.tracer_rate = integer(raw, &block.name, key, issues) as u8,
                "bulletspershot" => w.bullets_per_shot = (integer(raw, &block.name, key, issues) & 0xf) as u8,
                "maxactivebullets" => w.max_active = (integer(raw, &block.name, key, issues) & 0xf) as u8,
                "closedamage" => w.close_damage = true,
                "closedamageradius" => w.close_damage_radius = first_float(block, key, values, issues).unwrap_or(0.0),
                "closedamageforce" => w.close_damage_force = first_float(block, key, values, issues).unwrap_or(0.0),
                "muzzleparticle" if w.muzzle_particles.len() < 2 => w.muzzle_particles.push(raw.into()),
                "muzzlevfx" if w.muzzle_vfx.len() < 2 => w.muzzle_vfx.push(raw.into()),
                "muzzleparticle" | "muzzlevfx" => issues.push(format!("{}: third {key} ignored", block.name)),
                "projectilevfx" => w.projectile_vfx = Some(raw.into()),
                "projectile" => {
                    w.projectile = tables.projectile(raw);
                    if w.projectile == PROJECTILE_NONE {
                        issues.push(format!("{}: projectile {raw} not in the projectile enum table", block.name));
                    }
                }
                "explosion" => {} // shared no-op handler 0x43bdd0
                other => issues.push(format!("{}: key {other} not in the weapon key table (ignored)", block.name)),
            }
        }
        w
    }
}

/// projectiletypes.cfg record (0x76d500 + idx·0xb0; block start 0x50aec0, keys 0x6be3c8).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ProjectileDef {
    pub index: u8,
    /// False: never defined in the file -> all-zero record (sound 0, explosion 0, trail 0).
    pub defined: bool,
    pub model: Option<String>,
    pub model_low: Option<String>,
    pub model_high: Option<String>,
    /// Spread (+0x30..+0x38) and its "set" word (+0x3c).
    pub spread: [f32; 3],
    pub spread_set: bool,
    /// Spin as written (degrees); the native angle-unit conversion is visual only. Parser 0x50b440 (COMB-5b):
    /// units = trunc(v * 182.04445); a negative token becomes -(r * v) with one LCG draw at cfg load.
    pub spin: [f32; 3],
    pub spin_set: bool,
    /// LaunchDirection (+0x50..+0x5c): read only by the ProcessPhysics spawner 0x427740 (COMB-5a), so dead data
    /// for every other projectile (BLACKOUTDISK's `0 0 10`).
    pub launch_direction: Option<[f32; 3]>,
    pub min_speed: f32,
    pub min_speed_multiplier: f32,
    pub peak_speed_modifier: f32,
    pub acceleration: f32,
    pub gravity: f32,
    /// LiftTime: decremented globally per definition at runtime (see [`Pool::lift_time`]).
    pub lift_time: f32,
    pub lift_speed: f32,
    pub lock_speed: f32,
    pub range: f32,
    /// ReflectFromNoDamage; a parsed 0 becomes 1.0 (0x50b210).
    pub reflect: f32,
    /// Life +0x88 / DetonateTime +0x8c: read only by the physics-object pass 0x504140 for ProcessPhysics objects
    /// (COMB-5a); a plain projectile's life is Range / speed (BLACKOUTDISK: 300 / 150 = 2 s, its Life 2.0 matches
    /// by coincidence, DetonateTime 1.0 is dead).
    pub life: f32,
    pub detonate_time: f32,
    /// HeatSeek; keyword without a positive value -> 0.6 (0x50b310).
    pub heat_seek: f32,
    pub trail_rate: i32,
    pub debug_colour: Option<Vec<String>>,
    pub process_physics: Option<String>,
    pub flags: u32,
    pub sound: Ref,
    /// EFX index, [`EFX_NONE`] when no Explosion key (block default), 0 for an undefined record.
    pub explosion: u16,
    pub trail: Ref,
}
impl ProjectileDef {
    /// Never-defined record: all zero (static storage).
    pub fn zero(index: u8) -> Self {
        Self { index, sound: Ref::Zero, trail: Ref::Zero, explosion: 0, ..Default::default() }
    }
    pub fn parse(block: &Block, index: u8, tables: &EnumTables, issues: &mut Vec<String>) -> Self {
        let mut p = Self { index, defined: true, explosion: EFX_NONE, ..Default::default() };
        for (key, values) in &block.entries {
            let raw = values.first().map(String::as_str).unwrap_or("");
            let mut num = || first_float(block, key, values, issues).unwrap_or(0.0);
            let lower = key.to_ascii_lowercase();
            match lower.as_str() {
                "model" => p.model = Some(raw.into()),
                "modellowres" => p.model_low = Some(raw.into()),
                "modelhighres" => p.model_high = Some(raw.into()),
                "spread" | "spin" | "launchdirection" => {
                    let v: Vec<f32> = values.iter().take(3).map(|s| float(s).unwrap_or(0.0)).collect();
                    if v.len() < 3 {
                        issues.push(format!("{} {key}: expected three values", block.name));
                    }
                    let mut a = [0.0; 3];
                    for (i, x) in v.into_iter().enumerate() {
                        a[i] = x;
                    }
                    match lower.as_str() {
                        "spread" => (p.spread, p.spread_set) = (a, true),
                        "spin" => {
                            if a.iter().any(|v| *v < 0.0) {
                                // 0x50b440 (COMB-5b): v < 0 -> -(r * v) in [0, |v|) from one draw of the shared LCG at
                                // cfg load. No shipped Spin is negative; the parser has no LCG here, so it stays loud.
                                issues.push(format!("{} Spin: negative value draws the LCG at cfg load (0x50b440, not ported)", block.name));
                            }
                            (p.spin, p.spin_set) = (a, true);
                        }
                        _ => p.launch_direction = Some(a),
                    }
                }
                "minspeedvalue" => p.min_speed = num(),
                "minspeedmultiplier" => p.min_speed_multiplier = num(),
                "peakspeedmodifier" => p.peak_speed_modifier = num(),
                "acceleration" => p.acceleration = num(),
                "gravity" => p.gravity = num(),
                "lifttime" => p.lift_time = num(),
                "liftspeed" => p.lift_speed = num(),
                "lockspeed" => p.lock_speed = num(),
                "range" => p.range = num(),
                "reflectfromnodamage" => {
                    let v = num();
                    p.reflect = if v == 0.0 { 1.0 } else { v };
                }
                "life" => p.life = num(),
                "detonatetime" => p.detonate_time = num(),
                "heatseek" | "tracktargetonlaunch" => {
                    let v = values.first().and_then(|s| float(s)).unwrap_or(0.0);
                    p.heat_seek = if v <= 0.0 { 0.6 } else { v };
                    if lower == "tracktargetonlaunch" {
                        p.flags |= flags::TRACK_TARGET_ON_LAUNCH;
                    }
                }
                "trailrate" => p.trail_rate = integer(raw, &block.name, key, issues) as i32,
                "crapdraw" => p.debug_colour = Some(values.clone()),
                "processphysics" => {
                    p.flags |= flags::PROCESS_PHYSICS;
                    p.process_physics = Some(raw.into());
                }
                "bounce" => p.flags |= flags::BOUNCE,
                "explodewhendead" => p.flags |= flags::EXPLODE_WHEN_DEAD,
                "detonateonimpact" => p.flags |= flags::DETONATE_ON_IMPACT,
                "hellfireprocess" => p.flags |= flags::HELLFIRE,
                "mortarprocess" => p.flags |= flags::MORTAR,
                "targetable" => p.flags |= flags::TARGETABLE,
                "soundeffect" => p.sound = Ref::Named(raw.into()),
                "explosion" => {
                    p.explosion = tables.explosion(raw);
                    if p.explosion == EFX_NONE {
                        issues.push(format!("{}: explosion {raw} not in the EFX table", block.name));
                    }
                }
                "trail" => p.trail = Ref::Named(raw.into()),
                other => issues.push(format!("{}: key {other} not in the projectile key table (ignored)", block.name)),
            }
        }
        p
    }
    pub fn has(&self, flag: u32) -> bool {
        self.flags & flag != 0
    }
}

/// explosion.cfg record (0x7623e0 + idx·0x1a0, keys 0x6be500). Absent keys are 0.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ExplosionDef {
    pub index: u16,
    pub defined: bool,
    pub sound_volume: f32,
    pub force: f32,
    pub radius: f32,
    pub building_radius_min_scale: f32,
    pub building_radius_max_scale: f32,
    pub building_radius_min_max: f32,
    pub building_radius_min: f32,
    pub building_radius_max: f32,
    pub building_damage_start: f32,
    pub building_damage_end: f32,
    pub camera_shake_time: f32,
    pub camera_shake_amp: f32,
    pub camera_shake_freq: f32,
    pub pad_rumble_scale: f32,
    pub max_building_damage: i32,
    pub force_physics_scale: f32,
    pub force_damage_scale: f32,
    pub chain_trigger_time: f32,
    pub knockback_radius: f32,
    pub recoil_radius: f32,
    pub is_weapon_impact: bool,
    pub impact_type: u8,
    pub effects: Vec<(String, Vec<String>)>,
}
impl ExplosionDef {
    /// The building numbers the request fill 0x4f9e30 reads from this record.
    pub fn building(&self) -> crate::building::ExplosionNumbers {
        crate::building::ExplosionNumbers {
            radius: self.radius,
            min_scale: self.building_radius_min_scale,
            max_scale: self.building_radius_max_scale,
            min_max: self.building_radius_min_max,
            radius_min: self.building_radius_min,
            radius_max: self.building_radius_max,
            damage_start: self.building_damage_start,
            damage_end: self.building_damage_end,
            max_damage: self.max_building_damage,
        }
    }

    pub fn parse(block: &Block, index: u16, tables: &EnumTables, issues: &mut Vec<String>) -> Self {
        let mut e = Self { index, defined: true, ..Default::default() };
        for (key, values) in &block.entries {
            let raw = values.first().map(String::as_str).unwrap_or("");
            let mut num = || first_float(block, key, values, issues).unwrap_or(0.0);
            match key.to_ascii_lowercase().as_str() {
                "soundeffectvolume" => e.sound_volume = num(),
                "force" => e.force = num(),
                "radius" => e.radius = num(),
                "buildingradiusminscale" => e.building_radius_min_scale = num(),
                "buildingradiusmaxscale" => e.building_radius_max_scale = num(),
                "buildingradiusminmax" => e.building_radius_min_max = num(),
                "buildingradiusmin" => e.building_radius_min = num(),
                "buildingradiusmax" => e.building_radius_max = num(),
                "buildingdamagestart" => e.building_damage_start = num(),
                "buildingdamageend" => e.building_damage_end = num(),
                "camerashaketime" => e.camera_shake_time = num(),
                "camerashakeamp" => e.camera_shake_amp = num(),
                "camerashakefreq" => e.camera_shake_freq = num(),
                "padrumblescale" => e.pad_rumble_scale = num(),
                "maxbuildingdamage" => e.max_building_damage = integer(raw, &block.name, key, issues) as i32,
                "forcephysicsscale" => e.force_physics_scale = num(),
                "forcedamagescale" => e.force_damage_scale = num(),
                "chaintriggertime" => e.chain_trigger_time = num(),
                "creatureknockbackradius" => e.knockback_radius = num(),
                "creaturerecoilradius" => e.recoil_radius = num(),
                "isweaponimpact" => e.is_weapon_impact = num() > 0.0,
                "impacttype" => e.impact_type = tables.impact(raw),
                "soundeffect" | "vfx" | "particleeffect" | "padrumblefx" | "chaintoefx" => {
                    e.effects.push((key.clone(), values.clone()))
                }
                other => issues.push(format!("{}: key {other} not in the explosion key table (ignored)", block.name)),
            }
        }
        e
    }
}

/// impacttypes.cfg record (0x724298 + idx·0x18; block start 0x4fac50 zeroes it).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ImpactDef {
    pub index: u8,
    pub damage: f32,
    pub impact_velocity: f32,
    pub instant_detonate: bool,
    pub no_player_recoil: bool,
    pub creature_hit_param: Option<String>,
    pub creature_recoil_type: Option<String>,
}
impl ImpactDef {
    pub fn parse(block: &Block, index: u8, issues: &mut Vec<String>) -> Self {
        let mut i = Self { index, ..Default::default() };
        for (key, values) in &block.entries {
            let raw = values.first().map(String::as_str).unwrap_or("");
            let mut num = || first_float(block, key, values, issues).unwrap_or(0.0);
            match key.to_ascii_lowercase().as_str() {
                "damage" => i.damage = num(),
                "impactvelocity" => i.impact_velocity = num(),
                "instantdetonate" => i.instant_detonate = num() > 0.0,
                "noplayerrecoil" => i.no_player_recoil = num() > 0.0,
                "creaturehitparam" => i.creature_hit_param = Some(raw.into()),
                "creaturerecoiltype" => i.creature_recoil_type = Some(raw.into()),
                other => issues.push(format!("{}: key {other} not in the impact key table (ignored)", block.name)),
            }
        }
        i
    }
    /// Native bits of +0x14 (instant detonate 1, no player recoil 2).
    pub fn flags(&self) -> u32 {
        u32::from(self.instant_detonate) | (u32::from(self.no_player_recoil) << 1)
    }
}

/// Default EFX per projectile index when the definition has no Explosion key (0x506990 jump
/// table 0x506bdc). `None` = request left at its defaults; `Some(None)` = mortar split.
fn default_efx(index: u8) -> Option<Option<u16>> {
    const T: [u16; 0x13] = [0xd, 0xd, 0xb, 0x12, 0xb, 0xc, 9, 0xa, 0xa, 0xb, 0xf, 0x12, 0x12, 0xf, 0xb, 0xffff, 0xf, 0xf, 0xb];
    match index {
        0x13 => Some(None),
        i if (i as usize) < T.len() && T[i as usize] != 0xffff => Some(Some(T[i as usize])),
        _ => None,
    }
}

/// All four record families built from the parsed source blocks.
#[derive(Debug, Clone)]
pub struct Definitions {
    pub tables: EnumTables,
    pub weapons: BTreeMap<String, WeaponDef>,
    /// Indexed by projectile enum; slot 0x46 is the scratch record.
    pub projectiles: Vec<ProjectileDef>,
    pub explosions: BTreeMap<u16, ExplosionDef>,
    pub impacts: Vec<ImpactDef>,
    pub issues: Vec<String>,
}
impl Definitions {
    pub fn build(catalog: &Catalog, tables: EnumTables) -> Self {
        let mut issues = Vec::new();
        if !tables.complete {
            issues.push("enum tables are partial: unlisted names resolve to the native sentinels".into());
        }
        let weapons = catalog
            .weapons
            .iter()
            .map(|(k, b)| (k.clone(), WeaponDef::parse(b, &tables, &mut issues)))
            .collect();
        let mut projectiles: Vec<ProjectileDef> = (0..=PROJECTILE_NONE).map(ProjectileDef::zero).collect();
        for block in catalog.projectiles.values() {
            let idx = tables.projectile(&block.name);
            if idx == PROJECTILE_NONE {
                issues.push(format!("Projectile {} not in the enum table: parsed into the scratch slot", block.name));
                continue;
            }
            projectiles[idx as usize] = ProjectileDef::parse(block, idx, &tables, &mut issues);
        }
        let mut explosions = BTreeMap::new();
        for block in catalog.explosions.values() {
            let idx = tables.explosion(&block.name);
            if idx == EFX_NONE {
                issues.push(format!("Explosion {} not in the EFX table (ignored)", block.name));
                continue;
            }
            explosions.insert(idx, ExplosionDef::parse(block, idx, &tables, &mut issues));
        }
        if !catalog.duplicates.is_empty() {
            issues.push(format!(
                "duplicate blocks (later kept; native explosion blocks would merge, projectile blocks reset): {:?}",
                catalog.duplicates
            ));
        }
        let mut impacts: Vec<ImpactDef> = (0..IMPACT_COUNT as u8).map(|i| ImpactDef { index: i, ..Default::default() }).collect();
        for block in catalog.impacts.values() {
            let idx = tables.impact(&block.name); // unknown -> 0 (IMPACT_INVALID is overwritten)
            if idx == 0 && !block.name.eq_ignore_ascii_case("IMPACT_INVALID") {
                issues.push(format!("IMPACT {} unknown: parsed over IMPACT_INVALID", block.name));
            }
            impacts[idx as usize] = ImpactDef::parse(block, idx, &mut issues);
        }
        Self { tables, weapons, projectiles, explosions, impacts, issues }
    }

    /// Weapon lookup (0x4167f0); an undefined name yields the default record (0x4292b0).
    pub fn weapon(&self, name: &str, diagnostics: &mut Diagnostics) -> WeaponDef {
        match self.weapons.get(&name.to_ascii_lowercase()) {
            Some(w) => w.clone(),
            None => {
                diagnostics.warnings.push(format!("undefined weapon {name}: default record (clip 1, no projectile)"));
                WeaponDef::default_record(name)
            }
        }
    }
    pub fn projectile(&self, index: u8) -> &ProjectileDef {
        &self.projectiles[(index as usize).min(PROJECTILE_NONE as usize)]
    }
    pub fn explosion(&self, index: u16) -> ExplosionDef {
        self.explosions.get(&index).cloned().unwrap_or(ExplosionDef { index, ..Default::default() })
    }
    pub fn impact(&self, index: u8) -> &ImpactDef {
        &self.impacts[(index as usize).min(IMPACT_COUNT - 1)]
    }
    /// 0x43bcd0: the weapon's projectile, or the WeaponType enum when the record has none.
    pub fn projectile_for(&self, weapon: &WeaponDef, weapon_type: u8) -> Option<u8> {
        let idx = if weapon.projectile == PROJECTILE_NONE { weapon_type } else { weapon.projectile };
        (idx < PROJECTILE_NONE).then_some(idx)
    }
}

/// Character WeaponType name -> weapon block name, for the aliases the notes document
/// (0x408cc0 enum chain + jump table 0x4723e0, not transcribed in full): TC_Missile shares the
/// TC_Artillery enum (0xf), so it fires the TC_Artillery weapon. Other names map to themselves.
pub fn weapon_block_for_type(name: &str) -> &str {
    if name.eq_ignore_ascii_case("TC_Missile") || name.eq_ignore_ascii_case("TC_Artillery") {
        "TC_Artillery"
    } else {
        name
    }
}

// ---------------------------------------------------------------------------------------
// Weapon record state machine.
// ---------------------------------------------------------------------------------------

/// Actor categories whose slots 0 and 1 get PostFireDelay 1.0 after the WeaponType load (0x471d52..0x471d79: byte
/// table 0x472504 indexed by category - 0xf, value 0 -> force) [Observed]: TripleC 0xf, DroneDefault(_a) 0x12/0x13,
/// DroneForklift(_a) 0x14/0x15 and 0x18..0x1f (DroneCement, DronePickupTruck, DroneArmouredCar, DroneTowTruck and
/// their _a). Not TripleCTurret 0x10, EnergonDrone 0x11 or DroneMig(_a) 0x16/0x17.
pub fn forced_post_fire_delay(category: u8) -> Option<f32> {
    matches!(category, 0xf | 0x12..=0x15 | 0x18..=0x1f).then_some(1.0)
}

/// Runtime copy of a weapon record (actor+0x1b34 + slot·0x70).
#[derive(Debug, Clone, PartialEq)]
pub struct WeaponState {
    pub clip: u16,
    pub ammo: u16,
    pub post_fire_delay: f32,
    /// Cooldown +0x10.
    pub cooldown: f32,
    pub reload_time: f32,
    /// Per-round trickle timer +0x18 ("ReloadTime").
    pub slow_timer: f32,
    pub fast_reload_time: f32,
    /// Full-refill timer +0x20 ("FastReloadTime").
    pub fast_timer: f32,
    pub rate: f32,
    pub hold_burst: f32,
    pub rotary_radius: f32,
    /// Rotary/tracer counter +0x30 (signed byte, cycles 0..9).
    pub counter: i8,
    pub tracer_rate: u8,
    pub bullets_per_shot: u8,
    pub max_active: u8,
    pub close_damage: bool,
    pub projectile: u8,
}
impl WeaponState {
    pub fn new(def: &WeaponDef) -> Self {
        Self {
            clip: def.clip,
            ammo: def.ammo,
            post_fire_delay: def.post_fire_delay,
            cooldown: 0.0,
            reload_time: def.reload_time,
            slow_timer: 0.0,
            fast_reload_time: def.fast_reload_time,
            fast_timer: 0.0,
            rate: def.rate,
            hold_burst: def.hold_burst,
            rotary_radius: def.rotary_radius,
            counter: 0,
            tracer_rate: def.tracer_rate,
            bullets_per_shot: def.bullets_per_shot,
            max_active: def.max_active,
            close_damage: def.close_damage,
            projectile: def.projectile,
        }
    }
    /// canFire 0x415490: ammo >= n and cooldown <= 0.
    pub fn can_fire(&self, n: u16) -> bool {
        self.ammo >= n && self.cooldown <= 0.0
    }
    /// Tracer test 0x4154c0 (ammo before the consume).
    pub fn is_tracer(&self) -> bool {
        self.tracer_rate != 0 && self.ammo % u16::from(self.tracer_rate) == 0
    }
    /// consume 0x415350. `infinite` = cheat flag 0x6fb268 bit 0x40. HUD bookkeeping not ported.
    pub fn consume(&mut self, n: u16, infinite: bool) {
        self.counter = ((i32::from(self.counter) + 1) % 10) as i8;
        if self.ammo != 0 {
            self.cooldown = f32::from_bits(0x38d1_b717); // 0.0001
        }
        if !infinite {
            let left = i32::from(self.ammo) - i32::from(n);
            self.ammo = if left <= 0 { 0 } else { left as u16 & 0x1ff };
        }
        if self.ammo != 0 {
            self.cooldown = self.post_fire_delay;
        }
    }
    /// Per-tick timers 0x4275b0. `active` = this owner's live projectiles of this type
    /// (only read when MaxActiveBullets > 0). Errors instead of looping forever on
    /// ReloadTime <= 0 with a pending trickle.
    pub fn tick(&mut self, dt: f32, active: usize) -> Result<(), &'static str> {
        if self.max_active > 0 && active >= usize::from(self.max_active) {
            self.slow_timer = self.reload_time;
            self.fast_timer = self.reload_time;
        } else {
            if self.slow_timer > 0.0 {
                self.slow_timer -= dt;
            }
            if self.fast_timer > 0.0 {
                self.fast_timer -= dt;
            }
            if self.cooldown > 0.0 {
                self.slow_timer = self.reload_time;
                self.fast_timer = self.fast_reload_time;
                self.cooldown -= dt * self.rate;
            }
        }
        if self.ammo < self.clip {
            if self.fast_timer <= 0.0 {
                self.ammo = self.clip;
            } else if self.slow_timer <= 0.0 {
                if self.reload_time <= 0.0 {
                    return Err("ReloadTime <= 0 with a pending trickle reload never terminates natively");
                }
                let mut slow = self.slow_timer;
                loop {
                    slow += self.reload_time;
                    self.ammo = (self.ammo + 1) & 0x1ff;
                    if slow > 0.0 {
                        break;
                    }
                }
                self.slow_timer = slow;
            }
        }
        Ok(())
    }
}

/// Strafe-state trigger gate (state 8 update 0x450b10, §2.3). Static spec only: not covered
/// by the oracle. Returns the slot to shoot and the charge multiplier m.
#[derive(Debug, Clone, Default)]
pub struct TriggerGate {
    pub shots: u32,
    pub hold: f32,
    pub charging: bool,
    pub selected: Option<usize>,
}
impl TriggerGate {
    pub fn update(&mut self, fire: [bool; 2], weapons: &[WeaponState], dt: f32) -> Option<(usize, f32)> {
        let selected = if fire[0] { Some(0) } else if fire[1] { Some(1) } else { None };
        let slot = selected.or(self.selected.filter(|_| self.charging))?;
        self.selected = selected;
        let w = weapons.get(slot)?;
        let held = selected.is_some();
        let mut release = false;
        if held && self.hold < w.hold_burst {
            self.hold += dt;
            self.charging = true;
        }
        if self.charging && (!held || self.hold >= w.hold_burst) {
            release = true;
        }
        let ratio = if w.hold_burst == 0.0 || self.hold == 0.0 { 0.0 } else { self.hold / w.hold_burst };
        let m = (1.0 + 5.0 * ratio).clamp(1.0, 6.0);
        let gate = (w.hold_burst == 0.0 && (held || self.shots == 0)) || release;
        if gate && w.can_fire(1) {
            self.hold = 0.0;
            self.charging = false;
            self.shots += 1;
            Some((slot, m))
        } else {
            None
        }
    }
}

/// RotaryRadius muzzle ring (0x44f490): muzzle + R·(cos θ·X + sin θ·Y), θ = counter·6553 units.
/// X, Y are the first two rows of the muzzle POI matrix. Operation order [INFERRED].
pub fn rotary_muzzle(muzzle: Vec3, poi_x: Vec3, poi_y: Vec3, radius: f32, counter: i8) -> Vec3 {
    if radius <= 0.0 {
        return muzzle;
    }
    let theta = i32::from(counter) * 6553;
    let (c, s) = (cos_units(theta), sin_units(theta));
    let ring = Vec3::new(c * poi_x.x + s * poi_y.x, c * poi_x.y + s * poi_y.y, c * poi_x.z + s * poi_y.z);
    add_scaled(muzzle, ring, radius)
}

// ---------------------------------------------------------------------------------------
// Host boundary.
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentHit {
    pub point: Vec3,
    pub normal: Vec3,
    pub distance: f32,
    /// Body hit, if it carries a damageable/creature (`None` for the static level).
    pub body: Option<u32>,
}

/// Current state of a lock target (the native lock struct holds pointers to these).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LockTarget {
    pub id: u32,
    pub position: Vec3,
    pub velocity: Vec3,
}

/// A lock target's actor as the lock type 6 branch of the heat seek reads it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LockActor {
    /// +0x628 (bit 0x1000: the vehicle simulation runs, i.e. vehicle form).
    pub flags: u32,
    /// 0x42afa0: the vehicle slot's air object has a scripted roll running (air +0x390 != 0, written by
    /// 0x43f2e0 when a spline follower passes a roll point).
    pub scripted_roll: bool,
    /// 0x445460: the actor's emitter point (the vehicle's position in vehicle form, else A+0x920).
    pub emitter: Vec3,
}

/// Lock data handed to a spawn (source lock struct; +0x10 bit0 = locked).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lock {
    pub target: u32,
    pub flags: u32,
    pub lock_type: u32,
}

/// Health/damage object fields used by the explosion pass (0x4fa920 layout, by role).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Damageable {
    /// Bounding radius +0x20.
    pub radius: f32,
    pub health: f32,
    /// Maximum health +0x88 (i16).
    pub max_health: i16,
    pub damage_accum: f32,
    pub last_damage: f32,
    /// Six susceptibility bytes +0xa2.
    pub susceptibility: [u8; 6],
    pub flags_a8: u8,
    pub flags_a9: u8,
    /// Team permissions (bits 0x04/0x08/0x10 = teams 0/1/2), bit 0x80 = ignore.
    pub flags_aa: u8,
    /// Mass class in bits 6-7.
    pub flags_ab: u8,
    pub mask: u32,
    pub creature: Option<Creature>,
    /// +0x8c / +0x90 counters touched by the damage routine.
    pub counter_8c: i16,
    pub timer_90: i16,
    pub last_hit_position: Vec3,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Creature {
    pub is_player: bool,
    pub team: u32,
}

/// Presentation and side effects the core does not own.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    SpawnSound { slot: usize, volume: f32 },
    Trail { slot: usize },
    HellfireVisual { slot: usize },
    /// Reflect routine entry (0x4f71a0), including head-on calls that change nothing.
    Reflect { slot: usize, normal: Vec3, factor: f32 },
    BounceSound { slot: usize },
    CreatureAlert { slot: usize, body: u32 },
    /// The request as applied (0x505810): the area pass's radius, force and physics scale and the
    /// probe point (centre - dir) for hosts with bodies outside this host interface.
    Explosion { efx: Option<u16>, centre: Vec3, radius: f32, force: f32, physics_scale: f32, probe: Vec3 },
    AreaTest { body: u32, distance: f32, limit: f32 },
    Impulse { body: u32, impulse: Vec3 },
    Damage { body: u32, amount: f32 },
    NoDamageReaction { body: u32 },
    CreatureHit { body: u32 },
    /// 0x505f60 -> creature pipeline 0x464e90: the host's damage handler applies `susceptibility` x the
    /// impact's DAMAGE with its CREATUREHITPARAM / CREATURERECOILTYPE; `source` is the hit source point
    /// (the event point: area damage carries no attacker object).
    CreatureDamage { body: u32, impact: u8, susceptibility: f32, source: Vec3 },
    Destruction { body: u32 },
}

/// Host queries (rays, targets, damageables) and the event sink.
pub trait FiringHost {
    /// Segment test 0x4f81b0: ray from `origin` along unit `dir` for `length`; `mask` 0x0b
    /// tests the static level and bodies, 0x1b skips the static level (bodies only).
    fn segment(&mut self, origin: Vec3, dir: Vec3, length: f32, mask: u32, team_filter: u32) -> Option<SegmentHit>;
    /// Spawn-time static-level ray (0x4fd6e0, world raycast flags 0x0e). Returns the hit point.
    fn impact_ray(&mut self, origin: Vec3, dir: Vec3, length: f32) -> Option<Vec3>;
    /// 0x4f9830 point-in-solid.
    fn point_in_solid(&mut self, point: Vec3) -> bool;
    fn lock_target(&mut self, target: u32) -> Option<LockTarget>;
    /// The actor behind a lock target (None: not an actor), for the lock type 6 branch of 0x503b40.
    fn lock_actor(&mut self, _target: u32) -> Option<LockActor> {
        None
    }
    /// Explosion sphere query 0x620110 (mask 0x400), in the engine's body order.
    fn explosion_candidates(&mut self, centre: Vec3, radius: f32) -> Vec<u32>;
    /// Shape point query (shape vtable +0x18) for `point` against `body`.
    fn closest_point(&mut self, body: u32, point: Vec3) -> Vec3;
    fn damageable(&mut self, body: u32) -> Option<&mut Damageable>;
    fn event(&mut self, event: Event);
    /// Whether a local player exists (gates the physics-object pass 0x504140, which acts only on ProcessPhysics
    /// objects; COMB-5c).
    fn has_local_player(&self) -> bool {
        false
    }
    /// The explosion's building-damage step (0x505b9a..0x505bc5, after the area pass): a host with buildings
    /// builds the request with `crate::building::explosion` (its own serial counter [0x770748]) and applies it.
    fn building_damage(&mut self, _req: &ExplosionRequest) {}
}

// ---------------------------------------------------------------------------------------
// Projectiles.
// ---------------------------------------------------------------------------------------

/// One pool slot (0x140 bytes natively). Fields are named by role with the native offset.
/// Init does not reset every field: stale values carry over from the slot's previous user,
/// exactly as natively (turn timer, impact point, wobble point, lock data).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Projectile {
    /// Projectile enum (+0xd0 bits 2-7).
    pub index: u8,
    /// +0xd0 bit1.
    pub active: bool,
    /// +0xd0 bit0 (cleared at init; meaning not traced).
    pub d0_bit0: bool,
    pub owner: Option<u32>,
    /// Orientation rows (+0x30/+0x40/+0x50).
    pub basis: Basis,
    pub pos: Vec3,
    pub dir: Vec3,
    /// Spawn-time static impact point +0x80.
    pub impact: Vec3,
    pub prev: Vec3,
    /// Spin +0xa0..+0xac (visual).
    pub spin: [f32; 3],
    /// Hellfire visual point +0xb0.
    pub wobble: Vec3,
    /// Hellfire midpoint fill (COMB-2): set for this tick when the straight step was over 4.0 units, the point halfway
    /// between the old and new wobble points; the trail emits there too (0x5095c1).
    pub trail_mid: Option<Vec3>,
    pub team: u32,
    /// Lock flags +0x14, target handle, entity snapshot +0xc4, lock type +0x20.
    pub lock_flags: u32,
    pub lock_target: u32,
    pub lock_entity: u32,
    pub lock_type: u32,
    pub gravity: f32,
    pub lock_speed: f32,
    pub speed: f32,
    /// Launch speed +0xe0 (before the >= 1 clamp).
    pub launch_speed: f32,
    /// Peak speed +0xe4 (launch + PeakSpeedModifier).
    pub peak: f32,
    pub life: f32,
    /// Life at spawn +0xec.
    pub life0: f32,
    /// Distance carried over skipped collision ticks +0xf0.
    pub carried: f32,
    pub heat_seek: f32,
    pub turn_timer: f32,
    /// +0xfc: bit0 impact point valid, bit1 forced impact, bit2 Hellfire active.
    pub flags_fc: u8,
    pub slot_index: u32,
    pub elapsed: f32,
    pub s0: f32,
    pub m: f32,
    pub field_110: u32,
    /// Hellfire amplitudes A (+0x114), B (+0x120) and periods F (+0x12c).
    pub wobble_a: [f32; 3],
    pub wobble_b: [f32; 3],
    pub wobble_f: [f32; 3],
    /// +0x138 world-raycast collision mode (never set by the ported paths).
    pub world_ray: bool,
}
impl Projectile {
    pub fn flags_d0(&self) -> u8 {
        (self.index << 2) | (u8::from(self.active) << 1) | u8::from(self.d0_bit0)
    }
    pub fn hellfire_active(&self) -> bool {
        self.flags_fc & 4 != 0
    }
}

/// Spawn arguments of the shot path 0x43bcd0 -> 0x415730 -> 0x509720 -> 0x5083d0.
#[derive(Debug, Clone, PartialEq)]
pub struct SpawnRequest {
    pub projectile: u8,
    pub muzzle: Vec3,
    pub direction: Vec3,
    pub team: u32,
    pub lock: Option<Lock>,
    /// Definition scalar def+0x61c[slot] (+0x108).
    pub s0: f32,
    /// Charge multiplier (+0x10c).
    pub m: f32,
    pub shooter_velocity: Option<Vec3>,
    pub bullets_per_shot: u8,
    /// Shooter speed used to push the muzzle forward by 2·dt·speed.
    pub shooter_speed: f32,
    pub owner: Option<u32>,
    /// BUMBLEBEEPLASMA spawn-sound volume 1.0 (player in a special mode); else 0.66.
    pub loud_plasma: bool,
}

/// Explosion request after the fill (0x4f9bf0 defaults + 0x4f9e30 fill), by role.
#[derive(Debug, Clone, PartialEq)]
pub struct ExplosionRequest {
    pub efx: Option<u16>,
    pub radius: f32,
    pub force: f32,
    pub force_physics_scale: f32,
    pub force_damage_scale: f32,
    pub impact_type: Option<u8>,
    pub team: u32,
    pub centre: Vec3,
    pub dir: Vec3,
    /// The EFX record's building numbers (0x4f9e30 fill: getters 0x50c360 / 0x50c3b0 / 0x50c070 / 0x50c090 /
    /// 0x50c1a0); None keeps the 0x4f9bf0 defaults (max 5.0, start 1.0, end 0.25, word 0xffff).
    pub building: Option<crate::building::ExplosionNumbers>,
}

/// The projectile pool manager (0x72428c) with its byte frame counter (+0x474) and the
/// per-definition LiftTime countdown (the native definition field itself).
#[derive(Debug, Clone)]
pub struct Pool {
    pub slots: Vec<Projectile>,
    pub frame_counter: u8,
    /// Seeks dropped by the lock type 6 branch (0x503b10) near a rolling flyer.
    pub madman_drops: u32,
    pub lift_time: Vec<f32>,
    pub diagnostics: Diagnostics,
    /// The current frame step (global 0x7183bc), set by [`Pool::update`], which runs before this tick's spawns.
    pub frame_dt: f32,
}

impl Pool {
    pub fn new(defs: &Definitions) -> Self {
        Self {
            slots: vec![Projectile::default(); POOL_SLOTS],
            frame_counter: 0,
            madman_drops: 0,
            lift_time: defs.projectiles.iter().map(|p| p.lift_time).collect(),
            diagnostics: Diagnostics::default(),
            frame_dt: NATIVE_DT,
        }
    }

    pub fn active_count(&self, owner: Option<u32>, index: u8) -> usize {
        self.slots.iter().filter(|p| p.active && p.index == index && p.owner == owner).count()
    }

    /// Shot from a weapon record (0x43bcd0): resolves the projectile, refuses the null and
    /// physics-object paths, then spawns BulletsPerShot projectiles. Returns the first slot.
    pub fn fire<H: FiringHost>(
        &mut self,
        defs: &Definitions,
        weapon: &WeaponState,
        weapon_type: u8,
        mut request: SpawnRequest,
        rng: &mut Lcg,
        host: &mut H,
    ) -> Option<usize> {
        if weapon.close_damage {
            self.diagnostics.unsupported("CloseDamage melee area request 0x507750");
            return None;
        }
        let idx = if weapon.projectile == PROJECTILE_NONE { weapon_type } else { weapon.projectile };
        if idx >= PROJECTILE_NONE {
            self.diagnostics.warnings.push("null projectile: weapon and WeaponType both 0x46 (native crash path)".into());
            return None;
        }
        if defs.projectile(idx).has(flags::PROCESS_PHYSICS) {
            self.diagnostics.unsupported("ProcessPhysics object spawner 0x427740");
            return None;
        }
        request.projectile = idx;
        request.bullets_per_shot = weapon.bullets_per_shot;
        self.spawn(defs, &request, rng, host)
    }

    /// 0x415730 loop: `bullets_per_shot` allocations; the lock is dropped when more than one.
    pub fn spawn<H: FiringHost>(&mut self, defs: &Definitions, request: &SpawnRequest, rng: &mut Lcg, host: &mut H) -> Option<usize> {
        let count = request.bullets_per_shot;
        if count == 0 {
            return None;
        }
        let lock = if count > 1 { None } else { request.lock };
        let mut muzzle = request.muzzle;
        let mut first = None;
        for _ in 0..count {
            let slot = self.allocate(defs, request, &mut muzzle, lock, rng, host);
            if first.is_none() {
                first = slot;
            }
        }
        first
    }

    /// 0x509720: first inactive slot; the muzzle is pushed along the direction by 2·dt·speed
    /// (in place, so later bullets of one shot start further out); then init.
    fn allocate<H: FiringHost>(
        &mut self,
        defs: &Definitions,
        request: &SpawnRequest,
        muzzle: &mut Vec3,
        lock: Option<Lock>,
        rng: &mut Lcg,
        host: &mut H,
    ) -> Option<usize> {
        let free = self.slots.iter().position(|p| !p.active);
        if free.is_none() && request.team == 1 {
            self.diagnostics.unsupported("pool full: slot reuse 0x4f74f0 for team 1");
        }
        let push = (self.frame_dt * request.shooter_speed) + (self.frame_dt * request.shooter_speed);
        *muzzle = add_scaled(*muzzle, request.direction, push);
        let i = free?;
        self.slots[i].slot_index = i as u32;
        self.init(i, defs, request, *muzzle, lock, rng, host);
        self.slots[i].active.then_some(i)
    }

    /// Projectile init 0x5083d0.
    #[allow(clippy::too_many_arguments)]
    fn init<H: FiringHost>(
        &mut self,
        i: usize,
        defs: &Definitions,
        request: &SpawnRequest,
        muzzle: Vec3,
        lock: Option<Lock>,
        rng: &mut Lcg,
        host: &mut H,
    ) {
        let idx = request.projectile;
        let def = defs.projectile(idx);
        let dir_in = request.direction;
        let mut forward = 0.0;
        if let Some(v) = request.shooter_velocity {
            let (vn, _) = normalise(v);
            let len = sqrt0((v.y * v.y + v.z * v.z) + v.x * v.x);
            forward = ((vn.z * dir_in.z + vn.y * dir_in.y) + vn.x * dir_in.x) * len;
            if !(forward > 0.0) {
                forward = 0.0;
            }
        }
        let p = &mut self.slots[i];
        p.team = request.team;
        p.s0 = request.s0;
        p.elapsed = 0.0;
        p.carried = 0.0;
        p.field_110 = 0xffff;
        p.index = idx;
        p.m = request.m;
        p.flags_fc &= 0xfc;
        p.gravity = def.gravity;
        p.spin = def.spin;
        p.d0_bit0 = false;
        p.active = true;
        p.owner = request.owner;
        p.pos = muzzle;
        p.basis = orientation(dir_in);
        p.dir = dir_in;
        if let Some(lock) = lock {
            p.lock_flags = lock.flags; // the struct copy overwrites the bit set just before
            p.lock_target = lock.target;
            p.lock_type = lock.lock_type;
            p.dir = normalise(dir_in).0;
            p.lock_entity = host.lock_target(lock.target).map_or(0, |t| t.id);
        } else {
            let s = def.spread;
            let r = rng.next();
            p.dir.x = (r * s[0] - s[0] * 0.5) + p.dir.x;
            let r = rng.next();
            p.dir.y = (r * s[1] - s[1] * 0.5) + p.dir.y;
            let r = rng.next();
            p.dir.z = (r * s[2] - s[2] * 0.5) + p.dir.z;
            p.dir = normalise(p.dir).0;
            p.lock_flags &= !1;
        }
        let mut sp = 0.0 * def.min_speed_multiplier; // the character path passes k = 0
        if sp < def.min_speed {
            sp = def.min_speed;
        }
        sp += forward;
        p.launch_speed = sp;
        p.speed = if sp > 1.0 { sp } else { 1.0 };
        p.peak = sp + def.peak_speed_modifier;
        p.life = def.range / p.speed;
        p.lock_speed = def.lock_speed;
        p.heat_seek = def.heat_seek;
        if def.sound != Ref::None {
            let volume = if idx == index::BUMBLEBEE_PLASMA && request.loud_plasma { 1.0 } else { f32::from_bits(0x3f28_f5c3) };
            host.event(Event::SpawnSound { slot: i, volume });
        }
        match idx {
            // Decoded (weapons.md COMB-5d/e) but reached by no roster character: ARTILLERY_SHELL comes from the script
            // / AI caller 0x4c2ccc and the ownerless Artillery / F22Artillery weapons; no shipped weapon names
            // MORTAR_SHELL; FALLING_MORTAR only from the mortar split. Loud until a roster path needs them.
            index::ARTILLERY_SHELL => self.diagnostics.unsupported("ARTILLERY_SHELL init 0x508a08 (scatter target, ray, ExplodeWhenDead)"),
            index::MORTAR_SHELL => self.diagnostics.unsupported("MORTAR_SHELL init 0x5088bf (upward launch, split)"),
            index::FALLING_MORTAR => self.diagnostics.unsupported("FALLING_MORTAR init 0x508744 (downward ray)"),
            _ => {}
        }
        let p = &mut self.slots[i];
        let hellfire = def.has(flags::HELLFIRE);
        p.flags_fc = (p.flags_fc & !4) | (u8::from(hellfire) << 2);
        if hellfire {
            for (k, base) in [1.0f32, 0.7, 0.3].into_iter().enumerate() {
                p.wobble_a[k] = base - rng.next() * 0.1;
            }
            for (k, base) in [1.0f32, 0.6, 0.45].into_iter().enumerate() {
                p.wobble_b[k] = base - rng.next() * 0.1;
            }
            for (k, base) in [24.0f32, 18.0, 12.0].into_iter().enumerate() {
                let r = rng.next();
                p.wobble_f[k] = base - (r + r);
            }
        }
        if !(p.heat_seek > 0.0) {
            if !def.has(flags::BOUNCE) && idx != index::ARTILLERY_SHELL {
                straight_impact(p, def, host);
            } else if !def.has(flags::MORTAR) {
                p.life = 3.0;
            }
        }
        p.prev = p.pos;
        p.life0 = p.life;
        let probe = Vec3::new(muzzle.x + dir_in.x, muzzle.y + dir_in.y, muzzle.z + dir_in.z);
        if host.point_in_solid(probe) {
            self.detonate(i, defs, None, rng, host);
        }
    }

    /// Pool update 0x509670: every active slot in order, then the frame counter.
    pub fn update<H: FiringHost>(&mut self, defs: &Definitions, dt: f32, rng: &mut Lcg, host: &mut H) {
        self.frame_dt = dt;
        for i in 0..self.slots.len() {
            if self.slots[i].active {
                self.tick(i, defs, dt, rng, host);
            }
        }
        // Physics-object pass 0x504140 (COMB-5c) [Observed]: it walks only the ProcessPhysics list pool+0x478
        // (entries of world-object type 0x43a: fuse, Life, contact detonation, seek). That list is filled only by
        // the spawner 0x427740, which this pool refuses loudly in `fire` (no shipped projectile has ProcessPhysics),
        // so with a local player the pass has nothing to do here.
        let _ = host.has_local_player();
        self.frame_counter = self.frame_counter.wrapping_add(1);
    }

    /// Per projectile 0x5093c0.
    fn tick<H: FiringHost>(&mut self, i: usize, defs: &Definitions, dt: f32, rng: &mut Lcg, host: &mut H) {
        let def = defs.projectile(self.slots[i].index);
        if self.slots[i].heat_seek > 0.0 {
            self.seek(i, def, dt, host);
        }
        if def.has(flags::MORTAR) {
            self.diagnostics.unsupported("MortarProcess per-tick update 0x506c30");
        }
        if self.slots[i].hellfire_active() {
            self.hellfire(i, defs, dt, rng, host);
        }
        let idx = self.slots[i].index as usize;
        if self.lift_time[idx] > 0.0 {
            // 0x4f6fe0 [operation order INFERRED]; never reached by shipped data.
            let p = &mut self.slots[i];
            p.pos.y += def.lift_speed * dt;
            self.lift_time[idx] -= dt;
        } else {
            speed_law(&mut self.slots[i], def, dt);
        }
        let p = &mut self.slots[i];
        p.basis = orientation(p.dir);
        if p.hellfire_active() {
            return;
        }
        let step = dt * p.speed;
        let length = step + p.carried;
        let always = p.heat_seek > 0.0 || def.gravity != 0.0 || p.life == p.life0;
        let (origin, dir) = (p.prev, p.dir);
        let mut hit = self.segment(i, origin, dir, length, step, always, host);
        if let Some(h) = hit {
            if def.has(flags::BOUNCE) {
                reflect(&mut self.slots[i], i, h.normal, f32::from_bits(0x3f33_3333), rng, host);
                host.event(Event::BounceSound { slot: i });
            }
            self.creature_alert(i, &h, host);
            if self.no_damage_reflect(i, def, &h, rng, host) {
                hit = None;
            }
        }
        if def.trail != Ref::None {
            host.event(Event::Trail { slot: i });
        }
        let p = &mut self.slots[i];
        p.life -= dt;
        let dead = p.life <= 0.0;
        if (dead && def.has(flags::EXPLODE_WHEN_DEAD)) || (hit.is_some() && def.has(flags::DETONATE_ON_IMPACT)) || p.flags_fc & 2 != 0 {
            self.detonate(i, defs, hit, rng, host);
        } else if dead || hit.is_some() {
            p.life = 0.0;
            p.active = false;
        }
    }

    /// Segment test 0x4fd400. Moves the projectile; returns the hit.
    #[allow(clippy::too_many_arguments)]
    fn segment<H: FiringHost>(
        &mut self,
        i: usize,
        origin: Vec3,
        dir: Vec3,
        length: f32,
        step: f32,
        always: bool,
        host: &mut H,
    ) -> Option<SegmentHit> {
        let counter = self.frame_counter;
        let p = &mut self.slots[i];
        let new = Vec3::new(step * p.dir.x + p.pos.x, step * p.dir.y + p.pos.y, step * p.dir.z + p.pos.z);
        if !always && ((counter ^ p.slot_index as u8) & 1) != 0 {
            p.carried = step + p.carried;
            p.pos = new;
            return None;
        }
        let filter = if p.team == 1 { 0x3d } else { 0xffff };
        if p.world_ray {
            self.diagnostics.unsupported("world-raycast collision mode (+0x138)");
        }
        let p = &mut self.slots[i];
        let mask = if p.index == index::GRENADE || p.index == index::BLACKOUT_DISK || always { 0x0b } else { 0x1b };
        if let Some(h) = host.segment(origin, dir, length, mask, filter) {
            p.pos = h.point;
            p.carried = 0.0;
            return Some(h);
        }
        if p.flags_fc & 1 != 0 {
            let sign = |v: f32| v.is_sign_negative();
            let crossed = if p.dir.x > p.dir.z {
                sign(p.prev.x - p.impact.x) != sign(new.x - p.impact.x)
            } else {
                sign(p.prev.z - p.impact.z) != sign(new.z - p.impact.z)
            };
            if crossed {
                p.pos = p.impact;
                p.flags_fc |= 2;
                p.prev = p.pos;
                p.carried = 0.0;
                return None;
            }
        }
        p.prev = new;
        p.carried = 0.0;
        p.pos = new;
        None
    }

    fn creature_alert<H: FiringHost>(&mut self, i: usize, hit: &SegmentHit, host: &mut H) {
        let Some(body) = hit.body else { return };
        let team = self.slots[i].team;
        let alert = host.damageable(body).and_then(|d| d.creature).is_some_and(|c| c.team != team);
        if alert {
            host.event(Event::CreatureAlert { slot: i, body });
        }
    }

    /// ReflectFromNoDamage 0x4fd310: immune body -> reflect, snap to the hit, cancel the hit.
    fn no_damage_reflect<H: FiringHost>(&mut self, i: usize, def: &ProjectileDef, hit: &SegmentHit, rng: &mut Lcg, host: &mut H) -> bool {
        if def.reflect == 0.0 {
            return false;
        }
        let Some(body) = hit.body else { return false };
        let Some(d) = host.damageable(body) else { return false };
        if d.susceptibility[3] & 0xf0 != 0 || d.susceptibility[4] != 0 {
            return false;
        }
        reflect(&mut self.slots[i], i, hit.normal, def.reflect, rng, host);
        host.event(Event::BounceSound { slot: i });
        self.slots[i].pos = hit.point;
        self.creature_alert(i, hit, host);
        true
    }

    /// Heat seek 0x503b40.
    fn seek<H: FiringHost>(&mut self, i: usize, def: &ProjectileDef, dt: f32, host: &mut H) {
        let p = &mut self.slots[i];
        if p.lock_flags & 1 == 0 {
            return;
        }
        // Lock type 6 (ShootLikeAMadMan) [Observed 0x503b57..0x503bd0]: when the lock target is an actor in
        // vehicle form (+0x628 bit 0x1000) whose air object runs a scripted roll (0x42afa0) and the
        // projectile is closer than 25 to its emitter point (0x445460; squared distance 0x4abde0 < 625),
        // 0x503b10 drops the seek for good (+0xf4 HeatSeek = 0) and the projectile flies on like an unlocked
        // one: a non-bouncing definition gets the straight-line impact point (0x4fd6e0), a bouncing
        // non-mortar one a life of 3 s. The seek itself is skipped this tick.
        if p.lock_type == 6 {
            if let Some(a) = host.lock_actor(p.lock_target).filter(|a| a.flags & 0x1000 != 0 && a.scripted_roll) {
                let p = &mut self.slots[i];
                let d = Vec3::new(a.emitter.x - p.pos.x, a.emitter.y - p.pos.y, a.emitter.z - p.pos.z);
                if d.z * d.z + d.y * d.y + d.x * d.x < 625.0 {
                    p.heat_seek = 0.0;
                    if !def.has(flags::BOUNCE) {
                        straight_impact(p, def, host);
                    } else if !def.has(flags::MORTAR) {
                        p.life = 3.0;
                    }
                    self.madman_drops += 1;
                    return;
                }
            }
        }
        let p = &mut self.slots[i];
        let target = host.lock_target(p.lock_target);
        let Some(t) = target.filter(|t| t.id == p.lock_entity) else {
            p.heat_seek = 0.0;
            return;
        };
        let lead = Vec3::new(t.velocity.x * 0.3, t.velocity.y * 0.3, t.velocity.z * 0.3);
        let aim = Vec3::new(lead.x + t.position.x, lead.y + t.position.y, lead.z + t.position.z);
        let (want, _) = normalise(Vec3::new(aim.x - p.pos.x, aim.y - p.pos.y, aim.z - p.pos.z));
        let ahead = (want.z * p.dir.z + want.y * p.dir.y) + want.x * p.dir.x;
        if ahead > 0.0 {
            p.speed = if p.speed < 240.0 { dt * 160.0 + p.speed } else { 240.0 };
            let t = if p.heat_seek.to_bits() == 2.0f32.to_bits() {
                f32::from_bits(0x3f19_999a)
            } else if p.heat_seek < 1.0 {
                p.heat_seek
            } else {
                1.0
            };
            p.dir = normalise(blend(want, p.dir, t)).0;
            if p.turn_timer > -1.0 {
                p.turn_timer = f32::from_bits(0x3eb3_3333);
            }
        } else if p.heat_seek.to_bits() == 2.0f32.to_bits() {
            self.diagnostics.unsupported("HeatSeek 2.0 turn-around blend 0x4ab230");
        }
    }

    /// HellfireProcess 0x508d70: straight segment test along dir, life/detonation, then the
    /// visual wobble point (+0xb0) evaluated at the remaining distance.
    fn hellfire<H: FiringHost>(&mut self, i: usize, defs: &Definitions, dt: f32, rng: &mut Lcg, host: &mut H) {
        let def = defs.projectile(self.slots[i].index);
        let p = &mut self.slots[i];
        p.basis = orientation(p.dir);
        let speed = if p.elapsed < 0.0 { p.speed * 0.25 } else { p.speed };
        let step = dt * speed;
        let (origin, dir) = (p.pos, p.dir);
        let old_wobble = p.wobble;
        let mut hit = self.segment(i, origin, dir, step, step, true, host);
        let p = &mut self.slots[i];
        p.life -= dt;
        if let Some(h) = hit {
            self.creature_alert(i, &h, host);
            if self.no_damage_reflect(i, def, &h, rng, host) {
                hit = None;
            }
        }
        let p = &mut self.slots[i];
        let dead = p.life <= 0.0;
        if (dead && def.has(flags::EXPLODE_WHEN_DEAD)) || (hit.is_some() && def.has(flags::DETONATE_ON_IMPACT)) || p.flags_fc & 2 != 0 {
            self.detonate(i, defs, hit, rng, host);
        } else if dead || hit.is_some() {
            p.life = 0.0;
            p.active = false;
        }
        let p = &mut self.slots[i];
        p.elapsed += dt;
        let remaining = (speed * p.life) as i32;
        let fi = remaining as f32;
        let mut acc = Vec3::ZERO;
        for k in 0..3 {
            let theta = (fi / p.wobble_f[k]) * 32768.0;
            let a_up = (16384.0 + theta) as i32;
            let sb = sin_units(a_up) * p.wobble_b[k];
            let v2 = Vec3::new(p.basis.y.x * sb, p.basis.y.y * sb, p.basis.y.z * sb);
            let sa = sin_units(theta as i32) * p.wobble_a[k];
            let v1 = add_scaled(v2, p.basis.x, sa);
            let point = Vec3::new(v1.x + p.pos.x, v1.y + p.pos.y, v1.z + p.pos.z);
            let point = add_scaled(point, p.basis.z, fi - speed * p.life);
            acc = Vec3::new(acc.x + point.x, acc.y + point.y, acc.z + point.z);
        }
        let third = f32::from_bits(0x3eaa_aaab);
        p.wobble = Vec3::new(acc.x * third, acc.y * third, acc.z * third);
        let age = p.life0 - p.life;
        if 0.2 > age {
            p.wobble = blend(p.wobble, p.pos, age * 5.0);
        }
        // Midpoint fill [Observed, projectile-draw.md COMB-2]: the straight-line step (not the wobble motion) over
        // 4.0 (0x68e978, equal does not count) adds an emit halfway between the old and new wobble points.
        let d = p.pos - origin;
        p.trail_mid = (d.length() > 4.0).then(|| Vec3::new((old_wobble.x + p.wobble.x) * 0.5, (old_wobble.y + p.wobble.y) * 0.5, (old_wobble.z + p.wobble.z) * 0.5));
        host.event(Event::HellfireVisual { slot: i });
    }

    /// Detonation 0x506990 and explosion apply 0x505810 -> area pass 0x507460.
    fn detonate<H: FiringHost>(&mut self, i: usize, defs: &Definitions, hit: Option<SegmentHit>, _rng: &mut Lcg, host: &mut H) {
        let p = self.slots[i].clone();
        let def = defs.projectile(p.index);
        let efx = if def.explosion != EFX_NONE {
            Some(def.explosion)
        } else {
            match default_efx(p.index) {
                Some(Some(e)) => Some(e),
                Some(None) => {
                    self.diagnostics.unsupported("MORTAR_SHELL split into FALLING_MORTAR 0x4fd940");
                    let p = &mut self.slots[i];
                    p.life = 0.0;
                    p.active = false;
                    return;
                }
                None => None,
            }
        };
        let mut request = match efx {
            Some(e) => {
                let x = defs.explosion(e);
                if !x.defined {
                    self.diagnostics.warnings.push(format!("explosion EFX {e} has no parsed block: zero request"));
                }
                ExplosionRequest {
                    efx,
                    radius: x.radius,
                    force: x.force,
                    force_physics_scale: x.force_physics_scale,
                    force_damage_scale: x.force_damage_scale,
                    impact_type: Some(x.impact_type),
                    team: p.team,
                    centre: p.pos,
                    dir: p.dir,
                    building: Some(x.building()),
                }
            }
            None => {
                self.diagnostics.unsupported("unfilled explosion request defaults (impact type not traced)");
                ExplosionRequest {
                    efx: None,
                    radius: 5.0,
                    force: 10000.0,
                    force_physics_scale: 1.0,
                    force_damage_scale: 1.0,
                    impact_type: None,
                    team: p.team,
                    centre: p.pos,
                    dir: p.dir,
                    building: None,
                }
            }
        };
        let creature_factor = hit
            .and_then(|h| h.body)
            .and_then(|b| host.damageable(b).and_then(|d| d.creature))
            .is_some_and(|c| !c.is_player);
        let factor = if creature_factor { f32::from_bits(0x3d4c_cccd) } else { 1.0 };
        request.force_damage_scale = (request.force_damage_scale * p.s0) * factor;
        request.force_physics_scale = (request.force_physics_scale * p.m) * factor;
        request.centre = if p.index == index::ARTILLERY_SHELL {
            p.wobble
        } else if let Some(h) = hit {
            h.point
        } else {
            p.pos
        };
        apply_explosion(defs, &request, host, &mut self.diagnostics);
        let p = &mut self.slots[i];
        p.life = 0.0;
        p.active = false;
    }
}

/// Speed law 0x4f7060.
fn speed_law(p: &mut Projectile, def: &ProjectileDef, dt: f32) {
    let s = p.speed;
    let mut v = Vec3::new(s * p.dir.x, s * p.dir.y, s * p.dir.z);
    if def.acceleration != 0.0 && p.speed < p.peak {
        let a = dt * def.acceleration;
        v = Vec3::new(a * p.dir.x + v.x, a * p.dir.y + v.y, a * p.dir.z + v.z);
    }
    if p.gravity != 0.0 {
        v.y = dt * p.gravity + v.y;
    }
    if p.gravity != 0.0 || def.acceleration > 0.0 {
        p.speed = sqrt0((v.z * v.z + v.x * v.x) + v.y * v.y);
    }
    p.dir = normalise(v).0;
}

/// Reflect 0x4f71a0 (factor k). A head-on hit (dir·n <= −1) changes nothing.
fn reflect<H: FiringHost>(p: &mut Projectile, slot: usize, n: Vec3, k: f32, rng: &mut Lcg, host: &mut H) {
    host.event(Event::Reflect { slot, normal: n, factor: k });
    let d = (p.dir.z * n.z + p.dir.y * n.y) + n.x * p.dir.x;
    if d <= -1.0 {
        return;
    }
    let t = Vec3::new(d * n.x * -2.0, d * n.y * -2.0, d * n.z * -2.0);
    p.dir = normalise(Vec3::new(t.x + p.dir.x, t.y + p.dir.y, t.z + p.dir.z)).0;
    p.dir.x = (rng.next() - 0.5) + p.dir.x;
    p.dir.y = (rng.next() + p.dir.y) + 0.5;
    p.dir.z = (rng.next() - 0.5) + p.dir.z;
    p.dir = normalise(p.dir).0;
    p.speed = k * p.speed;
    p.gravity = -27.0;
    p.spin = [0.0; 3];
    p.flags_fc &= !4;
    p.heat_seek = 0.0;
}

/// Susceptibility factor 0x4f3f20: impact id -> nibble of the six bytes -> table 0x6bce28.
pub fn susceptibility(bytes: &[u8; 6], impact: u8) -> f32 {
    const FACTOR: [f32; 16] = [0.0, 0.1, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 3.0, 4.0, 5.0, 10.0, 25.0, -1.0];
    let hi = |b: u8| b >> 4;
    let lo = |b: u8| b & 0xf;
    let nibble = match impact {
        0x01..=0x03 => hi(bytes[0]),
        0x04..=0x06 => lo(bytes[0]),
        0x07..=0x09 => lo(bytes[1]),
        // 0x4f3f20 jump tables 0x4f4044 / 0x4f4014 [Observed]: PROJECTILE_IRONHIDEBOSS (14) reads the PROJECTILE nibble
        // with SHILKA and MIN / MED / MAX; ARMOURPENETRATING is 15..17.
        0x0a..=0x0e => hi(bytes[3]),
        0x0f..=0x11 => hi(bytes[4]),
        0x12..=0x14 => lo(bytes[4]),
        0x15..=0x17 => hi(bytes[1]),
        0x18..=0x1a => lo(bytes[2]),
        0x1b..=0x1d => lo(bytes[3]),
        0x1e..=0x20 => hi(bytes[2]),
        0x21..=0x23 => hi(bytes[5]),
        0x24 => lo(bytes[5]),
        _ => return 1.0,
    };
    FACTOR[nibble as usize]
}

/// Area pass 0x507460 + damage 0x506180. Flat damage: the linear falloff is computed (and
/// scales the rigid-body impulse) but not used for damage.
pub fn apply_explosion<H: FiringHost>(defs: &Definitions, req: &ExplosionRequest, host: &mut H, diagnostics: &mut Diagnostics) {
    let probe = Vec3::new(req.centre.x - req.dir.x, req.centre.y - req.dir.y, req.centre.z - req.dir.z);
    host.event(Event::Explosion { efx: req.efx, centre: req.centre, radius: req.radius, force: req.force, physics_scale: req.force_physics_scale, probe });
    let query = if req.radius > 15.0 { req.radius } else { 15.0 };
    for body in host.explosion_candidates(req.centre, query) {
        let Some(d) = host.damageable(body) else { continue };
        if d.flags_aa & 0x80 != 0 {
            continue;
        }
        let limit = d.radius + req.radius;
        let q = host.closest_point(body, probe);
        let diff = Vec3::new(q.x - probe.x, q.y - probe.y, q.z - probe.z);
        let distance = sqrt0((diff.z * diff.z + diff.y * diff.y) + diff.x * diff.x);
        host.event(Event::AreaTest { body, distance, limit });
        if !(distance > f32::from_bits(0x3c23_d70a)) || !(distance < limit) {
            continue;
        }
        let falloff = 1.0 - distance / limit;
        // Rigid-body impulse [scale order INFERRED; every oracle case had a zero scale].
        let mass = [1.0f32, 0.75, 0.5, 0.0][usize::from(host.damageable(body).map_or(0, |d| d.flags_ab) >> 6)];
        let (n, _) = normalise(diff);
        let s1 = falloff * req.force;
        let s2 = (mass * req.force_physics_scale) * 0.05;
        host.event(Event::Impulse { body, impulse: Vec3::new(n.x * s1 * s2, n.y * s1 * s2, n.z * s1 * s2) });
        damage(defs, req, body, host, diagnostics);
        if let Some(d) = host.damageable(body) {
            let creature = d.creature.is_some();
            d.last_hit_position = probe;
            if creature {
                host.event(Event::CreatureHit { body });
            }
        }
    }
    host.building_damage(req);
}

fn damage<H: FiringHost>(defs: &Definitions, req: &ExplosionRequest, body: u32, host: &mut H, diagnostics: &mut Diagnostics) {
    let Some(impact_index) = req.impact_type else {
        diagnostics.unsupported("damage with an unfilled impact type");
        return;
    };
    let impact = defs.impact(impact_index).clone();
    let Some(d) = host.damageable(body) else { return };
    if d.flags_aa & 0x80 != 0 || d.flags_a8 & 0x80 != 0 {
        return;
    }
    let allowed = match req.team {
        0 => d.flags_aa & 0x04 != 0,
        1 => d.flags_aa & 0x08 != 0,
        2 => d.flags_aa & 0x10 != 0,
        _ => true,
    };
    if !allowed {
        return;
    }
    let sus = susceptibility(&d.susceptibility, impact_index);
    if sus == 0.0 {
        if d.creature.is_some() {
            host.event(Event::NoDamageReaction { body });
        }
        return;
    }
    if d.health < 0.0 && d.counter_8c > 0 && impact.instant_detonate && d.timer_90 <= 0 {
        d.counter_8c = 1;
    }
    let amount = sus * impact.damage;
    if d.creature.is_none() {
        let v = if sus < 0.0 { -1.0 } else { -amount + d.health };
        // Health setter 0x4f3010 (god-mode cheat path not ported): clamp to [−0.0001, max].
        let floor = f32::from_bits(0xb8d1_b717);
        d.health = if v < floor { floor } else if v > f32::from(d.max_health) { f32::from(d.max_health) } else { v };
        if d.flags_a9 & 0x80 != 0 && d.health < 0.0 {
            d.health = 1.0;
            return;
        }
    }
    let creature = d.creature.is_some();
    d.damage_accum += amount;
    d.last_damage = amount;
    d.flags_a9 |= 1;
    d.flags_a9 = (d.flags_a9 & !2) | (u8::from(req.team == 1) << 1);
    d.timer_90 = 0x33;
    d.last_hit_position = req.centre;
    if creature {
        // 0x505f60 -> creature pipeline 0x464e90 (health and reaction are the host's damage handler).
        host.event(Event::CreatureDamage { body, impact: impact_index, susceptibility: sus, source: req.centre });
    }
    host.event(Event::Damage { body, amount });
    host.event(Event::Destruction { body });
}

/// 0x4fd6e0: the straight-line static impact point along the current path (life x speed); none with
/// gravity.
fn straight_impact<H: FiringHost>(p: &mut Projectile, def: &ProjectileDef, host: &mut H) {
    if def.gravity != 0.0 {
        p.flags_fc &= !1;
    } else {
        let length = p.life * p.speed;
        match host.impact_ray(p.pos, p.dir, length) {
            Some(point) => {
                p.impact = point;
                p.flags_fc |= 1;
            }
            None => p.flags_fc &= !1,
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn forced_post_fire_delay_categories() {
        for c in [0xf, 0x12, 0x13, 0x14, 0x15, 0x18, 0x1b, 0x1f] {
            assert_eq!(forced_post_fire_delay(c), Some(1.0), "{c:#x}");
        }
        for c in [0, 3, 7, 0xe, 0x10, 0x11, 0x16, 0x17, 0x20] {
            assert_eq!(forced_post_fire_delay(c), None, "{c:#x}");
        }
    }

    #[test]
    fn susceptibility_nibbles_follow_the_native_table() {
        // byte 3 high = 2 (0.25), byte 4 high = 9 (2.0): IRONHIDEBOSS (14) takes the projectile nibble.
        let bytes = [0x55, 0x55, 0x55, 0x25, 0x95, 0x55];
        assert_eq!(super::susceptibility(&bytes, 13), 0.25);
        assert_eq!(super::susceptibility(&bytes, 14), 0.25);
        assert_eq!(super::susceptibility(&bytes, 15), 2.0);
        assert_eq!(super::susceptibility(&bytes, 37), 1.0);
    }

    use super::*;

    #[test]
    fn lcg_and_atan_match_native_values() {
        let mut r = Lcg::new(0);
        r.next();
        assert_eq!(r.seed, 1_013_904_223);
        let t = atan_table();
        // First and last entries of the executable's table 0x6f2e78.
        assert_eq!(&t[..6], &[0, 20, 41, 61, 81, 102]);
        assert_eq!(&t[510..], &[8172, 8182, 8192]);
        assert_eq!(angle_units(0.0, 1.0), 0);
        assert_eq!(angle_units(1.0, 0.0), 0x4000);
        assert_eq!(angle_units(0.0, -1.0), 0x8000);
        assert_eq!(angle_units(-1.0, 0.0), 0xc000);
        assert_eq!(angle_units(-1.0, -1.0), 0x8000 + 0x2000);
    }

    #[test]
    fn orientation_z_row_is_negative_direction() {
        let b = orientation(Vec3::new(0.0, 0.0, 1.0));
        assert!((b.z - Vec3::new(0.0, 0.0, -1.0)).length() < 1e-6);
        assert!((b.x - Vec3::new(1.0, 0.0, 0.0)).length() < 1e-6);
        assert!((b.y - Vec3::new(0.0, -1.0, 0.0)).length() < 1e-6);
    }

    #[test]
    fn weapon_timing_matches_recorded_rows() {
        // BumbleBeeMachineGun parsed record [EMU]: clip 10, ammo 1, delay 0.2, reloads 1.0.
        let mut def = WeaponDef::default_record("BumbleBeeMachineGun");
        (def.clip, def.post_fire_delay, def.reload_time, def.fast_reload_time) = (10, 0.2, 1.0, 1.0);
        let mut w = WeaponState::new(&def);
        let dt = NATIVE_DT;
        assert!(w.can_fire(1));
        w.consume(1, false);
        w.tick(dt, 0).unwrap();
        // Recorded frame 0: ammo 0, cooldown -0.016566667, timers 1.0, counter 1.
        assert_eq!((w.ammo, w.counter), (0, 1));
        assert_eq!(w.cooldown, -0.016566667705774307_f64 as f32);
        assert_eq!((w.slow_timer, w.fast_timer), (1.0, 1.0));
        let mut shots = vec![0];
        for frame in 1..360 {
            if w.can_fire(1) {
                w.consume(1, false);
                shots.push(frame);
            }
            w.tick(dt, 0).unwrap();
        }
        // Refill on frame 61, then a 13-frame cadence; 21 shots in 6 s; the emptying shot
        // at 179 has no delay and the refill brings the next at 241.
        assert_eq!(&shots[..4], &[0, 62, 75, 88]);
        assert!(shots.contains(&179) && shots.contains(&241));
        assert_eq!(shots.len(), 21);
    }

    #[test]
    fn heat_seek_default_and_reflect_quirk() {
        let block = crate::weapons::blocks(
            "Projectile P\n HeatSeek\n ReflectFromNoDamage 0\n Gravity -0.5\n ProcessArtillery\nEndProjectile",
            "Projectile",
            "EndProjectile",
        );
        let mut issues = Vec::new();
        let p = ProjectileDef::parse(&block[0], 3, &EnumTables::default(), &mut issues);
        assert_eq!(p.heat_seek, 0.6);
        assert_eq!(p.reflect, 1.0);
        assert_eq!(p.explosion, EFX_NONE);
        assert_eq!(issues.len(), 1); // ProcessArtillery is not a key
        let zero = ProjectileDef::zero(0x30);
        assert_eq!((zero.explosion, zero.sound.clone(), zero.range), (0, Ref::Zero, 0.0));
    }

    struct Empty;
    impl FiringHost for Empty {
        fn segment(&mut self, _: Vec3, _: Vec3, _: f32, _: u32, _: u32) -> Option<SegmentHit> {
            None
        }
        fn impact_ray(&mut self, _: Vec3, _: Vec3, _: f32) -> Option<Vec3> {
            None
        }
        fn point_in_solid(&mut self, _: Vec3) -> bool {
            false
        }
        fn lock_target(&mut self, _: u32) -> Option<LockTarget> {
            None
        }
        fn explosion_candidates(&mut self, _: Vec3, _: f32) -> Vec<u32> {
            Vec::new()
        }
        fn closest_point(&mut self, _: u32, p: Vec3) -> Vec3 {
            p
        }
        fn damageable(&mut self, _: u32) -> Option<&mut Damageable> {
            None
        }
        fn event(&mut self, _: Event) {}
    }

    #[test]
    fn bumblebee_spawn_and_first_tick_match_oracle() {
        let catalog = Catalog::parse(
            "",
            "Projectile BB\n Spread 0.1 0.06 0.1\n MinSpeedValue 45.0\n Range 300.0\n Explosion E\n \
             ReflectFromNoDamage 0.5\n DetonateOnImpact\n HeatSeek\n ExplodeWhenDead\n HellfireProcess\nEndProjectile",
            "Explosion E\n Radius 2.0\nEndExplosion",
            "",
        );
        let mut tables = EnumTables::default();
        tables.projectiles.insert("bb".into(), 0x15);
        tables.explosions.insert("e".into(), 43);
        let defs = Definitions::build(&catalog, tables);
        let mut pool = Pool::new(&defs);
        let mut rng = Lcg::new(0); // oracle machine start
        let request = SpawnRequest {
            projectile: 0x15,
            muzzle: Vec3::new(0.0, 1.0, 0.0),
            direction: Vec3::Z,
            team: 0,
            lock: None,
            s0: 1.0,
            m: 0.0,
            shooter_velocity: Some(Vec3::ZERO),
            bullets_per_shot: 1,
            shooter_speed: 0.0,
            owner: None,
            loud_plasma: false,
        };
        let slot = pool.spawn(&defs, &request, &mut rng, &mut Empty).unwrap();
        let p = &pool.slots[slot];
        // native-weapons-suite.json, BumbleBeeMachineGun/no_lock_far_wall spawn state.
        let dir = Vec3::new(0.036287483, 0.0074943234, 0.9993133);
        assert_eq!(p.dir, dir);
        assert_eq!((p.speed, p.life, p.flags_fc, p.flags_d0()), (45.0, 6.6666665, 4, 86));
        pool.update(&defs, NATIVE_DT, &mut rng, &mut Empty);
        let p = &pool.slots[slot];
        assert_eq!(p.pos, Vec3::new(0.027215615, 1.0056207, 0.749485));
        assert_eq!(p.wobble, Vec3::new(0.017674804, 1.0017363, 0.7706873));
        assert_eq!(p.life, 6.6499996);
        assert_eq!(rng.seed, 3_167_820_124); // seed at the next case's spawn
    }

    /// A lock target that is an actor in vehicle form at the origin, its air object rolling or not.
    struct Roller(bool);
    impl FiringHost for Roller {
        fn segment(&mut self, _: Vec3, _: Vec3, _: f32, _: u32, _: u32) -> Option<SegmentHit> {
            None
        }
        fn impact_ray(&mut self, _: Vec3, _: Vec3, _: f32) -> Option<Vec3> {
            None
        }
        fn point_in_solid(&mut self, _: Vec3) -> bool {
            false
        }
        fn lock_target(&mut self, _: u32) -> Option<LockTarget> {
            Some(LockTarget { id: 7, position: Vec3::ZERO, velocity: Vec3::ZERO })
        }
        fn lock_actor(&mut self, _: u32) -> Option<LockActor> {
            Some(LockActor { flags: 0x1000, scripted_roll: self.0, emitter: Vec3::ZERO })
        }
        fn explosion_candidates(&mut self, _: Vec3, _: f32) -> Vec<u32> {
            Vec::new()
        }
        fn closest_point(&mut self, _: u32, p: Vec3) -> Vec3 {
            p
        }
        fn damageable(&mut self, _: u32) -> Option<&mut Damageable> {
            None
        }
        fn event(&mut self, _: Event) {}
    }

    #[test]
    fn madman_seek_drops_near_a_rolling_flyer() {
        // 0x503b40 lock type 6: within 25 of a vehicle-form target whose air object runs a scripted roll,
        // 0x503b10 clears HeatSeek for good; farther away, or without the roll, the seek runs.
        let catalog = Catalog::parse("", "Projectile M
 MinSpeedValue 45.0
 Range 300.0
 HeatSeek
EndProjectile", "", "");
        let mut tables = EnumTables::default();
        tables.projectiles.insert("m".into(), 0x15);
        let defs = Definitions::build(&catalog, tables);
        for (rolling, z, dropped) in [(true, -20.0, true), (true, -30.0, false), (false, -20.0, false)] {
            let mut pool = Pool::new(&defs);
            let mut rng = Lcg::new(0);
            let request = SpawnRequest {
                projectile: 0x15,
                muzzle: Vec3::new(0.0, 0.0, z),
                direction: Vec3::Z,
                team: 0,
                lock: Some(Lock { target: 1, flags: 1, lock_type: 6 }),
                s0: 1.0,
                m: 0.0,
                shooter_velocity: Some(Vec3::ZERO),
                bullets_per_shot: 1,
                shooter_speed: 0.0,
                owner: None,
                loud_plasma: false,
            };
            let mut host = Roller(rolling);
            let slot = pool.spawn(&defs, &request, &mut rng, &mut host).unwrap();
            assert!(pool.slots[slot].heat_seek > 0.0);
            pool.update(&defs, NATIVE_DT, &mut rng, &mut host);
            assert_eq!(pool.slots[slot].heat_seek == 0.0, dropped, "rolling {rolling} z {z}");
            assert_eq!(pool.madman_drops, u32::from(dropped));
        }
    }

    #[test]
    fn susceptibility_classes() {
        let b = [0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc];
        assert_eq!(susceptibility(&b, 0x0c), 1.5); // PROJECTILE_MED -> byte3 high nibble 7
        assert_eq!(susceptibility(&b, 0x0e), 1.5); // IRONHIDEBOSS -> PROJECTILE class, byte3 hi 7 (0x4f4044)
        assert_eq!(susceptibility(&b, 0x0f), 2.0); // ARMOURPENETRATING_MIN -> byte4 hi 9
        assert_eq!(susceptibility(&b, 0x25), 1.0);
    }
}
