//! Energon pickups (research energon-pickups.md): the death drop 0x4392a0 with the PickupSpawn rows
//! (count routine 0x40b2b0), the pickup manager 0x4fd130 / 0x5053d0 and the pickup object (init
//! 0x4f6540, update 0x5050b0, physics 0x503580 -> pop 0x4fcd60 / landed bob 0x4f6700, collect
//! 0x4f67b0, draw 0x4fcb10). Engine-free: the host supplies the world ray, the player and the RNG.
//!
//! Per-frame constants without dt (the pop drag 0.985) are applied per fixed 60 Hz tick.
use crate::firing::{Lcg, sine_table};
use glam::Vec3;

/// Pickup kinds (`obj+0x10`): PICKUP_ENERGY_10 / _25 / _50 are 1 / 2 / 3 (parser 0x40abe0); 4 and 5
/// are other kinds the collect handler also heals for (5 never pops, never ages).
pub const ENERGY_10: u8 = 1;
pub const ENERGY_25: u8 = 2;
pub const ENERGY_50: u8 = 3;

/// World test of the pop flight (0x61fe60 with the collision mask [0x7707a0]): a sweep of a sphere of
/// the query struct's `+0x2c` = `+0x68 + 1.2` (3.2 at physics time) from `start` along unit `dir` for
/// `len`; returns the travel to contact. [Measured live 2026-11-27, research/captures/live/pickups1.csv:
/// a cube spawned at the drone's body centre (~2.1 m up) rises 1.8 m and lands ~1.0 m above its spawn
/// at age 1.00-1.02 s, i.e. ~3.2 m above the ground; it never lands on the way up. The per-collider
/// test behind vtable +0x20 (sphere, faces only, a start inside the band not hit) is INFERRED from that.]
pub type Sweep<'a> = &'a mut dyn FnMut(Vec3, Vec3, f32, f32) -> Option<f32>;

/// Sphere sweep against one triangle: the static path of 0x61fe60 is the static world's 0x635f80 -> 0x631320
/// (camera.md "CAM-2 eye sweep"), shared via tf_core::sweep (one-sided, faces, edges and vertices). It matches the
/// live pop: rising through the band moves away from the floor's front side (miss), and falling it lands with the
/// centre `radius` above the floor.
pub fn sweep_triangle(start: Vec3, dir: Vec3, len: f32, radius: f32, t: &[Vec3; 3]) -> Option<f32> {
    crate::sweep::triangle(start, dir, len, radius, t, 1, false)
}

/// Manager caps (0x4fd130): 20 pickups in all, and a new energy pickup (kinds 1..3) is refused
/// while 4 or more energy pickups exist.
pub const MAX_PICKUPS: usize = 20;
pub const MAX_ENERGY: usize = 4;

/// Heal fraction of ENERGY (`A+0x49c`) by kind (collect 0x4f67b0 jump table 0x4f6884).
pub fn heal_fraction(kind: u8) -> f32 {
    match kind {
        1 | 5 => f32::from_bits(0x3e4c_cccd), // 0.2
        2 => 0.25,
        3 | 4 => 0.5,
        _ => 0.0,
    }
}

/// Health after a collect: `health + fraction * energy`, clamped to [0, energy].
pub fn healed(kind: u8, health: f32, energy: f32) -> f32 {
    let h = health + heal_fraction(kind) * energy;
    if h < 0.0 {
        0.0
    } else if h > energy {
        energy
    } else {
        h
    }
}

/// One PickupSpawn row (def+0x62c, 0x14 bytes, at most 5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpawnRow {
    pub kind: u8,
    /// +4: always 1.0. The parser matches CHANCE but skips its value, so the configured chance is
    /// dead data [Observed 0x40abe0].
    pub chance: f32,
    /// +8 / +0xc: PLAYERHEALTHMIN / MAX x 0.01.
    pub health_min: f32,
    pub health_max: f32,
    /// +0x10 / +0x11: MINSPAWN / MAXSPAWN.
    pub min_spawn: u8,
    pub max_spawn: u8,
}

/// Parse one `PickupSpawn` argument list (`Type PICKUP_ENERGY_10 CHANCE 25.0 PLAYERHEALTHMIN 65.0 ...`).
/// Unknown types give `Err` (the row is not added).
pub fn parse_row(args: &[String]) -> Result<SpawnRow, String> {
    let mut row = SpawnRow { kind: 0, chance: 1.0, health_min: 0.0, health_max: 0.0, min_spawn: 0, max_spawn: 0 };
    let mut i = 0;
    let num = |s: Option<&String>| -> Result<f32, String> { s.ok_or("missing value")?.parse::<f32>().map_err(|e| e.to_string()) };
    while i < args.len() {
        let k = args[i].to_ascii_uppercase();
        let v = args.get(i + 1);
        match k.as_str() {
            "TYPE" => {
                row.kind = match v.map(|s| s.to_ascii_uppercase()).as_deref() {
                    Some("PICKUP_ENERGY_10") => ENERGY_10,
                    Some("PICKUP_ENERGY_25") => ENERGY_25,
                    Some("PICKUP_ENERGY_50") => ENERGY_50,
                    other => return Err(format!("unknown pickup type {other:?}")),
                }
            }
            "CHANCE" => {} // value skipped natively
            "PLAYERHEALTHMIN" => row.health_min = num(v)? * 0.01,
            "PLAYERHEALTHMAX" => row.health_max = num(v)? * 0.01,
            "MINSPAWN" => row.min_spawn = num(v)? as i32 as u8,
            "MAXSPAWN" => row.max_spawn = num(v)? as i32 as u8,
            _ => return Err(format!("unknown PickupSpawn key {k}")),
        }
        i += 2;
    }
    Ok(row)
}

/// Count routine 0x40b2b0: one RNG draw `u`; nothing when the clamped player health fraction `h` is
/// outside the row's band or `1 - chance > u`; else `trunc(1 + (u - min) / (max - min) * (maxs - mins))`.
/// Native quirk kept: the count uses `u`, not `h`, and never adds MINSPAWN (row 30-64.9 % gives 0, 1
/// or 2; row 0-29.9 % up to 7 before the manager's cap of 4).
pub fn spawn_count(row: &SpawnRow, h: f32, rng: &mut Lcg) -> Option<(u32, u8)> {
    let h = h.clamp(0.0, 1.0);
    let u = rng.next();
    if h < row.health_min || h > row.health_max {
        return None;
    }
    if 1.0 - row.chance > u {
        return None;
    }
    let span = f32::from(row.max_spawn) - f32::from(row.min_spawn);
    let n = (1.0 + (u - row.health_min) / (row.health_max - row.health_min) * span) as i32;
    Some((n.max(0) as u32, row.kind))
}

/// The level's energon override `[0x7707c0..c8]` (reset to 0 at mission start 0x4d7727; set by a
/// mission script command, hash 0xefed64e7, name OPEN). When `[0]` > 0 and the player is hurt, row 0
/// is replaced by one type-1 roll with the chance by health band.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LevelOverride(pub [f32; 3]);

/// Death drop 0x4392a0 (from the death explosion 0x44c8b0): the kinds to spawn for a non-player victim.
/// `energon_drone` = category 0x11 (EnergonDrone spawns nothing on the normal path).
pub fn death_drop(rows: &[SpawnRow], h: f32, energon_drone: bool, level: LevelOverride, rng: &mut Lcg) -> Vec<u8> {
    let mut out = Vec::new();
    for (slot, row) in rows.iter().take(5).enumerate() {
        if level.0[0] > 0.0 && h < 1.0 && slot == 0 {
            let chance = if h < 0.33 {
                level.0[0]
            } else if h < 0.66 {
                level.0[1]
            } else {
                level.0[2]
            };
            // [INFERRED: the roll passes when the draw is below the chance]
            if rng.next() < chance {
                out.push(ENERGY_10);
            }
        } else if energon_drone {
        } else if let Some((n, kind)) = spawn_count(row, h, rng) {
            out.extend(std::iter::repeat_n(kind, n as usize));
        }
    }
    out
}

/// Flags `obj+0x90`.
pub mod flags {
    /// Collected (no second collect, no magnet).
    pub const COLLECTED: u32 = 1;
    /// Popping: ballistic flight 0x4fcd60, scale grows in.
    pub const POPPING: u32 = 2;
    /// Fading out (collected, or 15 s old).
    pub const FADING: u32 = 4;
    /// Landed: bobbing 0x4f6700, magnet allowed.
    pub const LANDED: u32 = 8;
}

/// One pickup object (0xc0 bytes natively).
#[derive(Debug, Clone, PartialEq)]
pub struct Pickup {
    pub kind: u8,
    /// Matrix translation `+0x50`.
    pub position: Vec3,
    /// `+0x80..+0x88`.
    pub velocity: Vec3,
    pub flags: u32,
    /// Age `+0x60`, fade `+0x64`, collect radius `+0x68`, alpha `+0x6c`, bob phase `+0x70`, bob
    /// height `+0x74`, scale `+0x7c`.
    pub age: f32,
    pub fade: f32,
    pub radius: f32,
    pub alpha: f32,
    pub phase: f32,
    pub bob: f32,
    pub scale: f32,
    /// `+0x14`: cleared when the fade reaches 0.35 s; the manager then frees the object.
    pub alive: bool,
}

/// A collect this tick: the host heals the player, stamps the HUD heal flash, plays sound 0xd2
/// (volume 1.0) and starts effect 0x20 at the pickup.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Collected {
    pub kind: u8,
    pub position: Vec3,
    /// Still in the pop flight (live: most cubes near the player are taken in the air at age 0.412).
    pub popping: bool,
    pub age: f32,
}

fn table_sin(units: f32) -> f32 {
    sine_table()[(((units as i32) >> 1) & 0x7fff) as usize]
}

impl Pickup {
    /// Init 0x4f6540 with `pop` = param 3 (the manager passes 1): scatter speed `13 r`, direction
    /// normalise(2r - 1, 0, 2r - 1), up 6 m/s (kind 5: no velocity).
    pub fn new(kind: u8, position: Vec3, pop: bool, rng: &mut Lcg) -> Self {
        let mut p = Self { kind, position, velocity: Vec3::ZERO, flags: if pop { flags::POPPING } else { 0 }, age: 0.0, fade: 0.0, radius: 3.0, alpha: 0.0, phase: 0.0, bob: 0.0, scale: 1.0, alive: true };
        if pop && kind != 5 {
            let s = rng.next() * 13.0;
            let x = rng.next() * 2.0 - 1.0;
            let z = rng.next() * 2.0 - 1.0;
            let d = Vec3::new(x, 0.0, z).normalize_or_zero();
            p.velocity = Vec3::new(d.x * s, 6.0, d.z * s);
        }
        p
    }

    pub fn energy(&self) -> bool {
        (1..=3).contains(&self.kind)
    }

    /// Pop flight 0x4fcd60: horizontal drag 0.985 per tick (per frame natively: live 84-257 fps gave
    /// 0.02-0.28 per second, the port's 60 Hz 0.40), gravity 9.81, then the world sweep from half a
    /// metre behind along the old velocity direction, `|v| dt + 0.5` long; a hit puts the pickup at the
    /// contact, ends the pop and lands it.
    fn pop(&mut self, dt: f32, ray: Sweep) {
        let dir = self.velocity.normalize_or_zero();
        self.velocity.x *= 0.985;
        self.velocity.z *= 0.985;
        self.velocity.y += dt * -9.81;
        let speed = self.velocity.length();
        let start = self.position - dir * 0.5;
        let len = speed * dt + 0.5;
        if let Some(t) = (dir != Vec3::ZERO).then(|| ray(start, dir, len, self.radius + 1.2)).flatten() {
            self.position = start + dir * t;
            self.velocity.x *= 0.99;
            self.flags = (self.flags & !flags::POPPING) | flags::LANDED;
            self.velocity.y *= -0.99;
            self.velocity.z *= 0.99;
            return;
        }
        self.position += self.velocity * dt;
    }

    /// Landed 0x4f6700: no velocity, bob = 0.3 sin(phase turns), phase wraps at 5.
    fn landed(&mut self, dt: f32) {
        self.velocity = Vec3::ZERO;
        self.bob = table_sin(self.phase * 65536.0) * 0.3;
        if self.phase < 5.0 {
            self.phase += dt;
        } else {
            self.phase -= 5.0;
        }
    }

    /// Update 0x5050b0 for one tick. `player` = the player's position 0x445460 (= `A+0x920`, the body
    /// centre), `player_radius` = 0x437bc0. Returns a collect.
    pub fn update(&mut self, dt: f32, player: Vec3, player_radius: f32, ray: Sweep) -> Option<Collected> {
        let mut collected = None;
        self.radius = 2.0;
        let diff = self.position + Vec3::new(0.0, self.bob, 0.0) - player;
        let reach = player_radius + self.radius;
        if diff.length_squared() <= reach * reach && self.flags & flags::COLLECTED == 0 && (self.kind == 5 || self.age > f32::from_bits(0x3ecc_cccd)) {
            // Collect 0x4f67b0.
            self.flags |= flags::COLLECTED | flags::FADING;
            self.fade = 0.0;
            collected = Some(Collected { kind: self.kind, position: self.position, popping: self.flags & flags::POPPING != 0, age: self.age });
        }
        // Magnet: landed energy pickups within 30 m move toward the player at
        // 15 (1 - sin(90 deg (2 - d^2/900))) = 15 (1 - sin(90 deg d^2/900)) m/s (0x4ab070 snaps).
        let d2 = diff.length_squared();
        if self.flags & flags::COLLECTED == 0 && self.flags & flags::LANDED != 0 && self.energy() && d2 < 900.0 {
            let units = (1.0 - d2 * f32::from_bits(0x3a91_a2b4)) * 16384.0 + 16384.0;
            let speed = (1.0 - table_sin(units)) * 15.0;
            let step = dt * speed;
            let to = player - self.position;
            let dist = to.length();
            if dist > step {
                self.position += to * (step / dist);
            } else {
                self.position = player;
            }
        }
        // Blink after 12.5 s: hidden while sin(((age - 2.5) 0.4)^2 x 2.2 half turns) >= 0.5.
        self.alpha = 1.0;
        if self.age > 12.5 {
            let t = self.age - 2.5;
            let t = if t != 0.0 { t * f32::from_bits(0x3ecc_cccd) } else { 0.0 };
            if table_sin(t * t * 32768.0 * f32::from_bits(0x400c_cccd)) >= 0.5 {
                self.alpha = 0.0;
            }
        }
        self.alpha *= 1.0 - self.fade * f32::from_bits(0x4036_db6e);
        // Physics 0x503580 (the object-matrix tumble it also applies is not drawn: 0x4fcb10 uses
        // only the translation).
        if self.flags & flags::POPPING != 0 {
            self.pop(dt, ray);
        } else if self.flags & flags::LANDED != 0 {
            self.landed(dt);
        }
        if self.kind != 5 {
            self.age += dt;
        }
        let popping = self.flags & flags::POPPING != 0;
        if popping {
            self.scale = if self.age < f32::from_bits(0x3ecc_cccd) { self.age * 2.5 } else { 1.0 };
        }
        if self.fade >= f32::from_bits(0x3eb3_3333) {
            self.alive = false;
        }
        if self.flags & flags::FADING != 0 {
            self.fade += dt;
            if popping {
                self.scale = if self.fade < f32::from_bits(0x3eb3_3333) { 1.0 - self.fade * f32::from_bits(0x4036_db6e) } else { 1.0 };
            }
        }
        if (1..=5).contains(&self.kind) && self.age >= 15.0 {
            self.flags |= flags::FADING;
        }
        collected
    }

    /// Draw 0x4fcb10 placements: (heart translation, cubeFrame translation, heart alpha, frame alpha).
    /// Both spin about Y by `clock x 0.5` turns in opposite directions; the heart is scaled 2.5, the
    /// frame 0.9 [INFERRED: which of the two copies gets the +1.15 offset].
    pub fn draw_points(&self) -> (Vec3, Vec3, f32, f32) {
        let t = self.position + Vec3::new(0.0, self.bob - 1.0, 0.0);
        (t, t + Vec3::new(0.0, 1.15, 0.0), self.alpha, self.alpha * 0.25)
    }
}

/// Pickup manager `[0x724288]`: spawn 0x4fd130 and the update/free loop 0x5053d0.
#[derive(Debug, Clone, Default)]
pub struct Manager {
    pub pickups: Vec<Pickup>,
    /// Manager clock (`+0x604`, the draw spin) [INFERRED: seconds].
    pub clock: f32,
    pub spawned: u32,
    pub refused: u32,
    pub collected: u32,
    pub freed: u32,
}

impl Manager {
    pub fn spawn(&mut self, kind: u8, position: Vec3, rng: &mut Lcg) -> bool {
        let energy = self.pickups.iter().filter(|p| p.energy()).count();
        if self.pickups.len() >= MAX_PICKUPS || ((1..=3).contains(&kind) && energy >= MAX_ENERGY) {
            self.refused += 1;
            return false;
        }
        self.pickups.push(Pickup::new(kind, position, true, rng));
        self.spawned += 1;
        true
    }

    pub fn update(&mut self, dt: f32, player: Option<(Vec3, f32)>, ray: Sweep) -> Vec<Collected> {
        self.clock += dt;
        let mut out = Vec::new();
        // The object update returns at once without a player (0x5050c6).
        if let Some((pos, r)) = player {
            for p in &mut self.pickups {
                if let Some(c) = p.update(dt, pos, r, ray) {
                    out.push(c);
                }
            }
        }
        let before = self.pickups.len();
        self.pickups.retain(|p| p.alive);
        self.freed += (before - self.pickups.len()) as u32;
        self.collected += out.len() as u32;
        out
    }

    /// Draw spin angle (units of 65536 per turn) for the heart; the frame uses `0x10000 - angle`.
    pub fn spin_units(&self) -> i32 {
        (self.clock * 0.5 * 65536.0) as i32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rows() -> Vec<SpawnRow> {
        // dronedefaultsharedattribs.cfg (all drone configs share these rows).
        let a = |s: &str| s.split_whitespace().map(String::from).collect::<Vec<_>>();
        vec![
            parse_row(&a("Type PICKUP_ENERGY_10 CHANCE 25.0 PLAYERHEALTHMIN 65.0 PLAYERHEALTHMAX 100.0 MINSPAWN 1 MAXSPAWN 1")).unwrap(),
            parse_row(&a("Type PICKUP_ENERGY_10 CHANCE 50.0 PLAYERHEALTHMIN 30.0 PLAYERHEALTHMAX 64.9 MINSPAWN 1 MAXSPAWN 2")).unwrap(),
            parse_row(&a("Type PICKUP_ENERGY_10 CHANCE 80.0 PLAYERHEALTHMIN 0.0 PLAYERHEALTHMAX 29.9 MINSPAWN 1 MAXSPAWN 3")).unwrap(),
        ]
    }

    #[test]
    fn drop_counts() {
        let r = rows();
        assert_eq!(r[0].chance, 1.0);
        let mut rng = Lcg::new(7);
        // Full health: always exactly one type-1 cube (live: +300 of 1500 after each kill).
        for _ in 0..200 {
            assert_eq!(death_drop(&r, 1.0, false, LevelOverride::default(), &mut rng), vec![ENERGY_10]);
        }
        // 50 %: 0 to 3 by the draw (u < 0.3 -> 0, u >= 0.998 -> 3).
        let mut seen = [0u32; 4];
        for _ in 0..2000 {
            seen[death_drop(&r, 0.5, false, LevelOverride::default(), &mut rng).len()] += 1;
        }
        assert!(seen[..3].iter().all(|&n| n > 0), "{seen:?}");
        // 10 %: up to 7 (the manager caps energy pickups at 4).
        let max = (0..2000).map(|_| death_drop(&r, 0.1, false, LevelOverride::default(), &mut rng).len()).max().unwrap();
        assert_eq!(max, 7);
        assert!(death_drop(&r, 1.0, true, LevelOverride::default(), &mut rng).is_empty());
        let mut m = Manager::default();
        for _ in 0..7 {
            m.spawn(ENERGY_10, Vec3::ZERO, &mut rng);
        }
        assert_eq!((m.spawned, m.refused), (4, 3));
    }

    #[test]
    fn heal() {
        assert_eq!(healed(ENERGY_10, 1000.0, 1500.0), 1300.0);
        assert_eq!(healed(ENERGY_10, 1400.0, 1500.0), 1500.0);
        assert_eq!(healed(ENERGY_50, 100.0, 1500.0), 850.0);
    }

    #[test]
    fn pop_land_magnet_collect() {
        let mut rng = Lcg::new(3);
        // Front side up ((v1 - v0) x (v2 - v0) points +y): the native sweep is one-sided.
        let floor_tri = [Vec3::new(-1000.0, 0.0, -1000.0), Vec3::new(0.0, 0.0, 2000.0), Vec3::new(1000.0, 0.0, -1000.0)];
        let mut floor = |o: Vec3, d: Vec3, len: f32, r: f32| sweep_triangle(o, d, len, r, &floor_tri);
        let dt = 1.0 / 60.0;
        // Pop from a 2.05 m body centre with the player far away: rises through the sphere band, lands
        // with its centre 3.2 m up at age ~0.99 s (live 1.00-1.02 s), bobs, then the magnet pulls it in.
        let mut p = Pickup::new(ENERGY_10, Vec3::new(0.0, 2.05, 0.0), true, &mut rng);
        let player = Vec3::new(20.0, 0.0, 0.0);
        let mut landed_at = None;
        let mut collected_at = None;
        for i in 0..1200 {
            if p.update(dt, player, 1.0, &mut floor).is_some() {
                collected_at = Some(i);
                break;
            }
            if landed_at.is_none() && p.flags & flags::LANDED != 0 {
                landed_at = Some(i);
                assert!((p.position.y - 3.2).abs() < 1e-3, "{:?}", p.position);
            }
        }
        let l = landed_at.expect("lands");
        assert!((57..62).contains(&l), "landed at tick {l}");
        let c = collected_at.expect("magnet pulls it in");
        assert!(c > l);
        // Collected: fades for 0.35 s, then the object dies.
        for _ in 0..30 {
            p.update(dt, player, 1.0, &mut floor);
        }
        assert!(!p.alive);
        // Next to the player: no collect before 0.4 s of age (live heal ~0.9 s after the kill).
        let mut q = Pickup::new(ENERGY_10, player, true, &mut rng);
        q.velocity = Vec3::new(0.0, 6.0, 0.0);
        let first = (0..120).find(|_| q.update(dt, player, 1.0, &mut floor).is_some()).unwrap();
        assert_eq!(first, 24);
    }

    #[test]
    fn lifetime_blink_fade() {
        let mut rng = Lcg::new(1);
        let mut none = |_: Vec3, _: Vec3, _: f32, _: f32| -> Option<f32> { None };
        let mut p = Pickup::new(ENERGY_10, Vec3::ZERO, false, &mut rng);
        p.flags = flags::LANDED;
        let far = Vec3::new(100.0, 0.0, 0.0);
        let dt = 1.0 / 60.0;
        let mut hidden = 0;
        let mut ticks = 0;
        while p.alive && ticks < 2000 {
            p.update(dt, far, 1.0, &mut none);
            if p.age > 12.6 && p.age < 15.0 && p.alpha == 0.0 {
                hidden += 1;
            }
            ticks += 1;
        }
        assert!(hidden > 10, "{hidden}");
        // 15 s, then 0.35 s of fade.
        assert!((920..=925).contains(&ticks), "{ticks}");
    }
}
