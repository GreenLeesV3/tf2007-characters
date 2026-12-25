//! Robot-form shooting: the native strafe state (tf_core::strafe), the character's weapon
//! records and the projectile pool (tf_core::firing) on a LABORATORY host. The host supplies
//! what the engine would: ray tests against the lab course triangles and the neutral target
//! sphere, explosion queries and the aim point (camera ray). Live projectiles draw their native
//! model where one resolves (projectile-draw.md: things then vfx_pc specials, -Z along flight,
//! spin * remaining life, Hellfire at the wobble point). Trails, muzzle and impact EFX are not
//! drawn yet; a projectile without a native model draws nothing, as in retail (COMB-8, live 2026-12-02: only bullet,
//! redLaserBolt and Scorponok_primary resolve in hi-res mode; every other definition's reference is null).
//! TF_LAB_MARKERS=1 shows a LAB debug marker for those instead.
use super::{
    LabCamera, Library,
    actor::Control,
    character::{Preview, Source},
    combat::Combat,
};
use bevy::prelude::*;
use std::collections::BTreeMap;
use tf_core::firing::{
    Damageable, Definitions, EnumTables, Event, FiringHost, Lcg, LockTarget, Pool, SegmentHit, SpawnRequest,
    WeaponState, weapon_block_for_type,
};
use tf_core::solver::StaticWorld;

/// Lab id of the neutral target body.
const TARGET: u32 = 1;
/// Shooter id (projectile owner).
const SHOOTER: u32 = 2;

#[derive(Component)]
pub struct ProjectileMarker(usize, u8);

#[derive(Default, Clone, Debug)]
pub struct Stats {
    /// Building-damage requests of this tick's explosions (COMB-29), moved to Control for the building host.
    pub buildings: Vec<tf_core::building::BuildingDamage>,
    /// The global building-request serial [0x770748] (explosions and entity impacts).
    pub building_serial: u32,
    pub strafe_entries: usize,
    pub shots: usize,
    pub refused: BTreeMap<String, usize>,
    pub explosions: usize,
    pub damage_events: usize,
    pub damage: f32,
    pub max_live: usize,
    pub last_muzzle: Option<Vec3>,
    pub vehicle_shots: usize,
    /// Vehicle shots aimed at the weapon lock slot's target (0x45f28f) and the last one's direction.
    pub vehicle_locked_shots: usize,
    pub last_vehicle_direction: Option<Vec3>,
    /// VFX_TRACER_BULLET starts (COMB-9).
    pub tracers: usize,
    /// actor+0x5a8 barrel index of the vehicle weapon.
    pub vehicle_barrel: usize,
    /// Explosion events of this tick (EFX index, lab centre) for their VFX.
    pub explosion_points: Vec<(Option<u16>, Vec3)>,
    /// Projectile spawn sounds (pool slot, volume) of this tick (Event::SpawnSound).
    pub spawn_sounds: Vec<(usize, f32)>,
    /// Creature damage events this tick (body, impact index, susceptibility, source point).
    pub creature_damage: Vec<(u32, u8, f32, Vec3)>,
    pub creature_damage_total: u32,
    /// Last explosion centres (diagnostics).
    pub recent_explosions: Vec<[f32; 3]>,
    /// Creature damage whose impact index has no enum name (loud: counted and dumped).
    pub creature_damage_unnamed: u32,
    /// Explosion SoundEffects not played natively: no SoundEffectVolume (volume 0, silent) / no
    /// ParticleEffect or VFX entry (0x505810 gates).
    pub explosion_silent_by_data: u32,
    pub explosion_sound_no_visual: u32,
    /// Explosion ParticleEffect entries with no effect-table row (or the table unreadable).
    pub explosion_pfx_unresolved: u32,
    /// Area passes for the props host (rigid-body impulses of 0x507460 on lab props).
    pub blasts: Vec<Blast>,
    /// Shots fired by weapon specials, by special kind.
    pub special_shots: BTreeMap<String, usize>,
}

/// A VFX to start: the VFX_* name (resolved through vfxremap.cfg), lab position and heading, or for a muzzle
/// effect its native spawn matrix (0x4154f0: the look-at along the shot) and its glue (weapon slot, slot code,
/// vehicle form), kept on the muzzle by vfx.rs every frame (0x43ba90).
#[derive(Debug, Clone)]
pub struct VfxRequest {
    pub name: String,
    pub position: Vec3,
    pub heading: f32,
    pub matrix: Option<Mat4>,
    pub glue: Option<(usize, u8, bool)>,
}

/// The frames muzzle effects are glued to, native frame (row-vector convention of tf_core::vfx), refreshed every
/// tick: action slot 11 (MISSILEPOS) and 12 (MISSILEPOS2) world matrices (kept while the POI is not live, like
/// the native slot records), whether slot 12 is active, and the vehicle weapon points by barrel index.
#[derive(Debug, Clone, Default)]
pub struct MuzzleGlue {
    pub slot11: Option<Mat4>,
    pub slot12: Option<Mat4>,
    pub slot12_live: bool,
    pub vehicle: Vec<Vec3>,
}

/// Lab world matrix -> the native frame (z mirrored on both sides).
pub fn native_matrix(lab: Mat4) -> Mat4 {
    let f = Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0));
    f * lab * f
}

fn mirror3(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, -v.z)
}

/// A muzzle effect's spawn matrix from lab muzzle and direction.
fn muzzle_spawn(muzzle: Vec3, direction: Vec3) -> Mat4 {
    tf_core::vfx::look_at(mirror3(muzzle), mirror3(direction))
}

/// An explosion's area pass parameters (0x507460) for bodies outside the firing host.
#[derive(Debug, Clone, Copy, Default)]
pub struct Blast {
    pub probe: Vec3,
    pub radius: f32,
    pub force: f32,
    pub physics_scale: f32,
}

#[derive(Resource, Default)]
pub struct Shooting {
    defs: Option<Definitions>,
    /// PFX enum name -> particle-type name (the effect table 0x6b60c8 with the names 0x6b5260), for the
    /// explosion records' ParticleEffect entries; Err = the table could not be read.
    pfx: Option<Result<std::collections::BTreeMap<String, String>, String>>,
    pool: Option<Pool>,
    rng: Option<Lcg>,
    loaded: Option<usize>,
    pub weapons: Vec<WeaponState>,
    weapon_types: Vec<u8>,
    pub names: Vec<Option<String>>,
    /// Weapon override the records were built with (Megatron flame).
    loaded_override: Option<&'static str>,
    /// Twin-gun alternation actor+0x62c bit 0x04 (MISSILEPOS2 next).
    alternate: bool,
    /// Last special shot direction (kept when the lock is outside the 0.7 cone).
    special_dir: Option<Vec3>,
    world: Option<StaticWorld>,
    pub target: Damageable,
    /// The lab NPC's creature damageable (radius refreshed each tick from its body).
    pub npc_target: Damageable,
    pub stats: Stats,
    pub error: Option<String>,
    was_strafing: bool,
    marker: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    /// Native projectile models by projectile index (None = resolves to nothing natively).
    models: BTreeMap<u8, Option<Vec<(Handle<Mesh>, Handle<crate::native_material::NativeMaterial>)>>>,
    scenes: Option<[Vec<u8>; 2]>,
    pub model_issues: Vec<String>,
    /// Live projectiles drawing a native model this frame.
    pub model_live: usize,
    /// Trail emits queued by this tick's projectiles (particles.rs consumes them).
    pub trail_emits: Vec<TrailEmit>,
    /// Particle diagnostics written back by particles.rs.
    pub particle_stats: serde_json::Value,
    pub ribbon_stats: serde_json::Value,
    /// Muzzle flashes (0x4154f0) and explosion VFX queued for vfx.rs.
    pub vfx_requests: Vec<VfxRequest>,    pub vfx_stats: serde_json::Value,
    pub muzzle_glue: MuzzleGlue,
}

/// One trail emit 0x4f7350 -> 0x5c2640: particle type name, native position, rate, emitter rows.
#[derive(Debug, Clone)]
pub struct TrailEmit {
    pub kind: String,
    pub position: Vec3,
    pub rate: f32,
    pub dt: f32,
    pub rows: [Vec3; 3],
}

/// The user's TransformersUseHires setting (global bit 0x200: the HIRES command-line token, overridden by the
/// saved setting at startup; projectile-draw.md 1.1) as a host option: on by default, TF_LOWRES=1 = off. Natively
/// Model / ModelLowRes / ModelHighRes keep the last active one written in config order; no shipped block lists
/// Model after a variant (46 blocks checked, REND-11), so "variant, else Model" is the same choice.
fn hires() -> bool {
    std::env::var("TF_LOWRES").map_or(true, |v| v != "1")
}

/// Native orientation 0x4f6ef0 with the per-draw spin (projectile-draw.md 2.2-2.3), as a lab
/// rotation (the pool runs in lab coordinates; the native frame is its Z mirror).
/// Native orientation rows (columns of the returned matrix) of 0x4f6ef0 for a lab direction.
fn native_orientation(dir_lab: Vec3) -> Mat3 {
    let d = Vec3::new(dir_lab.x, dir_lab.y, -dir_lab.z);
    let units = |radians: f32| (radians * 65536.0 / std::f32::consts::TAU).trunc() * std::f32::consts::TAU / 65536.0;
    let yaw = units(d.x.atan2(d.z));
    let h = d.x * yaw.sin() + d.z * yaw.cos();
    let pitch = units(d.y.atan2(-h));
    let (s, c) = pitch.sin_cos();
    // Row-vector rows of Rx(pitch), then each row rotated about world Y by +yaw.
    let (ys, yc) = yaw.sin_cos();
    let about_y = |r: Vec3| Vec3::new(r.x * yc + r.z * ys, r.y, r.z * yc - r.x * ys);
    Mat3::from_cols(about_y(Vec3::X), about_y(Vec3::new(0.0, c, s)), about_y(Vec3::new(0.0, -s, c)))
}

fn projectile_rotation(dir_lab: Vec3, spin_degrees: [f32; 3], life: f32) -> Quat {
    let orient = native_orientation(dir_lab);
    // Spin: units/s = trunc(degrees * 182.04445); angle = trunc(units/s * remaining life).
    let angle = |deg: f32| {
        let per_second = (deg * f32::from_bits(0x4336_0b61)).trunc();
        (per_second * life).trunc() * std::f32::consts::TAU / 65536.0
    };
    let rows_x = |a: f32| { let (s, c) = a.sin_cos(); Mat3::from_cols(Vec3::X, Vec3::new(0.0, c, s), Vec3::new(0.0, -s, c)) };
    let rows_y = |a: f32| { let (s, c) = a.sin_cos(); Mat3::from_cols(Vec3::new(c, 0.0, -s), Vec3::Y, Vec3::new(s, 0.0, c)) };
    let rows_z = |a: f32| { let (s, c) = a.sin_cos(); Mat3::from_cols(Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0), Vec3::Z) };
    // Row-vector M = Rz Ry Rx M_orient; columns-as-rows matrices compose in reverse.
    let native = orient * rows_x(angle(spin_degrees[0])) * rows_y(angle(spin_degrees[1])) * rows_z(angle(spin_degrees[2]));
    let flip = Mat3::from_diagonal(Vec3::new(1.0, 1.0, -1.0));
    Quat::from_mat3(&(flip * native * flip)).normalize()
}

impl Shooting {
    /// The static world changed: drop the copy of the old one.
    pub fn reset_world(&mut self) {
        self.world = None;
    }
    pub fn dump(&self) -> serde_json::Value {
        let s = &self.stats;
        serde_json::json!({
            "weapons": self.names, "strafe_entries": s.strafe_entries, "shots": s.shots, "refused": s.refused,
            "vehicle_shots": s.vehicle_shots, "vehicle_locked_shots": s.vehicle_locked_shots, "last_vehicle_direction": s.last_vehicle_direction.map(|v| v.to_array()), "tracers": s.tracers, "special_shots": s.special_shots,
            "explosions": s.explosions, "damage_events": s.damage_events, "damage": s.damage,
            "last_muzzle": s.last_muzzle.map(|v| v.to_array()),
            "target_health": self.target.health, "creature_damage": s.creature_damage_total, "recent_explosions": s.recent_explosions, "creature_damage_unnamed": s.creature_damage_unnamed, "explosion_silent_by_data": s.explosion_silent_by_data, "explosion_sound_no_visual": s.explosion_sound_no_visual, "explosion_pfx_unresolved": s.explosion_pfx_unresolved, "pfx_table": self.pfx.as_ref().map(|r| r.as_ref().map(|t| t.len()).map_err(|e| e.clone())), "max_live_projectiles": s.max_live, "particles": self.particle_stats, "ribbons": self.ribbon_stats, "vfx": self.vfx_stats, "projectile_models": self.models.iter().map(|(k, v)| (k.to_string(), v.as_ref().map_or(0, Vec::len))).collect::<BTreeMap<_, _>>(), "model_issues": self.model_issues, "hires": hires(),
            "ammo": self.weapons.iter().map(|w| w.ammo).collect::<Vec<_>>(),
            "unsupported": self.pool.as_ref().map(|p| format!("{:?}", p.diagnostics)),
            "error": self.error,
            "scope": "native strafe state 8 (static decode) + native weapon records/projectiles; LAB host rays, aim point and markers",
        })
    }
}

fn tables(source: &Source) -> Result<EnumTables, String> {
    let names = |first: &str, second: &str, count: usize| {
        source.0.enum_names(first, second, count).map_err(|e| format!("{e:#}"))
    };
    let mut t = EnumTables { complete: true, ..Default::default() };
    for (i, n) in names("BULLET", "POLICECARBULLET", tf_core::firing::PROJECTILE_NONE as usize)?.into_iter().enumerate() {
        t.projectiles.insert(n.to_ascii_lowercase(), i as u8);
    }
    for (i, n) in names("EFX_NONE", "EFX_GENERIC_MIN", tf_core::firing::EFX_NONE as usize)?.into_iter().enumerate() {
        t.explosions.insert(n.to_ascii_lowercase(), i as u16);
    }
    for (i, n) in names("IMPACT_INVALID", "IMPACT_COLLISION_MIN", tf_core::firing::IMPACT_COUNT)?.into_iter().enumerate() {
        t.impacts.insert(n.to_ascii_lowercase(), i as u8);
    }
    Ok(t)
}

fn definitions(source: &Source) -> Result<Definitions, String> {
    let text = |p: &str| -> Result<String, String> {
        Ok(String::from_utf8_lossy(&source.0.read(p).map_err(|e| format!("{e:#}"))?).into_owned())
    };
    let catalog = tf_core::weapons::Catalog::parse(
        &text("weapontypes.cfg")?,
        &text("projectiletypes.cfg")?,
        &text("explosion.cfg")?,
        &text("impacttypes.cfg")?,
    );
    Ok(Definitions::build(&catalog, tables(source)?))
}

/// Lab target matching the neutral combat target (all teams may damage it, susceptibility 1).
fn lab_target(combat: &Combat) -> Damageable {
    Damageable {
        radius: combat.target.radius,
        health: 200.0,
        max_health: 200,
        susceptibility: [0x55; 6],
        flags_aa: 0x1c,
        mask: u32::MAX,
        ..Default::default()
    }
}

struct LabHost<'a> {
    world: &'a StaticWorld,
    target: &'a mut Damageable,
    centre: Vec3,
    /// The lab NPC body (centre, its creature damageable) when present and not carried.
    npc: Option<(Vec3, &'a mut Damageable)>,
    /// The host game's targets (host.rs), the player's shots only: body id, covering spheres, record.
    hosts: Vec<(u32, Vec<(Vec3, f32)>, Damageable)>,
    stats: &'a mut Stats,
    /// Where the host's crosshair ends on something solid.
    /// Where shots end, and how far beside it they may pass: the scatter of a weapon grows with the distance.
    stop: Option<(Vec3, f32)>,
}

/// Lab id of the lab NPC body (a creature: damage goes through its damage handler).
const NPC_BODY: u32 = TARGET + 1;

/// Team of an actor (COMB-7) [Observed]: the actor setup passes (A+0x62c bit 14 ? -1 : 0) + 2 to 0x4f3b30
/// (record +0xa8 bits 2-3; 0x4709b1..0x4709dc), i.e. 1 for the player, 2 for every AI actor. Autobot /
/// Decepticon (SIDE) does not enter it. Shots carry the shooter's team (0x506990: (A+0x9d8 >> 2) & 3).
pub fn actor_team(ai: bool) -> u32 {
    if ai { 2 } else { 1 }
}

fn team(c: &Control) -> u32 {
    actor_team(c.ai && !c.friend)
}

/// The body of another actor or of a host target, for a shooter of `team`: an AI actor's own record, on the other side.
fn opposite(radius: f32, team: u32) -> Damageable {
    let own = 3 - team;
    Damageable { flags_a8: (own as u8) << 2, flags_aa: if own == 1 { 0x14 } else { 0x0c }, creature: Some(tf_core::firing::Creature { is_player: false, team: own }), ..npc_damageable(radius, false) }
}

/// The shooter's opponent as a creature record (the lab NPC for the player, the player for an AI actor):
/// the given bounding radius, the actor setup's susceptibility (EXPLOSION 0.5, shield.rs
/// ACTOR_SUSCEPTIBILITY), its team and the team permissions +0xaa of the record init 0x4faad0 (team 1:
/// 0x14 = teams 0 and 2 may hurt it; team 2: 0x0c = teams 0 and 1; the own team is blocked) [Observed for
/// the vehicle records 0x429500 -> 0x4faad0; INFERRED for the actor record].
pub fn npc_damageable(radius: f32, opponent_is_player: bool) -> Damageable {
    let team = actor_team(!opponent_is_player);
    Damageable {
        radius,
        health: 1.0,
        max_health: 1,
        susceptibility: tf_core::shield::ACTOR_SUSCEPTIBILITY,
        flags_a8: (team as u8) << 2,
        flags_aa: if team == 1 { 0x14 } else { 0x0c },
        mask: u32::MAX,
        creature: Some(tf_core::firing::Creature { is_player: opponent_is_player, team }),
        ..Default::default()
    }
}

/// Moller-Trumbore ray/triangle (LAB stand-in for the engine segment test).
pub fn ray_triangle(origin: Vec3, dir: Vec3, t: &[Vec3; 3]) -> Option<(f32, Vec3)> {
    let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
    let p = dir.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-8 {
        return None;
    }
    let inv = 1.0 / det;
    let s = origin - t[0];
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = dir.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let distance = e2.dot(q) * inv;
    let mut normal = e1.cross(e2).normalize_or_zero();
    if normal.dot(dir) > 0.0 {
        normal = -normal;
    }
    (distance >= 0.0).then_some((distance, normal))
}

impl LabHost<'_> {
    fn level(&self, origin: Vec3, dir: Vec3, length: f32) -> Option<SegmentHit> {
        // What the host's crosshair is on may be nothing this world knows of.
        let mut length = length;
        let mut stop = None;
        if let Some((p, wide)) = self.stop {
            let d = (p - origin).dot(dir);
            if d > 0.0 && d <= length && (origin + dir * d).distance(p) < wide {
                length = d;
                stop = Some(SegmentHit { point: origin + dir * d, normal: -dir, distance: d, body: None });
            }
        }
        let end = origin + dir * length;
        self.world
            .query(origin.min(end) - Vec3::splat(0.01), origin.max(end) + Vec3::splat(0.01))
            .into_iter()
            .filter_map(|i| ray_triangle(origin, dir, &self.world.triangles[i].vertices))
            .filter(|(d, _)| *d <= length)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(distance, normal)| SegmentHit { point: origin + dir * distance, normal, distance, body: None })
            .or(stop)
    }
    fn spheres(&self) -> Vec<(u32, Vec3, f32)> {
        let mut out = Vec::new();
        if crate::lab() {
            out.push((TARGET, self.centre, self.target.radius));
        }
        out.extend(self.hosts.iter().flat_map(|(id, s, _)| s.iter().map(|(c, r)| (*id, *c, *r))));
        if let Some((c, d)) = &self.npc {
            out.push((NPC_BODY, *c, d.radius));
        }
        out
    }
    fn body(&self, origin: Vec3, dir: Vec3, length: f32) -> Option<SegmentHit> {
        self.spheres()
            .into_iter()
            .filter_map(|(id, centre, radius)| {
                let oc = origin - centre;
                let b = oc.dot(dir);
                let c = oc.length_squared() - radius * radius;
                let disc = b * b - c;
                if disc < 0.0 {
                    return None;
                }
                let distance = -b - disc.sqrt();
                (distance >= 0.0 && distance <= length).then(|| {
                    let point = origin + dir * distance;
                    SegmentHit { point, normal: (point - centre).normalize_or_zero(), distance, body: Some(id) }
                })
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
    }
}

impl FiringHost for LabHost<'_> {
    fn building_damage(&mut self, req: &tf_core::firing::ExplosionRequest) {
        let s = &mut *self.stats;
        if let Some(d) = tf_core::building::explosion(req.centre, req.force, req.building.as_ref(), req.team, &mut s.building_serial) {
            s.buildings.push(d);
        }
    }
    fn segment(&mut self, origin: Vec3, dir: Vec3, length: f32, mask: u32, _team_filter: u32) -> Option<SegmentHit> {
        let level = if mask & 0x10 == 0 { self.level(origin, dir, length) } else { None };
        match (level, self.body(origin, dir, length)) {
            (Some(a), Some(b)) => Some(if a.distance <= b.distance { a } else { b }),
            (a, b) => a.or(b),
        }
    }
    fn impact_ray(&mut self, origin: Vec3, dir: Vec3, length: f32) -> Option<Vec3> {
        self.level(origin, dir, length).map(|h| h.point)
    }
    fn point_in_solid(&mut self, _point: Vec3) -> bool {
        false
    }
    fn lock_target(&mut self, target: u32) -> Option<LockTarget> {
        // LAB: the neutral target is the only lockable body (still, no velocity).
        if let Some((id, spheres, _)) = self.hosts.iter().find(|h| h.0 == target) {
            return Some(LockTarget { id: *id, position: spheres[spheres.len() / 2].0, velocity: Vec3::ZERO });
        }
        (target == TARGET && crate::lab()).then_some(LockTarget { id: TARGET, position: self.centre, velocity: Vec3::ZERO })
    }
    fn explosion_candidates(&mut self, centre: Vec3, radius: f32) -> Vec<u32> {
        let mut out: Vec<u32> = self.spheres().into_iter().filter(|(_, c, r)| centre.distance(*c) <= radius + r).map(|(id, ..)| id).collect();
        out.dedup();
        out
    }
    fn closest_point(&mut self, body: u32, point: Vec3) -> Vec3 {
        let near = |c: &Vec3, r: f32| c.distance(point) - r;
        let Some((_, centre, radius)) = self.spheres().into_iter().filter(|(id, ..)| *id == body).min_by(|a, b| near(&a.1, a.2).total_cmp(&near(&b.1, b.2))) else { return point };
        let d = point - centre;
        if d.length() <= radius { point } else { centre + d.normalize() * radius }
    }
    fn damageable(&mut self, body: u32) -> Option<&mut Damageable> {
        match body {
            TARGET => Some(&mut *self.target),
            NPC_BODY => self.npc.as_mut().map(|(_, d)| &mut **d),
            _ => self.hosts.iter_mut().find(|h| h.0 == body).map(|h| &mut h.2),
        }
    }
    fn event(&mut self, event: Event) {
        match event {
            Event::SpawnSound { slot, volume } => self.stats.spawn_sounds.push((slot, volume)),
            Event::CreatureDamage { body, impact, susceptibility, source } => {
                self.stats.creature_damage_total += 1;
                self.stats.creature_damage.push((body, impact, susceptibility, source));
            }
            Event::Explosion { efx, centre, radius, force, physics_scale, probe } => {
                self.stats.blasts.push(Blast { probe, radius, force, physics_scale });
                self.stats.explosions += 1;
                self.stats.explosion_points.push((efx, centre));
                self.stats.recent_explosions.push(centre.to_array());
                if self.stats.recent_explosions.len() > 8 {
                    self.stats.recent_explosions.remove(0);
                }
            }
            Event::Damage { amount, .. } => {
                self.stats.damage_events += 1;
                self.stats.damage += amount;
            }
            _ => {}
        }
    }
}

/// The robot's current animation group as the shot routine reads it (the anim record's primary:
/// the previous group until a new one's blend has run; character::update_primary).
fn primary_group(preview: &Preview) -> &str {
    if preview.primary_group.is_empty() { &preview.clip_name } else { &preview.primary_group }
}

/// Live muzzle: an ACTIVATEPOI ... GENERAL MISSILEPOS window of the current entry that covers
/// the current progress (native action slot 11 activation), resolved to its DEFINEPOI id.
/// Live muzzle action slots 11 (MISSILEPOS) and 12 (MISSILEPOS2) as logical POIs: an
/// ACTIVATEPOI window containing the clip ratio, or an ACTIVATEPOIONCE crossed since the last
/// tick (weapons.md 2.4 "activated this tick or next"; one tick here [INFERRED]).
fn live_muzzles(lib: &Library, preview: &Preview) -> [Option<usize>; 2] {
    let mut out = [None, None];
    if preview.entry_index.is_none() {
        return out;
    }
    // Both anim layers (ANIM-5): the incoming entry's records first, then the +0x84 layer's live ones.
    for (e, i, live) in preview.event_commands(true).into_iter().filter(|(_, _, live)| *live) {
        let c = &preview.entries[e].commands[i];
        let a = &c.arguments;
        let once = c.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
        if !once && !c.key.eq_ignore_ascii_case("ACTIVATEPOI") {
            continue;
        }
        let general = if once { 2 } else { 3 };
        if a.len() < general + 2 || !a[general].eq_ignore_ascii_case("GENERAL") {
            continue;
        }
        let which = match a[general + 1].to_ascii_uppercase().as_str() {
            "MISSILEPOS" => 0,
            "MISSILEPOS2" => 1,
            _ => continue,
        };
        // Action slots 11/12 accept an activation this tick or the previous one (0x44f4b9).
        if live && out[which].is_none() {
            out[which] = super::selected(lib)
                .directives
                .iter()
                .find(|r| r.directive.key.eq_ignore_ascii_case("DEFINEPOI") && r.directive.arguments.first().is_some_and(|v| v.eq_ignore_ascii_case(&a[0])))
                .and_then(|r| r.directive.arguments.get(1))
                .and_then(|v| v.parse().ok());
        }
    }
    out
}

fn muzzle_poi(lib: &Library, preview: &Preview) -> Option<usize> {
    // Slot 11 (MISSILEPOS) live this tick or the previous one.
    live_muzzles(lib, preview)[0]
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    time: Res<Time>,
    lib: Res<Library>,
    source: Res<Source>,
    preview: Res<Preview>,
    (combat, host_targets): (Res<Combat>, Res<super::host::Host>),
    attachments: Res<super::attachments::Attachments>,
    mut control: ResMut<Control>,
    mut shooting: ResMut<Shooting>,
    cameras: Query<&Transform, With<LabCamera>>,
    mut markers: Query<(Entity, &ProjectileMarker, &mut Transform), Without<LabCamera>>,
    mut native_materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<crate::TextureFormats>,
) {
    let dt = time.delta_secs();
    let result = (|| -> Result<(), String> {
        if shooting.pfx.is_none() {
            let table = source
                .0
                .enum_names("PFX_SMOKE", "PFX_FIRE", 39)
                .and_then(|names| source.0.effect_rows(39).map(|rows| (names, rows)))
                .map(|(names, rows)| names.into_iter().map(|n| n.to_ascii_uppercase()).zip(rows).collect())
                .map_err(|e| format!("{e:#}"));
            shooting.pfx = Some(table);
        }
        if shooting.defs.is_none() {
            shooting.defs = Some(definitions(&source)?);
            let defs = shooting.defs.as_ref().unwrap();
            shooting.pool = Some(Pool::new(defs));
            shooting.rng = Some(Lcg::new(0));
            shooting.world = Some(super::course::world());
            shooting.target = lab_target(&combat);
            shooting.npc_target = npc_damageable(0.0, control.ai);
        }
        if shooting.world.is_none() {
            shooting.world = Some(super::course::world());
        }
        if !control.enabled || preview.selected != Some(lib.selected) {
            return Ok(());
        }
        // The actor's (robot's) weapon records serve every form: the vehicle controller ticks
        // the driver's records (weapons.md 3).
        let owner = super::actor::family(&lib, lib.selected).ok().flatten().map_or(lib.selected, |f| f.robot);
        let owner_changed = shooting.loaded != Some(owner);
        if owner_changed || shooting.loaded_override != control.weapon_override {
            let c = &lib.catalog.characters[lib.candidates[owner]];
            let defs = shooting.defs.as_ref().unwrap();
            let mut slots = tf_core::weapons::WeaponSlots::default();
            for row in c.directives.iter().filter(|r| r.directive.key.eq_ignore_ascii_case("WeaponType")) {
                slots = tf_core::weapons::weapon_slots(&row.directive.arguments)?;
            }
            // Megatron flame (0x43b170) swaps slots 0/1 for fresh MegatronFlame records; its exit
            // (0x43b1e0) re-creates the originals by name. The Ironhide boss category 7 pre-fills
            // slot 2 with IronhideAAGun (0x470d9c) [LAB: any character with the mad man special].
            let mut names = match control.weapon_override {
                Some(o) => vec![Some(o.to_string()), Some(o.to_string())],
                None => vec![slots.primary_player.clone(), slots.secondary.clone()],
            };
            if c.abilities.iter().any(|a| a.eq_ignore_ascii_case("SpecialShootLikeAMadMan")) {
                names.push(Some("IronhideAAGun".to_string()));
            }
            let mut diagnostics = tf_core::firing::Diagnostics::default();
            let mut weapons = Vec::new();
            let mut types = vec![tf_core::firing::PROJECTILE_NONE; names.len()];
            for (i, name) in names.iter().enumerate() {
                let def = match name {
                    Some(n) => defs.weapon(weapon_block_for_type(n), &mut diagnostics),
                    None => tf_core::firing::WeaponDef::default_record("none"),
                };
                // The WeaponType enum equals the projectile enum for 0x15..0x44 (weapons.md 1.1).
                let t = name.as_deref().map_or(tf_core::firing::PROJECTILE_NONE, |n| defs.tables.projectile(n));
                types[i] = if (0x15..=0x44).contains(&t) { t } else { tf_core::firing::PROJECTILE_NONE };
                weapons.push(WeaponState::new(&def));
            }
            // 0x471d6e: TripleC and the ground drones fire slots 0 and 1 at most once a second.
            if let Some(d) = tf_core::firing::forced_post_fire_delay(control.category) {
                for w in weapons.iter_mut().take(2) {
                    w.post_fire_delay = d;
                }
            }
            shooting.weapons = weapons;
            shooting.weapon_types = types;
            shooting.names = names;
            shooting.loaded = Some(owner);
            shooting.loaded_override = control.weapon_override;
            if owner_changed {
                shooting.stats = Stats::default();
                shooting.target = lab_target(&combat);
                shooting.npc_target = npc_damageable(0.0, control.ai);
            }
        }
        // Mad man (0x452cc0): every spawned projectile rewrites the SHARED projectile definition's
        // Explosion to EFX_IRONHIDEBOSS, so later shots of that projectile keep it.
        let mad_slots: Vec<usize> = control.special_shots.iter().filter(|r| r.mad_man).map(|r| usize::from(r.slot)).collect();
        if !mad_slots.is_empty() {
            let boss = shooting.defs.as_ref().unwrap().tables.explosion("EFX_IRONHIDEBOSS");
            for slot in mad_slots {
                let (Some(w), Some(t)) = (shooting.weapons.get(slot), shooting.weapon_types.get(slot)) else { continue };
                let idx = if w.projectile == tf_core::firing::PROJECTILE_NONE { *t } else { w.projectile };
                if idx < tf_core::firing::PROJECTILE_NONE {
                    shooting.defs.as_mut().unwrap().projectiles[usize::from(idx)].explosion = boss;
                }
            }
        }
        let Shooting { defs, pool, rng, weapons, weapon_types, world, target, npc_target, stats, trail_emits, names, vfx_requests, alternate, special_dir, pfx, muzzle_glue, .. } = &mut *shooting;
        // Muzzle glue frames (0x43ba90 reads the action slot records every frame).
        {
            let rotation = Quat::from_rotation_y(control.heading);
            let world_of = |local: Mat4| native_matrix(Mat4::from_rotation_translation(rotation, control.position) * local);
            let [pos1, pos2] = live_muzzles(&lib, &preview);
            let slot11 = match pos1 {
                Some(logical) => preview.poi_matrix(logical).ok(),
                None => attachments.muzzle_matrix(&lib, &preview),
            };
            if let Some(m) = slot11 {
                muzzle_glue.slot11 = Some(world_of(m));
            }
            if let Some(m) = pos2.and_then(|l| preview.poi_matrix(l).ok()) {
                muzzle_glue.slot12 = Some(world_of(m));
            }
            muzzle_glue.slot12_live = pos2.is_some();
            muzzle_glue.vehicle.clear();
            if control.phase == "vehicle" {
                let vrot = match (&control.car, control.car_rotation) {
                    (Some(_), Some(r)) => r,
                    _ => rotation,
                };
                for barrel in 0..8 {
                    let Some(local) = attachments.vehicle_muzzle(&preview, barrel) else { break };
                    muzzle_glue.vehicle.push(mirror3(control.position + vrot * local));
                }
            }
        }
        let shooting_pfx = pfx.as_ref().and_then(|r| r.as_ref().ok());
        let (defs, pool, rng, world) = (defs.as_ref().unwrap(), pool.as_mut().unwrap(), rng.as_mut().unwrap(), world.as_ref().unwrap());
        let npc = control.npc_shape.map(|(centre, radius)| {
            npc_target.radius = radius;
            (centre, &mut *npc_target)
        });
        let side = team(&control);
        let mut hosts: Vec<_> = host_targets.targets.iter().enumerate().map(|(i, t)| (super::host::TARGET_BASE + i as u32, t.spheres().collect(), opposite(t.radius, side))).collect();
        hosts.extend(control.shot_bodies.iter().map(|(id, at, r)| (*id, vec![(*at, *r)], opposite(*r, side))));
        let stop = host_targets.aim.filter(|_| host_targets.aim_solid && !control.ai).map(|p| (p, 1.0 + 0.2 * p.distance(control.position)));
        let mut host = LabHost { world, target, centre: combat.target.center, npc, hosts, stats, stop };
        // TICK-3: the projectile manager's update 0x509670 sits at index 3 of the systems table [0x7403b0], before
        // the actor manager (index 8) whose tick fires new shots, so a shot spawned this tick first moves next
        // tick and the weapon timers see this tick's live count [Observed registration order]. Step the pool first.
        pool.update(defs, dt, rng, &mut host);
        // Area requests of this tick's explosions for the actors host (team 1 = the player; VEH-15 trigger B).
        control.team1_areas.clear();
        // Weapon timers (robot form).
        for w in weapons.iter_mut() {
            let active = pool.active_count(Some(SHOOTER), w.projectile);
            w.tick(dt, active)?;
        }
        if let Some(mut strafe) = control.strafe.take() {
            let input = control.strafe_input;
            let scorponok = strafe.kind == tf_core::strafe::Kind::Scorponok;
            let fired = if scorponok {
                // Scorponok update 0x4546e0 (COMB-6): no tap gate, grace or charge; m = 1.0; A+0x588 not written.
                strafe.update_scorponok(input, weapons).map(|slot| (slot, 1.0))
            } else {
                let fired = strafe.update(input, weapons, dt);
                // 0x450b10 mirrors its slot C+0x74 into A+0x588 on every write.
                control.weapon_slot = strafe.slot;
                fired
            };
            if let Some((slot, m)) = fired {
                let refuse = |stats: &mut Stats, why: &str| *stats.refused.entry(why.into()).or_default() += 1;
                if !control.can_shoot {
                    refuse(host.stats, "no Shoot ability");
                } else if !tf_core::strafe::shoot_group_for(control.category, primary_group(&preview)) {
                    refuse(host.stats, "animation group outside the shoot list");
                } else if let Some(local) = match muzzle_poi(&lib, &preview) {
                    // Own body POI (drones, Ironhide ...) or an active attachment's FirePos.
                    Some(logical) => Some(preview.poi_position(logical)?),
                    None => attachments.muzzle(&lib, &preview),
                } {
                    let muzzle = control.position + Quat::from_rotation_y(control.heading) * local;
                    host.stats.last_muzzle = Some(muzzle);
                    // Aim point 0x422780 (lock.rs: the lock target, else the reticle ray hit) while the native
                    // targeting runs; LAB otherwise: the first level / body hit along the camera ray within 60 m.
                    // The unshaken view (CAM-8: native aim rays use the camera before the shake 0x4ac420).
                    let camera = control.unshaken_camera.as_ref().or(cameras.single().ok()).ok_or("Missing camera")?;
                    let scale = control.scale_factor().max(1e-6);
                    let eye = camera.translation / scale;
                    let ray = camera.rotation * Vec3::NEG_Z;
                    let aim = match control.aim_point {
                        Some(p) => p,
                        None => host.segment(eye, ray, 60.0, 0, 0).map_or(eye + ray * 60.0, |h| h.point),
                    };
                    let direction = (aim - muzzle).normalize_or(Vec3::Z);
                    let velocity = control.mover.map_or(Vec3::ZERO, |m| m.velocity);
                    let request = SpawnRequest {
                        projectile: 0,
                        muzzle,
                        direction,
                        team: team(&control),
                        lock: None,
                        // def+0x61c[slot]: [INFERRED 1.0]
                        s0: 1.0,
                        m,
                        shooter_velocity: Some(velocity),
                        bullets_per_shot: 1,
                        shooter_speed: velocity.length(),
                        owner: Some(SHOOTER),
                        loud_plasma: false,
                    };
                    if pool.fire(defs, &weapons[slot], weapon_types[slot], request, rng, &mut host).is_some() {
                        control.host_fired.push(super::host::Fired { slot: slot as u8, weapon: names[slot].clone().unwrap_or_default(), muzzle, direction });
                        // Tracer (COMB-9) [Observed]: when 0x4154c0 says this round is a tracer (ammo before the consume),
                        // VFX_TRACER_BULLET starts at the muzzle along the shot, unglued: a fixed 4.21-unit beam for 0.1 s.
                        if weapons[slot].is_tracer() {
                            vfx_requests.push(VfxRequest {
                                name: "VFX_TRACER_BULLET".into(),
                                position: muzzle,
                                heading: control.heading,
                                matrix: Some(muzzle_spawn(muzzle, direction)),
                                glue: None,
                            });
                            host.stats.tracers += 1;
                        }
                        if !scorponok {
                            strafe.shot_fired(&mut weapons[slot], false);
                        }
                        host.stats.shots += 1;
                        // MuzzleVFX at the muzzle (LAB: oriented by the actor heading; native uses
                        // the muzzle POI matrix and keeps the handles glued to it).
                        if let Some(def) = names[slot].as_ref().and_then(|n| defs.weapons.get(&n.to_ascii_lowercase())) {
                            // 0x449d00 -> 0x4154f0: spawned along the shot, glued to the weapon slot's action slot.
                            for v in &def.muzzle_vfx {
                                vfx_requests.push(VfxRequest {
                                    name: v.clone(),
                                    position: muzzle,
                                    heading: control.heading,
                                    matrix: Some(muzzle_spawn(muzzle, direction)),
                                    glue: Some((slot, slot as u8, false)),
                                });
                            }
                        }
                    } else {
                        refuse(host.stats, "projectile pool refused (see diagnostics)");
                    }
                } else {
                    refuse(host.stats, "no live MISSILEPOS muzzle event");
                }
                if scorponok {
                    // 0x4547f6: consume(1) after the shot routine whatever it returned.
                    tf_core::strafe::Strafe::consume_after_attempt(&mut weapons[slot], false);
                }
            }
            if strafe.move_pass(input, dt) == tf_core::strafe::Move::Leave {
                control.strafe_leave = true;
            }
            control.strafe = Some(strafe);
        }
        // Vehicle form (weapons.md 3): Weapon1/Weapon2 latch when they can fire; slot 1 only when
        // it alone is latched; BulletsPerShot forced 1, m = 1; aim along the body forward.
        if control.phase == "vehicle" && (control.car.is_some() || control.flight.is_some()) {
            let fire = control.vehicle_fire;
            let latch0 = fire[0] && weapons.first().is_some_and(|w| w.can_fire(1));
            let latch1 = fire[1] && weapons.get(1).is_some_and(|w| w.can_fire(1));
            if latch0 || latch1 {
                let slot = if latch1 && !latch0 { 1 } else { 0 };
                let rotation = match (&control.car, control.car_rotation) {
                    (Some(_), Some(r)) => r,
                    _ => Quat::from_rotation_y(control.heading),
                };
                // Muzzle: the vehicle weapon's barrel POI, else the body centre lowered by 0.5.
                let local = attachments
                    .vehicle_muzzle(&preview, host.stats.vehicle_barrel)
                    .unwrap_or(Vec3::new(0.0, -0.5, 0.0));
                host.stats.vehicle_barrel += 1;
                let muzzle = control.position + rotation * local;
                host.stats.last_muzzle = Some(muzzle);
                // 0x45f28f: the weapon lock slot's target -> normalize(target - body translation); else the
                // body forward row [the aim helper A+0xcb0 branch is not hosted].
                let direction = control.vehicle_lock.map_or(rotation * Vec3::Z, |(target, body)| (target - body).normalize_or(rotation * Vec3::Z));
                let velocity = control.flight.map(|(_, a)| super::driving::mirror(a.velocity)).unwrap_or_else(|| {
                    control.car.as_ref().map_or(Vec3::ZERO, |c| super::driving::mirror(Vec3::from_array(c.car.velocity)))
                });
                let mut weapon = weapons[slot].clone();
                weapon.bullets_per_shot = 1;
                let request = SpawnRequest {
                    projectile: 0,
                    muzzle,
                    direction,
                    team: team(&control),
                    lock: None,
                    s0: 1.0,
                    m: 1.0,
                    shooter_velocity: Some(velocity),
                    bullets_per_shot: 1,
                    shooter_speed: velocity.length(),
                    owner: Some(SHOOTER),
                    loud_plasma: false,
                };
                if pool.fire(defs, &weapon, weapon_types[slot], request, rng, &mut host).is_some() {
                    control.host_fired.push(super::host::Fired { slot: slot as u8, weapon: names[slot].clone().unwrap_or_default(), muzzle, direction });
                    // Tracer (COMB-9): the only shipped TracerRate is PoliceCarGun (6, Barricade's car).
                    if weapons[slot].is_tracer() {
                        vfx_requests.push(VfxRequest {
                            name: "VFX_TRACER_BULLET".into(),
                            position: muzzle,
                            heading: control.heading,
                            matrix: Some(muzzle_spawn(muzzle, direction)),
                            glue: None,
                        });
                        host.stats.tracers += 1;
                    }
                    weapons[slot].consume(1, false);
                    host.stats.vehicle_shots += 1;
                    host.stats.vehicle_locked_shots += usize::from(control.vehicle_lock.is_some());
                    host.stats.last_vehicle_direction = Some(direction);
                    // Vehicle form (0x449d00 -> 0x4154f0 with the vehicle bit and the barrel index): the muzzle
                    // effect follows the barrel point by position only (0x513020).
                    if let Some(def) = names[slot].as_ref().and_then(|n| defs.weapons.get(&n.to_ascii_lowercase())) {
                        let barrel = host.stats.vehicle_barrel.wrapping_sub(1);
                        let count = muzzle_glue.vehicle.len().max(1);
                        for v in &def.muzzle_vfx {
                            vfx_requests.push(VfxRequest {
                                name: v.clone(),
                                position: muzzle,
                                heading: control.heading,
                                matrix: Some(muzzle_spawn(muzzle, direction)),
                                glue: Some((slot, (barrel % count) as u8, true)),
                            });
                        }
                    }
                } else {
                    *host.stats.refused.entry("vehicle shot refused by the pool".into()).or_default() += 1;
                }
            }
        }
        // Weapon specials (special-states.md 4-6) through the shot routine 0x44f490.
        let flame = std::mem::take(&mut control.special_flame);
        let mut requests = std::mem::take(&mut control.special_shots);
        if flame {
            // Slot 0's canFire gate covers both shots (0x4529c0 step 2).
            if weapons.first().is_some_and(|w| w.can_fire(1)) {
                requests.push(tf_core::specials::ShotRequest { slot: 0, lock_aim: true, mad_man: false });
                requests.push(tf_core::specials::ShotRequest { slot: 1, lock_aim: true, mad_man: false });
            }
        }
        for request in requests {
            let slot = usize::from(request.slot);
            let refuse = |stats: &mut Stats, why: &str| *stats.refused.entry(format!("special: {why}")).or_default() += 1;
            if slot >= weapons.len() {
                refuse(host.stats, "weapon slot not filled");
                continue;
            }
            if !control.can_shoot {
                refuse(host.stats, "no Shoot ability");
                continue;
            }
            if !tf_core::strafe::shoot_group_for(control.category, primary_group(&preview)) {
                refuse(host.stats, "animation group outside the shoot list");
                continue;
            }
            let [pos1, pos2] = live_muzzles(&lib, &preview);
            // Slot 11's translation; slot 12's when the alternation bit is set and it is live.
            let Some(logical) = (if *alternate && pos2.is_some() { pos2 } else { pos1.or(pos2) }) else {
                refuse(host.stats, "no live MISSILEPOS muzzle event");
                continue;
            };
            let rotation = Quat::from_rotation_y(control.heading);
            let muzzle = control.position + rotation * preview.poi_position(logical)?;
            let forward = rotation * Vec3::Z;
            let direction = if request.lock_aim {
                // flag10 = 1: the lock target (LAB: the neutral target) inside the 0.7 cone, else
                // the previous direction; no lock -> heading + pitch A+0x5f8.
                let pitch = control.aim_pitch_units as f32 * (std::f32::consts::TAU / 65536.0);
                let fallback = rotation * Vec3::new(0.0, pitch.sin(), pitch.cos());
                // An AI actor's lock target is its opponent (its aim point). The player's: the locked
                // target while the native targeting runs (no lock -> heading + pitch); LAB without the native
                // camera: the neutral target.
                let lock = if control.ai {
                    control.aim_point
                } else if control.aim_point.is_some() {
                    control.lock_target
                } else {
                    Some(combat.target.center)
                };
                match lock {
                    Some(lock) => {
                        let to = (lock - muzzle).normalize_or(fallback);
                        if to.dot(forward) >= f32::from_bits(0x3f33_3333) { to } else { special_dir.unwrap_or(fallback) }
                    }
                    None => fallback,
                }
            } else {
                // flag10 = 0 for the player: the weapon aim point 0x422780 (the lock target, else the reticle
                // ray hit; lock.rs). LAB without the native camera: 60 m along the camera ray.
                let aim = match control.aim_point {
                    Some(p) => p,
                    None => {
                        // The unshaken view (CAM-8: native aim rays use the camera before the shake 0x4ac420).
                    let camera = control.unshaken_camera.as_ref().or(cameras.single().ok()).ok_or("Missing camera")?;
                        let scale = control.scale_factor().max(1e-6);
                        (camera.translation + camera.rotation * Vec3::NEG_Z * 60.0 * scale) / scale
                    }
                };
                (aim - muzzle).normalize_or(forward)
            };
            *special_dir = Some(direction);
            let velocity = control.mover.map_or(Vec3::ZERO, |m| m.velocity);
            let spawn = SpawnRequest {
                projectile: 0,
                muzzle,
                direction,
                team: team(&control),
                lock: None,
                s0: 1.0,
                m: 1.0,
                shooter_velocity: Some(velocity),
                bullets_per_shot: 1,
                shooter_speed: velocity.length(),
                owner: Some(SHOOTER),
                loud_plasma: false,
            };
            let full = pool.slots.iter().all(|p| p.active);
            let Some(index) = pool.fire(defs, &weapons[slot], weapon_types[slot], spawn, rng, &mut host) else {
                if full {
                    // 0x449d00 returns 1 on a full pool, so the caller still consumes the round.
                    refuse(host.stats, "projectile pool full (round consumed)");
                    if !(request.mad_man && slot >= 2) {
                        weapons[slot].consume(1, false);
                    }
                } else {
                    refuse(host.stats, "projectile pool refused (see diagnostics)");
                }
                continue;
            };
            // Alternation (actor+0x4a4 inaccuracy taken as 0 [INFERRED]).
            *alternate = !*alternate;
            control.host_fired.push(super::host::Fired { slot: slot as u8, weapon: names[slot].clone().unwrap_or_default(), muzzle, direction });
            host.stats.last_muzzle = Some(muzzle);
            let kind = control.special.as_ref().map_or("none", |s| s.name());
            *host.stats.special_shots.entry(kind.to_string()).or_default() += 1;
            if request.mad_man {
                // Life x4 (0x503ac0), lock onto the "player" (LAB: the neutral target; type 6,
                // 0x4f6fa0), HeatSeek 2.0 (0x4f6f90), Hellfire cleared (+0xfc &= ~4).
                let p = &mut pool.slots[index];
                p.life *= 4.0;
                p.lock_flags |= 1;
                p.lock_target = TARGET;
                p.lock_entity = TARGET;
                p.lock_type = 6;
                p.heat_seek = 2.0;
                p.flags_fc &= !4;
                if slot < 2 {
                    weapons[slot].consume(1, false);
                }
            } else {
                weapons[slot].consume(1, false);
            }
            if let Some(def) = names[slot].as_ref().and_then(|n| defs.weapons.get(&n.to_ascii_lowercase())) {
                for v in &def.muzzle_vfx {
                    vfx_requests.push(VfxRequest {
                        name: v.clone(),
                        position: muzzle,
                        heading: control.heading,
                        matrix: Some(muzzle_spawn(muzzle, direction)),
                        glue: (slot < 2).then_some((slot, slot as u8, false)),
                    });
                }
            }
        }
        // Explosion records requested by host code (the vehicle death EFX_GENERIC_CAR, vehicle-effects.md
        // 1.9): the same request path as a projectile's (0x4f9e30 -> spawner 0x505810), team 0, no direction.
        for (name, centre) in std::mem::take(&mut control.explosion_requests) {
            let efx = defs.tables.explosion(&name);
            let x = defs.explosion(efx);
            if !x.defined {
                pool.diagnostics.warnings.push(format!("host explosion {name}: no parsed block"));
                continue;
            }
            let request = tf_core::firing::ExplosionRequest {
                efx: Some(efx),
                radius: x.radius,
                force: x.force,
                force_physics_scale: x.force_physics_scale,
                force_damage_scale: x.force_damage_scale,
                impact_type: Some(x.impact_type),
                team: 0,
                centre,
                dir: Vec3::ZERO,
                building: Some(x.building()),
            };
            tf_core::firing::apply_explosion(defs, &request, &mut host, &mut pool.diagnostics);
        }
        control.building_requests.extend(host.stats.buildings.drain(..));
        // Trails after the tick's collision (0x5095c1): Trail != none; Hellfire emits from the
        // wobble point, with missilesmoke1 at TrailRate/4 during its slow start (elapsed < 0).
        // A Hellfire tick whose straight step exceeded 4.0 also emits at the wobble midpoint first (COMB-2).
        let mut emits = Vec::new();
        for p in pool.slots.iter().filter(|p| p.active) {
            let def = defs.projectile(p.index);
            let name = match &def.trail {
                tf_core::firing::Ref::Named(n) => n.clone(),
                tf_core::firing::Ref::Zero => tf_core::particles::TRAIL_TABLE[0].to_string(),
                tf_core::firing::Ref::None => continue,
            };
            if !tf_core::particles::TRAIL_TABLE.iter().any(|t| t.eq_ignore_ascii_case(&name)) {
                continue;
            }
            let hellfire = p.hellfire_active();
            let (kind, rate) = if hellfire && p.elapsed < 0.0 {
                ("missilesmoke1".to_string(), def.trail_rate / 4)
            } else {
                (name, def.trail_rate)
            };
            let at = if hellfire { p.wobble } else { p.pos };
            let m = native_orientation(p.dir);
            if let Some(mid) = p.trail_mid.filter(|_| hellfire) {
                emits.push(TrailEmit {
                    kind: kind.clone(),
                    position: Vec3::new(mid.x, mid.y, -mid.z),
                    rate: rate as f32,
                    dt,
                    rows: [m.x_axis, m.y_axis, m.z_axis],
                });
            }
            emits.push(TrailEmit {
                kind,
                position: Vec3::new(at.x, at.y, -at.z),
                rate: rate as f32,
                dt,
                rows: [m.x_axis, m.y_axis, m.z_axis],
            });
        }
        trail_emits.extend(emits);
        // Projectile SoundEffect at the spawn (SFX enum, 0x420c10 with the spawn volume).
        for (slot, volume) in host.stats.spawn_sounds.drain(..) {
            let Some(p) = pool.slots.get(slot) else { continue };
            if let tf_core::firing::Ref::Named(name) = &defs.projectile(p.index).sound {
                control.sfx_requests.push((name.clone(), p.pos, volume));
            }
        }
        // Creature damage on the lab NPC body -> its damage handler (npc.rs), by impact name.
        for (body, impact, sus, source) in host.stats.creature_damage.drain(..) {
            if body >= super::sides::ACTOR_BASE {
                match defs.tables.impacts.iter().find(|(_, v)| **v == impact) {
                    Some((name, _)) => control.actor_shots.push(((body - super::sides::ACTOR_BASE) as usize, name.to_ascii_uppercase(), source)),
                    None => host.stats.creature_damage_unnamed += 1,
                }
                continue;
            }
            if body >= super::host::TARGET_BASE {
                match defs.tables.impacts.iter().find(|(_, v)| **v == impact) {
                    Some((name, _)) => control.host_shots.push((body, name.to_ascii_uppercase(), combat.impact_damage(name) * sus, source)),
                    None => host.stats.creature_damage_unnamed += 1,
                }
                continue;
            }
            if body != NPC_BODY {
                continue;
            }
            match defs.tables.impacts.iter().find(|(_, v)| **v == impact) {
                Some((name, _)) => control.npc_projectile_hits.push((name.to_ascii_uppercase(), sus, source)),
                None => host.stats.creature_damage_unnamed += 1,
            }
        }
        // VFX started by other systems this tick (SLAM VFX_FLOOR_SLAM).
        for (name, position) in std::mem::take(&mut control.vfx_starts) {
            vfx_requests.push(VfxRequest { name, position, heading: 0.0, matrix: None, glue: None });
        }
        // Explosion VFX (explosion.cfg `VFX` of the EFX record) and SoundEffect (+ SoundEffectVolume).
        for (efx, centre) in host.stats.explosion_points.drain(..) {
            let Some(efx) = efx else { continue };
            let e = defs.explosion(efx);
            let slot = weapons.iter().zip(weapon_types.iter()).position(|(w, t)| {
                let i = if w.projectile == tf_core::firing::PROJECTILE_NONE { *t } else { w.projectile };
                i < tf_core::firing::PROJECTILE_NONE && defs.projectile(i).explosion == efx
            });
            if let Some(slot) = slot {
                control.host_blasts.push(super::host::Blast { slot: slot as u8, at: centre, radius: e.radius });
            }
            // Camera shake (0x50592d): CameraShakeTime > 0 -> (Time, Amp, Freq, 1.0) with the falloff.
            if e.camera_shake_time > 0.0 {
                let r = tf_core::camera_shake::Request { kind: tf_core::camera_shake::Kind::World([e.camera_shake_time, e.camera_shake_amp, e.camera_shake_freq, 1.0]), at: centre, player: false, actor_scale: 1.0 };
                control.shake_requests.push(r);
            }
            if !control.ai {
                control.team1_areas.push((centre, e.radius));
            }
            // Creature knock / recoil sweep (0x505c14): projectile explosions carry no owner.
            if let Some(k) = tf_core::damage::Knock::from_radii(centre, e.knockback_radius, e.recoil_radius, false, None) {
                control.knocks_out.push(k);
            }
            // Ground decal 0x505ab8: Force > 0 and the first ParticleEffect row is not PFX_UNPIN (never in shipped
            // data): size = Radius at the centre + (0, 0.5, 0).
            let unpin = e.effects.iter().find(|(k, _)| k.eq_ignore_ascii_case("particleeffect")).and_then(|(_, v)| v.first()).is_some_and(|n| n.eq_ignore_ascii_case("PFX_UNPIN"));
            if e.force > 0.0 && !unpin {
                control.decal_requests.push((centre + Vec3::Y * 0.5, e.radius));
            }
            if let Some(name) = e.effects.iter().find(|(k, _)| k.eq_ignore_ascii_case("soundeffect")).and_then(|(_, v)| v.first()) {
                // 0x505810: needs a ParticleEffect or VFX entry; volume scale = the raw
                // SoundEffectVolume (records without it pass 0.0 and are silent natively, a static
                // reading awaiting the live check). TF_AUDIO_EXPLOSION_VOLUME_FIX=1 plays them at 1.0.
                let visual = e.effects.iter().any(|(k, v)| (k.eq_ignore_ascii_case("particleeffect") || k.eq_ignore_ascii_case("vfx")) && !v.is_empty());
                let fix = std::env::var("TF_AUDIO_EXPLOSION_VOLUME_FIX").is_ok_and(|v| v == "1");
                let volume = if fix && e.sound_volume <= 0.0 { 1.0 } else { e.sound_volume };
                if !visual {
                    host.stats.explosion_sound_no_visual += 1;
                } else if volume <= 0.0 {
                    host.stats.explosion_silent_by_data += 1;
                } else {
                    control.sfx_requests.push((name.clone(), centre, volume));
                }
            }
            // ParticleEffect entries (0x505810 first loop, request +0xa0 stride 0x50): each PFX row as a
            // one-shot (0x41f9d0, key 0) at the centre (the cfg gives no offsets). A .par row (flag 1, e.g.
            // CarTyres) has no .ptl type: the particle host reports it.
            for (_, values) in e.effects.iter().filter(|(k, _)| k.eq_ignore_ascii_case("particleeffect")) {
                for v in values.iter().take(1) {
                    match shooting_pfx.as_ref().map(|t| t.get(&v.to_ascii_uppercase())) {
                        Some(Some(ty)) => control.particle_starts.push(super::actor::Fx::burst(ty, centre)),
                        _ => {
                            host.stats.explosion_pfx_unresolved += 1;
                        }
                    }
                }
            }
            if let Some((_, values)) = e.effects.iter().find(|(k, _)| k.eq_ignore_ascii_case("vfx")) {
                if let Some(name) = values.first() {
                    vfx_requests.push(VfxRequest { name: name.clone(), position: centre, heading: 0.0, matrix: None, glue: None });
                }
            }
        }
        // Area-pass impulses on lab props (0x507460): handed to the props host.
        control.blasts.extend(host.stats.blasts.drain(..));
        let live = pool.slots.iter().filter(|p| p.active).count();
        host.stats.max_live = host.stats.max_live.max(live);
        // Native projectile models, resolved once per definition (things, then vfx_pc specials).
        if shooting.scenes.is_none() {
            let read = |path: &str| source.0.read(path).unwrap_or_default();
            shooting.scenes = Some([read(tf_source::scenes::THINGS_SCENE), read("stuff\\vfx_pc.gsc")]);
        }
        let scenes = shooting.scenes.take().unwrap();
        let live: Vec<u8> = shooting.pool.as_ref().unwrap().slots.iter().filter(|p| p.active).map(|p| p.index).collect();
        for index in live {
            if shooting.models.contains_key(&index) {
                continue;
            }
            let def = shooting.defs.as_ref().unwrap().projectile(index).clone();
            let name = if hires() { def.model_high.clone().or(def.model.clone()) } else { def.model_low.clone().or(def.model.clone()) };
            let mut found = None;
            if let Some(name) = name.filter(|n| !n.is_empty()) {
                for scene in &scenes {
                    match tf_formats::nu20::scene::object(scene, &name) {
                        Ok(Some(object)) => {
                            found = Some(super::dress::build_parts(&object, &mut meshes, &mut native_materials, &mut images, &device)?);
                            break;
                        }
                        Ok(None) => {}
                        Err(error) => shooting.model_issues.push(format!("{name}: {error}")),
                    }
                }
                if found.is_none() {
                    shooting.model_issues.push(format!("projectile {index} model {name}: resolves to nothing (native draws no mesh)"));
                }
            }
            shooting.models.insert(index, found);
        }
        shooting.scenes = Some(scenes);
        // Markers for live projectiles.
        let scale = control.scale_factor();
        let (mesh, material) = shooting
            .marker
            .get_or_insert_with(|| {
                (
                    meshes.add(Sphere::new(0.12)),
                    materials.add(StandardMaterial {
                        base_color: Color::srgb(1.0, 0.75, 0.3),
                        emissive: LinearRgba::rgb(6.0, 3.5, 1.0),
                        unlit: true,
                        ..default()
                    }),
                )
            })
            .clone();
        let pool = shooting.pool.as_ref().unwrap();
        let mut seen = vec![false; pool.slots.len()];
        let model_live = pool
            .slots
            .iter()
            .filter(|p| p.active && shooting.models.get(&p.index).is_some_and(Option::is_some))
            .count();
        // Retail draws nothing for an unresolved model (0x503f2b / 0x57ef00 skip a null reference; COMB-8 live read of
        // the definitions 0x76d500). The marker is an opt-in LAB debug aid.
        let lab_markers = std::env::var("TF_LAB_MARKERS").is_ok_and(|v| v == "1");
        let place = |p: &tf_core::firing::Projectile| {
            // Hellfire draws at the wobble point +0xb0; rotation still from the flight direction.
            let at = if p.hellfire_active() { p.wobble } else { p.pos };
            Transform::from_translation(at * scale)
                .with_rotation(projectile_rotation(p.dir, p.spin, p.life))
                .with_scale(Vec3::splat(scale))
        };
        for (entity, marker, mut transform) in &mut markers {
            match pool.slots.get(marker.0).filter(|p| p.active && p.index == marker.1) {
                Some(p) => {
                    *transform = place(p);
                    seen[marker.0] = true;
                }
                None => commands.entity(entity).despawn(),
            }
        }
        for (i, p) in pool.slots.iter().enumerate() {
            if !p.active || seen[i] {
                continue;
            }
            match shooting.models.get(&p.index).cloned().flatten() {
                Some(parts) => {
                    let root = commands.spawn((ProjectileMarker(i, p.index), Name::new("projectile model"), place(p), Visibility::default())).id();
                    for (m, mat) in parts {
                        let part = commands.spawn((Mesh3d(m), MeshMaterial3d(mat))).id();
                        commands.entity(root).add_child(part);
                    }
                }
                None if lab_markers => {
                    commands.spawn((
                        ProjectileMarker(i, p.index),
                        Name::new("LAB projectile marker"),
                        Mesh3d(mesh.clone()),
                        MeshMaterial3d(material.clone()),
                        Transform::from_translation(p.pos * scale).with_scale(Vec3::splat(1.0)),
                    ));
                }
                None => {}
            }
        }
        shooting.model_live = model_live;
        if control.strafe.is_some() && !shooting.was_strafing {
            shooting.stats.strafe_entries += 1;
        }
        shooting.was_strafing = control.strafe.is_some();
        Ok(())
    })();
    if let Err(error) = result {
        shooting.error = Some(error);
    }
}
