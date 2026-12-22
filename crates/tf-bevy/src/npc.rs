//! A second robot for the lab (TF_NPC=<character>, default off): the character's own model,
//! clips and native state code (tf_core::damage, tf_core::melee::Recoil AI paths,
//! tf_core::pickup::PickedUp) on the native mover, so the player's attacks, grabs and throws have
//! a real victim. LAB: no AI brain (the NPC stands idle unless hit); hits come from the player's
//! melee attack spheres; it is a creature target only while lying after a flyback (native rule).
use super::{Library, actor::Control, character::{Preview, SharedTextureCache, Source, advance_clip, load_clip, publish_model, spawn_model}};
use bevy::mesh::skinning::SkinnedMeshInverseBindposes;
use bevy::prelude::*;
use crate::TextureFormats;

/// The lab NPC is an AI creature: its ordinary state answers with the default query (state 0).
fn npc_query(imp: &tf_core::damage::Impact) -> tf_core::damage::QueryInput {
    tf_core::damage::QueryInput { state: tf_core::damage::state::ORDINARY, impact: imp.id, kind: imp.kind, player: false, ..Default::default() }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum NpcState {
    #[default]
    Idle,
    Recoil,
    PickedUp,
    Dead,
}

#[derive(Debug, Clone, Default)]
pub struct NpcStats {
    /// Hits the victim pipeline ignored (dead, invulnerable, zero damage, immune).
    pub ignored: u32,
    /// Explosion knock / recoil sweeps that pushed the NPC (0x438af0).
    pub knocks: u32,
    pub hits: u32,
    pub refused: u32,
    pub damage: f32,
    pub reactions: std::collections::BTreeMap<String, u32>,
    pub by_impact: std::collections::BTreeMap<String, u32>,
    pub missed: u32,
    pub groups: std::collections::BTreeSet<String>,
    pub deaths: u32,
    /// Projectile / explosion hits through 0x505f60 -> 0x464e90.
    pub projectile_hits: u32,
    pub projectile_damage: f32,
    /// Impact names the damage handler does not know (loud).
    pub unknown_impacts: std::collections::BTreeSet<String>,
}

#[derive(Resource, Default)]
pub struct Npc {
    pub name: Option<String>,
    record: Option<usize>,
    pub preview: Preview,
    spawned: bool,
    pub position: Vec3,
    pub heading_units: u16,
    /// SIDE DECEPTICON (character definition +0x28 == 1): the radar shield.
    pub decepticon: bool,
    /// Get-up heading `C+0x78` (recoil query step 3; never reset).
    pub getup_heading: Option<u16>,
    pub mover: Option<tf_core::mover::Controller>,
    extras: tf_core::solver::ControllerExtras,
    pub victim: Option<tf_core::damage::Victim>,
    impacts: Vec<tf_core::damage::Impact>,
    impact_velocity: std::collections::BTreeMap<u8, (f32, f32)>,
    recoil_types: [u8; 5],
    flyback_force: f32,
    flyback_up: Option<f32>,
    land_on_feet: bool,
    into_recover: bool,
    pub state: NpcState,
    pub recoil: Option<tf_core::melee::Recoil>,
    /// The NPC as a creature victim (picked-up state, thrown bit, grabber-ignore pair; creature.rs).
    pub creature: super::creature::Victim,
    history: Option<tf_core::combat::HitHistory>,
    npc_world: Option<tf_core::solver::StaticWorld>,
    rng: Option<tf_core::firing::Lcg>,
    alternate: bool,
    pub stats: NpcStats,
    pub error: Option<String>,
    /// LAB starting-health override (TF_NPC_ENERGY).
    pub energy_override: Option<f32>,
}

impl Npc {
    pub fn new(name: Option<String>) -> Self {
        Self { name, ..Self::default() }
    }

    /// Lying after a flyback (`A+0x62c & 0x40000`, set while flybackrecover / flybackintorecover).
    pub fn lying(&self) -> bool {
        self.state == NpcState::Recoil && self.recoil.as_ref().is_some_and(|r| super::creature::lying_group(r.group))
    }

    /// Body centre for pickup reach and the hit test.
    pub fn centre(&self) -> Vec3 {
        self.mover.map_or(self.position, |m| m.position)
    }

    pub fn dump(&self) -> serde_json::Value {
        let s = &self.stats;
        let c = &self.creature.stats;
        serde_json::json!({
            "name": self.name, "state": format!("{:?}", self.state), "position": self.position.to_array(),
            "clip": self.preview.clip_name, "health": self.victim.as_ref().map(|v| v.health),
            "recoil": self.recoil.as_ref().map(|r| r.group), "lying": self.lying(),
            "picked_sub": self.creature.picked.as_ref().map(|p| p.sub),
            "hits": s.hits, "knocks": s.knocks, "refused": s.refused, "ignored": s.ignored, "by_impact": s.by_impact, "missed_spheres": s.missed, "damage": s.damage, "reactions": s.reactions, "groups": s.groups,
            "grabs": c.grabs, "throws": c.throws, "landing_damage": c.landing_damage, "deaths": s.deaths,
            "whoosh_ticks": c.whoosh_ticks, "whoosh_max_volume": c.whoosh_max_volume, "thrown_clears": c.thrown_clears, "thrown": self.creature.thrown,
            "creature": c.dump(),
            "projectile_hits": s.projectile_hits, "projectile_damage": s.projectile_damage, "unknown_impacts": s.unknown_impacts,
            "error": self.error, "lab_energy_override": self.energy_override,
            "scope": "LAB NPC: native damage / recoil (AI paths) / picked-up states and mover; no AI brain",
        })
    }
}

/// The NPC's animation controller as the native states see it (LAB: requests play directly; the
/// lock rules of the player path are not applied).
struct NpcAnim<'a> {
    source: &'a Source,
    record: &'a tf_source::catalog::CharacterRecord,
    preview: &'a mut Preview,
    error: Option<String>,
}

impl tf_core::melee::Anim for NpcAnim<'_> {
    fn request(&mut self, group: &str) {
        if self.has(group) && !self.preview.clip_name.eq_ignore_ascii_case(group) {
            match load_clip(&self.source.0, self.record, group, self.preview) {
                Ok(()) => self.preview.playing = true,
                Err(e) => self.error = Some(e),
            }
        }
    }
    fn force(&mut self, group: &str) {
        self.request(group)
    }
    fn has(&self, group: &str) -> bool {
        self.preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group))
    }
    fn active(&self, group: &str) -> bool {
        !self.has(group) || self.preview.clip_name.eq_ignore_ascii_case(group)
    }
    fn progress(&self) -> f32 {
        if self.preview.clip.is_none() { 1.0 } else { self.preview.frame_ratio }
    }
    fn lock_before(&self) -> f32 {
        let (Some(i), Some(clip)) = (self.preview.entry_index, self.preview.clip.as_ref()) else { return -1.0 };
        let lock = self.preview.entries[i].lock_before;
        if lock > 1.0 { lock / (clip.original_frame_count as f32 + f32::from(clip.first_frame)) } else { lock }
    }
}

/// Spawn point: beside the lab start, facing the player's start.
pub const SPAWN: Vec3 = Vec3::new(-10.0, 0.0, 6.0);

#[allow(clippy::too_many_arguments)]
pub fn spawn(
    mut commands: Commands,
    lib: Res<Library>,
    source: Res<Source>,
    mut npc: ResMut<Npc>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut inverse_assets: ResMut<Assets<SkinnedMeshInverseBindposes>>,
    device: Res<TextureFormats>,
    mut shared: ResMut<SharedTextureCache>,
) {
    if npc.spawned || npc.name.is_none() {
        return;
    }
    npc.spawned = true;
    let name = npc.name.clone().unwrap();
    let result = (|| -> Result<(), String> {
        let index = lib.catalog.characters.iter().position(|c| c.name.eq_ignore_ascii_case(&name)).ok_or(format!("No character {name}"))?;
        let c = &lib.catalog.characters[index];
        let mut preview = Preview::default();
        spawn_model(&mut commands, &source, c, &mut preview, &mut meshes, &mut materials, &mut images, &mut inverse_assets, &device, &mut shared, None)?;
        load_clip(&source.0, c, "idle", &mut preview)?;
        preview.playing = true;
        let directive = |key: &str| c.directives.iter().rev().find(|r| r.directive.key.eq_ignore_ascii_case(key)).and_then(|r| r.directive.arguments.first()).and_then(|v| tf_core::anim_config::number(v).ok());
        let ability = |n: &str| c.abilities.iter().any(|v| v.eq_ignore_ascii_case(n));
        let energy = c.tuning.get("ENERGY").and_then(|v| v.first()).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(1500.0);
        // LAB: TF_NPC_ENERGY overrides the starting health (roster checks against strong hitters,
        // which kill the native 600 before a flyback); reported in the dump.
        npc.energy_override = std::env::var("TF_NPC_ENERGY").ok().and_then(|v| v.parse::<f32>().ok()).filter(|v| *v > 0.0);
        let energy = npc.energy_override.unwrap_or(energy);
        let recoil_types = c
            .directives
            .iter()
            .rev()
            .find(|r| r.directive.key.eq_ignore_ascii_case("RecoilTypes"))
            .map(|r| {
                let mut t = [0u8, 1, 2, 3, 4];
                for (i, v) in r.directive.arguments.iter().take(5).enumerate() {
                    t[i] = v.parse::<i32>().unwrap_or(t[i] as i32).clamp(0, 5) as u8;
                }
                t
            })
            .unwrap_or([0, 1, 2, 3, 4]);
        npc.recoil_types = recoil_types;
        let mut victim = tf_core::damage::Victim::new(energy, tf_core::damage::size_class(&c.name), false, recoil_types);
        victim.category = tf_core::ai::category(&c.name);
        npc.victim = Some(victim);
        npc.flyback_force = directive("FLYBACKFORCE").unwrap_or(0.0);
        npc.flyback_up = directive("FLYBACKUPFORCE");
        npc.land_on_feet = ability("FlyBackLandOnFeet");
        npc.decepticon = c
            .directives
            .iter()
            .rev()
            .find(|r| r.directive.key.eq_ignore_ascii_case("SIDE"))
            .and_then(|r| r.directive.arguments.first())
            .is_some_and(|v| v.eq_ignore_ascii_case("DECEPTICON"));
        npc.into_recover = ability("HasFlyBackIntoRecover");
        npc.impact_velocity = c
            .directives
            .iter()
            .filter(|r| r.directive.key.eq_ignore_ascii_case("IMPACTVELOCITY"))
            .filter_map(|r| {
                let a = &r.directive.arguments;
                let id = tf_core::damage::impact_id(a.first()?)?;
                let n = |i: usize| a.get(i).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(0.0);
                Some((id, (n(1), n(2))))
            })
            .collect();
        let bytes = source.0.read("impacttypes.cfg").map_err(|e| format!("{e:#}"))?;
        npc.impacts = tf_core::damage::parse_impacts(&tf_core::directives(std::str::from_utf8(&bytes).map_err(|e| e.to_string())?))?;
        // Native mover with the idle entry's TERRINFO x SCALE.
        let scale = c.tuning.get("SCALE").and_then(|v| v.first()).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(1.0);
        let entry = preview.entry_index.map(|i| preview.entries[i].clone()).ok_or("No idle entry")?;
        let profile = tf_core::mover::Profile::resize_in_game(entry.terrain[0] * scale, entry.terrain[1], tf_core::mover::DEFAULT_MARGIN)?;
        npc.mover = Some(tf_core::mover::Controller::new(profile, SPAWN));
        npc.position = SPAWN;
        npc.heading_units = 0x8000 / 2;
        npc.history = Some(tf_core::combat::HitHistory::from_recent(&[])?);
        npc.rng = Some(tf_core::firing::Lcg::new(0));
        npc.record = Some(index);
        npc.preview = preview;
        Ok(())
    })();
    if let Err(e) = result {
        npc.error = Some(e);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    time: Res<Time>,
    lib: Res<Library>,
    source: Res<Source>,
    mut npc: ResMut<Npc>,
    combat: Res<super::combat::Combat>,
    mut control: ResMut<Control>,
    player_preview: Res<Preview>,
    mut transforms: Query<&mut Transform>,
) {
    let Some(record) = npc.record else { return };
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    let c = &lib.catalog.characters[record];
    // Cloned, not taken: AI actors (actors.rs) read the same attacks; combat::resolve clears them.
    let attacks = combat.npc_attacks.clone();
    let shots = std::mem::take(&mut control.npc_projectile_hits);
    let areas = combat.npc_area.clone();
    let result = (|| -> Result<(), String> {
        let Npc { npc_world, preview, victim, impacts, impact_velocity, flyback_force, flyback_up, land_on_feet, into_recover, state, recoil, creature, history, stats, mover, extras, position, heading_units, getup_heading, rng, alternate, .. } = &mut *npc;
        let (Some(v), Some(m), Some(hist)) = (victim.as_mut(), mover.as_mut(), history.as_mut()) else { return Ok(()) };
        v.pickedup_thrown = *state == NpcState::PickedUp && preview.clip_name.eq_ignore_ascii_case("pickedup_thrown");
        let centre = m.position;
        let radius = m.profile.radius;
        // Player melee spheres vs the NPC capsule (centre +- half segment), one hit per serial.
        for (impact_name, at, r, serial, source_pos) in attacks {
            let half = m.profile.half_segment;
            let a = centre - Vec3::Y * half;
            let b = centre + Vec3::Y * half;
            let t = ((at - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
            if (at - (a + (b - a) * t)).length() > r + radius {
                stats.missed += 1;
                continue;
            }
            if !hist.record_accepted(serial) {
                continue;
            }
            // Fresh contact: the attacker's hit sound and impact particle (character-sounds.md 2.3).
            control.fresh_hits.push((serial, at));
            *stats.by_impact.entry(impact_name.clone()).or_default() += 1;
            let imp = tf_core::damage::impact_id(&impact_name).and_then(|id| impacts.iter().find(|i| i.id == id).copied());
            let Some(imp) = imp else {
                stats.unknown_impacts.insert(impact_name);
                continue;
            };
            let query = match state {
                NpcState::Dead => tf_core::damage::Query::Refuse,
                NpcState::PickedUp => creature.picked.as_ref().map_or(tf_core::damage::Query::Refuse, |p| p.hit_query()),
                NpcState::Idle => tf_core::damage::state_query(&npc_query(&imp), v).0,
                NpcState::Recoil => recoil.as_mut().map_or(tf_core::damage::Query::React, |r| {
                    // Notify 0x410020 with the raw damage, then 0x453f20 [LAB: before the gates].
                    r.notify(imp.damage);
                    let active = preview.clip_name.eq_ignore_ascii_case(r.group);
                    match r.query_after_notify(u32::from(imp.kind), active).0 {
                        1 => tf_core::damage::Query::React,
                        3 => tf_core::damage::Query::PhysicsOnly,
                        _ => {
                            // Step 3: the lying AI gets up; melee kinds face the player within 7.5.
                            if r.ai_get_up(u32::from(imp.kind), active, false) && (*position - control.position).length_squared() < 56.25 {
                                let face = control.position - *position;
                                *getup_heading = Some(((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16);
                            }
                            tf_core::damage::Query::Refuse
                        }
                    }
                }),
            };
            // Attacker class: the player's size class (event +0x54 [INFERRED]).
            let attacker = control.victim.as_ref().map_or(3, |p| p.size_class);
            stats.hits += 1;
            match tf_core::damage::hit(v, &imp, 1.0, attacker, source_pos, query, dt) {
                tf_core::damage::Outcome::Applied { damage, death, .. } => {
                    stats.damage += damage;
                    if death {
                        *state = NpcState::Dead;
                        stats.deaths += 1;
                    }
                }
                tf_core::damage::Outcome::Refused => stats.refused += 1,
                tf_core::damage::Outcome::Ignored => stats.ignored += 1,
            }
        }
        // Melee area passes (GENERAL SLAM, general-events.md 2.5): closest-point distance to the body
        // within (body radius + R); full DAMAGE, flyback away from the centre (the source point).
        for (impact_name, at, r) in areas {
            let half = m.profile.half_segment;
            let (a, b) = (centre - Vec3::Y * half, centre + Vec3::Y * half);
            let t = ((at - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
            let d = ((at - (a + (b - a) * t)).length() - radius).max(0.0);
            // Native area pass 0x507460: d = |closest point - centre| and a body counts only when 0.01 < d; the capsule's
            // closest point 0x628c50 returns the centre itself when it lies inside, so a centre inside the body misses
            // (actor-tick-order.md 4 item 3, run log 370).
            if tf_core::combat::area_reach(d, radius + half, r).is_none() {
                stats.missed += 1;
                continue;
            }
            *stats.by_impact.entry(impact_name.clone()).or_default() += 1;
            let imp = tf_core::damage::impact_id(&impact_name).and_then(|id| impacts.iter().find(|i| i.id == id).copied());
            let Some(imp) = imp else {
                stats.unknown_impacts.insert(impact_name);
                continue;
            };
            let query = match state {
                NpcState::Dead => tf_core::damage::Query::Refuse,
                NpcState::PickedUp => creature.picked.as_ref().map_or(tf_core::damage::Query::Refuse, |p| p.hit_query()),
                NpcState::Idle => tf_core::damage::state_query(&npc_query(&imp), v).0,
                NpcState::Recoil => recoil.as_mut().map_or(tf_core::damage::Query::React, |r| {
                    // Notify 0x410020 with the raw damage, then 0x453f20 [LAB: before the gates].
                    r.notify(imp.damage);
                    let active = preview.clip_name.eq_ignore_ascii_case(r.group);
                    match r.query_after_notify(u32::from(imp.kind), active).0 {
                        1 => tf_core::damage::Query::React,
                        3 => tf_core::damage::Query::PhysicsOnly,
                        _ => {
                            // Step 3: the lying AI gets up; melee kinds face the player within 7.5.
                            if r.ai_get_up(u32::from(imp.kind), active, false) && (*position - control.position).length_squared() < 56.25 {
                                let face = control.position - *position;
                                *getup_heading = Some(((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16);
                            }
                            tf_core::damage::Query::Refuse
                        }
                    }
                }),
            };
            let attacker = control.victim.as_ref().map_or(3, |p| p.size_class);
            stats.hits += 1;
            match tf_core::damage::hit(v, &imp, 1.0, attacker, at, query, dt) {
                tf_core::damage::Outcome::Applied { damage, death, .. } => {
                    stats.damage += damage;
                    if death {
                        *state = NpcState::Dead;
                        stats.deaths += 1;
                    }
                }
                tf_core::damage::Outcome::Refused => stats.refused += 1,
                tf_core::damage::Outcome::Ignored => stats.ignored += 1,
            }
        }
        // Projectile / explosion damage (0x506180 -> 0x505f60 -> 0x464e90): susceptibility x DAMAGE
        // with the impact's hit param and recoil type; attacker class = the player's [INFERRED].
        for (impact_name, sus, source) in shots {
            *stats.by_impact.entry(impact_name.clone()).or_default() += 1;
            let imp = tf_core::damage::impact_id(&impact_name).and_then(|id| impacts.iter().find(|i| i.id == id).copied());
            let Some(imp) = imp else {
                stats.unknown_impacts.insert(impact_name);
                continue;
            };
            let query = match state {
                NpcState::Dead => tf_core::damage::Query::Refuse,
                NpcState::PickedUp => creature.picked.as_ref().map_or(tf_core::damage::Query::Refuse, |p| p.hit_query()),
                NpcState::Idle => tf_core::damage::state_query(&npc_query(&imp), v).0,
                NpcState::Recoil => recoil.as_mut().map_or(tf_core::damage::Query::React, |r| {
                    // Notify 0x410020 with the raw damage, then 0x453f20 [LAB: before the gates].
                    r.notify(imp.damage);
                    let active = preview.clip_name.eq_ignore_ascii_case(r.group);
                    match r.query_after_notify(u32::from(imp.kind), active).0 {
                        1 => tf_core::damage::Query::React,
                        3 => tf_core::damage::Query::PhysicsOnly,
                        _ => {
                            // Step 3: the lying AI gets up; melee kinds face the player within 7.5.
                            if r.ai_get_up(u32::from(imp.kind), active, false) && (*position - control.position).length_squared() < 56.25 {
                                let face = control.position - *position;
                                *getup_heading = Some(((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16);
                            }
                            tf_core::damage::Query::Refuse
                        }
                    }
                }),
            };
            let attacker = control.victim.as_ref().map_or(3, |p| p.size_class);
            stats.projectile_hits += 1;
            match tf_core::damage::hit(v, &imp, sus, attacker, source, query, dt) {
                tf_core::damage::Outcome::Applied { damage, death, .. } => {
                    stats.damage += damage;
                    stats.projectile_damage += damage;
                    if death {
                        *state = NpcState::Dead;
                        stats.deaths += 1;
                    }
                }
                tf_core::damage::Outcome::Refused => stats.refused += 1,
                tf_core::damage::Outcome::Ignored => stats.ignored += 1,
            }
        }
        // The player's explosions' knock / recoil sweeps (0x438af0): hit query kind 2 on the previous
        // impact; a reaction pushes (0x404f80). The lab NPC is never the request owner.
        for k in control.knocks_out.clone() {
            if !k.reaches(*position, usize::MAX) {
                continue;
            }
            let imp = tf_core::damage::Impact { id: v.impact, kind: tf_core::damage::kind::PHYSICS_RECOIL, ..Default::default() };
            let query = match state {
                NpcState::Dead => tf_core::damage::Query::Refuse,
                NpcState::PickedUp => creature.picked.as_ref().map_or(tf_core::damage::Query::Refuse, |p| p.hit_query()),
                NpcState::Idle => tf_core::damage::state_query(&npc_query(&imp), v).0,
                NpcState::Recoil => recoil.as_mut().map_or(tf_core::damage::Query::React, |r| {
                    let active = preview.clip_name.eq_ignore_ascii_case(r.group);
                    match r.query_after_notify(u32::from(imp.kind), active).0 {
                        1 => tf_core::damage::Query::React,
                        3 => tf_core::damage::Query::PhysicsOnly,
                        _ => tf_core::damage::Query::Refuse,
                    }
                }),
            };
            if query == tf_core::damage::Query::React {
                tf_core::damage::physics_push(v, k.level(), dt);
                stats.knocks += 1;
            }
        }
        tf_core::damage::invulnerability_tick(v, dt);
        let airborne = !m.support.supported;
        let velocity_up = impact_velocity.get(&v.impact).copied();
        let reaction = tf_core::damage::schedule(v, *position, airborne, false, velocity_up, 1.0, recoil.as_ref().is_some_and(|r| r.group == "flybackrecover"), dt);
        if let Some(i) = reaction.and_then(|r| r.impulse) {
            m.velocity += i;
            m.body_velocity += i;
        }
        let mut anim = NpcAnim { source: &source, record: c, preview, error: None };
        if let (Some(r), true) = (reaction, matches!(state, NpcState::Idle | NpcState::Recoil)) {
            *stats.reactions.entry(r.group.unwrap_or("none").to_string()).or_default() += 1;
            if let Some(face) = r.face {
                *heading_units = ((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
            }
            if let Some(g) = r.group {
                let mut rc = tf_core::melee::Recoil::init(g);
                use tf_core::melee::Anim;
                anim.force(g);
                if g == "flybackinair" {
                    let facing = Quat::from_rotation_y(f32::from(*heading_units) * (std::f32::consts::TAU / 65536.0)) * Vec3::Z;
                    let kick = tf_core::melee::flyback_launch(facing, *flyback_up, *flyback_force, 1.0);
                    m.velocity += kick;
                    m.body_velocity += kick;
                    m.support.launch();
                    rc.min_flight = 0.35;
                }
                *recoil = Some(rc);
                *state = NpcState::Recoil;
            }
        }
        let mut lcg = rng.take().unwrap_or_else(|| tf_core::firing::Lcg::new(0));
        let ctx = tf_core::melee::Ctx { input: 0, stick: 0.0, dt, abilities: 0, player: false, holding: false, alternate, rng: &mut lcg };
        match state {
            NpcState::Idle => {
                use tf_core::melee::Anim;
                anim.request("idle");
            }
            NpcState::Recoil => {
                if let Some(r) = recoil.as_mut() {
                    let facts = tf_core::melee::FlybackFacts { grounded: m.support.supported, body_speed: m.body_velocity.length(), alive: v.health > 1.0, land_on_feet: *land_on_feet, into_recover: *into_recover, wall: None, flight_dir: Vec3::ZERO, clip_frame: 0.0, wall_interrupt_frame: 0.0, horizontal_speed: m.body_velocity.with_y(0.0).length(), health_positive: v.health > 0.0, no_air_death: false, ground_object: false, body_vy: m.body_velocity.y };
                    let mut step = r.tick_a(&ctx, &anim);
                    if step.next.is_none() {
                        step = if r.group.starts_with("flyback") { r.flyback_tick(&ctx, &mut anim, facts) } else { r.tick_b(&ctx, &mut anim) };
                    }
                    // flybackgetup snaps to the stored get-up heading every tick.
                    if let (Some(h), "flybackgetup") = (*getup_heading, r.group) {
                        *heading_units = h;
                    }
                    stats.groups.insert(r.group.to_string());
                    if step.next == Some(tf_core::melee::state::DEATH) {
                        // flybackhitfloor / flybackdie death (flyback-chain.md 2).
                        *state = NpcState::Dead;
                        *recoil = None;
                        v.dead = true;
                        stats.deaths += 1;
                    } else if step.next.is_some() {
                        *state = NpcState::Idle;
                        *recoil = None;
                    }
                }
            }
            NpcState::PickedUp => {
                // Picked up 2 (creature.rs, shared with the AI actors); the player is the only grabber.
                let view = super::creature::GrabberView::of(&control, &player_preview.clip_name);
                let cement = matches!(v.category, 24 | 25);
                match creature.tick(&mut anim, Some(&view), m.support.supported, m.body_velocity.length(), cement, dt) {
                    Some(out) => {
                        *heading_units = out.heading;
                        if let Some(d) = out.landing_damage {
                            // Thrown-creature landing decal 0x465f34: size 3.0 at the body point.
                            control.decal_requests.push((*position, 3.0));
                            // 0x4659a0 through the handler with the picked-up query (3 once landed).
                            let imp = super::creature::landing_impact(d);
                            if let tf_core::damage::Outcome::Applied { damage, death, .. } = tf_core::damage::hit(v, &imp, 1.0, 0, *position, tf_core::damage::Query::PhysicsOnly, dt) {
                                creature.stats.landing_applied += damage;
                                if death {
                                    *state = NpcState::Dead;
                                    stats.deaths += 1;
                                    creature.stats.landing_deaths += 1;
                                    creature.picked = None;
                                }
                            }
                        }
                        if out.exit && *state != NpcState::Dead {
                            *state = NpcState::Idle;
                        }
                    }
                    None => *state = NpcState::Idle,
                }
            }
            NpcState::Dead => {
                use tf_core::melee::Anim;
                if anim.has("death1") && !anim.active("death1") {
                    anim.request("death1");
                }
            }
        }
        *rng = Some(lcg);
        if let Some(e) = anim.error.take() {
            return Err(e);
        }
        if *state == NpcState::PickedUp {
            creature.stats.groups.insert(preview.clip_name.to_ascii_lowercase());
        }
        // Held: the body is the grabber's carry link, placed by its CARRYPOS attach (0x408040, creature.rs).
        creature.held = control.carried == Some(super::creature::Creature::Npc);
        if creature.held {
            if let Some(pose) = control.carry_pose {
                super::creature::hold(m, pose);
            }
        } else {
            if matches!(state, NpcState::Recoil) && recoil.as_ref().is_some_and(|r| !r.group.starts_with("flyback")) {
                m.velocity.x = 0.0;
                m.velocity.z = 0.0;
            }
            // The NPC's own world: the course and the neutral target (not its own body).
            let world = npc_world.get_or_insert_with(|| {
                let t = super::combat::Combat::default().target;
                super::course::world_with_target(t.center, t.radius)
            });
            // 0x4069c0's contact friction (tf_core::mover::contact_friction) before the step.
            if m.support.supported && extras.ground_normal.w != 0.0 {
                // With the outer gravity stage the solver adds (0x406a02), as in actor.rs (ROS-6).
                let g = if m.body_gravity { dt * tf_core::mover::OUTER_GRAVITY } else { 0.0 };
                let v = Vec3::new(m.velocity.x, m.velocity.y + g, m.velocity.z);
                let out = tf_core::mover::contact_friction(v, extras.ground_normal.truncate(), tf_core::mover::ACTOR_FRICTION);
                m.velocity = Vec3::new(out.x, out.y - g, out.z);
            }
            let mut log = tf_core::solver::Log::default();
            extras.edge_cache = super::props::edge_cache_load();
            let r = tf_core::solver::step_controller(m, extras, world, dt, Vec3::ZERO, &mut log);
            super::props::edge_cache_store(extras.edge_cache);
            r?;
            if m.support.supported && !matches!(state, NpcState::PickedUp) {
                m.velocity.x *= 0.8;
                m.velocity.z *= 0.8;
            }
        }
        *position = m.foot();
        advance_clip(preview, dt);
        stats.groups.insert(preview.clip_name.to_ascii_lowercase());
        Ok(())
    })();
    if let Err(e) = result {
        npc.error.get_or_insert(e);
    }
    // Creature grab commit and throw from the player's pickup state (creature.rs; actor-states.md 11.4 / 12.5).
    if control.creature_link == Some(super::creature::Creature::Npc) {
        control.creature_link = None;
        npc.state = NpcState::PickedUp;
        npc.recoil = None;
        let h = npc.heading_units;
        npc.creature.grab(h);
        control.carried = Some(super::creature::Creature::Npc);
    }
    if control.carried == Some(super::creature::Creature::Npc) && npc.state == NpcState::PickedUp && std::mem::take(&mut control.throw_release_due) {
        let mass = npc_mass(&lib, record);
        if let Some(mut m) = npc.mover {
            let v = super::creature::throw(&mut control, m.position, mass);
            npc.creature.launch(&mut m, v);
            npc.mover = Some(m);
        }
        npc.creature.held = false;
    }
    // The grabber-ignore pair with the thrower and the thrown bit / whoosh (creature.rs).
    let mut ignoring = false;
    if let Some(m) = npc.mover {
        let thrower = control.mover.filter(|_| control.enabled);
        let dt = time.delta_secs();
        ignoring = npc.creature.ignore_tick(&m, thrower.as_ref(), dt);
        let mut loops = std::mem::take(&mut control.loops_wanted);
        npc.creature.thrown_tick(&m, thrower.as_ref(), "npc-whoosh", &mut loops);
        control.loops_wanted = loops;
    }
    // Draw at the native placement (lab units x display scale).
    let scale = control.scale_factor();
    if let Some(root) = npc.preview.root {
        if let Ok(mut t) = transforms.get_mut(root) {
            t.translation = npc.position * scale;
            t.rotation = Quat::from_rotation_y(f32::from(npc.heading_units) * (std::f32::consts::TAU / 65536.0));
            t.scale = Vec3::splat(scale);
        }
    }
    // Actor bodies collide: the NPC's capsule is a dynamic candidate of the player's solver (COLL-1; hit
    // type 3). Not while it is carried (out of world collision).
    if let Some(m) = npc.mover {
        let want = (!npc.creature.held).then_some(m.position);
        // The player's world is rebuilt by actors::bodies from these spheres (one writer); the no-collide pair with
        // the thrower keeps the thrown body out of the player's solve while it lives.
        control.npc_dynamic = want.filter(|_| !ignoring).map(|_| tf_core::solver::DynamicShape::character(&m));
        control.npc_shape = want.map(|c| (c, m.profile.radius + m.profile.half_segment));
        control.npc_capsule_radius = Some(m.profile.radius);
    }
    control.npc_candidate = (npc.lying() && npc.record.is_some()).then_some(npc.centre());
    control.npc_body = npc.record.map(|_| (npc.centre(), !npc.lying() && !matches!(npc.state, NpcState::Dead | NpcState::PickedUp)));
}

fn npc_mass(lib: &Library, record: usize) -> f32 {
    lib.catalog.characters[record].tuning.get("MASS").and_then(|v| v.first()).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(750.0)
}

pub fn publish(npc: Res<Npc>, alpha: Res<super::tick::RenderAlpha>, mut globals: Query<&mut GlobalTransform>, mut visibility: Query<&mut Visibility>) {
    if npc.record.is_some() {
        publish_model(&npc.preview, alpha.value, &mut globals, &mut visibility);
    }
}
