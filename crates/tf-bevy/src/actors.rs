//! Further actors (AI robots) running the player's own actor pipeline. Natively the player and every AI
//! robot run the same actor states; only the input source differs (research/notes/multi-actor-plan.md).
//! Each AI actor owns a full set of the per-actor resources (Control, Preview, Attachments, Combat,
//! Shooting), its character selection and its own key pad; `run` swaps them into the world, runs the
//! `ActorPipeline` schedule (the same systems the player runs in Update) and swaps them back, so the
//! controller code is shared unchanged. `publish` does the same for the PostUpdate joint publish.
//!
//! LAB: the AI input source is not the native brain yet (combat.scp via tf_core::scp comes next); for
//! now `TF_AI_ACTOR=<character>` spawns one idle actor and `TF_AI_ACTOR_WALK=<frames>` pushes its stick
//! toward +X for that many frames (pipeline check).
use super::Library;
use super::actor::Control;
use super::attachments::Attachments;
use super::character::Preview;
use super::combat::Combat;
use super::shooting::Shooting;
use super::sides::{self, Foe, Leader, Will};
use bevy::ecs::schedule::ScheduleLabel;
use bevy::prelude::*;

#[derive(ScheduleLabel, Debug, Clone, PartialEq, Eq, Hash)]
pub struct ActorPipeline;

#[derive(ScheduleLabel, Debug, Clone, PartialEq, Eq, Hash)]
pub struct ActorPublish;

pub struct AiActor {
    /// Character name (as requested).
    pub name: String,
    /// Index into `Library::candidates` (the actor's own `lib.selected`).
    pub selection: usize,
    pub control: Control,
    pub preview: Preview,
    pub attachments: Attachments,
    pub combat: Combat,
    pub shooting: Shooting,
    pub pad: ButtonInput<KeyCode>,
    pub frame: u32,
    pub spawn: Vec3,
    /// The brain: the script runner and the host-side mind; keys it held last tick.
    pub brain: Option<(tf_core::scp::Runner, super::brain::Mind)>,
    pub held: Vec<KeyCode>,
    pub last_hits: u32,
    /// Attacker id (1.. ; 0 is the player) and hit counters.
    pub index: usize,
    pub hits_taken: u32,
    pub hits_dealt: u32,
    pub shots_landed: u32,
    /// LAB scripted combo: (plan hits, progress), executed with the melee planner's press rules.
    pub combo: Option<(u8, u8)>,
    /// Combos executed (plan hits) and presses sent.
    pub combos_done: Vec<u8>,
    /// The LAB starting-health override has been applied.
    pub energy_applied: bool,
    /// A host game's side, orders and choice of opponent for it (sides.rs).
    pub will: Will,
    /// Taken out by the host ([`remove_at`]): the slot keeps its index and waits for the next [`spawn_at`].
    pub removed: bool,
}

#[derive(Resource, Default)]
pub struct AiActors {
    pub actors: Vec<AiActor>,
    pub requested: Option<String>,
    pub spawned: bool,
    pub error: Option<String>,
    /// LAB stick push (frames) for the pipeline check.
    pub walk_frames: u32,
    /// Round-robin service cursor (0x44e300) and the stuck probes it ran.
    pub scan_cursor: usize,
    pub stuck_probes: u32,
    /// The shipped script set (scripts\script.txt) and the shared LCG of the AI rolls.
    pub scripts: Option<std::sync::Arc<tf_core::scp::Library>>,
    pub rng: Option<tf_core::firing::Lcg>,
    /// Run the combat.scp brain (default when no LAB walk / punch knob is set).
    pub brain: bool,
    /// LAB spawn point (TF_AI_ACTOR_SPAWN=x,z) and attack interval (TF_AI_ACTOR_PUNCH=frames: face the
    /// player and press attack every N frames).
    pub spawn_at: Option<Vec3>,
    /// The brain script of new AI actors (default combat.scp; TF_AI_SCRIPT or a scenario names another).
    pub script: Option<String>,
    pub punch_every: u32,
    /// LAB scripted combos (actor list index, actor frame, plan hits): the melee planner execution
    /// (brain.rs run_plan, fight-live.md) without the brain's choice, so a scenario can replay a live combo.
    pub combos: Vec<(usize, u32, u8)>,
    /// Approach tokens per target `[0x7707bc]` (default 2; missions: `#SetMaxApproachers=N`, handler
    /// 0x4d7947).
    pub max_approachers: usize,
    /// Spawn points per actor (overrides spawn_at + 6 x k when set; lab space).
    pub spawn_points: Vec<Vec3>,
    /// A CreatureBombingRun for the first AI actor: (level, native point placed at the lab origin, module
    /// settings); its splines come from levels\<level>\spline.dat (bombing-run.md 5).
    pub bombing_request: Option<(String, Vec3, BombingSettings)>,
    /// Level path network to load from the install: (path, network name, native point placed at the
    /// lab origin). Loaded once into lab space (z mirrored about the anchor, y relative to it).
    pub network_request: Option<(String, String, Vec3)>,
    pub network: Option<std::sync::Arc<tf_formats::ai2::Network>>,
    /// All networks of the level's .ai2 in their native frame about the anchor, with the portal groups
    /// (tf_core::nav::follow_set works there), and the player's nav block on them: activated like every actor
    /// (0x445ed4) and relocated every tick with budget 255 before the AI (0x46e8c0 -> 0x463f40, player first).
    pub native_set: Option<std::sync::Arc<tf_core::nav::NetSet>>,
    pub player_nav: Option<tf_core::nav::NavState>,
    /// LAB starting-health override for new AI actors (a scenario's, like the lab NPC's TF_NPC_ENERGY): strong
    /// hitters kill the native ENERGY before a flyback lays the actor down. Reported in the dump.
    pub energy: Option<f32>,
}

/// The SendToModule words of a CreatureBombingRun (auto6chap1.scp CreateBR).
#[derive(Debug, Clone)]
pub struct BombingSettings {
    pub splines: Vec<String>,
    pub runs: i32,
    pub speed_min: f32,
    pub speed_max: f32,
    pub use_first: bool,
    pub melee_script: String,
}

impl AiActors {
    pub fn from_env() -> Self {
        Self {
            requested: std::env::var("TF_AI_ACTOR").ok().filter(|v| !v.is_empty()),
            walk_frames: std::env::var("TF_AI_ACTOR_WALK").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
            spawn_at: std::env::var("TF_AI_ACTOR_SPAWN").ok().and_then(|v| {
                let p: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                (p.len() == 2).then(|| Vec3::new(p[0], 0.0, p[1]))
            }),
            punch_every: std::env::var("TF_AI_ACTOR_PUNCH").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
            max_approachers: 2,
            spawn_points: Vec::new(),
            network_request: None,
            network: None,
            native_set: None,
            brain: std::env::var("TF_AI_ACTOR_WALK").is_err() && std::env::var("TF_AI_ACTOR_PUNCH").is_err(),
            ..default()
        }
    }

    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({
            "requested": self.requested, "error": self.error, "stuck_probes": self.stuck_probes,
            "actors": self.actors.iter().map(|a| serde_json::json!({
                "name": a.name, "frame": a.frame, "enabled": a.control.enabled, "phase": a.control.phase,
                "position": a.control.position.to_array(), "clip": a.preview.clip_name,
                "model_error": a.preview.error, "animation_error": a.preview.animation_error,
                "status": a.control.status, "spawn": a.spawn.to_array(),
                "hits_taken": a.hits_taken, "hits_dealt": a.hits_dealt, "shots_landed": a.shots_landed, "shots": a.shooting.stats.shots, "shot_refusals": a.shooting.stats.refused, "explosions": a.shooting.stats.explosions, "creature_damage": a.shooting.stats.creature_damage_total, "recent_explosions": a.shooting.stats.recent_explosions, "player_shape": a.control.npc_shape.map(|(c, r)| (c.to_array(), r)), "special_shots": a.shooting.stats.special_shots,
                "brain_state": a.brain.as_ref().zip(self.scripts.as_ref()).and_then(|((r, _), lib)| r.state_name(lib).map(String::from)),
                "brain_entered": a.brain.as_ref().map(|(r, _)| r.entered.iter().rev().take(24).rev().cloned().collect::<Vec<_>>()),
                "brain_actions": a.brain.as_ref().map(|(_, m)| m.actions.clone()),
                "brain_lab_paths": a.brain.as_ref().map(|(_, m)| m.lab_paths.clone()),
                "aggression": a.brain.as_ref().map(|(_, m)| m.memory.script_aggression()),
                "dynamic_hits": a.control.solver_stats.dynamic_hits, "stuck_time": a.control.stuck_time, "stuck_max": a.control.stuck_max, "nav": a.brain.as_ref().map(|(_, m)| if m.nav_none { "none (native no .ai2)" } else if m.native.is_some() { "native follower 0x545410 across the level's networks (LAB bands ignored)" } else { "LAB open corridor" }), "nav_follow": a.brain.as_ref().map(|(_, m)| serde_json::json!({"net": m.nav.net, "link": m.nav.link, "side": m.nav.side, "t": m.nav.t, "on_link": m.nav.on_link, "target": m.nav.target, "flags": m.nav.flags, "gates": m.nav.gates.map(|g| g.map(|v| v.to_array()))})),
                "nav_link": a.brain.as_ref().and_then(|(_, m)| m.nav_link), "on_path": a.brain.as_ref().map(|(_, m)| m.on_path), "jink_point": a.brain.as_ref().and_then(|(_, m)| m.jink_point_dump()),
                "charge": a.brain.as_ref().and_then(|(_, m)| m.charge_dump()), "special": a.control.special.as_ref().map(|s| s.name()),
                "flame_aim": a.control.special.as_ref().filter(|s| matches!(s.name(), "flame" | "megatron_flame")).map(|_| serde_json::json!({
                    "heading": a.control.heading_units, "target": a.control.target_heading_units,
                    "pitch": a.control.aim_pitch_units, "face": a.control.face_target.map(|p| p.to_array()),
                })),
                "boss_phase": a.control.victim.as_ref().map(|v| v.boss.phase),
                "health": a.control.victim.as_ref().map(|v| v.health), "lab_energy_override": self.energy,
                "lying": a.control.lying(), "picked_sub": a.control.creature.picked.as_ref().map(|p| p.sub), "creature": a.control.creature.stats.dump(),
                "picked_inputs_ignored": a.control.picked_inputs_ignored, "picked_reactions_dropped": a.control.picked_reactions_dropped, "reactions": a.control.damage_stats.reactions, "damage_stats": {"hits": a.control.damage_stats.hits, "applied": a.control.damage_stats.applied, "refused": a.control.damage_stats.refused, "ignored": a.control.damage_stats.ignored, "damage": a.control.damage_stats.damage, "last": a.control.damage_stats.last},
            })).collect::<Vec<_>>(),
            "scope": "LAB: AI actors use the player actor pipeline with script or scenario inputs",
        })
    }
}

/// Swap one actor's resources with the world's (the same call swaps them back).
fn swap(world: &mut World, a: &mut AiActor) {
    std::mem::swap(&mut *world.resource_mut::<Control>(), &mut a.control);
    std::mem::swap(&mut *world.resource_mut::<Preview>(), &mut a.preview);
    std::mem::swap(&mut *world.resource_mut::<Attachments>(), &mut a.attachments);
    std::mem::swap(&mut *world.resource_mut::<Combat>(), &mut a.combat);
    std::mem::swap(&mut *world.resource_mut::<Shooting>(), &mut a.shooting);
    std::mem::swap(&mut *world.resource_mut::<ButtonInput<KeyCode>>(), &mut a.pad);
    std::mem::swap(&mut world.resource_mut::<Library>().selected, &mut a.selection);
}

fn spawn(world: &mut World, ai: &mut AiActors) {
    let Some(names) = ai.requested.clone().filter(|_| !ai.spawned) else { return };
    ai.spawned = true;
    // A comma list spawns several; each later one 6 units to the side of the first.
    for (k, name) in names.split(',').map(str::trim).filter(|n| !n.is_empty()).enumerate() {
        spawn_one(world, ai, name.to_string(), Vec3::new(6.0 * k as f32, 0.0, 0.0));
    }
}

/// Adds one AI actor at a foot point, now (host games; the lab lists its actors in `requested`).
pub fn spawn_at(world: &mut World, name: &str, at: Vec3) -> Result<usize, String> {
    let mut ai = std::mem::take(&mut *world.resource_mut::<AiActors>());
    let (count, before) = (ai.actors.len(), ai.spawn_points.clone());
    ai.spawn_points.resize(count, Vec3::ZERO);
    ai.spawn_points.push(at);
    let earlier = ai.error.take();
    spawn_one(world, &mut ai, name.to_string(), Vec3::ZERO);
    ai.spawn_points = before;
    let failed = ai.error.take();
    ai.error = earlier;
    let mut slot = count;
    if failed.is_none() {
        if let Some(free) = ai.actors.iter().position(|a| a.removed) {
            // The new actor takes a freed slot with that slot's identity.
            let mut a = ai.actors.pop().expect("the actor just spawned");
            a.index = free + 1;
            a.control.actor_index = free + 1;
            ai.actors[free] = a;
            slot = free;
        }
        world.resource_mut::<Control>().hit_histories.remove(&(slot + 1));
    }
    *world.resource_mut::<AiActors>() = ai;
    failed.map_or(Ok(slot), Err)
}

/// Takes an AI actor out of the world with everything drawn for it. False: no such actor.
pub fn remove_at(world: &mut World, index: usize) -> bool {
    let mut ai = std::mem::take(&mut *world.resource_mut::<AiActors>());
    let found = ai.actors.get_mut(index).filter(|a| !a.removed);
    let removed = found.is_some();
    if let Some(a) = found {
        let models = std::iter::once(&mut a.preview).chain(a.attachments.parts.iter_mut().map(|p| &mut p.preview));
        let roots: Vec<Entity> = models.filter_map(|p| p.root.take()).chain(a.control.shield_drawn.root.take()).collect();
        for root in roots {
            if let Ok(e) = world.get_entity_mut(root) {
                e.despawn();
            }
        }
        let mut control = Control::default();
        control.ai = true;
        control.actor_index = a.index;
        // Out of every avoidance and distance test.
        control.position = Vec3::new(0.0, -1.0e5, 0.0);
        a.control = control;
        a.preview = Preview::default();
        a.attachments = Attachments::default();
        a.combat = Combat::default();
        a.brain = None;
        a.combo = None;
        a.held.clear();
        a.will = Will::default();
        a.pad = ButtonInput::default();
        a.removed = true;
    }
    if removed {
        // Its index can go to another one, which nobody has been set on.
        for a in ai.actors.iter_mut().filter(|a| a.will.choice == sides::Choice::Host(Foe::Ai(index))) {
            a.will.choice = sides::Choice::Nearest;
        }
    }
    *world.resource_mut::<AiActors>() = ai;
    removed
}

fn spawn_one(world: &mut World, ai: &mut AiActors, name: String, offset: Vec3) {
    let lib = world.resource::<Library>();
    let found = lib.candidates.iter().position(|i| lib.catalog.characters[*i].name.eq_ignore_ascii_case(&name));
    let Some(selection) = found else {
        ai.error = Some(format!("TF_AI_ACTOR {name}: no such character"));
        return;
    };
    let mut control = Control::default();
    control.ai = true;
    control.rules = world.resource::<Control>().rules;
    control.actor_index = ai.actors.len() + 1;
    ai.actors.push(AiActor {
        name,
        selection,
        control,
        preview: Preview::default(),
        attachments: Attachments::default(),
        combat: Combat::default(),
        shooting: Shooting::default(),
        pad: ButtonInput::default(),
        frame: 0,
        spawn: ai.spawn_points.get(ai.actors.len()).copied().unwrap_or(ai.spawn_at.unwrap_or(Vec3::new(12.0, 0.0, 10.0)) + offset),
        index: ai.actors.len() + 1,
        brain: None,
        held: Vec::new(),
        last_hits: 0,
        hits_taken: 0,
        hits_dealt: 0,
        shots_landed: 0,
        combo: None,
        combos_done: Vec::new(),
        energy_applied: false,
        will: Will::default(),
        removed: false,
    });
}

/// Attack spheres / area passes of one actor tested against another actor's capsule (centre +-
/// half segment, the lab NPC's test): hits go to the victim's incoming queue, one per attacker serial.
/// Lands the attacks on `victim`; returns the hit count and the serials accepted as fresh contacts
/// (the attacker's hit sounds).
fn deliver(attacks: &[(String, Vec3, f32, u16, Vec3)], areas: &[(String, Vec3, f32)], attacker: usize, class: u8, victim: &mut Control) -> (u32, Vec<(u16, Vec3)>) {
    let mut fresh = Vec::new();
    let Some(m) = victim.mover else { return (0, fresh) };
    if !victim.enabled {
        return (0, fresh);
    }
    let (c, r, half) = (m.position, m.profile.radius, m.profile.half_segment);
    let (a, b) = (c - Vec3::Y * half, c + Vec3::Y * half);
    let gap = |at: Vec3| {
        let t = ((at - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
        (at - (a + (b - a) * t)).length()
    };
    let mut landed = 0;
    for (impact, at, radius, serial, source) in attacks {
        if gap(*at) > radius + r {
            continue;
        }
        let history = victim.hit_histories.entry(attacker).or_default();
        if !history.record_accepted(*serial) {
            continue;
        }
        victim.incoming.push((impact.clone(), *source, class));
        fresh.push((*serial, *at));
        landed += 1;
    }
    for (impact, at, radius) in areas {
        let d = (gap(*at) - r).max(0.0);
        // Native area pass 0x507460: d = |closest point - centre| and a body counts only when 0.01 < d; the capsule's
        // closest point 0x628c50 returns the centre itself when it lies inside, so a centre inside the body misses
        // (actor-tick-order.md 4 item 3, run log 370).
        if tf_core::combat::area_reach(d, r + half, *radius).is_some() {
            victim.incoming.push((impact.clone(), *at, class));
            landed += 1;
        }
    }
    (landed, fresh)
}

/// An actor's body as a dynamic candidate for the other characters' solvers (COLL-1: the C+0xa4 broadphase
/// pairs; hit type 3). None while disabled, in vehicle form (the vehicle body is not a character capsule) or carried
/// as a creature (the body leaves world collision at the grab, 0x622530, until the release).
fn capsule(c: &Control) -> Option<tf_core::solver::DynamicShape> {
    c.mover.filter(|_| c.enabled && c.phase != "vehicle" && !c.creature.held).map(|m| tf_core::solver::DynamicShape::character(&m))
}

/// An actor as the shots of the others meet it.
fn shot_body(a: &AiActor) -> Option<(u32, Vec3, f32)> {
    let c = &a.control;
    let m = c.mover.filter(|_| !a.removed && c.enabled && !c.creature.held)?;
    let (at, r) = if c.phase != "vehicle" {
        (m.position, m.profile.radius + m.profile.half_segment)
    } else if let Some(sim) = &c.car {
        (super::driving::mirror(Vec3::new(sim.car.root[12], sim.car.root[13], sim.car.root[14])), tf_core::visibility::ground_radius(sim.car.half_extents))
    } else {
        (c.position, 5.0)
    };
    Some((sides::ACTOR_BASE + a.index as u32, at, r))
}

/// Rebuild an actor's solver world when its sphere set changed (count, or a sphere moved > 0.25).
fn rebuild(c: &mut Control, spheres: Vec<(Vec3, f32)>) {
    let changed = spheres.len() != c.world_spheres.len()
        || spheres.iter().zip(&c.world_spheres).any(|(a, b)| (a.0 - b.0).length() > 0.25 || (a.1 - b.1).abs() > 1e-3);
    if changed || c.world.is_none() {
        c.world = Some(super::course::world_with_spheres(&spheres));
        c.world_spheres = spheres;
    }
}

/// Update (before the player's pipeline uses it next tick): every actor's world = course + the lab
/// target sphere (LAB prop stand-in), and its dynamic candidates = every other character's capsule (the lab
/// NPC, AI actors, the player) from their previous-tick bodies.
pub fn bodies(world: &mut World) {
    let target = {
        let t = &world.resource::<Combat>().target;
        (t.center, t.radius)
    };
    let mut ai = std::mem::take(&mut *world.resource_mut::<AiActors>());
    // Melee homing candidates (type 6, opposite team, health > 1): the player homes onto AI actors and
    // the lab NPC, an AI actor onto the player.
    let alive = |c: &Control| c.enabled && c.victim.as_ref().is_none_or(|v| !v.dead && v.health > 1.0);
    let point = |c: &Control| c.body_centre();
    let npc_point = {
        let npc = world.resource::<super::npc::Npc>();
        npc.victim.as_ref().filter(|v| !v.dead && v.health > 1.0).map(|_| npc.centre())
    };
    {
        let mut c: Vec<Vec3> = ai.actors.iter().filter(|a| alive(&a.control) && sides::hurts_player(&a.will)).map(|a| point(&a.control)).collect();
        c.extend(npc_point);
        c.extend(world.resource::<super::host::Host>().targets.iter().filter(|t| t.lockable).map(|t| t.position));
        world.resource_mut::<Control>().melee_candidates = c;
    }
    let player_point = {
        let p = world.resource::<Control>();
        alive(&p).then(|| point(&p))
    };
    let player_feet = {
        let p = world.resource::<Control>();
        p.enabled.then_some(p.position)
    };
    for i in 0..ai.actors.len() {
        // Its opponent's body: the player's unless a host game has put it on another (sides.rs).
        let (target, feet) = match ai.actors[i].will.foe {
            Foe::Player => (player_point, player_feet),
            Foe::Ai(j) => ai.actors.get(j).map_or((None, None), |b| (alive(&b.control).then(|| point(&b.control)), b.control.enabled.then_some(b.control.position))),
            Foe::Host(id) => world.resource::<super::host::Host>().targets.iter().find(|t| t.id == id).map_or((None, None), |t| (Some(t.position), Some(t.position - Vec3::Y * t.half_height))),
            Foe::Nobody => (None, None),
        };
        let a = &mut ai.actors[i];
        a.control.melee_candidates = target.into_iter().collect();
        a.control.player_feet = feet;
        a.control.friend = !sides::hurts_player(&a.will);
    }
    // Every free prop body is a candidate of every character solve, asleep and frozen ones included (0x620060;
    // player group 1 and AI group 2 both collide with props, group 3) (COLL-1).
    let prop_shapes = super::props::candidate_shapes(&world.resource::<super::props::Props>());
    // 0x623d40: a solve skips bodies in the no-collide set with its own capsule (the grabber-ignore link).
    let (ignored_player, ignored_ai): (Vec<u32>, Vec<Vec<u32>>) = {
        let props = world.resource::<super::props::Props>();
        (super::props::ignored_by(&props, 0), (0..ai.actors.len()).map(|i| super::props::ignored_by(&props, 10 + i as u32)).collect())
    };
    {
        let solid: Vec<_> = world.resource::<super::host::Host>().targets.iter().filter(|t| t.solid).map(|t| t.shape()).collect();
        let mut player = world.resource_mut::<Control>();
        // Creature pickup targets: the lying AI actors (creature.rs; the player is the only grabber).
        player.ai_creature_candidates = ai.actors.iter().filter(|a| a.control.lying() && !a.control.friend).map(|a| (a.index, a.control.body_centre())).collect();
        let mut shapes: Vec<_> = player.npc_dynamic.into_iter().collect();
        // A thrown creature and its thrower form a no-collide pair while the grabber-ignore link lives (0x44d2b0).
        shapes.extend(ai.actors.iter().filter(|a| a.control.creature.ignore.is_none()).filter_map(|a| capsule(&a.control)));
        shapes.extend(prop_shapes.iter().copied().filter(|s| !s.body.is_some_and(|b| ignored_player.contains(&b))));
        shapes.extend(solid);
        player.dynamic_shapes = shapes;
        player.shot_bodies = ai.actors.iter().filter(|a| !a.control.friend).filter_map(shot_body).collect();
        rebuild(&mut player, vec![target]);
    }
    let shot: Vec<Vec<(u32, Vec3, f32)>> =
        (0..ai.actors.len()).map(|i| (0..ai.actors.len()).filter(|j| sides::hostile(&ai.actors, i, *j)).filter_map(|j| shot_body(&ai.actors[j])).collect()).collect();
    let player_body = capsule(&world.resource::<Control>());
    let others: Vec<Option<tf_core::solver::DynamicShape>> = ai.actors.iter().map(|a| capsule(&a.control)).collect();
    // The player's body as the AI's shot target (centre, bounding radius) for its shooting host.
    let player_shape = world.resource::<Control>().mover.filter(|_| world.resource::<Control>().enabled).map(|m| (m.position, m.profile.radius + m.profile.half_segment));
    let player_body_r = crate::brain::Opponent::of(&world.resource::<Control>()).filter(|o| o.alive).map(|o| (o.position, o.radius));
    let foes: Vec<Option<(Vec3, f32)>> = ai.actors.iter().map(|a| super::brain::Opponent::of(&a.control).filter(|o| o.alive).map(|o| (o.position, o.radius))).collect();
    let targets: Vec<_> = world.resource::<super::host::Host>().targets.clone();
    for ((i, a), shot) in ai.actors.iter_mut().enumerate().zip(shot) {
        // AI worlds: no lab target sphere (it belongs to the player's lab); the player and the others are
        // dynamic candidates.
        // The grabber (the player) is skipped while the victim is held or its no-collide pair lives.
        let paired = a.control.creature.held || a.control.creature.ignore.is_some();
        let mut shapes: Vec<_> = player_body.filter(|_| !paired).into_iter().collect();
        a.control.npc_shape = player_shape.filter(|_| !a.control.friend);
        a.control.shot_bodies = shot;
        a.control.player_body = match a.will.foe {
            Foe::Player => player_body_r,
            Foe::Ai(j) => foes.get(j).copied().flatten(),
            Foe::Host(id) => targets.iter().find(|t| t.id == id).map(|t| (t.position - Vec3::Y * t.half_height, t.radius)),
            Foe::Nobody => None,
        };
        shapes.extend(targets.iter().filter(|t| t.solid).map(|t| t.shape()));
        for (j, o) in others.iter().enumerate() {
            if i != j {
                shapes.extend(*o);
            }
        }
        shapes.extend(prop_shapes.iter().copied().filter(|s| !s.body.is_some_and(|b| ignored_ai[i].contains(&b))));
        a.control.dynamic_shapes = shapes;
        rebuild(&mut a.control, Vec::new());
    }
    *world.resource_mut::<AiActors>() = ai;
}

/// One brain tick before the actor's pipeline: memory update, script tick, outputs to pad and stick.
fn think(world: &mut World, a: &mut AiActor, scripts: Option<&std::sync::Arc<tf_core::scp::Library>>, rng: Option<&mut tf_core::firing::Lcg>, script: Option<&str>, leader: Leader, opp: Option<super::brain::Opponent>) {
    let (Some(lib), Some(rng)) = (scripts, rng) else { return };
    let dt = world.resource::<Time>().delta_secs();
    if a.brain.is_none() {
        // The brain script: combat.scp (TF_AI_SCRIPT names another, e.g. AttackVeh / Vehicle).
        let name = script.map(str::to_string).or_else(|| std::env::var("TF_AI_SCRIPT").ok().filter(|v| !v.is_empty())).unwrap_or_else(|| "Combat".into());
        let Some(combat) = lib.find(&name, false, true, true) else { return };
        let mut mind = super::brain::Mind::default();
        mind.awake = true;
        mind.category = tf_core::ai::category(&a.name);
        // Origin A+0x2b0 / heading A+0x5ec: the (re)activation spawn point and heading.
        mind.origin = Some((a.control.position, a.control.heading));
        // TF_NAV=none: the native no-.ai2 semantics; default: the LAB open corridor.
        mind.nav_none = std::env::var("TF_NAV").is_ok_and(|v| v.eq_ignore_ascii_case("none"));
        a.brain = Some((tf_core::scp::Runner::assign(lib, combat, None), mind));
    }
    let (runner, mind) = a.brain.as_mut().expect("brain");
    mind.time += dt;
    mind.out = default();
    // Perception 0x464430 (ai-perception.md): full-sphere view cone (def+4 = -1) with RequiresLOS, so
    // the opponent is noticed on line of sight at any distance and forgotten beyond VIEWDISTANCE or
    // after 10 s without sight. LOS: a level-geometry segment between eye heights (LAB: per tick; the
    // native precomputed matrix refreshes 2 rays per frame).
    let los = opp.is_some_and(|o| o.alive && line_of_sight(a.control.mover, &a.control, o));
    if let Some(o) = opp.filter(|o| o.alive) {
        let far = (o.position - a.control.position).length() > a.control.view_distance;
        if mind.known {
            mind.unseen = if los { 0.0 } else { mind.unseen + dt };
            if far || mind.unseen > 10.0 {
                mind.known = false;
            }
        } else if los {
            mind.known = true;
            mind.unseen = 0.0;
        }
    } else {
        mind.known = false;
    }
    // One of the host's knows whom it fights without having seen him first.
    if (a.will.ally || matches!(a.will.choice, sides::Choice::Host(_))) && opp.is_some_and(|o| o.alive) {
        mind.known = true;
        mind.unseen = 0.0;
    }
    mind.los = los;
    mind.los_time = if los && mind.known { mind.los_time + dt } else { 0.0 };
    let own_heavy = a.control.recoil.as_ref().is_some_and(|r| r.group.starts_with("flyback"));
    let countering = a.control.phase == "counter";
    mind.memory.update(dt, own_heavy, opp.is_some_and(|o| o.heavy_recoil), countering);
    if let (Some(o), Some(m)) = (opp, a.control.mover) {
        let touching = (o.centre - m.position).with_y(0.0).length() < o.radius + m.profile.radius + 0.1;
        mind.overlap = if touching { mind.overlap + dt } else { 0.0 };
    }
    // DroneMig: the special phase A+0x7c0 lives with the damage filter (Victim.mig_phase).
    let mig = matches!(mind.category, 22 | 23);
    if mig {
        mind.phase = a.control.victim.as_ref().map_or(1, |v| v.mig_phase);
    }
    // Boss phases (boss-filters.md): 7 / 8 / 16 integer phases, the window bosses' open bit.
    let boss_phase = matches!(mind.category, 7 | 8 | 16);
    if let Some(v) = a.control.victim.as_ref() {
        if boss_phase {
            mind.phase = v.boss.phase;
        } else if matches!(mind.category, 3 | 4 | 11 | 28..=31) {
            mind.phase = i32::from(v.boss.win.open);
        }
    }
    mind.charge_restart = false;
    if mind.nav_none {
        // TimeOffPath E+0x1fc: off any link every locomotion tick.
        mind.time_off_path += dt;
    }
    if let Some(out) = sides::march(&mut a.will, &a.control, leader, opp, dt) {
        mind.out = out;
        mind.clear_pulses();
        apply(a, dt);
        return;
    }
    {
        let mut ctx = super::brain::Ctx { mind, me: &a.control, opp };
        runner.tick(lib, &mut ctx, rng, dt);
    }
    // 0x4727e0 (frame step 6): the stuck probe bits are one-frame pulses.
    mind.clear_pulses();
    if mig {
        let phase = mind.phase;
        if let Some(v) = a.control.victim.as_mut() {
            v.mig_phase = phase;
        }
    }
    // Script writes (SetSpecialPhase for 16) and the charge flag word go back to the actor.
    a.control.charge_delay = mind.charge_delay;
    if let Some(v) = a.control.victim.as_mut() {
        if mind.category == 16 {
            v.boss.phase = mind.phase;
        }
        if mind.charge_restart {
            v.boss.aux &= !2;
        }
    }
    apply(a, dt);
}

/// Level-geometry line of sight between the two eyes (0.75 of the body height above the foot).
fn line_of_sight(mover: Option<tf_core::mover::Controller>, me: &Control, o: super::brain::Opponent) -> bool {
    let course = course();
    // Without a controller the body point falls back to the control position (no native counterpart).
    let a = mover.map_or(me.position + Vec3::Y * 3.0, |m| eye_point(&m));
    let b = o.eye;
    let d = b - a;
    let len = d.length();
    if len < 1e-4 {
        return true;
    }
    let dir = d / len;
    !course
        .query(a.min(b) - Vec3::splat(0.01), a.max(b) + Vec3::splat(0.01))
        .into_iter()
        .any(|i| super::shooting::ray_triangle(a, dir, &course.triangles[i].vertices).is_some_and(|(t, _)| t < len))
}

/// LOS eye point of an actor (sense matrix 0x46b9b0 step 2, ai-perception.md 4): the body point 0x445460, which
/// is the capsule centre `A+0x920` for a robot (live 2026-10-19), plus (0, 0.75 x `A+0xa04`, 0). `A+0xa00..0xa08`
/// are the controller half extents (r, h/2 + margin, r) from resize 0x416b80, so `A+0xa04` = the profile's
/// centre offset.
pub fn eye_point(m: &tf_core::mover::Controller) -> Vec3 {
    m.position + Vec3::Y * (0.75 * m.profile.center_offset)
}

/// The lab course geometry the AI rays test (the AI worlds carry no lab target sphere).
pub fn course_world() -> super::host::SharedWorld {
    course()
}

fn course() -> super::host::SharedWorld {
    if let Some(w) = super::level::lab_world() {
        return w;
    }
    static COURSE: std::sync::OnceLock<super::host::SharedWorld> = std::sync::OnceLock::new();
    COURSE.get_or_init(|| super::course::world().into()).clone()
}

/// World ray 0x4fdcd0 (flags 9) stand-in: does a ray of `len` from `origin` along unit `dir` hit the
/// level geometry?
pub fn course_ray(origin: Vec3, dir: Vec3, len: f32) -> bool {
    let course = course();
    let end = origin + dir * len;
    course
        .query(origin.min(end) - Vec3::splat(0.01), origin.max(end) + Vec3::splat(0.01))
        .into_iter()
        .any(|i| super::shooting::ray_triangle(origin, dir, &course.triangles[i].vertices).is_some_and(|(t, _)| t < len))
}

/// Distance along a ray to the level geometry, if any within `len`.
/// The nearest course hit within `len` along `dir`: (distance, normal facing the ray).
pub fn course_ray_hit(origin: Vec3, dir: Vec3, len: f32) -> Option<(f32, Vec3)> {
    let course = course();
    let end = origin + dir * len;
    course
        .query(origin.min(end) - Vec3::splat(0.01), origin.max(end) + Vec3::splat(0.01))
        .into_iter()
        .filter_map(|i| super::shooting::ray_triangle(origin, dir, &course.triangles[i].vertices).filter(|(t, _)| *t < len))
        .min_by(|a, b| a.0.total_cmp(&b.0))
}

pub fn course_ray_distance(origin: Vec3, dir: Vec3, len: f32) -> Option<f32> {
    let course = course();
    let end = origin + dir * len;
    course
        .query(origin.min(end) - Vec3::splat(0.01), origin.max(end) + Vec3::splat(0.01))
        .into_iter()
        .filter_map(|i| super::shooting::ray_triangle(origin, dir, &course.triangles[i].vertices).map(|(t, _)| t).filter(|t| *t < len))
        .min_by(|a, b| a.total_cmp(b))
}

/// Stuck probes of the round-robin service (ai-navigation.md 4.2): a radius-2 sphere query for
/// physics objects around the grab point (StuckByPickup), then a 3.0 ray along the facing from
/// y = foot - radius + 0.5 (StuckByObstacle 1) and, when that hit, one from foot + radius + 0.5
/// (StuckByObstacle 2), from `A+0x920`, the body centre (live 2026-10-19), i.e. centre - radius + 0.5 and
/// centre + radius + 0.5.
fn stuck_probe(c: &Control, props: &super::props::Props) -> (bool, u8) {
    let facing = (Quat::from_rotation_y(c.heading) * Vec3::Z).with_y(0.0).normalize_or_zero();
    let grab = c.position + Vec3::Y + facing * 4.0;
    let pickup = props.props.iter().any(|p| (p.position - grab).length() < 2.0 + (p.ty.size.x.max(p.ty.size.z) * 0.5).max(0.1));
    let r = c.body_radius;
    let mut obstacle = 0;
    let centre = c.body_centre();
    if course_ray(Vec3::new(centre.x, centre.y - r + 0.5, centre.z), facing, 3.0) {
        obstacle = 1;
        if course_ray(Vec3::new(centre.x, centre.y + r + 0.5, centre.z), facing, 3.0) {
            obstacle = 2;
        }
    }
    (pickup, obstacle)
}

/// The special kind a native special bit selects for this actor (dispatcher rows #7/#8).
fn special_kind(c: &Control, bit: u32) -> Option<&'static str> {
    let has = |k: &str| c.special_kinds.iter().any(|x| *x == k);
    match bit {
        0x100000 if has("charge") => Some("charge"),
        0x200000 if has("flail") => Some("flail"),
        0x800000 if has("megatron_flame") => Some("megatron_flame"),
        0x400000 if has("sonic") => Some("sonic"),
        0x80000 if has("mad_man") => Some("mad_man"),
        0x40000 => ["flame", "electrocute"].into_iter().find(|k| has(k)),
        _ => None,
    }
}

/// Actor activation on the nav set (0x445ed4 / 0x4703e0): options 6, allowed 0x4000000, relocation with budget
/// 255 (the creature's neighbour gate closed: flag 0; the player's open: Rec+0x4c sign), then the multi-network
/// locate 0x541fb0 when that left no network or link.
fn activate(set: &tf_core::nav::NetSet, p: Vec3, radius: f32, player: bool) -> tf_core::nav::NavState {
    let ignore = tf_core::nav::Bands::Ignore;
    let mut st = tf_core::nav::NavState { options: 6, ..Default::default() };
    tf_core::nav::relocate_set(set, &mut st, p, radius, 0xff, player, ignore);
    if st.net.is_none() || st.link.is_none() {
        tf_core::nav::locate_set(set, &mut st, p, 0xffff, Some(&mut f32::MAX.clone()), ignore);
    }
    st
}

/// Brain outputs -> the actor's stick (0x405d90), aim, and pad (press = one tick, hold = while asked).
/// The nav block an action slot names.
fn block_mut(m: &mut crate::brain::Mind, s: crate::brain::BlockSlot) -> &mut tf_core::nav::NavState {
    match s {
        crate::brain::BlockSlot::Own => &mut m.own_block,
        crate::brain::BlockSlot::Locator => &mut m.locator_block,
    }
}

fn apply(a: &mut AiActor, dt: f32) {
    let Some((_, mind)) = a.brain.as_mut() else { return };
    let out = std::mem::take(&mut mind.out);
    let here = a.control.position;
    // The actions' goal-block upkeep on the level's networks (0x541fb0 with their budgets) [LAB: bands ignored].
    if let Some(set) = mind.native.clone() {
        for op in &out.blocks {
            match *op {
                crate::brain::BlockOp::Empty(s) => *block_mut(mind, s) = tf_core::nav::NavState { options: 6, ..Default::default() },
                crate::brain::BlockOp::FromOpponent(s) => {
                    if let Some((pn, _)) = mind.player_block {
                        *block_mut(mind, s) = pn;
                    } else {
                        *mind.lab_paths.entry("nav: opponent block copy without the player's block (kept)".into()).or_default() += 1;
                    }
                }
                crate::brain::BlockOp::FromSelf(s) => *block_mut(mind, s) = mind.nav,
                crate::brain::BlockOp::SetBest(v) => mind.own_best = v,
                crate::brain::BlockOp::Locate { slot: s, point, budget, best } => {
                    let mut b = *block_mut(mind, s);
                    let mut d = mind.own_best;
                    tf_core::nav::locate_set(&set, &mut b, to_native(point), budget, best.then_some(&mut d), tf_core::nav::Bands::Ignore);
                    mind.own_best = d;
                    *block_mut(mind, s) = b;
                }
            }
        }
    }
    // Request -> steer/stop (0x54c180) -> move target (0x54e7d0 tail) -> stick (0x405d90).
    let (steer, stop) = if mind.nav_none {
        // No network: the last request persists across ticks (mode bits not cleared).
        if out.request.is_some() {
            mind.persisted = out.request;
        }
        tf_core::ai::steer_no_nav(mind.persisted, here)
    } else if let (Some(set), Some(req)) = (mind.native.clone(), out.request.filter(|r| r.mode == 1)) {
        // Mode 1 on the level's networks: the native follower 0x545410 with options 6 (portal goals, network
        // hops) [LAB: bands ignored]. A request at the player takes the player's block as its goal block, as the
        // game passes the target's E+0x150; other goals get a block located once per request with the
        // multi-network locate (their records' own blocks are not modelled) [LAB].
        let ignore = tf_core::nav::Bands::Ignore;
        let g = to_native(req.goal);
        let block = match out.block {
            Some(crate::brain::BlockRef::Opponent) => mind.player_block.map(|(pn, _)| ("the opponent's block B+0xd20 (the player's)", pn)),
            Some(crate::brain::BlockRef::Slot(crate::brain::BlockSlot::Own)) => Some(("the action's block R+0x84 (0x541fb0 with its budgets)", mind.own_block)),
            Some(crate::brain::BlockRef::Slot(crate::brain::BlockSlot::Locator)) => Some(("the locator's block A+0x710", mind.locator_block)),
            None => None,
        };
        let mut goal = match block {
            Some((what, b)) => {
                *mind.lab_paths.entry(format!("nav: native follower 0x545410, goal block = {what} (LAB bands ignored)")).or_default() += 1;
                tf_core::nav::NavGoal { pos: g, net: b.net, r1: req.r1, r2: req.r2, link: b.link, t: b.t }
            }
            None => {
                *mind.lab_paths.entry("nav: native follower 0x545410, goal block located per request (LAB)".into()).or_default() += 1;
                let mut b = tf_core::nav::NavState { options: 6, ..Default::default() };
                tf_core::nav::locate_set(&set, &mut b, g, 0xffff, Some(&mut f32::MAX.clone()), ignore);
                tf_core::nav::NavGoal { pos: g, net: b.net, r1: req.r1, r2: req.r2, link: b.link, t: if b.on_link { b.t } else { 0.0 } }
            }
        };
        let radius = a.control.mover.map_or(a.control.body_radius, |m| m.profile.radius);
        let mut oob = tf_core::nav::NavOob::default();
        let (s, stop) = tf_core::nav::follow_set(&set, &mut mind.nav, &mut goal, to_native(here), radius, ignore, &mut oob);
        if oob != tf_core::nav::NavOob::default() {
            *mind.lab_paths.entry(format!("nav: unmodelled reads {oob:?}")).or_default() += 1;
        }
        (to_native(s), stop)
    } else {
        let (to, stop) = tf_core::ai::steer(out.request, here);
        // A host's world has no path network: around what stands in between.
        (if super::lab() || out.request.is_none() { to } else { sides::around(&mut a.will, &a.control, to, dt) }, stop)
    };
    let target = tf_core::ai::move_target(here, steer, stop, a.control.body_radius.max(0.1));
    let stick = tf_core::ai::stick(here, target);
    a.control.stick_override = Some(stick);
    let face = out.face.map(|f| f - here);
    a.control.aim_override = face;
    a.control.aim_point = out.face.map(|f| f + Vec3::Y * 2.0);
    a.control.face_target = out.face;
    a.control.extra_input = out.bits;
    if let Some(car) = out.car {
        a.control.car_ai = car;
    }
    // The special bit selects one special; the controller starts / holds it while requested.
    a.control.special_request = if out.special != 0 { special_kind(&a.control, out.special) } else { None };
    if let Some([shots, thrown, melee]) = out.immunity {
        // 0x43b5b0 writes through 0x437b30: the vehicle body's record while in vehicle form, else the robot's.
        if a.control.in_vehicle_record() {
            let mut bytes = a.control.vehicle_body_bytes();
            tf_core::shield::set_immunity(&mut bytes, shots, thrown, melee);
            a.control.vehicle_susceptibility = Some(bytes);
        } else {
            tf_core::shield::set_immunity(&mut a.control.susceptibility, shots, thrown, melee);
        }
    }
    let mut hold = out.hold.clone();
    if out.run && stick.1 > 0.0 {
        hold.push(KeyCode::ShiftLeft);
    }
    for k in a.held.drain(..).collect::<Vec<_>>() {
        if !hold.contains(&k) {
            a.pad.release(k);
        }
    }
    for k in &hold {
        if !a.pad.pressed(*k) {
            a.pad.press(*k);
        }
    }
    for k in &out.press {
        if a.pad.pressed(*k) && !hold.contains(k) {
            a.pad.release(*k);
        }
        a.pad.press(*k);
    }
    a.held = hold;
    a.held.extend(out.press.iter().copied());
}

/// Hits taken this tick: memory 0x407980, struck time, and the damage path's forced script state
/// (TakenHitMelee / TakenHitPhysics / TakenHit by the take-hit flags) with one extra tick (scp 3.6).
fn took_hits(world: &mut World, a: &mut AiActor, scripts: Option<&std::sync::Arc<tf_core::scp::Library>>, rng: Option<&mut tf_core::firing::Lcg>, opp: Option<super::brain::Opponent>) {
    // Only applied hits reach the creature pipeline's forced state (refused / blocked hits do not).
    let hits = a.control.damage_stats.applied;
    if hits == a.last_hits {
        return;
    }
    a.last_hits = hits;
    let (Some(lib), Some(rng)) = (scripts, rng) else { return };
    let Some((runner, mind)) = a.brain.as_mut() else { return };
    let kind = a
        .control
        .damage_stats
        .last
        .as_deref()
        .and_then(tf_core::damage::impact_id)
        .and_then(|id| a.control.impacts.iter().find(|i| i.id == id))
        .map_or(3, |i| i.kind);
    mind.memory.on_hit(kind);
    mind.last_struck = Some(mind.time);
    let melee = matches!(kind, 3 | 4);
    let mut forced = false;
    if melee && mind.flags & 2 != 0 {
        forced = runner.force(lib, "TakenHitMelee");
    } else if !melee && mind.flags & 1 != 0 {
        forced = runner.force(lib, "TakenHitPhysics");
    }
    if !forced && mind.flags & 8 != 0 {
        forced = runner.force(lib, "TakenHit");
    }
    if forced {
        let dt = world.resource::<Time>().delta_secs();
        let mut ctx = super::brain::Ctx { mind, me: &a.control, opp };
        runner.tick(lib, &mut ctx, rng, dt);
        apply(a, dt);
    }
}

/// Round-robin AI service 0x44e300 (ai-pickup.md 1.2, ai-navigation.md 4.2): a cursor over the AI
/// list with a budget of 1 per frame. A visited actor with StuckTime > 0.5 spends it on the stuck
/// probes (one-frame StuckByPickup / StuckByObstacle pulses); otherwise a pickup-capable one spends it
/// on the pickup scan 0x44cbe0 (the nearest pickable prop of a kind it can lift within 24 x scale of
/// the grab point 4 ahead and 1 up; a prop faster than 3.5 u/s must not be moving away). Zero-cost
/// actors are passed over in the same frame; the list end restarts the cursor at the head next frame.
fn service(world: &World, ai: &mut AiActors) {
    let props = world.resource::<super::props::Props>();
    for a in ai.actors.iter_mut() {
        if let Some((_, m)) = a.brain.as_mut() {
            m.candidate = None;
        }
    }
    let n = ai.actors.len();
    if n == 0 {
        return;
    }
    let start = ai.scan_cursor % n;
    let mut i = start;
    let mut budget = 1;
    loop {
        let a = &mut ai.actors[i];
        if a.brain.is_some() && a.control.stuck_time > 0.5 {
            budget -= 1;
            let (pickup, obstacle) = stuck_probe(&a.control, props);
            if let Some((_, m)) = a.brain.as_mut() {
                m.stuck_pulse(pickup, obstacle);
            }
            ai.stuck_probes += 1;
        }
        if budget > 0 && a.brain.is_some() && !a.control.pickup_abilities.is_empty() {
            budget -= 1;
            pickup_scan(a, props);
        }
        i += 1;
        if i >= n {
            ai.scan_cursor = 0;
            return;
        }
        ai.scan_cursor = i;
        if budget <= 0 || i == start {
            return;
        }
    }
}

/// AI scan 0x44cbe0 for one actor (ai-pickup.md 1.3).
fn pickup_scan(a: &mut AiActor, props: &super::props::Props) {
    if a.control.holding || matches!(a.control.phase.as_str(), "vehicle" | "to_vehicle") {
        return;
    }
    let facing = (Quat::from_rotation_y(a.control.heading) * Vec3::Z).with_y(0.0).normalize_or_zero();
    let grab = a.control.position + Vec3::Y + facing * 4.0;
    let reach = 24.0 * a.control.actor_scale.max(1e-6);
    let best = props
        .props
        .iter()
        .enumerate()
        .filter(|(_, p)| !p.held && p.ty.pickup_mode != 1 && a.control.pickup_abilities.contains(&p.ty.kind))
        .filter(|(_, p)| p.velocity.length_squared() <= 12.25 || (p.position - a.control.position).dot(p.velocity) <= 0.0)
        .map(|(i, p)| (i, p, (p.position - grab).length_squared()))
        .filter(|(_, _, d2)| *d2 <= reach * reach)
        .min_by(|x, y| x.2.total_cmp(&y.2));
    if let (Some((i, p, _)), Some((_, m))) = (best, a.brain.as_mut()) {
        // Entity bounding radius T+0x20 (0x4f3090; 2.0 for a body without an entity, ai-pickup.md 3.3).
        let radius = if p.bounding_radius > 0.0 { p.bounding_radius } else { 2.0 };
        m.candidate = Some((i, p.position, radius));
    }
}

/// Attack ring on the player (survey 3.3): attackers that want melee (MoodForMelee, 0x456610) are
/// sorted by distance (x0.85 for ones already granted) and the first N (`[0x7707bc]`, default 2, the
/// mission's SetMaxApproachers) are granted CanApproach (0x456320); GangSize = ring count. Slot angles
/// are taken on joining. 0x456320 measures from a point 12 ahead of the target along the render
/// camera's horizontal forward (REA decompile, fight-live.md), so attackers in view are preferred.
fn ring(ai: &mut AiActors, player: Vec3, camera_forward: Option<Vec3>) {
    let point = camera_forward.map(|f| f.with_y(0.0).normalize_or_zero()).map_or(player, |f| player + f * 12.0);
    // A ring for every opponent there is: one, unless a host game has made sides.
    let mut foes: Vec<Foe> = Vec::new();
    for a in ai.actors.iter().filter(|a| a.brain.is_some()) {
        if !foes.contains(&a.will.foe) {
            foes.push(a.will.foe);
        }
    }
    for foe in foes {
        let point = match foe {
            Foe::Ai(j) => ai.actors.get(j).map_or(point, |a| a.control.position),
            _ => point,
        };
        ring_around(ai, foe, point);
    }
}

fn ring_around(ai: &mut AiActors, foe: Foe, point: Vec3) {
    let mut wants: Vec<(usize, f32)> = Vec::new();
    let mut count = 0;
    for (i, a) in ai.actors.iter().enumerate() {
        let Some((_, m)) = a.brain.as_ref() else { continue };
        if !m.known || a.will.foe != foe {
            continue;
        }
        count += 1;
        if m.mood_for_melee() {
            let d = (a.control.position - point).length();
            wants.push((i, if m.can_approach { d * 0.85 } else { d }));
        }
    }
    wants.sort_by(|a, b| a.1.total_cmp(&b.1));
    let granted: Vec<usize> = wants.iter().take(ai.max_approachers).map(|(i, _)| *i).collect();
    for (i, a) in ai.actors.iter_mut().enumerate().filter(|(_, a)| a.will.foe == foe) {
        if let Some((_, m)) = a.brain.as_mut() {
            m.can_approach = granted.contains(&i);
            m.gang_size = count;
        }
    }
}

/// The player's creature pickup reaching this AI actor before its tick (the player ticks first, as the grabber did
/// natively): the grab commit at the start-clip end (0x45266b: victim -> state 2), the creature throw at the release
/// (0x439e80, creature.rs), then the grabber as the victim reads it this tick (`V+0x524`, carry link, CARRYPOS pose).
fn creature_victim(world: &mut World, a: &mut AiActor) {
    let me = super::creature::Creature::Ai(a.index);
    let group = world.resource::<Preview>().clip_name.clone();
    let mut player = world.resource_mut::<Control>();
    if player.creature_link == Some(me) {
        player.creature_link = None;
        super::actor::enter_picked_up(&mut a.control, &mut a.preview);
        player.carried = Some(me);
    }
    if player.carried == Some(me) && a.control.phase == "picked_up" && std::mem::take(&mut player.throw_release_due) {
        if let Some(m) = a.control.mover {
            let v = super::creature::throw(&mut player, m.position, a.control.mass);
            super::actor::creature_launched(&mut a.control, v);
        }
    }
    a.control.creature.held = player.carried == Some(me);
    a.control.grabber_view = Some(super::creature::GrabberView::of(&player, &group));
}

/// Update: each AI actor runs the actor pipeline on its own resources.
pub fn run(world: &mut World) {
    let mut ai = std::mem::take(&mut *world.resource_mut::<AiActors>());
    spawn(world, &mut ai);
    if ai.brain && !ai.actors.is_empty() && ai.scripts.is_none() && ai.error.is_none() {
        let source = world.resource::<super::character::Source>().0.clone();
        match super::brain::load_scripts(&source) {
            Ok(lib) => ai.scripts = Some(std::sync::Arc::new(lib)),
            Err(e) => ai.error = Some(format!("scripts: {e}")),
        }
        ai.rng = Some(tf_core::firing::Lcg::new(1));
    }
    if ai.network.is_none() {
        if let Some((path, name, anchor)) = ai.network_request.clone() {
            let source = world.resource::<super::character::Source>().0.clone();
            let loaded = source.read(&path).map_err(|e| format!("{e:#}")).and_then(|b| tf_formats::ai2::parse(&b).map_err(|e| format!("{e:#}")));
            match loaded.map(|a| {
                // The native-frame set for the follower: every network about the anchor, bands too, z kept.
                let mut nets = a.networks.clone();
                for net in &mut nets {
                    for n in &mut net.nodes {
                        let p = n.position;
                        n.position = [p[0] - anchor.x, p[1] - anchor.y, p[2] - anchor.z];
                        n.y_min -= anchor.y;
                        n.y_max -= anchor.y;
                    }
                }
                (a.networks.into_iter().find(|n| n.name.eq_ignore_ascii_case(&name)), tf_core::nav::NetSet::new(nets, a.groups))
            }) {
                Ok((Some(mut net), set)) => {
                    ai.native_set = Some(std::sync::Arc::new(set));
                    // Native -> lab space about the anchor (the lab mirrors z).
                    for n in &mut net.nodes {
                        let p = n.position;
                        n.position = [p[0] - anchor.x, p[1] - anchor.y, -(p[2] - anchor.z)];
                    }
                    ai.network = Some(std::sync::Arc::new(net));
                }
                Ok((None, _)) => ai.error = Some(format!("{path}: no network {name}")),
                Err(e) => ai.error = Some(format!("{path}: {e}")),
            }
            ai.network_request = None;
        }
    }
    // The player's block on the native set first (0x46e8c0 lists the player first): activation 0x445ed4 once
    // (relocation with budget 255, then the multi-network locate 0x541fb0 when no link was found), then the
    // per-tick relocation with budget 255 (0x463f40) [LAB: bands ignored, the lab floor is flat].
    let player_lab = world.resource::<Control>().position;
    let ignore = tf_core::nav::Bands::Ignore;
    if let Some(set) = ai.native_set.clone() {
        let player_radius = {
            let c = world.resource::<Control>();
            c.mover.map_or(c.body_radius, |m| m.profile.radius)
        };
        let p = to_native(player_lab);
        let pn = ai.player_nav.get_or_insert_with(|| activate(&set, p, player_radius, true));
        tf_core::nav::relocate_set(&set, pn, p, player_radius, 0xff, true, ignore);
    }
    // Current link of every actor on the level network: relocation 0x54b730 with its budget of one
    // node per tick (containment, not the nearest centre line).
    if let Some(net) = ai.network.clone() {
        for a in &mut ai.actors {
            let radius = a.control.mover.map_or(a.control.body_radius, |m| m.profile.radius);
            if let Some((_, m)) = a.brain.as_mut() {
                let (link, on) = tf_core::nav::relocate(&net, m.nav_link, &mut m.nav_cursor, a.control.position, radius, 1);
                m.network = Some(net.clone());
                // The follower's relocation 0x54b730 across the native set (options 6) [LAB: bands ignored].
                if let Some(set) = ai.native_set.clone() {
                    let p = to_native(a.control.position);
                    if m.native.is_none() {
                        m.nav = activate(&set, p, radius, false);
                    } else {
                        tf_core::nav::relocate_set(&set, &mut m.nav, p, radius, 1, true, ignore);
                    }
                    m.native = Some(set);
                    m.player_block = ai.player_nav.map(|pn| (pn, player_lab));
                }
                m.nav_link = link;
                m.on_path = on;
            }
        }
    }
    let player = world.resource::<Control>().position;
    // Collision category-1 proxies for the AI car avoidance (AI-9): robot-form actors register one every frame
    // (0x445c67, type 4) and physics car bodies another (0x41e5e1) [Observed]. LAB: robot centre = feet, radius = the
    // mover radius (native 2 x A+0xa4c x A+0xa48, values not read); car = body position, radius = |half extents xz|.
    let proxy_of = |c: &Control| -> (Vec3, f32, Option<Vec3>) {
        match c.car.as_ref() {
            Some(sim) => {
                let r = &sim.car.root;
                let h = sim.car.half_extents;
                let m = super::driving::mirror;
                (m(Vec3::new(r[12], r[13], r[14])), Vec3::new(h[0], 0.0, h[2]).length(), Some(m(Vec3::from_array(sim.car.velocity))))
            }
            None => (c.position, c.mover.map_or(c.body_radius, |m| m.profile.radius), None),
        }
    };
    let player_proxy = proxy_of(world.resource::<Control>());
    let actor_proxies: Vec<(Vec3, f32, Option<Vec3>)> = ai.actors.iter().map(|a| proxy_of(&a.control)).collect();
    if let Some((level, anchor, set)) = ai.bombing_request.clone().filter(|_| !ai.actors.is_empty()) {
        // Native -> the air frame about the anchor: the air form runs in mirror(lab) = native - anchor.
        let source = world.resource::<super::character::Source>().0.clone();
        let loaded = source.read(&format!("levels\\{level}\\spline.dat")).map_err(|e| format!("{e:#}")).and_then(|b| tf_formats::spline_dat::parse(&b));
        match loaded {
            Ok(all) => {
                let paths: Result<Vec<_>, String> = set
                    .splines
                    .iter()
                    .map(|n| {
                        tf_formats::spline_dat::find(&all, n)
                            .map(|s| tf_core::bombing_run::Path::new(&s.points.iter().map(|p| [p[0] - anchor.x, p[1] - anchor.y, p[2] - anchor.z]).collect::<Vec<_>>()))
                            .ok_or_else(|| format!("{level} spline.dat: no {n}"))
                    })
                    .collect();
                match paths {
                    Ok(splines) => {
                        let cfg = tf_core::bombing_run::Config {
                            splines,
                            runs: set.runs,
                            speed_min: set.speed_min,
                            speed_max: set.speed_max,
                            use_first: set.use_first,
                            melee_script: set.melee_script.clone(),
                            ..Default::default()
                        };
                        ai.actors[0].control.bombing_run = Some(tf_core::bombing_run::BombingRun::new(cfg));
                    }
                    Err(e) => ai.error = Some(e),
                }
            }
            Err(e) => ai.error = Some(format!("{level} spline.dat: {e}")),
        }
        ai.bombing_request = None;
    }
    // The tick's camera transform (the lab camera has no parent: Transform = world).
    let camera_forward = world.query_filtered::<&Transform, With<super::LabCamera>>().iter(world).next().map(|t| t.forward().as_vec3());
    let leader = Leader::of(world.resource::<Control>());
    sides::choose(&mut ai.actors, leader, world.resource::<super::host::Host>());
    // The other actors as opponents, as they were left by the last tick.
    let seen: Vec<Option<super::brain::Opponent>> = ai.actors.iter().map(|a| super::brain::Opponent::of(&a.control)).collect();
    let opponent = |world: &World, foe: Foe| match foe {
        Foe::Player => super::brain::Opponent::of(world.resource::<Control>()),
        Foe::Ai(j) => seen.get(j).copied().flatten(),
        Foe::Host(id) => world.resource::<super::host::Host>().targets.iter().find(|t| t.id == id).map(sides::of_target),
        Foe::Nobody => None,
    };
    let sided = ai.actors.iter().any(|a| a.will.ally || matches!(a.will.foe, Foe::Ai(_)));
    // What the actors do to each other this tick, for the end of it: blows, shots and explosions.
    let mut blows: Vec<(usize, u8, Vec<(String, Vec3, f32, u16, Vec3)>, Vec<(String, Vec3, f32)>)> = Vec::new();
    let mut shot: Vec<(usize, u8, String, Vec3)> = Vec::new();
    let mut knocks: Vec<(usize, tf_core::damage::Knock)> = Vec::new();
    {
        let mut c = world.resource_mut::<Control>();
        let class = c.victim.as_ref().map_or(3, |v| v.size_class);
        shot.extend(std::mem::take(&mut c.actor_shots).into_iter().map(|(id, impact, source)| (id, class, impact, source)));
    }
    ring(&mut ai, player, camera_forward);
    service(world, &mut ai);
    let combos = ai.combos.clone();
    for (list_index, a) in ai.actors.iter_mut().enumerate() {
        if a.removed {
            continue;
        }
        a.frame += 1;
        let foe = a.will.foe;
        a.control.player_position = if foe == Foe::Player { Some(player) } else { opponent(world, foe).map(|o| o.position) };
        a.control.avoid_proxies = std::iter::once(player_proxy)
            .chain(actor_proxies.iter().enumerate().filter(|(i, _)| *i != list_index).map(|(_, p)| *p))
            .collect();
        // Enable the controller like the lab inspector toggle does, then place the actor.
        match a.frame {
            2 => a.pad.press(KeyCode::Tab),
            3 => a.pad.release(KeyCode::Tab),
            5 => a.control.teleport = Some(a.spawn),
            _ => {}
        }
        a.control.stick_override = (a.frame > 30 && a.frame <= 30 + ai.walk_frames).then_some((Vec3::X, 1.0));
        if a.frame == 31 + ai.walk_frames {
            a.control.stick_override = Some((Vec3::ZERO, 0.0));
        }
        if ai.punch_every > 0 && a.frame > 6 {
            // LAB: face the player once placed, then press attack on the interval (standing still).
            // Re-face the player just before each press (LAB; the native brain faces its target).
            if a.frame == 7 || a.frame % ai.punch_every == ai.punch_every - 3 {
                let to = player - a.control.position;
                if a.control.phase == "robot" {
                    a.control.face(to);
                }
            }
            a.control.stick_override = Some((Vec3::ZERO, 0.0));
            let k = a.frame % ai.punch_every;
            if k == 0 && a.frame > 60 {
                a.pad.press(KeyCode::KeyJ);
            } else if a.pad.pressed(KeyCode::KeyJ) {
                a.pad.release(KeyCode::KeyJ);
            }
        }
        if let Some(&(_, _, hits)) = combos.iter().find(|c| c.0 == list_index && c.1 == a.frame) {
            a.combo = Some((hits, 0));
            let to = player - a.control.position;
            if a.control.phase == "robot" {
                a.control.face(to);
            }
        }
        if let Some((hits, progress)) = a.combo.as_mut() {
            // Planner execution (0x456f80 consumer, brain.rs run_plan): attack while not attacking until
            // bit 4, then every tick until bit 8, then until 0x10; the attack ending abandons the rest.
            // The bits are the previous tick's (status_634), as the brain reads them.
            let s = a.control.status_634;
            let attacking = s & 1 != 0;
            let mut press = false;
            if *progress == 0 && *hits != 0 {
                if !attacking {
                    press = true;
                } else if s & 4 != 0 {
                    *progress = 1;
                }
            }
            if *progress == 1 && *hits > 1 {
                if !attacking {
                    *progress = 3;
                } else if s & 8 == 0 {
                    press = true;
                } else {
                    *progress = 2;
                }
            }
            if *progress == 2 && *hits > 2 {
                if !attacking || s & 0x10 != 0 {
                    *progress = 3;
                } else {
                    press = true;
                }
            }
            a.control.stick_override = Some((Vec3::ZERO, 0.0));
            if a.pad.pressed(KeyCode::KeyJ) {
                a.pad.release(KeyCode::KeyJ);
            }
            if press {
                a.pad.press(KeyCode::KeyJ);
            }
            if *hits <= *progress && !attacking {
                a.combos_done.push(*hits);
                a.combo = None;
            }
        }
        // The player's attacks of this tick land on this actor (attacker 0), and its explosions'
        // knock sweeps.
        {
            let knocks: Vec<tf_core::damage::Knock> = world.resource::<Control>().knocks_out.clone();
            for k in knocks.into_iter().filter(|_| !a.control.friend) {
                if a.control.enabled && k.reaches(a.control.position, a.index) {
                    a.control.knocks_in.push(k.level());
                }
            }
        }
        // The player's explosions (team 1) on this actor's car body: H+0xa9 bit 0x2 for its vehicle update (area
        // damage 0x506180 candidates within radius + body radius; the body radius is taken as vehicle+0x5a0 =
        // |half extents| [INFERRED]).
        if let Some(sim) = a.control.car.as_ref().filter(|_| !a.control.friend) {
            let r = sim.car.root;
            let at = Vec3::new(r[12], r[13], -r[14]);
            let reach = tf_core::visibility::ground_radius(sim.car.half_extents);
            if world.resource::<Control>().team1_areas.iter().any(|(c, radius)| c.distance(at) <= radius + reach) {
                a.control.car_team1_hit = true;
            }
        }
        if !a.control.friend {
            let player_class = world.resource::<Control>().victim.as_ref().map_or(3, |v| v.size_class);
            let combat = world.resource::<Combat>();
            let (attacks, areas) = (combat.npc_attacks.clone(), combat.npc_area.clone());
            let (n, fresh) = deliver(&attacks, &areas, 0, player_class, &mut a.control);
            a.hits_taken += n;
            // Reported to the player's next audio update (one frame late).
            world.resource_mut::<Control>().fresh_hits.extend(fresh);
        }
        // Drawn-this-frame bit (0x46e2bf) [LAB: the actor's position inside the lab camera's view
        // volume, from the camera's tick transform, instead of the renderer's own draw result].
        a.control.on_screen = world.query_filtered::<(&Camera, &Transform), With<super::LabCamera>>().iter(world).next().is_some_and(|(c, t)| {
            c.world_to_ndc(&GlobalTransform::from(*t), a.control.position).is_some_and(|n| n.x.abs() <= 1.0 && n.y.abs() <= 1.0 && (0.0..=1.0).contains(&n.z))
        });
        if ai.brain && a.frame > 6 && a.control.enabled {
            let opp = opponent(world, foe);
            think(world, a, ai.scripts.as_ref(), ai.rng.as_mut(), ai.script.as_deref(), leader, opp);
        }
        // Probe TF_AI_ENERGY: starting health for every AI actor (when the scenario sets none).
        let energy = ai.energy.or_else(|| std::env::var("TF_AI_ENERGY").ok().and_then(|v| v.parse::<f32>().ok()).filter(|v| *v > 0.0));
        if let (Some(e), false) = (energy, a.energy_applied) {
            if let Some(v) = a.control.victim.as_mut() {
                v.health = e;
                v.max_health = e;
                a.energy_applied = true;
            }
        }
        creature_victim(world, a);
        swap(world, a);
        world.run_schedule(ActorPipeline);
        swap(world, a);
        a.control.status_634 = super::actor::melee_status(&a.control, &a.preview);
        a.pad.clear();
        // This actor's particle starts are drawn by the shared particle host.
        let decal_requests = std::mem::take(&mut a.control.decal_requests);
        world.resource_mut::<Control>().decal_requests.extend(decal_requests);
        let building_requests = std::mem::take(&mut a.control.building_requests);
        world.resource_mut::<Control>().building_requests.extend(building_requests);
        let par_requests = std::mem::take(&mut a.control.par_requests);
        world.resource_mut::<Control>().par_requests.extend(par_requests);
        if std::mem::take(&mut a.control.player_invuln_clear) && foe == Foe::Player {
            if let Some(v) = world.resource_mut::<Control>().victim.as_mut() {
                v.invulnerable = 0.0;
            }
        }
        let starts: Vec<super::actor::Fx> = std::mem::take(&mut a.control.particle_starts);
        world.resource_mut::<Control>().particle_starts.extend(starts);
        let calls = std::mem::take(&mut a.control.ribbon_calls);
        world.resource_mut::<Control>().ribbon_calls.extend(calls);
        // This actor's VFX starts (muzzle flashes, explosion VFX, death explosions) go to the shared
        // VFX host, which drains the player's Shooting queue.
        // LAB: an AI actor's muzzle effects keep their spawn matrix (the shared host glues only the player's).
        let vfx = std::mem::take(&mut a.shooting.vfx_requests).into_iter().map(|mut r| {
            r.glue = None;
            r
        });
        world.resource_mut::<Shooting>().vfx_requests.extend(vfx);
        // This actor's camera shake requests go to the player's camera.
        let shakes = std::mem::take(&mut a.control.shake_requests);
        world.resource_mut::<Control>().shake_requests.extend(shakes);
        // This actor's shots that hit the player (its shooting host's creature body) -> the player.
        for (impact, _sus, source) in std::mem::take(&mut a.control.npc_projectile_hits) {
            let class = a.control.victim.as_ref().map_or(3, |v| v.size_class);
            world.resource_mut::<Control>().incoming.push((impact, source, class));
            a.shots_landed += 1;
        }
        if ai.brain {
            let opp = opponent(world, foe);
            took_hits(world, a, ai.scripts.as_ref(), ai.rng.as_mut(), opp);
        }
        world.resource_scope(|_, mut host: Mut<super::host::Host>| host.strike_ai(list_index, &a.combat, &mut a.control));
        let class = a.control.victim.as_ref().map_or(3, |v| v.size_class);
        shot.extend(std::mem::take(&mut a.control.actor_shots).into_iter().map(|(id, impact, source)| (id, class, impact, source)));
        if sided {
            blows.push((list_index, class, a.combat.npc_attacks.clone(), a.combat.npc_area.clone()));
        }
        // This actor's explosions' knock sweeps: itself (next tick) and the player (now).
        for k in std::mem::take(&mut a.control.knocks_out) {
            if k.reaches(a.control.position, a.index) {
                a.control.knocks_in.push(k.level());
            }
            if sided {
                knocks.push((list_index, k));
            }
            if a.control.friend {
                continue;
            }
            let mut player = world.resource_mut::<Control>();
            if player.enabled && k.reaches(player.position, 0) {
                player.knocks_in.push(k.level());
            }
        }
        // This actor's attacks land on the player (taken on the player's next tick).
        if a.control.friend {
            continue;
        }
        let (attacks, areas) = (a.combat.npc_attacks.clone(), a.combat.npc_area.clone());
        let index = a.index;
        let (n, fresh) = deliver(&attacks, &areas, index, class, &mut world.resource_mut::<Control>());
        // The player ticked before this actor: apply its hits now, in this actor's consumer pass.
        {
            let dt = world.resource::<Time>().delta_secs();
            let recoil_clip = super::actor::recoil_clip_playing(&world.resource::<Control>(), &world.resource::<super::character::Preview>());
            super::actor::apply_late_hits(&mut world.resource_mut::<Control>(), recoil_clip, dt);
        }
        a.hits_dealt += n;
        a.control.fresh_hits.extend(fresh);
    }
    // The sides' attacks on each other, taken on the victims' next tick like the player's.
    for (id, class, impact, source) in shot {
        if let Some(a) = id.checked_sub(1).and_then(|i| ai.actors.get_mut(i)).filter(|a| !a.removed) {
            a.control.incoming.push((impact, source, class));
            a.hits_taken += 1;
        }
    }
    for (i, class, attacks, areas) in blows {
        for j in 0..ai.actors.len() {
            if ai.actors[j].removed || !sides::hostile(&ai.actors, i, j) {
                continue;
            }
            let by = ai.actors[i].index;
            let (n, fresh) = deliver(&attacks, &areas, by, class, &mut ai.actors[j].control);
            ai.actors[j].hits_taken += n;
            ai.actors[i].hits_dealt += n;
            ai.actors[i].control.fresh_hits.extend(fresh);
        }
    }
    for (i, k) in knocks {
        for j in 0..ai.actors.len() {
            let (at, id) = (ai.actors[j].control.position, ai.actors[j].index);
            if !ai.actors[j].removed && ai.actors[j].control.enabled && sides::hostile(&ai.actors, i, j) && k.reaches(at, id) {
                ai.actors[j].control.knocks_in.push(k.level());
            }
        }
    }
    // Actor proxies for next tick's consumer passes (player = 0).
    {
        let mut list = vec![(0usize, world.resource::<Control>().position)];
        list.extend(ai.actors.iter().filter(|a| a.control.enabled).map(|a| (a.index, a.control.position)));
        world.resource_mut::<super::combat::Proxies>().0 = list;
    }
    // The player's own explosions' sweeps reach the player too (no owner on projectile explosions).
    {
        let mut player = world.resource_mut::<Control>();
        for k in std::mem::take(&mut player.knocks_out) {
            if player.enabled && k.reaches(player.position, 0) {
                player.knocks_in.push(k.level());
            }
        }
    }
    *world.resource_mut::<AiActors>() = ai;
}

/// PostUpdate: publish each AI actor's joints and parts.
pub fn publish(world: &mut World) {
    let mut ai = std::mem::take(&mut *world.resource_mut::<AiActors>());
    for a in &mut ai.actors {
        swap(world, a);
        world.run_schedule(ActorPublish);
        swap(world, a);
    }
    *world.resource_mut::<AiActors>() = ai;
}

/// Lab <-> native frame about the anchor: the lab mirrors z (an involution).
fn to_native(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, -p.z)
}
