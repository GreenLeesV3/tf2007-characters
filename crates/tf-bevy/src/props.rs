//! Pickable world props for the lab (pickup / carry / throw / drop, actor-states.md 12): one real
//! city PhysObjType of each HoldType (BOX, POLE, SMALL; the first whose PickupMode is not NEVER),
//! drawn as boxes of the record's Size. Free props are bodies of the game's rigid-body engine
//! (tf_core::physics, physics-contacts.md; the game world: gravity -14.715, 4 iterations, slop
//! 0.05, friction 0.5, no restitution) in the native frame over the lab course triangles. A held
//! prop is out of world collision (actor-states.md 12.4); its release re-adds it with the throw /
//! drop velocity [host rule: a fresh body, as the native re-adds the object on release].
use super::{Library, actor::Control, character::{Preview, Source}};
use bevy::prelude::*;
use tf_core::pickup::{Kind, PhysObjType};

pub const WORLD_GRAVITY: f32 = f32::from_bits(0xc16b_70a4);
pub const PROP_LANE: usize = 8;

#[derive(Component)]
pub struct PropMarker(pub usize);

#[derive(Debug, Clone)]
pub struct Prop {
    pub ty: PhysObjType,
    /// Body centre and orientation (lab frame).
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub spin: Vec3,
    pub held: bool,
    pub thrown: bool,
    pub resting: bool,
    pub home: Vec3,
    /// Thrower (0 player, 1.. AI actor) and flight time since the throw.
    pub thrower: usize,
    pub flight: f32,
    /// The grabber-ignore link A+0x528 / timer A+0x404 (0x44d2b0 release, 0x407e30 tick): the releasing character's
    /// capsule key and the timer (0.01 s, then until the object reports no body contact). While set the prop and
    /// that capsule form no pair, and that character's solve skips the prop (COLL-12).
    pub grabber: Option<(u32, f32)>,
    /// Record health set to exactly 0 by a knock release (setter 0x4f3010 clamps to [-0.0001, max]). Every destroyed
    /// test is strictly negative, so the prop stays alive and can be carried again [Observed, COMB-27]; it only picks
    /// the most damaged model and is one hit from death. Prop damage, detonation (DetonateTime / DetonateFX) and the
    /// out-of-view removal timer are world-prop behaviour (out of scope, recoil-and-knockout.md COMB-27).
    pub health_zeroed: bool,
    /// Engine body while free (None while held or not yet added).
    pub body: Option<tf_core::physics::BodyId>,
    /// Host state to push into the engine at the next physics pass.
    pub sync: Sync,
    /// Template body from the level scenes (prop manager 0x4f61f0: the PhysObjType name matched among
    /// the scene's rigid bodies, physics-contacts.md 10) or None = the pool box sized from Size.
    pub template: Option<tf_core::physics::CompoundDesc>,
    /// Entity bounding radius `T+0x20` (0x4f3090, run once by the entity init 0x4fa920): half the length of the
    /// body's shape AABB diagonal (shape vtable +0x10) at its spawn pose. 0.0 until the first body exists. Read by
    /// the AI pickup latch (ai-pickup.md 3.3), the thrown-hit size scale m x r (thrown-collision.md) and POLEATTACK
    /// (L = max(1, 2r), size class int(2r); actor-tick-order.md 5).
    pub bounding_radius: f32,
    /// The record's hit FIFO `E+0x7c` (four serials, 0x4f2fc0) of the melee contact pass 0x507750, keyed here by
    /// (attacker, serial) because each lab attacker numbers its own requests.
    pub melee_fifo: [Option<(usize, u16)>; 4],
}

/// What the game layer changed on a prop since the last physics pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Sync {
    #[default]
    None,
    /// Released (throw, drop, knock): add a fresh body at the prop's pose and velocity.
    Release,
    /// Velocity written by a thump or an area pass: set it on the body and wake it.
    Velocity,
}

#[derive(Resource, Default)]
pub struct Props {
    pub props: Vec<Prop>,
    /// Props kicked up by physics thumps (0x4f2b30) and pushed by explosion area passes (0x507460).
    pub thumps: u32,
    pub blasted: u32,
    /// Pushes by the player car's ram pass 0x430b30 (VEH-4, tf_core::physics::ram): props and other cars, the
    /// unpins of its unfreeze-ahead, pushes into other cars, creature knocks the pass asked for (not hosted: the
    /// actor's 0.5 s push hold is not ported) and closest points of non-box shapes ([INFERRED] rule).
    pub rams: u32,
    pub ram_unpins: u32,
    pub ram_car_pushes: u32,
    pub ram_knocks: u32,
    pub ram_inferred_closest: u32,
    pub ram_creature_skips: u32,
    /// Props spawned pinned (PinRelease x Energy, 0x4f3850), and pins the explosion area pass released.
    pub pinned_spawns: u32,
    pub blast_unpins: u32,
    /// Largest velocity change an area pass gave a prop (m/s) and that prop's mass.
    pub max_blast_dv: (f32, f32),
    /// Melee contact pass 0x507750 on props: records hit (serial entered in the FIFO), bodies pushed, pins released by
    /// the notify 0x505d80, pushes on a sleeping body (not woken, as 0x6260c0), released or thrown props a FLAIL
    /// request skipped, and the largest velocity change (m/s) with that prop's mass.
    pub melee_hits: u32,
    pub melee_pushes: u32,
    pub melee_unpins: u32,
    pub melee_asleep: u32,
    pub melee_skipped_released: u32,
    pub melee_max_dv: (f32, f32),
    pub error: Option<String>,
    spawned: bool,
    /// Host requests for new props: a record name of physobjtypes.ini, or `block`, `pole`, `small` for the first
    /// pickable record of that kind, and where its base stands.
    pub spawn_requests: Vec<(String, Vec3)>,
    /// The prop records and the scenes with their bodies, kept once a host asked for a prop.
    library: Option<PropLibrary>,
    pub throws: u32,
    pub drops: u32,
    pub max_throw_distance: f32,
    /// Thrown props touching a body, and those that dealt damage (speed >= 10).
    pub thrown_contacts: u32,
    pub thrown_hits: u32,
    /// Knock / death releases, and those that zeroed the prop's health.
    pub knock_releases: u32,
    pub knock_health_zero: u32,
    /// Last thrown contact: (body id, relative speed, impact or "none", flight time, prop, body centre).
    pub last_thrown: Option<(usize, f32, String, f32, Vec3, Vec3)>,
    /// The game's rigid-body world (native frame) and the lab course as its static triangles.
    pub world: Option<(tf_core::physics::World, tf_core::physics::host::TriangleSoup)>,
    /// Retired bodies (out of world collision, parked asleep and frozen far below the course).
    pub retired: u32,
    /// Template lookups: (PhysObjType name, "compound" / "pool box" / the reason a template was refused).
    pub templates: Vec<(String, String)>,
    /// Character pushes (0x416940) and step-down presses (0x4168b0) applied (COLL-1): contacts seen, forces
    /// applied (not frozen / thrown, speed > 1e-4), presses applied, contacts with no deepest point (body origin
    /// + sweep normal used), and the largest per-step velocity change a push gave (m/s).
    pub push_contacts: u32,
    pub pushes: u32,
    pub presses: u32,
    /// Character solve contacts with a car body (cars are candidates, 0x620060) and the pushes / presses handed to the
    /// owning car simulation's body accumulators (Control::car_pushes: every car frame of the owner's next tick; the
    /// same order as native, where the actor update feeds the scene step after it).
    pub vehicle_contacts: u32,
    pub vehicle_pushes: u32,
    pub push_no_point: u32,
    pub max_push_dv: f32,
    /// On-foot characters as frozen capsule bodies of this world (COLL-12): key (0 player, 2 lab NPC, 10 + i AI)
    /// -> body, each capsule's own material (A+0xa20 = C+0x220, friction rewritten every tick, see `on_foot`), and
    /// the steps in which a vehicle body touched one (with the largest car speed then, m/s).
    pub capsules: std::collections::BTreeMap<u32, tf_core::physics::BodyId>,
    capsule_materials: std::collections::BTreeMap<u32, tf_core::physics::MaterialId>,
    /// This tick's contacts of a thrown prop with a character capsule: (prop index, capsule key 0 player / 10 + i AI).
    thrown_touches: Vec<(usize, u32)>,
    pub capsule_car_contacts: u32,
    pub capsule_car_speed: f32,
    /// Run-overs delivered (0x50a620 + 0x4f39f0) and the last one (car key, victim key, normal speed, run-over speed,
    /// impact); the 0.199 s merge window per victim key (time left, level).
    pub runovers: u32,
    /// This tick's contact builds (kept for the air contact loop, which runs after the run-over pass).
    contact_snapshot: Vec<tf_core::physics::world::ContactBuild>,
    /// Entity contact effects 0x4f3140 emitted: (CarSparks1 frames, CarImpact1 frames).
    pub contact_effects: (u32, u32),
    pub last_runover: Option<(u32, u32, f32, f32, String)>,
    runover_window: std::collections::BTreeMap<u32, (f32, u8)>,
    /// Car vs car (VEH-1): cars that share an island step together (World::step_vehicles, one PGS over both cars'
    /// parking rows and their pair). The actors run one after another, so every car publishes a copy of its CarSim
    /// after its tick (body key -> copy, its host world, publish time); a car whose island holds other published cars
    /// steps them with it from those copies and leaves the results for their owners, which adopt them on their own
    /// tick and skip that many physics steps (they run only their car phases). [LAB] Natively every car's phases run
    /// before the one scene step; here a co-stepped car's phases of a tick run after the physics that used its
    /// previous tick's input, and pushes other systems gave its body between the ticks are dropped by the adoption.
    pub cars: std::collections::BTreeMap<u32, CoCar>,
    co_stepped: std::collections::BTreeMap<u32, (f64, u32, Box<tf_core::car::CarSim>)>,
    /// Car physics steps that stepped other cars with them, adoptions of those results, and steps whose island held a
    /// car without a recent published copy (stepped as an ordinary box by the world, counted there too).
    pub co_steps: u32,
    pub co_step_adoptions: u32,
    pub co_step_missing: u32,
}

type PropLibrary = (Vec<PhysObjType>, Vec<(tf_formats::nu20::dyno::DynoBlock, SceneMeshes)>);

fn prop_library(source: &tf_source::GameSource) -> Result<PropLibrary, String> {
    let bytes = source.read("levels\\city\\physobjtypes.ini").map_err(|e| format!("{e:#}"))?;
    Ok((tf_core::pickup::parse_physobj_types(&String::from_utf8_lossy(&bytes)), level_blocks(source, "city")?))
}

impl Props {
    /// The static world changed: the free bodies keep moving, against the new one.
    pub fn reset_static_world(&mut self) {
        if let Some((_, soup)) = self.world.as_mut() {
            *soup = (*super::course::physics_soup()).clone();
        }
    }
}

/// A car's published copy for co-stepping (see [`Props::cars`]).
pub struct CoCar {
    pub sim: Box<tf_core::car::CarSim>,
    pub world: std::sync::Arc<super::driving::LabCarWorld>,
    pub published: f64,
}

/// Oldest published copy a co-step uses (s): older copies belong to cars that stopped driving.
const CO_CAR_MAX_AGE: f64 = 0.25;

/// One physics step of a car (the scene step of its island, VEH-1) in the props' rigid-body world, with every other
/// recently published car of its island stepped together (see [`Props::cars`]); without the world, the car's own step.
pub fn step_car(props: &mut Props, car_body: &mut Option<tf_core::physics::BodyId>, sim: &mut tf_core::car::CarSim, world: &super::driving::LabCarWorld, dt: f32, now: f64) {
    use tf_core::car::{CarIsland, F24};
    use tf_core::physics::vehicle::VehicleHooks;
    let Props { world: pw, cars, co_stepped, co_steps, co_step_missing, .. } = props;
    let Some((pw, soup)) = pw.as_mut() else {
        sim.physics::<F24>(world, dt);
        return;
    };
    let mut hooks = CarIsland::<F24, _>::new(sim, world);
    let id = *car_body.get_or_insert_with(|| pw.add_vehicle(&hooks.state()));
    // A parked mirror (robot form: frozen until its pairs end) is not a car to step.
    let others: Vec<tf_core::physics::BodyId> = pw
        .island_vehicles(id)
        .into_iter()
        .filter(|&o| o != id && pw.body(o).flags & tf_core::physics::phys_flags::FROZEN == 0)
        .collect();
    let mut taken: Vec<(tf_core::physics::BodyId, CoCar)> = Vec::new();
    for o in &others {
        if cars.get(&o.0).is_some_and(|c| now - c.published <= CO_CAR_MAX_AGE) {
            taken.push((*o, cars.remove(&o.0).expect("published car")));
        }
    }
    if taken.len() < others.len() {
        *co_step_missing += 1;
    }
    if taken.is_empty() {
        pw.edge_cache = edge_cache_load();
        pw.step_vehicle(id, dt, &*soup, &mut tf_core::physics::host::GameRules, &mut hooks);
        edge_cache_store(pw.edge_cache);
        return;
    }
    let ids: Vec<tf_core::physics::BodyId> = taken.iter().map(|t| t.0).collect();
    {
        let mut other_hooks: Vec<CarIsland<'_, F24, super::driving::LabCarWorld>> = taken.iter_mut().map(|(_, c)| CarIsland::new(&mut c.sim, &*c.world)).collect();
        let mut list: Vec<(tf_core::physics::BodyId, &mut dyn VehicleHooks)> = vec![(id, &mut hooks as &mut dyn VehicleHooks)];
        for (o, h) in ids.iter().zip(other_hooks.iter_mut()) {
            list.push((*o, h as &mut dyn VehicleHooks));
        }
        pw.edge_cache = edge_cache_load();
        pw.step_vehicles(dt, &*soup, &mut tf_core::physics::host::GameRules, &mut list);
        edge_cache_store(pw.edge_cache);
    }
    *co_steps += 1;
    for (o, c) in taken {
        let steps = co_stepped.get(&o.0).filter(|e| e.0 == now).map_or(0, |e| e.1) + 1;
        co_stepped.insert(o.0, (now, steps, c.sim.clone()));
        cars.insert(o.0, c);
    }
}

/// A car's tick start: the result of physics steps another car ran for it in this tick (see [`Props::cars`]), adopted;
/// returns how many of its own physics steps that replaces.
pub fn adopt_co_step(props: &mut Props, car_body: Option<tf_core::physics::BodyId>, sim: &mut tf_core::car::CarSim, now: f64) -> u32 {
    let Some(id) = car_body else { return 0 };
    match props.co_stepped.remove(&id.0) {
        Some((t, steps, copy)) if t == now => {
            *sim = *copy;
            props.co_step_adoptions += 1;
            steps
        }
        _ => 0,
    }
}

/// A car's tick end: its copy for co-stepping (see [`Props::cars`]).
pub fn publish_car(props: &mut Props, car_body: Option<tf_core::physics::BodyId>, sim: &tf_core::car::CarSim, world: &std::sync::Arc<super::driving::LabCarWorld>, now: f64) {
    if let Some(id) = car_body {
        props.cars.insert(id.0, CoCar { sim: Box::new(sim.clone()), world: world.clone(), published: now });
    }
}

/// The air sphere's contact loop 0x42b7b0 (vehicle-physics.md "VEH-18" V18.3), player only, after the step that made
/// the contacts: any contact restarts the 2 s strike timer; per logged point (at most 4) effects 1 m back toward the
/// aircraft (heli: DamageSparks1 120/s + CarSmoke1 30/s; jet: CarSmoke1 + CarFire1 30/s); a jet whose contact normal
/// (into the surface) is within 60 degrees of its velocity presses transform on the next tick. Heli (0x42b540):
/// while the timer runs, six rotor-ring points (0, 2.75, 9 + 0.75 i) spun at clock x 200 x c_i + 150 i degrees,
/// tilted 5 degrees, DamageSparks1 240/s each [LAB: the hull rows are the flight's right / up / forward, no bank];
/// plus the blade-tip building-damage request (tf_core::building::blade_tip) for the building host.
fn air_contacts(props: &mut Props, control: &mut Control, dt: f32) {
    // The player hull's impact sum H+0x3c (0x50a620: closing speeds of this step's contacts) and the sound pass
    // 0x4f3320 of the next step: sum > 1 with the cooldown H+0x92 run out plays SFX_IMPACT_VEHICLE_LARGE_HARD (row 0x33)
    // at the hull, volume min(0.05 (sum - 1), 0.5); every step the sum stays >= 1 re-arms 25 / 256 s, so a scrape
    // plays once. [The scenery damage from 10 m/s is world: OUT.]
    if let Some(hull) = control.air_hull.filter(|_| control.air_hull_placed && !control.ai) {
        let mut sum = 0.0f32;
        let mut at = None;
        for c in props.contact_snapshot.iter().filter(|c| c.b == hull || c.a == Some(hull)) {
            let side = if c.b == hull { 1 } else { 0 };
            let (vs, vo) = (Vec3::from_array(c.velocity[side]), Vec3::from_array(c.velocity[1 - side]));
            for &(p, n) in &c.points {
                let n = Vec3::from_array(n) * if side == 1 { 1.0 } else { -1.0 };
                sum += (vs - vo).dot(n).max(0.0);
                at.get_or_insert(Vec3::from_array(p));
            }
        }
        if sum > 1.0 && control.air_hull_cooldown <= 0.0 {
            let volume = (0.05 * (sum - 1.0)).min(0.5);
            control.sfx_index_requests.push((0x33, mirror(at.unwrap_or(Vec3::ZERO)), volume));
            control.air_hull_sounds += 1;
        }
        if sum >= 1.0 {
            control.air_hull_cooldown = 25.0 / 256.0;
        } else {
            control.air_hull_cooldown -= dt;
        }
    }
    // The crashing hull's impact sum (0x50a620 H+0x3c): closing normal speeds of this step's contacts, > 1 explodes.
    if let Some((hull, _)) = control.air_crash {
        let mut sum = 0.0f32;
        for c in props.contact_snapshot.iter().filter(|c| c.b == hull || c.a == Some(hull)) {
            let side = if c.b == hull { 1 } else { 0 };
            let (vs, vo) = (Vec3::from_array(c.velocity[side]), Vec3::from_array(c.velocity[1 - side]));
            for &(_, n) in &c.points {
                // Normals run from B into A: into the other body for side B, negated for side A.
                let n = Vec3::from_array(n) * if side == 1 { 1.0 } else { -1.0 };
                sum += (vs - vo).dot(n).max(0.0);
            }
        }
        control.air_crash_touch = sum > 1.0;
    }
    // Out of flight: the sphere leaves the world (0x42b4f0) - parked frozen and asleep - and is placed again when
    // the next flight starts.
    if control.flight.is_none() || control.ai {
        if let (Some(id), Some((world, _))) = (control.air_sphere.filter(|_| control.air_sphere_placed), props.world.as_mut()) {
            retire(world, id, 2000);
            control.air_sphere_placed = false;
        }
        return;
    }
    let (Some(sphere), Some((spec, air))) = (control.air_sphere, control.flight) else { return };
    let mut fx: Vec<super::actor::Fx> = Vec::new();
    // The step's contacts of the sphere (it is B of its static pair: normals point from it into the level).
    let mut points: Vec<([f32; 3], Vec3)> = Vec::new();
    for c in props.contact_snapshot.iter().filter(|c| c.b == sphere || c.a == Some(sphere)) {
        let sign = if c.b == sphere { 1.0 } else { -1.0 };
        for &(p, n) in &c.points {
            if points.len() < 4 {
                points.push((p, Vec3::from_array(n) * sign));
            }
        }
    }
    control.air_clock += dt;
    // 0x42b540 returns for jets (0x42b551) before the count-down, so a jet's strike timer stays at 2 s after its
    // first contact (live batch 57: A+0x22a = 512 for minutes) [Observed]; nothing reads it for jets.
    if !spec.jet && control.air_strike > 0.0 {
        control.air_strike -= dt;
        // Rate 240 x clamp(2 t, 0, 1) with t the decremented timer in 1/256 s (0x42b5b0..0x42b5ec): 240 while any
        // time is left, 0 on the frame it runs out (live: one rate-0 call per point at the end) [Observed].
        let ring_rate = 240.0 * (512.0 * control.air_strike).clamp(0.0, 1.0);
        let up = air.forward.cross(air.right).normalize_or(Vec3::Y);
        let c = [1.0f32, -1.2, 0.6, -0.75, 0.8, -1.05];
        for (i, ci) in c.iter().enumerate() {
            let a = ((control.air_clock * 200.0 * ci + 150.0 * i as f32).rem_euclid(360.0)).to_radians();
            let local = Vec3::new(0.0, 2.75, 9.0 + 0.75 * i as f32);
            let spin = Quat::from_rotation_y(a) * Quat::from_rotation_x(5f32.to_radians());
            let hull = |v: Vec3| air.right * v.x + up * v.y + air.forward * v.z;
            let at = air.position + hull(spin * local);
            // 0x41f730(0x1c, rate, &pos, &M): M = the spun ring matrix RotY . RotX(5) . hull, which turns each
            // spark's start offset and velocity (live batch 60: framed emitter, 6 points at 240/s) [Observed].
            let mut spark = super::actor::Fx::rate("DamageSparks1", mirror(at), ring_rate);
            spark.frame = Some([hull(spin * Vec3::X), hull(spin * Vec3::Y), hull(spin * Vec3::Z)]);
            // Rate 0 is eps natively (0x651490): nothing is emitted, so the call is skipped.
            if ring_rate > 0.0 {
                fx.push(spark);
            }
        }
        // Blade tip (0x42b77f..0x42b79d): one building-damage request of radius 5 every frame the timer runs.
        let mut tip = tf_core::building::blade_tip(control.air_clock, air.position, |v| air.right * v.x + up * v.y + air.forward * v.z);
        tip.centre = mirror(tip.centre);
        control.building_requests.push(tip);
    }
    if !points.is_empty() {
        control.air_strike = 2.0;
        control.air_contact_steps += 1;
        let v = air.velocity.normalize_or_zero();
        let mut nose = false;
        for (p, n) in points {
            let p = Vec3::from_array(p);
            let e = p - (p - air.position).normalize_or_zero();
            if spec.jet {
                fx.push(super::actor::Fx::rate("CarSmoke1", mirror(e), 30.0));
                fx.push(super::actor::Fx::rate("CarFire1", mirror(e), 30.0));
                nose |= n.dot(v) > 0.5;
            } else {
                fx.push(super::actor::Fx::rate("DamageSparks1", mirror(e), 120.0));
                fx.push(super::actor::Fx::rate("CarSmoke1", mirror(e), 30.0));
            }
        }
        if nose && !control.ai {
            control.air_nose_transform = true;
            control.air_nose_presses += 1;
        }
    }
    control.particle_starts.extend(fx);
}

/// One entity contact through 0x4f3140 (vehicle-effects.md 4b): relative velocity v with |v|^2 > 1, n from the surface
/// toward the body, d = -(n . v), k = round(clamp(2d, 1, 10)); sliding (|v - n(n . v)| > |2d|) emits CarSparks1 at
/// 2k per second, else CarImpact1 at k, at the point (native frame in, lab Fx out). Resting contacts emit nothing.
fn contact_effect(point: Vec3, n: Vec3, v: Vec3, out: &mut Vec<super::actor::Fx>, counts: &mut (u32, u32)) {
    if !(v.length_squared() > 1.0) {
        return;
    }
    let d = -n.dot(v);
    let k = (2.0 * d).clamp(1.0, 10.0).round();
    let tangential = (v - n * n.dot(v)).length();
    if tangential > (2.0 * d).abs() {
        out.push(super::actor::Fx::rate("CarSparks1", mirror(point), 2.0 * k));
        counts.0 += 1;
    } else {
        out.push(super::actor::Fx::rate("CarImpact1", mirror(point), k));
        counts.1 += 1;
    }
}

/// The entity contact list 0x4fa960 (at most 4 contacts per record per frame) and its effects 0x4f3140, for every
/// awake, unfrozen world body (props and vehicle mirrors; character capsules are frozen, creatures skip it) and each
/// car's own static contacts. Returns the world bodies' effects; the cars' go to their own actor.
fn contact_effects(world: &tf_core::physics::World, log: &[tf_core::physics::world::ContactBuild], control: &mut Control, ai: &mut super::actors::AiActors) -> (Vec<super::actor::Fx>, (u32, u32)) {
    let mut counts = (0, 0);
    let mut seen: std::collections::BTreeMap<u32, u8> = Default::default();
    let mut out = Vec::new();
    for c in log {
        for side in 0..2usize {
            // Normals run from B into A: toward A for side 0, toward B (negated) for side 1.
            let (me, other, sign) = match (side, c.a) {
                (0, Some(a)) => (a, Some(c.b), 1.0),
                (0, None) => continue,
                _ => (c.b, c.a, -1.0),
            };
            let body = world.body(me);
            if body.is_frozen() || body.is_asleep() {
                continue;
            }
            let slot = seen.entry(me.0).or_default();
            for &(point, normal) in &c.points {
                if *slot >= 4 {
                    break;
                }
                *slot += 1;
                let vs = Vec3::from_array(c.velocity[side]);
                let vo = other.map_or(Vec3::ZERO, |_| Vec3::from_array(c.velocity[1 - side]));
                contact_effect(Vec3::from_array(point), Vec3::from_array(normal) * sign, vs - vo, &mut out, &mut counts);
            }
        }
    }
    let drain = |c: &mut Control, counts: &mut (u32, u32)| {
        let Some(sim) = c.car.as_mut() else { return };
        let list = std::mem::take(&mut sim.static_contacts);
        let mut fx = Vec::new();
        for (point, normal, v) in list.into_iter().take(4) {
            contact_effect(Vec3::from_array(point), Vec3::from_array(normal), Vec3::from_array(v), &mut fx, counts);
        }
        c.particle_starts.extend(fx);
    };
    drain(control, &mut counts);
    for a in ai.actors.iter_mut() {
        drain(&mut a.control, &mut counts);
    }
    (out, counts)
}

/// Run-over (COLL-12, thrown-collision.md 2 and 5) for every car-vs-capsule contact of this step: per pair the
/// largest closing normal speed s = (v_car - v_robot) . n (n from the car to the robot); s < 10 -> nothing (the
/// creature filter drops plain bumps); then the run-over override needs a car of the other team [LAB team model:
/// the player against everyone else], not mid-transform, |v_robot| <= |v_car|; s_ro = |v_robot - v_car| x
/// clamp(MASS_car / MASS_robot, 0.25, 4) against the car's lightwobble / stepback thresholds -> 33 / 34 / 35. Within
/// Delivered like a thrown hit at the contact point; actors keep the largest hit per ~0.2 s through their own
/// collision merge window (actor.rs apply_hits: 51 ticks of 1/256 s, a larger damage refunds the smaller one). The
/// lab NPC (key 2, its own damage host) keeps a level-only window here [LAB: no refund].
fn runovers(props: &mut Props, control: &mut Control, ai: &mut super::actors::AiActors, dt: f32) {
    for w in props.runover_window.values_mut() {
        w.0 -= dt;
    }
    props.runover_window.retain(|_, w| w.0 > 0.0);
    let Some((world, _)) = props.world.as_mut() else { return };
    // Contact builds of this tick (the car's own island step and the scene step), velocities before the solve.
    let log = std::mem::take(&mut world.contact_log);
    let world = &*world;
    let (fx, counts) = contact_effects(world, &log, control, ai);
    // Thrown props touching a character capsule: natively the thrown hit is decided on the contact itself (0x50a620
    // per contact pair, thrown-collision.md 2), so a contact that deflects the prop counts even when the prop's centre
    // never comes within the geometric reach (capsule friction 0.5 deflects it earlier than a frictionless one).
    props.thrown_touches.clear();
    for c in &log {
        for (i, pr) in props.props.iter().enumerate().filter(|(_, p)| p.thrown && !p.held) {
            let Some(id) = pr.body else { continue };
            let other = if c.b == id { c.a } else if c.a == Some(id) { Some(c.b) } else { None };
            if let Some(key) = other.and_then(|o| props.capsules.iter().find(|(_, v)| **v == o).map(|(k, _)| *k)) {
                props.thrown_touches.push((i, key));
            }
        }
    }
    // Cars: (key, body, thresholds, the vehicle actor's MASS def+0x14).
    let mut cars: Vec<(u32, tf_core::physics::BodyId, [f32; 5], f32)> = Vec::new();
    if let Some(cb) = control.car_body.filter(|_| control.enabled && control.phase == "vehicle" && control.car.is_some()) {
        cars.push((0, cb, control.runover, control.mass));
    }
    for (i, a) in ai.actors.iter().enumerate() {
        if let Some(cb) = a.control.car_body.filter(|_| a.control.enabled && a.control.phase == "vehicle" && a.control.car.is_some()) {
            cars.push((10 + i as u32, cb, a.control.runover, a.control.mass));
        }
    }
    let mut hits: Vec<(u32, u32, Vec3, f32, f32, u8)> = Vec::new();
    for &(car_key, cb, thr, car_mass) in &cars {
        for (&victim, &cap) in &props.capsules {
            if victim == car_key {
                continue;
            }
            let (car, robot) = (world.body(cb), world.body(cap));
            let towards = Vec3::from_array(robot.com) - Vec3::from_array(car.com);
            let mut best: Option<(f32, Vec3, Vec3, Vec3)> = None;
            for c in log.iter().filter(|c| (c.a == Some(cb) && c.b == cap) || (c.a == Some(cap) && c.b == cb)) {
                let (vc, vr) = if c.a == Some(cb) { (c.velocity[0], c.velocity[1]) } else { (c.velocity[1], c.velocity[0]) };
                let (vc, vr) = (Vec3::from_array(vc), Vec3::from_array(vr));
                for &(point, normal) in &c.points {
                    let mut n = Vec3::from_array(normal);
                    if n.dot(towards) < 0.0 {
                        n = -n;
                    }
                    let s = (vc - vr).dot(n);
                    if best.is_none_or(|b| s > b.0) {
                        best = Some((s, Vec3::from_array(point), vc, vr));
                    }
                }
            }
            let Some((s, point, vc, vr)) = best else { continue };
            if std::env::var_os("TF_RUNOVER_TRACE").is_some() {
                eprintln!("RUNOVER car={car_key} victim={victim} s={s:.2} vc={vc:?} vr={vr:?}");
            }
            if s < 10.0 {
                continue;
            }
            let other_team = (car_key == 0) != (victim == 0);
            if !other_team || vr.length() > vc.length() {
                continue;
            }
            // MASS of both actors (def+0x14; the capsule body carries the robot's), not the car body's mass.
            let ratio = (car_mass / robot.mass.max(1e-6)).clamp(0.25, 4.0);
            let s_ro = (vr - vc).length() * ratio;
            let level = if s_ro < thr[1] { 33 } else if s_ro < thr[2] { 34 } else { 35 };
            hits.push((car_key, victim, mirror(point), s, s_ro, level));
        }
    }
    props.contact_effects.0 += counts.0;
    props.contact_effects.1 += counts.1;
    control.particle_starts.extend(fx);
    for (car_key, victim, point, s, s_ro, level) in hits {
        if victim == 2 {
            if props.runover_window.get(&victim).is_some_and(|w| level <= w.1) {
                continue;
            }
            props.runover_window.insert(victim, (0.199, level));
        }
        let impact = match level {
            33 => "IMPACT_RUNOVERCOLLISION_MIN",
            34 => "IMPACT_RUNOVERCOLLISION_MED",
            _ => "IMPACT_RUNOVERCOLLISION_MAX",
        };
        props.runovers += 1;
        props.last_runover = Some((car_key, victim, s, s_ro, impact.into()));
        match victim {
            0 => control.incoming.push((impact.into(), point, 0)),
            2 => control.npc_projectile_hits.push((impact.into(), 1.0, point)),
            k => {
                if let Some(a) = ai.actors.get_mut((k - 10) as usize) {
                    a.control.incoming.push((impact.into(), point, 0));
                }
            }
        }
    }
    props.contact_snapshot = log;
}

/// The capsule key of an actor index (0 player, 1.. AI actor i - 1).
pub fn capsule_key(actor_index: usize) -> u32 {
    if actor_index == 0 { 0 } else { 10 + actor_index as u32 - 1 }
}

/// Props the character with capsule `key` must not collide with (its grabber-ignore links).
pub fn ignored_by(props: &Props, key: u32) -> Vec<u32> {
    props.props.iter().enumerate().filter(|(_, p)| p.grabber.is_some_and(|(k, _)| k == key)).map(|(i, _)| i as u32).collect()
}

/// The grabber-ignore tick 0x407e30 for every released prop: the no-collide pair with the grabber's capsule exists
/// while the link lives; the timer runs down from 0.01, an exact 0 waits one more frame (0.001), and below 0 the
/// link ends when the object touches no body [INFERRED: "the record's last-contact body" = a live contact joint
/// with another body; the static ground does not count], else it re-arms 0.001.
fn grabber_ignore(props: &mut Props, dt: f32) {
    let Props { props: list, world, capsules, .. } = props;
    let Some((world, _)) = world.as_mut() else { return };
    for p in list.iter_mut() {
        let Some((key, t)) = p.grabber else { continue };
        let (Some(id), Some(&cap)) = (p.body, capsules.get(&key)) else {
            if p.held {
                p.grabber = None;
            }
            continue;
        };
        world.add_no_collide(id, cap);
        match ignore_step(t, dt, || world.touches_body(id, Some(cap))) {
            Some(t) => p.grabber = Some((key, t)),
            None => {
                world.remove_no_collide(id, cap);
                p.grabber = None;
            }
        }
    }
}

/// One tick of the grabber-ignore timer `A+0x404` (0x407e30), shared by props and thrown creatures (creature.rs):
/// down by dt while positive, an exact 0 waits one more frame (0.001), below 0 the link ends unless the two bodies
/// still touch (then 0.001 again). None = the no-collide pair ends.
pub fn ignore_step(mut t: f32, dt: f32, touching: impl FnOnce() -> bool) -> Option<f32> {
    if t > 0.0 {
        t -= dt;
    }
    if t > 0.0 {
        Some(t)
    } else if t == 0.0 || touching() {
        Some(0.001)
    } else {
        None
    }
}

/// An on-foot character for the car's world: (key, centre and velocity in the lab frame, radius, segment half, MASS,
/// group 1 player / 2 AI, material friction). None in vehicle form (the capsule is removed, 0x416d80), and while
/// carried as a creature (the body leaves world collision at the grab, 0x622530).
///
/// Friction of the capsule material A+0xa20 (slot +0, set through 0x623760) as the scene step sees it [Observed]: the
/// creation writes 0.0 (0x4295a1), but every actor tick 0x472560 rewrites 0.5 (0x4725fd, after the form transfer),
/// then the wall driver 0x463700 writes 10.0 while it holds a wall (0x4638c4, gravity off) [per tick: INFERRED], and
/// the landing routine 0x423720 (0x4726bd, later in the same tick) writes 0.0 while the launch bit A+0x628 0x200000
/// is set (jump launch until grounded after 0.25 s, traversal.md "Launch lifetime"). State 0 init, the death init and
/// the wall leave also write 0.5. The pair friction is min(A, B), so a car body (0.25) is no longer frictionless
/// against a standing robot (run log 370 correction of COLL-12's "friction 0").
fn on_foot(key: u32, c: &Control) -> Option<(u32, Vec3, Vec3, f32, f32, f32, u8, f32)> {
    if !c.enabled || c.creature.held || c.car.is_some() || c.flight.is_some() || matches!(c.phase.as_str(), "vehicle" | "vehicle_land" | "to_vehicle") {
        return None;
    }
    let m = c.mover?;
    // An AI corpse from a direct lethal hit is in group 6 (0x464ce5; the player pair 0x4f26f0 is implied by the filter).
    let group = if c.ai && c.corpse_group && c.phase == "death" { 6 } else if c.ai { 2 } else { 1 };
    let launched = c.jump.as_ref().is_some_and(|j| j.grace.active);
    let friction = if launched { 0.0 } else if c.climb.is_some() { 10.0 } else { 0.5 };
    Some((key, m.position, m.velocity, m.profile.radius, m.profile.half_segment, c.mass, group, friction))
}

/// The controller-update side of COLL-12 (0x416f00) for every on-foot character: add the capsule on first sight,
/// place it at the controller with the solved velocity, park it (frozen, asleep, out of reach) otherwise.
fn sync_capsules(props: &mut Props, characters: &[(u32, Vec3, Vec3, f32, f32, f32, u8, f32)]) {
    let Props { world, capsules, capsule_materials, .. } = props;
    let Some((world, _)) = world.as_mut() else { return };
    for &(key, at, v, radius, half, mass, group, friction) in characters {
        let material = *capsule_materials.entry(key).or_insert_with(|| world.add_material(tf_core::physics::Material { friction: 0.0, ..Default::default() }));
        // TF_CAPSULE_FRICTION=<f>: diagnostic override of every capsule's friction (LAB probe).
        world.material_mut(material).friction = std::env::var("TF_CAPSULE_FRICTION").ok().and_then(|v| v.parse().ok()).unwrap_or(friction);
        let (p, v) = (mirror(at).to_array(), mirror(v).to_array());
        let id = *capsules.entry(key).or_insert_with(|| world.add_kinematic_capsule(radius, half, mass.max(1.0), group, material, p));
        // The group can change after creation (an AI corpse, 0x464ce5); contact builds re-test the filter.
        world.body_mut(id).shape.group = group;
        // A creature proxy for the ram pass (E+0x44 = 4); the knock condition holds for the player's robot on foot.
        let r = world.record_mut(id);
        r.kind = tf_core::physics::ram::KIND_CREATURE;
        r.knockable_actor = key == 0;
        world.place_kinematic(id, p, v);
    }
    for (key, id) in capsules.iter() {
        if !characters.iter().any(|c| c.0 == *key) {
            retire(world, *id, 1000 + *key as usize);
        }
    }
}

/// The free prop bodies as solver candidates (lab frame): each box shape (rows x half extents), or each child of a
/// compound list (box, capsule, sphere), with the prop index as the body handle.
pub fn candidate_shapes(props: &Props) -> Vec<tf_core::solver::DynamicShape> {
    use tf_core::physics::compound::ChildShape;
    use tf_core::solver::DynamicShape;
    let Some((world, _)) = props.world.as_ref() else { return Vec::new() };
    let v = |a: [f32; 3]| mirror(Vec3::from_array(a));
    let boxed = |m: &[f32; 16], h: [f32; 3], i: u32| {
        let axes = [0, 1, 2].map(|r| mirror(Vec3::new(m[4 * r], m[4 * r + 1], m[4 * r + 2]) * h[r]));
        DynamicShape::body_box(mirror(Vec3::new(m[12], m[13], m[14])), axes, i)
    };
    let mut out = Vec::new();
    for (i, p) in props.props.iter().enumerate() {
        let Some(id) = p.body.filter(|_| !p.held) else { continue };
        let b = world.body(id);
        let i = i as u32;
        match &b.list {
            None => out.push(boxed(&b.shape.matrix, b.shape.half, i)),
            Some(list) => {
                for child in &list.children {
                    out.push(match &child.shape {
                        ChildShape::Box(s) => boxed(&s.matrix, s.half, i),
                        ChildShape::Capsule(c) => DynamicShape::body_capsule(v(c.p0), v(c.p1), c.radius, i),
                        ChildShape::Sphere(s) => DynamicShape::body_capsule(v(s.centre), v(s.centre), s.radius, i),
                        // A kd-mesh child (CURRGEN PO_treeNorLrg's root flare): how the character sweep treats it is
                        // not decoded [OPEN, COLL-5 note]; counted, not swept.
                        ChildShape::Mesh(_) => {
                            MESH_CHILDREN_SKIPPED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            continue;
                        }
                    });
                }
            }
        }
    }
    // Car bodies (group 2) are candidates too (0x620060 keeps every rigid-body owner; the game filter lets player group 1
    // and AI group 2 collide with cars) [Observed, character-solver.md e]. Parked mirrors (out of the world) are skipped.
    for id in world.vehicle_bodies() {
        let b = world.body(id);
        if b.matrix[12] < -9000.0 {
            continue;
        }
        let tag = VEHICLE_TAG | id.0;
        match &b.list {
            None => out.push(boxed(&b.shape.matrix, b.shape.half, tag)),
            Some(list) => {
                for child in &list.children {
                    if let ChildShape::Box(s) = &child.shape {
                        out.push(boxed(&s.matrix, s.half, tag));
                    }
                }
            }
        }
    }
    out
}

/// The capsule / triangle contact generator's edge-start cache is one global table natively (0x2bf2c28[32]),
/// shared by every character controller query and every rigid-body capsule child (character-solver.md 9a): it
/// orders the three edge axes and so decides exact penetration ties only. The lab keeps that one table here and
/// threads it through every user in frame order (the player's, the AI actors' and the NPC's solves, the car
/// steps, then the world step) [Observed rule; COLL-4]. Starts zeroed, as the native BSS.
static EDGE_CACHE: std::sync::Mutex<[u8; 32]> = std::sync::Mutex::new([0; 32]);

pub fn edge_cache_load() -> [u8; 32] {
    *EDGE_CACHE.lock().expect("edge cache")
}

pub fn edge_cache_store(c: [u8; 32]) {
    *EDGE_CACHE.lock().expect("edge cache") = c;
}

/// Candidate body tag of a car mirror (the low bits are its physics body index).
pub const VEHICLE_TAG: u32 = 0x4000_0000;

/// Deepest-contact helper 0x624020 (native frame): the character capsule grown by margin + 0.001 against the body's
/// shape (each child of a list) through the generic pair; the deepest point wins (strictly greater, the list head on
/// ties). Normals point from the body towards the capsule.
fn deepest_contact(world: &tf_core::physics::World, id: tf_core::physics::BodyId, c: &tf_core::solver::BodyContact) -> Option<(Vec3, Vec3)> {
    use tf_core::physics::compound::{CapsuleShape, ChildShape};
    use tf_core::physics::narrow::{generic, NarrowCtx, NarrowStats, Owner, ShapeRef};
    let mut capsule = CapsuleShape::new(c.radius + (c.margin + 0.001), c.half_segment);
    let at = mirror(c.position);
    let mut m = tf_core::physics::math::IDENTITY;
    m[12] = at.x;
    m[13] = at.y;
    m[14] = at.z;
    capsule.set_matrix(&m);
    let a = ShapeRef::Capsule(&capsule, Owner::Node(u32::MAX));
    let (mut stats, mut cache) = (NarrowStats::default(), [0u8; 32]);
    let mut ctx = NarrowCtx { stats: &mut stats, edge_cache: &mut cache, meshes: &world.meshes, query_mask: world.query_mask };
    let mut points = Vec::new();
    let b = world.body(id);
    match &b.list {
        None => generic(a, ShapeRef::Box(&b.shape, Owner::Shape(id)), &mut points, &mut ctx),
        Some(list) => {
            for (n, child) in list.children.iter().enumerate() {
                let o = Owner::Child(id, n as u16);
                let s = match &child.shape {
                    ChildShape::Box(s) => ShapeRef::Box(s, o),
                    ChildShape::Capsule(s) => ShapeRef::Capsule(s, o),
                    ChildShape::Sphere(s) => ShapeRef::Sphere(s, o),
                    ChildShape::Mesh(s) => ShapeRef::Mesh(s, o),
                };
                generic(a, s, &mut points, &mut ctx);
            }
        }
    }
    let mut best: Option<&tf_core::physics::ContactPoint> = None;
    for p in &points {
        if best.is_none_or(|b| p.depth > b.depth) {
            best = Some(p);
        }
    }
    best.map(|p| (Vec3::from_array(p.point), Vec3::from_array(p.normal)))
}

/// Add force 0x625740: F to the force accumulator, (point - com) x F to the torque accumulator.
fn add_force_at(b: &mut tf_core::physics::Body, f: Vec3, point: Vec3) {
    let r = point - Vec3::from_array(b.com);
    let t = r.cross(f);
    for k in 0..3 {
        b.force[k] += f[k];
        b.torque[k] += t[k];
    }
}

/// The push callback 0x416940 for a prop hit (native frame), after the same-actor and static gates (held props
/// have no body): deepest contact (else the body origin and the sweep normal), the speed gate |v| > 1e-4, the force
/// F = 2 MASS min(0, vx nx + vz nz) n, unfreeze (motion and accumulators zeroed) unless held, then the force at the
/// point and a wake unless the body is still frozen or thrown. Returns the force applied, if any.
fn push_callback(world: &mut tf_core::physics::World, id: tf_core::physics::BodyId, c: &tf_core::solver::BodyContact, mass: f32, stats: &mut u32) -> Option<Vec3> {
    let (point, n) = match deepest_contact(world, id, c) {
        Some(found) => found,
        None => {
            *stats += 1;
            let m = world.matrix(id);
            (Vec3::new(m[12], m[13], m[14]), mirror(c.normal))
        }
    };
    let v = mirror(c.velocity);
    if !((v.x * v.x + v.y * v.y + v.z * v.z).sqrt() > 1e-4) {
        return None;
    }
    let k = 2.0 * mass;
    let d = ((k * v.x) * n.x + (0.0 * k) * n.y) + (k * v.z) * n.z;
    let f = n * d.min(0.0);
    let b = world.body_mut(id);
    if b.is_frozen() {
        b.v = [0.0; 3];
        b.w = [0.0; 3];
        b.force = [0.0; 3];
        b.torque = [0.0; 3];
        b.flags &= !tf_core::physics::phys_flags::FROZEN;
    }
    if b.is_frozen() || b.entity_thrown {
        return None;
    }
    add_force_at(b, f, point);
    world.wake(id);
    Some(f)
}

/// The step-down callback 0x4168b0 (native frame): a body that is neither held nor frozen and touches the grown
/// capsule is pressed down at the deepest contact with F = (-n.x, -n.y m_body 19.6 x 2, -n.z) and woken. The
/// character is not carried.
fn press_callback(world: &mut tf_core::physics::World, id: tf_core::physics::BodyId, c: &tf_core::solver::BodyContact) -> bool {
    if world.body(id).is_frozen() {
        return false;
    }
    let Some((point, n)) = deepest_contact(world, id, c) else { return false };
    let m = world.body(id).mass;
    let f = Vec3::new(-n.x, -n.y * ((m * 19.6) * 2.0), -n.z);
    world.wake(id);
    add_force_at(world.body_mut(id), f, point);
    true
}

/// Push 0x416940 / press 0x4168b0 forces for a car body (native frame), computed on its mirror without touching it:
/// (force, world point). Same rules as for a prop (the car mirror is never frozen or thrown while it is a car).
fn vehicle_force(world: &tf_core::physics::World, id: tf_core::physics::BodyId, c: &tf_core::solver::BodyContact, mass: Option<f32>) -> Option<(Vec3, Vec3)> {
    match mass {
        Some(mass) => {
            let (point, n) = deepest_contact(world, id, c).unwrap_or_else(|| {
                let m = world.matrix(id);
                (Vec3::new(m[12], m[13], m[14]), mirror(c.normal))
            });
            let v = mirror(c.velocity);
            if !((v.x * v.x + v.y * v.y + v.z * v.z).sqrt() > 1e-4) {
                return None;
            }
            let k = 2.0 * mass;
            let d = ((k * v.x) * n.x + (0.0 * k) * n.y) + (k * v.z) * n.z;
            Some((n * d.min(0.0), point))
        }
        None => {
            let (point, n) = deepest_contact(world, id, c)?;
            let m = world.body(id).mass;
            Some((Vec3::new(-n.x, -n.y * ((m * 19.6) * 2.0), -n.z), point))
        }
    }
}

/// Applies every actor's solve callbacks of the last tick to the prop bodies (COLL-1), before the physics step.
fn apply_character_contacts(props: &mut Props, actors: &mut [(&mut Control, f32)]) {
    let Props { props: list, world, push_contacts, pushes, presses, push_no_point, max_push_dv, vehicle_contacts, vehicle_pushes, .. } = props;
    let Some((world, _)) = world.as_mut() else { return };
    // Car hits first collect (mirror body, force, point); the owner's car simulation takes them below.
    let mut car_forces: Vec<(u32, Vec3, Vec3)> = Vec::new();
    for (control, mass) in actors.iter_mut() {
        for c in std::mem::take(&mut control.body_contacts) {
            if let Some(i) = c.shape.body.filter(|i| i & VEHICLE_TAG != 0) {
                *vehicle_contacts += 1;
                let id = tf_core::physics::BodyId(i & !VEHICLE_TAG);
                if let Some((f, at)) = vehicle_force(world, id, &c, Some(*mass)) {
                    car_forces.push((id.0, f, at));
                }
                continue;
            }
            let Some(p) = c.shape.body.and_then(|i| list.get(i as usize)) else { continue };
            let Some(id) = p.body.filter(|_| !p.held) else { continue };
            *push_contacts += 1;
            if let Some(f) = push_callback(world, id, &c, *mass, push_no_point) {
                *pushes += 1;
                let dv = f.length() * world.body(id).inv_mass / 60.0;
                *max_push_dv = max_push_dv.max(dv);
            }
        }
        for c in std::mem::take(&mut control.body_presses) {
            if let Some(i) = c.shape.body.filter(|i| i & VEHICLE_TAG != 0) {
                *vehicle_contacts += 1;
                let id = tf_core::physics::BodyId(i & !VEHICLE_TAG);
                if let Some((f, at)) = vehicle_force(world, id, &c, None) {
                    car_forces.push((id.0, f, at));
                }
                continue;
            }
            let Some(p) = c.shape.body.and_then(|i| list.get(i as usize)) else { continue };
            let Some(id) = p.body.filter(|_| !p.held) else { continue };
            if press_callback(world, id, &c) {
                *presses += 1;
            }
        }
    }
    for (k, f, at) in car_forces {
        // 0x625740 on the car's own rigid body (the mirror is overwritten from the car every step), queued for every car
        // frame of the owner's next tick (Control::car_pushes).
        if let Some((c, _)) = actors.iter_mut().find(|(c, _)| c.car.is_some() && c.car_body.is_some_and(|b| b.0 == k)) {
            c.car_pushes.push((f.to_array(), at.to_array()));
            *vehicle_pushes += 1;
        }
    }
}

impl Props {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({
            "props": self.props.iter().map(|p| serde_json::json!({"id": p.ty.global_id, "name": p.ty.name, "kind": format!("{:?}", p.ty.kind), "mass": p.ty.mass, "position": p.position.to_array(), "home": p.home.to_array(), "held": p.held, "thrown": p.thrown, "resting": p.resting})).collect::<Vec<_>>(),
            "throws": self.throws, "drops": self.drops, "knock_releases": self.knock_releases, "knock_health_zero": self.knock_health_zero, "thrown_contacts": self.thrown_contacts, "thrown_hits": self.thrown_hits, "thumps": self.thumps, "blasted": self.blasted, "rams": self.rams, "ram_unpins": self.ram_unpins, "ram_car_pushes": self.ram_car_pushes, "ram_knocks": self.ram_knocks, "ram_inferred_closest": self.ram_inferred_closest, "ram_creature_skips": self.ram_creature_skips, "pinned_spawns": self.pinned_spawns, "blast_unpins": self.blast_unpins, "contact_unpins": self.world.as_ref().map_or(0, |(w, _)| w.stats.contact_unpins), "max_blast_dv": self.max_blast_dv, "melee": {"hits": self.melee_hits, "pushes": self.melee_pushes, "unpins": self.melee_unpins, "asleep": self.melee_asleep, "skipped_released": self.melee_skipped_released, "max_dv": self.melee_max_dv}, "last_thrown": self.last_thrown, "max_throw_distance": self.max_throw_distance,
            "held_by_link": self.props.iter().filter(|p| p.held).count(), "error": self.error,
            "physics": self.world.as_ref().map(|(w, _)| serde_json::json!({"bodies": w.body_count(), "retired": self.retired, "stats": format!("{:?}", w.stats)})),
            "templates": self.templates,
            "contact_effects": {"sparks": self.contact_effects.0, "impacts": self.contact_effects.1},
            "car_vs_capsules": {"capsules": self.capsules.len(), "corpse_capsules": self.world.as_ref().map_or(0, |(w, _)| self.capsules.values().filter(|id| w.body(**id).shape.group == 6).count()), "contact_steps": self.capsule_car_contacts, "max_car_speed": self.capsule_car_speed, "runovers": self.runovers, "last_runover": self.last_runover},
            "character_push": {"contacts": self.push_contacts, "pushes": self.pushes, "presses": self.presses, "vehicle_contacts": self.vehicle_contacts, "vehicle_pushes": self.vehicle_pushes, "no_point": self.push_no_point, "max_dv": self.max_push_dv},
            "scope": "Real city PhysObjType records; props are bodies of the game's rigid-body engine (tf_core::physics) on the lab course",
        })
    }

    /// Nearest pickable prop in front of the actor and in reach (0x439c50 facing gate, 0x424c70).
    pub fn target(&self, position: Vec3, facing: Vec3, scale: f32, kinds: &[Kind]) -> Option<usize> {
        self.props
            .iter()
            .enumerate()
            .filter(|(_, p)| !p.held && p.ty.pickup_mode != 1 && kinds.contains(&p.ty.kind))
            .filter(|(_, p)| tf_core::pickup::in_front(position, facing, p.position) && tf_core::pickup::in_reach(position, facing, scale, p.position))
            .min_by(|a, b| (a.1.position - position).length().total_cmp(&(b.1.position - position).length()))
            .map(|(i, _)| i)
    }
}

/// Carry offset `A+0x1c0` for a prop with an authored pickup record: PickupRot (degrees, X then Y
/// then Z [INFERRED order]) and PickupOffset, authored in the native frame (mirrored here).
pub fn carry_offset(ty: &PhysObjType) -> Mat4 {
    let r = ty.pickup_rot * (std::f32::consts::PI / 180.0);
    let native = Mat4::from_translation(ty.pickup_offset) * Mat4::from_euler(EulerRot::XYZ, r.x, r.y, r.z);
    let s = Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0));
    s * native * s
}

/// Kd-mesh children the character sweep's candidate list left out (see `dynamic_shapes`).
pub static MESH_CHILDREN_SKIPPED: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

type SceneMeshes = Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>>;

/// Every scene's rigid-body block of a level (tf_formats::nu20::dyno) with its kind-5 mesh table.
fn level_blocks(source: &tf_source::GameSource, level: &str) -> Result<Vec<(tf_formats::nu20::dyno::DynoBlock, SceneMeshes)>, String> {
    let (scenes, _missing) = tf_source::scenes::scene_paths(source, level, tf_core::vehicle_dress::Detail::Low).map_err(|e| format!("{e:#}"))?;
    let mut out = Vec::new();
    for path in scenes {
        let bytes = source.read(&path).map_err(|e| format!("{path}: {e:#}"))?;
        if let Some(b) = tf_formats::nu20::dyno::parse(&bytes).map_err(|e| format!("{path}: {e}"))? {
            let meshes = tf_formats::nu20::kd_terrain::parse(&bytes).map_err(|e| format!("{path}: {e}"))?;
            out.push((b, meshes.map(|m| m.table.into_iter().map(std::sync::Arc::new).collect()).unwrap_or_default()));
        }
    }
    Ok(out)
}

/// The prop manager's template rule: a dynamic (flag 0x1) scene body named like the PhysObjType becomes
/// the prop's compound (children grown by 0.2, AABB-box inertia, record mass < 50 -> PhysObjType Mass).
fn prop_template(blocks: &[(tf_formats::nu20::dyno::DynoBlock, SceneMeshes)], ty: &PhysObjType) -> Result<Option<tf_core::physics::CompoundDesc>, String> {
    use tf_core::physics::{CompoundDesc, Primitive, PrimitiveKind};
    for (b, meshes) in blocks {
        let Some(i) = b.find(&ty.name).filter(|&i| b.bodies[i].flags & 1 != 0) else { continue };
        let mut prims = Vec::new();
        for p in b.body_primitives(i) {
            let kind = PrimitiveKind::from_record(p.kind, p.params).ok_or(format!("unknown primitive kind {}", p.kind))?;
            prims.push(Primitive { kind, local: p.matrix.map(|m| b.matrices[usize::from(m)]), mesh: p.mesh });
        }
        return CompoundDesc::level_prop_with_meshes(&prims, b.bodies[i].mass, ty.mass, meshes).map(Some).map_err(|e| format!("{e:?}"));
    }
    Ok(None)
}

fn mirror(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, -v.z)
}

/// The player car's ram pass 0x430b30 (VEH-4; tf_core::physics::ram, bit-exact with the EMU oracle in tf-tool
/// vehicle-ram-suite) on the props' rigid-body world: the car mirror and every driving AI car's mirror take their
/// cars' live state, the pass runs with the player car's words (ram enabled: the activation of a player-driven car),
/// and the velocities it wrote go back into the car simulations (an AI car's record speeds too). The pass unpins
/// pinned props ahead of the car (its unfreeze-ahead) and pushes props and other cars in the world's island order
/// (creature capsules: see below); a pushed prop is not woken (a sleeping prop keeps the velocity until something wakes its island).
/// [LAB] It runs in the props update after the car's tick, not between 0x4310b0 and nitro inside the vehicle update;
/// AI cars do not run it (gate A: not player-driven [INFERRED]).
fn ram_pass(control: &mut Control, props: &mut Props, ai: &mut super::actors::AiActors) {
    use tf_core::physics::ram::{KIND_VEHICLE, PushExit, RamWords};
    if control.ai || control.phase != "vehicle" {
        return;
    }
    let Some(car_id) = control.car_body else { return };
    let Some(sim) = control.car.as_mut() else { return };
    let Props { props: list, world, rams, ram_unpins, ram_car_pushes, ram_knocks, ram_inferred_closest, ram_creature_skips, .. } = props;
    let Some((world, _)) = world.as_mut() else { return };
    world.refresh_vehicle(car_id, &sim.vehicle_state());
    world.record_mut(car_id).kind = KIND_VEHICLE;
    for a in ai.actors.iter() {
        let c = &a.control;
        if let (Some(id), Some(other), true) = (c.car_body, c.car.as_ref(), c.enabled && c.phase == "vehicle") {
            world.refresh_vehicle(id, &other.vehicle_state());
            world.record_mut(id).kind = KIND_VEHICLE;
        }
    }
    let mut car = sim.ram_vehicle(car_id, RamWords::for_character(&control.character_name), true);
    // [LAB] Creature capsules are left out (counted): natively a creature proxy is rammed like a prop, but the lab's
    // capsules are kinematic (re-placed from the actor every tick) and the creature side (the player knock 0x404c80
    // with its 0.5 s push hold, an AI creature's proxy push) is not hosted, so only the car would lose its share.
    car.creatures = false;
    let log = world.ram_pass(&car);
    let (v, w) = world.velocity(car_id);
    sim.take_ram_push(v, w, None);
    *ram_unpins += log.unpins.len() as u32;
    *ram_knocks += log.knocks.len() as u32;
    *ram_inferred_closest += log.inferred_closest;
    *ram_creature_skips += log.creature_skips;
    for p in log.pushes.iter().filter(|p| p.exit == PushExit::Pushed) {
        *rams += 1;
        let (v, w) = world.velocity(p.target);
        if let Some(other) = ai.actors.iter_mut().find(|a| a.control.car_body == Some(p.target)).and_then(|a| a.control.car.as_mut()) {
            other.take_ram_push(v, w, Some(p.s));
            *ram_car_pushes += 1;
        }
        // The host copy of a pushed prop (read by later passes of this tick); the body itself already holds it.
        if let Some(prop) = list.iter_mut().find(|q| q.body == Some(p.target)) {
            prop.velocity = mirror(Vec3::from_array(v));
            prop.spin = mirror_spin(Vec3::from_array(w));
        }
    }
}

/// Angular velocity is a pseudovector: under the z mirror it maps to (-x, -y, z).
fn mirror_spin(w: Vec3) -> Vec3 {
    Vec3::new(-w.x, -w.y, w.z)
}

/// Native body rows (right / up / forward, row-vector convention) for a lab rotation: the mirrored
/// rotation S R S applied to the basis axes.
fn native_rows(r: Quat) -> [[f32; 3]; 3] {
    let n = Quat::from_xyzw(-r.x, -r.y, r.z, r.w);
    [(n * Vec3::X).to_array(), (n * Vec3::Y).to_array(), (n * Vec3::Z).to_array()]
}

/// Lab rotation from native body rows.
fn lab_rotation(rows: [Vec3; 3]) -> Quat {
    let n = Quat::from_mat3(&Mat3::from_cols(rows[0], rows[1], rows[2])).normalize();
    Quat::from_xyzw(-n.x, -n.y, n.z, n.w)
}

/// Out of world collision: parked asleep and frozen far below the course (the engine has no removal).
/// Parks a body out of the world (frozen, asleep, far below the course).
pub fn park_body(world: &mut tf_core::physics::World, id: tf_core::physics::BodyId) {
    retire(world, id, 3000 + id.0 as usize);
}

fn retire(world: &mut tf_core::physics::World, id: tf_core::physics::BodyId, slot: usize) {
    use tf_core::physics::body::phys_flags;
    let b = world.body_mut(id);
    b.matrix[12] = 1.0e4 + 50.0 * slot as f32;
    b.matrix[13] = -1.0e4;
    b.matrix[14] = 0.0;
    b.v = [0.0; 3];
    b.w = [0.0; 3];
    b.flags |= phys_flags::FROZEN | phys_flags::ASLEEP;
    b.sync_from_matrix();
    b.update_broadphase();
}

pub fn lane_point(u: f32, v: f32) -> Vec3 {
    super::course::lane_origin(PROP_LANE) + super::course::forward() * u + super::course::right() * v
}

/// Once per frame: spawn the lab props, free-prop ballistics, markers.
pub fn physics(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    time: Res<Time>,
    source: Res<Source>,
    mut control: ResMut<Control>,
    mut ai: ResMut<super::actors::AiActors>,
    mut props: ResMut<Props>,
    mut markers: Query<(&PropMarker, &mut Transform)>,
) {
    let dt = time.delta_secs();
    if !props.spawned && crate::lab() {
        props.spawned = true;
        let result = (|| -> Result<(), String> {
            // The level's rigid-body records (scene physics blocks, PC = CURRGEN scenes with physobjtypes.ini).
            let (types, blocks) = prop_library(&source.0)?;
            for (i, kind) in [Kind::Block, Kind::Pole, Kind::Small].into_iter().enumerate() {
                // LAB choice: the first pickable record of the kind; for poles the first whose
                // footprint is pole-shaped (<= 2 units), e.g. PO_LamppostOrnate, not a gantry.
                let shaped = |t: &&PhysObjType| kind != Kind::Pole || t.size.x.max(t.size.z) <= 2.0;
                let ty = types.iter().find(|t| t.kind == kind && t.pickup_mode != 1 && shaped(t)).ok_or(format!("No pickable {kind:?} record"))?.clone();
                let home = lane_point(12.0, -8.0 + 8.0 * i as f32) + Vec3::Y * (ty.size.y * 0.5);
                let (template, why) = match prop_template(&blocks, &ty) {
                    Ok(Some(d)) => (Some(d), "compound".to_string()),
                    Ok(None) => (None, "pool box".to_string()),
                    // A template the port cannot build (capsule / sphere child ...): loud, and the pool box.
                    Err(e) => (None, format!("refused: {e}; pool box used")),
                };
                props.templates.push((ty.name.clone(), why));
                props.props.push(Prop { ty, position: home, rotation: Quat::IDENTITY, velocity: Vec3::ZERO, spin: Vec3::ZERO, held: false, thrown: false, resting: true, home, thrower: 0, flight: 0.0, health_zeroed: false, body: None, sync: Sync::None, template, grabber: None, bounding_radius: 0.0, melee_fifo: [None; 4] });
            }
            Ok(())
        })();
        if let Err(e) = result {
            props.error = Some(e);
        }
        let colours = [Color::srgb(0.55, 0.35, 0.2), Color::srgb(0.6, 0.6, 0.65), Color::srgb(0.3, 0.45, 0.3)];
        for (i, p) in props.props.iter().enumerate() {
            commands.spawn((
                Mesh3d(meshes.add(Cuboid::from_size(p.ty.size))),
                MeshMaterial3d(materials.add(StandardMaterial { base_color: colours[i % 3], ..default() })),
                Transform::from_translation(p.position),
                PropMarker(i),
                Name::new(format!("prop {}", p.ty.name)),
            ));
        }
    }
    for (name, base) in std::mem::take(&mut props.spawn_requests) {
        let result = (|| -> Result<(), String> {
            if props.library.is_none() {
                props.library = Some(prop_library(&source.0)?);
            }
            let (types, blocks) = props.library.as_ref().unwrap();
            let kind = [("block", Kind::Block), ("pole", Kind::Pole), ("small", Kind::Small)].into_iter().find(|(n, _)| name.eq_ignore_ascii_case(n)).map(|(_, k)| k);
            let shaped = |t: &PhysObjType| kind != Some(Kind::Pole) || t.size.x.max(t.size.z) <= 2.0;
            let ty = types
                .iter()
                .find(|t| match kind {
                    Some(k) => t.kind == k && t.pickup_mode != 1 && shaped(t),
                    None => t.name.eq_ignore_ascii_case(&name),
                })
                .ok_or(format!("no prop record {name}"))?
                .clone();
            let template = prop_template(blocks, &ty).ok().flatten();
            let home = base + Vec3::Y * (ty.size.y * 0.5);
            let i = props.props.len();
            commands.spawn((
                Mesh3d(meshes.add(Cuboid::from_size(ty.size))),
                MeshMaterial3d(materials.add(StandardMaterial { base_color: Color::srgb(0.55, 0.35, 0.2), ..default() })),
                Transform::from_translation(home),
                PropMarker(i),
                Name::new(format!("prop {}", ty.name)),
            ));
            props.props.push(Prop { ty, position: home, rotation: Quat::IDENTITY, velocity: Vec3::ZERO, spin: Vec3::ZERO, held: false, thrown: false, resting: true, home, thrower: 0, flight: 0.0, health_zeroed: false, body: None, sync: Sync::None, template, grabber: None, bounding_radius: 0.0, melee_fifo: [None; 4] });
            Ok(())
        })();
        if let Err(e) = result {
            props.error = Some(e);
        }
    }
    // The game's rigid-body world (built once): the lab course mirrored into the native frame.
    if props.world.is_none() {
        // The game's world with its collision filter 0x50ab60 (groups 5-8: the air forms, VEH-18).
        let config = tf_core::physics::WorldConfig { filter: tf_core::physics::World::game_filter(), ..Default::default() };
        props.world = Some((tf_core::physics::World::new(config), (*super::course::physics_soup()).clone()));
    }
    let Props { props: list, world, retired, pinned_spawns, .. } = &mut *props;
    let (world, _) = world.as_mut().expect("physics world");
    for (i, p) in list.iter_mut().enumerate() {
        if p.held {
            if let Some(id) = p.body.take() {
                retire(world, id, i);
                *retired += 1;
            }
            continue;
        }
        match (p.body, p.sync) {
            (None, _) | (Some(_), Sync::Release) => {
                if let Some(id) = p.body.take() {
                    retire(world, id, i);
                    *retired += 1;
                }
                let (rows, at) = (native_rows(p.rotation), mirror(p.position).to_array());
                let id = match &p.template {
                    Some(t) => world.add_compound(&t.clone().at(rows, at)),
                    None => world.add_box(&tf_core::physics::BoxDesc::prop(p.ty.size.to_array(), p.ty.mass).at(rows, at)),
                };
                world.set_velocity(id, mirror(p.velocity).to_array(), mirror_spin(p.spin).to_array());
                if p.bounding_radius == 0.0 {
                    p.bounding_radius = bounding_radius(world.body(id).shape_aabb());
                }
                if p.thrown {
                    world.set_thrown(id);
                }
                {
                    use tf_core::physics::ram::{KIND_PROP, record_flags};
                    let r = world.record_mut(id);
                    r.kind = KIND_PROP;
                    // Template +0x128 bit 4 (the ctor default the oracle's records carry) and BlockAutoUnpin.
                    r.flags_a9 = record_flags::TEMPLATE_BIT4 | if p.ty.block_auto_unpin { record_flags::BLOCK_AUTO_UNPIN } else { 0 };
                }
                // The spawn (0x4fbbd0) pins the prop (0x4f3850) when ftol(PinRelease x Energy) is not zero; a released
                // prop (throw, drop, knock, a scenario placement) comes back unpinned.
                if p.sync == Sync::None && world.pin(id, p.ty.pin_release, p.ty.energy) != 0 {
                    *pinned_spawns += 1;
                }
                if p.resting && p.velocity == Vec3::ZERO {
                    // Props spawn asleep (physics-contacts.md 0).
                    world.sleep(id);
                }
                p.body = Some(id);
            }
            (Some(id), Sync::Velocity) => {
                world.set_velocity(id, mirror(p.velocity).to_array(), mirror_spin(p.spin).to_array());
                world.wake(id);
            }
            (Some(_), Sync::None) => {}
        }
        p.sync = Sync::None;
    }
    {
        // COLL-12: on-foot characters as frozen capsules (the lab NPC from its dynamic shape, velocity 0 [LAB]).
        let mut characters: Vec<_> = on_foot(0, &control).into_iter().collect();
        characters.extend(ai.actors.iter().enumerate().filter_map(|(i, a)| on_foot(10 + i as u32, &a.control)));
        if let Some(s) = control.npc_dynamic {
            characters.push((2, (s.a + s.b) * 0.5, Vec3::ZERO, s.radius, (s.b - s.a).length() * 0.5, 1000.0, 2, 0.5));
        }
        sync_capsules(&mut props, &characters);
        grabber_ignore(&mut props, dt);
    }
    {
        let player_mass = control.mass;
        let mut actors: Vec<(&mut Control, f32)> = vec![(&mut *control, player_mass)];
        for a in ai.actors.iter_mut() {
            let m = a.control.mass;
            actors.push((&mut a.control, m));
        }
        apply_character_contacts(&mut props, &mut actors);
    }
    let Props { props: list, world, capsules, capsule_car_contacts, capsule_car_speed, .. } = &mut *props;
    let (world, soup) = world.as_mut().expect("physics world");
    world.edge_cache = edge_cache_load();
    world.step(dt, &*soup, &mut tf_core::physics::host::GameRules);
    edge_cache_store(world.edge_cache);
    // Car-vs-capsule contact joints after the step (the vehicle island steps inside the car update; its pairs persist).
    let ids: Vec<_> = capsules.values().copied().collect();
    let touching: Vec<f32> = world
        .dynamic_pairs()
        .filter(|(a, b, joints)| !joints.is_empty() && (ids.contains(a) != ids.contains(b)))
        .map(|(a, b, _)| if ids.contains(&a) { b } else { a })
        .filter(|other| !list.iter().any(|p| p.body == Some(*other)))
        .map(|other| Vec3::from_array(world.velocity(other).0).length())
        .collect();
    if !touching.is_empty() {
        *capsule_car_contacts += 1;
        *capsule_car_speed = touching.iter().copied().fold(*capsule_car_speed, f32::max);
    }
    for p in list.iter_mut().filter(|p| !p.held) {
        let Some(id) = p.body else { continue };
        let m = world.matrix(id);
        let (v, w) = world.velocity(id);
        let rows = [Vec3::new(m[0], m[1], m[2]), Vec3::new(m[4], m[5], m[6]), Vec3::new(m[8], m[9], m[10])];
        p.position = mirror(Vec3::new(m[12], m[13], m[14]));
        p.rotation = lab_rotation(rows);
        p.velocity = mirror(Vec3::from_array(v));
        p.spin = mirror_spin(Vec3::from_array(w));
        p.resting = world.is_asleep(id);
    }
    runovers(&mut props, &mut control, &mut ai, dt);
    air_contacts(&mut props, &mut control, dt);
    let scale = control.scale_factor();
    for (m, mut t) in &mut markers {
        if let Some(p) = props.props.get(m.0) {
            t.translation = p.position * scale;
            t.rotation = p.rotation;
            t.scale = Vec3::splat(scale);
        }
    }
}

/// Per actor (the player's pass and each AI actor's): CARRYPOS events of its clip, its held prop,
/// its pickup target and the grab / throw / drop releases.
pub fn update(time: Res<Time>, lib: Res<Library>, preview: Res<Preview>, mut control: ResMut<Control>, mut props: ResMut<Props>, mut ai: ResMut<super::actors::AiActors>, combat: Res<super::combat::Combat>) {
    let dt = time.delta_secs();
    control.kickables = props.props.iter().filter(|p| !p.held).map(|p| p.position).collect();
    ram_pass(&mut control, &mut props, &mut ai);
    // Physics thumps 0x4f2b30(point, r, size, 1.0, 0.5, owner 0, skip type 4): every body found by the
    // sphere query (mask 0x20) [LAB: the prop centre within r] whose vertical speed is below 0.05 gets
    // an upward impulse of size x mass, i.e. vy += size. The falloff clamp(1 - d / r, 1.0, 0.5) as coded
    // (max first) always yields 1.0 inside the radius.
    for (at, r, size) in std::mem::take(&mut control.thumps) {
        let mut kicked = 0;
        for p in props.props.iter_mut().filter(|p| !p.held) {
            if p.velocity.y.abs() < 0.05 && (p.position - at).length() < r {
                p.velocity.y += size;
                p.resting = false;
                p.sync = Sync::Velocity;
                kicked += 1;
            }
        }
        props.thumps += kicked;
    }
    // Explosion area pass 0x507460 on props: q = the closest point of the body to the probe; in range
    // when 0.01 < |q - probe| < body radius + Radius (strict); f = 1 - d / limit; impulse along (q - probe)
    // of f x Force x massClass x ForcePhysicsScale x 0.05, massClass (1, 0.75, 0.5, 0) by body byte +0xab
    // [LAB: 1.0, the box's half diagonal as the body radius]; velocity += impulse / mass.
    let mut blasted = 0;
    let mut max_dv = props.max_blast_dv;
    let Props { props: list, world, blast_unpins, .. } = &mut *props;
    for b in std::mem::take(&mut control.blasts) {
        for p in list.iter_mut().filter(|p| !p.held) {
            let half = p.ty.size * 0.5;
            let radius = half.length();
            let local = p.rotation.inverse() * (b.probe - p.position);
            let q = p.position + p.rotation * local.clamp(-half, half);
            let diff = q - b.probe;
            let d = diff.length();
            let limit = radius + b.radius;
            if !(d > 0.01) || !(d < limit) {
                continue;
            }
            let f = 1.0 - d / limit;
            let impulse = diff / d * (f * b.force * b.physics_scale * 0.05);
            // A pinned body that blocks auto-unpin takes no impulse ("no impulse": E+0xa9 bit 4 with phys+0x2a bit 3)
            // [Observed]; any other pinned body is released by the impulse [INFERRED from that rule: the unpin path of
            // 0x507460 is not traced].
            if let (Some(id), Some((w, _))) = (p.body, world.as_mut()) {
                if w.body(id).is_frozen() {
                    if p.ty.block_auto_unpin {
                        continue;
                    }
                    w.unpin(id);
                    *blast_unpins += 1;
                }
            }
            if p.ty.mass > 0.0 && impulse != Vec3::ZERO {
                p.velocity += impulse / p.ty.mass;
                p.sync = Sync::Velocity;
                let dv = impulse.length() / p.ty.mass;
                if dv > max_dv.0 {
                    max_dv = (dv, p.ty.mass);
                }
                p.resting = false;
                blasted += 1;
            }
        }
    }
    props.blasted += blasted;
    props.max_blast_dv = max_dv;
    // Melee contact pass 0x507750 on props: the player's requests of this tick, then each AI actor's (an AI's combat
    // runs in actors::run after this update, so its requests arrive one tick later [LAB order]).
    melee_props(&mut props, 0, &combat.npc_attacks, &combat.knocks);
    for (i, a) in ai.actors.iter().enumerate() {
        melee_props(&mut props, i + 1, &a.combat.npc_attacks, &a.combat.knocks);
    }
    // Release 0x44d2b0(0) from the recoil / death init: no velocity is written (the carry attach
    // zeroed it every frame), the prop is not thrown; the recoil path zeroes its health first.
    if let Some(zero_health) = control.release_request.take() {
        if let Some(o) = control.host_load.take() {
            control.host_released.push((o.id, false));
        }
        if let Some((index, _, _)) = control.prop_link.take() {
            if let Some(p) = props.props.get_mut(index) {
                p.held = false;
                p.thrown = false;
                p.resting = false;
                p.velocity = Vec3::ZERO;
                p.spin = Vec3::ZERO;
                p.sync = Sync::Release;
                p.grabber = Some((capsule_key(control.actor_index), 0.01));
                if zero_health {
                    p.health_zeroed = true;
                    props.knock_health_zero += 1;
                }
            }
            props.knock_releases += 1;
        }
    }
    // CARRYPOS events of the current clip (GENERAL action 8, slot A+0x1220): parameter 0 = the
    // POI's orientation and position, 1 = position moves to the midpoint with this POI, 2 = the
    // release marker.
    let rotation = Quat::from_rotation_y(control.heading);
    let mut carry: Option<Mat4> = None;
    let mut parameter = control.carry_parameter;
    if preview.entry_index.is_some() {
        let poi = |name: &str| -> Option<Mat4> {
            let logical = super::selected(&lib)
                .directives
                .iter()
                .find(|r| r.directive.key.eq_ignore_ascii_case("DEFINEPOI") && r.directive.arguments.first().is_some_and(|v| v.eq_ignore_ascii_case(name)))
                .and_then(|r| r.directive.arguments.get(1))
                .and_then(|v| v.parse::<usize>().ok())?;
            let local = preview.poi_matrix(logical).ok()?;
            Some(Mat4::from_rotation_translation(rotation, control.position) * local)
        };
        for (e, index, live) in preview.event_commands(false) {
            let c = &preview.entries[e].commands[index];
            let a = &c.arguments;
            let once = c.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
            if !once && !c.key.eq_ignore_ascii_case("ACTIVATEPOI") {
                continue;
            }
            let g = if once { 2 } else { 3 };
            if a.len() < g + 3 || !a[g].eq_ignore_ascii_case("GENERAL") || !a[g + 1].eq_ignore_ascii_case("CARRYPOS") {
                continue;
            }
            // Every live CARRYPOS event stores its parameter (A+0x1260); the actor tick reads the stored
            // value, so a release marker 2 that fired earlier (e.g. during the blend into the drop clip,
            // ANIM-6) still counts until another CARRYPOS event overwrites it.
            if !live {
                continue;
            }
            parameter = a[g + 2].parse::<u8>().ok().or(parameter);
            match a[g + 2].as_str() {
                "0" => carry = poi(&a[0]),
                "1" => {
                    if let (Some(base), Some(m)) = (carry, poi(&a[0])) {
                        let mid = (base.w_axis.truncate() + m.w_axis.truncate()) * 0.5;
                        let mut b = base;
                        b.w_axis = mid.extend(1.0);
                        carry = Some(b);
                    }
                }
                _ => {}
            }
        }
    }
    control.carry_parameter = parameter;
    control.carry_marker = parameter == Some(2);
    control.carry_pose = carry;
    if control.host_load.is_none() {
        control.host_grip = None;
    } else if let Some(m) = carry {
        control.host_grip = Some(Mat4::from_rotation_translation(rotation, control.position).inverse() * m);
    }
    // Attach 0x408040 / ease 0x407f20: the held prop follows the CARRYPOS pose x carry offset.
    if let Some((index, blend, offset)) = control.prop_link {
        if let (Some(m), Some(p)) = (carry, props.props.get_mut(index)) {
            let target = m * offset;
            let (_, r, t) = target.to_scale_rotation_translation();
            let w = (1.0 - blend).clamp(0.0, 1.0);
            p.position = p.position.lerp(t, w.max(dt));
            p.rotation = p.rotation.slerp(r.normalize(), w.max(dt));
            p.velocity = Vec3::ZERO;
            p.spin = Vec3::ZERO;
        }
        control.prop_link = Some((index, (blend - dt).max(0.0), offset));
    }
    interact(&mut control, &mut props, &preview, dt);
}

/// Melee contact pass 0x507750 on props for one attacker's spheres (centre c, radius R, serial) and knocks K (native
/// frame, by serial). Per body found by the sphere query (position within max(R, 15) of c), in order:
/// 1. reach: |pos - c| < r + R, r = the entity bounding radius E+0x20 (strict; squared compare);
/// 2. destroyed records (+0xaa sign) are skipped [props never die in the lab: prop damage is out of scope];
/// 3. FLAIL (+0x5c bit 0) skips released or thrown records (E+0xa9 bit 3);
/// 4. a serial already in the record's FIFO E+0x7c is skipped;
/// 5. physics part, unless the body is pinned and BlockAutoUnpin (E+0xa9 bit 4 with phys+0x2a bit 3), the mask
///    E+0x44 & 0xfffb excludes creatures (props pass), or the closest point q of the shape to c is not within r + R:
///    the notify 0x505d80 unpins a body whose pin timer E+0x8a > 0 (its effect 0x505d10 is world FX, not ported),
///    the record reset 0x4f34b0 (contact bookkeeping, not ported), J = K x 0.025 x clamp(mass, 100, 500) x massClass
///    x 0.01 applied at q by 0x6260c0 (v += J / m, w += Iw (r x J), r = q - com; the body is not woken), then
///    0x4f2380 caps |w| at 5;
/// 6. damage part: 0x506180(desc, 1.0) [prop health is out of scope] and the serial enters the FIFO.
/// [LAB] massClass 1.0 (record byte +0xab is not read for lab props, as the area pass) and the box of the type's
/// Size stands in for the template's shape in the closest-point query.
fn melee_props(props: &mut Props, attacker: usize, attacks: &[(String, Vec3, f32, u16, Vec3)], knocks: &[(u16, Vec3, bool)]) {
    use tf_core::physics::math::{add, cross, iw_mul_a, scale, sub};
    if attacks.is_empty() {
        return;
    }
    let Props { props: list, world, melee_hits, melee_pushes, melee_unpins, melee_asleep, melee_skipped_released, melee_max_dv, .. } = &mut *props;
    let Some((w, _)) = world.as_mut() else { return };
    for (_, centre, radius, serial, _) in attacks {
        let Some(&(_, k, skip_released)) = knocks.iter().find(|k| k.0 == *serial) else { continue };
        let query = radius.max(15.0);
        for p in list.iter_mut().filter(|p| !p.held) {
            let Some(id) = p.body else { continue };
            let d2 = (p.position - *centre).length_squared();
            let reach = p.bounding_radius + radius;
            if d2 > query * query || !(d2 < reach * reach) {
                continue;
            }
            if skip_released && p.thrown {
                *melee_skipped_released += 1;
                continue;
            }
            let key = Some((attacker, *serial));
            if p.melee_fifo.contains(&key) {
                continue;
            }
            let frozen = w.body(id).is_frozen();
            let half = p.ty.size * 0.5;
            let q = p.position + p.rotation * (p.rotation.inverse() * (*centre - p.position)).clamp(-half, half);
            if !(frozen && p.ty.block_auto_unpin) && (q - *centre).length_squared() < reach * reach {
                if w.record(id).pin_timer > 0 {
                    w.unpin(id);
                    *melee_unpins += 1;
                }
                let (mut v, mut spin) = if p.sync == Sync::Velocity {
                    (mirror(p.velocity).to_array(), mirror_spin(p.spin).to_array())
                } else {
                    w.velocity(id)
                };
                let (mass, inv_mass, com, iw) = {
                    let b = w.body(id);
                    (b.mass, b.inv_mass, b.com, b.world_inverse_inertia())
                };
                let j = scale(k.to_array(), 0.025 * mass.clamp(100.0, 500.0) * 1.0 * 0.01);
                let dv = scale(j, inv_mass);
                v = add(v, dv);
                spin = add(spin, iw_mul_a(&iw, cross(sub(mirror(q).to_array(), com), j)));
                let l = (spin[0] * spin[0] + spin[1] * spin[1] + spin[2] * spin[2]).sqrt();
                if l > 5.0 {
                    spin = scale(spin, 5.0 / l);
                }
                if w.is_asleep(id) {
                    *melee_asleep += 1;
                }
                w.set_velocity(id, v, spin);
                p.velocity = mirror(Vec3::from_array(v));
                p.spin = mirror_spin(Vec3::from_array(spin));
                p.resting = false;
                *melee_pushes += 1;
                let dv = Vec3::from_array(dv).length();
                if dv > melee_max_dv.0 {
                    *melee_max_dv = (dv, mass);
                }
            }
            p.melee_fifo.rotate_right(1);
            p.melee_fifo[0] = key;
            *melee_hits += 1;
        }
    }
}

/// 0x4f3090: d = hi - lo per axis (f32 stores), |d| (x87 z^2 + y^2 + x^2, sqrt 0x61d7f0 of the f32 sum), x 0.5.
pub fn bounding_radius((lo, hi): ([f32; 3], [f32; 3])) -> f32 {
    let d = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    let sum = f64::from(d[2]) * f64::from(d[2]) + f64::from(d[1]) * f64::from(d[1]) + f64::from(d[0]) * f64::from(d[0]);
    ((sum as f32).sqrt() * 0.5).max(1e-3)
}

/// Throw direction d of 0x44d730 (actor-states.md 12.5) for an object at `object`, shared by props and creatures
/// (creature.rs): aim at the lock target A+0x548, else the aim point A+0x2f0, with no facing cone (the throw turn
/// closes the heading), the arc lead, normalised. The player's aim point is the native targeting's 0x422780 result
/// (lock.rs); an AI actor's is its opponent's body (0x447380). LAB: without the native targeting (the lab camera)
/// the player falls back to the neutral target when it is within the facing cone, else straight ahead (COMB-11).
pub fn throw_direction_for(control: &mut Control, object: Vec3) -> Vec3 {
    let facing = Quat::from_rotation_y(control.heading) * Vec3::Z;
    // Player holding (0x447380, A+0x590 set, run by the state-0 / strafe move handlers every tick): A+0x2f0 = body
    // point 0x445460 + 150 x (heading direction, sin(trunc(camera pitch))) - the reticle plays no part; the throw
    // takes the lock target A+0x548 first (special-states.md 11.7).
    let carry_aim = control.robot_camera_pitch.filter(|_| !control.ai).map(|pitch| {
        let s = tf_core::rotation::sine_table_single()[(((pitch as i32) >> 1) & 0x7fff) as usize];
        control.body_centre() + Vec3::new(facing.x * 150.0, 150.0 * s, facing.z * 150.0)
    });
    let native_aim = control.ai || control.aim_point.is_some() || carry_aim.is_some();
    let lock = if control.ai {
        control.aim_point
    } else if let Some(aim) = carry_aim {
        Some(control.lock_target.unwrap_or(aim))
    } else if control.aim_point.is_some() {
        control.lock_target.or(control.aim_point)
    } else {
        control.lab_target
    };
    let aimed = lock.filter(|t| native_aim || tf_core::pickup::in_front(control.position, facing, *t));
    control.pickup_stats.throws_aimed += u32::from(aimed.is_some());
    control.pickup_stats.throws_lab_aim += u32::from(!native_aim);
    control.pickup_stats.last_throw_off_deg = lock.map(|t| {
        let to = (t - control.position).with_y(0.0).normalize_or_zero();
        facing.with_y(0.0).normalize_or_zero().dot(to).clamp(-1.0, 1.0).acos().to_degrees()
    });
    let aim = aimed.unwrap_or(object + facing * 30.0);
    tf_core::pickup::throw_direction(object, aim, facing, WORLD_GRAVITY, control.throw_scale)
}

/// Prop side of the pickup flow: the per-frame pickup target (the player's HUD target 0x401f40,
/// valid for the current frame only), the grab link, and the throw / drop releases.
fn interact(control: &mut Control, props: &mut Props, _preview: &Preview, _dt: f32) {
    let facing = Quat::from_rotation_y(control.heading) * Vec3::Z;
    let scale = control.actor_scale.max(1e-6);
    control.pickup_candidate = if control.holding || !control.enabled {
        None
    } else if let Some(o) = control.host_offer.filter(|o| control.pickup_abilities.contains(&o.kind)) {
        Some((super::host::OFFER, o.kind))
    } else {
        props.target(control.position, facing, scale, &control.pickup_abilities).map(|i| (i, props.props[i].ty.kind))
    };
    // Creature links go through `creature_link` (npc.rs / actors.rs).
    if control.link_request == Some(super::host::OFFER) {
        control.link_request = None;
        control.host_load = control.host_offer.take();
    }
    if let Some(index) = control.link_request.take() {
        if let Some(p) = props.props.get_mut(index) {
            p.held = true;
            p.resting = false;
            p.thrown = false;
            control.prop_link = Some((index, 1.0, carry_offset(&p.ty)));
        }
    }
    if let Some(o) = control.host_load {
        let thrown = std::mem::take(&mut control.throw_release_due);
        if std::mem::take(&mut control.drop_release_due) || thrown {
            if thrown {
                control.class_sound_at(tf_core::audio::class::BLOCK_THROW, o.at);
                control.pickup_stats.throws += 1;
            } else {
                control.pickup_stats.drops += 1;
            }
            control.host_released.push((o.id, thrown));
            control.host_load = None;
            control.holding = false;
        }
        return;
    }
    let Some((index, _, _)) = control.prop_link else { return };
    // Releases come from the tick-head tests (actor.rs run_pickup, 0x46cf87 / 0x46d075).
    let release_throw = std::mem::take(&mut control.throw_release_due);
    let release_drop = std::mem::take(&mut control.drop_release_due);
    if !(release_throw || release_drop) {
        return;
    }
    let p = &mut props.props[index];
    if release_throw {
        // Throw 0x44d730 (actor-states.md 12.5): direction from `throw_direction_for`; speed lerp(75, 30, f) x ThrowScale.
        let dir = throw_direction_for(control, p.position);
        let (speed, spin) = tf_core::pickup::object_throw(p.ty.mass, control.mass, control.throw_scale);
        p.velocity = dir * speed;
        p.spin = facing.cross(Vec3::Y).normalize_or_zero() * spin;
        p.thrown = true;
        p.thrower = control.actor_index;
        p.flight = 0.0;
        // Throw sound 0x44db40: class table 0x25 or 0x29 by speed squared against 9, at the thrown
        // object's body position.
        let base = if speed * speed > 9.0 { tf_core::audio::class::BLOCK_THROW } else { tf_core::audio::class::SMALL_THROW };
        control.class_sound_at(base, p.position);
        props.throws += 1;
        control.pickup_stats.throws += 1;
        control.throw_origin = Some(p.position);
    } else {
        // Drop by kind (Block/Pole/SmallDropObjectVelocity: +x left, +y up, +z backwards) in the
        // actor basis.
        let v = control.drop_velocity[match p.ty.kind {
            Kind::Small => 0,
            Kind::Pole => 1,
            Kind::Block => 2,
        }];
        let right = facing.cross(Vec3::Y).normalize_or_zero();
        p.velocity = -right * v.x + Vec3::Y * v.y - facing * v.z;
        props.drops += 1;
        control.pickup_stats.drops += 1;
    }
    p.held = false;
    p.resting = false;
    p.sync = Sync::Release;
    p.grabber = Some((capsule_key(control.actor_index), 0.01));
    control.prop_link = None;
    control.holding = false;
}

/// Thrown objects hitting actors (thrown-collision.md 8): the first body a thrown prop touches is hit
/// (the flag clears on that contact). Speed = |prop - body velocity| x (0.3 / 0.6 / 1 by mass x
/// radius < 175 / < 300 / else); below 10 nothing, else IMPACT_THROWNCOLLISION_MIN/MED/MAX by
/// 20 / 30; susceptibility 1, hit source = the contact point, no attacker (class 0). A body counts as touched when
/// the physics step logged a contact between the prop and its capsule (robot form), or [LAB] when the prop's centre
/// comes within the reach (car form, the NPC, fast props between steps); the thrower is skipped for its first
/// 0.25 s of flight (native: a no-collide pair with the grabber body for >= 0.01 s and until the prop reports no contact, 0x407e30, COMB-27); one
/// prop hits once; the victim actor's collision merge window (actor.rs apply_hits) keeps the largest hit per ~0.2 s.
/// Thrown-object whoosh 0x4f3670 (audio-loops-2.md 3): while a prop is thrown (not held, not at rest:
/// the lab's asleep stand-in) and moves faster than 0.5, refresh SFX 0x51 (mass > 50, [0x682920]) or
/// 0x52 at the body with volume clamp01((|v| - 0.5) 0.05); it fades by timeout once that stops.
pub fn whoosh(mut control: ResMut<Control>, props: Res<Props>) {
    for (i, p) in props.props.iter().enumerate() {
        let s = p.velocity.length();
        if !p.thrown || p.held || p.resting || s <= 0.5 {
            continue;
        }
        let sfx = if p.ty.mass > 50.0 { 0x51 } else { 0x52 };
        control.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: format!("prop{i}"), position: p.position, volume_scale: ((s - 0.5) * 0.05).clamp(0.0, 1.0), pitch_scale: 1.0, sfx: Some(sfx) });
        control.whoosh_ticks += 1;
    }
}

pub fn thrown_hits(world: &mut World) {
    let dt = world.resource::<Time>().delta_secs();
    let mut props = std::mem::take(&mut *world.resource_mut::<Props>());
    let mut player = std::mem::take(&mut *world.resource_mut::<Control>());
    let mut ai = std::mem::take(&mut *world.resource_mut::<super::actors::AiActors>());
    let npc_body = world.resource::<super::npc::Npc>().mover.filter(|_| !world.resource::<super::npc::Npc>().creature.held).map(|m| (m.position, m.profile.radius, m.profile.half_segment, m.body_velocity));
    // Robot form: the capsule. Car form (VEH-3, vehicle-damage.md "VEH-3 car contact damage"): the Transformer car's
    // record keeps its owner, so a thrown object hitting it is a THROWNCOLLISION hit on the shared vehicle health
    // (plain bumps 1..3 are dropped for an owned record, which the port's car contacts already never damage).
    // LAB: the car body is a sphere of radius |half extents| at its body position.
    let capsule = |c: &Control| {
        if c.phase == "vehicle" {
            if let Some(sim) = c.car.as_ref() {
                let b = &sim.car.body;
                let at = Vec3::new(b.position[0], b.position[1], -b.position[2]);
                let v = Vec3::new(b.velocity[0], b.velocity[1], -b.velocity[2]);
                return c.enabled.then_some((at, tf_core::visibility::ground_radius(sim.car.half_extents), 0.0, v));
            }
        }
        // A carried creature's body is out of world collision (0x622530).
        c.mover.filter(|_| c.enabled && !c.creature.held).map(|m| (m.position, m.profile.radius, m.profile.half_segment, m.body_velocity))
    };
    let touches = std::mem::take(&mut props.thrown_touches);
    for (index, p) in props.props.iter_mut().enumerate().filter(|(_, p)| p.thrown && !p.held) {
        // The flag also clears when the body sleeps or falls below y = -170 (after throw_distances
        // has read the resting position).
        if p.resting || p.position.y < -170.0 {
            p.thrown = false;
            continue;
        }
        p.flight += dt;
        let r = (p.ty.size.x.max(p.ty.size.z) * 0.5).max(0.1);
        // Bodies: (owner id, centre, radius, half segment, velocity); 0 player, 1.. AI, usize::MAX NPC.
        let mut bodies: Vec<(usize, Vec3, f32, f32, Vec3)> = Vec::new();
        if let Some(b) = capsule(&player) {
            bodies.push((0, b.0, b.1, b.2, b.3));
        }
        for (i, a) in ai.actors.iter().enumerate() {
            if let Some(b) = capsule(&a.control) {
                bodies.push((i + 1, b.0, b.1, b.2, b.3));
            }
        }
        if let Some(b) = npc_body {
            bodies.push((usize::MAX, b.0, b.1, b.2, b.3));
        }
        // A physics contact with a capsule this tick (capsule key 0 = player, 10 + i = AI actor i).
        let touched: Option<usize> = touches.iter().find(|(i, _)| *i == index).map(|&(_, key)| if key == 0 { 0 } else { key as usize - 10 + 1 });
        let hit = bodies.into_iter().find(|(id, c, br, h, _)| {
            if touched == Some(*id) && !(*id == p.thrower && p.flight < 0.25) {
                return true;
            }
            if *id == p.thrower && p.flight < 0.25 {
                return false;
            }
            let (a, b) = (*c - Vec3::Y * *h, *c + Vec3::Y * *h);
            let t = ((p.position - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
            (p.position - (a + (b - a) * t)).length() < r + br
        });
        let Some((id, centre, _, _, vel)) = hit else { continue };
        p.thrown = false;
        // Size scale from the body mass times the entity bounding radius T+0x20 (thrown-collision.md).
        let mr = p.ty.mass * p.bounding_radius;
        let scale = if mr < 175.0 { 0.3 } else if mr < 300.0 { 0.6 } else { 1.0 };
        let s = (p.velocity - vel).length() * scale;
        props.thrown_contacts += 1;
        props.last_thrown = Some((id, s, "none".into(), p.flight, p.position, centre));
        if s < 10.0 {
            continue;
        }
        let impact = if s < 20.0 { "IMPACT_THROWNCOLLISION_MIN" } else if s < 30.0 { "IMPACT_THROWNCOLLISION_MED" } else { "IMPACT_THROWNCOLLISION_MAX" };
        let point = p.position + (centre - p.position).normalize_or_zero() * r;
        props.thrown_hits += 1;
        props.last_thrown = Some((id, s, impact.into(), p.flight, p.position, centre));
        match id {
            0 => player.incoming.push((impact.into(), point, 0)),
            usize::MAX => player.npc_projectile_hits.push((impact.into(), 1.0, point)),
            i => {
                if let Some(a) = ai.actors.get_mut(i - 1) {
                    a.control.incoming.push((impact.into(), point, 0));
                }
            }
        }
    }
    *world.resource_mut::<super::actors::AiActors>() = ai;
    *world.resource_mut::<Control>() = player;
    *world.resource_mut::<Props>() = props;
}

/// Throw distance bookkeeping once a thrown prop comes to rest.
pub fn throw_distances(mut props: ResMut<Props>, control: Res<Control>) {
    if let Some(o) = control.throw_origin {
        let best = props.props.iter().filter(|p| p.thrown && p.resting).map(|p| (p.position - o).with_y(0.0).length()).fold(0.0f32, f32::max);
        props.max_throw_distance = props.max_throw_distance.max(best);
    }
}

#[cfg(test)]
mod aim_tests {
    use super::{bounding_radius, throw_direction_for};
    use crate::actor::Control;
    use bevy::prelude::*;

    #[test]
    fn player_carry_throw_aims_150_ahead_at_the_camera_pitch() {
        // 0x447380 holding branch: A+0x2f0 = body point + 150 (facing, sin pitch); no lock -> the throw goes there.
        let mut c = Control::default();
        (c.heading, c.throw_scale, c.robot_camera_pitch) = (0.0, 1.0, Some(-2000.0));
        let d = throw_direction_for(&mut c, Vec3::new(0.0, 2.0, 1.0));
        assert!(d.x.abs() < 1e-5 && d.z > 0.99, "{d}");
        // aim y = 150 sin(-2000 units) = -28.6; arc lead +20.9 over |d| = 152: about 3.6 degrees down (live 4.5).
        assert!((-0.08..-0.05).contains(&d.y), "{d}");
        // A lock target wins over the carry aim point.
        c.lock_target = Some(Vec3::new(20.0, 2.0, 1.0));
        let d = throw_direction_for(&mut c, Vec3::new(0.0, 2.0, 1.0));
        assert!(d.x > 0.99, "{d}");
    }

    #[test]
    fn bounding_radius_is_half_the_aabb_diagonal() {
        // 0x4f3090 on an axis-aligned pole box (half extents 5.85, 0.4, 0.4): |(11.7, 0.8, 0.8)| / 2.
        let r = bounding_radius(([-5.85, -0.4, -0.4], [5.85, 0.4, 0.4]));
        assert!((r - (5.85f32 * 5.85 + 0.32).sqrt()).abs() < 1e-5, "{r}");
    }
}
