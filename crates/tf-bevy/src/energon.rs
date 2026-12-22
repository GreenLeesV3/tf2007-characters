//! Energon pickups host (tf_core::energon; research energon-pickups.md): the death drops the AI death
//! explosions request, the pickup manager tick against the lab course, the collect heal / heal stamp /
//! sound 0xd2 / effect PickupHealthPik, the per-draw effect PickupHealth, and the `heart` /
//! `cubeFrame` scene objects from `stuff\things` placed as the draw 0x4fcb10.
use super::actor::{Control, Fx};
use super::character::Source;
use crate::native_material::NativeMaterial;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use tf_core::energon::{self, Manager};
use tf_core::firing::Lcg;

type Parts = Vec<(Handle<Mesh>, Handle<NativeMaterial>)>;

/// One drawn pickup: heart and frame roots with their material copies and base opacities.
struct Drawn {
    heart: Entity,
    frame: Entity,
    materials: Vec<(Handle<NativeMaterial>, f32, bool)>,
}

#[derive(Resource)]
pub struct Energon {
    pub manager: Manager,
    pub rng: Lcg,
    pub level: energon::LevelOverride,
    parts: Option<[Parts; 2]>,
    pub error: Option<String>,
    drawn: Vec<Drawn>,
    pub tick: u64,
    /// Event log: (tick, event, kind, position, player health after).
    pub events: Vec<serde_json::Value>,
    pub drops: u32,
    pub idle_effects: u32,
    lethal: Vec<usize>,
}

impl Default for Energon {
    fn default() -> Self {
        Self { manager: Manager::default(), rng: Lcg::new(0x5eed), level: Default::default(), parts: None, error: None, drawn: Vec::new(), tick: 0, events: Vec::new(), drops: 0, idle_effects: 0, lethal: Vec::new() }
    }
}

impl Energon {
    pub fn dump(&self) -> serde_json::Value {
        let m = &self.manager;
        serde_json::json!({
            "spawned": m.spawned, "refused": m.refused, "collected": m.collected, "freed": m.freed,
            "live": m.pickups.len(), "drops": self.drops, "idle_effects": self.idle_effects,
            "models_error": self.error, "events": self.events,
        })
    }
}

fn mirror() -> Mat4 {
    Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0))
}

fn resolve(
    things: &[u8],
    name: &str,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<NativeMaterial>,
    images: &mut Assets<Image>,
    device: &crate::TextureFormats,
) -> Result<Parts, String> {
    for n in [format!("{name}_NG"), name.to_string()] {
        if let Some(object) = tf_formats::nu20::scene::object(things, &n)? {
            return super::dress::build_parts(&object, meshes, materials, images, device);
        }
    }
    Err(format!("{name} not in {}", tf_source::scenes::THINGS_SCENE))
}

/// The pop sweep against the lab course (tf_core::energon::Sweep).
fn course_sweep(start: Vec3, dir: Vec3, len: f32, radius: f32) -> Option<f32> {
    // The static half of 0x61fe60 = the static world's sphere sweep (tf_core::sweep, CAM-2); the body half (props,
    // cars) is not hosted [LAB]. The collision mask [0x7707a0] is taken as the resting 0xff7f [INFERRED]; the
    // request mode is taken without bit 8 (mode 2, as before) [INFERRED: the pop's mode word is not decoded].
    let course = super::actors::course_world();
    let slip = if course.mirror_z { 2 } else { 1 };
    tf_core::sweep::static_world(&course, start, dir, len, radius, 2, 0xff7f, slip).map(|(t, ..)| t)
}

/// FixedUpdate, after every actor's tick: spawn this tick's death drops, run the manager, heal.
#[allow(clippy::too_many_arguments)]
pub fn update(
    time: Res<Time>,
    mut control: ResMut<Control>,
    mut ai: ResMut<super::actors::AiActors>,
    mut host: ResMut<Energon>,
) {
    let dt = time.delta_secs();
    host.tick += 1;
    let tick = host.tick;
    let mut drops = std::mem::take(&mut control.death_drops);
    for (i, a) in ai.actors.iter_mut().enumerate() {
        drops.append(&mut a.control.death_drops);
        // Timeline only: the first tick each AI victim is at or below 1.0 health (the lethal hit).
        let low = a.control.victim.as_ref().is_some_and(|v| v.health <= 1.0);
        if low && !host.lethal.contains(&i) {
            host.lethal.push(i);
            host.events.push(serde_json::json!({"tick": tick, "event": "lethal", "actor": i}));
        }
    }
    // Death drop 0x4392a0: needs the player (non-player victims only); h = health / ENERGY.
    let player = control.enabled.then(|| control.victim.as_ref().map(|v| (v.health, v.energy))).flatten();
    let host = &mut *host;
    for (at, rows, energon_drone) in drops {
        let Some((health, energy)) = player else { continue };
        host.drops += 1;
        let h = if energy > 0.0 { health / energy } else { 0.0 };
        for kind in energon::death_drop(&rows, h, energon_drone, host.level, &mut host.rng) {
            let ok = host.manager.spawn(kind, at, &mut host.rng);
            host.events.push(serde_json::json!({"tick": tick, "event": if ok { "spawn" } else { "refused" }, "kind": kind, "at": [at.x, at.y, at.z], "h": h}));
        }
    }
    let landed: Vec<bool> = host.manager.pickups.iter().map(|p| p.flags & energon::flags::LANDED != 0).collect();
    // The player's position 0x445460 = A+0x920, the body centre (live 2026-10-19).
    let me = control.enabled.then_some((control.body_centre(), control.body_radius));
    let mut ray = |o: Vec3, d: Vec3, len: f32, r: f32| course_sweep(o, d, len, r);
    if std::env::var("TF_ENERGON_TRACE").is_ok_and(|v| v == "1") {
        for p in &host.manager.pickups {
            eprintln!("ENERGON_TRACE tick {tick} age {:.3} pos {:?} bob {:.3} flags {} player {:?}", p.age, p.position, p.bob, p.flags, me);
        }
    }
    let collected = host.manager.update(dt, me, &mut ray);
    for (i, p) in host.manager.pickups.iter().enumerate() {
        if p.flags & energon::flags::LANDED != 0 && !landed.get(i).copied().unwrap_or(true) {
            host.events.push(serde_json::json!({"tick": tick, "event": "land", "at": [p.position.x, p.position.y, p.position.z], "age": p.age}));
        }
    }
    for c in collected {
        let mut after = None;
        if let Some(v) = control.victim.as_mut() {
            v.health = energon::healed(c.kind, v.health, v.energy);
            after = Some(v.health);
        }
        control.heal_stamps += 1;
        // Sound 0xd2 (0x420ca0: unpositioned, volume 1.0) [LAB: played at the player].
        let at = control.position;
        control.sfx_index_requests.push((0xd2, at, 1.0));
        control.particle_starts.push(Fx::burst("PickupHealthPik", c.position));
        host.events.push(serde_json::json!({"tick": tick, "event": "collect", "kind": c.kind, "at": [c.position.x, c.position.y, c.position.z], "health": after, "in_flight": c.popping, "age": c.age}));
    }
    // The draw's one-shot PickupHealth at the bobbing point (0x4fcd45; per draw natively, per tick here).
    for p in &host.manager.pickups {
        if p.alpha > 0.0 {
            control.particle_starts.push(Fx::burst("PickupHealth", p.position + Vec3::Y * p.bob));
            host.idle_effects += 1;
        }
    }
}

/// FixedUpdate after `update`: one heart + cubeFrame pair per live pickup (0x4fcb10): heart at the
/// bob point - 1 m, scale 2.5, spin `clock x 0.5` turns; frame 1.15 m higher, scale 0.9, opposite
/// spin, a quarter of the alpha.
#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut commands: Commands,
    source: Res<Source>,
    mut host: ResMut<Energon>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut native_materials: ResMut<Assets<NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<crate::TextureFormats>,
    mut roots: Query<(&mut Transform, &mut Visibility)>,
) {
    let host = &mut *host;
    if host.manager.pickups.is_empty() && host.drawn.is_empty() {
        return;
    }
    if host.parts.is_none() && host.error.is_none() {
        let things = source.0.read(tf_source::scenes::THINGS_SCENE).map_err(|e| e.to_string());
        let built = things.and_then(|t| {
            let heart = resolve(&t, "heart", &mut meshes, &mut native_materials, &mut images, &device)?;
            let frame = resolve(&t, "cubeFrame", &mut meshes, &mut native_materials, &mut images, &device)?;
            Ok([heart, frame])
        });
        match built {
            Ok(p) => host.parts = Some(p),
            Err(e) => {
                eprintln!("energon pickup models: {e}");
                host.error = Some(e);
            }
        }
    }
    let Some(parts) = host.parts.as_ref() else { return };
    while host.drawn.len() < host.manager.pickups.len() {
        let mut materials = Vec::new();
        let mut root = |name: &str, list: &Parts, frame: bool, materials: &mut Vec<(Handle<NativeMaterial>, f32, bool)>| {
            let r = commands.spawn((Name::new(name.to_string()), Transform::IDENTITY, Visibility::Hidden)).id();
            for (mesh, material) in list {
                let Some(m) = native_materials.get(material).cloned() else { continue };
                let base = m.params.opacities.x;
                let h = native_materials.add(m);
                materials.push((h.clone(), base, frame));
                let part = commands.spawn((Mesh3d(mesh.clone()), MeshMaterial3d(h), NotShadowCaster)).id();
                commands.entity(r).add_child(part);
            }
            r
        };
        let heart = root("energon heart", &parts[0], false, &mut materials);
        let frame = root("energon cubeFrame", &parts[1], true, &mut materials);
        host.drawn.push(Drawn { heart, frame, materials });
    }
    let spin = host.manager.spin_units();
    let units = |u: i32| (u as f32) * std::f32::consts::TAU / 65536.0;
    for (i, d) in host.drawn.iter().enumerate() {
        let p = host.manager.pickups.get(i);
        for (e, is_frame) in [(d.heart, false), (d.frame, true)] {
            let Ok((mut t, mut vis)) = roots.get_mut(e) else { continue };
            match p {
                Some(p) => {
                    let (heart_at, frame_at, a_heart, a_frame) = p.draw_points();
                    let (at, scale, angle) = if is_frame { (frame_at, 0.9, units(0x10000 - spin)) } else { (heart_at, 2.5, units(spin)) };
                    // Native Ry in the mirrored lab frame.
                    let f = mirror();
                    let m = f * Mat4::from_scale_rotation_translation(Vec3::splat(scale), Quat::from_rotation_y(angle), at * Vec3::new(1.0, 1.0, -1.0)) * f;
                    *t = Transform::from_matrix(m);
                    let alpha = if is_frame { a_frame } else { a_heart };
                    *vis = if alpha > 0.0 { Visibility::Visible } else { Visibility::Hidden };
                }
                None => *vis = Visibility::Hidden,
            }
        }
        if let Some(p) = p {
            let (_, _, a_heart, a_frame) = p.draw_points();
            for (h, base, is_frame) in &d.materials {
                if let Some(mut m) = native_materials.get_mut(h) {
                    m.params.opacities.x = base * if *is_frame { a_frame } else { a_heart };
                }
            }
        }
    }
}
