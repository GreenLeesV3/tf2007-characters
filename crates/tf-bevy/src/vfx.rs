//! VFX timelines on the LAB host (tf_core::vfx): muzzle flashes and explosion effects queued by
//! shooting.rs, resolved through vfxremap.cfg to vfx.cfg blocks, started at the muzzle / impact
//! point (native frame), `Special` keys drawn as the named stuff\vfx_pc.gsc objects with their
//! animated matrix and fade (opacity multiplies the materials' alpha), `Particle` keys started as
//! continuous emitters in the particle system. Muzzle effects start along the shot (0x4154f0) and are
//! glued every frame to the weapon's action slot matrix, or the vehicle weapon point's position (0x43ba90,
//! tf_core::vfx::MuzzleHandles; live-matched, weapons.md 2.7). `PART` keys spawn `.par` effects from misc\general.par
//! (tf_core::par, ticked after the player as 0x4f1b40 does): trails and debris bursts go to the particle system;
//! the part collision sweep is the lab course ray [INFERRED stand-in for 0x64e530]. The draw pass 0x6524e0 draws each
//! live meshed part (no Disable Draw) as its stuff\things_pc.gsc object (the general model set 0x762328 is the
//! "Things Scene" loaded at 0x515fb2 from stuff\things.gsc [Observed]), found by the 16-byte case-sensitive name compare 0x64b7a0 / 0x65b880 (first match in table
//! order: "BuildingDebris_0" -> BuildingDebris_01), with matrix = rotation x Instance Scale at the part; the model
//! box cull 0x582d10 runs against the lab camera; a part not drawn (culled or no model) dies through 0x64d950 unless
//! flag 0x10. Not reproduced: SFX keys, the part tint (no shipped type sets one; counted), the model LOD fade.
use super::{LabCamera, character::Source, particles::Particles, shooting::Shooting};
use crate::native_material::NativeMaterial;
use bevy::prelude::*;
use crate::TextureFormats;
use std::collections::BTreeMap;
use tf_core::vfx::Player;

type Parts = Vec<(Handle<Mesh>, Handle<NativeMaterial>)>;

/// A resolved `.par` debris model: the scene object's name, parts and box (+0x80 / +0x90).
#[derive(Clone)]
struct Debris {
    object: String,
    parts: Parts,
    min: Vec3,
    max: Vec3,
}

/// strncmp(a, b, 16) == 0 (0x65b880 with count 16): the first 16 bytes, stopping at the end of either name.
fn same16(a: &str, b: &str) -> bool {
    let k = |s: &str| s.as_bytes()[..s.len().min(16)].to_vec();
    k(a) == k(b)
}

#[derive(Resource, Default)]
pub struct Vfx {
    player: Option<Player>,
    remap: BTreeMap<String, Option<String>>,
    scene: Vec<u8>,
    objects: BTreeMap<String, Option<Parts>>,
    live: BTreeMap<(u64, usize), (Entity, Vec<Handle<NativeMaterial>>)>,
    /// The player's two weapons' live muzzle-effect handles (weapon record +0x50 / +0x60).
    pub muzzle: [tf_core::vfx::MuzzleHandles; 2],
    /// Muzzle-effect frames glued (handle x frame) and how many of them sat on slot 11 / 12 afterwards.
    pub muzzle_glued: u64,
    pub muzzle_on_slot: u64,
    pub error: Option<String>,
    pub started: usize,
    pub unresolved: std::collections::BTreeSet<String>,
    /// `.par` trail emits (part x frame x trail) and debris bursts handed to the particle system.
    pub par_trail_frames: u64,
    pub par_bursts: u64,
    /// Effect-row `.par` one-shots spawned (CarTyres).
    pub par_rows: u64,
    /// The things scene (the debris models) and its object names in table order.
    things: Vec<u8>,
    things_names: Vec<String>,
    debris: BTreeMap<String, Option<Debris>>,
    /// Drawn part entities per part slot (entity, model object name).
    debris_live: BTreeMap<usize, (Entity, String)>,
    pub par_drawn_frames: u64,
    pub par_culled_frames: u64,
    pub par_tinted_frames: u64,
    pub par_tint_seen: Option<[f32; 3]>,
}

/// Counts a glued muzzle effect and whether its matrix now equals a glue frame (on-foot effects).
fn vfx_glued_check(player: &Player, id: u64, vehicle: bool, glue: &super::shooting::MuzzleGlue, glued: &mut u64, on_slot: &mut u64) {
    let Some(inst) = player.instances.iter().find(|i| i.id == id) else { return };
    *glued += 1;
    let same = |m: Option<Mat4>| m.is_some_and(|m| m.abs_diff_eq(inst.matrix, 1e-5));
    if !vehicle && (same(glue.slot11) || same(glue.slot12)) {
        *on_slot += 1;
    }
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    mut commands: Commands,
    time: Res<Time>,
    source: Res<Source>,
    mut vfx: ResMut<Vfx>,
    mut shooting: ResMut<Shooting>,
    mut particles: ResMut<Particles>,
    mut control: ResMut<super::actor::Control>,
    // The camera's tick transform (not the drawn, blended one: tick.rs); the lab camera has no parent.
    cameras: Query<(&Transform, &Projection), With<LabCamera>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<TextureFormats>,
) {
    if vfx.player.is_none() && vfx.error.is_none() {
        let loaded = (|| -> Result<(Player, BTreeMap<String, Option<String>>, Vec<u8>, Vec<u8>, Vec<String>), String> {
            let text = |p: &str| -> Result<String, String> {
                Ok(String::from_utf8_lossy(&source.0.read(p).map_err(|e| format!("{e:#}"))?).into_owned())
            };
            let blocks = tf_core::vfx::parse(&text("vfx.cfg")?)?;
            let remap = tf_core::vfx::parse_remap(&text("vfxremap.cfg")?)
                .into_iter()
                .map(|(k, v)| (k.to_ascii_uppercase(), v))
                .collect();
            let scene = source.0.read("stuff\\vfx_pc.gsc").map_err(|e| format!("{e:#}"))?;
            let mut player = Player::new(blocks);
            // Misc\General.PAR is loaded before VFX.cfg is parsed (0x5020a3), so PART names resolve against it.
            let par = source.0.read("misc\\general.par").map_err(|e| format!("{e:#}")).and_then(|b| tf_formats::par::parse(&b))?;
            let mut effects = tf_core::par::Effects::default();
            effects.load(par.types, false);
            player.set_effects(effects);
            let things = source.0.read(tf_source::scenes::THINGS_SCENE).map_err(|e| format!("{e:#}"))?;
            let names = tf_formats::nu20::scene::names(&things)?;
            Ok((player, remap, scene, things, names))
        })();
        match loaded {
            Ok((player, remap, scene, things, names)) => {
                vfx.player = Some(player);
                vfx.remap = remap;
                vfx.scene = scene;
                vfx.things = things;
                vfx.things_names = names;
            }
            Err(e) => vfx.error = Some(e),
        }
    }
    let Some(mut player) = vfx.player.take() else { return };
    let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
    let scale = control.scale_factor().max(1e-6);
    // Start requested effects.
    for r in shooting.vfx_requests.drain(..) {
        let block = match vfx.remap.get(&r.name.to_ascii_uppercase()) {
            Some(Some(b)) => player.find(b),
            Some(None) => continue, // EffectNeeded: no effect natively
            None => player.find(&r.name),
        };
        let Some(block) = block else {
            vfx.unresolved.insert(r.name);
            continue;
        };
        // Native yaw for the lab heading (lab forward (sin h, cos h) mirrors to (sin h, -cos h)).
        let a = std::f32::consts::PI - r.heading;
        let (s, c) = a.sin_cos();
        let p = mirror(r.position);
        let m = r.matrix.unwrap_or_else(|| Mat4::from_cols_array(&[c, 0., -s, 0., 0., 1., 0., 0., s, 0., c, 0., p.x, p.y, p.z, 1.]));
        if let Some(id) = player.start(block, m) {
            vfx.started += 1;
            if let Some((weapon, code, vehicle)) = r.glue.filter(|g| g.0 < 2) {
                vfx.muzzle[weapon].insert(&mut player, id, code, vehicle);
            }
        }
    }
    // 0x43ba90: keep the live muzzle effects on the muzzle (code 0 -> slot 11; 1 -> slot 12 when active, else
    // 11; vehicle -> the barrel point's position). Code 2 (slot 1) is not used by the lab's shots.
    let glue = &shooting.muzzle_glue;
    for handles in vfx.muzzle.iter_mut() {
        handles.glue(&mut player, |code, vehicle| {
            use tf_core::vfx::Glue;
            if vehicle {
                return glue.vehicle.get(usize::from(code)).copied().map(Glue::Position);
            }
            match code {
                1 if glue.slot12_live => glue.slot12.or(glue.slot11).map(Glue::Matrix),
                0 | 1 => glue.slot11.map(Glue::Matrix),
                _ => None,
            }
        });
    }
    let (mut glued, mut on_slot) = (0, 0);
    for handles in &vfx.muzzle {
        for (id, _, vehicle) in handles.slots.iter().flatten() {
            vfx_glued_check(&player, *id, *vehicle, glue, &mut glued, &mut on_slot);
        }
    }
    vfx.muzzle_glued += glued;
    vfx.muzzle_on_slot += on_slot;
    let projection = cameras.single().ok().map(|(_, p)| p.clone());
    let camera = cameras.single().map(|(t, _)| GlobalTransform::from(*t));
    let Ok(camera) = camera else {
        vfx.player = Some(player);
        return;
    };
    // Effect-row `.par` one-shots (0x64db80 by name, then 0x64ded0 count 1: no scale lookup, no record-0 check).
    for (name, at) in std::mem::take(&mut control.par_requests) {
        let spawned = player.effects.as_mut().and_then(|e| e.find(&name).and_then(|r| e.spawn(r, mirror(at), 1)));
        if spawned.is_some() {
            vfx.par_rows += 1;
        } else {
            vfx.unresolved.insert(format!("par row {name}"));
        }
    }
    let camera_native = mirror(camera.translation() / scale);
    let (draws, emits) = player.update(time.delta_secs(), camera_native);
    // The Effects-Manager part tick after the player (0x4f1b40 -> 0x651a50), in the native frame against the lab
    // course (mirrored), face normal towards the ray.
    let world = super::actors::course_world();
    let ray = |o: Vec3, d: Vec3, len: f32| -> Option<(f32, Vec3, Vec3)> {
        let (ol, dl) = (mirror(o), mirror(d));
        let end = ol + dl * len;
        let mut best: Option<(f32, usize)> = None;
        for i in world.query(ol.min(end) - Vec3::splat(0.01), ol.max(end) + Vec3::splat(0.01)) {
            if let Some((t, _)) = super::shooting::ray_triangle(ol, dl, &world.triangles[i].vertices) {
                if t >= 0.0 && t <= len && best.is_none_or(|(b, _)| t < b) {
                    best = Some((t, i));
                }
            }
        }
        let (t, i) = best?;
        let v = world.triangles[i].vertices;
        let mut n = (v[1] - v[0]).cross(v[2] - v[0]).normalize_or_zero();
        if n.dot(dl) > 0.0 {
            n = -n;
        }
        Some((t, mirror(ol + dl * t), mirror(n)))
    };
    let mut par_events = player.tick_effects(time.delta_secs(), camera_native, &ray);
    // Draw pass 0x6524e0 (after the tick): draw or kill each live part.
    let view = match projection.as_ref() {
        Some(Projection::Perspective(p)) => Some((
            tf_core::visibility::View::perspective(camera.translation() / scale, camera.forward().as_vec3(), camera.right().as_vec3(), camera.up().as_vec3(), p.fov, p.aspect_ratio),
            p.near / scale,
            p.far / scale,
        )),
        _ => None,
    };
    let mut drawn_slots = std::collections::BTreeSet::new();
    if let Some(effects) = player.effects.as_mut() {
        use tf_core::par::flag;
        for i in 0..effects.parts.len() {
            let p = effects.parts[i].clone();
            if !p.alive || p.flags & flag::DISABLE_DRAW != 0 {
                continue;
            }
            let model = match p.mesh.as_deref() {
                Some(name) => {
                    if !vfx.debris.contains_key(name) {
                        let found = vfx.things_names.iter().find(|n| same16(n, name)).cloned();
                        let built = found.as_deref().and_then(|object| match tf_formats::nu20::scene::object(&vfx.things, object) {
                            Ok(Some(o)) => super::dress::build_parts(&o, &mut meshes, &mut materials, &mut images, &device)
                                .ok()
                                .map(|parts| Debris { object: object.to_string(), parts, min: Vec3::from(o.bbox_min), max: Vec3::from(o.bbox_max) }),
                            _ => None,
                        });
                        if built.is_none() {
                            vfx.unresolved.insert(format!("par mesh {name}"));
                        }
                        vfx.debris.insert(name.to_string(), built);
                    }
                    vfx.debris.get(name).cloned().flatten()
                }
                None => None,
            };
            // Native matrix: rotation scaled by Instance Scale (when not 1), at the part position.
            let native = Mat3::from_quat(p.rotation) * p.instance_scale;
            let visible = model.as_ref().is_some_and(|d| {
                let Some((v, near, far)) = view.as_ref() else { return true };
                let mut corners = [Vec3::ZERO; 8];
                for (k, c) in corners.iter_mut().enumerate() {
                    let local = Vec3::new(
                        if k & 1 != 0 { d.max.x } else { d.min.x },
                        if k & 2 != 0 { d.max.y } else { d.min.y },
                        if k & 4 != 0 { d.max.z } else { d.min.z },
                    );
                    *c = mirror(native * local + p.position);
                }
                tf_core::visibility::corners_frustum(v, &corners, *near, *far) != tf_core::visibility::BoxVisibility::Outside
            });
            if !visible {
                vfx.par_culled_frames += 1;
                if p.flags & flag::NO_OFFSCREEN_DEATH == 0 {
                    par_events.extend(effects.kill(i));
                }
                continue;
            }
            let d = model.expect("visible implies a model");
            vfx.par_drawn_frames += 1;
            if p.tint != [1.0; 3] {
                vfx.par_tinted_frames += 1;
                vfx.par_tint_seen = Some(p.tint);
            }
            drawn_slots.insert(i);
            if vfx.debris_live.get(&i).is_some_and(|(_, o)| *o != d.object) {
                if let Some((e, _)) = vfx.debris_live.remove(&i) {
                    commands.entity(e).despawn();
                }
            }
            if !vfx.debris_live.contains_key(&i) {
                let root = commands.spawn((Transform::default(), Visibility::default(), Name::new(format!("par {}", d.object)))).id();
                for (mesh, material) in &d.parts {
                    let part = commands.spawn((Mesh3d(mesh.clone()), MeshMaterial3d(material.clone()), bevy::light::NotShadowCaster)).id();
                    commands.entity(root).add_child(part);
                }
                vfx.debris_live.insert(i, (root, d.object.clone()));
            }
            let flip = Mat3::from_diagonal(Vec3::new(1.0, 1.0, -1.0));
            let lab = flip * native * flip;
            let affine = Mat4::from_cols(
                (lab.x_axis * scale).extend(0.0),
                (lab.y_axis * scale).extend(0.0),
                (lab.z_axis * scale).extend(0.0),
                (mirror(p.position) * scale).extend(1.0),
            );
            commands.entity(vfx.debris_live[&i].0).insert(Transform::from_matrix(affine));
        }
    }
    let stale: Vec<usize> = vfx.debris_live.keys().filter(|k| !drawn_slots.contains(k)).copied().collect();
    for k in stale {
        if let Some((e, _)) = vfx.debris_live.remove(&k) {
            commands.entity(e).despawn();
        }
    }
    if let Some(system) = particles.system.as_mut() {
        for e in par_events {
            match e {
                tf_core::par::Event::Trail { kind, position, rate, scale } => match system.find(&kind) {
                    // 0x5d6f80: the per-frame grid emitter on the debris-scaled type (0x5d6b50).
                    Some(ty) => {
                        let ty = system.scaled(ty, scale);
                        system.emit(ty, position, rate, time.delta_secs(), [Vec3::X, Vec3::Y, Vec3::Z], true);
                        vfx.par_trail_frames += 1;
                    }
                    None => {
                        vfx.unresolved.insert(format!("par trail {kind}"));
                    }
                },
                tf_core::par::Event::Burst { kind, position, normal, scale } => match system.find(&kind) {
                    // 0x5dce80: one cycle of the scaled type. An impact burst then gets 0x614c80(identity, normal) through
                    // 0x5c1550 (0x651d44..0x651d98): y = the hit normal the part sweep stored at part +0xb0 (the world
                    // ray's result +0x20, 0x64e92a..0x64e969), x = normalize(y x (0, 0, 1)), z = x x y [Observed];
                    // the die burst keeps the identity (0x64d9d6).
                    Some(ty) => {
                        let ty = system.scaled(ty, scale);
                        let rows = normal.map_or([Vec3::X, Vec3::Y, Vec3::Z], tf_core::shield::spray_frame);
                        system.start_emitter(ty, position, rows, 1);
                        vfx.par_bursts += 1;
                    }
                    None => {
                        vfx.unresolved.insert(format!("par burst {kind}"));
                    }
                },
            }
        }
    }
    // Particle keys -> continuous emitters.
    if let Some(system) = particles.system.as_mut() {
        for e in emits {
            match system.find(&e.kind) {
                Some(ty) => system.start_emitter(ty, e.position, e.rows, -1),
                None => {
                    vfx.unresolved.insert(format!("particle {}", e.kind));
                }
            }
        }
    }
    // Special keys -> scene objects.
    let mut seen = std::collections::BTreeSet::new();
    for d in draws {
        let id = (d.instance, d.key);
        seen.insert(id);
        if !vfx.live.contains_key(&id) {
            let key = d.object.to_ascii_lowercase();
            if !vfx.objects.contains_key(&key) {
                let parts = match tf_formats::nu20::scene::object(&vfx.scene, &d.object) {
                    Ok(Some(object)) => super::dress::build_parts(&object, &mut meshes, &mut materials, &mut images, &device).ok(),
                    _ => None,
                };
                if parts.is_none() {
                    vfx.unresolved.insert(format!("object {}", d.object));
                }
                vfx.objects.insert(key.clone(), parts);
            }
            let Some(Some(parts)) = vfx.objects.get(&key).cloned() else { continue };
            let root = commands.spawn((Transform::default(), Visibility::default(), Name::new(format!("vfx {}", d.object)))).id();
            let mut own = Vec::new();
            for (mesh, material) in parts {
                let Some(base) = materials.get(&material).cloned() else { continue };
                let m = materials.add(base);
                own.push(m.clone());
                let part = commands.spawn((Mesh3d(mesh), MeshMaterial3d(m), bevy::light::NotShadowCaster)).id();
                commands.entity(root).add_child(part);
            }
            vfx.live.insert(id, (root, own));
        }
        let (root, own) = vfx.live.get(&id).cloned().unwrap();
        // Native row-vector matrix -> lab: columns = native rows, conjugated by the Z mirror.
        let c = d.matrix.to_cols_array();
        let flip = Mat3::from_diagonal(Vec3::new(1.0, 1.0, -1.0));
        let native = Mat3::from_cols(Vec3::new(c[0], c[1], c[2]), Vec3::new(c[4], c[5], c[6]), Vec3::new(c[8], c[9], c[10]));
        let lab = flip * native * flip;
        let t = mirror(Vec3::new(c[12], c[13], c[14])) * scale;
        let affine = Mat4::from_cols(
            (lab.x_axis * scale).extend(0.0),
            (lab.y_axis * scale).extend(0.0),
            (lab.z_axis * scale).extend(0.0),
            t.extend(1.0),
        );
        commands.entity(root).insert(Transform::from_matrix(affine));
        for m in &own {
            if let Some(mut mat) = materials.get_mut(m) {
                mat.params.opacities.x = d.alpha;
            }
        }
    }
    let gone: Vec<_> = vfx.live.keys().filter(|k| !seen.contains(k)).copied().collect();
    for k in gone {
        if let Some((e, own)) = vfx.live.remove(&k) {
            commands.entity(e).despawn();
            for m in own {
                materials.remove(&m);
            }
        }
    }
    shooting.vfx_stats = serde_json::json!({
        "started": vfx.started,
        "live_instances": player.instances.len(),
        "drawn_specials": vfx.live.len(),
        "unresolved": vfx.unresolved,
        "unported_keys": player.unported,
        "par": player.effects.as_ref().map(|e| serde_json::json!({
            "types": e.types.len(), "live_instances": e.live_instances(), "live_parts": e.live_parts(),
            "stats": format!("{:?}", e.stats), "fired": player.parts_fired, "missed": player.parts_missed, "stale": player.parts_stale,
            "trail_frames": vfx.par_trail_frames, "bursts": vfx.par_bursts, "rows": vfx.par_rows,
            "meshed_live": e.parts.iter().filter(|p| p.alive && p.mesh.is_some()).count(),
            "drawn_frames": vfx.par_drawn_frames, "culled_frames": vfx.par_culled_frames,
            "tinted_frames": vfx.par_tinted_frames, "tint_seen": vfx.par_tint_seen, "drawn_live": vfx.debris_live.len(),
            "models": vfx.debris.iter().map(|(k, v)| (k.clone(), v.as_ref().map(|d| d.object.clone()))).collect::<BTreeMap<_, _>>(),
        })),
        "muzzle": {"glued_frames": vfx.muzzle_glued, "on_slot": vfx.muzzle_on_slot,
                   "evicted": vfx.muzzle.iter().map(|h| h.evicted).sum::<u32>()},
        "error": vfx.error,
    });
    vfx.player = Some(player);
}
