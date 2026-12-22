//! STREAK / POLESTREAK ribbon trails on the lab host (ribbons-speedometer.md 1): tf_core::ribbons fed
//! by the combat consumers' calls (`Control::ribbon_calls`, owner = actor and slot), drawn as triangle
//! strips (expanded to a triangle list) with `stuff\streak_pc.dds` in the streak material 0x4d70:
//! straight alpha, depth test without write, two-sided, no alpha test, repeat-U sampler. Per frame in
//! the native order: ageing / detach, then this frame's appends, then the draw. Points are lab space.
use super::{actor::Control, character::Source, shooting::Shooting};
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor, ImageType};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use crate::TextureFormats;

/// Node life L and colour of the STREAK draw 0x423870 (0x80808080; the native material doubles the vertex colour as the
/// in-game ribbon shader does - `add_pp r0, v0, v0`, live REND-8 - so the grey is 1.0 x the texture).
const LIFE: f32 = 0.3;
const ARGB: u32 = 0x8080_8080;

#[derive(Component)]
pub struct RibbonMesh;

#[derive(Resource, Default)]
pub struct Ribbons {
    pub manager: tf_core::ribbons::Manager,
    mesh: Option<Handle<Mesh>>,
    pub error: Option<String>,
    pub drawn: usize,
    sample: Option<(Vec3, u32, usize)>,
    /// Thrown-object streak frames (object x frame) fed to the keyed table.
    pub streak_frames: u64,
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    mut commands: Commands,
    time: Res<Time>,
    source: Res<Source>,
    device: Res<TextureFormats>,
    mut ribbons: ResMut<Ribbons>,
    mut control: ResMut<Control>,
    mut shooting: ResMut<Shooting>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    marked: Query<Entity, With<RibbonMesh>>,
    props: Option<Res<super::props::Props>>,
    (npc, ai): (Option<Res<super::npc::Npc>>, Option<Res<super::actors::AiActors>>),
) {
    if ribbons.mesh.is_none() && ribbons.error.is_none() {
        let loaded = (|| -> Result<Handle<Image>, String> {
            let dds = source.0.read("stuff\\streak_pc.dds").map_err(|e| format!("{e:#}"))?;
            let sampler = ImageSampler::Descriptor(ImageSamplerDescriptor { address_mode_u: ImageAddressMode::Repeat, ..ImageSamplerDescriptor::linear() });
            let image = Image::from_buffer(&dds, ImageType::Extension("dds"), device.0, true, sampler, RenderAssetUsages::RENDER_WORLD).map_err(|e| format!("streak texture: {e}"))?;
            Ok(images.add(image))
        })();
        match loaded {
            Ok(texture) => {
                let mut p = crate::native_material::NativeParams::default();
                p.flags = Vec4::new(1.0, 0.0, 0.0, 0.0);
                p.flags2 = Vec4::new(0.0, 0.0, 0.0, 1.0);
                p.layer0_diffuse = Vec4::ONE;
                p.opacities = Vec4::ONE;
                let material = materials.add(crate::native_material::NativeMaterial {
                    params: p,
                    base: Some(texture),
                    layer1: None,
                    specular: None,
                    normal: None,
                    env: None,
                    alpha_mode: AlphaMode::Blend,
                    cull: 2,
                    native_blend: 0,
                });
                let mesh = meshes.add(Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default()));
                commands.spawn((Mesh3d(mesh.clone()), MeshMaterial3d(material), Transform::default(), Name::new("native ribbons"), bevy::camera::visibility::NoFrustumCulling, bevy::light::NotShadowCaster, RibbonMesh));
                ribbons.mesh = Some(mesh);
            }
            Err(e) => ribbons.error = Some(e),
        }
    }
    let mut calls = std::mem::take(&mut control.ribbon_calls);
    if std::env::var("TF_RIBBON_DEBUG").is_ok_and(|v| v == "1") {
        // LAB probe: a 2-unit-tall test ribbon circling the actor at radius 6 (owner 0xffff).
        let t = time.elapsed_secs() * 3.0;
        let c = control.position + Vec3::Y * 4.0;
        let d = Vec3::new(t.cos(), 0.0, t.sin());
        calls.push((0xffff, [c + d * 6.0, c + d * 6.0 + Vec3::Y * 2.0]));
    }
    let Some(mesh) = ribbons.mesh.clone() else { return };
    let dt = time.delta_secs();
    let Ribbons { manager, .. } = &mut *ribbons;
    manager.update(dt);
    for (owner, pts) in calls {
        manager.add(owner, pts, LIFE, ARGB, 0, false);
    }
    // Thrown-object speed streaks 0x45da30 (ribbons-speedometer.md "REND-8") [Observed], from the entity update's
    // whoosh pass 0x4f3670 (thrown, not held, |v| > 0.5): with |v|^2 >= 25 and the player's base point within 20,
    // four keyed ribbons (keys E, E+0xb0, E+0x160, E+0x210) of life 0.3 and grey trunc(128 - 6.4 d) in every byte
    // trail the four edges of the 2L x 2h cross-section (L = the x half extent, or z when it is larger: then the
    // section is turned 0x4000 about y; h = the y half extent) in the body frame: top, bottom, right, left.
    // LAB: the half extents are the prop box's (compound props too). Thrown robots (the creature record) are fed below.
    let mut streaks = 0u32;
    if let Some(props) = props.as_deref() {
        let player = control.body_centre();
        for (i, p) in props.props.iter().enumerate() {
            if !p.thrown || p.held || p.resting {
                continue;
            }
            let v2 = p.velocity.length_squared();
            let d = (player - p.position).length();
            if v2 <= 0.25 || v2 < 25.0 || d > 20.0 {
                continue;
            }
            let half = p.ty.size * 0.5;
            let (l, h) = (if half.x > half.z { half.x } else { half.z }, half.y);
            let local = |x: f32, y: f32| if half.x >= half.z { Vec3::new(x, y, 0.0) } else { Vec3::new(0.0, y, -x) };
            let world = |x: f32, y: f32| p.position + p.rotation * local(x, y);
            let edges = [
                [world(-l, h), world(l, h)],
                [world(-l, -h), world(l, -h)],
                [world(l, -h), world(l, h)],
                [world(-l, -h), world(-l, h)],
            ];
            let g = (128.0 - 6.4 * d) as u32;
            let argb = g * 0x0101_0101;
            for (k, pts) in edges.into_iter().enumerate() {
                manager.add_keyed(0x5354_0000_0000 | ((i as u64) << 4) | k as u64, pts, LIFE, argb, 0, false);
            }
            streaks += 1;
        }
    }

    // Thrown robots: the creature record's shape is the character capsule (type 7), whose extents 0x4f2f40 gives as
    // (r, core half length, r) - so L = r, h = the half segment, no 0x4000 turn - in the capsule body's frame, which
    // never turns (inverse inertia 0; identity rotation INFERRED) (ribbons-speedometer.md "Thrown-robot streaks").
    {
        let player = control.body_centre();
        let mut victims: Vec<(u64, (Vec3, f32, f32))> = Vec::new();
        if let Some(s) = control.creature.streak {
            victims.push((0xfffe, s));
        }
        if let Some(s) = npc.as_deref().and_then(|n| n.creature.streak) {
            victims.push((0xffff, s));
        }
        if let Some(ai) = ai.as_deref() {
            for (i, a) in ai.actors.iter().enumerate() {
                if let Some(s) = a.control.creature.streak {
                    victims.push((i as u64, s));
                }
            }
        }
        for (id, (c, r, h)) in victims {
            let d = (player - c).length();
            if d > 20.0 {
                continue;
            }
            let at = |x: f32, y: f32| c + Vec3::new(x, y, 0.0);
            let edges = [[at(-r, h), at(r, h)], [at(-r, -h), at(r, -h)], [at(r, -h), at(r, h)], [at(-r, -h), at(-r, h)]];
            let g = (128.0 - 6.4 * d) as u32;
            for (k, pts) in edges.into_iter().enumerate() {
                manager.add_keyed(0x5354_1000_0000 | (id << 4) | k as u64, pts, LIFE, g * 0x0101_0101, 0, false);
            }
            streaks += 1;
            control.robot_streak_ticks += 1;
        }
    }

    let strips = manager.strips();
    let scale = control.scale_factor().max(1e-6);
    let debug = std::env::var("TF_RIBBON_DEBUG").is_ok_and(|v| v == "1");
    let (mut positions, mut uvs, mut colors, mut indices) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for s in &strips {
        let base = positions.len() as u32;
        for v in &s.verts {
            positions.push((v.pos * scale).to_array());
            uvs.push([v.tu, v.tv]);
            // LAB probe: TF_RIBBON_DEBUG=1 draws every vertex opaque white.
            let a = if debug { 0xffff_ffff } else { v.argb };
            colors.push([(a >> 16) & 0xff, (a >> 8) & 0xff, a & 0xff, a >> 24].map(|c| c as f32 / 255.0));
        }
        for i in 0..s.verts.len().saturating_sub(2) as u32 {
            indices.extend([base + i, base + i + 1, base + i + 2]);
        }
    }
    ribbons.streak_frames += u64::from(streaks);
    ribbons.drawn = strips.len();
    ribbons.sample = strips.first().and_then(|s| s.verts.first().copied()).map(|v| (v.pos, v.argb, strips[0].verts.len()));
    if indices.is_empty() {
        // Keep one zero-area transparent triangle (an empty buffer has no slab allocation).
        positions.extend([[0.0f32; 3]; 3]);
        uvs.extend([[0.0f32; 2]; 3]);
        colors.extend([[0.0f32; 4]; 3]);
        indices.extend([0u32, 1, 2]);
    }
    let count = positions.len();
    if let Some(mut m) = meshes.get_mut(&mesh) {
        m.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
        m.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
        m.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
        m.insert_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0f32, 0.0, 1.0]; count]);
        m.insert_indices(Indices::U32(indices));
    }
    let r = &ribbons;
    shooting.ribbon_stats = serde_json::json!({
        "error": r.error, "strips": r.drawn, "trails": r.manager.active_trails(), "nodes": r.manager.live_nodes(), "stats": r.manager.stats, "streak_frames": r.streak_frames, "entities": marked.iter().count(), "mesh_vertices": r.mesh.as_ref().and_then(|m| meshes.get(m)).map(|m| m.count_vertices()), "sample": r.sample.map(|(p, argb, n)| serde_json::json!({"pos": p.to_array(), "argb": format!("{argb:08x}"), "verts": n})),
        "scope": "STREAK / POLESTREAK ribbons (ribbons-speedometer.md 1); vertex colour doubled as the in-game ribbon shader does (0x80 grey = 1.0, Observed live)",
    });
}
