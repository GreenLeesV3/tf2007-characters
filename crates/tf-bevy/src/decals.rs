//! Ground decals (REND-9): the host of tf_core::decal. Requests come from every actor's Control (landings,
//! FLOORIMPACT footprints, slams, explosions, Scorponok's dig); the store runs in the native frame (lab z mirrored);
//! the world triangles are the lab course (and the level when TF_LEVEL is set); the six textures are the
//! `NAME_NG` specials of stuff\things (materials 57 / 58 / 59), drawn through the native material path.
//! LAB: lab course faces carry no surface class and are taken as Tarmac (1) like the lab wall host; the decal LCG
//! seed is fixed (the native shared LCG's runtime seed is unknown).
use bevy::prelude::*;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};

use super::actor::Control;
use super::native_material::NativeMaterial;
use super::LabCamera;
use super::character::Source;

#[derive(Resource, Default)]
pub struct Decals {
    store: Option<tf_core::decal::Store>,
    rng: Option<tf_core::firing::Lcg>,
    frame: u32,
    materials: Option<Vec<Option<Handle<NativeMaterial>>>>,
    pub error: Option<String>,
    /// Per slot: entity, mesh, creation frame and colour revision of what is drawn.
    drawn: Vec<Option<(Entity, Handle<Mesh>, u32, u32)>>,
    pub requests: u32,
    pub missing_texture: u32,
}

impl Decals {
    pub fn dump(&self) -> serde_json::Value {
        let s = self.store.as_ref().map(|s| s.stats.clone()).unwrap_or_default();
        serde_json::json!({
            "requests": self.requests, "live": self.store.as_ref().map_or(0, |s| s.live()),
            "added": s.added, "duplicates": s.duplicates, "empty": s.empty, "evicted": s.evicted, "no_slot": s.no_slot,
            "triangles": self.store.as_ref().map_or(0, |s| s.slots.iter().flatten().map(|d| d.triangles.len()).sum::<usize>()),
            "textures": self.store.as_ref().map(|s| s.slots.iter().flatten().map(|d| tf_core::decal::TEXTURES[usize::from(d.texture)]).collect::<Vec<_>>()),
            "missing_texture": self.missing_texture, "error": self.error,
        })
    }
}

fn mirror(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, -v.z)
}

/// World collision triangles overlapping the native AABB (min, max), in the native frame.
fn world_triangles(min: Vec3, max: Vec3) -> Vec<tf_core::decal::WorldTriangle> {
    // Lab frame box: the z mirror swaps the z bounds.
    let (lmin, lmax) = (Vec3::new(min.x, min.y, -max.z), Vec3::new(max.x, max.y, -min.z));
    let mut out = Vec::new();
    let mut add = |world: &tf_core::solver::StaticWorld| {
        for i in world.query(lmin, lmax) {
            let t = &world.triangles[i];
            // LAB: unclassed lab faces count as Tarmac (1).
            let class = world.class(i).unwrap_or(1);
            // The z mirror reverses winding: swap two vertices so face normals keep pointing out.
            let v = t.vertices.map(mirror);
            out.push(tf_core::decal::WorldTriangle { vertices: [v[0], v[2], v[1]], class });
        }
    };
    // The course world is the level's when TF_LEVEL is set.
    add(&super::actors::course_world());
    out
}

pub fn update(
    mut commands: Commands,
    mut control: ResMut<Control>,
    source: Res<Source>,
    mut decals: ResMut<Decals>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut native_materials: ResMut<Assets<NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<crate::TextureFormats>,
    cameras: Query<(&Transform, &Projection), With<LabCamera>>,
    mut visibility: Query<&mut Visibility>,
) {
    let decals = &mut *decals;
    decals.frame = decals.frame.wrapping_add(1);
    let frame = decals.frame;
    if decals.materials.is_none() && decals.error.is_none() {
        let built = source.0.read(tf_source::scenes::THINGS_SCENE).map_err(|e| e.to_string()).and_then(|things: Vec<u8>| -> Result<Vec<Option<Handle<NativeMaterial>>>, String> {
            let mut out = Vec::new();
            for name in tf_core::decal::TEXTURES {
                // Only `_NG` names exist for the six decal objects; draw 0's material.
                let handle = match tf_formats::nu20::scene::object(&things, &format!("{name}_NG"))? {
                    Some(object) => super::dress::build_parts(&object, &mut meshes, &mut native_materials, &mut images, &device)?.into_iter().next().map(|(_, m)| m),
                    None => None,
                };
                out.push(handle);
            }
            Ok(out)
        });
        match built {
            Ok(m) => decals.materials = Some(m),
            Err(e) => decals.error = Some(e),
        }
    }
    let store = decals.store.get_or_insert_with(tf_core::decal::Store::new);
    let rng = decals.rng.get_or_insert_with(|| tf_core::firing::Lcg::new(0x5c0999));
    let scale = control.scale_factor().max(1e-6);
    let Ok((cam, projection)) = cameras.single() else { return };
    let eye = cam.translation / scale;
    let (fov, aspect) = match projection {
        Projection::Perspective(p) => (p.fov, p.aspect_ratio),
        _ => (1.0, 1.0),
    };
    let camera = tf_core::decal::Camera {
        position: mirror(eye),
        forward: mirror(cam.forward().as_vec3()),
        right: mirror(cam.right().as_vec3()),
        slope: (fov * 0.5).tan() * aspect,
    };
    for (at, size) in std::mem::take(&mut control.decal_requests) {
        decals.requests += 1;
        store.add(mirror(at), size, frame, rng, &camera, &world_triangles);
    }
    // Fade (one triangle per drawable decal per tick) behind the view test 0x50d0f0(c, size, near -5, far 75).
    let view = tf_core::visibility::View::perspective(eye, cam.forward().as_vec3(), cam.right().as_vec3(), cam.up().as_vec3(), fov, aspect);
    let visible = |d: &tf_core::decal::Decal| tf_core::visibility::on_screen(&view, mirror(d.centre), d.size, -5.0, 75.0);
    store.fade(camera.position, &visible);
    // Mirror the store into mesh entities (slot order, no sort).
    decals.drawn.resize(tf_core::decal::SLOTS, None);
    for (i, slot) in store.slots.iter().enumerate() {
        let current = decals.drawn[i].as_ref().map(|(_, _, f, r)| (*f, *r));
        match slot {
            None => {
                if let Some((e, ..)) = decals.drawn[i].take() {
                    commands.entity(e).despawn();
                }
            }
            Some(d) if current.map(|(f, _)| f) != Some(d.frame) => {
                if let Some((e, ..)) = decals.drawn[i].take() {
                    commands.entity(e).despawn();
                }
                if d.triangles.is_empty() {
                    continue;
                }
                let Some(material) = decals.materials.as_ref().and_then(|m| m.get(usize::from(d.texture)).cloned().flatten()) else {
                    decals.missing_texture += 1;
                    continue;
                };
                let mesh = meshes.add(build_mesh(d));
                let e = commands
                    .spawn((Name::new("decal"), Mesh3d(mesh.clone()), MeshMaterial3d(material), Transform::from_scale(Vec3::splat(scale)), Visibility::Visible, bevy::light::NotShadowCaster))
                    .id();
                decals.drawn[i] = Some((e, mesh, d.frame, d.revision));
            }
            Some(d) => {
                if let Some((e, mesh, _, revision)) = decals.drawn[i].as_mut() {
                    if *revision != d.revision {
                        if let Some(mut m) = meshes.get_mut(&*mesh) {
                            m.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours(d));
                        }
                        *revision = d.revision;
                    }
                    if let Ok(mut v) = visibility.get_mut(*e) {
                        *v = if visible(d) { Visibility::Visible } else { Visibility::Hidden };
                    }
                }
            }
        }
    }
    control.decal_dump = decals.dump();
}

fn colours(d: &tf_core::decal::Decal) -> Vec<[f32; 4]> {
    d.colours
        .iter()
        .flat_map(|c| {
            let a = (c >> 24) as f32 / 255.0;
            let g = (c & 0xff) as f32 / 255.0;
            [[g, g, g, a]; 3]
        })
        .collect()
}

/// Non-indexed triangle list in the lab frame (z mirrored, winding swapped so front faces stay front).
fn build_mesh(d: &tf_core::decal::Decal) -> Mesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut uvs = Vec::new();
    for (tri, uv) in &d.triangles {
        let n = mirror((tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize_or_zero());
        for k in [0usize, 2, 1] {
            positions.push(mirror(tri[k]).to_array());
            normals.push(n.to_array());
            uvs.push(uv[k].to_array());
        }
    }
    let count = positions.len() as u32;
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD | RenderAssetUsages::MAIN_WORLD);
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours(d));
    mesh.insert_indices(Indices::U32((0..count).collect()));
    mesh
}
