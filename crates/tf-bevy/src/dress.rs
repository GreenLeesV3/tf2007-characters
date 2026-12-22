//! Vehicle-form dress: wheels the original draws from level scene objects, placed at rest
//! with the native composition (tf_core::vehicle_dress::rest_wheels): body turned 180
//! degrees about Y and offset by the family's VehicleOffset below the physics root, right
//! wheels yawed 180 in the root frame, per-type axle shifts, unit-radius meshes scaled by
//! the physics radius. The rest hub heights are an offline solution of the native
//! suspension law [INFERRED]. STATIC: suspension motion, steering and spin are not
//! simulated here (driving.rs animates them). Lights follow the native draw rules; FACEON
//! billboards (headlight glows) are expanded in the camera plane like the native vertex shader.
use super::Library;
use crate::character::{Preview, Source};
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageSampler, ImageType};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use crate::TextureFormats;
use std::collections::BTreeMap;
use tf_core::vehicle_dress::{Detail, for_vehicle, rest_wheels};
use bevy::tasks::{AsyncComputeTaskPool, Task, block_on, poll_once};
use std::sync::{Arc, Mutex};
use tf_source::scenes::{Resolved, SceneIndex, resolve_skin_indexed};

/// Lab level policy: the first level whose vehicleskins resolves the skin.
pub const LEVELS: [&str; 6] = ["city", "tranquility2", "airbase", "qatar", "hooverint", "cybertron"];

/// Dress wheel index (order of the native anchors), animated while driving (driving.rs).
#[derive(Component)]
pub struct DressWheel(pub usize);

/// Vehicle light mesh ("brake", "reverse", "head", "back"); visibility follows the native rules.
#[derive(Component)]
pub struct DressLight(pub &'static str);

/// One FACEON quad: its centre in the parent's (model-local, Z-mirrored) frame. The native vertex
/// shader (file 0x2993f0) places corner o at W = M(centre) + m * (-o.x * camera right + o.y *
/// camera up), m = RMS of M's axis lengths; the quad mesh holds (-o.x, o.y, 0) per corner and
/// `orient_faceons` sets its world transform to (M(centre), camera rotation, m).
#[derive(Component)]
pub struct FaceOnQuad(pub Vec3);

type Resolution = Result<(String, Resolved), String>;

#[derive(Resource, Default)]
pub struct Dress {
    cache: BTreeMap<String, Resolution>,
    /// Skins being resolved off the frame (LAB: the native game has its level scenes resident;
    /// the lab reads them from the archives, hundreds of MB for city, so it must not block).
    pending: BTreeMap<String, Task<Resolution>>,
    index: Option<Arc<Mutex<SceneIndex>>>,
    prefetched_for: Option<usize>,
    dressed_root: Option<Entity>,
    pub wheels: usize,
    pub lights: usize,
    pub status: Option<String>,
    pub light_status: Vec<String>,
}

fn point(v: [f32; 3]) -> [f32; 3] {
    [v[0], v[1], -v[2]]
}

/// Private scene-name index (derived data, kept with the research captures).
fn index_path() -> std::path::PathBuf {
    crate::cache_dir().join("scene-name-index.json")
}

fn resolve(source: &tf_source::GameSource, index: &Mutex<SceneIndex>, skin: &str) -> Resolution {
    let mut index = index.lock().map_err(|_| "scene index poisoned".to_string())?;
    let mut grew = false;
    let mut result = Err(format!("Skin {skin} resolves in no lab level"));
    for level in LEVELS {
        match resolve_skin_indexed(source, &mut index, level, skin, Detail::High) {
            Ok((found, added)) => {
                grew |= added;
                if let Some(found) = found {
                    result = Ok((level.to_string(), found));
                    break;
                }
            }
            Err(error) => {
                result = Err(format!("{level}: {error:#}"));
                break;
            }
        }
    }
    if grew {
        let path = index_path();
        let _ = std::fs::create_dir_all(path.parent().unwrap_or(&path));
        if let Ok(bytes) = serde_json::to_vec(&*index) {
            let _ = std::fs::write(&path, bytes);
        }
    }
    result
}

impl Dress {
    /// Start resolving a skin in the background unless it is known or in flight.
    fn request(&mut self, source: &Source, skin: &str) {
        if self.cache.contains_key(skin) || self.pending.contains_key(skin) {
            return;
        }
        let index = self
            .index
            .get_or_insert_with(|| {
                let loaded = std::fs::read(index_path()).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or_default();
                Arc::new(Mutex::new(loaded))
            })
            .clone();
        let (source, name) = (source.0.clone(), skin.to_string());
        let task = AsyncComputeTaskPool::get().spawn(async move { resolve(&source, &index, &name) });
        self.pending.insert(skin.to_string(), task);
    }

    fn poll(&mut self) {
        let done: Vec<String> = self
            .pending
            .iter_mut()
            .filter_map(|(skin, task)| block_on(poll_once(task)).map(|r| (skin.clone(), r)))
            .map(|(skin, r)| {
                self.cache.insert(skin.clone(), r);
                skin
            })
            .collect();
        for skin in done {
            self.pending.remove(&skin);
        }
    }

    /// Wheel and light skins a vehicle form needs.
    fn skins(name: &str) -> Vec<&'static str> {
        let Some(spec) = for_vehicle(name) else { return Vec::new() };
        let mut out: Vec<&'static str> = spec.wheel_skin.into_iter().collect();
        if let Some(l) = tf_core::vehicle_dress::lights(spec.native_type) {
            out.extend([l.brake, l.reverse, l.head, l.back].into_iter().flatten());
        }
        if spec.native_type == 28 {
            out.extend([tf_core::vehicle_dress::POLICE_BLUE, tf_core::vehicle_dress::POLICE_RED]);
        }
        out
    }
}

#[allow(clippy::too_many_arguments)]
pub fn attach(
    mut commands: Commands,
    lib: Res<Library>,
    source: Res<Source>,
    preview: Res<Preview>,
    mut dress: ResMut<Dress>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<TextureFormats>,
) {
    dress.poll();
    // Prefetch the vehicle form's skins as soon as a family member is selected.
    if dress.prefetched_for != Some(lib.selected) {
        dress.prefetched_for = Some(lib.selected);
        if let Some(f) = crate::actor::family(&lib, lib.selected).ok().flatten() {
            let vehicle = lib.catalog.characters[lib.candidates[f.vehicle]].name.clone();
            for skin in Dress::skins(&vehicle) {
                dress.request(&source, skin);
            }
        }
    }
    let Some(root) = preview.root else { return };
    if preview.selected != Some(lib.selected) || dress.dressed_root == Some(root) {
        return;
    }
    let needed = Dress::skins(&super::selected(&lib).name);
    for skin in &needed {
        dress.request(&source, skin);
    }
    if needed.iter().any(|s| dress.pending.contains_key(*s)) {
        dress.status = Some("resolving wheel/light scene objects in the background".into());
        return;
    }
    dress.dressed_root = Some(root);
    dress.wheels = 0;
    dress.lights = 0;
    dress.status = None;
    dress.light_status.clear();
    let name = &super::selected(&lib).name;
    let Some(spec) = for_vehicle(name) else { return };
    // VehicleOffset lives in the robot family's shared attributes; SCALE is the vehicle form's.
    let family = crate::actor::family(&lib, lib.selected).ok().flatten();
    let offset = family
        .and_then(|f| {
            lib.catalog.characters[lib.candidates[f.robot]].directives.iter().rev().find_map(|r| {
                let d = &r.directive;
                (d.key.eq_ignore_ascii_case("VehicleOffset") && d.arguments.len() >= 3).then(|| {
                    [0, 1, 2].map(|k| tf_core::anim_config::number(&d.arguments[k]).unwrap_or(f32::NAN))
                })
            })
        });
    let Some(offset) = offset.filter(|o| o.iter().all(|v| v.is_finite())) else {
        dress.status = Some(format!("{name}: no VehicleOffset in the robot family; wheels not placed"));
        return;
    };
    let model_scale = super::selected(&lib)
        .tuning
        .get("SCALE")
        .and_then(|v| v.first())
        .and_then(|v| tf_core::anim_config::number(v).ok())
        .unwrap_or(1.0);
    let Some(skin) = spec.wheel_skin else {
        dress.status = Some(format!("{name}: native type {} assigns no wheel skin", spec.native_type));
        return;
    };
    let found = dress
        .cache
        .get(skin)
        .cloned()
        .unwrap_or_else(|| Err(format!("{skin}: not resolved")));
    let (level, resolved) = match found {
        Ok(found) => found,
        Err(error) => {
            dress.status = Some(error);
            return;
        }
    };
    let object = &resolved.object;
    let result = (|| -> Result<(), String> {
        let parts = build_parts(object, &mut meshes, &mut materials, &mut images, &device)?;
        let mesh_handles: Vec<_> = parts.iter().map(|(m, _)| m.clone()).collect();
        let material_handles: Vec<_> = parts.iter().map(|(_, m)| m.clone()).collect();
        for (index, placed) in rest_wheels(&spec, offset, model_scale).into_iter().enumerate() {
            let transform = Transform::from_translation(Vec3::from_array(point(placed.translation)))
                .with_rotation(if placed.turned { Quat::from_rotation_y(std::f32::consts::PI) } else { Quat::IDENTITY })
                .with_scale(Vec3::splat(placed.scale));
            let wheel = commands
                .spawn((transform, Visibility::default(), DressWheel(index), Name::new(format!("wheel {skin}"))))
                .id();
            for (mesh, material) in mesh_handles.iter().zip(&material_handles) {
                let part = commands
                    .spawn((Mesh3d(mesh.clone()), MeshMaterial3d(material.clone())))
                    .id();
                commands.entity(wheel).add_child(part);
            }
            commands.entity(root).add_child(wheel);
            dress.wheels += 1;
        }
        // Lights: brake/reverse/back at T(VehicleOffset + (0,0,light_z)) * Root, head at
        // T(VehicleOffset) * Root; in the model frame: RotY180, 1/scale, (0, 0, light_z/scale).
        if let Some(lights) = tf_core::vehicle_dress::lights(spec.native_type) {
            let police = spec.native_type == 28;
            let mut kinds = vec![("brake", lights.brake), ("reverse", lights.reverse), ("head", lights.head), ("back", lights.back)];
            if police {
                use tf_core::vehicle_dress::{POLICE_BLUE, POLICE_RED};
                kinds.extend([(POLICE_BLUE, Some(POLICE_BLUE)), (POLICE_RED, Some(POLICE_RED))]);
            }
            for (kind, skin) in kinds {
                let Some(skin) = skin else { continue };
                let found = dress.cache.get(skin).cloned().unwrap_or_else(|| Err(format!("{skin}: not resolved")));
                let (_, resolved) = match found {
                    Ok(found) => found,
                    Err(error) => {
                        dress.light_status.push(format!("{kind} {skin}: {error}"));
                        continue;
                    }
                };
                if resolved.object.meshes.is_empty() && resolved.object.faceons.is_empty() {
                    dress.light_status.push(format!("{kind} {skin}: no geometry {:?}", resolved.object.unsupported));
                    continue;
                }
                let parts = build_parts(&resolved.object, &mut meshes, &mut materials, &mut images, &device)?;
                let quads = build_faceons(&resolved.object, &mut meshes, &mut materials, &mut images, &device)?;
                let lz = if kind == "head" { 0.0 } else { lights.light_z };
                // Police lights hang off Root itself at (0, -0.25, 0) (no VehicleOffset): in the
                // model frame of S(-s, s, -s) * T(VehicleOffset) * Root that is
                // ((-o.x) / -s, (-0.25 - o.y) / s, (-o.z) / -s), Z mirrored for the lab.
                let at = if kind.starts_with("POLICELIGHT") {
                    let y = tf_core::vehicle_dress::POLICE_LIGHT_Y;
                    Vec3::new(offset[0] / model_scale, (y - offset[1]) / model_scale, -offset[2] / model_scale)
                } else {
                    Vec3::new(0.0, 0.0, lz / model_scale)
                };
                let transform = Transform::from_translation(at)
                    .with_rotation(Quat::from_rotation_y(std::f32::consts::PI))
                    .with_scale(Vec3::splat(1.0 / model_scale));
                let light = commands
                    .spawn((transform, Visibility::default(), DressLight(kind), Name::new(format!("{kind} light {skin}"))))
                    .id();
                for (mesh, material) in parts {
                    let part = commands.spawn((Mesh3d(mesh), MeshMaterial3d(material))).id();
                    commands.entity(light).add_child(part);
                }
                for (centre, mesh, material) in quads {
                    let part = commands
                        .spawn((Mesh3d(mesh), MeshMaterial3d(material), FaceOnQuad(centre), Transform::default()))
                        .id();
                    commands.entity(light).add_child(part);
                }
                commands.entity(root).add_child(light);
                dress.lights += 1;
            }
        }
        dress.status = Some(format!(
            "{} wheels: {} from {} ({level}); native rest composition, VehicleOffset {offset:?}, solved rest hubs INFERRED",
            spec.wheels.len(),
            resolved.model_name,
            resolved.scene
        ));
        Ok(())
    })();
    if let Err(error) = result {
        dress.status = Some(error);
    }
}

/// Meshes and native materials of a resolved scene object (wheels, lights), one pair per mesh.
pub(crate) fn build_parts(
    object: &tf_formats::nu20::scene::SceneObject,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<crate::native_material::NativeMaterial>,
    images: &mut Assets<Image>,
    device: &TextureFormats,
) -> Result<Vec<(Handle<Mesh>, Handle<crate::native_material::NativeMaterial>)>, String> {
    let material_handles = native_materials(object, materials, images, device)?;
    let mesh_handles: Vec<_> = object
        .meshes
        .iter()
        .map(|m| {
        let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD)
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, m.positions.iter().map(|p| point(*p)).collect::<Vec<_>>())
            // The Z mirror reverses winding: swap each triangle so native front faces stay front.
            .with_inserted_indices(Indices::U32(
                m.indices.chunks_exact(3).flat_map(|t| [t[0], t[2], t[1]]).collect(),
            ));
        if m.normals.len() == m.positions.len() {
            mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, m.normals.iter().map(|n| point(*n)).collect::<Vec<_>>());
        } else {
            mesh.compute_smooth_normals();
        }
        if m.uvs.len() == m.positions.len() {
            mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, m.uvs.clone());
        }
        if m.colors.len() == m.positions.len() {
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, m.colors.clone());
        }
        (meshes.add(mesh), m.material_index.unwrap_or(0))
        })
        .collect();
    Ok(mesh_handles.into_iter().map(|(mesh, material)| (mesh, material_handles[material].clone())).collect())
}

/// Textures and native materials of a scene object, indexed like `object.materials`.
fn native_materials(
    object: &tf_formats::nu20::scene::SceneObject,
    materials: &mut Assets<crate::native_material::NativeMaterial>,
    images: &mut Assets<Image>,
    device: &TextureFormats,
) -> Result<Vec<Handle<crate::native_material::NativeMaterial>>, String> {
    let mut textures = Vec::new();
    for texture in &object.textures {
        textures.push(match &texture.dds {
        Some(dds) => Some(images.add(
            Image::from_buffer(
            &tf_formats::mips::with_mips(dds),
            ImageType::Extension("dds"),
            device.0,
            true,
            // Repeat, as every character material asks for (asset-formats.md census).
            ImageSampler::Descriptor(bevy::image::ImageSamplerDescriptor {
                address_mode_u: bevy::image::ImageAddressMode::Repeat,
                address_mode_v: bevy::image::ImageAddressMode::Repeat,
                ..bevy::image::ImageSamplerDescriptor::linear()
            }),
            RenderAssetUsages::RENDER_WORLD,
            )
            .map_err(|e| format!("Wheel DDS: {e}"))?,
        )),
        None => None,
        });
    }
    // Same native shader as character draws (base texture slot; others not loaded here).
    let material_handles: Vec<_> = object
        .materials
        .iter()
        .map(|m| {
        let image = m.base_texture.and_then(|t| textures.get(t).cloned().flatten());
        let params = crate::native_material::params(m, [image.is_some(), false, false, false, false]);
        materials.add(crate::native_material::NativeMaterial {
            params,
            base: image,
            layer1: None,
            specular: None,
            normal: None,
            env: None,
            cull: m.cull_mode,
            native_blend: 0,
            alpha_mode: match m.alpha_mode {
            1 => AlphaMode::Blend,
            2 => AlphaMode::Add,
            _ => AlphaMode::Opaque,
            },
        })
        })
        .collect();
    Ok(material_handles)
}

/// FACEON quads of a scene object: (centre in the Z-mirrored model frame, quad mesh, material).
/// Pixel shader 0x299798: rgba = tex * vertex colour, vertex alpha doubled and clamped by vs_1_1;
/// unlit; additive (blend code 2) without depth write as the material flags say. Native fog is
/// not modelled (the lab has none).
fn build_faceons(
    object: &tf_formats::nu20::scene::SceneObject,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<crate::native_material::NativeMaterial>,
    images: &mut Assets<Image>,
    device: &TextureFormats,
) -> Result<Vec<(Vec3, Handle<Mesh>, Handle<crate::native_material::NativeMaterial>)>, String> {
    if object.faceons.is_empty() {
        return Ok(Vec::new());
    }
    let handles = native_materials(object, materials, images, device)?;
    let mut out = Vec::new();
    for group in &object.faceons {
        let Some(base) = handles.get(group.material_index) else { continue };
        let mut unlit = materials.get(base).ok_or("FACEON material missing")?.clone();
        unlit.params.flags2.w = 1.0;
        let material = materials.add(unlit);
        for quad in &group.quads {
            let c = quad.color;
            let color = [c[0], c[1], c[2], (2.0 * c[3]).min(1.0)];
            let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD)
                .with_inserted_attribute(
                    Mesh::ATTRIBUTE_POSITION,
                    quad.corners.iter().map(|(_, o)| [-o[0], o[1], 0.0]).collect::<Vec<_>>(),
                )
                .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 0.0, 1.0]; 6])
                .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, quad.corners.iter().map(|(uv, _)| *uv).collect::<Vec<_>>())
                .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, vec![color; 6])
                // Native screen order is clockwise (D3D front); Bevy's front is counter-clockwise.
                .with_inserted_indices(Indices::U32(vec![0, 2, 1, 3, 5, 4]));
            out.push((Vec3::from_array(point(quad.centre)), meshes.add(mesh), material.clone()));
        }
    }
    Ok(out)
}

/// Camera-plane expansion of every FACEON quad after transform propagation.
pub fn orient_faceons(
    cameras: Query<&GlobalTransform, (With<Camera3d>, Without<FaceOnQuad>)>,
    parents: Query<&GlobalTransform, Without<FaceOnQuad>>,
    mut quads: Query<(&FaceOnQuad, &ChildOf, &mut GlobalTransform)>,
) {
    let Some(camera) = cameras.iter().next() else { return };
    let (_, rotation, _) = camera.to_scale_rotation_translation();
    for (quad, child_of, mut global) in &mut quads {
        let Ok(parent) = parents.get(child_of.parent()) else { continue };
        let m = parent.affine().matrix3;
        let scale = ((m.x_axis.length_squared() + m.y_axis.length_squared() + m.z_axis.length_squared()) / 3.0).sqrt();
        *global = GlobalTransform::from(
            Transform::from_translation(parent.transform_point(quad.0)).with_rotation(rotation).with_scale(Vec3::splat(scale)),
        );
    }
}
