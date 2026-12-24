//! Source-mesh bind-pose inspector. Preview materials are not original shader emulation.
use crate::TextureFormats;
use bevy::{
    asset::RenderAssetUsages,
    camera::visibility::NoFrustumCulling,
    image::{
        ImageAddressMode, ImageSampler, ImageSamplerDescriptor, ImageType,
    },
    mesh::{
        Indices, PrimitiveTopology, VertexAttributeValues,
        skinning::{SkinnedMesh, SkinnedMeshInverseBindposes},
    },
    prelude::*,
};
use tf_source::{GameSource, catalog::CharacterRecord};

#[derive(Resource, Default)]
pub struct Preview {
    /// The definition's group table def+0x378 remaps (general-events.md 4.5, damage-recoil-death.md 3.5):
    /// logical group -> the group whose clip plays. At definition load (0x40a417) a group with a
    /// "_standard" variant uses it; UseAlternateAnim / UseStandardAnim switch it; the recoil end
    /// 0x410050 restores "_alternate" to "_standard".
    pub group_remap: std::collections::BTreeMap<String, String>,
    pub selected: Option<usize>,
    pub root: Option<Entity>,
    pub error: Option<String>,
    pub animation_error: Option<String>,
    pub meshes: usize,
    pub bones: usize,
    pub triangles: usize,
    pub textures: usize,
    pub missing_textures: usize,
    pub native_fallback_materials: usize,
    pub unresolved_textures: Vec<serde_json::Value>,
    pub material_limits: Vec<serde_json::Value>,
    pois: Vec<tf_formats::nu20::Poi>,
    poi_map: Vec<Option<usize>>,
    /// EXTENSION: logical POIs taken from the donor model (logical id, the character bone they now ride on).
    pub borrowed_pois: Vec<(usize, String)>,
    pub path: String,
    pub joints: Vec<Entity>,
    bind_poses: Vec<Transform>,
    bind_affines: Vec<Mat4>,
    bind_raw: Vec<[f32; 16]>,
    record_raw: Vec<[f32; 16]>,
    pub parents: Vec<Option<usize>>,
    bind_world: Vec<Mat4>,
    pub pose_world: Vec<Mat4>,
    /// The waist twist is already in `pose_world` (cleared by every fresh pose; `twist_waist`).
    pose_twisted: bool,
    /// The vault offset is already in `pose_world` (`vault_root`), cleared the same way.
    root_offset_applied: bool,
    /// pose_world at the start of the latest tick (drawn blended toward pose_world: tick.rs).
    pub pose_prev: Vec<Mat4>,
    /// Model bone names (index = pose_world index).
    pub bone_names: Vec<String>,
    /// The joint the character file names `waist` (`waist_joint`): the aim twist and the shield use it.
    pub waist: Option<usize>,
    draws: Vec<(Entity, Option<usize>, usize)>,
    pub entries: Vec<tf_core::anim_config::Entry>,
    pub entry_index: Option<usize>,
    pub layer_mask: u16,
    /// Persistent off-mask ORed in by attachment activation (native +0x232): layers hidden while
    /// an attached body part replaces them.
    pub off_mask: u16,
    /// Persistent on-mask (native +0x230): 0xffff for a robot with TransformingBodyParts and for
    /// the vehicle of a character with a VehicleWeapon part (actor setup 0x4721ec / 0x47228f).
    pub on_mask: u16,
    /// Inspector visibility is independent of the animation's persistent layer state.
    pub inspect_all_layers: bool,
    pub frame_ratio: f32,
    pub completed: bool,
    pub source_extent: f32,
    /// Opaque draws skipped because an identical later opaque pass overwrites them.
    pub overwritten_passes: usize,
    /// ACTIVATEPOI / ACTIVATEPOIONCE liveness per command of the current entry (dispatcher
    /// 0x537cd0): live this tick, and the GENERAL slot view (live this tick or the previous one,
    /// 0x422740). The ONCE fired mask clears on activation and on each forward loop wrap.
    pub event_live: Vec<bool>,
    pub event_slot: Vec<bool>,
    event_fired: Vec<bool>,
    event_entry: Option<usize>,
    event_prev_frame: f32,
    event_prev_ratio: f32,
    /// The anim record's +0x84 layer while a crossfade runs (ANIM-5): the clip the blend started from, with its own
    /// live / slot views, ONCE mask (+0xe4) and last frame. 0x537cd0 walks its records too (progress +0x98), so its
    /// windows stay live through the blend. Empty without a crossfade.
    pub event_old_entry: Option<usize>,
    /// The +0x84 layer's entry and progress last tick, for its own sound list (0x53703b, ANIM-5).
    pub sound_old_prev: Option<(usize, f32)>,
    /// PLAYSFX events the +0x84 layer fired (counted).
    pub sound_old_events: u64,
    pub event_old_live: Vec<bool>,
    pub event_old_slot: Vec<bool>,
    event_old_fired: Vec<bool>,
    event_old_prev_frame: f32,
    /// Records live only in the +0x84 layer, counted per tick (ANIM-5).
    pub event_old_only: u64,
    /// Requests that matched an outgoing NEXTANIM (blended over its duration) and those that cut (duration 0).
    pub nextanim_blends: u64,
    pub nextanim_cuts: u64,
    /// Clip PLAYSFX events fired this tick (sound list 0x5367b0: previous < time <= current).
    pub sound_events: Vec<String>,
    /// Missing clip files replaced by the first loaded clip (native 0x534cd0), "file -> substitute".
    pub clip_substitutions: std::collections::BTreeSet<String>,
    /// Locomotion requests for groups the model lacks (clip-less requests), per group.
    pub clipless_requests: std::collections::BTreeMap<String, u32>,
    /// Bind-pose bounds centre and minimum height, for shared-scale inspection.
    pub source_center: Vec3,
    pub source_min_y: f32,
    pub display_scale: f32,
    pub pose_nodes: usize,
    pub baked_bind: bool,
    pub clip_name: String,
    pub clip: Option<tf_formats::an3::Clip>,
    pub rate: f32,
    pub clip_frame: f32,
    pub playing: bool,
    locomotion_blend: Option<LocomotionPlayback>,
    /// Set for one blend_into call: a forced request (activation flag 4) that may re-request the primary's own group.
    force_request: bool,
    /// NEXTANIMAUTO clock re-requests issued (ANIM-2).
    pub auto_requests: u64,
    /// The outgoing primary's clip frame at each NEXTANIMAUTO request (first 64; ANIM-2 live comparison).
    pub auto_request_frames: Vec<f32>,
    /// Controller flag 2 (+0xd8): set by a matched NEXTANIM HOLD; the primary clamps at its end instead of cycling;
    /// a newly activated primary clears it.
    pub hold_flag: bool,
    pub blend_limit: Option<String>,
    pub blend_skips: usize,
    pub blend_activations: usize,
    pub blend_reversals: usize,
    /// The anim record's primary group (+0x84): a newly played group becomes primary only once its
    /// blend has run (incoming BLEND, or the outgoing BLENDOUT when set) [live: transform-state.md 9,
    /// weapons-live.md]. Read where the game tests "the current animation's group" (the shot routine's
    /// group table 0x44fb78). Empty until the first clip.
    pub primary_group: String,
    primary_seen: String,
    primary_wait: f32,
    pub current_root: Option<tf_core::root_motion::RootSample>,
    pub incoming_root: Option<tf_core::root_motion::RootSample>,
    pub root_weight: f32,
    pub root_callback_applied: bool,
    /// The actor consumes TRACKROOT motion of directly played clips (main preview only).
    pub actor_root: bool,
    /// The clip came through `load_entry_reverse` (attachment parts): a negative RATE keeps the one-shot
    /// retract to frame 0 [INFERRED, ANIM-7]. Actor clips follow the native reverse clock (ANIM-4).
    pub attachment_reverse: bool,
    /// Attachment clips on the native clock (the VehicleWeapon retract): reverse playback wraps as an actor clip's.
    pub attachment_native_clock: bool,
    mesh_handles: Vec<Handle<Mesh>>,
    material_handles: Vec<Handle<crate::native_material::NativeMaterial>>,
    image_handles: Vec<Handle<Image>>,
    inverse_handles: Vec<Handle<SkinnedMeshInverseBindposes>>,
}
impl Preview {
    /// The native materials this preview's model created (per-actor light rigs, REND-1).
    pub fn material_handles(&self) -> &[Handle<crate::native_material::NativeMaterial>] {
        &self.material_handles
    }
}

struct LocomotionPlayback {
    clock: tf_core::crossfade::Crossfade,
    clips: std::collections::BTreeMap<usize, tf_formats::an3::Clip>,
}
#[derive(Resource)]
pub struct Source(pub std::sync::Arc<GameSource>);
#[derive(Resource, Default)]
pub struct SharedTextureCache {
    index: Option<tf_source::textures::SharedTextures>,
    /// Built in the background at startup (a scan of every model in both archives, seconds):
    /// a first transform must not stall on it.
    task: Option<bevy::tasks::Task<Result<tf_source::textures::SharedTextures, String>>>,
    /// The models last loaded, by path: a change of form swaps two models back and forth and must not read them again.
    kept: std::collections::HashMap<String, Kept>,
    loads: u64,
}
/// Room for four families of robot, transformer and vehicle. What is drawn holds its own handles, so a model that
/// leaves the cache stays on screen.
const KEPT_MODELS: usize = 12;
/// What never changes about a loaded model. Its handles are not listed in `Preview`, which removes what it lists.
#[derive(Default)]
struct Kept {
    /// When it was last asked for.
    used: u64,
    model: Option<std::sync::Arc<tf_formats::nu20::Model>>,
    /// Texture by texture: its picture, its cube, its bytes.
    textures: Vec<(Option<Handle<Image>>, Option<Handle<Image>>, Option<std::sync::Arc<Vec<u8>>>)>,
    linear: std::collections::BTreeMap<usize, Handle<Image>>,
    variants: std::collections::BTreeMap<(usize, u8, u8), Handle<Image>>,
    meshes: std::collections::BTreeMap<usize, Handle<Mesh>>,
}

impl SharedTextureCache {
    pub fn start(&mut self, source: &Source) {
        if self.index.is_none() && self.task.is_none() {
            let source = source.0.clone();
            self.task = Some(bevy::tasks::AsyncComputeTaskPool::get().spawn(async move {
                // Private derived cache next to the captures; rebuilt when the archives differ.
                let path = crate::cache_dir().join("shared-texture-index.json");
                let cached = std::fs::read(&path)
                    .ok()
                    .and_then(|b| serde_json::from_slice(&b).ok())
                    .and_then(|rows| tf_source::textures::SharedTextures::from_rows(&source, rows));
                if let Some(index) = cached {
                    return Ok(index);
                }
                let index = tf_source::textures::SharedTextures::build(&source).map_err(|e| format!("{e:#}"))?;
                let _ = std::fs::create_dir_all(path.parent().unwrap_or(&path));
                if let Ok(bytes) = serde_json::to_vec(&index.to_rows(&source)) {
                    let _ = std::fs::write(&path, bytes);
                }
                Ok(index)
            }));
        }
    }
    /// The index, waiting for the background build only if a model needs it first.
    fn get(&mut self, source: &Source) -> Result<&tf_source::textures::SharedTextures, String> {
        if self.index.is_none() {
            let built = match self.task.take() {
                Some(task) => bevy::tasks::block_on(task)?,
                None => tf_source::textures::SharedTextures::build(&source.0).map_err(|e| format!("{e:#}"))?,
            };
            self.index = Some(built);
        }
        Ok(self.index.as_ref().unwrap())
    }
}

/// Startup: begin the shared texture index off the frame.
pub fn start_shared_textures(source: Res<Source>, mut shared: ResMut<SharedTextureCache>) {
    shared.start(&source);
}
impl Preview {
    pub fn needs_locomotion_start(&self) -> bool {
        self.locomotion_blend.is_none() && self.blend_limit.is_none()
    }
    pub fn blend_dump(&self) -> serde_json::Value {
        self.locomotion_blend.as_ref().map_or(serde_json::Value::Null,|p|serde_json::json!({
            "current_entry":p.clock.current.entry,"current_group":self.entries[p.clock.current.entry].group,
            "current_frame":p.clock.current.frame,"incoming_entry":p.clock.incoming.as_ref().map(|c|c.entry),
            "incoming_group":p.clock.incoming.as_ref().map(|c|&self.entries[c.entry].group),
            "incoming_frame":p.clock.incoming.as_ref().map(|c|c.frame),"weight":p.clock.weight,
            "duration":p.clock.incoming.as_ref().map(|c|c.duration),"scope":"scalar crossfade (locomotion EMU-checked; other requests 2026-11-30)"}))
    }
    /// Bone 0 of the current clip's hierarchy evaluated at a source frame with the root translation kept (the
    /// climb branch of the root callback 0x424290 adds `A+0x250`, zero at the vault split): (the raw clip row
    /// translation, the composed bone-0 translation in model space, lab frame). Same pose path as playback.
    pub fn hierarchy_root(&self, frame: f32) -> Result<(Vec3, Vec3), String> {
        let clip = self.clip.as_ref().ok_or("No clip")?;
        if quaternion_poses() {
            let (rows, flags) = quaternion_rows(clip, frame, usize::MAX)?;
            let pose = tf_core::pose::compose_pose_quaternion(&self.parents, &flags, &rows, false)?;
            let raw = rows.first().map(|r| Vec3::new(r[0], r[1], r[2])).ok_or("No root row")?;
            return Ok((raw, pose.world.first().ok_or("No bone 0")?.w_axis.truncate()));
        }
        let samples = clip.sample_source_frame(frame)?;
        let pose = tf_core::pose::compose_pose_with_root_callback(&self.bind_raw, &self.record_raw, &self.parents, &clip.node_flags, &samples, false)?;
        let raw = samples.first().map(|r| Vec3::new(r[0], r[1], r[2])).ok_or("No root row")?;
        Ok((raw, pose.world.first().ok_or("No bone 0")?.w_axis.truncate()))
    }
    /// Number of physical POIs of the model (vehicle-weapon barrel list).
    pub fn physical_poi_count(&self) -> usize {
        self.pois.len()
    }
    /// Animated matrix of a physical POI (model order), in model space (lab frame).
    pub fn physical_poi_matrix(&self, index: usize) -> Option<Mat4> {
        let poi = self.pois.get(index)?;
        let local = mirror_matrix(&poi.local);
        Some(poi.bone.map(|i| self.pose_world[i] * local).unwrap_or(local))
    }
    /// Full animated POI matrix in model space (lab frame) for a logical POI id.
    pub fn poi_matrix(&self, logical: usize) -> Result<Mat4, String> {
        let index = self
            .poi_map
            .get(logical)
            .copied()
            .flatten()
            .ok_or_else(|| format!("Source POI {logical} is absent"))?;
        let poi = &self.pois[index];
        let local = mirror_matrix(&poi.local);
        Ok(poi.bone.map(|i| self.pose_world[i] * local).unwrap_or(local))
    }
    pub fn poi_position(&self, logical: usize) -> Result<Vec3, String> {
        let index = self
            .poi_map
            .get(logical)
            .copied()
            .flatten()
            .ok_or_else(|| format!("Source POI {logical} is absent"))?;
        let poi = &self.pois[index];
        let local = mirror_matrix(&poi.local);
        let matrix = poi
            .bone
            .map(|i| self.pose_world[i] * local)
            .unwrap_or(local);
        Ok(matrix.transform_point3(Vec3::ZERO))
    }
    /// Model-space position of the bone carrying a POI (the POI's own matrix when it has no bone).
    pub fn poi_bone_position(&self, logical: usize) -> Result<Vec3, String> {
        let index = self.poi_map.get(logical).copied().flatten().ok_or_else(|| format!("Source POI {logical} is absent"))?;
        let poi = &self.pois[index];
        Ok(match poi.bone {
            Some(i) => self.pose_world[i].transform_point3(Vec3::ZERO),
            None => mirror_matrix(&poi.local).transform_point3(Vec3::ZERO),
        })
    }
    pub fn bone_dump(&self, transforms: &Query<&Transform>) -> serde_json::Value {
        if !self.pose_world.is_empty() {
            return serde_json::json!({"mode":"full_affine","world_matrices":self.pose_world.iter().map(Mat4::to_cols_array).collect::<Vec<_>>(),"processed_nodes":self.pose_nodes});
        }
        if self.baked_bind {
            return serde_json::json!({"mode":"full_affine_bind_bake","local_matrices":self.bind_affines.iter().map(|m|m.to_cols_array()).collect::<Vec<_>>()});
        }
        serde_json::Value::Array(self.joints.iter().enumerate().map(|(index,entity)| {
            match transforms.get(*entity) {
                Ok(t)=>serde_json::json!({"bone":index,"translation":t.translation.to_array(),"rotation":t.rotation.to_array(),"scale":t.scale.to_array()}),
                Err(error)=>serde_json::json!({"bone":index,"error":error.to_string()}),
            }
        }).collect())
    }
}

fn mirror_matrix(raw: &[f32; 16]) -> Mat4 {
    let mirror = Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0));
    mirror * Mat4::from_cols_array(raw) * mirror
}
fn point(v: [f32; 3]) -> [f32; 3] {
    [v[0], v[1], -v[2]]
}

pub fn model_path(c: &CharacterRecord) -> Result<String, String> {
    let dir = c.directory.as_ref().ok_or("No PATH in character config")?;
    let object = c
        .object
        .as_ref()
        .ok_or("No OBJECT in character config")?
        .to_ascii_lowercase();
    let stem = object.strip_suffix(".ghg").ok_or("OBJECT is not GHG")?;
    Ok(format!("{dir}\\{stem}_pc.ghg"))
}

pub fn refresh(
    mut commands: Commands,
    lib: Res<super::Library>,
    source: Res<Source>,
    mut preview: ResMut<Preview>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut inverse_assets: ResMut<Assets<SkinnedMeshInverseBindposes>>,
    device: Res<TextureFormats>,
    mut shared: ResMut<SharedTextureCache>,
) {
    if preview.selected == Some(lib.selected) {
        return;
    }
    if let Some(root) = preview.root {
        commands.entity(root).despawn();
    }
    for h in preview.mesh_handles.drain(..) {
        meshes.remove(h.id());
    }
    for h in preview.material_handles.drain(..) {
        materials.remove(h.id());
    }
    for h in preview.image_handles.drain(..) {
        images.remove(h.id());
    }
    for h in preview.inverse_handles.drain(..) {
        inverse_assets.remove(h.id());
    }
    *preview = Preview {
        selected: Some(lib.selected),
        ..default()
    };
    let c = super::selected(&lib);
    if let Err(error) = spawn_model(
        &mut commands,
        &source,
        c,
        &mut preview,
        &mut meshes,
        &mut materials,
        &mut images,
        &mut inverse_assets,
        &device,
        &mut shared,
        None,
    ) {
        eprintln!("MODEL PREVIEW ERROR: {error}");
        preview.error = Some(error);
    }
}

/// Load a character model into `preview`: a standalone, display-normalised preview, or (with
/// `attach_to`) an attachment child spawned hidden under its parent's root entity.
#[allow(clippy::too_many_arguments)]
pub fn spawn_model(
    commands: &mut Commands,
    source: &Source,
    c: &CharacterRecord,
    preview: &mut Preview,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<crate::native_material::NativeMaterial>,
    images: &mut Assets<Image>,
    inverse_assets: &mut Assets<SkinnedMeshInverseBindposes>,
    device: &TextureFormats,
    shared: &mut SharedTextureCache,
    attach_to: Option<Entity>,
) -> Result<(), String> {
        let path = model_path(c)?;
        // Taken out while in use; a model that fails to load is not put back.
        let mut kept = shared.kept.remove(&path).unwrap_or_default();
        let model = match kept.model.take() {
            Some(model) => model,
            None => {
                let bytes = source.0.read(&path).map_err(|e| format!("{e:#}"))?;
                std::sync::Arc::new(tf_formats::nu20::parse(&bytes)?)
            }
        };
        kept.model = Some(model.clone());
        preview.path = path;
        preview.bones = model.bones.len();
        preview.bind_affines = model
            .bones
            .iter()
            .map(|b| mirror_matrix(&b.bind_local))
            .collect();
        preview.bind_raw = model.bones.iter().map(|b| b.bind_local).collect();
        preview.record_raw = model.bones.iter().map(|b| b.record_matrix).collect();
        preview.parents = model.bones.iter().map(|b| b.parent).collect();
        preview.bind_world = model
            .bones
            .iter()
            .map(|b| mirror_matrix(&b.inverse_bind).inverse())
            .collect();
        preview.pose_world = preview.bind_world.clone();
        preview.pois = model.pois.clone();
        preview.poi_map = model.poi_map.clone();
        preview.borrowed_pois.clear();
        // EXTENSION (Ratchet): logical POIs the character's own model lacks come from the gameplay donor's model.
        if let Some(ext) = c.extension.as_ref().filter(|_| attach_to.is_none()) {
            if let Some(donor_model) = ext.sources.first().map(|s| s.donor_model.clone()) {
                let donor = source.0.read(&donor_model).map_err(|e| format!("{e:#}")).and_then(|b| tf_formats::nu20::parse(&b));
                match donor {
                    Ok(d) => {
                        let names: Vec<&str> = model.bones.iter().map(|b| b.name.as_str()).collect();
                        let donor_bones: Vec<(&str, Option<usize>, [f32; 16])> = d.bones.iter().map(|b| (b.name.as_str(), b.parent, b.bind_local)).collect();
                        preview.borrowed_pois = borrow_pois(&names, &donor_bones, &d.pois, &d.poi_map, &mut preview.pois, &mut preview.poi_map);
                    }
                    Err(e) => eprintln!("EXTENSION POI DONOR ERROR {donor_model}: {e}"),
                }
            }
        }
        preview.pose_nodes = model.bones.len();
        preview.entries = tf_core::anim_config::parse(c.directives.iter().map(|r| &r.directive))?;
        preview.group_remap = preview
            .entries
            .iter()
            .filter_map(|e| {
                let g = e.group.to_ascii_lowercase();
                g.strip_suffix("_standard").map(|base| (base.to_string(), g.clone()))
            })
            .collect();
        preview.layer_mask = 0;
        preview.inspect_all_layers = false;
        preview.locomotion_blend = None;
        preview.blend_limit = None;
        preview.blend_skips = 0;
        preview.blend_activations = 0;
        preview.blend_reversals = 0;
        preview.current_root = None;
        preview.incoming_root = None;
        preview.root_weight = 0.0;
        preview.root_callback_applied = false;
        preview.baked_bind = preview.bind_affines.iter().any(|matrix| {
            let rebuilt = Transform::from_matrix(*matrix).to_matrix();
            matrix
                .to_cols_array()
                .iter()
                .zip(rebuilt.to_cols_array())
                .any(|(a, b)| !b.is_finite() || (a - b).abs() > 1e-4 * a.abs().max(1.0))
        });
        if preview.baked_bind {
            // Baking skinned positions unchanged is valid only when the supplied inverse
            // binds cancel the complete source hierarchy, including its shear.
            for (index, bone) in model.bones.iter().enumerate() {
                let mut lineage = vec![index];
                let mut parent = bone.parent;
                while let Some(p) = parent {
                    lineage.push(p);
                    parent = model.bones[p].parent;
                }
                let world = lineage.into_iter().rev().fold(Mat4::IDENTITY, |m, i| {
                    m * Mat4::from_cols_array(&model.bones[i].bind_local)
                });
                let identity = world * Mat4::from_cols_array(&bone.inverse_bind);
                if identity
                    .to_cols_array()
                    .iter()
                    .zip(Mat4::IDENTITY.to_cols_array())
                    .any(|(a, b)| !a.is_finite() || (a - b).abs() > 0.001)
                {
                    return Err(format!(
                        "Full affine bind/inverse mismatch at bone {index}; static bake refused"
                    ));
                }
            }
            info!(
                "Preserving non-TRS bind matrices by baking static geometry for {}",
                preview.path
            );
        }
        let mut bounds_min = Vec3::splat(f32::INFINITY);
        let mut bounds_max = Vec3::splat(f32::NEG_INFINITY);
        for mesh in &model.meshes {
            for p in &mesh.positions {
                let mut p = Vec3::from_array(*p);
                if let Some(bone) = mesh.rigid_bone {
                    p = Mat4::from_cols_array(&model.bones[bone].inverse_bind)
                        .inverse()
                        .transform_point3(p);
                }
                let p = Vec3::from_array(point(p.to_array()));
                bounds_min = bounds_min.min(p);
                bounds_max = bounds_max.max(p);
            }
        }
        let extent = (bounds_max - bounds_min).max_element();
        if !extent.is_finite() || extent <= 0.0 {
            return Err("Invalid assembled model bounds".into());
        }
        // Inspect low, wide vehicles and attachments without clipping the camera.
        // Display normalization is deliberately separate from native world units.
        let scale = if crate::lab() { 12.0 / extent } else { 1.0 };
        preview.source_extent = extent;
        preview.source_center = (bounds_max + bounds_min) * 0.5;
        preview.source_min_y = bounds_min.y;
        preview.display_scale = scale;
        let center = (bounds_max + bounds_min) * 0.5;
        let root = match attach_to {
            None => commands
                .spawn((
                    Transform::from_xyz(-center.x * scale, crate::lift() - bounds_min.y * scale, -center.z * scale)
                        .with_scale(Vec3::splat(scale)),
                    Visibility::default(),
                    Name::new(c.name.clone()),
                ))
                .id(),
            Some(parent) => {
                preview.display_scale = 1.0;
                let child = commands
                    .spawn((Transform::IDENTITY, Visibility::Hidden, Name::new(format!("attachment {}", c.name))))
                    .id();
                commands.entity(parent).add_child(child);
                child
            }
        };
        preview.root = Some(root);
        let mut bones = Vec::new();
        for bone in &model.bones {
            bones.push(
                commands
                    .spawn((
                        Transform::from_matrix(mirror_matrix(&bone.bind_local)),
                        Visibility::default(),
                        Name::new(bone.name.clone()),
                    ))
                    .id(),
            );
        }
        preview.joints = bones.clone();
        preview.bone_names = model.bones.iter().map(|b| b.name.clone()).collect();
        preview.waist = waist_joint(c, &model);
        preview.bind_poses = model
            .bones
            .iter()
            .map(|b| Transform::from_matrix(mirror_matrix(&b.bind_local)))
            .collect();
        for (index, bone) in model.bones.iter().enumerate() {
            commands
                .entity(bone.parent.map(|p| bones[p]).unwrap_or(root))
                .add_child(bones[index]);
        }
        let inverse = inverse_assets.add(
            model
                .bones
                .iter()
                .map(|b| mirror_matrix(&b.inverse_bind))
                .collect::<Vec<_>>(),
        );
        preview.inverse_handles.push(inverse.clone());
        let mut textures = Vec::new();
        let mut texture_bytes: Vec<Option<std::sync::Arc<Vec<u8>>>> = Vec::new();
        let mut cubes = std::collections::BTreeMap::new();
        for (texture_index, texture) in model.textures.iter().enumerate() {
            if let Some((picture, cube, bytes)) = kept.textures.get(texture_index) {
                preview.textures += usize::from(picture.is_some());
                if let Some(cube) = cube {
                    cubes.insert(texture_index, cube.clone());
                }
                textures.push(picture.clone());
                texture_bytes.push(bytes.clone());
                continue;
            }
            let referenced = model.materials.iter().any(|m| {
                let s = &m.shading;
                [m.base_texture, s.layer1_texture, s.specular_texture, s.normal_texture, s.cube_texture]
                    .contains(&Some(texture_index))
            });
            let resolved = if texture.dds.is_none() && texture.cube_face_of.is_none() && referenced
            {
                shared
                    .get(source)?
                    .resolve(
                        &source.0,
                        source
                            .0
                            .lookup(&preview.path)
                            .map_err(|e| format!("{e:#}"))?,
                        &texture.content_id,
                        texture.width,
                        texture.height,
                    )
                    .map_err(|e| format!("{e:#}"))?
            } else {
                None
            };
            let handle = if let Some(dds) = texture.dds.as_ref().or(resolved.as_ref()) {
                let caps2 = dds
                    .get(112..116)
                    .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
                    .unwrap_or(0);
                if texture.cube_face_of.is_some() {
                    None
                } else if caps2 & 0x200 != 0 {
                    // Native environment cube (six faces); Bevy's DDS loader builds a Cube view.
                    let image = Image::from_buffer(
                        &tf_formats::mips::with_mips(dds),
                        ImageType::Extension("dds"),
                        device.0,
                        true,
                        ImageSampler::linear(),
                        RenderAssetUsages::RENDER_WORLD,
                    )
                    .map_err(|e| format!("Cube DDS image: {e}"))?;
                    let handle = images.add(image);
                    cubes.insert(texture_index, handle);
                    None
                } else {
                    let image = Image::from_buffer(
                        &tf_formats::mips::with_mips(dds),
                        ImageType::Extension("dds"),
                        device.0,
                        true,
                        ImageSampler::Descriptor(ImageSamplerDescriptor {
                            address_mode_u: ImageAddressMode::Repeat,
                            address_mode_v: ImageAddressMode::Repeat,
                            ..ImageSamplerDescriptor::linear()
                        }),
                        RenderAssetUsages::RENDER_WORLD,
                    )
                    .map_err(|e| format!("DDS image: {e}"))?;
                    let handle = images.add(image);
                    preview.textures += 1;
                    Some(handle)
                }
            } else {
                None
            };
            let bytes = texture.dds.clone().or(resolved).map(std::sync::Arc::new);
            kept.textures.push((handle.clone(), cubes.get(&texture_index).cloned(), bytes.clone()));
            textures.push(handle);
            texture_bytes.push(bytes);
        }
        // Normal and reflectivity maps hold data, not colour: decode those slots linearly.
        let linear = &mut kept.linear;
        let mut linear_texture = |index: usize, images: &mut Assets<Image>| -> Result<Option<Handle<Image>>, String> {
            if let Some(handle) = linear.get(&index) {
                return Ok(Some(Handle::clone(handle)));
            }
            let Some(Some(dds)) = texture_bytes.get(index) else { return Ok(None) };
            let image = Image::from_buffer(
                &tf_formats::mips::with_mips(dds),
                ImageType::Extension("dds"),
                device.0,
                false,
                // Natively both samplers are forced to WRAP, whatever the material says (material-shading.md); the
                // models' coordinates leave 0..1.
                ImageSampler::Descriptor(ImageSamplerDescriptor {
                    address_mode_u: ImageAddressMode::Repeat,
                    address_mode_v: ImageAddressMode::Repeat,
                    ..ImageSamplerDescriptor::linear()
                }),
                RenderAssetUsages::RENDER_WORLD,
            )
            .map_err(|e| format!("Linear DDS image: {e}"))?;
            let handle = images.add(image);
            linear.insert(index, handle.clone());
            Ok(Some(handle))
        };
        let mut material_handles = Vec::new();
        let mut native_fallback = None;
        let sampler_variants = &mut kept.variants;
        for (material_index, material) in model.materials.iter().enumerate() {
            let mut image = material
                .base_texture
                .and_then(|i| textures.get(i).cloned().flatten());
            if let (Some(index), Some(base)) = (material.base_texture, image.as_ref()) {
                let modes = (index, material.address_u, material.address_v);
                if modes.1 != 0 || modes.2 != 0 {
                    if let Some(handle) = sampler_variants.get(&modes) {
                        image = Some(Handle::clone(handle));
                    } else {
                        let address = |mode| match mode {
                            0 => Ok(ImageAddressMode::Repeat),
                            1 => Ok(ImageAddressMode::ClampToEdge),
                            2 => Ok(ImageAddressMode::MirrorRepeat),
                            _ => Err(
                                "Native border sampler color is unverified; material refused"
                                    .to_string(),
                            ),
                        };
                        let mut variant = images
                            .get(base)
                            .ok_or("Source texture unavailable for sampler variant")?
                            .clone();
                        variant.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
                            address_mode_u: address(modes.1)?,
                            address_mode_v: address(modes.2)?,
                            ..ImageSamplerDescriptor::linear()
                        });
                        let handle = images.add(variant);
                        sampler_variants.insert(modes, handle.clone());
                        image = Some(handle);
                    }
                }
            }
            if material.base_texture.is_some() && image.is_none() {
                preview.missing_textures += 1;
                let texture_index = material.base_texture.unwrap();
                let texture = &model.textures[texture_index];
                preview.unresolved_textures.push(serde_json::json!({
                    "material":material_index,"texture":texture_index,
                    "content_id":texture.content_id.iter().map(|b|format!("{b:02x}")).collect::<String>(),
                    "width":texture.width,"height":texture.height,
                    "cube_face_of":texture.cube_face_of,
                    "embedded_dds":texture.dds.is_some(),
                    "material_texture_flags":material.base_texture_flags,
                    "draw_references":model.meshes.iter().filter(|m|m.material_index==Some(material_index)).count()
                }));
                if native_fallback.is_none() {
                    let dds = source
                        .0
                        .missing_texture()
                        .map_err(|e| format!("Native missing-image DDS: {e:#}"))?;
                    let fallback = Image::from_buffer(
                        &dds,
                        ImageType::Extension("dds"),
                        device.0,
                        true,
                        ImageSampler::linear(),
                        RenderAssetUsages::RENDER_WORLD,
                    )
                    .map_err(|e| format!("Native missing-image DDS: {e}"))?;
                    let handle = images.add(fallback);
                    preview.image_handles.push(handle.clone());
                    native_fallback = Some(handle);
                }
                image = native_fallback.clone();
                preview.native_fallback_materials += 1;
            }
            // Native shader: textured layer 0 ignores the material RGB; opacity (+0xd8)
            // multiplies texture and vertex alpha. Vertex colour is supplied per mesh.
            let color = if material.base_texture.is_some() {
                [1.0, 1.0, 1.0, material.opacity]
            } else {
                [material.color[0], material.color[1], material.color[2], material.opacity]
            };
            // These native blend equations match the host. Independent alpha tests,
            // depth modes and culling still need a complete material implementation.
            let alpha_mode = match material.alpha_mode {
                0 => AlphaMode::Opaque,
                1 => AlphaMode::Blend,
                2 => AlphaMode::Add,
                10 => AlphaMode::Mask(f32::from(material.alpha_ref) / 255.0),
                _ => AlphaMode::Opaque,
            };
            let expected_depth = if matches!(material.alpha_mode, 1 | 2) {
                1
            } else {
                0
            };
            if !matches!(material.alpha_mode, 0 | 1 | 2 | 10)
                || (material.alpha_test > 1 && material.alpha_mode != 10)
                || material.vertex_format & 0x100000 != 0
                || ((material.render_flags >> 14) & 3) != expected_depth
                || material.cull_mode == 3
            {
                preview.material_limits.push(serde_json::json!({
                    "material": material_index, "render_flags": material.render_flags,
                    "alpha_mode": material.alpha_mode, "alpha_test": material.alpha_test,
                    "alpha_ref": material.alpha_ref, "cull_mode": material.cull_mode,
                    "scope": "Native blend mapped; independent test/depth/cull parity incomplete"
                }));
            }
            let _ = color; // superseded by the native uniform block below
            let shading = &material.shading;
            let layer1 = shading.layer1_texture.and_then(|i| textures.get(i).cloned().flatten());
            let specular = match shading.specular_texture {
                Some(i) => linear_texture(i, images)?,
                None => None,
            };
            let normal = match shading.normal_texture {
                Some(i) => linear_texture(i, images)?,
                None => None,
            };
            let env = shading.cube_texture.and_then(|i| cubes.get(&i).cloned());
            let params = crate::native_material::params(
                material,
                [image.is_some(), layer1.is_some(), specular.is_some(), normal.is_some(), env.is_some()],
            );
            if shading.features & (1 << 10) != 0 {
                preview.material_limits.push(serde_json::json!({
                    "material": material_index, "features": shading.features,
                    "scope": "Refraction stage (back-buffer lookup) not implemented; drawn with the ordinary path"
                }));
            }
            let handle = materials.add(crate::native_material::NativeMaterial {
                params,
                base: image,
                layer1,
                specular,
                normal,
                env,
                alpha_mode,
                cull: material.cull_mode,
                native_blend: 0,
            });
            preview.material_handles.push(handle.clone());
            material_handles.push(handle);
        }
        let mut neutral_params = crate::native_material::NativeParams {
            layer0_diffuse: Vec4::new(0.4, 0.45, 0.5, 1.0),
            opacities: Vec4::ONE,
            ..default()
        };
        crate::native_material::apply_rig(&mut neutral_params);
        let neutral = materials.add(crate::native_material::NativeMaterial {
            params: neutral_params,
            base: None,
            layer1: None,
            specular: None,
            normal: None,
            env: None,
            alpha_mode: AlphaMode::Opaque,
            cull: 0,
            native_blend: 0,
        });
        preview.material_handles.push(neutral.clone());
        // Native draw order: equal-geometry passes draw by material sort key, then
        // material index, with LEQUAL depth writes. A later opaque pass therefore
        // replaces an earlier one pixel for pixel; skipping the earlier one is exact
        // and avoids coplanar z-fighting in Bevy's unordered opaque phase.
        let overwritten = overwritten_opaque_passes(&model);
        preview.overwritten_passes = overwritten.len();
        for (mesh_index, source_mesh) in model.meshes.iter().enumerate() {
            if overwritten.contains(&mesh_index) {
                continue;
            }
            let skinned = source_mesh.rigid_bone.is_none() && !source_mesh.joints.is_empty();
            let handle = if let Some(handle) = kept.meshes.get(&mesh_index) {
                handle.clone()
            } else {
                // Full affine bone/world matrices are published after Bevy propagation.
                let baked_matrix = None::<Mat4>;
                if baked_matrix.is_some_and(|m| !m.is_finite() || m.determinant() == 0.0) {
                    return Err("Cannot bake a singular rigid bind matrix".into());
                }
                let mut indices = source_mesh.indices.clone();
                for tri in indices.chunks_exact_mut(3) {
                    tri.swap(1, 2);
                }
                let mut mesh = Mesh::new(
                    PrimitiveTopology::TriangleList,
                    RenderAssetUsages::RENDER_WORLD,
                )
                .with_inserted_attribute(
                    Mesh::ATTRIBUTE_POSITION,
                    source_mesh
                        .positions
                        .iter()
                        .copied()
                        .map(|p| {
                            point(
                                baked_matrix
                                    .map_or(p, |m| m.transform_point3(Vec3::from_array(p)).to_array()),
                            )
                        })
                        .collect::<Vec<_>>(),
                )
                .with_inserted_attribute(
                    Mesh::ATTRIBUTE_NORMAL,
                    source_mesh
                        .normals
                        .iter()
                        .copied()
                        .map(|n| {
                            point(baked_matrix.map_or(n, |m| {
                                m.inverse()
                                    .transpose()
                                    .transform_vector3(Vec3::from_array(n))
                                    .normalize_or_zero()
                                    .to_array()
                            }))
                        })
                        .collect::<Vec<_>>(),
                )
                .with_inserted_indices(Indices::U32(indices));
                if !source_mesh.uvs.is_empty() {
                    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, source_mesh.uvs.clone());
                }
                // Native tangent T0 = -(packed); the shader applies bitangentFlip per material.
                if source_mesh.tangents.len() == source_mesh.positions.len() {
                    mesh.insert_attribute(
                        Mesh::ATTRIBUTE_TANGENT,
                        source_mesh
                            .tangents
                            .iter()
                            .map(|t| {
                                let v = point([-t[0], -t[1], -t[2]]);
                                [v[0], v[1], v[2], 1.0]
                            })
                            .collect::<Vec<_>>(),
                    );
                }
                // Native vertex colour multiplies without the console x2 (COLOR_FACTOR 1.0).
                if source_mesh.colors.len() == source_mesh.positions.len() {
                    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, source_mesh.colors.clone());
                }
                if skinned {
                    mesh.insert_attribute(
                        Mesh::ATTRIBUTE_JOINT_INDEX,
                        VertexAttributeValues::Uint16x4(source_mesh.joints.clone()),
                    );
                    mesh.insert_attribute(Mesh::ATTRIBUTE_JOINT_WEIGHT, source_mesh.weights.clone());
                }
                let handle = meshes.add(mesh);
                kept.meshes.insert(mesh_index, handle.clone());
                handle
            };
            let material = source_mesh
                .material_index
                .and_then(|i| material_handles.get(i).cloned())
                .unwrap_or_else(|| neutral.clone());
            let mut entity = commands.spawn((
                Mesh3d(handle),
                MeshMaterial3d(material),
                Transform::default(),
                NoFrustumCulling,
            ));
            if skinned {
                entity.insert(SkinnedMesh {
                    inverse_bindposes: inverse.clone(),
                    joints: bones.clone(),
                });
            }
            let id = entity.id();
            commands.entity(root).add_child(id);
            preview
                .draws
                .push((id, source_mesh.rigid_bone, source_mesh.layer_index));
            preview.meshes += 1;
            preview.triangles += source_mesh.indices.len() / 3;
        }
        shared.loads += 1;
        kept.used = shared.loads;
        if shared.kept.len() >= KEPT_MODELS {
            if let Some(oldest) = shared.kept.iter().min_by_key(|(_, k)| k.used).map(|(path, _)| path.clone()) {
                shared.kept.remove(&oldest);
            }
        }
        shared.kept.insert(preview.path.clone(), kept);
        if preview.meshes == 0 {
            return Err("Model contained no drawable mesh".into());
        }
        let wanted = std::env::var("TF_ANIM").ok().filter(|_| attach_to.is_none()).or_else(|| {
            preview
                .entries
                .iter()
                .find(|e| e.group.eq_ignore_ascii_case("idle"))
                .or(preview.entries.first())
                .map(|e| e.group.clone())
        });
        if let Some(wanted) = wanted {
            if let Err(error) = load_clip(&source.0, c, &wanted, preview) {
                preview.animation_error = Some(error);
            }
        }
        Ok(())
}

/// Draws left out of the colour pass among groups of byte-identical geometry (the A / B / C passes of
/// BarricadeCar, G1 Optimus and other Hi models, material-shading.md 5). Observed live (REND-2, BarricadeCar,
/// scripts/frida_frameorder.js / frida_passps.js): the colour pass draws only the A copy (the layer-1 multiply pass);
/// the B (opaque) and C (blended veil) copies are drawn only into the 640 x 2048 R32F shadow map. The rule is the
/// selector 0x56a100 at shader tier 4 ([0x2bdaab8] = 4 live): for a visible draw (its bit in the per-frame cull mask
/// 0x579050) the hide byte is 0 only when the material has a layer-1 op (+0xf8 != 0xff), so a group with a layer-op
/// member keeps those members (material-shading.md "REND-2 bitmask = visibility cull"; +0x80, the old key, agrees in
/// 1,949 of 2,047 groups and has no reader). Groups with no layer-op member [INFERRED rule] keep the earlier reading:
/// the last opaque copy by sort key / material index overwrites the earlier ones.
fn overwritten_opaque_passes(model: &tf_formats::nu20::Model) -> std::collections::BTreeSet<usize> {
    use std::collections::{BTreeMap, BTreeSet};
    use std::hash::{Hash, Hasher};
    let mut groups: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for (index, mesh) in model.meshes.iter().enumerate() {
        if mesh.material_index.is_none() {
            continue;
        }
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for p in &mesh.positions {
            p.map(f32::to_bits).hash(&mut h);
        }
        mesh.indices.hash(&mut h);
        mesh.rigid_bone.hash(&mut h);
        mesh.joints.hash(&mut h);
        groups.entry(h.finish()).or_default().push(index);
    }
    let material = |i: usize| &model.materials[model.meshes[i].material_index.unwrap()];
    let flagged = |i: usize| material(i).shading.layer1_op != 0xff;
    let mut out = BTreeSet::new();
    for members in groups.values().filter(|m| m.len() > 1) {
        // Confirm byte-identical geometry rather than trusting the hash alone.
        let first = members[0];
        let same: Vec<usize> = members
            .iter()
            .copied()
            .filter(|&i| model.meshes[i].positions == model.meshes[first].positions && model.meshes[i].indices == model.meshes[first].indices)
            .collect();
        if same.len() < 2 {
            continue;
        }
        if same.iter().any(|&i| flagged(i)) {
            out.extend(same.iter().copied().filter(|&i| !flagged(i)));
            continue;
        }
        let opaque: Vec<usize> = same.iter().copied().filter(|&i| material(i).alpha_mode == 0).collect();
        let key = |i: &usize| (material(*i).sort_priority, model.meshes[*i].material_index.unwrap());
        if let Some(last) = opaque.iter().max_by_key(|i| key(i)).copied() {
            out.extend(opaque.into_iter().filter(|&i| i != last));
        }
    }
    out
}

/// An entry's clip as the native deferred load resolves it (0x534f40 then 0x534cd0,
/// animation-controller.md "Missing clip files"): only `PATH\\file` is read (no fallback to a
/// shared or parent character folder). A file that fails to load gets the character's FIRST
/// loaded clip in parse order (INCLUDEs inlined) - e.g. BumbleBee07's sonic_* and long_combo_*
/// entries play its idle - with the entry's own RATE/BLEND/events. NOLOAD entries get none.
/// Every substitution is recorded in `preview.clip_substitutions`.
fn entry_clip(source: &GameSource, c: &CharacterRecord, index: usize, preview: &mut Preview) -> Result<tf_formats::an3::Clip, String> {
    let directory = c.directory.as_deref().ok_or("Missing character directory")?;
    let read = |file: &str| -> Result<tf_formats::an3::Clip, String> {
        tf_formats::an3::parse(&source.read(&format!("{directory}\\{file}")).map_err(|e| format!("{e:#}"))?)
    };
    let file = preview.entries[index].file.clone().ok_or("Source entry has events but no skeletal clip")?;
    if file.eq_ignore_ascii_case("NOLOAD") {
        return Err(format!("NOLOAD entry {} has no clip", preview.entries[index].name));
    }
    let error = match read(&file) {
        Ok(clip) => return Ok(clip),
        Err(e) => e,
    };
    // EXTENSION (not native): a borrowed group whose file this character does not ship plays the
    // donor's clip retargeted onto this rig.
    if let Some(src) = c.extension.as_ref().and_then(|e| e.source_for(&preview.entries[index].group)) {
        let clip = retargeted_clip(source, c, src, &file)?;
        preview.clip_substitutions.insert(format!("{file} -> retargeted from {}", src.donor));
        return Ok(clip);
    }
    let substitute = preview
        .entries
        .iter()
        .filter_map(|e| e.file.as_deref())
        .filter(|f| !f.eq_ignore_ascii_case("NOLOAD"))
        .find_map(|f| read(f).ok().map(|clip| (f.to_string(), clip)));
    match substitute {
        Some((name, clip)) => {
            preview.clip_substitutions.insert(format!("{file} -> {name}"));
            Ok(clip)
        }
        // No clip loaded at all: the original reads clips without a null check here.
        None => Err(format!("{error}; no clip of this character loads (native crash path)")),
    }
}

type PlanCache = std::sync::Mutex<std::collections::HashMap<String, std::sync::Arc<tf_core::retarget::Plan>>>;

/// EXTENSION (not native): the donor's `file` baked onto this character's rig (tf_core::retarget).
/// The plan is built once per character and donor.
fn retargeted_clip(
    source: &GameSource,
    c: &CharacterRecord,
    src: &tf_source::extension::ClipSource,
    file: &str,
) -> Result<tf_formats::an3::Clip, String> {
    let (donor_dir, donor_model, reference) = (&src.clip_directory, &src.donor_model, &src.reference_clip);
    static PLANS: std::sync::OnceLock<PlanCache> = std::sync::OnceLock::new();
    let key = format!("{}|{donor_model}", c.name);
    let cached = PLANS.get_or_init(Default::default).lock().map_err(|_| "Retarget cache poisoned")?.get(&key).cloned();
    let read = |path: &str| -> Result<Vec<u8>, String> { source.read(path).map_err(|e| format!("{e:#}")) };
    let clip_at = |path: &str| -> Result<tf_formats::an3::Clip, String> { tf_formats::an3::parse(&read(path)?) };
    let plan = match cached {
        Some(p) => p,
        None => {
            let rig = |path: &str| -> Result<tf_core::retarget::Rig, String> {
                let m = tf_formats::nu20::parse(&read(path)?)?;
                Ok(tf_core::retarget::Rig {
                    names: m.bones.iter().map(|b| b.name.clone()).collect(),
                    parents: m.bones.iter().map(|b| b.parent).collect(),
                    bind_local: m.bones.iter().map(|b| b.bind_local).collect(),
                    record: m.bones.iter().map(|b| b.record_matrix).collect(),
                })
            };
            let directory = c.directory.as_deref().ok_or("Missing character directory")?;
            let target = rig(&model_path(c)?)?;
            let donor = rig(donor_model)?;
            let t_ref = clip_at(&format!("{directory}\\{reference}"))?;
            let d_ref = clip_at(&format!("{donor_dir}\\{reference}"))?;
            let (t_rows, d_rows) = (t_ref.sample(0.0)?, d_ref.sample(0.0)?);
            let plan = tf_core::retarget::Plan::new(
                &target,
                tf_core::retarget::Pose { flags: &t_ref.node_flags, rows: &t_rows },
                &donor,
                tf_core::retarget::Pose { flags: &d_ref.node_flags, rows: &d_rows },
                &src.aliases,
            )?;
            let plan = std::sync::Arc::new(plan);
            PLANS.get_or_init(Default::default).lock().map_err(|_| "Retarget cache poisoned")?.insert(key, plan.clone());
            plan
        }
    };
    let donor = clip_at(&format!("{donor_dir}\\{file}"))?;
    let mut frames: Vec<Vec<[f32; 9]>> = Vec::with_capacity(donor.frame_count);
    for f in 0..donor.frame_count {
        let rows = donor.sample(f as f32)?;
        let baked = plan.bake(tf_core::retarget::Pose { flags: &donor.node_flags, rows: &rows }, frames.last().map(Vec::as_slice))?;
        frames.push(baked);
    }
    tf_formats::an3::Clip::baked(format!("{} (retargeted from {})", donor.name, src.donor), &frames, plan.target_flags().to_vec(), donor.original_frame_count, donor.first_frame, donor.version)
}

/// An ACTIVATEPOI / ACTIVATEPOIONCE record's window in clip progress (animation-controller.md
/// "Event times"): ONCE ends at 1.0; when start > 1 or end > 1 the record is in frame mode and
/// start (and end unless ONCE) are divided by L = original frame count + first frame
/// (0x531d40, no clamping). Without a clip the raw values stay.
pub fn event_window(clip_length: Option<f32>, command: &tf_core::Directive) -> Option<(f32, f32, bool)> {
    let once = command.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
    if !once && !command.key.eq_ignore_ascii_case("ACTIVATEPOI") {
        return None;
    }
    let a = &command.arguments;
    let mut start = tf_core::anim_config::number(a.get(1)?).ok()?;
    let mut end = if once { 1.0 } else { tf_core::anim_config::number(a.get(2)?).ok()? };
    if let Some(l) = clip_length.filter(|l| *l > 0.0) {
        if start > 1.0 || end > 1.0 {
            start /= l;
            if !once {
                end /= l;
            }
        }
    }
    Some((start, end, once))
}

/// The per-tick event pass (0x537cd0): live = start <= progress <= end on the current sample;
/// a ONCE record fires on the first tick at or past its time and then stays silent until the
/// mask clears (activation or forward loop wrap).
pub fn update_events(preview: &mut Preview) {
    let Some(index) = preview.entry_index else {
        preview.event_live.clear();
        preview.event_slot.clear();
        preview.event_entry = None;
        return;
    };
    let n = preview.entries[index].commands.len();
    let frame = preview.clip_frame;
    // ANIM-5 [Observed 0x537cd0]: during a crossfade the +0x84 record is the clip the blend started from (ANIM-6) and
    // the pass walks its entry's records with its progress and mask as well as the incoming (+0xe8) one's. The record
    // (and its mask) is the port's previous event entry at the switch.
    let old = preview.locomotion_blend.as_ref().filter(|p| p.clock.incoming.is_some()).map(|p| p.clock.current.clone());
    match old {
        Some(c) => {
            let m = preview.entries.get(c.entry).map_or(0, |e| e.commands.len());
            if preview.event_old_entry != Some(c.entry) {
                if preview.event_entry == Some(c.entry) && preview.event_entry != Some(index) && preview.event_fired.len() == m {
                    preview.event_old_fired = std::mem::take(&mut preview.event_fired);
                    preview.event_old_live = std::mem::take(&mut preview.event_live);
                    preview.event_old_prev_frame = preview.event_prev_frame;
                } else {
                    preview.event_old_fired = vec![false; m];
                    preview.event_old_live = vec![false; m];
                    preview.event_old_prev_frame = c.frame;
                }
                preview.event_old_entry = Some(c.entry);
            }
            if c.rate >= 0.0 && c.frame < preview.event_old_prev_frame {
                preview.event_old_fired = vec![false; m];
            }
            let endpoint = c.original_frames as f32 + f32::from(c.first_frame);
            let ratio = if endpoint > 0.0 { (c.frame + 1.0) / endpoint } else { 0.0 };
            let mut live = vec![false; m];
            if let Some(entry) = preview.entries.get(c.entry) {
                for (i, command) in entry.commands.iter().enumerate() {
                    let Some((start, end, once)) = event_window(Some(endpoint), command) else { continue };
                    if once && preview.event_old_fired[i] {
                        continue;
                    }
                    if start <= ratio && ratio <= end {
                        live[i] = true;
                        preview.event_old_fired[i] = true;
                    }
                }
            }
            let previous = std::mem::take(&mut preview.event_old_live);
            preview.event_old_slot = live.iter().enumerate().map(|(i, a)| *a || previous.get(i).copied().unwrap_or(false)).collect();
            preview.event_old_live = live;
            preview.event_old_prev_frame = c.frame;
        }
        None => {
            preview.event_old_entry = None;
            preview.event_old_live.clear();
            preview.event_old_slot.clear();
            preview.event_old_fired.clear();
        }
    }
    let restart = preview.event_entry != Some(index) || (preview.rate >= 0.0 && frame < preview.event_prev_frame) || preview.event_fired.len() != n;
    if restart {
        preview.event_fired = vec![false; n];
    }
    let previous = if restart || preview.event_live.len() != n { vec![false; n] } else { std::mem::take(&mut preview.event_live) };
    let length = preview.clip.as_ref().map(|c| c.original_frame_count as f32 + f32::from(c.first_frame));
    let ratio = preview.frame_ratio;
    let mut live = vec![false; n];
    for (i, c) in preview.entries[index].commands.iter().enumerate() {
        let Some((start, end, once)) = event_window(length, c) else { continue };
        if once && preview.event_fired[i] {
            continue;
        }
        if start <= ratio && ratio <= end {
            live[i] = true;
            preview.event_fired[i] = true;
        }
    }
    // PLAYSFX <sample> <time>: crossing test on the clip progress (frame-mode times over 1 divided
    // by L as the POI records [INFERRED same normalisation]); a forward wrap fires the tail and head.
    let before = if restart { 0.0 } else { preview.event_prev_ratio };
    preview.sound_events.clear();
    for c in &preview.entries[index].commands {
        if !c.key.eq_ignore_ascii_case("PLAYSFX") {
            continue;
        }
        let (Some(name), Some(t)) = (c.arguments.first(), c.arguments.get(1).and_then(|v| tf_core::anim_config::number(v).ok())) else { continue };
        let t = match length {
            Some(l) if t > 1.0 && l > 0.0 => t / l,
            _ => t,
        };
        let crossed = if ratio >= before { before < t && t <= ratio } else { t > before || t <= ratio };
        if crossed {
            preview.sound_events.push(name.clone());
        }
    }
    // The +0x84 layer runs its own sound list too (0x53703b on progress +0x98; the +0xe8 layer's is 0x537421 on +0xfc)
    // [Observed, ANIM-5]: during a crossfade that is the clip the blend started from, on its own progress.
    let old_layer = preview.primary_layer().filter(|l| l.entry != index);
    if let Some(l) = old_layer {
        let before_old = match preview.sound_old_prev {
            Some((e, r)) if e == l.entry => r,
            // First blend tick: the clip was the playing entry last tick.
            _ if preview.event_entry == Some(l.entry) => before,
            _ => l.progress,
        };
        let mut fired = Vec::new();
        for c in &preview.entries[l.entry].commands {
            if !c.key.eq_ignore_ascii_case("PLAYSFX") {
                continue;
            }
            let (Some(name), Some(t)) = (c.arguments.first(), c.arguments.get(1).and_then(|v| tf_core::anim_config::number(v).ok())) else { continue };
            let t = if t > 1.0 && l.endpoint > 0.0 { t / l.endpoint } else { t };
            let now = l.progress;
            let crossed = if now >= before_old { before_old < t && t <= now } else { t > before_old || t <= now };
            if crossed {
                fired.push(name.clone());
            }
        }
        preview.sound_old_events += fired.len() as u64;
        preview.sound_events.extend(fired);
        preview.sound_old_prev = Some((l.entry, l.progress));
    } else {
        preview.sound_old_prev = None;
    }
    preview.event_prev_ratio = ratio;
    preview.event_slot = live.iter().zip(&previous).map(|(a, b)| *a || *b).collect();
    preview.event_live = live;
    preview.event_entry = Some(index);
    preview.event_prev_frame = frame;
    if preview.event_old_entry.is_some_and(|e| e != index) {
        preview.event_old_only += preview.event_old_live.iter().filter(|v| **v).count() as u64;
    }
}

impl Preview {
    /// The event records the consumers walk this tick (0x537cd0): every record of the playing entry (the incoming
    /// +0xe8 layer during a crossfade) with its liveness, then the live records of the +0x84 layer's entry (ANIM-5),
    /// so live records come in dispatch order (+0xe8 layer first, then +0x84, each in config order). A record of the
    /// same entry live in both layers is listed once. `slot` = the GENERAL action-slot view (this tick or the last).
    pub fn event_commands(&self, slot: bool) -> Vec<(usize, usize, bool)> {
        let mut out = Vec::new();
        let (new, old) = if slot { (&self.event_slot, &self.event_old_slot) } else { (&self.event_live, &self.event_old_live) };
        let same = self.event_old_entry.is_some() && self.event_old_entry == self.event_entry;
        if let Some(e) = self.event_entry.filter(|e| *e < self.entries.len()) {
            for i in 0..self.entries[e].commands.len() {
                let live = new.get(i).copied().unwrap_or(false) || (same && old.get(i).copied().unwrap_or(false));
                out.push((e, i, live));
            }
        }
        if let Some(e) = self.event_old_entry.filter(|e| !same && *e < self.entries.len()) {
            for (i, on) in old.iter().enumerate().take(self.entries[e].commands.len()) {
                if *on {
                    out.push((e, i, true));
                }
            }
        }
        out
    }
}

pub fn load_clip(
    source: &GameSource,
    c: &CharacterRecord,
    name: &str,
    preview: &mut Preview,
) -> Result<(), String> {
    let index = preview
        .entries
        .iter()
        .position(|e| e.group.eq_ignore_ascii_case(name))
        .ok_or_else(|| format!("Animation group {name} missing"))?;
    load_entry(source, c, index, preview)
}
pub fn load_entry(
    source: &GameSource,
    c: &CharacterRecord,
    index: usize,
    preview: &mut Preview,
) -> Result<(), String> {
    load_entry_with(source, c, index, preview, false)
}

/// `load_entry` that also accepts a negative RATE (attachments: e.g. a vehicle weapon's
/// TransformIntoVehicle, Rate -8, plays its clip backwards from the end).
pub fn load_entry_reverse(
    source: &GameSource,
    c: &CharacterRecord,
    index: usize,
    preview: &mut Preview,
) -> Result<(), String> {
    load_entry_with(source, c, index, preview, true)
}

fn load_entry_with(
    source: &GameSource,
    c: &CharacterRecord,
    index: usize,
    preview: &mut Preview,
    allow_reverse: bool,
) -> Result<(), String> {
    preview.locomotion_blend = None;
    preview.current_root = None;
    preview.incoming_root = None;
    preview.root_weight = 0.0;
    preview.root_callback_applied = false;
    preview.entry_index = Some(index);
    preview.hold_flag = false;
    preview.playing = false;
    preview.clip = None;
    preview.inspect_all_layers = false;
    let entry = &preview.entries[index];
    // Negative RATE plays the clip backwards (e.g. Jazz strafe_s = strafe_n reversed). Actor clips follow the
    // native reverse clock (ANIM-4, tf_core::animation::advance_reverse); attachment parts keep the retract.
    preview.attachment_reverse = allow_reverse;
    preview.attachment_native_clock = false;
    let file = entry
        .file
        .as_deref()
        .ok_or("Source entry has events but no skeletal clip")?;
    let rate = entry.rate;
    let _ = file;
    let clip = entry_clip(source, c, index, preview)?;
    let pose = tf_core::pose::compose_pose(
        &preview.bind_raw,
        &preview.record_raw,
        &preview.parents,
        &clip.node_flags,
        &clip.sample_source_frame(0.0)?,
    )?;
    preview.pose_nodes = pose.processed_nodes;
    preview.pose_world = pose.world;
    preview.entry_index = Some(index);
    let end = (clip.original_frame_count as f32 + f32::from(clip.first_frame) - 1.0).max(0.0);
    preview.clip = Some(clip);
    preview.rate = rate;
    // Activation 0x535b20 starts every request at native frame 1 (here 0); only the start-at-end flag 8 starts
    // at L, and no request passes it [INFERRED from the constant flags 0 / 1 / 3 / 5 / 6 / 7]. That includes the
    // VehicleWeapon retract TransformIntoVehicle (0x407a70, flags 3): it starts at frame 1 and runs the reverse
    // clock below (ANIM-7, run log 345).
    let _ = end;
    preview.clip_frame = 0.0;
    preview.clip_name = preview.entries[index].group.clone();
    preview.playing = false;
    preview.completed = false;
    let clip = preview.clip.as_ref().unwrap();
    preview.frame_ratio = 1.0 / (clip.original_frame_count as f32 + f32::from(clip.first_frame));
    preview.animation_error = None;
    Ok(())
}

/// The ordinary actor's idle/walk/run requests, with explicit scope checks.
impl Preview {
    /// Controller flag 2 from a matched NEXTANIM HOLD (ANIM-2): hold the primary clip at its end.
    pub fn set_hold_flag(&mut self) {
        self.hold_flag = true;
        if let Some(p) = self.locomotion_blend.as_mut() {
            p.clock.current.hold = true;
        }
    }
    /// The in-flight crossfade (activation 0x535b20 0x535ba5..0x535e3b reads it): the outgoing (primary +0x84)
    /// clock, the incoming (+0xe8) clock and the blend weight +0x14c. None when no blend is running.
    pub fn in_flight(&self) -> Option<(tf_core::crossfade::Clock, tf_core::crossfade::Clock, f32)> {
        let p = self.locomotion_blend.as_ref()?;
        Some((p.clock.current.clone(), p.clock.incoming.clone()?, p.clock.weight))
    }
    /// A request accepted during a blend whose destination is the incoming group again: 0x535b20 compares the
    /// requested group id with the incoming record's (post-redirect) id, so it rebuilds the incoming record at the
    /// start frame and keeps min(w, 1 - w) [Observed, ANIM-10]. `frame` is zero-based.
    pub fn restart_incoming(&mut self, frame: f32) -> bool {
        let Some(p) = self.locomotion_blend.as_mut() else { return false };
        let weight = p.clock.weight.min(1.0 - p.clock.weight);
        let Some(incoming) = p.clock.incoming.as_mut() else { return false };
        incoming.frame = frame;
        incoming.completed = false;
        p.clock.weight = weight;
        let endpoint = incoming.original_frames as f32 + f32::from(incoming.first_frame);
        self.clip_frame = frame;
        self.frame_ratio = (frame + 1.0) / endpoint.max(1.0);
        self.completed = false;
        true
    }
}

pub fn play_locomotion(
    source: &GameSource,
    c: &CharacterRecord,
    group: &str,
    preview: &mut Preview,
) -> Result<(), String> {
    play_blended(source, c, group, preview, true)
}

/// Any other actor request (2026-11-30, ANIM-1): the native controller crossfades into every requested clip
/// over its BLEND (or the outgoing BLENDOUT), one-shot and HOLD clips included; the incoming clip's lock /
/// priority directives only decided acceptance (the caller's lock_permits). Re-requesting the clip already
/// playing keeps the direct restart (scheduler re-hits restart a playing recoil); start-frame directives,
/// NEXTANIM matches, reverse rates and shortened clips stay direct cuts, counted in blend_skips.
pub fn play_request(
    source: &GameSource,
    c: &CharacterRecord,
    group: &str,
    preview: &mut Preview,
) -> Result<(), String> {
    if preview.clip_name.eq_ignore_ascii_case(group) {
        return load_clip(source, c, group, preview).map(|_| preview.playing = true);
    }
    play_blended(source, c, group, preview, false)
}

fn play_blended(
    source: &GameSource,
    c: &CharacterRecord,
    group: &str,
    preview: &mut Preview,
    locomotion: bool,
) -> Result<(), String> {
    let Some(target) = preview
        .entries
        .iter()
        .position(|e| e.group.eq_ignore_ascii_case(group))
    else {
        // A group the model lacks is a clip-less request (animation-controller.md): the current
        // clip keeps playing. Counted per group.
        *preview.clipless_requests.entry(group.to_ascii_lowercase()).or_default() += 1;
        return Ok(());
    };
    blend_into(source, c, target, 0.0, preview, locomotion).map(|_| ())
}

/// Crossfade into entry `target` starting at clip frame `start_frame` (the transition policy's start, 0 for an
/// ordinary request). Returns false when the request fell back to a direct cut (reason in blend_limit).
pub fn blend_into(
    source: &GameSource,
    c: &CharacterRecord,
    target: usize,
    start_frame: f32,
    preview: &mut Preview,
    locomotion: bool,
) -> Result<bool, String> {
    let group = preview.entries[target].group.clone();
    let group = group.as_str();
    // Probe: TF_REQUEST_CUTS=1 restores direct cuts for non-locomotion requests (A/B checks of ANIM-1).
    if !locomotion && std::env::var("TF_REQUEST_CUTS").is_ok_and(|v| v == "1") {
        load_entry(source, c, target, preview)?;
        preview.clip_frame = start_frame;
        preview.playing = true;
        return Ok(false);
    }
    let current = preview
        .locomotion_blend
        .as_ref()
        .map(|p| p.clock.current.entry)
        .or(preview.entry_index)
        .ok_or("Missing current animation")?;
    let ordinary = |name: &str| {
        ["idle", "walk", "run"]
            .iter()
            .any(|s| name.eq_ignore_ascii_case(s))
    };
    let scope = (|| -> Result<(), String> {
        for index in [current, target] {
            let e = &preview.entries[index];
            // The request was already accepted by the lock / NEXTANIM path (actor.rs lock_permits), so
            // the outgoing clip may be any forward clip, HOLD and lock directives included (live
            // 2026-11-27: punchcombo1out crossfades into idle over idle's BLEND 0.2); start-frame
            // directives still need the extended policy.
            let outgoing = index == current && index != target;
            if locomotion && !outgoing && (!ordinary(&e.group) || e.hold) {
                return Err("Crossfade requires ordinary forward idle/walk/run".into());
            }
            if e.rate < 0.0 {
                return Err("Crossfade into or out of a reverse-rate clip".into());
            }
            // LOCKBEFORE only decides acceptance (the caller's lock check); LOCKAFTER / PRIORITY / DISTANCE / SPEED
            // are not native directives (ANIM-2), so no directive blocks the crossfade here.
            let _ = outgoing;
        }
        Ok(())
    })();
    // A matched NEXTANIM of the outgoing entry (its target, or its GROUP redirect, is this group) overrides the
    // blend (ANIM-2, 0x536159..0x5362a7) [Observed]: FROM (raw external frame, default 0) starts the incoming clip,
    // BLEND >= 0 replaces the duration (beating BLENDOUT and BLEND), MATCHCYCLE starts it at the outgoing progress,
    // and a resolved duration of 0 promotes at once (a cut). Records the port cannot run (AUTO, AFTER non-integer,
    // HOLD / FREEZE) keep the counted direct cut.
    let matched = preview.entries[current].next_anims.iter().find(|n| {
        n.target_group.eq_ignore_ascii_case(group) || n.group.as_deref().is_some_and(|g| g.eq_ignore_ascii_case(group))
    }).cloned();
    let scope = match (&scope, &matched) {
        (Ok(()), Some(n)) if !n.unsupported.is_empty() => {
            Err(format!("Matching NEXTANIM with unsupported options {:?}", n.unsupported))
        }
        _ => scope,
    };
    if let Err(reason) = scope {
        preview.blend_limit = Some(reason);
        preview.blend_skips += 1;
        load_entry(source, c, target, preview)?;
        preview.clip_frame = start_frame;
        preview.playing = true;
        return Ok(false);
    }
    let target_clip = if let Some(clip) = preview
        .locomotion_blend
        .as_ref()
        .and_then(|p| p.clips.get(&target))
    {
        clip.clone()
    } else {
        preview.entries[target].file.as_deref().ok_or("Locomotion entry has no clip")?;
        entry_clip(source, c, target, preview)?
    };
    if target_clip.node_count < preview.bones
        || preview
            .clip
            .as_ref()
            .is_none_or(|c| c.node_count < preview.bones)
    {
        preview.blend_limit = Some(
            "Locomotion crossfade with a shortened clip requires context extent policy".into(),
        );
        preview.blend_skips += 1;
        load_entry(source, c, target, preview)?;
        preview.clip_frame = start_frame;
        preview.playing = true;
        return Ok(false);
    }
    let clock_for =
        |index: usize, clip: &tf_formats::an3::Clip, frame: f32| tf_core::crossfade::Clock {
            entry: index,
            frame,
            rate: preview.entries[index].rate,
            original_frames: clip.original_frame_count,
            first_frame: clip.first_frame,
            duration: preview.entries[index].blend,
            hold: preview.entries[index].hold,
            completed: false,
        };
    let mut clock = clock_for(target, &target_clip, 0.0);
    let initial_clock = preview
        .clip
        .as_ref()
        .map(|clip| clock_for(current, clip, preview.clip_frame));
    for d in &preview.entries[current].commands {
        if d.key.eq_ignore_ascii_case("BLENDOUT") {
            let value =
                tf_core::anim_config::number(d.arguments.first().ok_or("Missing BLENDOUT")?)?;
            if value >= 0.0 {
                clock.duration = value;
            }
        }
    }
    let mut start_frame = start_frame;
    if let Some(n) = matched.as_ref() {
        if n.blend >= 0.0 {
            clock.duration = n.blend;
        }
        if n.match_cycle {
            // The outgoing progress (frame / L) times the incoming L, as a zero-based frame.
            let out_progress = preview.clip.as_ref().map_or(0.0, |c| (preview.clip_frame + 1.0) / (c.original_frame_count as f32 + f32::from(c.first_frame)).max(1.0));
            let incoming_l = target_clip.original_frame_count as f32 + f32::from(target_clip.first_frame);
            start_frame = (out_progress * incoming_l - 1.0).max(0.0);
        } else if start_frame == 0.0 {
            start_frame = (n.from - 1.0).max(-1.0);
        }
        preview.nextanim_blends += 1;
        if clock.duration == 0.0 {
            // Matched zero-duration transition: promoted at once (a native cut, not a port limitation).
            load_entry(source, c, target, preview)?;
            preview.clip_frame = start_frame;
            preview.playing = true;
            preview.nextanim_cuts += 1;
            return Ok(false);
        }
    }
    let mut playback = if let Some(p) = preview.locomotion_blend.take() {
        p
    } else {
        let clip = preview.clip.as_ref().ok_or("Missing current clip")?.clone();
        LocomotionPlayback {
            clock: tf_core::crossfade::Crossfade::new(
                initial_clock.ok_or("Missing initial clock")?,
            ),
            clips: std::collections::BTreeMap::from([(current, clip)]),
        }
    };
    playback.clips.insert(target, target_clip.clone());
    let action = if std::mem::take(&mut preview.force_request) {
        playback.clock.request_forced(clock, start_frame)?
    } else {
        // Flag 0x40 (swap back when the requested entry is the primary and another is incoming): the request
        // dispatch 0x4245d0 adds it for groups 3, 4, 9, 11 = walk, run, strafe_n, strafe_s (jump table 0x424740 /
        // 0x424738 -> 0x424625) [Observed]; activation 0x535bb0 swaps the records and takes weight 1 - w.
        playback.clock.request_at(
            clock,
            ["walk", "run", "strafe_n", "strafe_s"].iter().any(|g| group.eq_ignore_ascii_case(g)),
            start_frame,
            false,
        )?
    };
    preview.blend_activations += usize::from(action != tf_core::crossfade::Activation::Unchanged);
    preview.blend_reversals += usize::from(action == tf_core::crossfade::Activation::Reversed);
    preview.clip_frame = playback.clock.target().frame;
    // The progress readers (lock gates, the pickup / melee state machines) must see the incoming clip's
    // progress from the request on, as after a direct load_entry, not the outgoing clip's last ratio.
    preview.frame_ratio = (preview.clip_frame + 1.0) / (target_clip.original_frame_count as f32 + f32::from(target_clip.first_frame));
    preview.clip = Some(target_clip);
    preview.entry_index = Some(target);
    preview.hold_flag = false;
    preview.clip_name = preview.entries[target].group.clone();
    preview.rate = preview.entries[target].rate;
    preview.completed = false;
    preview.playing = true;
    preview.inspect_all_layers = false;
    preview.blend_limit = None;
    preview.locomotion_blend = Some(playback);
    Ok(true)
}

/// The in-game pose path (native-animation-oracle.md "Quaternion evaluator", live-matched): quaternion rows from
/// 0x563b00, the quaternion blend 0x565a90 and the evaluator 0x5769a0. TF_EULER_POSES=1 keeps the ordinary
/// Euler branch (EMU-verified, but not what the game runs for actors).
pub fn quaternion_poses() -> bool {
    !std::env::var("TF_EULER_POSES").is_ok_and(|v| v == "1")
}

/// Quaternion rows and flags of a clip at a source frame (all clip nodes, or the first `limit`).
fn quaternion_rows(clip: &tf_formats::an3::Clip, frame: f32, limit: usize) -> Result<(Vec<[f32; 12]>, Vec<u8>), String> {
    let (left, right, fraction) = clip.sample_source_keys(frame)?;
    let n = limit.min(clip.node_count).min(clip.node_flags.len());
    let flags = clip.node_flags[..n].to_vec();
    Ok((tf_core::quat_anim::sample(&left[..n], &right[..n], fraction, &flags)?, flags))
}

fn advance_locomotion(preview: &mut Preview, dt: f32, ordinary_actor: bool) -> Result<(), String> {
    let playback = preview
        .locomotion_blend
        .as_mut()
        .ok_or("Missing crossfade")?;
    playback.clock.advance(dt)?;
    let current = &playback.clock.current;
    let clip = &playback.clips[&current.entry];
    let count = preview.bones;
    if quaternion_poses() {
        let (mut rows, mut flags) = quaternion_rows(clip, current.frame, count)?;
        preview.current_root = Some(tf_core::root_motion::RootSample {
            animation_id: current.entry as i32,
            frame: current.frame,
            translation: Vec3::new(rows[0][0], rows[0][1], rows[0][2]),
            track_root: preview.entries[current.entry].track_root,
        });
        preview.incoming_root = None;
        preview.root_weight = playback.clock.weight;
        if let Some(incoming) = &playback.clock.incoming {
            let clip = &playback.clips[&incoming.entry];
            let (sampled, incoming_flags) = quaternion_rows(clip, incoming.frame, count)?;
            preview.incoming_root = Some(tf_core::root_motion::RootSample {
                animation_id: incoming.entry as i32,
                frame: incoming.frame,
                translation: Vec3::new(sampled[0][0], sampled[0][1], sampled[0][2]),
                track_root: preview.entries[incoming.entry].track_root,
            });
            tf_core::quat_anim::blend(&mut rows, &mut flags, &sampled, &incoming_flags, playback.clock.weight)?;
        }
        preview.root_callback_applied = ordinary_actor && preview.entries[current.entry].track_root;
        let pose = tf_core::pose::compose_pose_quaternion(&preview.parents, &flags, &rows, preview.root_callback_applied)?;
        return finish_blended_pose(preview, pose);
    }
    let rows = clip.sample_source_frame(current.frame)?;
    let mut flags = clip.node_flags[..count].to_vec();
    let mut rows = tf_core::blend::initialize(&rows[..count], &flags)?;
    preview.current_root = Some(tf_core::root_motion::RootSample {
        animation_id: current.entry as i32,
        frame: current.frame,
        translation: Vec3::new(rows[0][0], rows[0][1], rows[0][2]),
        track_root: preview.entries[current.entry].track_root,
    });
    preview.incoming_root = None;
    preview.root_weight = playback.clock.weight;
    if let Some(incoming) = &playback.clock.incoming {
        let clip = &playback.clips[&incoming.entry];
        let sampled = clip.sample_source_frame(incoming.frame)?;
        let root = if clip.node_flags[0] & 2 != 0 {
            Vec3::new(sampled[0][0], sampled[0][1], sampled[0][2])
        } else {
            Vec3::ZERO
        };
        preview.incoming_root = Some(tf_core::root_motion::RootSample {
            animation_id: incoming.entry as i32,
            frame: incoming.frame,
            translation: root,
            track_root: preview.entries[incoming.entry].track_root,
        });
        (rows, flags) = tf_core::blend::blend(
            &rows,
            &flags,
            &sampled[..count],
            &clip.node_flags[..count],
            playback.clock.weight,
        )?;
    }
    preview.root_callback_applied = ordinary_actor && preview.entries[current.entry].track_root;
    let pose = tf_core::pose::compose_pose_with_root_callback(
        &preview.bind_raw,
        &preview.record_raw,
        &preview.parents,
        &flags,
        &rows,
        preview.root_callback_applied,
    )?;
    finish_blended_pose(preview, pose)
}

fn finish_blended_pose(preview: &mut Preview, pose: tf_core::pose::Pose) -> Result<(), String> {
    let playback = preview.locomotion_blend.as_ref().ok_or("Missing crossfade")?;
    let target = playback.clock.target();
    let ratio =
        (target.frame + 1.0) / (target.original_frames as f32 + f32::from(target.first_frame));
    preview.pose_world = pose.world;
    preview.pose_twisted = false;
    preview.root_offset_applied = false;
    preview.pose_nodes = pose.processed_nodes;
    preview.clip_frame = target.frame;
    preview.frame_ratio = ratio;
    // A HOLD target completes on its own clock (advance_hold), as on the direct path.
    preview.completed = target.completed;
    // Layer/event execution remains the existing target-entry subset. The scalar
    // blend claim does not extend to complete dual-entry script execution.
    for window in &preview.entries[target.entry].layers {
        preview.layer_mask = window.apply(ratio, preview.layer_mask);
    }
    // Primary layer only (the native pass also runs the outgoing layer's records first).
    update_events(preview);
    Ok(())
}

/// The anim record's primary layer +0x84 as the actor helpers read it (ANIM-6): entry, progress (+0x98) and
/// clip endpoint (frames). During a crossfade that is the clip the blend started from, until the clock promotes
/// the incoming clip at the blend end (0x536870, transform-state.md 9); otherwise the playing clip. Direct cuts
/// (counted in blend_skips) flip at once.
pub struct PrimaryLayer {
    pub entry: usize,
    pub progress: f32,
    pub endpoint: f32,
}

impl Preview {
    pub fn primary_layer(&self) -> Option<PrimaryLayer> {
        if let Some(c) = self.locomotion_blend.as_ref().filter(|p| p.clock.incoming.is_some()).map(|p| &p.clock.current) {
            let endpoint = c.original_frames as f32 + f32::from(c.first_frame);
            return Some(PrimaryLayer { entry: c.entry, progress: (c.frame + 1.0) / endpoint, endpoint });
        }
        let (entry, clip) = (self.entry_index?, self.clip.as_ref()?);
        Some(PrimaryLayer { entry, progress: self.frame_ratio, endpoint: clip.original_frame_count as f32 + f32::from(clip.first_frame) })
    }

    /// 0x4027e0's record test (the no-clip shortcut is the caller's): with allowBlend and a blend weight
    /// (+0x14c) above 0 the incoming record +0xe8, otherwise the primary +0x84. Every resolved call site but
    /// the jump / fall landing tests (0x467490, 0x4679e0) passes allowBlend 0.
    pub fn group_active(&self, group: &str, allow_blend: bool) -> bool {
        if allow_blend {
            if let Some(i) = self.locomotion_blend.as_ref().filter(|p| p.clock.weight > 0.0).and_then(|p| p.clock.incoming.as_ref()) {
                return self.entries[i.entry].group.eq_ignore_ascii_case(group);
            }
        }
        self.primary_layer().is_some_and(|p| self.entries[p.entry].group.eq_ignore_ascii_case(group))
    }

    /// 0x40e830: the primary entry's LOCKBEFORE as a clip fraction (frame counts when > 1), -1 when unset.
    pub fn primary_lock_fraction(&self) -> f32 {
        self.primary_layer().map_or(-1.0, |p| {
            let l = self.entries[p.entry].lock_before;
            if l > 1.0 { l / p.endpoint } else { l }
        })
    }
}

/// Source group pose playback. Gameplay event consumers and blending remain separate.
/// Advance the primary-group model one tick (call once per tick before the clip may change).
pub fn update_primary(preview: &mut Preview, dt: f32) {
    if preview.clip_name != preview.primary_seen {
        let entry = |g: &str| preview.entries.iter().find(|e| e.group.eq_ignore_ascii_case(g));
        let blend_out = entry(&preview.primary_group).and_then(|e| {
            e.commands.iter().find(|d| d.key.eq_ignore_ascii_case("BLENDOUT")).and_then(|d| d.arguments.first()).and_then(|v| tf_core::anim_config::number(v).ok())
        });
        let blend = blend_out.filter(|v| *v >= 0.0).or(entry(&preview.clip_name).map(|e| e.blend)).unwrap_or(0.0);
        preview.primary_seen = preview.clip_name.clone();
        if blend > 0.0 && !preview.primary_group.is_empty() {
            preview.primary_wait = blend;
        } else {
            preview.primary_group = preview.clip_name.clone();
            preview.primary_wait = 0.0;
        }
    } else if preview.primary_wait > 0.0 {
        preview.primary_wait -= dt;
        if preview.primary_wait <= 0.0 {
            preview.primary_group = preview.clip_name.clone();
        }
    }
}

pub fn animate(
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time>,
    lib: Res<super::Library>,
    source: Res<Source>,
    actor: Res<super::actor::Control>,
    mut preview: ResMut<Preview>,
    mut transforms: Query<&mut Transform>,
) {
    update_primary(&mut preview, time.delta_secs());
    if keys.just_pressed(KeyCode::KeyN) {
        let next = if preview.clip_name == "idle" {
            "walk"
        } else {
            "idle"
        };
        if let Err(error) = load_clip(&source.0, super::selected(&lib), next, &mut preview) {
            preview.animation_error = Some(error);
        }
    }
    if keys.just_pressed(KeyCode::KeyM) && !preview.entries.is_empty() {
        let index = (preview.entry_index.unwrap_or(0) + 1) % preview.entries.len();
        if let Err(error) = load_entry(&source.0, super::selected(&lib), index, &mut preview) {
            preview.animation_error = Some(error);
        }
    }
    if keys.just_pressed(KeyCode::KeyP) && preview.clip.is_some() {
        preview.playing = !preview.playing;
        preview.inspect_all_layers = false;
    }
    if keys.just_pressed(KeyCode::KeyB) {
        preview.playing = false;
        preview.pose_world = preview.bind_world.clone();
        preview.inspect_all_layers = true;
        for (index, entity) in preview.joints.iter().enumerate() {
            if let Ok(mut t) = transforms.get_mut(*entity) {
                *t = preview.bind_poses[index];
            }
        }
        return;
    }
    if !preview.playing {
        return;
    }
    if preview.locomotion_blend.is_some() {
        let rooted = actor.enabled
            && matches!(actor.phase.as_str(), "robot" | "attack" | "block" | "counter" | "dodge" | "recoil" | "pickup");
        preview.actor_root = rooted;
        if let Err(error) = advance_locomotion(&mut preview, time.delta_secs(), rooted) {
            preview.animation_error = Some(error);
            preview.playing = false;
        }
    } else {
        preview.actor_root = actor.enabled
            && matches!(actor.phase.as_str(), "robot" | "attack" | "block" | "counter" | "dodge" | "recoil" | "pickup");
        advance_clip(&mut preview, time.delta_secs());
    }
    if let Err(error) = auto_next(&source.0, super::selected(&lib), &mut preview) {
        preview.animation_error = Some(error);
    }
}

/// Joint lookup 0x538020 for `waist`: the character file's `DEFINEJOINT <name> <id>` rows (parser 0x534130), names
/// without case; the id goes through the model's joint map. The bone itself often has another name. An added character without such rows (Ratchet) goes by
/// the bone name [LAB].
fn waist_joint(c: &CharacterRecord, model: &tf_formats::nu20::Model) -> Option<usize> {
    let mut rows = c.directives.iter().map(|r| &r.directive).filter(|d| d.key.eq_ignore_ascii_case("DEFINEJOINT")).peekable();
    if rows.peek().is_none() {
        return model.bones.iter().position(|b| b.name.eq_ignore_ascii_case("waist"));
    }
    rows.find(|d| d.arguments.first().is_some_and(|n| n.eq_ignore_ascii_case("waist")))
        .and_then(|d| d.arguments.get(1)?.parse::<usize>().ok())
        .and_then(|id| *model.joint_map.get(id)?)
}

/// Root callback 0x424290 on the wall: a climb pose keeps its clip root (jump_on_roof rises 6.2 m and moves 4.1 m
/// forward for BumbleBee) and adds the vault offsets `A+0x250`..`A+0x258`, which take that travel out again while the
/// body itself moves. Off the wall the root is cleared, so the offset ends with the first such pose.
pub fn vault_root(mut actor: ResMut<super::actor::Control>, mut preview: ResMut<Preview>) {
    let Some(offset) = actor.vault_pose else { return };
    if preview.root_callback_applied || !actor.enabled {
        actor.vault_pose = None;
        return;
    }
    if preview.root_offset_applied {
        return;
    }
    let shift = Mat4::from_translation(offset);
    for m in &mut preview.pose_world {
        *m = shift * *m;
    }
    preview.root_offset_applied = true;
}

/// The aim callback 0x407290 on the `waist` joint: runs after the mover (which seeks the angles and sets the aim
/// flag), as the native pose pass does. Muzzles, the shield and the drawn body all read the turned pose.
pub fn twist_waist(actor: Res<super::actor::Control>, mut preview: ResMut<Preview>) {
    if !actor.enabled || !actor.aim_mode || preview.pose_twisted {
        return;
    }
    let g1 = tf_core::ai::g1_megatron(&actor.character_name);
    let Some(rotation) = actor.aim_twist.rotation(actor.category, g1) else { return };
    let Some(waist) = preview.waist else { return };
    let Preview { pose_world, parents, .. } = &mut *preview;
    tf_core::waist::apply(pose_world, parents, waist, rotation);
    preview.pose_twisted = true;
}

/// NEXTANIMAUTO clock trigger (0x536dd5..0x536e01, ANIM-2) [Observed]: when nothing is incoming, the primary entry's
/// AUTO record whose target is the primary's own group re-requests that group with flags 6 (force 4, lock bypass 2);
/// activation matches the record again: GROUP redirect, FROM (default 0), BLEND / base blend, AFTER against the
/// completion count. A self record (Megatron strafe_idle, AFTER 0.23 -> 0) crossfades into a fresh copy after every
/// promotion. Melee-arm AUTO records are overwritten by the parent's lock-step mapping (attachments, not here).
fn auto_next(source: &GameSource, c: &CharacterRecord, preview: &mut Preview) -> Result<(), String> {
    if preview.in_flight().is_some() {
        return Ok(());
    }
    let (Some(entry), Some(clip)) = (preview.entry_index, preview.clip.as_ref()) else {
        return Ok(());
    };
    let e = &preview.entries[entry];
    let Some(n) = e.next_anims.iter().find(|n| n.automatic && n.target_group.eq_ignore_ascii_case(&e.group)) else {
        return Ok(());
    };
    let endpoint = clip.original_frame_count as f32 + f32::from(clip.first_frame);
    let external = preview.clip_frame + 1.0;
    let position = if n.frame_window { external } else { external / endpoint.max(1.0) };
    if !(n.start <= position && position <= n.end) || i32::from(preview.completed) < i32::from(n.after) {
        return Ok(());
    }
    let destination = match n.group.as_deref() {
        Some(g) => preview.entries.iter().position(|x| x.group.eq_ignore_ascii_case(g)).ok_or_else(|| format!("NEXTANIMAUTO group {g} missing"))?,
        None => entry,
    };
    let start = (n.from - 1.0).max(-1.0);
    preview.force_request = true;
    preview.auto_requests += 1;
    if preview.auto_request_frames.len() < 64 {
        let f = preview.clip_frame;
        preview.auto_request_frames.push(f);
    }
    let result = blend_into(source, c, destination, start, preview, false);
    preview.force_request = false;
    result.map(|_| ())
}

/// Advance the current clip by `dt` and compose its pose (held or cycling entry).
pub fn advance_clip(preview: &mut Preview, dt: f32) {
    let Some(clip) = preview.clip.as_ref() else {
        return;
    };
    // The original-to-stored frame mapping is measured from the native evaluator.
    // Ordinary forward cycle is measured; actor speed/distance modes remain excluded.
    let holding = preview.hold_flag || preview.entry_index.is_some_and(|i| preview.entries[i].hold);
    let next = if preview.rate < 0.0 && (!preview.attachment_reverse || preview.attachment_native_clock) {
        // Native reverse clock (0x536fc2..0x537007, ANIM-4) [Observed]: below native frame 0 the frame wraps up by
        // L - 1 and the completion counter increments, held or not; the first wrap completes a held clip. Child
        // controllers run the same clock 0x536870 (the VehicleWeapon retract, ANIM-7).
        tf_core::animation::advance_reverse(preview.clip_frame, dt * preview.rate, clip.original_frame_count, clip.first_frame)
            .map(|(frame, wraps)| (frame, preview.completed || wraps > 0))
    } else if preview.rate < 0.0 {
        // Attachment retract [INFERRED, ANIM-7]: held entries complete at the first frame; cycling entries wrap.
        let raw = preview.clip_frame + dt * preview.rate;
        // Attachment parts (no actor root) keep the one-shot retract that completes at frame 0.
        let one_shot = holding || !preview.actor_root;
        if one_shot || raw >= 0.0 {
            let frame = raw.max(0.0);
            Ok((frame, frame <= 0.0 && one_shot))
        } else {
            let span = (clip.original_frame_count as f32 + f32::from(clip.first_frame) - 1.0).max(1.0);
            Ok((raw.rem_euclid(span), false))
        }
    } else if holding {
        tf_core::animation::advance_hold(
            preview.clip_frame,
            dt * preview.rate,
            clip.original_frame_count,
            clip.first_frame,
        )
    } else {
        tf_core::animation::advance_cycle(
            preview.clip_frame,
            dt * preview.rate,
            clip.original_frame_count,
            clip.first_frame,
        )
        .map(|f| (f, false))
    };
    let (frame, completed) = match next {
        Ok(value) => value,
        Err(error) => {
            preview.animation_error = Some(error.into());
            preview.playing = false;
            return;
        }
    };
    // TRACKROOT: the actor takes the root translation (ordinary root callback) and the pose
    // drops it, as on the locomotion path.
    let track_root = preview.entry_index.is_some_and(|i| preview.entries[i].track_root);
    let callback = preview.actor_root && track_root;
    if quaternion_poses() {
        let quaternion = quaternion_rows(clip, frame, usize::MAX).and_then(|(rows, flags)| {
            let pose = tf_core::pose::compose_pose_quaternion(&preview.parents, &flags, &rows, callback)?;
            Ok((rows, pose))
        });
        match quaternion {
            Ok((rows, composed)) => {
                if preview.actor_root {
                    preview.current_root = Some(tf_core::root_motion::RootSample {
                        animation_id: preview.entry_index.map_or(-1, |i| i as i32),
                        frame,
                        translation: Vec3::new(rows[0][0], rows[0][1], rows[0][2]),
                        track_root,
                    });
                    preview.incoming_root = None;
                    preview.root_weight = 0.0;
                }
                preview.root_callback_applied = callback;
                finish_clip_pose(preview, clip.original_frame_count, clip.first_frame, frame, completed, composed);
            }
            Err(error) => {
                preview.animation_error = Some(error);
                preview.playing = false;
            }
        }
        return;
    }
    let pose = match clip.sample_source_frame(frame) {
        Ok(pose) => pose,
        Err(e) => {
            preview.animation_error = Some(e);
            preview.playing = false;
            return;
        }
    };
    if preview.actor_root {
        let count = preview.bones.min(pose.len()).min(clip.node_flags.len());
        if let Ok(rows) = tf_core::blend::initialize(&pose[..count], &clip.node_flags[..count]) {
            preview.current_root = Some(tf_core::root_motion::RootSample {
                animation_id: preview.entry_index.map_or(-1, |i| i as i32),
                frame,
                translation: Vec3::new(rows[0][0], rows[0][1], rows[0][2]),
                track_root,
            });
            preview.incoming_root = None;
            preview.root_weight = 0.0;
        }
    }
    preview.root_callback_applied = callback;
    let composed = match tf_core::pose::compose_pose_with_root_callback(
        &preview.bind_raw,
        &preview.record_raw,
        &preview.parents,
        &clip.node_flags,
        &pose,
        callback,
    ) {
        Ok(pose) => pose,
        Err(error) => {
            preview.animation_error = Some(error);
            preview.playing = false;
            return;
        }
    };
    finish_clip_pose(preview, clip.original_frame_count, clip.first_frame, frame, completed, composed);
}

/// The direct path's common tail: pose, progress, layer windows, completion, events.
fn finish_clip_pose(preview: &mut Preview, original_frames: usize, first_frame: u16, frame: f32, completed: bool, composed: tf_core::pose::Pose) {
    let ratio = (frame + 1.0) / (original_frames as f32 + f32::from(first_frame));
    preview.pose_world = composed.world;
    preview.pose_twisted = false;
    preview.root_offset_applied = false;
    preview.pose_nodes = composed.processed_nodes;
    if let Some(index) = preview.entry_index {
        let windows = preview.entries[index].layers.clone();
        for window in windows {
            preview.layer_mask = window.apply(ratio, preview.layer_mask);
        }
    }
    preview.clip_frame = frame;
    preview.frame_ratio = ratio;
    preview.completed = completed;
    update_events(preview);
}

/// Preserve native shear in the render transform, after Bevy's TRS propagation.
pub fn publish_affine(
    preview: Res<Preview>,
    alpha: Res<super::tick::RenderAlpha>,
    mut globals: Query<&mut GlobalTransform>,
    mut visibility: Query<&mut Visibility>,
) {
    publish_model(&preview, alpha.value, &mut globals, &mut visibility);
}

/// FixedFirst: every model's pose before the tick (player, attachments, lab NPC, AI actors).
pub fn snapshot_poses(
    mut preview: ResMut<Preview>,
    mut attachments: ResMut<super::attachments::Attachments>,
    mut npc: ResMut<super::npc::Npc>,
    mut ai: ResMut<super::actors::AiActors>,
) {
    let snap = |p: &mut Preview| p.pose_prev.clone_from(&p.pose_world);
    snap(&mut preview);
    for part in &mut attachments.parts {
        snap(&mut part.preview);
    }
    snap(&mut npc.preview);
    for a in &mut ai.actors {
        snap(&mut a.preview);
        for part in &mut a.attachments.parts {
            snap(&mut part.preview);
        }
    }
}

/// Write a model's joint and draw transforms (full affine) and its layer visibility.
pub fn publish_model(preview: &Preview, alpha: f32, globals: &mut Query<&mut GlobalTransform>, visibility: &mut Query<&mut Visibility>) {
    let Some(root) = preview.root else {
        return;
    };
    let Ok(root_transform) = globals.get(root).copied() else {
        return;
    };
    let root_matrix = root_transform.to_matrix();
    // Drawn pose: between the previous and the latest tick (tick.rs); the latest when the bone count
    // changed (model switch) or interpolation is off.
    let blended: Vec<Mat4>;
    let pose = if alpha < 1.0 && preview.pose_prev.len() == preview.pose_world.len() {
        blended = preview.pose_prev.iter().zip(&preview.pose_world).map(|(p, c)| super::tick::blend_matrix(p, c, alpha)).collect();
        &blended
    } else {
        &preview.pose_world
    };
    for (entity, matrix) in preview.joints.iter().zip(pose) {
        if let Ok(mut global) = globals.get_mut(*entity) {
            *global = GlobalTransform::from(root_matrix * *matrix);
        }
    }
    for (entity, bone, layer) in &preview.draws {
        if let Ok(mut global) = globals.get_mut(*entity) {
            *global = GlobalTransform::from(root_matrix * bone.map(|b| pose[b]).unwrap_or(Mat4::IDENTITY));
        }
        if let Ok(mut visible) = visibility.get_mut(*entity) {
            // Native final mask (0x538ad1): (temporary | on) & !off; renderer 0x538f10 draws layer
            // 0 when the result is zero.
            let mask = if preview.inspect_all_layers {
                u16::MAX
            } else {
                let m = (preview.layer_mask | preview.on_mask) & !preview.off_mask;
                if m == 0 { 1 } else { m }
            };
            *visible = if *layer < 16 && mask & (1 << layer) == 0 { Visibility::Hidden } else { Visibility::Inherited };
        }
    }
}

fn bone_key(name: &str) -> String {
    name.rsplit(':').next().unwrap_or(name).to_ascii_lowercase()
}

/// EXTENSION: give the character every logical POI its own model lacks but the donor model has. The donor POI rides
/// on the character's bone of the same name (namespace stripped); when the character has no such bone, the donor
/// chain is walked up (folding each bind-local matrix into the locator) to the first bone it does have, else the
/// locator becomes a model-space POI. Returns (logical id, carrying bone or "model").
pub fn borrow_pois(
    names: &[&str],
    donor_bones: &[(&str, Option<usize>, [f32; 16])],
    donor_pois: &[tf_formats::nu20::Poi],
    donor_map: &[Option<usize>],
    pois: &mut Vec<tf_formats::nu20::Poi>,
    poi_map: &mut Vec<Option<usize>>,
) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    for (logical, d) in donor_map.iter().enumerate() {
        let Some(poi) = d.and_then(|i| donor_pois.get(i)) else { continue };
        if poi_map.get(logical).copied().flatten().is_some() {
            continue;
        }
        let mut local = Mat4::from_cols_array(&poi.local);
        let mut bone = poi.bone;
        let target = loop {
            let Some(b) = bone else { break None };
            let Some((name, parent, bind)) = donor_bones.get(b) else { break None };
            if let Some(i) = names.iter().position(|n| bone_key(n) == bone_key(name)) {
                break Some(i);
            }
            local = Mat4::from_cols_array(bind) * local;
            bone = *parent;
        };
        if poi_map.len() <= logical {
            poi_map.resize(logical + 1, None);
        }
        poi_map[logical] = Some(pois.len());
        pois.push(tf_formats::nu20::Poi { local: local.to_cols_array(), bone: target });
        out.push((logical, target.map_or("model".to_string(), |i| names[i].to_string())));
    }
    out
}

#[cfg(test)]
mod borrow_tests {
    use super::*;
    use tf_formats::nu20::Poi;

    #[test]
    fn donor_pois_fill_only_missing_ids() {
        let t = |x: f32| Mat4::from_translation(Vec3::new(x, 0.0, 0.0)).to_cols_array();
        // Character: root, chest. Donor: root, spine (absent on the character), chest.
        let names = ["ratchet:root", "chest"];
        let donor = [("dac:root", None, t(0.0)), ("spine", Some(0), t(2.0)), ("CHEST", Some(1), t(1.0))];
        let donor_pois = vec![Poi { local: t(0.5), bone: Some(2) }, Poi { local: t(0.25), bone: Some(1) }, Poi { local: t(9.0), bone: None }];
        let donor_map = [Some(0), Some(0), Some(1), Some(2)];
        let mut pois = vec![Poi { local: t(7.0), bone: Some(1) }];
        let mut map = vec![Some(0)];
        let got = borrow_pois(&names, &donor, &donor_pois, &donor_map, &mut pois, &mut map);
        assert_eq!(got, vec![(1, "chest".into()), (2, "ratchet:root".into()), (3, "model".into())]);
        // Logical 0 kept the character's own locator.
        assert_eq!(map[0], Some(0));
        assert_eq!(pois[0].local[12], 7.0);
        // Logical 2 rode on the absent spine: folded into the root (2 + 0.25).
        let p2 = &pois[map[2].unwrap()];
        assert_eq!((p2.bone, p2.local[12]), (Some(0), 2.25));
        assert_eq!(pois[map[3].unwrap()].bone, None);
    }
}
