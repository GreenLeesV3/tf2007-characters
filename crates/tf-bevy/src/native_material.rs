//! Bevy material implementing the native uber-shader subset characters use (normal map,
//! three-light Phong/Lambert, reflectivity map, Fresnel, cube environment, layer-1
//! multiply, vertex colour x2 as the compiled in-game shaders do). Refraction (feature bit 10) and the other rare
//! stages fall back to this path and are counted by the caller. The light rig comes from the
//! level's .rtl records (tf_core::light_rig) gathered at the player's position.
use bevy::asset::embedded_asset;
use bevy::pbr::{Material, MaterialPlugin};
use bevy::prelude::*;
use bevy::mesh::MeshVertexBufferLayoutRef;
use bevy::pbr::{MaterialPipeline, MaterialPipelineKey};
use bevy::render::render_resource::{
    AsBindGroup, BlendComponent, BlendFactor, BlendOperation, BlendState, Face, RenderPipelineDescriptor, ShaderType,
    SpecializedMeshPipelineError,
};
use bevy::shader::ShaderRef;

#[derive(Clone, Copy, Debug, Default, PartialEq, ShaderType)]
pub struct NativeParams {
    pub flags: Vec4,
    pub flags2: Vec4,
    pub layer0_diffuse: Vec4,
    pub layer1_diffuse: Vec4,
    pub opacities: Vec4,
    pub specular_params: Vec4,
    pub envmap_params: Vec4,
    pub surface: Vec4,
    pub specular_color: Vec4,
    pub ambient: Vec4,
    pub glow: Vec4,
    pub scene_ambient: Vec4,
    pub light_dir: [Vec4; 3],
    pub light_color: [Vec4; 3],
}

/// Pipeline key: the native culling code (material render flags (F >> 12) & 3, consumed at
/// 0x558b8b): 0 culls the native back faces (CCW with the reflection global clear), 1 the
/// opposite, 2 none (two-sided), 3 keeps the prior state (treated as 0 here).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct NativeMaterialKey {
    pub cull: u8,
    /// Native particle blend code when it needs its own blend state (3 = subtractive), else 0.
    pub blend: u8,
}

impl From<&NativeMaterial> for NativeMaterialKey {
    fn from(m: &NativeMaterial) -> Self {
        Self { cull: m.cull, blend: m.native_blend }
    }
}

#[derive(Asset, TypePath, AsBindGroup, Clone, Debug)]
#[bind_group_data(NativeMaterialKey)]
pub struct NativeMaterial {
    #[uniform(0)]
    pub params: NativeParams,
    #[texture(1)]
    #[sampler(2)]
    pub base: Option<Handle<Image>>,
    #[texture(3)]
    #[sampler(4)]
    pub layer1: Option<Handle<Image>>,
    #[texture(5)]
    #[sampler(6)]
    pub specular: Option<Handle<Image>>,
    #[texture(7)]
    #[sampler(8)]
    pub normal: Option<Handle<Image>>,
    #[texture(9, dimension = "cube")]
    #[sampler(10)]
    pub env: Option<Handle<Image>>,
    pub alpha_mode: AlphaMode,
    /// Native culling code (see NativeMaterialKey). Lab meshes keep the native front faces front
    /// (the Z mirror is compensated by flipping triangle winding at load).
    pub cull: u8,
    /// Particle blend 3 "Subtractive" (particles.md 5.3): D3D REVSUBTRACT, src ZERO, dest INVSRCALPHA, i.e.
    /// dest x (1 - src alpha), darkening by alpha (REND-4). 0 = the alpha mode's own blend.
    pub native_blend: u8,
}

impl Material for NativeMaterial {
    fn fragment_shader() -> ShaderRef {
        "embedded://tf_bevy/native_material.wgsl".into()
    }
    fn alpha_mode(&self) -> AlphaMode {
        self.alpha_mode
    }
    fn specialize(
        _pipeline: &MaterialPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        _layout: &MeshVertexBufferLayoutRef,
        key: MaterialPipelineKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        descriptor.primitive.cull_mode = match key.bind_group_data.cull {
            2 => None,
            1 => Some(Face::Front),
            _ => Some(Face::Back),
        };
        if key.bind_group_data.blend == 3 {
            let subtract = BlendComponent {
                src_factor: BlendFactor::Zero,
                dst_factor: BlendFactor::OneMinusSrcAlpha,
                operation: BlendOperation::ReverseSubtract,
            };
            if let Some(fragment) = descriptor.fragment.as_mut() {
                for target in fragment.targets.iter_mut().flatten() {
                    target.blend = Some(BlendState { color: subtract, alpha: subtract });
                }
            }
        }
        Ok(())
    }
}

pub struct NativeMaterialPlugin;
impl Plugin for NativeMaterialPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "native_material.wgsl");
        app.add_plugins(MaterialPlugin::<NativeMaterial>::default())
            .add_systems(Update, update_rig);
    }
}

/// The shader's light constants (sceneAmbientColor c28, lightColor0..2 c29..c31, lightPosition0..2 c32..c34),
/// lab frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LabRig {
    pub scene_ambient: Vec4,
    pub light_dir: [Vec4; 3],
    pub light_color: [Vec4; 3],
}

/// The level's light records and where they came from (init_lights).
struct LevelLights {
    path: String,
    lights: Vec<tf_formats::rtl::Light>,
}

static LIGHTS: std::sync::OnceLock<LevelLights> = std::sync::OnceLock::new();
static RIG: std::sync::RwLock<Option<LabRig>> = std::sync::RwLock::new(None);

/// LAB: without TF_LEVEL the lab origin stands at The Suburbs' live start (capsule centre, native frame).
const LAB_ANCHOR: Vec3 = Vec3::new(245.9, 19.766_575, 238.8);

/// The player's capsule centre (A+0x920, what 0x405af0 searches from) in the native frame. Control.position is
/// the lab foot point (level.rs spawn_foot: centre 2.30375 above, z mirrored).
fn native_centre(foot: Vec3) -> Vec3 {
    let centre = Vec3::new(foot.x, foot.y + 2.30375, -foot.z);
    if crate::level::active().is_some_and(|l| !l.host) { centre } else { LAB_ANCHOR + centre - Vec3::Y * 2.30375 }
}

/// Loads `levels\<level>\<scene>_360.rtl` (the variant the PC build loads, live) for TF_LEVEL, else The Suburbs
/// (demotranquility). Errors are fatal: a level without its lights must not fall back silently.
pub fn init_lights(source: &tf_source::GameSource) -> anyhow::Result<()> {
    let level = crate::level::requested().unwrap_or_else(|| "demotranquility".into()).to_ascii_lowercase();
    let prefix = format!("levels\\{level}\\");
    let mut paths: Vec<&str> = source
        .unique_entries()
        .map(|e| e.entry.path.as_str())
        .filter(|p| {
            let p = p.to_ascii_lowercase();
            p.starts_with(&prefix) && p.ends_with("_360.rtl") && !p.contains("_fre") && !p[prefix.len()..].contains('\\')
        })
        .collect();
    paths.sort();
    let path = paths.first().ok_or_else(|| anyhow::anyhow!("{level}: no *_360.rtl light file"))?.to_string();
    let rtl = tf_formats::rtl::parse(&source.read(&path)?).map_err(anyhow::Error::msg)?;
    println!("LIGHTS {path}: {} records (version {})", rtl.lights.len(), rtl.version);
    LIGHTS.set(LevelLights { path, lights: rtl.lights }).map_err(|_| anyhow::anyhow!("lights loaded twice"))?;
    let rig = rig_at(native_centre(Vec3::ZERO));
    *RIG.write().unwrap() = Some(rig);
    Ok(())
}

/// tf_core::light_rig at a native point, as the shader receives it (x 0.5) in the lab frame.
fn rig_at(native: Vec3) -> LabRig {
    let lights = LIGHTS.get().map_or(&[][..], |l| &l.lights[..]);
    let rig = tf_core::light_rig::gather(lights, native.to_array());
    let (ambient, colours) = rig.uploaded();
    let lab = |d: [f32; 3]| {
        let v = Vec3::new(d[0], d[1], -d[2]);
        if v == Vec3::ZERO { Vec4::new(0.0, 1.0, 0.0, 1.0) } else { v.normalize().extend(1.0) }
    };
    LabRig {
        scene_ambient: Vec3::from_array(ambient).extend(1.0),
        light_dir: rig.directions.map(lab),
        light_color: colours.map(|c| Vec3::from_array(c).extend(1.0)),
    }
}

/// The level file the rig comes from (dumps).
pub fn lights_path() -> Option<&'static str> {
    LIGHTS.get().map(|l| l.path.as_str())
}

/// Writes the current rig into a material's uniform block (every native material at creation).
pub fn apply_rig(params: &mut NativeParams) {
    let rig = RIG.read().unwrap().unwrap_or_else(|| rig_at(LAB_ANCHOR));
    params.scene_ambient = rig.scene_ambient;
    params.light_dir = rig.light_dir;
    params.light_color = rig.light_color;
}

/// The current rig (state dumps).
pub fn current_rig() -> Option<LabRig> {
    *RIG.read().unwrap()
}

/// Re-gathers the rig at the player's position every frame (0x405af0 per actor draw) and pushes a changed rig
/// into every native material; then each AI actor's own model materials get the rig gathered at that actor's
/// centre (REND-1: the game gathers each actor's own), and so do its attachments and its shield egg, drawn as part
/// of that actor (0x405af0 runs per actor draw, the parts and the egg are drawn under it). World-space effects keep
/// the player's rig [LAB: the scene rig 0x4a3980 at the camera is not ported].
fn update_rig(control: Res<crate::actor::Control>, ai: Res<crate::actors::AiActors>, mut materials: ResMut<Assets<NativeMaterial>>) {
    if LIGHTS.get().is_none() {
        return;
    }
    let rig = rig_at(native_centre(control.position));
    let differs = |old: &LabRig, new: &LabRig| {
        let d = |a: Vec4, b: Vec4| (a - b).abs().max_element();
        d(old.scene_ambient, new.scene_ambient) > 1e-5
            || (0..3).any(|k| d(old.light_dir[k], new.light_dir[k]) > 1e-5 || d(old.light_color[k], new.light_color[k]) > 1e-5)
    };
    let changed = RIG.read().unwrap().is_none_or(|old| differs(&old, &rig));
    if changed {
        *RIG.write().unwrap() = Some(rig);
        for (_, m) in materials.iter_mut() {
            apply_rig(&mut m.params);
        }
    }
    for actor in &ai.actors {
        let own = rig_at(native_centre(actor.control.position));
        let parts = actor.attachments.parts.iter().flat_map(|p| p.preview.material_handles().iter());
        for handle in actor.preview.material_handles().iter().chain(parts).chain(actor.control.shield_drawn.material_handles()) {
            let Some(m) = materials.get(handle) else { continue };
            let current = LabRig { scene_ambient: m.params.scene_ambient, light_dir: m.params.light_dir, light_color: m.params.light_color };
            if changed || differs(&current, &own) {
                if let Some(mut m) = materials.get_mut(handle) {
                    m.params.scene_ambient = own.scene_ambient;
                    m.params.light_dir = own.light_dir;
                    m.params.light_color = own.light_color;
                }
            }
        }
    }
}

/// Uniform block for one native material. `has_*` say which texture handles exist.
pub fn params(m: &tf_formats::nu20::Material, has: [bool; 5]) -> NativeParams {
    let s = &m.shading;
    let bit = |b: u32| if s.features & (1 << b) != 0 { 1.0 } else { 0.0 };
    let on = |v: bool| if v { 1.0 } else { 0.0 };
    let [base, layer1, specular, normal, env] = has;
    let mut p = NativeParams {
        flags: Vec4::new(on(base), on(layer1 && bit(6) > 0.0 && s.layer1_op == 4), on(specular), on(normal && bit(0) > 0.0)),
        flags2: Vec4::new(on(env && bit(5) > 0.0), bit(3), bit(2), bit(12)),
        layer0_diffuse: Vec4::from_array(if base { [1.0, 1.0, 1.0, s.layer0_diffuse[3]] } else { s.layer0_diffuse }),
        layer1_diffuse: Vec4::from_array(s.layer1_diffuse),
        opacities: Vec4::from_array(s.opacities),
        specular_params: Vec4::new(s.specular_power, s.specular_intensity, s.fresnel_min, s.fresnel_exponent),
        envmap_params: Vec4::new(s.env_diffuse_weight, s.env_intensity, s.env_hdr_weight, 0.0),
        // Native bitangent = flip * cross(T, N); the lab mirrors Z, which flips handedness.
        surface: Vec4::new(s.bump_scale, if s.bitangent_flip { -1.0 } else { 1.0 }, -1.0, 0.0),
        specular_color: Vec4::from_array(s.specular_color),
        ambient: Vec4::from_array(s.ambient),
        glow: Vec4::from_array(s.glow),
        ..default()
    };
    apply_rig(&mut p);
    p
}
