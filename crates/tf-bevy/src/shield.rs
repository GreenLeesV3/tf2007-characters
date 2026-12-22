//! Block shield draw (research shield.md 4): the `redEggShield` / `blueEggShield` scene objects from
//! `stuff\things`, placed by tf_core::shield::robot_matrix on the posed `waist` joint, drawn with
//! the native additive material and the opacity as the global alpha. One shield per actor (the AI
//! pipeline swaps Control / Preview, so each actor keeps its own entity and material copies).
use super::actor::Control;
use super::character::{Preview, Source};
use crate::native_material::NativeMaterial;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use tf_core::shield::Frame;

/// Shared egg meshes and materials ([Autobot blue, Decepticon red]), resolved once.
#[derive(Resource, Default)]
pub struct ShieldAssets {
    parts: Option<[Vec<(Handle<Mesh>, Handle<NativeMaterial>)>; 2]>,
    pub error: Option<String>,
}

/// One actor's drawn shield: the root entity and its per-actor material copies with their base
/// opacity.
#[derive(Debug, Clone, Default)]
pub struct Drawn {
    pub root: Option<Entity>,
    pub decepticon: bool,
    materials: Vec<(Handle<NativeMaterial>, f32)>,
}

impl Drawn {
    /// The egg's own material copies (the light rig of the owning actor goes into them, REND-1).
    pub fn material_handles(&self) -> impl Iterator<Item = &Handle<NativeMaterial>> {
        self.materials.iter().map(|(h, _)| h)
    }
}

fn mirror() -> Mat4 {
    Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0))
}

/// Native model of an egg: `NAME_NG` first, then `NAME` (0x5867c0 -> 0x584df0), in `stuff\things`.
fn resolve(
    things: &[u8],
    name: &str,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<NativeMaterial>,
    images: &mut Assets<Image>,
    device: &crate::TextureFormats,
) -> Result<Vec<(Handle<Mesh>, Handle<NativeMaterial>)>, String> {
    for n in [format!("{name}_NG"), name.to_string()] {
        if let Some(object) = tf_formats::nu20::scene::object(things, &n)? {
            return super::dress::build_parts(&object, meshes, materials, images, device);
        }
    }
    Err(format!("{name} not in {}", tf_source::scenes::THINGS_SCENE))
}

pub fn update(
    mut commands: Commands,
    mut control: ResMut<Control>,
    preview: Res<Preview>,
    source: Res<Source>,
    mut assets: ResMut<ShieldAssets>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut native_materials: ResMut<Assets<NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<crate::TextureFormats>,
    mut roots: Query<(&mut Transform, &mut Visibility)>,
) {
    if assets.parts.is_none() && assets.error.is_none() {
        let things = source.0.read(tf_source::scenes::THINGS_SCENE).map_err(|e| e.to_string());
        let built = things.and_then(|t| {
            let blue = resolve(&t, "blueEggShield", &mut meshes, &mut native_materials, &mut images, &device)?;
            let red = resolve(&t, "redEggShield", &mut meshes, &mut native_materials, &mut images, &device)?;
            Ok([blue, red])
        });
        match built {
            Ok(p) => assets.parts = Some(p),
            Err(e) => assets.error = Some(e),
        }
    }
    let Some(parts) = assets.parts.as_ref() else { return };
    // Gates (0x465690): opacity > 0.01, no transform in progress (`A+0x628 & 0x1c0`); robot form, or a ground
    // vehicle form (placement 0x44ca60 on the physics box; air forms never get the bit, 0x438753).
    let robot_form = !matches!(control.phase.as_str(), "vehicle" | "to_vehicle" | "to_robot" | "vehicle_land" | "inspection");
    let ground_vehicle = control.flight.is_none() && control.car.is_some() && matches!(control.phase.as_str(), "vehicle" | "vehicle_land");
    let mut shown = control.enabled && (robot_form || ground_vehicle) && control.shield.visible();
    let mut frame = None;
    if shown && ground_vehicle {
        if let Some(sim) = control.car.as_ref() {
            let r = &sim.car.root;
            let body = Frame { rows: [Vec3::new(r[0], r[1], r[2]), Vec3::new(r[4], r[5], r[6]), Vec3::new(r[8], r[9], r[10])], t: Vec3::new(r[12], r[13], r[14]) };
            frame = Some(tf_core::shield::vehicle_matrix(Vec3::from_array(sim.car.half_extents), &body));
            control.shield_stats.vehicle_drawn += 1;
        }
    } else if shown {
        match (preview.waist.and_then(|i| preview.pose_world.get(i)), control.mover.as_ref()) {
            (Some(pose), Some(m)) => {
                let f = mirror();
                let bone = Frame::from_mat4(&(f * *pose * f));
                let lab = Mat4::from_scale_rotation_translation(Vec3::splat(control.actor_scale), Quat::from_rotation_y(control.heading), control.position);
                let actor = Frame::from_mat4(&(f * lab * f));
                let r = m.profile.radius;
                let extent = Vec3::new(r, m.profile.half_segment + r, r);
                let g1 = tf_core::ai::g1_megatron(&control.character_name);
                frame = Some(tf_core::shield::robot_matrix(control.category, g1, &bone, &actor, extent));
            }
            (None, _) => {
                control.shield_stats.no_waist += 1;
                shown = false;
            }
            (_, None) => shown = false,
        }
    }
    let decepticon = control.side_decepticon;
    // Spawn (or respawn for a side change) the actor's shield entity with its own material copies.
    if control.shield_drawn.root.is_none() || control.shield_drawn.decepticon != decepticon {
        if let Some(old) = control.shield_drawn.root.take() {
            commands.entity(old).despawn();
        }
        let root = commands.spawn((Name::new("egg shield"), Transform::IDENTITY, Visibility::Hidden)).id();
        let mut copies = Vec::new();
        for (mesh, material) in &parts[usize::from(decepticon)] {
            let Some(m) = native_materials.get(material).cloned() else { continue };
            let base = m.params.opacities.x;
            let h = native_materials.add(m);
            copies.push((h.clone(), base));
            let part = commands.spawn((Mesh3d(mesh.clone()), MeshMaterial3d(h), NotShadowCaster)).id();
            commands.entity(root).add_child(part);
        }
        control.shield_drawn = Drawn { root: Some(root), decepticon, materials: copies };
        return;
    }
    let Some(root) = control.shield_drawn.root else { return };
    let Ok((mut transform, mut visibility)) = roots.get_mut(root) else { return };
    match (shown, frame) {
        (true, Some(m)) => {
            // The draw caches the matrix at A+0xc0 (its translation A+0xf0 is the spray centre).
            control.shield_frame = Some(m);
            let f = mirror();
            let lab = f * m.to_mat4() * f;
            // The robot placement rides the lab's display lift and scale; the vehicle placement is the physics body's
            // own world matrix, drawn as is.
            let display = if ground_vehicle { lab } else { Mat4::from_translation(Vec3::Y * crate::lift()) * Mat4::from_scale(Vec3::splat(control.scale_factor())) * lab };
            *transform = Transform::from_matrix(display);
            *visibility = Visibility::Visible;
            let alpha = control.shield.alpha();
            for (h, base) in &control.shield_drawn.materials {
                if let Some(mut m) = native_materials.get_mut(h) {
                    m.params.opacities.x = base * alpha;
                }
            }
            let stats = &mut control.shield_stats;
            stats.drawn_frames += 1;
            stats.max_alpha = stats.max_alpha.max(alpha);
        }
        _ => *visibility = Visibility::Hidden,
    }
}
