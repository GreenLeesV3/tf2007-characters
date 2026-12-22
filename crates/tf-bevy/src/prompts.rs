//! Tutorial prompts host (tf_core::prompts; research hud.md 3.8): feeds the prompt system from the player,
//! lock, props, AI and pad each tick, and draws the pickup world icon (the `stuff\things` objects
//! BUTTON_backDrop + BUTTON_360_B / BUTTON_PC_PICKUP, camera facing). hud.rs draws the hint pages.
//!
//! Mission-driven parts stay an API (`Prompts::mode`, `Prompts::show`): the mode mask bits 2 / 4 and the
//! pickup / throw lesson text 0x518e30 belong to mission scripts (LEVEL-1, out of scope). `TF_PROMPT_MODE`
//! sets the mask for a LAB check.
use super::actor::{Control, Special};
use super::character::Source;
use crate::native_material::NativeMaterial;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use tf_core::prompts::{self, PickupSample, PromptInput, Prompts, LockSample};

type Parts = Vec<(Handle<Mesh>, Handle<NativeMaterial>)>;

#[derive(Resource)]
pub struct PromptHost {
    pub prompts: Prompts,
    pub input: PromptInput,
    /// Backdrop, pad button, keyboard button roots with their material copies and base opacities.
    drawn: Option<[(Entity, Vec<(Handle<NativeMaterial>, f32)>); 3]>,
    pub error: Option<String>,
    /// Icon drawn this frame: (position, alpha, pad button).
    pub icon: Option<(Vec3, f32, bool)>,
    /// Icon roots placed this frame (render translation, alpha) for the state dump.
    placed: Vec<(Vec3, f32, Quat)>,
}

impl Default for PromptHost {
    fn default() -> Self {
        let mut prompts = Prompts::default();
        prompts.mode = std::env::var("TF_PROMPT_MODE").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
        Self { prompts, input: PromptInput::default(), drawn: None, error: None, icon: None, placed: Vec::new() }
    }
}

impl PromptHost {
    pub fn dump(&self) -> serde_json::Value {
        let p = &self.prompts;
        serde_json::json!({
            "mode": p.mode,
            "learned": {"target": p.learned & prompts::learned::TARGET != 0, "nitro": p.learned & prompts::learned::NITRO != 0, "block": p.learned & prompts::learned::BLOCK != 0},
            "markers": p.markers.iter().map(|m| serde_json::json!({"kind": format!("{:?}", m.kind), "key": m.key, "pos": [m.pos.x, m.pos.y, m.pos.z], "age": m.age, "alpha": m.alpha})).collect::<Vec<_>>(),
            "pages": prompts::Hint::ALL.iter().map(|h| serde_json::json!({"hint": format!("{h:?}"), "state": format!("{:?}", p.pages[*h as usize].state), "alpha": p.pages[*h as usize].alpha(), "opened": p.opened[*h as usize]})).collect::<Vec<_>>(),
            "target_hold": p.target_hold,
            "pickups": p.pickups,
            "icon": self.icon.map(|(at, a, pad)| serde_json::json!({"pos": [at.x, at.y, at.z], "alpha": a, "pad": pad})),
            "placed": self.placed.iter().map(|(t, a, r)| serde_json::json!({"at": [t.x, t.y, t.z], "alpha": a, "rotation": [r.x, r.y, r.z, r.w]})).collect::<Vec<_>>(),
            "built": self.drawn.is_some(),
            "error": self.error,
        })
    }
}

/// FixedUpdate, after every actor's tick.
pub fn tick(time: Res<Time>, mut host: ResMut<PromptHost>, control: Res<Control>, props: Res<super::props::Props>, ai: Res<super::actors::AiActors>, hud: Res<super::hud::Hud>) {
    let dt = time.delta_secs();
    let vehicle = control.car.is_some() || control.flight.is_some();
    let ground = control.ground_vehicle_form();
    let pickup = control.pickup_candidate.and_then(|(i, _)| {
        let p = props.props.get(i)?;
        // Matrix translation + bounds height x scale + 1 (0x518fa0); the lab prop position is the body centre, so
        // the bounds top is centre + half the size [INFERRED].
        Some(PickupSample { key: i as u64 + 1, pos: p.position + Vec3::Y * (p.ty.size.y * 0.5 + 1.0), qualifies: true })
    });
    let sonic = ai.actors.iter().any(|a| matches!(&a.control.special, Some(Special::Sonic(s)) if s.sub == 4))
        || matches!(&control.special, Some(Special::Sonic(s)) if s.sub == 4);
    let input = PromptInput {
        player: control.enabled && !control.ai,
        suppressed: !hud.visible,
        vehicle,
        ground_vehicle: ground,
        nitro_pressed: ground && control.car.as_ref().is_some_and(|c| c.input.flags & tf_core::car::input_flags::BOOST != 0),
        hud_normal: true,
        lock: control.lock_record.map(|(entity, pos)| LockSample { key: u64::from(entity) + 1, pos, valid: true }),
        latched: control.lock_latched,
        pickup,
        carrying: control.prop_link.map(|(i, ..)| i as u64 + 1),
        sonic_charging: sonic,
        player_blocking: matches!(control.phase.as_str(), "block" | "counter"),
    };
    host.prompts.tick(&input, dt);
    host.input = input;
}

fn resolve(
    things: &[u8],
    name: &str,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<NativeMaterial>,
    images: &mut Assets<Image>,
    device: &crate::TextureFormats,
) -> Result<Parts, String> {
    match tf_formats::nu20::scene::object(things, name)? {
        Some(mut object) => {
            // The icon quads carry V in [-1, 0] (the native sampler wraps); the lab's samplers clamp, so shift
            // each mesh's V by a whole number into [0, 1] (the same texels under WRAP).
            for m in &mut object.meshes {
                let lift = m.uvs.iter().map(|uv| uv[1]).fold(f32::INFINITY, f32::min).min(0.0).floor();
                for uv in &mut m.uvs {
                    uv[1] -= lift;
                }
            }
            super::dress::build_parts(&object, meshes, materials, images, device)
        }
        None => Err(format!("{name} not in {}", tf_source::scenes::THINGS_SCENE)),
    }
}

/// FixedUpdate after `tick`: the pickup world icon (0x518b80 kind 1 -> 0x4777d0).
#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut commands: Commands,
    source: Res<Source>,
    mut host: ResMut<PromptHost>,
    pad: Res<super::pad::Pad>,
    control: Res<Control>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut native_materials: ResMut<Assets<NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<crate::TextureFormats>,
    mut roots: Query<(&mut Transform, &mut Visibility), Without<super::LabCamera>>,
    cameras: Query<&Transform, With<super::LabCamera>>,
) {
    let host = &mut *host;
    let suppressed = !host.input.player || host.input.suppressed;
    let icon = if suppressed { None } else { host.prompts.pickup_icon() };
    // Pad device 0..3 -> BUTTON_360_B, else BUTTON_PC_PICKUP (0x65ccf0).
    let pad_button = pad.present && !pad.kbm;
    host.icon = icon.map(|(at, a)| (at, a, pad_button));
    if host.drawn.is_none() && host.error.is_none() {
        if icon.is_none() {
            return;
        }
        let built = source.0.read(tf_source::scenes::THINGS_SCENE).map_err(|e| e.to_string()).and_then(|t| {
            let mut out = Vec::new();
            for name in [prompts::ICON_BACKDROP, prompts::ICON_PAD, prompts::ICON_KEYBOARD] {
                out.push(resolve(&t, name, &mut meshes, &mut native_materials, &mut images, &device)?);
            }
            Ok(out)
        });
        match built {
            Ok(parts) => {
                let mut drawn = Vec::new();
                for (name, list) in [prompts::ICON_BACKDROP, prompts::ICON_PAD, prompts::ICON_KEYBOARD].iter().zip(parts) {
                    let root = commands.spawn((Name::new(format!("prompt {name}")), Transform::IDENTITY, Visibility::Hidden)).id();
                    let mut mats = Vec::new();
                    for (mesh, material) in list {
                        let Some(m) = native_materials.get(&material).cloned() else { continue };
                        let base = m.params.opacities.x;
                        let h = native_materials.add(m);
                        mats.push((h.clone(), base));
                        let part = commands.spawn((Mesh3d(mesh), MeshMaterial3d(h), NotShadowCaster)).id();
                        commands.entity(root).add_child(part);
                    }
                    drawn.push((root, mats));
                }
                host.drawn = drawn.try_into().ok();
            }
            Err(e) => {
                eprintln!("prompt icon models: {e}");
                host.error = Some(e);
            }
        }
        return;
    }
    host.placed.clear();
    let Some(drawn) = host.drawn.as_ref() else { return };
    let mut placed = Vec::new();
    let facing = cameras.single().map_or(Quat::IDENTITY, |c| c.rotation);
    let scale = if control.scale_factor() > 0.0 { control.scale_factor() } else { 1.0 };
    for (k, (root, mats)) in drawn.iter().enumerate() {
        let alpha = match (k, icon) {
            (0, Some((_, a))) => a * prompts::ICON_BACKDROP_ALPHA,
            (1, Some((_, a))) if pad_button => a,
            (2, Some((_, a))) if !pad_button => a,
            _ => 0.0,
        };
        if let Ok((mut t, mut vis)) = roots.get_mut(*root) {
            if let Some((at, _)) = icon {
                // Camera facing at the marker; size argument 0.5 taken as the scale [INFERRED]; the backdrop a
                // hair behind the button (draw order backdrop first).
                let back = facing * Vec3::Z * if k == 0 { 0.01 } else { 0.0 };
                // Lab render scale (sim positions x Control::scale_factor, as props.rs places its markers).
                *t = Transform { translation: (at - back) * scale, rotation: facing, scale: Vec3::splat(prompts::ICON_SIZE * scale) };
            }
            placed.push((t.translation, alpha, t.rotation));
            let want = if alpha > 0.0 { Visibility::Visible } else { Visibility::Hidden };
            if *vis != want {
                *vis = want;
            }
        }
        for (h, base) in mats {
            if let Some(mut m) = native_materials.get_mut(h) {
                m.params.opacities.x = base * alpha;
            }
        }
    }
    host.placed = placed;
}
