//! HUD world bars (research hud-radar-nitro.md 3.2; tf_core::prompts bar maths): the camera-facing style 3
//! bar the game floats over an actor whose transform meter is active (caller 0x46e2c5).
//!
//! Native: while the HUD flag is set, an actor whose tolerance block passes 0x4023b0 and that is in ground
//! vehicle form (A+0x628 bit 18), or whose flag byte has bit 3, adds `0x4877f0(position, model height,
//! 1 - meter, 1, style 3, scale 1, sqrt)`. The flush draws a frame quad (health_outer, style autobot_blue2)
//! and a fill quad (health_inner, autobot_red) at 0.8 x height above the position, scaled 0.16 x the depth
//! correction, alpha from the distance fade.
//!
//! The meter itself is mission data (`#TransformBothWays=`, module +0x6c8; LEVEL rows, out of scope), so lab
//! AIs never activate it. `TF_TOLS_METER=<f>` gives every lab AI the meter mode (b |= 5) at fraction f [LAB].
use super::actor::Control;
use super::character::Source;
use bevy::image::{ImageSampler, ImageType};
use bevy::light::NotShadowCaster;
use bevy::math::Affine2;
use bevy::prelude::*;
use bevy::asset::RenderAssetUsages;
use tf_core::prompts as bars;

/// One bar's entities: frame quad, fill quad and their materials.
struct Slot {
    frame: Entity,
    fill: Entity,
    frame_mat: Handle<StandardMaterial>,
    fill_mat: Handle<StandardMaterial>,
}

#[derive(Resource, Default)]
pub struct WorldBars {
    /// health_outer / health_inner images (sRGB).
    images: Option<(Handle<Image>, Handle<Image>)>,
    quad: Option<Handle<Mesh>>,
    pub error: Option<String>,
    slots: Vec<Slot>,
    /// Bars drawn this frame for the state dump: (AI index, fraction, depth, alpha).
    pub drawn: Vec<(usize, f32, f32, f32)>,
}

impl WorldBars {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({
            "drawn": self.drawn.iter().map(|(i, f, d, a)| serde_json::json!({"ai": i, "fraction": f, "depth": d, "alpha": a})).collect::<Vec<_>>(),
            "error": self.error,
        })
    }
}

fn load(source: &Source, device: &crate::TextureFormats, images: &mut Assets<Image>, stem: &str) -> Result<Handle<Image>, String> {
    let path = format!(r"gui\gfx\{stem}_pc.dds");
    let bytes = source.0.read(&path).map_err(|e| format!("{path}: {e:#}"))?;
    let image = Image::from_buffer(
        &bytes,
        ImageType::Extension("dds"),
        device.0,
        true,
        ImageSampler::linear(),
        RenderAssetUsages::all(),
    )
    .map_err(|e| format!("{path}: {e}"))?;
    Ok(images.add(image))
}

fn bar_material(materials: &mut Assets<StandardMaterial>, image: Handle<Image>) -> Handle<StandardMaterial> {
    materials.add(StandardMaterial {
        base_color_texture: Some(image),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        double_sided: true,
        cull_mode: None,
        ..default()
    })
}

/// Update after the AI and HUD: gate, place and colour one bar per qualifying AI actor.
#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut commands: Commands,
    source: Res<Source>,
    mut bars_res: ResMut<WorldBars>,
    mut ai: ResMut<super::actors::AiActors>,
    hud: Res<super::hud::Hud>,
    control: Res<Control>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<crate::TextureFormats>,
    mut placed: Query<(&mut Transform, &mut Visibility), Without<super::LabCamera>>,
    cameras: Query<&Transform, With<super::LabCamera>>,
) {
    let wb = &mut *bars_res;
    wb.drawn.clear();
    if let Some(f) = std::env::var("TF_TOLS_METER").ok().and_then(|v| v.parse::<f32>().ok()) {
        for a in &mut ai.actors {
            if let Some((_, mind)) = a.brain.as_mut() {
                mind.tols.b |= 5;
                mind.tols.meter_num = f;
                mind.tols.meter_den = 1.0;
            }
        }
    }
    let scale = if control.scale_factor() > 0.0 { control.scale_factor() } else { 1.0 };
    let Ok(camera) = cameras.single() else { return };
    let cam_pos = camera.translation / scale;
    let cam_fwd = camera.rotation * Vec3::NEG_Z;
    let mut wanted: Vec<(usize, Vec3, f32)> = Vec::new();
    if hud.visible {
        for (i, a) in ai.actors.iter().enumerate() {
            let Some((_, mind)) = a.brain.as_ref() else { continue };
            let t = &mind.tols;
            let active = bars::meter_active(t.b, t.meter_num, t.meter_den);
            if !((active && a.control.ground_vehicle_form()) || t.b & 8 != 0) {
                continue;
            }
            // Height: the body's capsule height (lock.rs body_height) [INFERRED for the model record +0x1bc].
            let height = a.control.mover.map_or(4.0, |m| 2.0 * (m.profile.radius + m.profile.half_segment));
            let at = a.control.position + Vec3::Y * bars::BAR_HEIGHT_FACTOR * height;
            wanted.push((i, at, bars::meter_bar(t.meter())));
        }
    }
    if wanted.is_empty() && wb.slots.is_empty() {
        return;
    }
    if wb.images.is_none() && wb.error.is_none() {
        match load(&source, &device, &mut images, "health_outer").and_then(|o| Ok((o, load(&source, &device, &mut images, "health_inner")?))) {
            Ok(pair) => wb.images = Some(pair),
            Err(e) => {
                eprintln!("world bars: {e}");
                wb.error = Some(e);
            }
        }
        wb.quad = Some(meshes.add(Rectangle::new(1.0, 1.0)));
    }
    let (Some((outer, inner)), Some(quad)) = (wb.images.clone(), wb.quad.clone()) else { return };
    while wb.slots.len() < wanted.len() {
        let frame_mat = bar_material(&mut materials, outer.clone());
        let fill_mat = bar_material(&mut materials, inner.clone());
        let frame = commands.spawn((Name::new("world bar frame"), Mesh3d(quad.clone()), MeshMaterial3d(frame_mat.clone()), NotShadowCaster, Transform::IDENTITY, Visibility::Hidden)).id();
        let fill = commands.spawn((Name::new("world bar fill"), Mesh3d(quad.clone()), MeshMaterial3d(fill_mat.clone()), NotShadowCaster, Transform::IDENTITY, Visibility::Hidden)).id();
        wb.slots.push(Slot { frame, fill, frame_mat, fill_mat });
    }
    let srgba = |c: [f32; 4], a: f32| Color::srgba(c[0], c[1], c[2], c[3] * a);
    for (k, slot) in wb.slots.iter().enumerate() {
        let entry = wanted.get(k);
        let mut alpha = 0.0;
        if let Some(&(i, at, f)) = entry {
            let depth = (at - cam_pos).dot(cam_fwd);
            // Distance fade on 0..128, times the entry scale 1.0 (0x4868f0).
            alpha = bars::bar_fade(depth) / 128.0;
            let s = bars::BAR_SCALE * bars::bar_depth_scale(depth);
            let rot = camera.rotation;
            for (entity, rect) in [(slot.frame, bars::BAR_FRAME), (slot.fill, bars::bar_fill(f))] {
                if let Ok((mut t, _)) = placed.get_mut(entity) {
                    let centre = Vec3::new((rect[0] + rect[2]) * 0.5, (rect[1] + rect[3]) * 0.5, 0.0) * s;
                    // The fill a hair in front of the frame (frame drawn first).
                    let lift = if entity == slot.fill { 0.002 } else { 0.0 };
                    *t = Transform {
                        translation: (at + rot * centre) * scale + rot * Vec3::Z * lift * scale,
                        rotation: rot,
                        scale: Vec3::new((rect[2] - rect[0]).max(1e-4) * s * scale, (rect[3] - rect[1]) * s * scale, 1.0),
                    };
                }
            }
            if let Some(mut m) = materials.get_mut(&slot.fill_mat) {
                // The fill samples the inner image across its own span [INFERRED: u follows x].
                let [l, _, r, _] = bars::bar_fill(f);
                let (u0, u1) = ((l + 10.0) / 20.0, (r + 10.0) / 20.0);
                m.uv_transform = Affine2::from_scale_angle_translation(Vec2::new((u1 - u0).max(1e-4), 1.0), 0.0, Vec2::new(u0, 0.0));
                m.base_color = srgba(hud.red, alpha);
            }
            if let Some(mut m) = materials.get_mut(&slot.frame_mat) {
                m.base_color = srgba(hud.blue2, alpha);
            }
            wb.drawn.push((i, f, depth, alpha));
        }
        for entity in [slot.frame, slot.fill] {
            if let Ok((_, mut vis)) = placed.get_mut(entity) {
                let want = if entry.is_some() && alpha > 0.0 { Visibility::Visible } else { Visibility::Hidden };
                if *vis != want {
                    *vis = want;
                }
            }
        }
    }
}
