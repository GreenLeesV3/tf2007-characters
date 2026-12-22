//! Form-family inspection: robot, transition clips at both ends, and vehicle, all at
//! the robot's display scale so a wrong or broken transformation is visible. This is
//! an inspection scenario (direct selection/clip control), not a gameplay rehearsal.
use super::Harness;
use tf_bevy::Library;
use tf_bevy::character::{Preview, Source, load_clip};
use bevy::prelude::*;

#[derive(Resource, Default)]
pub struct FormsAudit {
    family: Option<crate::actor::Family>,
    /// No form family: Scorponok's alternate form is the dig (state 6 routes to the dig
    /// controller, scorponok-digging.md); the inspection shows its transition clips instead.
    dig: Option<usize>,
    robot_scale: Option<f32>,
    pub shots: Vec<serde_json::Value>,
    pub error: Option<String>,
}

/// (frame, action). Captures happen on F12 at the listed frames.
const START_ROBOT_CLIP: u32 = 110;
const END_ROBOT_CLIP: u32 = 130;
const START_VEHICLE_CLIP: u32 = 150;
const END_VEHICLE_CLIP: u32 = 170;
pub const SHOTS: [(u32, &str); 6] = [
    (90, "robot"),
    (120, "to_vehicle_start"),
    (140, "to_vehicle_end"),
    (160, "to_robot_start"),
    (180, "to_robot_end"),
    (220, "vehicle"),
];
/// The first capture after launch can precede GPU upload; shots start at frame 90.
pub const END: u32 = 230;

fn seek(preview: &mut Preview, end: bool) -> Result<(), String> {
    let clip = preview.clip.as_ref().ok_or("No transform clip loaded")?;
    let last = clip.original_frame_count as f32 + f32::from(clip.first_frame) - 1.0;
    // One real clock tick (rate / tick rate frames) lands on the target, applying layer windows.
    let step = preview.rate / super::tick::tick_hz() as f32;
    preview.clip_frame = if end { (last - step * 0.5).max(0.0) } else { 0.0 };
    preview.playing = true;
    Ok(())
}

pub fn drive(
    h: Res<Harness>,
    mut audit: ResMut<FormsAudit>,
    mut lib: ResMut<Library>,
    source: Res<Source>,
    mut preview: ResMut<Preview>,
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mut transforms: Query<&mut Transform>,
) {
    if h.scenario.as_deref() != Some("forms") {
        return;
    }
    let result = (|| -> Result<(), String> {
        if h.frame == 2 {
            audit.family = crate::actor::family(&lib, lib.selected)?;
            match audit.family {
                Some(f) => lib.selected = f.robot,
                None => audit.dig = Some(lib.selected),
            }
        }
        if let Some(robot) = audit.dig {
            return dig_forms(&h, &mut audit, &lib, &source, &mut preview, &mut keys, &mut transforms, robot);
        }
        let Some(f) = audit.family else { return Ok(()) };
        // Hold every form at the robot's scale, centred on its own bind bounds.
        if preview.selected == Some(lib.selected) && preview.error.is_none() {
            if audit.robot_scale.is_none() && lib.selected == f.robot {
                audit.robot_scale = Some(preview.display_scale);
            }
            if let (Some(scale), Some(root)) = (audit.robot_scale, preview.root) {
                if let Ok(mut t) = transforms.get_mut(root) {
                    let c = preview.source_center;
                    t.translation = Vec3::new(-c.x * scale, 0.4 - preview.source_min_y * scale, -c.z * scale);
                    t.scale = Vec3::splat(scale);
                }
            }
        }
        match h.frame {
            100 => lib.selected = f.transition,
            START_ROBOT_CLIP | START_VEHICLE_CLIP => {
                let group = if h.frame == START_ROBOT_CLIP { "transformfromrobot" } else { "transformfromvehicle" };
                load_clip(&source.0, super::selected(&lib), group, &mut preview)?;
                seek(&mut preview, false)?;
            }
            END_ROBOT_CLIP | END_VEHICLE_CLIP => seek(&mut preview, true)?,
            190 => lib.selected = f.vehicle,
            n if n == START_ROBOT_CLIP + 1
                || n == END_ROBOT_CLIP + 1
                || n == START_VEHICLE_CLIP + 1
                || n == END_VEHICLE_CLIP + 1 =>
            {
                preview.playing = false
            }
            _ => {}
        }
        for (frame, label) in SHOTS {
            if h.frame == frame {
                keys.press(KeyCode::F12);
                audit.shots.push(serde_json::json!({
                    "label": label, "frame": frame, "character": super::selected(&lib).name,
                    "model": preview.path, "clip": preview.clip_name, "clip_frame": preview.clip_frame,
                    "frame_ratio": preview.frame_ratio, "layer_mask": preview.layer_mask,
                    "source_extent": preview.source_extent, "model_error": preview.error,
                    "animation_error": preview.animation_error,
                    "fallback_materials": preview.native_fallback_materials,
                    "port_extension_family": f.port_extension,
                    "source_center": preview.source_center.to_array(),
                    "source_min_y": preview.source_min_y,
                }));
            }
            if h.frame == frame + 1 {
                keys.release(KeyCode::F12);
            }
        }
        Ok(())
    })();
    if let Err(error) = result {
        audit.error.get_or_insert(error);
    }
}

/// Dig "forms": robot, divein at both ends, jumpout at both ends, underground idle (same frames
/// and capture slots as the vehicle inspection). A character without the dig groups fails loudly.
#[allow(clippy::too_many_arguments)]
fn dig_forms(
    h: &Harness,
    audit: &mut FormsAudit,
    lib: &Library,
    source: &Source,
    preview: &mut Preview,
    keys: &mut ButtonInput<KeyCode>,
    transforms: &mut Query<&mut Transform>,
    robot: usize,
) -> Result<(), String> {
    if preview.selected == Some(robot) && preview.error.is_none() {
        audit.robot_scale.get_or_insert(preview.display_scale);
        if let (Some(scale), Some(root)) = (audit.robot_scale, preview.root) {
            if let Ok(mut t) = transforms.get_mut(root) {
                let c = preview.source_center;
                t.translation = Vec3::new(-c.x * scale, 0.4 - preview.source_min_y * scale, -c.z * scale);
                t.scale = Vec3::splat(scale);
            }
        }
    }
    // No form family and no dig groups: a single-form character (EnergonDrone, Sector7Drone); every
    // capture shows the robot form.
    let single = !preview.entries.is_empty() && !preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("digundergrounddivein"));
    match h.frame {
        _ if single => {}
        START_ROBOT_CLIP => {
            load_clip(&source.0, super::selected(lib), "digundergrounddivein", preview)?;
            seek(preview, false)?;
        }
        START_VEHICLE_CLIP => {
            load_clip(&source.0, super::selected(lib), "digundergroundjumpout", preview)?;
            seek(preview, false)?;
        }
        END_ROBOT_CLIP | END_VEHICLE_CLIP => seek(preview, true)?,
        190 => {
            load_clip(&source.0, super::selected(lib), "digundergroundidle", preview)?;
            seek(preview, false)?;
        }
        n if n == START_ROBOT_CLIP + 1 || n == END_ROBOT_CLIP + 1 || n == START_VEHICLE_CLIP + 1 || n == END_VEHICLE_CLIP + 1 || n == 191 => {
            preview.playing = false
        }
        _ => {}
    }
    const LABELS: [&str; 6] = ["robot", "dig_divein_start", "dig_divein_end", "dig_jumpout_start", "dig_jumpout_end", "dig_underground_idle"];
    for ((frame, _), label) in SHOTS.into_iter().zip(LABELS) {
        if h.frame == frame {
            keys.press(KeyCode::F12);
            audit.shots.push(serde_json::json!({
                "label": label, "frame": frame, "character": super::selected(lib).name,
                "model": preview.path, "clip": preview.clip_name, "clip_frame": preview.clip_frame,
                "frame_ratio": preview.frame_ratio, "layer_mask": preview.layer_mask,
                "source_extent": preview.source_extent, "model_error": preview.error,
                "animation_error": preview.animation_error,
                "fallback_materials": preview.native_fallback_materials,
                "form": if single { "single form (no family, no dig)" } else { "dig (no vehicle family)" },
            }));
        }
        if h.frame == frame + 1 {
            keys.release(KeyCode::F12);
        }
    }
    Ok(())
}
