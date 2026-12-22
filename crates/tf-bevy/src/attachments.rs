//! TransformingBodyPart attachments (attachments.md): separate child skeletons (gun arms,
//! pistols, melee arms) placed on a parent POI, child_world = parent_world * parent_POI * local
//! (local = identity), each with its own animation controller. Activation ORs the declared
//! layer list into the parent's persistent off-mask (+0x232), hiding the replaced arm.
//!
//! Scheduling, from weapons.md 10.2 and attachments.md:
//! - Ranged parts: the strafe controller requests kind Ranged (vtable +0x14 -> 0x426920) for
//!   every part that supports it, so they activate while state 8 is active; the child plays its
//!   Arm_To_Weapon entry (HOLD) and keeps its last frame for the rest of the state: ranged parts
//!   never follow the parent's groups [Observed, animation-controller.md ANIM-7]. Leaving the state
//!   plays Weapon_To_Arm; at progress 1.0 the part's layer bits are cleared (AND NOT) and the child is
//!   unlinked, so the parent arm returns [Observed, 0x438cbe].
//! - Melee parts: the parent's `General Transform <part> Melee` event activates them; the child
//!   follows the parent's combo groups and ends on its own `Transform <part> Normal` event.
//! - VehicleWeapon parts (vehicle form, reverse-rate transform entries) are not attached yet.
use super::{
    Library,
    actor::Control,
    character::{Preview, SharedTextureCache, Source, advance_clip, load_clip, load_entry_reverse, publish_model, spawn_model},
};
use bevy::prelude::*;
use crate::TextureFormats;
use bevy::mesh::skinning::SkinnedMeshInverseBindposes;

pub struct Part {
    pub locator: i32,
    pub body_part: String,
    pub kind: Option<String>,
    /// Bits ORed into the parent's off-mask while active.
    pub layers: u16,
    pub record: usize,
    pub name: String,
    pub preview: Preview,
    pub active: bool,
    pub retracting: bool,
    /// VehicleWeapon retracts ended (state 1 -> 0).
    pub retract_ends: u32,
    /// A Normal request seen last tick (the Melee end acts one frame after the event).
    pub end_pending: bool,
    pub activations: usize,
    /// VehicleWeapon state (part +4): 0 unlinked, 3 deploying, 2 deployed, 1 retracting; and
    /// the hold timer actor+0x46c re-armed to the part's 2.0 s (+0x30) while firing.
    pub vehicle_state: u8,
    pub hold: f32,
}

#[derive(Resource, Default)]
pub struct Attachments {
    /// `audit`: largest gap between a gun arm and its joint, and the largest twist seen with one out.
    pub arm_gap: f32,
    pub arm_twist: u16,
    parent_root: Option<Entity>,
    pub parts: Vec<Part>,
    pub errors: Vec<String>,
    /// Persistent hidden-layer mask of the parent (ANIM-7).
    pub off_mask: u16,
}

impl Attachments {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({
            "parts": self.parts.iter().map(|p| serde_json::json!({
                "name": p.name, "body_part": p.body_part, "kind": p.kind, "locator": p.locator,
                "layers": p.layers, "active": p.active, "retracting": p.retracting, "retract_ends": p.retract_ends,
                "activations": p.activations, "clip": p.preview.clip_name, "vehicle_state": p.vehicle_state,
                "error": p.preview.error.as_ref().or(p.preview.animation_error.as_ref()),
            })).collect::<Vec<_>>(),
            "errors": self.errors,
            "scope": "Arm attachments on parent POIs (Ranged while strafing, Melee by parent events); VehicleWeapon deploy/hold/retract on the vehicle",
        })
    }

    /// Muzzle of an active Ranged part in the PARENT's model space: the child's live
    /// `ACTIVATEPOI <poi> s e GENERAL MISSILEPOS` window, through the parent POI.
    pub fn muzzle(&self, lib: &Library, parent: &Preview) -> Option<Vec3> {
        self.muzzle_matrix(lib, parent).map(|m| m.transform_point3(Vec3::ZERO))
    }

    /// The live FirePos frame in the parent's model space (action slot 11's matrix, weapons.md 2.7).
    pub fn muzzle_matrix(&self, lib: &Library, parent: &Preview) -> Option<Mat4> {
        // A retracting part's clip keeps its muzzle live (the pistols' Weapon_To_Arm, ANIM-7).
        self.parts.iter().filter(|p| p.active && is_ranged(p)).find_map(|part| {
            let child = &part.preview;
            child.entry_index?;
            let command = child.event_commands(true).into_iter().filter(|(_, _, live)| *live).map(|(e, i, _)| &child.entries[e].commands[i]).find(|c| {
                let a = &c.arguments;
                c.key.eq_ignore_ascii_case("ACTIVATEPOI")
                    && a.len() >= 5
                    && a[3].eq_ignore_ascii_case("GENERAL")
                    && a[4].eq_ignore_ascii_case("MISSILEPOS")
            })?;
            let logical = define_poi(&lib.catalog.characters[part.record], &command.arguments[0])?;
            let local = child.poi_matrix(logical).ok()?;
            let base = parent_frame(parent, part.locator)?;
            Some(base * local)
        })
    }
}

impl Attachments {
    pub fn has_gun_arm(&self) -> bool {
        self.parts.iter().any(is_ranged)
    }
    /// A part's POI in the PARENT's model space (parent POI frame * child POI), as 0x438540 maps
    /// an attachment controller's event position.
    pub fn part_poi(&self, lib: &Library, parent: &Preview, index: usize, name: &str) -> Result<Vec3, String> {
        let part = &self.parts[index];
        let logical = define_poi(&lib.catalog.characters[part.record], name).ok_or_else(|| format!("{} has no POI {name}", part.name))?;
        let local = part.preview.poi_matrix(logical)?;
        let base = parent_frame(parent, part.locator).ok_or_else(|| format!("{}: missing parent locator", part.name))?;
        Ok((base * local).transform_point3(Vec3::ZERO))
    }

    /// Vehicle-weapon muzzle: the part model's POI list, one barrel per shot (actor+0x5a8 wraps at
    /// the POI count), in the parent (vehicle) model space.
    pub fn vehicle_muzzle(&self, parent: &Preview, shot: usize) -> Option<Vec3> {
        let part = self.parts.iter().find(|p| is_vehicle(p) && p.active)?;
        let count = part.preview.physical_poi_count();
        if count == 0 {
            return None;
        }
        let local = part.preview.physical_poi_matrix(shot % count)?;
        let base = parent_frame(parent, part.locator)?;
        Some((base * local).transform_point3(Vec3::ZERO))
    }
}

fn is_vehicle(part: &Part) -> bool {
    part.body_part.eq_ignore_ascii_case("VehicleWeapon")
}

fn is_ranged(part: &Part) -> bool {
    part.kind.as_deref().is_some_and(|k| k.eq_ignore_ascii_case("Ranged"))
}

fn define_poi(record: &tf_source::catalog::CharacterRecord, name: &str) -> Option<usize> {
    record
        .directives
        .iter()
        .find(|r| {
            r.directive.key.eq_ignore_ascii_case("DEFINEPOI")
                && r.directive.arguments.first().is_some_and(|v| v.eq_ignore_ascii_case(name))
        })
        .and_then(|r| r.directive.arguments.get(1))
        .and_then(|v| v.parse().ok())
}

/// Parent POI matrix for a locator (identity for -1), in the parent's model space.
fn parent_frame(parent: &Preview, locator: i32) -> Option<Mat4> {
    if locator < 0 { Some(Mat4::IDENTITY) } else { parent.poi_matrix(locator as usize).ok() }
}

/// TransformingBodyPart <locator> <part> <layers...> <config> [kind] (parser 0x43a150).
fn declarations(record: &tf_source::catalog::CharacterRecord) -> Vec<(i32, String, u16, String, Option<String>)> {
    let mut out = Vec::new();
    for row in &record.directives {
        let d = &row.directive;
        if !d.key.eq_ignore_ascii_case("TransformingBodyPart") || d.arguments.len() < 3 {
            continue;
        }
        let Ok(locator) = d.arguments[0].parse::<i32>() else { continue };
        let part = d.arguments[1].clone();
        let mut layers = 0u16;
        let mut index = 2;
        while let Some(Ok(n)) = d.arguments.get(index).map(|v| v.parse::<i32>()) {
            // Native: low 16 bits of 1 << (n mod 32); -1 shifts by 31 and contributes nothing.
            layers |= (1u32.wrapping_shl(n as u32 & 31) & 0xffff) as u16;
            index += 1;
        }
        let Some(config) = d.arguments.get(index).cloned() else { continue };
        out.push((locator, part, layers, config, d.arguments.get(index + 1).cloned()));
    }
    out
}

fn play(source: &Source, lib: &Library, part: &mut Part, group: &str) -> bool {
    let record = &lib.catalog.characters[part.record];
    if !part.preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group)) {
        return false;
    }
    match load_clip(&source.0, record, group, &mut part.preview) {
        Ok(()) => {
            part.preview.playing = true;
            true
        }
        Err(error) => {
            part.preview.animation_error = Some(error);
            false
        }
    }
}

/// Parent event `... General Transform <part> <kind>` of the current entry at or before the
/// current progress.
fn transform_event(preview: &Preview, part: &str, kind: &str) -> bool {
    if preview.entry_index.is_none() {
        return false;
    }
    preview.event_commands(true).into_iter().any(|(e, i, live)| {
        let c = &preview.entries[e].commands[i];
        let a = &c.arguments;
        (c.key.eq_ignore_ascii_case("ACTIVATEPOIONCE") || c.key.eq_ignore_ascii_case("ACTIVATEPOI"))
            && a.len() >= 6
            && a[2].eq_ignore_ascii_case("GENERAL")
            && a[3].eq_ignore_ascii_case("TRANSFORM")
            && a[4].eq_ignore_ascii_case(part)
            && a[5].eq_ignore_ascii_case(kind)
            && live
    })
}

/// Spawn the selected model's attachment children (hidden) when the parent model changes.
#[allow(clippy::too_many_arguments)]
pub fn refresh(
    mut commands: Commands,
    lib: Res<Library>,
    source: Res<Source>,
    mut preview: ResMut<Preview>,
    mut attachments: ResMut<Attachments>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut inverse_assets: ResMut<Assets<SkinnedMeshInverseBindposes>>,
    device: Res<TextureFormats>,
    mut shared: ResMut<SharedTextureCache>,
) {
    let Some(root) = preview.root else { return };
    if preview.selected != Some(lib.selected) || attachments.parent_root == Some(root) {
        return;
    }
    let mut on_mask = 0u16;
    attachments.parent_root = Some(root);
    attachments.parts.clear();
    attachments.off_mask = 0;
    attachments.errors.clear();
    // Vehicle forms carry the robot's VehicleWeapon part (parent: the vehicle, actor+0x40).
    let family = crate::actor::family(&lib, lib.selected).ok().flatten();
    let vehicle_form = family.is_some_and(|f| f.vehicle == lib.selected);
    let record = match family {
        Some(f) if vehicle_form => &lib.catalog.characters[lib.candidates[f.robot]],
        _ => super::selected(&lib),
    };
    for (locator, body_part, layers, config, kind) in declarations(record) {
        if body_part.eq_ignore_ascii_case("VehicleWeapon") != vehicle_form {
            continue;
        }
        // Body parts switch the parent's persistent on-mask to all layers (0x4721ec / 0x47228f).
        on_mask = u16::MAX;
        let wanted = config.replace('/', "\\").to_ascii_lowercase();
        let Some(index) = lib.catalog.characters.iter().position(|c| c.config.to_ascii_lowercase() == wanted) else {
            attachments.errors.push(format!("{config}: no catalog record"));
            continue;
        };
        let child = &lib.catalog.characters[index];
        let mut part = Part {
            locator,
            body_part,
            kind,
            layers,
            record: index,
            name: child.name.clone(),
            preview: Preview::default(),
            active: false,
            retracting: false,
            retract_ends: 0,
            end_pending: false,
            activations: 0,
            vehicle_state: 0,
            hold: 0.0,
        };
        if let Err(error) = spawn_model(
            &mut commands,
            &source,
            child,
            &mut part.preview,
            &mut meshes,
            &mut materials,
            &mut images,
            &mut inverse_assets,
            &device,
            &mut shared,
            Some(root),
        ) {
            attachments.errors.push(format!("{}: {error}", child.name));
            continue;
        }
        attachments.parts.push(part);
    }
    preview.on_mask = on_mask;
}

/// Activation, playback and placement (after the parent's animation update).
pub fn update(
    time: Res<Time>,
    lib: Res<Library>,
    source: Res<Source>,
    control: Res<Control>,
    mut preview: ResMut<Preview>,
    mut attachments: ResMut<Attachments>,
    mut visibilities: Query<&mut Visibility>,
) {
    if attachments.parent_root != preview.root {
        return;
    }
    let dt = time.delta_secs();
    // The hidden-layer mask is persistent (ANIM-7): set on activation, only that part's bits cleared on removal.
    let mut off_mask = attachments.off_mask;
    let strafe_jump = control.enabled && super::actor::native_state(&control) == tf_core::damage::state::STRAFE_JUMP;
    for part in &mut attachments.parts {
        let was_active = part.active;
        if is_vehicle(part) {
            vehicle_weapon(part, &source, &lib, &control, dt);
            if let Some(root) = part.preview.root {
                if let Ok(mut visibility) = visibilities.get_mut(root) {
                    *visibility = if part.active { Visibility::Inherited } else { Visibility::Hidden };
                }
            }
            if part.active && !was_active {
                off_mask |= part.layers;
            } else if !part.active && was_active {
                off_mask &= !part.layers;
            }
            continue;
        }
        let ranged = is_ranged(part);
        let wanted = if ranged {
            // Only strafe (state 8) and strafe jump (0x21) ask for Ranged (ANIM-7) [Observed].
            control.enabled && (control.strafe.is_some() || strafe_jump)
        } else if part.active {
            // Melee ends only on a Normal request (the child's or the parent's event) or the transform to vehicle,
            // acting one frame after the event (ANIM-7) [Observed]; no attack-phase rule.
            let normal = transform_event(&part.preview, &part.body_part, "Normal") || transform_event(&preview, &part.body_part, "Normal");
            let to_vehicle = matches!(control.phase.as_str(), "to_vehicle" | "vehicle_land" | "vehicle");
            let end = std::mem::replace(&mut part.end_pending, normal);
            !(end || to_vehicle)
        } else {
            transform_event(&preview, &part.body_part, "Melee")
        };
        if wanted && (!part.active || part.retracting) {
            part.active = true;
            part.retracting = false;
            part.activations += 1;
            part.end_pending = false;
            let generic = if ranged { "Arm_To_Weapon" } else { "" };
            if generic.is_empty() || !play(&source, &lib, part, generic) {
                let group = preview.primary_group.clone();
                let group = if group.is_empty() { preview.clip_name.clone() } else { group };
                play(&source, &lib, part, &group);
            } else if let Some(i) = part.preview.entry_index {
                // Arm_To_Weapon plays once and holds its last frame until the retract (ANIM-7) [Observed].
                part.preview.entries[i].hold = true;
            }
        } else if !wanted && part.active && !part.retracting {
            if ranged && play(&source, &lib, part, "Weapon_To_Arm") {
                part.retracting = true;
            } else {
                part.active = false;
            }
        }
        if part.active {
            if !ranged && !part.retracting {
                // Melee parts follow the parent in lock-step (0x438c40) [Observed]: the child entry for the parent's
                // primary group restarts with no blend when it changes, and its frame / progress are copied from the
                // parent every tick (no own clock). Ranged parts never follow.
                let group = if preview.primary_group.is_empty() { preview.clip_name.clone() } else { preview.primary_group.clone() };
                if !part.preview.clip_name.eq_ignore_ascii_case(&group) {
                    play(&source, &lib, part, &group);
                }
                if let Some(layer) = preview.primary_layer() {
                    part.preview.clip_frame = (layer.progress * layer.endpoint - 1.0).max(0.0);
                }
                advance_clip(&mut part.preview, 0.0);
            } else {
                advance_clip(&mut part.preview, dt);
            }
            if part.retracting && part.preview.completed {
                part.active = false;
                part.retracting = false;
            }
        }
        if let Some(root) = part.preview.root {
            if let Ok(mut visibility) = visibilities.get_mut(root) {
                *visibility = if part.active { Visibility::Inherited } else { Visibility::Hidden };
            }
        }
        if part.active && !was_active {
            off_mask |= part.layers;
        } else if !part.active && was_active {
            off_mask &= !part.layers;
        }
    }
    attachments.off_mask = off_mask;
    preview.off_mask = off_mask;
}

/// Placement on the parent's joints, once its pose is final: after the vault offset and the aim twist, so a gun arm
/// points with the upper body instead of the legs.
pub fn place(preview: Res<Preview>, attachments: Res<Attachments>, mut transforms: Query<&mut Transform>) {
    if attachments.parent_root != preview.root {
        return;
    }
    for part in &attachments.parts {
        if let (Some(root), Some(frame)) = (part.preview.root, parent_frame(&preview, part.locator))
            && let Ok(mut transform) = transforms.get_mut(root)
        {
            *transform = Transform::from_matrix(frame);
        }
    }
}

/// End-of-tick check for the scenarios: how far a drawn gun arm is from the joint it sits on, and the largest aim twist
/// it was checked at (native units).
pub fn audit(preview: Res<Preview>, control: Res<Control>, mut attachments: ResMut<Attachments>, transforms: Query<&Transform>) {
    if attachments.parent_root != preview.root || !control.aim_mode {
        return;
    }
    let mut gap = 0.0f32;
    let mut seen = false;
    for part in attachments.parts.iter().filter(|p| p.active && is_ranged(p)) {
        if let (Some(root), Some(frame)) = (part.preview.root, parent_frame(&preview, part.locator))
            && let Ok(at) = transforms.get(root)
        {
            seen = true;
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                gap = gap.max(at.to_matrix().transform_point3(axis).distance(frame.transform_point3(axis)));
            }
        }
    }
    if seen {
        attachments.arm_gap = attachments.arm_gap.max(gap);
        attachments.arm_twist = attachments.arm_twist.max(control.aim_twist.yaw.unsigned_abs());
    }
}

/// Vehicle-weapon cycle (activation 0x424a20 while firing in vehicle form, tick 0x424ad0,
/// retract 0x407a70 when the hold timer expires).
fn vehicle_weapon(part: &mut Part, source: &Source, lib: &Library, control: &Control, dt: f32) {
    let vehicle = control.phase == "vehicle";
    if vehicle && (control.vehicle_fire[0] || control.vehicle_fire[1]) {
        if part.vehicle_state == 0 || part.vehicle_state == 1 {
            if play(source, lib, part, "TransformOutOfVehicle") {
                part.active = true;
                part.vehicle_state = 3;
                part.activations += 1;
            }
        }
        part.hold = 2.0;
    }
    if part.active {
        advance_clip(&mut part.preview, dt);
    }
    match part.vehicle_state {
        3 if part.preview.completed => part.vehicle_state = 2,
        // 0x424ad0 state 1: unlink when the child progress reaches 1.0 OR the actor is no longer in vehicle form
        // (an OR, 0x424b22..0x424b45). The reverse retract starts at frame 1 and completes at its first wrap; live
        // (batch 91, run log 350) the gun is gone within ~3 s of the fire release while still in car form and never
        // comes back, so the completing wrap is taken as progress 1 [INFERRED from live; ANIM-7].
        1 if part.preview.frame_ratio >= 1.0 || part.preview.completed || !vehicle => {
            part.active = false;
            part.vehicle_state = 0;
            part.retract_ends += 1;
        }
        _ => {}
    }
    if !vehicle {
        part.active = false;
        part.vehicle_state = 0;
    }
    if part.hold > 0.0 {
        part.hold -= dt;
        if part.hold <= 0.0 {
            part.hold = 0.0;
            if part.vehicle_state == 2 {
                let record = &lib.catalog.characters[part.record];
                let entry = part.preview.entries.iter().position(|e| e.group.eq_ignore_ascii_case("TransformIntoVehicle"));
                if let Some(index) = entry {
                    match load_entry_reverse(&source.0, record, index, &mut part.preview) {
                        Ok(()) => {
                            part.preview.attachment_native_clock = true;
                            part.preview.playing = true;
                            part.vehicle_state = 1;
                        }
                        Err(error) => part.preview.animation_error = Some(error),
                    }
                }
            }
        }
    }
}

pub fn publish(
    attachments: Res<Attachments>,
    alpha: Res<super::tick::RenderAlpha>,
    mut globals: Query<&mut GlobalTransform>,
    mut visibility: Query<&mut Visibility>,
) {
    for part in &attachments.parts {
        if part.active {
            publish_model(&part.preview, alpha.value, &mut globals, &mut visibility);
        }
    }
}
