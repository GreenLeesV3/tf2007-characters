//! Neutral physical target harness, separate from unimplemented creature combat.
use super::{
    Library,
    actor::Control,
    character::{Preview, Source},
};
use bevy::prelude::*;
use tf_core::combat::{HitHistory, HitOutcome, NeutralTarget, SphereAttack, hit_neutral_target};

#[derive(Component)]
pub struct Dummy;
/// Counters of the SHOOT consumer 0x46beaf.
#[derive(Debug, Clone, Default)]
pub struct ShootStats {
    pub runs: u32,
    pub armed_fists: u32,
    pub armed_feet: u32,
    pub muzzle_vfx: u32,
    pub snaps: u32,
    pub rays: u32,
    pub ray_misses: u32,
    pub blasts: u32,
    pub no_free_slot: u32,
}

/// Actor proxies (category 9, kind 6) for queries made in the consumer pass: (actor index, position);
/// the player is index 0. Refreshed by actors::run.
#[derive(Resource, Default)]
pub struct Proxies(pub Vec<(usize, Vec3)>);

#[derive(Resource)]
pub struct Combat {
    pub target: NeutralTarget,
    pub hits: usize,
    pub damage: f32,
    pub error: Option<String>,
    pub last_center: Option<Vec3>,
    pub unsupported: std::collections::BTreeSet<String>,
    tick: u64,
    serial: u16,
    active: std::collections::BTreeMap<(usize, usize, usize), (u64, u16)>,
    /// DAMAGE per IMPACT name from impacttypes.cfg.
    impact_damage: Option<std::collections::BTreeMap<String, f32>>,
    /// Applied hits per impact name.
    pub by_impact: std::collections::BTreeMap<String, usize>,
    /// FLAIL event slot (A+0x1700): hit serial, last activation tick, previous clip ratio.
    flail_serial: u16,
    flail_tick: u64,
    /// The four fist and foot slots (A+0xf20..+0x1040): last live tick, hit serial.
    slots: [(u64, u16); 4],
    /// Live FLAIL events seen on attachment clips (melee arms).
    pub part_flail_events: usize,
    /// Centres (lab world, radius) of the last FLAIL activation.
    pub last_flail: Vec<(Vec3, f32)>,
    /// Melee attack spheres of this tick for the lab NPC: (impact, centre, radius, serial, attacker position).
    pub npc_attacks: Vec<(String, Vec3, f32, u16, Vec3)>,
    /// The knock vector of each melee request this tick, by serial (0x4466e0 step 1: normalize(-sin h, 1, -cos h)
    /// x force, native frame; force 40000 fists, 50000 feet and FLAIL, 100000 POLEATTACK). 0x507750 pushes physics
    /// bodies with it (x 0.025); on a creature it only feeds the body's impact accumulator +0x3c. The victim's hit
    /// source (body +0x00 -> A+0x2a0) is the attacker's position, not the knock (melee-open-items.md "Melee audit
    /// row 37"); the lab passes `control.position`. The third field is request +0xb4 bit 0 (descriptor +0x5c bit 0,
    /// set only by FLAIL at 0x46c8a4): skip released or thrown bodies. props::melee_props applies the push to props.
    pub knocks: Vec<(u16, Vec3, bool)>,
    /// Area passes of this tick for the lab NPC: (impact, centre, radius).
    pub npc_area: Vec<(String, Vec3, f32)>,
    /// The live GENERAL SLAM slot (POI logical id) and counters.
    pub slam: Option<(tf_core::combat::SlamSlot, usize, u16)>,
    /// FINISHDAMAGE slot 14 (`A+0x1460`): activation tick (live this tick and the next).
    pub finish_tick: Option<u64>,
    /// POLEATTACK slot 15: (P0, mid, P1, params, activation tick, serial).
    pub pole: Option<(Vec3, Vec3, Vec3, [f32; 3], u64, u16)>,
    /// STREAK1-4 slots 17..20 (start, end, mid = (start + end) / 2, activation tick) and the
    /// POLESTREAK slot 16 (grip, tip, tick) for the ribbon draw (ribbons-speedometer.md 1.2).
    pub streaks: [Option<(Vec3, Vec3, Vec3, u64)>; 4],
    pub pole_streak: Option<(Vec3, Vec3, u64)>,
    pub ribbon_calls: u32,
    /// Attacks routed to the area MELEESLAM path while slot 13 / 14 was live (0x446761), pole hits.
    pub routed: u32,
    pub pole_hits: u32,
    /// SHOOT (ironhide-shoot.md): consumer runs, armed fist / foot hits, snap and ray branches, blasts.
    pub shoot: ShootStats,
    pub slams_fired: u32,
    pub slams_expired: u32,
}
impl Combat {
    pub fn knows_impact(&self, impact: &str) -> bool {
        self.impact_damage.as_ref().is_some_and(|t| t.contains_key(impact))
    }
    /// DAMAGE of an impact name (impacttypes.cfg; 0 before the first tick or for an unknown name).
    pub fn impact_damage(&self, impact: &str) -> f32 {
        self.impact_damage.as_ref().and_then(|t| t.get(&impact.to_ascii_uppercase())).copied().unwrap_or(0.0)
    }
}
impl Default for Combat {
    fn default() -> Self {
        Self {
            target: NeutralTarget {
                // A host game has no lab target: far below everything.
                center: if crate::lab() { Vec3::new(0.0, 3.0, 7.0) } else { Vec3::new(0.0, -1.0e6, 0.0) },
                radius: 1.5,
                health: 200.0,
                susceptibility: 1.0,
                recent_hits: HitHistory::default(),
            },
            hits: 0,
            damage: 0.0,
            error: None,
            last_center: None,
            unsupported: default(),
            tick: 0,
            serial: 1,
            active: default(),
            impact_damage: None,
            by_impact: default(),
            flail_serial: 0,
            flail_tick: 0,
            slots: [(0, 0); 4],
            part_flail_events: 0,
            last_flail: Vec::new(),
            npc_attacks: Vec::new(),
            knocks: Vec::new(),
            npc_area: Vec::new(),
            slam: None,
            finish_tick: None,
            pole: None,
            streaks: [None; 4],
            pole_streak: None,
            ribbon_calls: 0,
            routed: 0,
            pole_hits: 0,
            shoot: ShootStats::default(),
            slams_fired: 0,
            slams_expired: 0,
        }
    }
}
pub fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Dummy,
        Name::new("LAB neutral target: 200 HP, radius 1.5"),
        Mesh3d(meshes.add(Sphere::new(1.0))),
        MeshMaterial3d(materials.add(Color::srgb(0.65, 0.2, 0.08))),
        Transform::default(),
        Visibility::Hidden,
    ));
}
fn source_damage(source: &Source) -> Result<std::collections::BTreeMap<String, f32>, String> {
    let bytes = source
        .0
        .read("impacttypes.cfg")
        .map_err(|e| format!("{e:#}"))?;
    let rows = tf_core::directives(std::str::from_utf8(&bytes).map_err(|e| e.to_string())?);
    let mut current: Option<String> = None;
    let mut out = std::collections::BTreeMap::new();
    for row in rows {
        if row.key.eq_ignore_ascii_case("IMPACT") {
            current = row.arguments.first().map(|v| v.to_ascii_uppercase());
        } else if row.key.eq_ignore_ascii_case("IMPACTEND") {
            current = None;
        } else if row.key.eq_ignore_ascii_case("DAMAGE") {
            if let Some(name) = &current {
                out.insert(name.clone(), tf_core::anim_config::number(row.arguments.first().ok_or("Missing DAMAGE value")?)?);
            }
        }
    }
    if !out.contains_key("IMPACT_MELEENORMAL_MED") {
        return Err("Source medium melee DAMAGE not found".into());
    }
    Ok(out)
}

/// Severity parser 0x40a560: the MIN/MED/MAX of NORMAL, SLAM and WEAPON read 0/1/2; COMBO reads
/// 5/6/7; absent reads 0 (zeroed record).
fn severity(name: Option<&String>) -> Result<i32, String> {
    let Some(n) = name else { return Ok(0) };
    Ok(match n.to_ascii_uppercase().as_str() {
        "NORMALMIN" | "SLAMMIN" | "WEAPONMIN" => 0,
        "NORMALMED" | "SLAMMED" | "WEAPONMED" => 1,
        "NORMALMAX" | "SLAMMAX" | "WEAPONMAX" => 2,
        "COMBOMIN" => 5,
        "COMBOMED" => 6,
        "COMBOMAX" => 7,
        "USE_OLD_HITID" => 0,
        // Anything else is read as a number (0x40a6de); Barricade's arm uses 3, which lands as NORMALMIN (0x446b90).
        other => tf_core::anim_config::number(other).map_err(|_| format!("Unknown melee severity {other}"))? as i32,
    })
}

/// Impact choice 0x446b90 (single centre, not a melee-weapon request).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FlailKind {
    Start,
    Mid,
    End,
    Solo,
    Reset,
}

/// One controller's live `GENERAL FLAIL` events this tick in clip order (parser 0x42586b):
/// kind, severity and the event POI in lab world space (unused for RESET). ACTIVATEPOI windows
/// are live while the clip ratio is inside them; ACTIVATEPOIONCE fires when the ratio crosses it.
fn flail_events(
    commands: &[(&tf_core::Directive, bool)],
    poi: &dyn Fn(&str) -> Result<Vec3, String>,
) -> Result<Vec<(FlailKind, i32, Vec3)>, String> {
    let mut out = Vec::new();
    for &(command, live) in commands {
        let once = command.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
        if !once && !command.key.eq_ignore_ascii_case("ACTIVATEPOI") {
            continue;
        }
        let a = &command.arguments;
        let general = if once { 2 } else { 3 };
        if a.len() < general + 3 || !a[general].eq_ignore_ascii_case("GENERAL") || !a[general + 1].eq_ignore_ascii_case("FLAIL") {
            continue;
        }
        if !live {
            continue;
        }
        // Kind 5 (anything else) does nothing.
        let kind = match a[general + 2].to_ascii_lowercase().as_str() {
            "begin" | "start" => FlailKind::Start,
            "mid" => FlailKind::Mid,
            "end" | "finish" => FlailKind::End,
            "solo" => FlailKind::Solo,
            "reset" => FlailKind::Reset,
            _ => continue,
        };
        let level = severity(a.get(general + 3)).unwrap_or(0);
        let point = if kind == FlailKind::Reset { Vec3::ZERO } else { poi(&a[0])? };
        out.push((kind, level, point));
    }
    Ok(out)
}

const HIT_SLOTS: [&str; 4] = ["LEFTFIST", "RIGHTFIST", "LEFTFOOT", "RIGHTFOOT"];

/// The fist and foot slots a melee arm's clip writes this tick, as (POI, severity); the last writer has the slot.
/// The game sends an arm clip's GENERAL events to the actor that owns the arm (0x438540 -> 0x449000), after the
/// body's own: a pose update dispatches its events (0x538e27) before it poses the linked parts (0x538e3a).
fn arm_slots<'a>(commands: impl Iterator<Item = (&'a tf_core::Directive, bool)>) -> Result<[Option<(&'a str, i32)>; 4], String> {
    let mut slots = [None; 4];
    for (command, live) in commands {
        let at = match command.key.to_ascii_uppercase().as_str() {
            "ACTIVATEPOI" => 3,
            "ACTIVATEPOIONCE" => 2,
            _ => continue,
        };
        let a = &command.arguments;
        if !live || !a.get(at).is_some_and(|v| v.eq_ignore_ascii_case("GENERAL")) {
            continue;
        }
        if let Some(slot) = a.get(at + 1).and_then(|v| HIT_SLOTS.iter().position(|n| v.eq_ignore_ascii_case(n))) {
            slots[slot] = Some((a[0].as_str(), severity(a.get(at + 2))?));
        }
    }
    Ok(slots)
}

/// One live fist or foot slot (0x46c463..0x46c865): one centre, base radius 2.5, doubled for severity 2 or 7
/// (0x4467b4), force 40000 fists / 50000 feet, the punch / kick sound family.
fn strike(combat: &mut Combat, control: &mut Control, fist: bool, level: i32, center: Vec3, serial: u16, area_live: bool) -> Result<(), String> {
    // Building row +0xa8 = the severity, one request at the slot centre (0x446a85).
    let player = !control.ai;
    control.building_requests.extend(tf_core::building::melee(level, [center], serial, player));
    let impact = melee_impact(level);
    let damage = *combat.impact_damage.as_ref().unwrap().get(impact).ok_or_else(|| format!("{impact} has no DAMAGE"))?;
    let attack = SphereAttack { center, radius: if level == 2 || level == 7 { 5.0 } else { 2.5 }, damage, serial };
    if area_live {
        // 0x446761: routed to the area MELEESLAM pass (no serial, no hit sound).
        return area_attack(combat, level, &[(attack.center, attack.radius)]);
    }
    combat.npc_attacks.push((impact.to_string(), attack.center, attack.radius, attack.serial, control.position));
    combat.knocks.push((attack.serial, knock(control, if fist { 40000.0 } else { 50000.0 }), false));
    let row = tf_core::audio::melee_hit_row(fist, impact);
    control.hit_sound_pending.insert(attack.serial, (row, attack.center, 0));
    let outcome = hit_neutral_target(&attack, &mut combat.target)?;
    if matches!(outcome, HitOutcome::Applied { .. } | HitOutcome::NoDamage) {
        control.fresh_hits.push((attack.serial, attack.center));
    }
    if let HitOutcome::Applied { damage, .. } = outcome {
        combat.hits += 1;
        combat.damage += damage;
        *combat.by_impact.entry(impact.to_string()).or_default() += 1;
    }
    Ok(())
}

fn melee_impact(severity: i32) -> &'static str {
    match severity {
        1 => "IMPACT_MELEENORMAL_MED",
        2 => "IMPACT_MELEENORMAL_MAX",
        5 => "IMPACT_MELEECOMBO_MIN",
        6 => "IMPACT_MELEECOMBO_MED",
        7 => "IMPACT_MELEECOMBO_MAX",
        _ => "IMPACT_MELEENORMAL_MIN",
    }
}

/// The request's knock vector (0x4466e0 step 1), native frame: normalize(-sin h, 1, -cos h) x force with h = A+0x5fe,
/// i.e. the attacker's native facing (-sin h, 0, -cos h) (ai-movement.md) plus one unit up. The lab facing is
/// (sin, 0, cos) of the lab heading; the native frame mirrors z.
fn knock(control: &Control, force: f32) -> Vec3 {
    let (s, c) = control.heading.sin_cos();
    Vec3::new(s, 1.0, -c).normalize() * force
}

/// Area MELEESLAM pass for a routed attack (0x446761 / 0x507460): impact by the request's severity
/// 0 / 1 / 2 (anything else MIN), the request's radii, no hit serial (every live tick hits).
/// The lab's building host (COMB-29): the lab level has no buildings (no active building list for 0x50a3b0 to walk),
/// so every request is counted by source and none hits. A host with buildings applies them here instead.
pub fn building_host(mut control: ResMut<Control>) {
    for r in std::mem::take(&mut control.building_requests) {
        let key = match r.source {
            tf_core::building::Source::Melee => tf_core::building::MELEE_ROWS
                .iter()
                .position(|row| (row[1], row[2], row[3]) == (r.radius_max, r.damage_start, r.damage_end))
                .map_or_else(|| "melee_row?".to_string(), |i| format!("melee_row{i}")),
            s => s.name().to_string(),
        };
        *control.building_log.0.entry(key).or_default() += 1;
        control.building_log.1 = Some(r);
    }
}

/// The building host's tally for the state dump.
pub fn building_dump(control: &Control) -> serde_json::Value {
    let last = control.building_log.1.map(|r| {
        serde_json::json!({"source": r.source.name(), "centre": r.centre.to_array(), "radius": [r.radius_min, r.radius_max],
            "damage": [r.damage_start, r.damage_end], "max_damage": r.max_damage, "level": r.level, "serial": r.serial, "player": r.player})
    });
    serde_json::json!({"requests": control.building_log.0, "total": control.building_log.0.values().sum::<u32>(), "hits": 0,
        "last": last, "scope": "character side only: requests built as each call site does; the lab level has no buildings (LEVEL-1)"})
}

fn area_attack(combat: &mut Combat, severity: i32, centres: &[(Vec3, f32)]) -> Result<(), String> {
    let impact = match severity {
        1 => "IMPACT_MELEESLAM_MED",
        2 => "IMPACT_MELEESLAM_MAX",
        _ => "IMPACT_MELEESLAM_MIN",
    };
    let damage = *combat.impact_damage.as_ref().unwrap().get(impact).ok_or_else(|| format!("{impact} has no DAMAGE"))?;
    combat.routed += 1;
    for &(centre, radius) in centres {
        combat.npc_area.push((impact.to_string(), centre, radius));
        let t = &mut combat.target;
        let d = ((t.center - centre).length() - t.radius).max(0.0);
        if tf_core::combat::area_reach(d, t.radius, radius).is_some() && t.health > 0.0 {
            let dealt = damage * t.susceptibility;
            t.health -= dealt;
            combat.hits += 1;
            combat.damage += dealt;
            *combat.by_impact.entry(impact.to_string()).or_default() += 1;
        }
    }
    Ok(())
}

pub fn resolve(
    keys: Res<ButtonInput<KeyCode>>,
    mut control: ResMut<Control>,
    lib: Res<Library>,
    source: Res<Source>,
    preview: Res<Preview>,
    attachments: Res<super::attachments::Attachments>,
    props: Res<super::props::Props>,
    mut combat: ResMut<Combat>,
    (proxies, host): (Res<Proxies>, Res<super::host::Host>),
    mut target: Query<(&mut Transform, &mut Visibility), With<Dummy>>,
    roots: Query<&Transform, Without<Dummy>>,
) {
    combat.tick += 1;
    combat.npc_attacks.clear();
    combat.knocks.clear();
    combat.npc_area.clear();
    if keys.just_pressed(KeyCode::F5) {
        // LAB: fresh target, placed where the default stands relative to an actor at the origin
        // facing heading 0 (7 units ahead, 3 up), but relative to the actor now.
        let shoot = std::mem::take(&mut combat.shoot);
        *combat = Combat::default();
        combat.shoot = shoot;
        let offset = combat.target.center;
        combat.target.center = control.position + Quat::from_rotation_y(control.heading) * offset;
    }
    // The lab target's visual belongs to the player's pass (AI actors keep their own target data).
    let mut visual = if control.ai { None } else { target.single_mut().ok() };
    if !control.ai && visual.is_none() {
        return;
    }
    if let Some((_, visible)) = visual.as_mut() {
        **visible = if control.enabled && crate::lab() { Visibility::Visible } else { Visibility::Hidden };
    }
    if !control.enabled || preview.selected != Some(lib.selected) {
        return;
    }
    let Some(root) = preview.root.and_then(|e| roots.get(e).ok()) else {
        return;
    };
    let scale = root.scale.x;
    control.lab_target = if crate::lab() { Some(combat.target.center) } else { super::host::nearest_target(&host, control.position) };
    if let Some((transform, _)) = visual.as_mut() {
        transform.translation = combat.target.center * scale + Vec3::Y * crate::lift();
        transform.scale = Vec3::splat(combat.target.radius * scale);
    }
    // Clip events fire in every robot-form state that plays them (combo, counter, get-up ...).
    if matches!(control.phase.as_str(), "vehicle" | "to_vehicle" | "vehicle_land" | "inspection") {
        return;
    }
    let result = (|| -> Result<(), String> {
        if combat.impact_damage.is_none() {
            combat.impact_damage = Some(source_damage(&source)?);
        }
        // Sonic boom pulses (EFX_SonicBoom, IMPACT_SHOCKWAVE): the whole sphere each pulse, no hit-ID.
        let pulses: Vec<(Vec3, f32)> = control.boom_pulses.drain(..).collect();
        let shock = *combat.impact_damage.as_ref().unwrap().get("IMPACT_SHOCKWAVE").unwrap_or(&100.0);
        for (centre, radius) in pulses {
            // The pulse also reaches other actors and the lab NPC as an area pass (IMPACT_SHOCKWAVE).
            combat.npc_area.push(("IMPACT_SHOCKWAVE".into(), centre, radius));
            let t = &mut combat.target;
            if (t.center - centre).length() - t.radius <= radius && t.health > 0.0 {
                let damage = shock * t.susceptibility;
                t.health -= damage;
                combat.hits += 1;
                combat.damage += damage;
                *combat.by_impact.entry("IMPACT_SHOCKWAVE".into()).or_default() += 1;
            }
        }
        let entry_index = preview.entry_index.ok_or("Missing attack entry")?;
        let _ = entry_index;
        // Every record of the playing entry, then the +0x84 layer's live records during a crossfade (ANIM-5).
        let events = preview.event_commands(false);
        // FLAIL contact events (special-states.md 0.3): START / MID / END / SOLO build the point list,
        // END and SOLO activate, RESET makes a new hit serial. Attachment controllers (melee arms)
        // have no actor of their own: 0x438540 maps the event position through the part frame,
        // walks the controller's +0x244 parent chain and hands the event to the actor owning the
        // root (+0x51c), so arm events share this one slot. Body clip first, then the parts in
        // declaration order [INFERRED order].
        let rotation = Quat::from_rotation_y(control.heading);
        let origin = control.position;
        let body_poi = |name: &str| -> Result<Vec3, String> {
            let logical = super::selected(&lib)
                .directives
                .iter()
                .find(|r| r.directive.key.eq_ignore_ascii_case("DEFINEPOI") && r.directive.arguments.first().is_some_and(|v| v.eq_ignore_ascii_case(name)))
                .and_then(|r| r.directive.arguments.get(1))
                .ok_or("Undefined attack POI")?
                .parse::<usize>()
                .map_err(|_| "Invalid POI ID")?;
            Ok(origin + rotation * preview.poi_position(logical)?)
        };
        // GENERAL SLAM (general-events.md 2): the event activates a slot; the consumer below fires
        // an area pass once grounded (no hit serial, every body in range once).
        let poi_id = |name: &str| -> Result<usize, String> {
            super::selected(&lib)
                .directives
                .iter()
                .find(|r| r.directive.key.eq_ignore_ascii_case("DEFINEPOI") && r.directive.arguments.first().is_some_and(|v| v.eq_ignore_ascii_case(name)))
                .and_then(|r| r.directive.arguments.get(1))
                .ok_or("Undefined attack POI")?
                .parse::<usize>()
                .map_err(|_| "Invalid POI ID".to_string())
        };
        for &(event_entry, command_index, live) in &events {
            let command = &preview.entries[event_entry].commands[command_index];
            let a = &command.arguments;
            let once = command.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
            let slam_at = if once { 2 } else { 3 };
            if !(once || command.key.eq_ignore_ascii_case("ACTIVATEPOI"))
                || !a.get(slam_at).is_some_and(|v| v.eq_ignore_ascii_case("GENERAL"))
                || !a.get(slam_at + 1).is_some_and(|v| v.eq_ignore_ascii_case("SLAM"))
            {
                continue;
            }
            if combat.slam.is_none() && live {
                let number = a.get(slam_at + 2).map_or(0.0, |v| tf_core::anim_config::number(v).unwrap_or(0.0));
                // The slot's activation takes a hit serial (slot+0x4c), carried into the request (+0xb6).
                let serial = combat.serial;
                combat.serial = combat.serial.wrapping_add(1);
                combat.slam = Some((tf_core::combat::SlamSlot::new(number), poi_id(&a[0])?, serial));
            }
        }
        // FINISHDAMAGE (action 14) and POLEATTACK (action 15) slots (melee-open-items.md 2.3-2.4).
        for &(event_entry, command_index, live) in &events {
            let command = &preview.entries[event_entry].commands[command_index];
            let once = command.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
            if !once && !command.key.eq_ignore_ascii_case("ACTIVATEPOI") {
                continue;
            }
            let a = &command.arguments;
            let at = if once { 2 } else { 3 };
            if !a.get(at).is_some_and(|v| v.eq_ignore_ascii_case("GENERAL")) || !live {
                continue;
            }
            match a.get(at + 1).map(|v| v.to_ascii_uppercase()).as_deref() {
                Some(kind @ ("USEALTERNATEANIM" | "USESTANDARDANIM")) => {
                    // 0x449c58: entry[g] = entry[g + 2] (alternate) / entry[g + 1] (standard) of the named
                    // group; applied by the actor tick on its preview.
                    if let Some(g) = a.get(at + 2) {
                        control.group_remap_events.push((g.to_ascii_lowercase(), kind == "USEALTERNATEANIM"));
                    }
                }
                Some("FINISHDAMAGE") => {
                    // The number and NODAMAGEOPP / NODAMAGECRE are parsed and never read.
                    combat.finish_tick = Some(combat.tick);
                }
                Some("POLEATTACK") => {
                    // Handler 0x449aa9: POI frame (rotated 180 about Y, which keeps its Y axis), P0 =
                    // translation, L = max(1, 2 x the held object's half length), P1 = P0 + L x Y axis.
                    let logical = poi_id(&a[0])?;
                    let m = preview.poi_matrix(logical)?;
                    let p0 = control.position + rotation * m.transform_point3(Vec3::ZERO);
                    let axis = (rotation * m.y_axis.truncate()).normalize_or_zero();
                    // Held entity bounding radius `[A+0x520]+0x10 -> +0x20` (0x4f3090).
                    let half = control.host_load.map(|o| o.half).or_else(|| control.prop_link.and_then(|(i, _, _)| props.props.get(i)).map(|p| p.bounding_radius)).unwrap_or(0.0);
                    let len = (2.0 * half).max(1.0);
                    let p1 = p0 + axis * len;
                    let num = |k: usize| a.get(at + 2 + k).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(0.0);
                    let serial = match combat.pole {
                        Some((.., tick, serial)) if tick + 1 >= combat.tick => serial,
                        _ => {
                            let serial = combat.serial;
                            combat.serial = combat.serial.wrapping_add(1);
                            serial
                        }
                    };
                    combat.pole = Some((p0, (p0 + p1) * 0.5, p1, [num(0), num(1), num(2)], combat.tick, serial));
                }
                Some(k @ ("STREAK1" | "STREAK2" | "STREAK3" | "STREAK4")) => {
                    // Handler 0x449843: kind 0x40a6f0 (BEGIN / START 0, END / FINISH 1, else 2); kind 0
                    // stores the start and activates, kind 1 the end, kind 2 nothing; mid always.
                    let i = usize::from(k.as_bytes()[6] - b'1');
                    let kind = match a.get(at + 2).map(|v| v.to_ascii_uppercase()).as_deref() {
                        Some("BEGIN") | Some("START") => 0,
                        Some("END") | Some("FINISH") => 1,
                        _ => 2,
                    };
                    let point = body_poi(&a[0])?;
                    let now = combat.tick;
                    let s = combat.streaks[i].get_or_insert((point, point, point, u64::MAX));
                    match kind {
                        0 => {
                            s.0 = point;
                            s.3 = now;
                        }
                        1 => {
                            s.1 = point;
                            s.3 = now;
                        }
                        _ => {}
                    }
                    s.2 = (s.0 + s.1) * 0.5;
                }
                Some("POLESTREAK") => {
                    // The pole handler: grip P0 and tip P1 = P0 + L x POI Y.
                    let logical = poi_id(&a[0])?;
                    let m = preview.poi_matrix(logical)?;
                    let p0 = control.position + rotation * m.transform_point3(Vec3::ZERO);
                    let axis = (rotation * m.y_axis.truncate()).normalize_or_zero();
                    let half = control.host_load.map(|o| o.half).or_else(|| control.prop_link.and_then(|(i, _, _)| props.props.get(i)).map(|p| p.bounding_radius)).unwrap_or(0.0);
                    combat.pole_streak = Some((p0, p0 + axis * (2.0 * half).max(1.0), combat.tick));
                }
                _ => {}
            }
        }
        // Streak draws 0x423870 first of the consumers: slots 16..20 live this tick or the next add a
        // ribbon node (POLESTREAK grip -> tip, STREAK mid -> end).
        let owner = (control.actor_index as u64) << 8;
        if let Some((p0, p1, tick)) = combat.pole_streak {
            if tick.wrapping_add(1) >= combat.tick && tick != u64::MAX {
                control.ribbon_calls.push((owner | 16, [p0, p1]));
                combat.ribbon_calls += 1;
            }
        }
        let streaks = combat.streaks;
        for (i, s) in streaks.iter().enumerate() {
            if let Some((_, end, mid, tick)) = *s {
                if tick != u64::MAX && tick + 1 >= combat.tick {
                    control.ribbon_calls.push((owner | (17 + i as u64), [mid, end]));
                    combat.ribbon_calls += 1;
                }
            }
        }
        // Area flag 0x446761: slot 13 SLAM or slot 14 FINISHDAMAGE live (this tick or the next).
        let finish_live = combat.finish_tick.is_some_and(|t| t + 1 >= combat.tick);
        let area_live = combat.slam.is_some() || finish_live;
        // POLEATTACK consumer 0x46bd04 (first of the attack consumers), only while holding: three
        // centres x0.8 / 0.9 / 1.0 of base radius 1.0, severity by the held size, MELEEWEAPON.
        if let Some((p0, mid, p1, params, tick, serial)) = combat.pole {
            if tick + 1 >= combat.tick && control.holding {
                let half = control.host_load.map(|o| o.half).or_else(|| control.prop_link.and_then(|(i, _, _)| props.props.get(i)).map(|p| p.bounding_radius)).unwrap_or(0.0);
                let size = (2.0 * half) as i32;
                let param = if size >= 7 { params[2] } else if size >= 3 { params[1] } else { params[0] };
                let level = (param as i32).clamp(0, 2);
                let base = if level == 2 { 2.0 } else { 1.0 };
                let scale = control.actor_scale.max(1e-6);
                let centres = [(p0, 0.8 * base * scale), (mid, 0.9 * base * scale), (p1, 1.0 * base * scale)];
                // Building row +0xa8 = the clamped severity (0x46bd04): rows 0..2 at level 1, one per centre.
                { let player = !control.ai; control.building_requests.extend(tf_core::building::melee(level, centres.iter().map(|c| c.0), serial, player)); }
                if area_live {
                    area_attack(&mut combat, level, &centres)?;
                } else {
                    let impact = ["IMPACT_MELEEWEAPON_MIN", "IMPACT_MELEEWEAPON_MED", "IMPACT_MELEEWEAPON_MAX"][level as usize];
                    let damage = *combat.impact_damage.as_ref().unwrap().get(impact).ok_or_else(|| format!("{impact} has no DAMAGE"))?;
                    if let Some((c0, _)) = centres.first() {
                        control.hit_sound_pending.insert(serial, (None, *c0, 0));
                    }
                    combat.knocks.push((serial, knock(&control, 100000.0), false));
                    for (center, radius) in centres {
                        let attack = SphereAttack { center, radius, damage, serial };
                        combat.npc_attacks.push((impact.to_string(), center, radius, serial, control.position));
                        let outcome = hit_neutral_target(&attack, &mut combat.target)?;
                        if matches!(outcome, HitOutcome::Applied { .. } | HitOutcome::NoDamage) {
                            control.fresh_hits.push((serial, center));
                        }
                        if let HitOutcome::Applied { damage, .. } = outcome {
                            combat.hits += 1;
                            combat.pole_hits += 1;
                            combat.damage += damage;
                            *combat.by_impact.entry(impact.to_string()).or_default() += 1;
                        }
                    }
                }
            }
        }
        // SHOOT consumer 0x46beaf (after POLEATTACK, before the fists; ironhide-shoot.md 3-5).
        let mut armed: Option<(bool, i32, Vec3, u16)> = None;
        let live_action = |name: &str| {
            events.iter().any(|&(e, i, live)| {
                let c = &preview.entries[e].commands[i];
                let once = c.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
                let at = if once { 2 } else { 3 };
                (once || c.key.eq_ignore_ascii_case("ACTIVATEPOI"))
                    && c.arguments.get(at).is_some_and(|v| v.eq_ignore_ascii_case("GENERAL"))
                    && c.arguments.get(at + 1).is_some_and(|v| v.eq_ignore_ascii_case(name))
                    && live
            })
        };
        for &(event_entry, command_index, live) in &events {
            let command = &preview.entries[event_entry].commands[command_index];
            let once = command.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
            let at = if once { 2 } else { 3 };
            let a = &command.arguments;
            if !(once || command.key.eq_ignore_ascii_case("ACTIVATEPOI"))
                || !a.get(at).is_some_and(|v| v.eq_ignore_ascii_case("GENERAL"))
                || !a.get(at + 1).is_some_and(|v| v.eq_ignore_ascii_case("SHOOT"))
                || !live
            {
                continue;
            }
            combat.shoot.runs += 1;
            // Parser 0x4255a0: severity name (0x40a560) or a number; two VFX names (missing = none).
            let level = match severity(a.get(at + 2)) {
                Ok(l) => l,
                Err(_) => a.get(at + 2).and_then(|v| tf_core::anim_config::number(v).ok()).map_or(0, |v| v as i32),
            };
            let vfx = |k: usize| a.get(at + k).filter(|v| v.to_ascii_uppercase().starts_with("VFX_")).cloned();
            let (first, second) = (vfx(3), vfx(4));
            let logical = poi_id(&a[0])?;
            let m = preview.poi_matrix(logical)?;
            let gun = control.position + rotation * m.transform_point3(Vec3::ZERO);
            let barrel = (rotation * m.z_axis.truncate()).normalize_or_zero();
            // Stage 1: the first fist / foot slot not live takes a copy of the SHOOT slot (the
            // activation's serial, this pass only).
            let slot = ["RIGHTFIST", "LEFTFIST", "RIGHTFOOT", "LEFTFOOT"].into_iter().find(|n| !live_action(n));
            match slot {
                Some(n) if armed.is_none() => {
                    let serial = combat.serial;
                    combat.serial = combat.serial.wrapping_add(2);
                    armed = Some((n.ends_with("FIST"), level, gun, serial));
                }
                Some(_) => {}
                None => combat.shoot.no_free_slot += 1,
            }
            if let Some(v) = &first {
                control.vfx_starts.push((v.clone(), gun));
                combat.shoot.muzzle_vfx += 1;
            }
            // Stage 2 only with a second VFX: actor proxies within 2.5 x 4 (+ the proxy size 4) of the
            // gun, kind 6, owner not the player; score dot(unit(p - V), V) with V = the player's
            // position (a shipped quirk, kept), strictly best over -1.
            let Some(second) = second else { continue };
            let player = proxies.0.iter().find(|(i, _)| *i == 0).map_or(control.position, |(_, p)| *p);
            let mut best = (-1.0f32, None);
            for &(i, p) in &proxies.0 {
                if i == 0 || (p - gun).length_squared() >= (10.0f32 + 4.0) * (10.0 + 4.0) {
                    continue;
                }
                let score = (p - player).normalize_or_zero().dot(player);
                if score > best.0 {
                    best = (score, Some(p));
                }
            }
            match best {
                (score, Some(p)) if score > 0.8 => {
                    // Snap branch: VFX and sounds only.
                    control.vfx_starts.push((second.clone(), p));
                    control.sound_requests_at.push(("wpn_ironhide_hvy_fire".into(), player));
                    control.sound_requests_at.push(("wpn_ironhide_hvy_explo".into(), p));
                    combat.shoot.snaps += 1;
                }
                _ => {
                    // Ray branch: Ironhide (category 7) aims along the gun POI's third row, others along
                    // the body's forward; 50 units through the world ray 0x621a90 with flags 8 and group mask 1
                    // (0x46c2e7 / 0x46c2f0 push mask 1 then flags 8): group 0 is the static level alone, so only
                    // level geometry stops it (COLL-11 corrected 2026-12-06: the earlier "mask 8 = props" read
                    // the flags as the mask).
                    let d = if control.category == 7 { barrel } else { rotation * Vec3::Z };
                    control.sound_requests_at.push(("wpn_ironhide_hvy_fire".into(), player));
                    combat.shoot.rays += 1;
                    match super::actors::course_ray_distance(gun, d.normalize_or_zero(), 50.0) {
                        Some(t) => {
                            // Blast at the hit, 5 below: impact IMPACT_INVALID (no damage), VFX, sound,
                            // and the heavy creature recoil sweep of radius 40 (owner excluded).
                            let c = gun + d * t - Vec3::Y * 5.0;
                            control.vfx_starts.push((second.clone(), c));
                            control.sfx_requests.push(("SFX_IRONHIDE_HEAVY_EXPLO".into(), c, 1.0));
                            let owner = Some(control.actor_index);
                            control.knocks_out.push(tf_core::damage::Knock { centre: c, radius: 40.0, heavy: true, owner });
                            // The request's area pass 0x507460 (COLL-11, ironhide-shoot.md 4.6): radius 40, Force
                            // 100000, physics scale 1.0, owner excluded: rigid bodies in range get f x 100000 x
                            // massClass x 0.05 (at most 5000 at the centre). The props host applies it.
                            control.blasts.push(super::shooting::Blast { probe: c, radius: 40.0, force: 100000.0, physics_scale: 1.0 });
                            combat.shoot.blasts += 1;
                        }
                        None => combat.shoot.ray_misses += 1,
                    }
                }
            }
        }
        // Slots written by the melee arms' clips.
        let mut arms: [Option<(Vec3, i32)>; 4] = [None; 4];
        for (index, part) in attachments.parts.iter().enumerate() {
            let child = &part.preview;
            if !part.active || part.retracting || child.entry_index.is_none() {
                continue;
            }
            let written = arm_slots(child.event_commands(false).into_iter().map(|(e, i, l)| (&child.entries[e].commands[i], l)))?;
            for (slot, hit) in written.into_iter().enumerate() {
                if let Some((poi, level)) = hit {
                    arms[slot] = Some((control.position + rotation * attachments.part_poi(&lib, &preview, index, poi)?, level));
                }
            }
        }
        for &(event_entry, command_index, live) in &events {
            let command = &preview.entries[event_entry].commands[command_index];
            let once = command.key.eq_ignore_ascii_case("ACTIVATEPOIONCE");
            if !once && !command.key.eq_ignore_ascii_case("ACTIVATEPOI") {
                continue;
            }
            // ACTIVATEPOIONCE has no end time: its arguments sit one place earlier (5 shipped fist
            // lines use it, melee-open-items.md 2.2).
            let shifted: Vec<String>;
            let a: &Vec<String> = if once {
                shifted = command.arguments.iter().take(2).cloned().chain(std::iter::once(String::new())).chain(command.arguments.iter().skip(2).cloned()).collect();
                &shifted
            } else {
                &command.arguments
            };
            if a.get(4).is_some_and(|v| matches!(v.to_ascii_uppercase().as_str(), "SLAM" | "FLAIL" | "FINISHDAMAGE" | "POLEATTACK" | "STREAK1" | "STREAK2" | "STREAK3" | "STREAK4" | "POLESTREAK" | "SHOOT")) {
                continue;
            }
            if a.len() < 5 {
                return Err(format!("Incomplete ACTIVATEPOI command: {}", a.join(" ")));
            }
            // Fist / foot events (actions 0..3, slots LEFTFIST A+0xf20 .. RIGHTFOOT A+0x1040; consumers
            // 0x46c463..0x46c865 handle all four the same way except force and hit-sound base, melee-open-items 2.2).
            // Other actions (effects such as the skid's 5-argument Sparks1/2) are counted, not hits.
            if !a[3].eq_ignore_ascii_case("GENERAL")
                || !matches!(a[4].to_ascii_uppercase().as_str(), "LEFTFIST" | "RIGHTFIST" | "LEFTFOOT" | "RIGHTFOOT")
                || a.len() > 7
            {
                combat.unsupported.insert(a.join(" "));
                continue;
            }
            if a.len() < 6 {
                return Err(format!("Hit ACTIVATEPOI without a severity: {}", a.join(" ")));
            }
            let level = match severity(a.get(5)) {
                Ok(level) => level,
                Err(e) => {
                    combat.unsupported.insert(e);
                    continue;
                }
            };
            if !live {
                continue;
            }
            let logical = super::selected(&lib)
                .directives
                .iter()
                .find(|r| {
                    r.directive.key.eq_ignore_ascii_case("DEFINEPOI")
                        && r.directive
                            .arguments
                            .first()
                            .is_some_and(|v| v.eq_ignore_ascii_case(&a[0]))
                })
                .and_then(|r| r.directive.arguments.get(1))
                .ok_or("Undefined attack POI")?
                .parse::<usize>()
                .map_err(|_| "Invalid POI ID")?;
            let local = preview.poi_position(logical)?;
            let center = control.position + Quat::from_rotation_y(control.heading) * local;
            combat.last_center = Some(center);
            let tick = combat.tick;
            let key = (lib.selected, event_entry, command_index);
            let slot = HIT_SLOTS.iter().position(|n| a[4].eq_ignore_ascii_case(n)).ok_or("Unknown hit slot")?;
            let (last, held) = combat.slots[slot];
            let serial = match combat.active.get(&key) {
                Some((last, serial)) if *last + 1 >= tick => *serial,
                // The arm had the slot already: the same hit goes on.
                _ if arms[slot].is_some() && last + 1 >= tick => held,
                _ => {
                    let serial = combat.serial;
                    combat.serial = combat.serial.wrapping_add(1);
                    serial
                }
            };
            combat.active.insert(key, (tick, serial));
            combat.slots[slot] = (tick, serial);
            if arms[slot].is_none() {
                strike(&mut combat, &mut control, slot < 2, level, center, serial, area_live)?;
            }
        }
        for (slot, hit) in arms.into_iter().enumerate() {
            let Some((center, level)) = hit else { continue };
            // Contiguous activity keeps the serial (0x422740).
            if combat.slots[slot].0 + 1 < combat.tick {
                combat.slots[slot].1 = combat.serial;
                combat.serial = combat.serial.wrapping_add(1);
            }
            combat.slots[slot].0 = combat.tick;
            combat.last_center = Some(center);
            let serial = combat.slots[slot].1;
            strike(&mut combat, &mut control, slot < 2, level, center, serial, area_live)?;
        }
        // The armed slot fires in the fist / foot consumers of this pass: one centre at the gun, the
        // SHOOT severity, force 40000 / 50000, the punch / kick sound family.
        if let Some((fist, level, center, serial)) = armed {
            if fist { combat.shoot.armed_fists += 1 } else { combat.shoot.armed_feet += 1 }
            strike(&mut combat, &mut control, fist, level, center, serial, area_live)?;
        }
        let body_commands: Vec<(&tf_core::Directive, bool)> = events.iter().map(|&(e, i, l)| (&preview.entries[e].commands[i], l)).collect();
        let mut flail = flail_events(&body_commands, &body_poi)?;
        for (index, part) in attachments.parts.iter().enumerate() {
            let child = &part.preview;
            let live = part.active && !part.retracting;
            if child.entry_index.filter(|_| live).is_none() {
                continue;
            }
            let child_commands: Vec<(&tf_core::Directive, bool)> = child.event_commands(false).into_iter().map(|(e, i, l)| (&child.entries[e].commands[i], l)).collect();
            let part_poi = |name: &str| -> Result<Vec3, String> { Ok(control.position + rotation * attachments.part_poi(&lib, &preview, index, name)?) };
            let part_events = flail_events(&child_commands, &part_poi)?;
            combat.part_flail_events += part_events.len();
            flail.extend(part_events);
        }
        let mut points: Vec<Vec3> = Vec::new();
        let mut flail_level = 0;
        let mut activate = false;
        for (kind, level, point) in flail {
            match kind {
                FlailKind::Reset => {
                    combat.flail_serial = combat.serial;
                    combat.serial = combat.serial.wrapping_add(1);
                }
                FlailKind::Start => points = vec![point],
                FlailKind::Mid => {
                    if points.len() < 3 {
                        points.push(point);
                    }
                }
                FlailKind::End | FlailKind::Solo => {
                    if kind == FlailKind::Solo {
                        points = vec![point];
                    } else if points.len() < 3 {
                        points.push(point);
                    }
                    flail_level = level;
                    activate = true;
                }
            }
        }
        if activate && !points.is_empty() {
            // Contiguous activation keeps the serial; after a gap a new one starts (0x422740).
            if combat.flail_tick + 1 < combat.tick {
                combat.flail_serial = combat.serial;
                combat.serial = combat.serial.wrapping_add(1);
            }
            combat.flail_tick = combat.tick;
            // Every radius x the actor scale A+0x500 (0x4466e0) [Observed].
            let scale = control.actor_scale.max(1e-6);
            let base = if flail_level == 2 || flail_level == 7 { 5.0 } else { 2.5 };
            // s and the extra centre use the body point 0x445460 (capsule centre A+0x920, 0x46c8e5), not the feet.
            let body = control.body_centre();
            let s = points.iter().map(|p| (*p - body).length()).fold(0.0f32, f32::max);
            let actor_radius = control.mover.map_or(1.0, |m| m.profile.radius);
            let mut centres: Vec<(Vec3, f32)> = points.iter().map(|p| (*p, base * scale)).collect();
            if s != 0.0 {
                centres.push((body, (s.min(actor_radius + 2.0) + 1.0) * scale));
            }
            // 0x46ca63..0x46ca9e: the player within 16 units of the attacker loses its post-hit invulnerability
            // (+0x498 = 0; the body +0xa8 bit 7 clear has no lab reader).
            match (control.ai, control.player_feet) {
                (false, _) => {
                    if let Some(v) = control.victim.as_mut() {
                        v.invulnerable = 0.0;
                    }
                }
                (true, Some(p)) if (p - control.position).length_squared() < 256.0 => control.player_invuln_clear = true,
                _ => {}
            }
            // More than one centre: MELEEWEAPON by severity.
            let impact = if centres.len() > 1 {
                match flail_level {
                    1 => "IMPACT_MELEEWEAPON_MED",
                    2 => "IMPACT_MELEEWEAPON_MAX",
                    _ => "IMPACT_MELEEWEAPON_MIN",
                }
            } else {
                melee_impact(flail_level)
            };
            let damage = *combat.impact_damage.as_ref().unwrap().get(impact).ok_or_else(|| format!("{impact} has no DAMAGE"))?;
            let serial = combat.flail_serial;
            combat.last_flail = centres.clone();
            // Building row +0xa8 = int(slot+0x40) (0x46ca0b..0x46ca1d), one request per centre (0x446c70 loop).
            { let player = !control.ai; control.building_requests.extend(tf_core::building::melee(flail_level, centres.iter().map(|c| c.0), serial, player)); }
            if area_live {
                area_attack(&mut combat, flail_level, &centres)?;
            } else {
                // Force 50000 (immediate at 0x46ca3d), sound base 0x4b (0x46ca53): a fresh contact plays the base row
                // (+ the MELEENORMAL / COMBO index for a single centre).
                combat.knocks.push((serial, knock(&control, 50000.0), true));
                if let Some((c0, _)) = centres.first() {
                    control.hit_sound_pending.insert(serial, (tf_core::audio::melee_hit_row(false, impact), *c0, 0));
                }
                for (center, radius) in centres {
                    let attack = SphereAttack { center, radius, damage, serial };
                    combat.npc_attacks.push((impact.to_string(), center, radius, serial, control.position));
                    let outcome = hit_neutral_target(&attack, &mut combat.target)?;
                    if matches!(outcome, HitOutcome::Applied { .. } | HitOutcome::NoDamage) {
                        control.fresh_hits.push((serial, center));
                    }
                    if let HitOutcome::Applied { damage, .. } = outcome {
                        combat.hits += 1;
                        combat.damage += damage;
                        *combat.by_impact.entry(impact.to_string()).or_default() += 1;
                    }
                }
            }
        }
        if let Some((mut slot, poi, slam_serial)) = combat.slam.take() {
            let airborne = control.mover.is_some_and(|m| !m.support.supported);
            let bone = preview.poi_bone_position(poi)?;
            match slot.tick(airborne, bone.y) {
                tf_core::combat::SlamStep::Wait => combat.slam = Some((slot, poi, slam_serial)),
                tf_core::combat::SlamStep::Expired => combat.slams_expired += 1,
                tf_core::combat::SlamStep::Fire => {
                    combat.slams_fired += 1;
                    let centre = control.position + Quat::from_rotation_y(control.heading) * bone;
                    let radius = slot.radius(control.actor_scale.max(1e-6));
                    let impact = slot.impact();
                    combat.last_center = Some(centre);
                    // Sample H2H_Punch_Lg at the actor.
                    control.sound_requests.push("H2H_Punch_Lg".into());
                    // PunchFloor1 particle (0x5dce50) and VFX_FLOOR_SLAM (0x33) at the centre; the
                    // ground decal and building damage are not drawn (counted).
                    control.particle_starts.push(super::actor::Fx::burst("PunchFloor1", centre));
                    control.vfx_starts.push(("VFX_FLOOR_SLAM".into(), centre));
                    // Ground decal 0x46cee4: size 4 + severity (only with PunchFloor1 resolved, as here).
                    control.decal_requests.push((centre, 4.0 + f32::from(slot.severity)));
                    // Building row 6 (level 2) at the centre (general-events.md SLAM step 4).
                    { let player = !control.ai; control.building_requests.extend(tf_core::building::melee(tf_core::building::SLAM_ROW, [centre], slam_serial, player)); }
                    combat.npc_area.push((impact.to_string(), centre, radius));
                    let damage = *combat.impact_damage.as_ref().unwrap().get(impact).ok_or_else(|| format!("{impact} has no DAMAGE"))?;
                    let t = &mut combat.target;
                    let d = ((t.center - centre).length() - t.radius).max(0.0);
                    if tf_core::combat::area_reach(d, t.radius, radius).is_some() && t.health > 0.0 {
                        let dealt = damage * t.susceptibility;
                        t.health -= dealt;
                        combat.hits += 1;
                        combat.damage += dealt;
                        *combat.by_impact.entry(impact.to_string()).or_default() += 1;
                    }
                }
            }
        }
        Ok(())
    })();
    if let Err(error) = result {
        combat.error = Some(error);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(text: &str) -> tf_core::Directive {
        tf_core::directives(text).remove(0)
    }

    #[test]
    fn melee_arm_clips_write_the_fist_and_foot_slots() {
        let lines = [
            line("ActivatePOI blade 10/13 13/13 General LeftFoot NORMALMED"),
            line("ActivatePOI top 0 1 General LEFTFIST SLAMMAX"),
            line("ActivatePOI low 0 1 General LEFTFIST SLAMMIN"),
            line("ActivatePOI blade 0 1 General RightFoot COMBOMED"),
            line("ActivatePOIOnce none 1 General Transform LeftArm Normal"),
            line("ActivatePOI blade 0 1 General FLAIL solo NORMALMAX"),
        ];
        // All live but the right foot's; the later of two writers has the slot.
        let slots = arm_slots(lines.iter().enumerate().map(|(i, l)| (l, i != 3))).unwrap();
        assert_eq!(slots, [Some(("low", 0)), None, Some(("blade", 1)), None]);
        // A bare number is a severity too; 3 has no impact of its own.
        let odd = line("ActivatePOI blade 0 1 General Leftfoot 3");
        assert_eq!(arm_slots([(&odd, true)].into_iter()).unwrap()[2], Some(("blade", 3)));
        assert_eq!(melee_impact(3), "IMPACT_MELEENORMAL_MIN");
    }
}
