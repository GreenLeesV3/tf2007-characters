//! A real level's collision in the testbed (research/notes/kd-terrain.md): `TF_LEVEL=<folder>`
//! (e.g. `demotranquility`, The Suburbs) loads the static kind-5 meshes of the level's NEXTGEN
//! scenes (the set the PC build plays, live-matched bit for bit) and hosts them for the player's
//! solver, the climb wall probes, the camera and AI rays (lab frame: `StaticWorld::from_kd_mirrored_z`)
//! and for the rigid-body engine (cars, props: native frame). The collision mesh is drawn coloured
//! by terrain class. `TF_LEVEL_SPAWN=x,y,z` places the player at a native capsule centre (default:
//! the level's live start).
//!
//! LAB: the level's visual meshes, props, destructible buildings, AI and scripts are not loaded; the
//! building records the climb needs are the lab's single intact one (course::LabWalls).
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use std::sync::{Arc, RwLock};
use tf_core::solver::{CHARACTER_QUERY_MASK, StaticWorld};
use tf_core::vehicle_dress::Detail;
use tf_formats::nu20::{dyno, kd_terrain};
use tf_source::GameSource;

pub struct Level {
    pub name: String,
    /// Lab frame (z mirrored), for the character solver and the lab's rays.
    pub lab: Arc<StaticWorld>,
    /// Native frame static triangles for the rigid-body engine (real internal-edge bits).
    pub soup: Arc<tf_core::physics::host::TriangleSoup>,
    pub meshes: Vec<String>,
    /// Static kind-5 primitives with a local matrix (not hosted; counted and printed at load).
    #[allow(dead_code)]
    pub skipped_transformed: usize,
    /// Supplied by a host game ([`set_host`]), not read from the install.
    pub host: bool,
}

static LEVEL: RwLock<Option<Arc<Level>>> = RwLock::new(None);

pub fn requested() -> Option<String> {
    std::env::var("TF_LEVEL").ok().filter(|s| !s.trim().is_empty())
}

/// The level object's id `[0x7186c0]+0xc` is 5 (Barricade's 600-HP boss window, 0x40e490): The Last Stand,
/// levels\city [Observed live 2026-12-02: city 5, demotranquility 10, qatar 16]. The lab (no level) has none.
pub fn level_id_5() -> bool {
    requested().is_some_and(|l| l.trim().eq_ignore_ascii_case("city"))
}

/// The level name [0x7183a8]+0 equals "Qatar" (0x686308, case-insensitive compare 0x65e9a0): the camera's category-3
/// (BumbleBee) vehicle profile is then Blackout's heli 0x71af50 (camera.md 2.2). The hosted level is levels\qatar.
pub fn level_qatar() -> bool {
    requested().is_some_and(|l| l.trim().eq_ignore_ascii_case("qatar"))
}

pub fn active() -> Option<Arc<Level>> {
    LEVEL.read().unwrap().clone()
}

/// Forgets the hosted level (a new session starts on flat ground).
pub(crate) fn clear() {
    *LEVEL.write().unwrap() = None;
}

/// Hosts another game's static triangles as the level (host::set_world resets the caches built from the old one).
pub(crate) fn set_host(name: &str, tris: &[super::host::Triangle]) {
    let (lab, soup) = super::host::worlds(tris);
    *LEVEL.write().unwrap() =
        Some(Arc::new(Level { name: name.into(), lab: Arc::new(lab), soup: Arc::new(soup), meshes: Vec::new(), skipped_transformed: 0, host: true }));
}

/// The world the lab's rays and the camera test: the level when one is loaded.
pub fn lab_world() -> Option<Arc<StaticWorld>> {
    active().map(|l| l.lab.clone())
}

/// Loads `TF_LEVEL` (call once at startup, before any world is used). Errors are fatal: a requested
/// level that cannot be hosted must not silently fall back to the lab course.
pub fn init(source: &GameSource) -> anyhow::Result<()> {
    let Some(name) = requested() else { return Ok(()) };
    let (scenes, _missing) = tf_source::scenes::scene_paths(source, &name, Detail::High)?;
    let mut terrains = Vec::new();
    let mut labels = Vec::new();
    let mut skipped_transformed = 0;
    for s in &scenes {
        let data = source.read(s)?;
        let Some(m) = kd_terrain::parse(&data).map_err(anyhow::Error::msg)? else { continue };
        let Some(block) = dyno::parse(&data).map_err(anyhow::Error::msg)? else { continue };
        for p in block.primitives.iter().filter(|p| p.body.is_none() && p.kind == 5) {
            let Some(k) = p.mesh else { continue };
            if p.matrix.is_some() {
                skipped_transformed += 1;
                continue;
            }
            labels.push(format!("{s}#{k}"));
            terrains.push(Arc::new(m.table[usize::from(k)].clone()));
        }
        if let Some(t) = m.static_shape {
            labels.push(format!("{s}#static"));
            terrains.push(Arc::new(t));
        }
    }
    anyhow::ensure!(!terrains.is_empty(), "level {name}: no static collision meshes");
    let lab = StaticWorld::from_kd_mirrored_z(terrains.clone(), CHARACTER_QUERY_MASK);
    let native = StaticWorld::from_kd(terrains, CHARACTER_QUERY_MASK);
    let tris = native
        .triangles
        .iter()
        .enumerate()
        .map(|(i, t)| tf_core::physics::host::Tri::new(t.vertices.map(|v| v.to_array()), native.node_words(i).0).with_class(native.class(i).unwrap_or(0)))
        .collect();
    println!(
        "TF_LEVEL {name}: {} static meshes ({}), {} triangles, {skipped_transformed} transformed static meshes skipped",
        labels.len(),
        labels.join(", "),
        lab.triangles.len()
    );
    let soup = Arc::new(tf_core::physics::host::TriangleSoup { tris, ..default() });
    *LEVEL.write().unwrap() = Some(Arc::new(Level { name, lab: Arc::new(lab), soup, meshes: labels, skipped_transformed, host: false }));
    Ok(())
}

/// The player's start as a lab-frame foot point (centre offset 2.30375: BumbleBee's TERRINFO).
pub fn spawn_foot() -> Option<Vec3> {
    let level = active()?;
    let centre = std::env::var("TF_LEVEL_SPAWN")
        .ok()
        .and_then(|v| {
            let p: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            (p.len() == 3).then(|| Vec3::new(p[0], p[1], p[2]))
        })
        .or_else(|| match level.name.to_ascii_lowercase().as_str() {
            // Live start of The Suburbs (research/captures/live/terrain1.jsonl, first sample).
            "demotranquility" | "tranquility2" => Some(Vec3::new(245.9, 19.766_575, 238.8)),
            _ => None,
        })?;
    Some(Vec3::new(centre.x, centre.y - 2.30375, -centre.z))
}

fn class_colour(class: u8) -> [f32; 4] {
    // Terrain classes (0x681f04: Unused, Tarmac, Grass, Sand, Mud, Building; 6 / 7 / 0x80 unnamed).
    let c: [f32; 3] = match class {
        1 => [0.20, 0.21, 0.23],
        2 => [0.16, 0.30, 0.13],
        3 => [0.46, 0.40, 0.26],
        4 => [0.30, 0.22, 0.14],
        5 => [0.47, 0.36, 0.27],
        6 => [0.26, 0.31, 0.40],
        7 => [0.38, 0.24, 0.32],
        _ => [0.33, 0.33, 0.33],
    };
    [c[0], c[1], c[2], 1.0]
}

/// Draws the level's collision mesh (flat-shaded, coloured by terrain class) under the course root
/// (display scale and the lab's 0.4 offset, like the actor).
pub fn spawn_visual(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut materials: ResMut<Assets<StandardMaterial>>) {
    let Some(level) = active() else { return };
    let w = &level.lab;
    let (mut positions, mut normals, mut colours) = (Vec::new(), Vec::new(), Vec::new());
    for (i, t) in w.triangles.iter().enumerate() {
        let [a, b, c] = t.vertices;
        let n = (b - a).cross(c - a).normalize_or_zero();
        let colour = class_colour(w.class(i).unwrap_or(0));
        for v in [a, b, c] {
            positions.push(v.to_array());
            normals.push(n.to_array());
            colours.push(colour);
        }
    }
    let count = positions.len() as u32;
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32((0..count).collect()));
    commands.spawn((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial { base_color: Color::WHITE, cull_mode: None, perceptual_roughness: 0.9, ..default() })),
        Transform::from_xyz(0.0, 0.4, 0.0),
        super::course::CourseRoot,
    ));
}

/// Places the player at the level's spawn (applied when control is enabled; a scenario's own teleport
/// replaces it).
pub fn place_player(mut control: ResMut<super::actor::Control>) {
    if let Some(foot) = spawn_foot() {
        control.teleport = Some(foot);
    }
}
