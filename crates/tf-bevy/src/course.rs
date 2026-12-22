//! Synthetic collision course for the native solver (lab level, not a game level).
//! One definition feeds both the solver's static triangles and the visible meshes.
//! Lanes sit to the right of the start area (camera-right), facing camera-forward, so
//! the existing scenarios never reach them. Expected outcomes come from the native
//! suite (character-solver.md section 12).
use super::LabCamera;
use crate::actor::Control;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use tf_core::solver::{StaticWorld, Triangle};

/// Camera-forward and camera-right on the ground plane for the default lab camera
/// (25,15,30) looking at (-6,5,0): W walks along FORWARD, D along RIGHT.
pub fn forward() -> Vec3 {
    Vec3::new(-31.0, 0.0, -30.0).normalize()
}
pub fn right() -> Vec3 {
    forward().cross(Vec3::Y).normalize()
}

pub const LANES: [&str; 7] = ["ramp20", "ramp44", "ramp46", "step0.3", "step0.5", "step1.0", "wall"];
pub const FEATURE_START: f32 = 12.0;
pub const WALL_FACE: f32 = 15.0;

pub fn lane_origin(lane: usize) -> Vec3 {
    right() * (60.0 + 18.0 * lane as f32)
}

fn tri(a: Vec3, b: Vec3, c: Vec3, outward: Vec3) -> Triangle {
    let n = (b - a).cross(c - a);
    let vertices = if n.dot(outward) >= 0.0 { [a, b, c] } else { [a, c, b] };
    Triangle { vertices, surface: None }
}

fn quad(out: &mut Vec<Triangle>, q: [Vec3; 4], outward: Vec3) {
    out.push(tri(q[0], q[1], q[2], outward));
    out.push(tri(q[0], q[2], q[3], outward));
}

/// Lane-local (u forward, y up, v right) to lab coordinates.
fn lab(lane: usize, u: f32, y: f32, v: f32) -> Vec3 {
    lane_origin(lane) + forward() * u + right() * v + Vec3::Y * y
}

fn block(out: &mut Vec<Triangle>, lane: usize, u: [f32; 2], y: [f32; 2], v: [f32; 2]) {
    let p = |a: usize, b: usize, c: usize| lab(lane, u[a], y[b], v[c]);
    let (f, r) = (forward(), right());
    quad(out, [p(0, 1, 0), p(1, 1, 0), p(1, 1, 1), p(0, 1, 1)], Vec3::Y);
    quad(out, [p(0, 0, 0), p(0, 1, 0), p(0, 1, 1), p(0, 0, 1)], -f);
    quad(out, [p(1, 0, 0), p(1, 1, 0), p(1, 1, 1), p(1, 0, 1)], f);
    quad(out, [p(0, 0, 0), p(1, 0, 0), p(1, 1, 0), p(0, 1, 0)], -r);
    quad(out, [p(0, 0, 1), p(1, 0, 1), p(1, 1, 1), p(0, 1, 1)], r);
}

fn ramp(out: &mut Vec<Triangle>, lane: usize, degrees: f32) {
    let (u0, length, half) = (FEATURE_START, 20.0, 6.0);
    let h = length * degrees.to_radians().tan();
    let u1 = u0 + length;
    let up = (Vec3::Y - forward() * degrees.to_radians().tan()).normalize();
    quad(out, [lab(lane, u0, 0.0, -half), lab(lane, u1, h, -half), lab(lane, u1, h, half), lab(lane, u0, 0.0, half)], up);
    for v in [-half, half] {
        out.push(tri(lab(lane, u0, 0.0, v), lab(lane, u1, 0.0, v), lab(lane, u1, h, v), right() * v.signum()));
    }
    block(out, lane, [u1, u1 + 8.0], [0.0, h], [-half, half]);
}

/// Floor (the two-triangle oracle floor) plus every lane feature, in host list order.
pub fn triangles() -> Vec<Triangle> {
    // Tiled floor, large enough for flight tests. Native GJK stops early on very large
    // triangles (character-solver.md 7: sinking drift), which real levels' small triangles
    // avoid; 50-unit tiles keep the lab floor in that regime.
    let (extent, tile) = (2000.0, 50.0);
    let mut out = Vec::new();
    let n = (2.0 * extent / tile) as i32;
    for i in 0..n {
        for k in 0..n {
            // Offset so the spawn (origin) lies inside a triangle, 15 units from any edge or
            // diagonal: shared edges are where the native GJK drift appears.
            let (x0, z0) = (-extent + 15.0 + i as f32 * tile, -extent + 35.0 + k as f32 * tile);
            let (x1, z1) = (x0 + tile, z0 + tile);
            out.push(tri(Vec3::new(x0, 0.0, z0), Vec3::new(x0, 0.0, z1), Vec3::new(x1, 0.0, z1), Vec3::Y));
            out.push(tri(Vec3::new(x0, 0.0, z0), Vec3::new(x1, 0.0, z1), Vec3::new(x1, 0.0, z0), Vec3::Y));
        }
    }

    ramp(&mut out, 0, 20.0);
    ramp(&mut out, 1, 44.0);
    ramp(&mut out, 2, 46.0);
    for (lane, height) in [(3, 0.3), (4, 0.5), (5, 1.0)] {
        block(&mut out, lane, [FEATURE_START, FEATURE_START + 20.0], [0.0, height], [-6.0, 6.0]);
    }
    block(&mut out, 6, [WALL_FACE, WALL_FACE + 2.0], [0.0, 10.0], [-7.0, 7.0]);
    tower(&mut out);
    // Climb lane (after every other feature so its triangles form one index range): a block
    // whose faces are terrain class 5 (Building, climbable), with a flat top to vault onto.
    block(&mut out, CLIMB_LANE, [WALL_FACE, WALL_FACE + 10.0], [0.0, CLIMB_HEIGHT], [-7.0, 7.0]);
    out
}

/// LAB air-collision tower (VEH-18): 40 x 40 m, 150 m tall, TOWER_DISTANCE out on the side away from the lanes
/// (camera-left), beyond every other scenario's reach. Aircraft hold 20 m above the probed ground and the player
/// probe ray starts 50 m above P, so the 10 m lab walls are climbed over; this face is met head-on.
pub const TOWER_DISTANCE: f32 = 600.0;

pub fn tower_center() -> Vec3 {
    -right() * TOWER_DISTANCE
}

fn tower(out: &mut Vec<Triangle>) {
    // The block helper in a frame whose u axis points from the origin to the tower.
    let (u, v) = (-right(), forward());
    let c = tower_center();
    let p = |a: f32, y: f32, b: f32| c + u * a + v * b + Vec3::Y * y;
    let (a, h) = (20.0, 150.0);
    quad(out, [p(-a, h, -a), p(a, h, -a), p(a, h, a), p(-a, h, a)], Vec3::Y);
    quad(out, [p(-a, 0.0, -a), p(-a, h, -a), p(-a, h, a), p(-a, 0.0, a)], -u);
    quad(out, [p(a, 0.0, -a), p(a, h, -a), p(a, h, a), p(a, 0.0, a)], u);
    quad(out, [p(-a, 0.0, -a), p(a, 0.0, -a), p(a, h, -a), p(-a, h, -a)], -v);
    quad(out, [p(-a, 0.0, a), p(a, 0.0, a), p(a, h, a), p(-a, h, a)], v);
}

pub const CLIMB_LANE: usize = 7;
pub const CLIMB_HEIGHT: f32 = 14.0;

/// Triangle indices of the climb lane (terrain class 5 = Building in the lab world).
pub fn climbable_range() -> std::ops::Range<usize> {
    static RANGE: std::sync::OnceLock<std::ops::Range<usize>> = std::sync::OnceLock::new();
    RANGE
        .get_or_init(|| {
            let n = triangles().len();
            n - 10..n
        })
        .clone()
}

/// LAB wall host: rays against the static triangles; the climb lane is terrain class 5 (Building).
pub struct LabWalls<'a> {
    pub world: &'a StaticWorld,
}

impl tf_core::climb::WallHost for LabWalls<'_> {
    fn ray(&mut self, origin: Vec3, dir: Vec3, length: f32) -> Option<tf_core::climb::WallHit> {
        let end = origin + dir * length;
        let (lo, hi) = (origin.min(end) - Vec3::splat(1e-3), origin.max(end) + Vec3::splat(1e-3));
        let climbable = climbable_range();
        let mut best: Option<(f32, tf_core::climb::WallHit)> = None;
        for i in self.world.query(lo, hi) {
            let t = &self.world.triangles[i];
            let [a, b, c] = t.vertices;
            if a.max(b).max(c).cmplt(lo).any() || a.min(b).min(c).cmpgt(hi).any() {
                continue;
            }
            // Moller-Trumbore.
            let (e1, e2) = (b - a, c - a);
            let p = dir.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-8 {
                continue;
            }
            let inv = 1.0 / det;
            let s = origin - a;
            let u = s.dot(p) * inv;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = s.cross(e1);
            let v = dir.dot(q) * inv;
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let d = e2.dot(q) * inv;
            if d < 0.0 || d > length || best.is_some_and(|(bd, _)| bd <= d) {
                continue;
            }
            // One-sided (0x6390b0): the level has inner faces a hand's width in front of a wall.
            let normal = e1.cross(e2).normalize_or_zero();
            if normal.dot(dir) >= 0.0 {
                continue;
            }
            // Terrain class: a level's surface record (+0x14); in the lab the climb lane's faces are
            // Building (5), the rest Tarmac (1) [LAB].
            let kind = match self.world.class(i) {
                Some(c) => u16::from(c),
                None if climbable.contains(&i) => tf_core::climb::TERRAIN_BUILDING,
                None => 1,
            };
            best = Some((d, tf_core::climb::WallHit { point: origin + dir * d, normal, kind }));
        }
        best.map(|(_, h)| h)
    }
    /// LAB: one intact destructible-building record stands for the climb lane (the native probe
    /// needs a level with building records; the lab has no building system).
    fn building(&mut self, _point: Vec3) -> Option<tf_core::climb::Building> {
        Some(0)
    }
    /// LAB: nothing in the lab is destroyed (no blast damage on buildings).
    fn destroyed(&mut self, _building: tf_core::climb::Building, _point: Vec3) -> bool {
        false
    }
}

/// The static world: a loaded level (level.rs), else the lab course.
pub fn world() -> StaticWorld {
    if let Some(w) = super::level::lab_world() {
        return (*w).clone();
    }
    StaticWorld::new(triangles())
}

/// The lab course plus the neutral combat target as a solid (LAB: the native target is a physical
/// object that stops a lunging attacker; an icosphere of the target radius stands in for it).
pub fn world_with_target(center: Vec3, radius: f32) -> StaticWorld {
    world_with_spheres(&[(center, radius)])
}

/// The lab course plus solid icospheres (the neutral target, the lab NPC's body). A host game has none.
pub fn world_with_spheres(spheres: &[(Vec3, f32)]) -> StaticWorld {
    if !crate::lab() {
        return world();
    }
    if let Some(w) = super::level::lab_world() {
        // The level's kd meshes plus the spheres as extra list triangles [LAB: natively other bodies
        // are the solver's dynamic candidates].
        let mut w = (*w).clone();
        for &(center, radius) in spheres {
            w.triangles.extend(icosphere(center, radius));
        }
        return w;
    }
    let mut all = triangles();
    for &(center, radius) in spheres {
        all.extend(icosphere(center, radius));
    }
    StaticWorld::new(all)
}

fn icosphere(center: Vec3, radius: f32) -> Vec<Triangle> {
    let mut all = Vec::new();
    // Octahedron subdivided twice, projected onto the sphere, outward winding.
    let mut faces: Vec<[Vec3; 3]> = Vec::new();
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    for (a, b, c) in [(x, y, z), (y, -x, z), (-x, -y, z), (-y, x, z), (y, x, -z), (-x, y, -z), (-y, -x, -z), (x, -y, -z)] {
        faces.push([a, b, c]);
    }
    for _ in 0..2 {
        faces = faces
            .into_iter()
            .flat_map(|[a, b, c]| {
                let (ab, bc, ca) = ((a + b).normalize(), (b + c).normalize(), (c + a).normalize());
                [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
            })
            .collect();
    }
    for [a, b, c] in faces {
        let v = [a, b, c].map(|p| center + p * radius);
        // Keep the course's outward convention: (v1 - v0) x (v2 - v0) points away from the centre.
        let n = (v[1] - v[0]).cross(v[2] - v[0]);
        let tri = if n.dot(v[0] - center) >= 0.0 { v } else { [v[0], v[2], v[1]] };
        all.push(Triangle { vertices: tri, surface: None });
    }
    all
}

#[derive(Component)]
pub struct CourseRoot;

pub fn spawn_visual(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if super::level::active().is_some() {
        return;
    }
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    for t in triangles().iter().filter(|t| t.vertices.iter().any(|v| v.y != 0.0)) {
        let n = (t.vertices[1] - t.vertices[0]).cross(t.vertices[2] - t.vertices[0]).normalize();
        for v in t.vertices {
            positions.push(v.to_array());
            normals.push(n.to_array());
        }
    }
    let count = positions.len() as u32;
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_indices(Indices::U32((0..count).collect()));
    commands.spawn((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.32, 0.36, 0.4),
            cull_mode: None,
            ..default()
        })),
        Transform::from_xyz(0.0, 0.4, 0.0),
        CourseRoot,
    ));
}

/// Keep the course at the controlled character's display scale.
pub fn scale_visual(control: Res<Control>, mut roots: Query<&mut Transform, (With<CourseRoot>, Without<LabCamera>)>) {
    if control.scale_factor() > 0.0 {
        for mut t in &mut roots {
            t.scale = Vec3::splat(control.scale_factor());
        }
    }
}

fn mirror_z(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, -v.z)
}

/// The lab course as static triangles of the game's rigid-body engine (props and the car body).
pub fn physics_soup() -> std::sync::Arc<tf_core::physics::host::TriangleSoup> {
    if let Some(level) = super::level::active() {
        return level.soup.clone();
    }
    static SOUP: std::sync::OnceLock<std::sync::Arc<tf_core::physics::host::TriangleSoup>> = std::sync::OnceLock::new();
    SOUP.get_or_init(|| build_physics_soup().into()).clone()
}

/// The lab course in the native frame (z mirrored, winding swapped so the one-sided fronts stay up),
/// with edges shared by coplanar neighbours marked internal [host rule, physics-contacts.md 3.4].
fn build_physics_soup() -> tf_core::physics::host::TriangleSoup {
    let tris: Vec<[Vec3; 3]> = world().triangles.into_iter().map(|t| [mirror_z(t.vertices[0]), mirror_z(t.vertices[2]), mirror_z(t.vertices[1])]).collect();
    let normal = |t: &[Vec3; 3]| (t[1] - t[0]).cross(t[2] - t[1]).normalize_or_zero();
    let key = |a: Vec3, b: Vec3| {
        let q = |v: Vec3| (v * 1000.0).round().as_ivec3();
        let (x, y) = (q(a), q(b));
        if (x.x, x.y, x.z) < (y.x, y.y, y.z) { (x, y) } else { (y, x) }
    };
    let mut edges: std::collections::HashMap<(IVec3, IVec3), Vec<usize>> = std::collections::HashMap::new();
    for (i, t) in tris.iter().enumerate() {
        for e in 0..3 {
            edges.entry(key(t[e], t[(e + 1) % 3])).or_default().push(i);
        }
    }
    let tris = tris
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let mut bits = 0u8;
            for e in 0..3 {
                let shared = &edges[&key(t[e], t[(e + 1) % 3])];
                if shared.iter().any(|&j| j != i && normal(&tris[j]).dot(normal(t)) > 0.9999) {
                    bits |= 1 << e;
                }
            }
            tf_core::physics::host::Tri::new([t[0].to_array(), t[1].to_array(), t[2].to_array()], bits)
        })
        .collect();
    tf_core::physics::host::TriangleSoup { tris, ..Default::default() }
}

#[cfg(test)]
mod wall_tests {
    use super::*;
    use tf_core::climb::WallHost;

    /// A face seen from behind must not hide the climbable wall just past it (The Suburbs, live attach
    /// at session row 3405: a class-0 inner face 0.3 m in front of the class-5 wall).
    #[test]
    fn wall_rays_pass_through_back_faces() {
        let world = StaticWorld::new(vec![
            tri(Vec3::new(1.0, -5.0, -5.0), Vec3::new(1.0, 5.0, 0.0), Vec3::new(1.0, -5.0, 5.0), Vec3::X),
            tri(Vec3::new(1.5, -5.0, -5.0), Vec3::new(1.5, 5.0, 0.0), Vec3::new(1.5, -5.0, 5.0), Vec3::NEG_X),
        ]);
        let hit = LabWalls { world: &world }.ray(Vec3::ZERO, Vec3::X, 2.0).expect("the front face");
        assert!((hit.point.x - 1.5).abs() < 1e-5 && hit.normal.x < -0.99, "{hit:?}");
        assert!(LabWalls { world: &world }.ray(Vec3::X * 3.0, Vec3::NEG_X, 1.8).is_none());
    }
}
