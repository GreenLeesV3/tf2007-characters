//! Static-world sphere sweep 0x635f80 -> 0x62c950 -> 0x638d60 -> 0x631320 (camera.md "CAM-2 eye sweep").
//!
//! A one-sided analytic swept sphere against each triangle: the face plane, then only the feature of the
//! contact point's Voronoi region (vertex = ray vs sphere, edge = ray vs the INFINITE cylinder about the edge
//! line). Returns the centre's travel along the direction to first contact, in (lo, len]: 0 when the start
//! already overlaps a face band, down to -r when it overlaps an edge or vertex. Back faces and parallel motion
//! miss. The vertex-A region tests the sphere around v1, not v0 (0x6315f8): a native slip, kept.
//! The per-triangle test follows the native operation order (dots (z + y) + x, the full quadratic in 0x63efa0, the
//! half-B form times 1 / A in 0x63f0c0) and matches the game's own 0x631320 on all 1032 emulator vectors
//! (`tf-tool sweep-triangle-replay research/reports/native-sweep-triangle.json`, camera.md "CAM-2 0x631320
//! vectors") [EMU]. The static sweep [`static_sweep`] follows the gather / mesh order / tie rules of 0x635f80 /
//! 0x62c950 / 0x638d60 and matches the game's own sweep on all 863 emulator sweeps over 38 natively built worlds
//! (`tf-tool static-sweep-replay research/reports/native-static-sweep.json`, camera.md "CAM-2 static sweep gather and
//! ties (2026-12-02)") [EMU].
use glam::Vec3;

use crate::solver::StaticWorld;

const MISS: f32 = -f32::MAX;

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x - b.x, a.y - b.y, a.z - b.z)
}

/// 0x6124f0: a x b.
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

/// (x + y) + z.
fn dot_xyz(a: Vec3, b: Vec3) -> f32 {
    (a.x * b.x + a.y * b.y) + a.z * b.z
}

/// (z + y) + x: 0x631320's inline dots.
fn dot_zyx(a: Vec3, b: Vec3) -> f32 {
    (a.z * b.z + a.y * b.y) + a.x * b.x
}

/// (z + x) + y: 0x63efa0's m.d.
fn dot_zxy(a: Vec3, b: Vec3) -> f32 {
    (a.z * b.z + a.x * b.x) + a.y * b.y
}

/// 0x612700: v * (1 / sqrt((x x + y y) + z z)), 0 when the length is not > 0.
fn normalize(v: Vec3) -> Vec3 {
    let sq = dot_xyz(v, v);
    let len = if sq >= 0.0 { sq.sqrt() } else { 0.0 };
    let inv = if len > 0.0 { 1.0 / len } else { 0.0 };
    Vec3::new(inv * v.x, inv * v.y, inv * v.z)
}

/// Ray vs sphere 0x63efa0: the full quadratic (a = d.d), the smaller root, or MISS.
fn ray_sphere(o: Vec3, d: Vec3, p: Vec3, r: f32) -> f32 {
    let m = sub(o, p);
    let a = dot_xyz(d, d);
    let b = dot_zxy(m, d) * 2.0;
    let c = dot_zyx(m, m) - r * r;
    let disc = b * b - (c * a) * 4.0;
    if disc < 0.0 {
        return MISS;
    }
    let sq = disc.sqrt();
    let two_a = a + a;
    let (t2, t1) = ((sq - b) / two_a, (-b - sq) / two_a);
    if t2 < t1 { t2 } else { t1 }
}

/// Ray vs the infinite cylinder of radius `r` about the line a-b 0x63f0c0: the half-B quadratic on (e x m), (e x d),
/// the roots times 1 / A, the smaller kept, or MISS.
fn ray_cylinder(o: Vec3, d: Vec3, a: Vec3, b: Vec3, r: f32) -> f32 {
    let e = sub(b, a);
    let m = sub(o, a);
    let em = cross(e, m);
    let ed = cross(e, d);
    let qa = dot_zyx(ed, ed);
    let qb = dot_zyx(em, ed);
    let c = dot_zyx(em, em) - (dot_zyx(e, e) * r) * r;
    let disc = qb * qb - c * qa;
    if disc < 0.0 {
        return MISS;
    }
    let sq = disc.sqrt();
    let inv = 1.0 / qa;
    let (t2, t1) = ((sq - qb) * inv, (-qb - sq) * inv);
    if t2 < t1 { t2 } else { t1 }
}

/// 0x631320 for one triangle `v` (front side = (v1 - v0) x (v2 - v0)). `slip` = the index of the vertex the
/// vertex-A region tests (1 natively; 2 for a z-mirrored host that swapped v1 / v2). `mode8` = request mode bit 8
/// (low bound -1e-6 instead of -r). Returns the accepted travel.
pub fn triangle(origin: Vec3, dir: Vec3, len: f32, r: f32, v: &[Vec3; 3], slip: usize, mode8: bool) -> Option<f32> {
    let (v0, v1, v2) = (v[0], v[1], v[2]);
    let (e1, e2) = (sub(v1, v0), sub(v2, v0));
    let n = normalize(cross(e1, e2));
    let lo = if mode8 { f32::from_bits(0xb586_37bd) } else { -r };
    let den = dot_zyx(n, dir);
    if !(den < -1e-6) {
        return None;
    }
    let s = dot_zyx(sub(origin, v0), n);
    let (t_face, q) = if s >= r {
        let t = (r - s) / den;
        (t, Vec3::new(t * dir.x + origin.x, t * dir.y + origin.y, t * dir.z + origin.z))
    } else if s < 0.0 || s.is_nan() {
        return None;
    } else {
        (0.0, origin)
    };
    // Region of Q (Ericson order, 0.0 thresholds).
    let ap = sub(q, v0);
    let (d1, d2) = (dot_zyx(e1, ap), dot_zyx(e2, ap));
    let t = if d1 <= 0.0 && d2 <= 0.0 {
        ray_sphere(origin, dir, v[slip], r)
    } else {
        let bp = sub(q, v1);
        let (d3, d4) = (dot_zyx(e1, bp), dot_zyx(e2, bp));
        if d3 >= 0.0 && d4 <= d3 {
            ray_sphere(origin, dir, v1, r)
        } else {
            let vc = d4 * d1 - d3 * d2;
            if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
                ray_cylinder(origin, dir, v0, v1, r)
            } else {
                let cp = sub(q, v2);
                let (d5, d6) = (dot_zyx(e1, cp), dot_zyx(e2, cp));
                if d6 >= 0.0 && d5 <= d6 {
                    ray_sphere(origin, dir, v2, r)
                } else {
                    let vb = d5 * d2 - d6 * d1;
                    let va = d6 * d3 - d5 * d4;
                    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
                        ray_cylinder(origin, dir, v0, v2, r)
                    } else if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
                        ray_cylinder(origin, dir, v1, v2, r)
                    } else {
                        t_face
                    }
                }
            }
        }
    };
    (t > lo && t <= len).then_some(t)
}

/// Request mode bit 8 (0x631320): the per-triangle low bound is -1e-6 instead of -r. The camera passes mode 2.
pub const MODE_LOW_BOUND: u32 = 8;

/// The swept box (0x635fa6-0x6360d6, repeated in 0x62c950): min = origin - r, max = r + origin, then per axis
/// len·dir is added to max when dir > 0, otherwise to min (dir <= 0 or NaN); every step rounded to float [EMU].
pub fn swept_box(origin: Vec3, dir: Vec3, len: f32, r: f32) -> (Vec3, Vec3) {
    let (mut lo, mut hi) = (Vec3::ZERO, Vec3::ZERO);
    for k in 0..3 {
        let ld = len * dir[k];
        lo[k] = origin[k] - r;
        hi[k] = r + origin[k];
        if dir[k] > 0.0 {
            hi[k] += ld;
        } else {
            lo[k] += ld;
        }
    }
    (lo, hi)
}

/// The static sweep's result (hit block 0x635f80): travel t (+0x00), the winner's closest point to the centre at t
/// (+0x10, 0x630a80), normalize(centre - point) (+0x20, 0x612700; not the face normal, and zero when the centre lies
/// on the triangle), the winning triangle (its node +0xc surface record goes to +0x34) as a world triangle index.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticHit {
    pub t: f32,
    pub centre: Vec3,
    pub point: Vec3,
    pub normal: Vec3,
    pub triangle: usize,
}

/// One shape of a [`StaticTrace`]: its mesh (None = the list host or the lab's extra triangles), every tested
/// triangle in test order with its accepted travel, and the shape's winner.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ShapeTrace {
    pub mesh: Option<usize>,
    pub tests: Vec<(usize, Option<f32>)>,
    pub best: Option<usize>,
}

/// What [`static_sweep`] did: the swept box and the shapes in sweep order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StaticTrace {
    pub lo: Vec3,
    pub hi: Vec3,
    pub shapes: Vec<ShapeTrace>,
}

/// The static-world sphere sweep 0x635f80 -> 0x62c950 -> 0x638d60 (camera.md "CAM-2 static sweep gather and ties
/// (2026-12-02)") [EMU: `tf-tool static-sweep-replay research/reports/native-static-sweep.json`].
/// The swept box ([`swept_box`]) picks the meshes through the static AABB tree, in its sweep order
/// ([`StaticWorld::sweep_lists`]); per mesh the kd gather with `mask` lists the emitted triangles reversed (head
/// insertion). Every listed triangle is tested ([`triangle`], mode bit 8 passed through, no early exit); a result is
/// kept when t <= best from best = len, first inside a mesh and then across meshes, so the last-tested triangle and
/// the later mesh win exact ties, and a negative travel beats every positive one (no lower clamp).
#[allow(clippy::too_many_arguments)]
pub fn static_sweep(world: &StaticWorld, origin: Vec3, dir: Vec3, len: f32, r: f32, mode: u32, mask: u16, slip: usize, mut trace: Option<&mut StaticTrace>) -> Option<StaticHit> {
    let (lo, hi) = swept_box(origin, dir, len, r);
    let mode8 = mode & MODE_LOW_BOUND != 0;
    if let Some(tr) = trace.as_deref_mut() {
        *tr = StaticTrace { lo, hi, shapes: Vec::new() };
    }
    let (mut best_t, mut best) = (len, None);
    for (mesh, list) in world.sweep_lists(lo, hi, mask) {
        let (mut shape_t, mut shape_best) = (len, None);
        let mut tests = Vec::new();
        for i in list {
            let t = triangle(origin, dir, len, r, &world.triangles[i].vertices, slip, mode8);
            if trace.is_some() {
                tests.push((i, t));
            }
            if let Some(t) = t
                && t <= shape_t
            {
                (shape_t, shape_best) = (t, Some(i));
            }
        }
        if let Some(i) = shape_best
            && shape_t <= best_t
        {
            (best_t, best) = (shape_t, Some(i));
        }
        if let Some(tr) = trace.as_deref_mut() {
            tr.shapes.push(ShapeTrace { mesh, tests, best: shape_best });
        }
    }
    let i = best?;
    let t = best_t;
    let centre = Vec3::new(t * dir.x + origin.x, t * dir.y + origin.y, t * dir.z + origin.z);
    let tri = world.triangles[i].vertices.map(|p| p.to_array());
    let (_, point) = crate::physics::narrow::sphere::closest_point_on_triangle(&tri, centre.to_array());
    let point = Vec3::from_array(point);
    Some(StaticHit { t, centre, point, normal: normalize(sub(centre, point)), triangle: i })
}

/// [`static_sweep`] as (travel, contact point, normal from the point to the centre).
#[allow(clippy::too_many_arguments)]
pub fn static_world(world: &StaticWorld, origin: Vec3, dir: Vec3, len: f32, r: f32, mode: u32, mask: u16, slip: usize) -> Option<(f32, Vec3, Vec3)> {
    static_sweep(world, origin, dir, len, r, mode, mask, slip, None).map(|h| (h.t, h.point, h.normal))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn floor() -> [Vec3; 3] {
        // Front side up.
        [Vec3::new(-10.0, 0.0, -10.0), Vec3::new(-10.0, 0.0, 10.0), Vec3::new(10.0, 0.0, -10.0)]
    }

    /// floor() as a one-quad KdTerrain: quad (f2, f1, f0, f0) emits (f0, f1, f2).
    fn floor_mesh() -> std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain> {
        use tf_formats::nu20::kd_terrain::{KdLeaf, KdNode, KdTerrain, Quad, Surface};
        let f = floor().map(|v| v.to_array());
        // Bounds selectors (slots of q.v): min x slot 1, min y / z slot 0, max x / y slot 0, max z slot 1.
        let bounds = 1 | 1 << 10;
        std::sync::Arc::new(KdTerrain {
            version: 4,
            vertices: f.to_vec(),
            quads: vec![Quad { v: [2, 1, 0, 0], bounds }],
            nodes: vec![KdNode { far_max: 0.0, near_min: 0.0, child: 0, axis: 3 }],
            leaves: vec![KdLeaf { min: [-10.0, 0.0, -10.0], max: [10.0, 0.0, 10.0], first: 0, count: 1 }],
            surfaces: vec![Surface { class: 0, mask: 0 }],
            quad_surface: vec![0],
            edges: vec![0],
        })
    }

    #[test]
    fn identical_meshes_tie_to_the_last_mesh_of_the_tree_order() {
        // Three identical floors in the loader's count-down insert order sweep as meshes [2, 0, 1]; every floor
        // returns the same travel, and the later mesh wins the tie (camera.md CAM-2 static sweep rules 2 and 6).
        let w = StaticWorld::from_kd(vec![floor_mesh(), floor_mesh(), floor_mesh()], 0);
        assert_eq!(w.triangles[0].vertices, floor());
        let mut trace = StaticTrace::default();
        let hit = static_sweep(&w, Vec3::new(-5.0, 5.0, -5.0), Vec3::NEG_Y, 10.0, 1.0, 2, 0xff7f, 1, Some(&mut trace)).unwrap();
        assert_eq!(trace.shapes.iter().map(|s| s.mesh).collect::<Vec<_>>(), vec![Some(2), Some(0), Some(1)]);
        assert_eq!((hit.t, hit.triangle), (4.0, 1));
        assert_eq!(hit.point, Vec3::new(-5.0, 0.0, -5.0));
        assert_eq!(hit.normal, Vec3::Y);
    }

    #[test]
    fn mode_bit_8_rejects_a_negative_travel() {
        // Starting over the floor's z = -10 edge, closer than r: mode 2 accepts the negative edge root, mode 10
        // (bit 8: low bound -1e-6) rejects it.
        let w = StaticWorld::from_kd(vec![floor_mesh()], 0);
        let o = Vec3::new(0.0, 0.5, -10.5);
        let t = static_world(&w, o, Vec3::NEG_Y, 3.0, 1.0, 2, 0xff7f, 1).unwrap().0;
        assert!(t < 0.0, "{t}");
        assert_eq!(static_world(&w, o, Vec3::NEG_Y, 3.0, 1.0, 10, 0xff7f, 1), None);
    }

    #[test]
    fn swept_box_extends_one_side_per_axis() {
        let (lo, hi) = swept_box(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.6, -0.8, 0.0), 10.0, 0.5);
        assert_eq!((lo, hi), (Vec3::new(0.5, -6.5, 2.5), Vec3::new(7.5, 2.5, 3.5)));
    }

    #[test]
    fn face_edge_and_back_face() {
        let f = floor();
        assert_eq!((f[1] - f[0]).cross(f[2] - f[0]).y > 0.0, true);
        // Straight down onto the face from 5 up, radius 1: the centre travels 4.
        let t = triangle(Vec3::new(-5.0, 5.0, -5.0), Vec3::NEG_Y, 10.0, 1.0, &f, 1, false).unwrap();
        assert!((t - 4.0).abs() < 1e-5);
        // From below (back face): miss; too short: miss.
        assert_eq!(triangle(Vec3::new(-5.0, -5.0, -5.0), Vec3::Y, 10.0, 1.0, &f, 1, false), None);
        assert_eq!(triangle(Vec3::new(-5.0, 5.0, -5.0), Vec3::NEG_Y, 3.0, 1.0, &f, 1, false), None);
        // Starting inside the face band: 0.
        assert_eq!(triangle(Vec3::new(-5.0, 0.5, -5.0), Vec3::NEG_Y, 3.0, 1.0, &f, 1, false), Some(0.0));
        // Beside the hypotenuse edge, descending: the cylinder about the edge line gives an earlier contact
        // than the plane would at the same x/z.
        let t = triangle(Vec3::new(0.5, 5.0, 0.5), Vec3::NEG_Y, 10.0, 1.0, &f, 1, false).unwrap();
        assert!(t > 4.0 && t < 5.0, "{t}");
    }

    #[test]
    fn vertex_a_region_tests_the_slip_vertex() {
        let f = floor();
        // Past vertex A (-10, 0, -10), descending: natively the sphere about v1 (far away) is tested -> miss.
        assert_eq!(triangle(Vec3::new(-10.5, 5.0, -10.5), Vec3::NEG_Y, 10.0, 1.0, &f, 1, false), None);
        // With the slip pointed at v0 it would hit.
        assert!(triangle(Vec3::new(-10.5, 5.0, -10.5), Vec3::NEG_Y, 10.0, 1.0, &f, 0, false).is_some());
    }
}
