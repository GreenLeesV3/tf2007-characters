//! The triangle-box pre-test 0x63a530 (COLL-6; physics-contacts.md "COLL-6 triangle-box pre-test").
//!
//! The triangle-box pair 0x63a980 runs it first when the box's shape flags have 0x08 (continuous) without 0x20
//! (continuous against static geometry): the body box of a driven car (0x444690 -> 0x653250(1) sets flag 8; props
//! carry both bits or none). When it returns true the separating-axis path is skipped.
//!
//! 1. Back side: N = (v1 - v0) x (v2 - v0) (0x5bd390, not normalised); if (v0 - c) . N > 0 for the box centre c the
//!    triangle faces away from the box: claimed, no point.
//! 2. The box shrinks by r = 0.8 min(hx, hy, hz) (vtable +0x30, 0x62e740: every half extent + (-r)); restored at
//!    the end.
//! 3. GJK distance 0x641170 between the triangle and the shrunk box (reach r^2): squared distance d2.
//! 4. If 0.001 < d2 < r^2: the closest points pA (triangle) / pB (box core) from the simplex (0x63fc10),
//!    n = unit(pB - pA), depth = r - sqrt(d2); the triangle feature and the shrunk box's face for -n with radius r
//!    go through the clipper 0x626a80 (axis -n); the new points' normals are negated (they point from the box into
//!    the level). If the clipper made no point, one point at pA with normal -n, that depth and index 1 (owners:
//!    the triangle node and the box; materials: the triangle's and the box's).
//! 5. Returns d2 > 0.001: only a core overlap (or touching cores) falls through to the separating-axis path.
use super::advance::{BoxSupport, Convex, Simplex, TriSupport};
use super::clip::{box_feature, clip, triangle_feature};
use super::{ContactPoint, NarrowStats, Owner, prepend};
use crate::physics::host::Tri;
use crate::physics::math::{V3, neg};
use crate::physics::shape::BoxShape;

/// 0.8 (0x68235c): the shrink factor on the smallest half extent.
pub const SHRINK: f32 = f32::from_bits(0x3f4c_cccd);
/// 0.001 (0x6808fc): the "cores apart" bound on the squared distance.
pub const APART: f32 = f32::from_bits(0x3a83_126f);
/// 1e-6 (0x6f34a0): the GJK relative convergence factor.
const RELATIVE: f32 = f32::from_bits(0x3586_37be);

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V3, s: f32) -> V3 {
    [s * a[0], s * a[1], s * a[2]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
/// (a.x a.x + a.y a.y) + a.z a.z.
fn len2(a: V3) -> f32 {
    (a[0] * a[0] + a[1] * a[1]) + a[2] * a[2]
}
/// (a.z b.z + a.y b.y) + a.x b.x.
fn dot_zyx(a: V3, b: V3) -> f32 {
    (a[2] * b[2] + a[1] * b[1]) + a[0] * b[0]
}
/// 0x61d7f0: sqrt for positive values, else 0.
fn sqrt0(x: f32) -> f32 {
    if x > 0.0 { x.sqrt() } else { 0.0 }
}

/// GJK distance 0x641170 (triangle A, box B, reach r2): first direction (0, 1, 0) (the global 0x6f34b0, reset per
/// call), w = A(-v) - B(v); stops with FLT_MAX when v . w > 0 and (v . w)^2 > mu r2, with mu when
/// mu - v . w <= 1e-6 mu, when the insertion stops, or when mu is no longer above FLT_EPSILON times the largest
/// squared length of the points stored (+0xd4: with the level's 8 km triangles that stops the query after two
/// points, far from the true distance). Returns mu (squared distance) and the simplex.
fn gjk_static(a: &impl Convex, b: &impl Convex, r2: f32) -> (f32, Simplex) {
    let mut n: V3 = [0.0, 1.0, 0.0];
    let mut simplex = Simplex::new(n);
    let mut mu = f32::MAX;
    loop {
        let v = n;
        let pa = a.support(neg(v));
        let pb = b.support(v);
        let w = sub(pa, pb);
        let vw = (w[2] * v[2] + w[1] * v[1]) + v[0] * w[0];
        if vw > 0.0 && mu * r2 < vw * vw {
            return (f32::MAX, simplex);
        }
        if !(RELATIVE * mu < mu - vw) {
            return (mu, simplex);
        }
        let go = if simplex.count <= 3 { simplex.add(w, pa, pb) } else { false };
        n = simplex.v;
        mu = len2(n);
        if !go || !(simplex.max_len2 * f32::EPSILON < mu) {
            return (mu, simplex);
        }
    }
}

/// Closest points 0x63fc10 on A and B from the simplex (barycentric weights of v over the stored points).
fn closest_points(s: &Simplex) -> Option<(V3, V3)> {
    let combine = |p: &[V3; 4], l: &[f32]| -> V3 {
        let mut acc = scale(p[0], l[0]);
        for k in 1..l.len() {
            acc = add(acc, scale(p[k], l[k]));
        }
        acc
    };
    match s.count {
        1 => Some((s.a[0], s.b[0])),
        2 => {
            let (w0, w1, v) = (s.w[0], s.w[1], s.v);
            let a = len2(w0);
            let b = len2(w1);
            let c = dot_zyx(w1, w0);
            let d0 = dot_zyx(v, w0);
            let d1 = dot_zyx(v, w1);
            let inv = 1.0 / (b * a - c * c);
            let l0 = (d0 * b - d1 * c) * inv;
            let l1 = (d1 * a - d0 * c) * inv;
            Some((combine(&s.a, &[l0, l1]), combine(&s.b, &[l0, l1])))
        }
        3 => {
            // 0x63faf0: the adjugate of the rows w0, w1, w2 over the determinant (left unscaled when it is 0).
            let (w0, w1, w2) = (s.w[0], s.w[1], s.w[2]);
            let mut c = [
                w1[1] * w2[2] - w2[1] * w1[2],
                w2[1] * w0[2] - w2[2] * w0[1],
                w1[2] * w0[1] - w1[1] * w0[2],
                w2[0] * w1[2] - w2[2] * w1[0],
                w0[0] * w2[2] - w2[0] * w0[2],
                w1[0] * w0[2] - w0[0] * w1[2],
                w2[1] * w1[0] - w1[1] * w2[0],
                w2[0] * w0[1] - w2[1] * w0[0],
                w1[1] * w0[0] - w1[0] * w0[1],
            ];
            let det = (c[2] * w2[0] + c[0] * w0[0]) + c[1] * w1[0];
            if det != 0.0 {
                let inv = 1.0 / det;
                c = c.map(|x| inv * x);
            }
            // 0x63a4e0: weights = C^T v.
            let v = s.v;
            let l0 = (c[6] * v[2] + c[3] * v[1]) + v[0] * c[0];
            let l1 = (c[7] * v[2] + v[0] * c[1]) + c[4] * v[1];
            let l2 = (c[8] * v[2] + c[2] * v[0]) + c[5] * v[1];
            Some((combine(&s.a, &[l0, l1, l2]), combine(&s.b, &[l0, l1, l2])))
        }
        _ => None,
    }
}

/// 0x612700: unit vector ((x x + y y) + z z; 1 / length when the length is positive, else 0).
fn unit(a: V3) -> V3 {
    let l = sqrt0(len2(a));
    let inv = if l > 0.0 { 1.0 / l } else { 0.0 };
    scale(a, inv)
}

/// The pre-test 0x63a530 for `tri` (node identity `node`) against `shape` (owner `owner`); returns true when it
/// claims the pair (the caller then skips the separating-axis path).
pub fn pretest(tri: &Tri, node: u32, shape: &BoxShape, owner: Owner, list: &mut Vec<ContactPoint>, stats: &mut NarrowStats) -> bool {
    stats.alt_triangle_path += 1;
    let v = tri.v;
    let e1 = sub(v[1], v[0]);
    let e2 = sub(v[2], v[0]);
    let n_tri = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
    let c = shape.position();
    let d = sub(v[0], c);
    if dot_zyx(n_tri, d) > 0.0 {
        stats.pretest_back_side += 1;
        return true;
    }
    let h = shape.half;
    let m = if h[0] < h[1] { h[0] } else { h[1] };
    let m = if m < h[2] { m } else { h[2] };
    let r = m * SHRINK;
    let r2 = r * r;
    let shrunk = h.map(|x| -r + x);
    let tri_support = TriSupport { v: &tri.v };
    let box_support = BoxSupport { half: shrunk, m: &shape.matrix };
    let (d2, simplex) = gjk_static(&tri_support, &box_support, r2);
    if d2 > APART && d2 < r2 {
        let Some((pa, pb)) = closest_points(&simplex) else {
            // Count 0 / 4 cannot reach here (4 means v = 0, d2 = 0).
            return true;
        };
        let depth = r - sqrt0(d2);
        let n = unit(sub(pb, pa));
        let fa = triangle_feature(&tri.v, Owner::Triangle(tri.owner));
        let mut fb = box_feature(&shape.rows(), c, shrunk, neg(n), shape.material, owner);
        fb.radius = r;
        let before = list.len();
        clip(list, &fb, &fa, neg(n), stats);
        let added = list.len() - before;
        for p in list.iter_mut().take(added) {
            p.normal = neg(p.normal);
        }
        if added == 0 {
            stats.pretest_single_points += 1;
            prepend(
                list,
                ContactPoint {
                    point: pa,
                    normal: neg(n),
                    depth,
                    index: 1,
                    material_a: tri.material,
                    material_b: shape.material,
                    owner_a: Owner::Node(node),
                    owner_b: owner,
                },
            );
        }
    }
    d2 > APART
}
