//! Sphere (type 6) pair functions: triangle-sphere 0x63a3b0 (closest point on a triangle
//! 0x630a80), box-sphere 0x63c4d0, sphere-sphere 0x63c2f0 and sphere-capsule 0x63c0e0 (closest
//! point on a segment 0x63f7b0) (physics-contacts.md §11). Each makes at most one point; none
//! goes through the clipper. Native operation order throughout.

use super::box_box::mul_rows;
use super::capsule::push_point;
use super::{ContactPoint, NarrowStats, Owner};
use crate::physics::compound::{CapsuleShape, SphereShape};
use crate::physics::host::Tri;
use crate::physics::math::*;
use crate::physics::shape::BoxShape;

const FLT_EPS: f32 = f32::from_bits(0x3400_0000); // 0x681d1c
const INSIDE_SQ: f32 = f32::from_bits(0x3a83_126f); // 0.001 (0x6808fc)

#[inline]
fn len2_zyx(v: V3) -> f32 {
    (v[2] * v[2] + v[1] * v[1]) + v[0] * v[0]
}

/// Closest point of triangle `t` to `p` (0x630a80, the Voronoi-region walk: vertices, edges,
/// face). Returns (squared distance, point).
pub fn closest_point_on_triangle(t: &[V3; 3], p: V3) -> (f32, V3) {
    let (a, b, c) = (t[0], t[1], t[2]);
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = (ap[2] * ab[2] + ap[1] * ab[1]) + ap[0] * ab[0];
    let d2 = (ac[2] * ap[2] + ac[1] * ap[1]) + ac[0] * ap[0];
    if !(d1 > 0.0) && !(d2 > 0.0) {
        return (len2_zyx(ap), a);
    }
    let bp = sub(p, b);
    let d3 = (bp[2] * ab[2] + bp[1] * ab[1]) + bp[0] * ab[0];
    let d4 = (bp[2] * ac[2] + bp[1] * ac[1]) + bp[0] * ac[0];
    if !(d3 < 0.0) && !(d4 > d3) {
        return (len2_zyx(bp), b);
    }
    let cp = sub(p, c);
    let d5 = (cp[2] * ab[2] + cp[1] * ab[1]) + cp[0] * ab[0];
    let d6 = (cp[2] * ac[2] + cp[1] * ac[1]) + cp[0] * ac[0];
    if !(d6 < 0.0) && !(d5 > d6) {
        return (len2_zyx(cp), c);
    }
    let edge = |s: f32, e: V3, o: V3| -> (f32, V3) {
        let q = [s * e[0] + o[0], s * e[1] + o[1], s * e[2] + o[2]];
        (len2_zyx(sub(p, q)), q)
    };
    let vc = d4 * d1 - d3 * d2;
    if !(vc > 0.0) && !(d1 < 0.0) && !(d3 > 0.0) {
        return edge(d1 / (d1 - d3), ab, a);
    }
    let vb = d5 * d2 - d6 * d1;
    if !(vb > 0.0) && !(d2 < 0.0) && !(d6 > 0.0) {
        return edge(d2 / (d2 - d6), ac, a);
    }
    let va = d6 * d3 - d5 * d4;
    let cb = sub(c, b);
    let d43 = d4 - d3;
    if !(va > 0.0) && !(d43 < 0.0) {
        let d56 = d5 - d6;
        if !(d56 < 0.0) {
            return edge(d43 / (d56 + d43), cb, b);
        }
    }
    let den = 1.0 / ((va + vb) + vc);
    let v = vb * den;
    let w = vc * den;
    let q = [0, 1, 2].map(|k| ac[k] * w + (ab[k] * v + a[k]));
    let r = sub(p, q);
    ((r[0] * r[0] + r[2] * r[2]) + r[1] * r[1], q)
}

/// Closest point of segment a -> b to `p` (0x63f7b0).
pub fn closest_point_on_segment(p: V3, a: V3, b: V3) -> V3 {
    let ab = sub(b, a);
    let ap = sub(p, a);
    let num = (ab[2] * ap[2] + ab[1] * ap[1]) + ap[0] * ab[0];
    let den = (ab[2] * ab[2] + ab[1] * ab[1]) + ab[0] * ab[0];
    let mut t = num / den;
    if t < 0.0 {
        t = 0.0;
    } else if t > 1.0 {
        t = 1.0;
    }
    [ab[0] * t + a[0], ab[1] * t + a[1], ab[2] * t + a[2]]
}

/// Triangle-sphere 0x63a3b0 (pair table (2, 6); two-sided): one point at the triangle's
/// closest point when its squared distance d2 is in (FLT_EPSILON, r^2]; normal = unit(closest -
/// centre), depth r - sqrt(d2); index and owner A = the triangle's owner word, materials
/// (triangle, sphere).
pub fn tri_sphere(tri: &Tri, s: &SphereShape, owner: Owner, list: &mut Vec<ContactPoint>) {
    let (d2, q) = closest_point_on_triangle(&tri.v, s.centre);
    let r = s.radius;
    if !(d2 <= r * r) || !(d2 > FLT_EPS) {
        return;
    }
    let n = unit(sub(q, s.centre));
    let dist = sqrt0(d2);
    if !(dist > 0.0) {
        return;
    }
    let pen = r - dist;
    push_point(list, q, n, pen, tri.owner, Owner::Triangle(tri.owner), owner, tri.material, s.material);
}

/// Box-sphere 0x63c4d0 (pair table (4, 6)). Outside (squared distance to the clamped point
/// > 0.001): point = closest box point, normal from the centre toward it, depth r - distance
/// (only when distance^2 < r^2). Inside: the face of least penetration (h_k - |local_k|, ties to
/// the lower axis), normal -+ its row (pointing into the box), depth that penetration + r, point
/// = centre - r normal. Index 1, owners and materials (box, sphere).
pub fn box_sphere(b: &BoxShape, ob: Owner, s: &SphereShape, os: Owner, list: &mut Vec<ContactPoint>) {
    let rows = b.rows();
    let pos = b.position();
    let h = b.half;
    let c = s.centre;
    let r = s.radius;
    let mut d = sub(c, pos);
    let l = mul_rows(d, &rows);
    for k in 0..3 {
        let row = rows[k];
        if !(-h[k] < l[k]) {
            d = [h[k] * row[0] + d[0], h[k] * row[1] + d[1], h[k] * row[2] + d[2]];
        } else {
            let v = if l[k] >= h[k] || l[k].is_nan() { h[k] } else { l[k] };
            d = [d[0] - v * row[0], d[1] - v * row[1], d[2] - v * row[2]];
        }
    }
    let d2 = len2_zyx(d);
    if d2 > INSIDE_SQ || d2.is_nan() {
        if d2 < INSIDE_SQ || !(d2 < r * r) {
            return;
        }
        let dist = sqrt0(d2);
        let k = 1.0 / -dist;
        let n = [k * d[0], k * d[1], k * d[2]];
        let point = sub(c, d);
        push_point(list, point, n, r - dist, 1, ob, os, b.material, s.material);
    } else {
        let pen = [h[0] - l[0].abs(), h[1] - l[1].abs(), h[2] - l[2].abs()];
        let mut k = if pen[1] < pen[0] { 1 } else { 0 };
        if pen[2] < pen[k] {
            k = 2;
        }
        let n = if l[k] > 0.0 { neg(rows[k]) } else { rows[k] };
        let depth = pen[k] + r;
        let point = [c[0] - n[0] * r, c[1] - n[1] * r, c[2] - n[2] * r];
        push_point(list, point, n, depth, 1, ob, os, b.material, s.material);
    }
}

/// Sphere-sphere 0x63c2f0 (pair table (6, 6)): one point when the centre distance is in (0,
/// rA + rB]: on A's surface, normal from B toward A, depth rA + rB - distance, index 1, no
/// materials (world default on both sides). Coincident centres assert natively; counted here.
pub fn sphere_sphere(a: &SphereShape, oa: Owner, b: &SphereShape, ob: Owner, list: &mut Vec<ContactPoint>, stats: &mut NarrowStats) {
    let diff = sub(a.centre, b.centre);
    let dist = sqrt0(len2_zyx(diff));
    let rr = b.radius + a.radius;
    if dist == 0.0 {
        stats.concentric_spheres += 1;
        return;
    }
    if !(dist > 0.0) || !(dist <= rr) {
        return;
    }
    let inv = 1.0 / dist;
    let n = [diff[0] * inv, diff[1] * inv, diff[2] * inv];
    let pen = rr - dist;
    let ra = a.radius;
    let p = [a.centre[0] - n[0] * ra, a.centre[1] - n[1] * ra, a.centre[2] - n[2] * ra];
    push_point(list, p, n, pen, 1, oa, ob, None, None);
}

/// Sphere-capsule 0x63c0e0 (pair table (6, 7)): the centre against the closest core point; one
/// point when the squared distance is in (0, (rS + rC)^2]: on the sphere's surface, normal from
/// the capsule toward the sphere, depth rS + rC - distance, index 0, owners and materials
/// (sphere, capsule).
pub fn sphere_capsule(s: &SphereShape, os: Owner, c: &CapsuleShape, oc: Owner, list: &mut Vec<ContactPoint>) {
    let q = closest_point_on_segment(s.centre, c.p1, c.p0);
    let diff = sub(s.centre, q);
    let d2 = len2_zyx(diff);
    let rr = c.radius + s.radius;
    let r2 = rr * rr;
    if !(d2 > 0.0) || !(d2 <= r2) {
        return;
    }
    let dist = sqrt0(d2);
    let pen = rr - dist;
    let inv = 1.0 / dist;
    let n = [diff[0] * inv, diff[1] * inv, diff[2] * inv];
    let rs = s.radius;
    let p = [s.centre[0] - n[0] * rs, s.centre[1] - n[1] * rs, s.centre[2] - n[2] * rs];
    push_point(list, p, n, pen, 0, os, oc, s.material, c.material);
}
