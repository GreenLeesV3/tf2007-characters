//! Capsule (type 7) pair functions: triangle-capsule 0x639d60 (segment-triangle test 0x639420),
//! box-capsule 0x63db70 (segment-box test 0x63cda0) and capsule-capsule 0x63bd90
//! (physics-contacts.md §11). Every float operation follows the native order (x87 at 24-bit
//! precision = f32); the sums are spelled out per call site.
//!
//! Conventions as for boxes: the axis of the separating tests points from shape A (triangle /
//! box) toward the capsule; the clipper takes the capsule segment as the incident feature, so
//! its points carry the normal -axis (from the capsule into A), lie on the capsule surface and
//! are owned (capsule, A); when clipping yields nothing one point is made from the test's own
//! closest features, owned (A, capsule), index 1.

use super::box_triangle::{internal_edge_fix_side, to_box};
use super::clip::{Feature, box_feature, clip, triangle_feature};
use super::{ContactPoint, NarrowCtx, NarrowStats, Owner, prepend};
use crate::physics::compound::CapsuleShape;
use crate::physics::host::Tri;
use crate::physics::math::*;
use crate::physics::shape::{BoxShape, flags};

const NEG_MAX: f32 = -f32::MAX; // 0x69a354
const MISS: f32 = -1.0; // 0x680894
const MIN_SQ: f32 = f32::from_bits(0x38d1_b717); // 1e-4 (0x6828c0)
const CROSS_SQ: f32 = f32::from_bits(0x3a83_126f); // 0.001 (0x6808fc)
const FIX_DOT: f32 = f32::from_bits(0x3c23_d70a); // 0.01 (0x686c40)

/// Clamp to [0, 1] (0x63ba20: > 1 gives 1, then < 0 gives 0; NaN passes).
#[inline]
pub fn clamp01(x: f32) -> f32 {
    if x > 1.0 {
        1.0
    } else if x < 0.0 {
        0.0
    } else {
        x
    }
}

/// zyx dot ((a.z b.z + a.y b.y) + a.x b.x), the order of most interval projections here.
#[inline]
fn dot_zyx(a: V3, b: V3) -> f32 {
    (a[2] * b[2] + a[1] * b[1]) + a[0] * b[0]
}

/// Closest points of the segments a + s d and b + u e (0x63ed20, used by the segment-triangle
/// and segment-box tests). Returns (s, u).
pub fn seg_seg_closest(a: V3, d: V3, b: V3, e: V3) -> (f32, f32) {
    let r = sub(a, b);
    let aa = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
    let ee = (e[0] * e[0] + e[1] * e[1]) + e[2] * e[2];
    let f = (r[2] * e[2] + r[0] * e[0]) + r[1] * e[1];
    if !(aa > MIN_SQ) {
        if !(ee > MIN_SQ) {
            return (0.0, 0.0);
        }
        let t = f / ee;
        let u = if t > 1.0 { 1.0 } else if t < 0.0 { 0.0 } else { t };
        return (0.0, u);
    }
    let c = (r[2] * d[2] + r[0] * d[0]) + r[1] * d[1];
    if !(ee > MIN_SQ) {
        return (clamp01(-(c / aa)), 0.0);
    }
    let b_ = (d[0] * e[0] + d[2] * e[2]) + d[1] * e[1];
    let denom = ee * aa - b_ * b_;
    let mut s = if denom == 0.0 { 0.0 } else { clamp01((b_ * f - c * ee) / denom) };
    let t = (b_ * s + f) / ee;
    let mut u = t;
    if t < 0.0 {
        u = 0.0;
        s = clamp01(-(c / aa));
    } else if t > 1.0 {
        u = 1.0;
        s = clamp01((b_ - c) / aa);
    }
    (s, u)
}

/// Closest points of two segments as the capsule-capsule pair computes them (0x63ba60; other
/// sum orders than [`seg_seg_closest`] and the second parameter scaled by 1 / |e|^2). Returns
/// (s, u); the routine's second (parallel) solution is not used by any caller ported here.
pub fn seg_seg_closest_b(a: V3, d: V3, b: V3, e: V3) -> (f32, f32) {
    let r = sub(a, b);
    let aa = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
    let ee = (e[0] * e[0] + e[1] * e[1]) + e[2] * e[2];
    let f = (r[0] * e[0] + r[1] * e[1]) + r[2] * e[2];
    if !(aa > MIN_SQ) {
        if !(ee > MIN_SQ) {
            return (0.0, 0.0);
        }
        let t = f / ee;
        let u = if t > 1.0 { 1.0 } else if t < 0.0 { 0.0 } else { t };
        return (0.0, u);
    }
    let c = (r[0] * d[0] + r[1] * d[1]) + r[2] * d[2];
    if !(ee > MIN_SQ) {
        return (clamp01(-(c / aa)), 0.0);
    }
    let b_ = (d[2] * e[2] + d[0] * e[0]) + d[1] * e[1];
    let denom = ee * aa - b_ * b_;
    let mut s = if denom == 0.0 { 0.0 } else { clamp01((b_ * f - c * ee) / denom) };
    let inv_e = 1.0 / ee;
    let t = (b_ * s + f) * inv_e;
    let mut u = t;
    if t < 0.0 {
        u = 0.0;
        s = clamp01(-(c / aa));
    } else if t > 1.0 {
        u = 1.0;
        s = clamp01((b_ - c) / aa);
    }
    (s, u)
}

/// Interval overlap 0x6393b0 along `axis` for the capsule interval [lo, hi] (already widened by
/// the radius) and the triangle interval [tmin, tmax]: needs tmax > lo and hi > tmin; the
/// penetration is the smaller of tmax - lo and hi - tmin; taking the second flips the axis and
/// the side flag.
#[inline]
fn tri_interval(hi: f32, lo: f32, tmax: f32, tmin: f32, axis: &mut V3, flag: &mut bool) -> Option<f32> {
    if !(tmax > lo) || !(hi > tmin) {
        return None;
    }
    let p1 = tmax - lo;
    let p2 = hi - tmin;
    if p2 < p1 {
        *flag = !*flag;
        *axis = [-axis[0], -axis[1], -axis[2]];
        Some(p2)
    } else {
        Some(p1)
    }
}

/// Result of the segment-triangle test 0x639420.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegTri {
    /// Return value: the squared penetration, or a negative miss value (-FLT_MAX when the
    /// capsule centre is behind the triangle, -1 when an axis separates).
    pub depth_sq: f32,
    /// Point on the capsule surface (closest core point - r axis).
    pub point: V3,
    /// That point moved by the penetration along the axis (onto the triangle side).
    pub deep: V3,
    /// Unit axis from the triangle toward the capsule.
    pub axis: V3,
}

/// The segment-triangle test 0x639420 (separating axes: the face normal, then the three edge
/// directions between the segment and each edge, starting at the cached edge).
pub fn seg_tri(t: &[V3; 3], key: u32, c: &CapsuleShape, cache: &mut [u8; 32]) -> SegTri {
    let (p0, p1, r) = (c.p0, c.p1, c.radius);
    let miss = |v: f32, axis: V3| SegTri { depth_sq: v, point: [0.0; 3], deep: [0.0; 3], axis };
    let d = sub(p0, p1);
    let e = [sub(t[1], t[0]), sub(t[2], t[1]), sub(t[0], t[2])];
    let n = unit(cross(e[0], e[1]));
    let m = [(p1[0] + p0[0]) * 0.5, (p1[1] + p0[1]) * 0.5, (p1[2] + p0[2]) * 0.5];
    let w = sub(t[0], m);
    if (w[2] * n[2] + w[0] * n[0]) + w[1] * n[1] > 0.0 {
        return miss(NEG_MAX, n);
    }
    let tproj = dot_zyx(t[0], n);
    let mut flag = false;
    let f1 = dot_zyx(p1, n);
    let f2 = dot_zyx(p0, n);
    let (smin, smax) = if f1 < f2 {
        (f1, f2)
    } else {
        flag = !flag;
        (f2, f1)
    };
    let mut axis = n;
    let Some(mut best) = tri_interval(smax + r, smin - r, tproj, tproj, &mut axis, &mut flag) else {
        return miss(MISS, axis);
    };
    let mut point = if flag { p0 } else { p1 };
    let k = (key & 31) as usize;
    let start = i32::from(cache[k]);
    for i in 0..3i32 {
        let ei = ((i + start) % 3) as usize;
        let (vv, ee) = (t[ei], e[ei]);
        let (s, u) = seg_seg_closest(p1, d, vv, ee);
        let cs = [d[0] * s + p1[0], d[1] * s + p1[1], d[2] * s + p1[2]];
        let ce = [u * ee[0] + vv[0], u * ee[1] + vv[1], u * ee[2] + vv[2]];
        let mut diff = sub(cs, ce);
        let mut l2 = (diff[0] * diff[0] + diff[2] * diff[2]) + diff[1] * diff[1];
        if !(l2 > CROSS_SQ) {
            diff = cross(d, ee);
            l2 = (diff[0] * diff[0] + diff[2] * diff[2]) + diff[1] * diff[1];
            if l2 < MIN_SQ {
                continue;
            }
        }
        let inv = 1.0 / sqrt0(l2);
        diff = [diff[0] * inv, diff[1] * inv, diff[2] * inv];
        let pr = [dot_zyx(t[0], diff), dot_zyx(t[1], diff), dot_zyx(t[2], diff)];
        let tmin = pr[0].min(pr[1]).min(pr[2]);
        let tmax = pr[0].max(pr[1]).max(pr[2]);
        let b0 = (diff[1] * p1[1] + diff[2] * p1[2]) + diff[0] * p1[0];
        let b1 = (diff[1] * p0[1] + diff[2] * p0[2]) + diff[0] * p0[0];
        let (lo, hi) = if b0 < b1 {
            (b0, b1)
        } else {
            flag = !flag;
            (b1, b0)
        };
        let Some(pen) = tri_interval(hi + r, lo - r, tmax, tmin, &mut diff, &mut flag) else {
            cache[k] = ei as u8;
            return miss(MISS, axis);
        };
        if pen < best {
            best = pen;
            axis = diff;
            point = cs;
        }
    }
    let point = [point[0] - r * axis[0], point[1] - r * axis[1], point[2] - r * axis[2]];
    let deep = [best * axis[0] + point[0], best * axis[1] + point[1], best * axis[2] + point[2]];
    SegTri { depth_sq: best * best, point, deep, axis }
}

/// Capsule feature 0x628f50: the segment p1 -> p0 with the radius (the incident side of every
/// clip it takes part in).
pub fn capsule_feature(c: &CapsuleShape, owner: Owner) -> Feature {
    Feature { v: vec![c.p1, c.p0], normal: [0.0; 3], material: c.material, owner, flag: false, radius: c.radius }
}

/// One contact point (ctor 0x6264b0) prepended to the list.
#[allow(clippy::too_many_arguments)]
pub(crate) fn push_point(
    list: &mut Vec<ContactPoint>,
    point: V3,
    normal: V3,
    depth: f32,
    index: u32,
    owner_a: Owner,
    owner_b: Owner,
    material_a: Option<crate::physics::material::MaterialId>,
    material_b: Option<crate::physics::material::MaterialId>,
) {
    prepend(list, ContactPoint { point, normal, depth, index, material_a, material_b, owner_a, owner_b });
}

/// Triangle-capsule 0x639d60 (pair table (2, 7)).
/// 1. [`seg_tri`]; nothing unless the squared penetration is at least 1e-4.
/// 2. Unless the capsule has flag 0x10: the internal-edge fix (front side) when the axis is
///    within 0.01 of the plane (dot with the face normal <= 0.01) or the squared penetration
///    exceeds the radius.
/// 3. Triangle feature (owner = the node itself) and the capsule segment; the clipper keeps
///    the segment points (moved by the radius) under the triangle's side planes with
///    `distance + radius >= 0`.
/// 4. No clipped point: one point at the capsule surface point, normal -axis, depth
///    sqrt(squared penetration), index 1, materials (triangle, capsule), owners (node, capsule).
pub fn tri_capsule(tri: &Tri, node: u32, c: &CapsuleShape, owner: Owner, list: &mut Vec<ContactPoint>, ctx: &mut NarrowCtx) {
    let st = seg_tri(&tri.v, tri.owner, c, ctx.edge_cache);
    if st.depth_sq < MIN_SQ || st.depth_sq.is_nan() {
        return;
    }
    let mut axis = st.axis;
    if c.flags & flags::NO_EDGE_FIX == 0 {
        let fn_ = unit(cross(sub(tri.v[1], tri.v[0]), sub(tri.v[2], tri.v[0])));
        let dot = (fn_[2] * axis[2] + fn_[1] * axis[1]) + fn_[0] * axis[0];
        if !(dot > FIX_DOT) || st.depth_sq > c.radius {
            axis = internal_edge_fix_side(&tri.v, tri.internal_edges, axis, true);
        }
    }
    let ft = triangle_feature(&tri.v, Owner::Node(node));
    let fc = capsule_feature(c, owner);
    let before = list.len();
    let axis_after = clip_axis_after(&ft, &fc, axis);
    clip(list, &ft, &fc, axis, ctx.stats);
    if list.len() == before {
        push_point(list, st.point, axis_after, sqrt0(st.depth_sq), 1, Owner::Node(node), owner, tri.material, c.material);
    }
}

/// The axis the clipper leaves in its caller's variable: negated when it swapped the features
/// (the second has fewer vertices).
fn clip_axis_after(fa: &Feature, fb: &Feature, axis: V3) -> V3 {
    if fb.v.len() < fa.v.len() { neg(axis) } else { axis }
}

/// The penetration test of the box-capsule pair along `n` (0x63ca10): the capsule end points
/// project to oa, ob; the capsule interval (widened by r) against the box interval [-h, h]:
/// s1 = (hi + r) + h, s2 = h - (lo - r), both >= 0; the smaller is the penetration, taking s1
/// (also on a tie) flips n.
#[inline]
fn box_interval(n: &mut V3, h: f32, a: V3, b: V3, r: f32) -> Option<(f32, bool)> {
    let oa = dot_zyx(a, *n);
    let ob = dot_zyx(b, *n);
    let (lo, hi) = if oa < ob { (oa - r, ob + r) } else { (ob - r, r + oa) };
    let s1 = hi + h;
    if s1 < 0.0 {
        return None;
    }
    let s2 = h - lo;
    if s2 < 0.0 {
        return None;
    }
    if s2 < s1 {
        Some((s2, false))
    } else {
        *n = neg(*n);
        Some((s1, true))
    }
}

/// Edge axis k x D of the box-capsule test (0x63cb10) with the box's projected radius; for a
/// segment (nearly) parallel to box axis k the axis is instead the direction from the box edge
/// to the segment's start point, when that point lies outside both other slabs.
fn edge_axis(k: usize, p: V3, d: V3, h: V3) -> Option<(V3, f32)> {
    let mut e = [0.0f32; 3];
    e[k] = 1.0;
    let n = cross(e, d);
    let l2 = (n[0] * n[0] + n[1] * n[1]) + n[2] * n[2];
    if l2 > CROSS_SQ || l2.is_nan() {
        let inv = 1.0 / sqrt0(l2);
        let n = [inv * n[0], inv * n[1], inv * n[2]];
        let c = [0, 1, 2].map(|j| if n[j] < 0.0 { -h[j] } else { h[j] });
        let rad = ((n[2] * c[2] + n[1] * c[1]) + n[0] * c[0]).abs();
        return Some((n, rad));
    }
    let (i1, i2) = ((k + 1) % 3, (k + 2) % 3);
    if p[i1].abs() < h[i1] || p[i2].abs() < h[i2] {
        return None;
    }
    let c = [0, 1, 2].map(|j| if p[j] > 0.0 { h[j] } else { -h[j] });
    let mut n = sub(p, c);
    n[k] = 0.0;
    let n = unit(n);
    Some((n, (c[2] * n[2] + c[1] * n[1]) + c[0] * n[0]))
}

/// Box-local point to world (0x611d70).
#[inline]
fn to_world(m: &M4, v: V3) -> V3 {
    [
        ((m[8] * v[2] + m[4] * v[1]) + v[0] * m[0]) + m[12],
        ((m[9] * v[2] + m[1] * v[0]) + m[5] * v[1]) + m[13],
        ((m[10] * v[2] + m[2] * v[0]) + m[6] * v[1]) + m[14],
    ]
}

/// Box-local direction to world (the inline rotation of 0x63cda0).
#[inline]
fn dir_to_world(m: &M4, n: V3) -> V3 {
    [
        (n[2] * m[8] + n[1] * m[4]) + n[0] * m[0],
        (n[0] * m[1] + n[2] * m[9]) + n[1] * m[5],
        (n[0] * m[2] + n[2] * m[10]) + n[1] * m[6],
    ]
}

/// Result of the segment-box test 0x63cda0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegBox {
    /// Squared penetration, or -1 when an axis separates or an end point region misses.
    pub depth_sq: f32,
    /// The test's two points (world): `on_a` near the box, `point` near the capsule surface (the
    /// fallback contact point); for a face axis `on_a` = `point` + depth axis.
    pub on_a: V3,
    pub point: V3,
    /// Unit axis (world) from the box toward the capsule.
    pub axis: V3,
}

/// The segment-box test 0x63cda0 (box frame): three face axes, three edge axes (k x segment),
/// then for an end point outside two slabs whose outward direction leaves the segment, the
/// corner / edge distance decides alone; otherwise the smallest positive penetration wins.
pub fn seg_box(b: &BoxShape, c: &CapsuleShape) -> SegBox {
    let m = &b.matrix;
    let rows = b.rows();
    let pos = b.position();
    let h = b.half;
    let r = c.radius;
    let miss = SegBox { depth_sq: MISS, on_a: [0.0; 3], point: [0.0; 3], axis: [0.0; 3] };
    let a = to_box(&rows, pos, c.p1);
    let bb = to_box(&rows, pos, c.p0);
    let d = sub(bb, a);
    let inv = 1.0 / (c.half_length + c.half_length);
    let u = [d[0] * inv, d[1] * inv, d[2] * inv];
    let mut pens = [0.0f32; 6];
    let mut flips = [false; 6];
    let mut axes = [[0.0f32; 3]; 6];
    for i in 0..3 {
        let mut n = [0.0f32; 3];
        n[i] = 1.0;
        let Some((pen, flip)) = box_interval(&mut n, h[i], a, bb, r) else {
            return miss;
        };
        axes[i] = n;
        pens[i] = pen;
        flips[i] = flip;
    }
    for j in 0..3 {
        if let Some((mut n, rad)) = edge_axis(j, a, u, h) {
            let Some((pen, flip)) = box_interval(&mut n, rad, a, bb, r) else {
                return miss;
            };
            pens[3 + j] = pen;
            flips[3 + j] = flip;
            axes[3 + j] = n;
        }
    }
    for (mi, pt) in [a, bb].into_iter().enumerate() {
        let outside = usize::from(pt[0].abs() > h[0]) + usize::from(pt[1].abs() > h[1]) + usize::from(pt[2].abs() > h[2]);
        if outside <= 1 {
            continue;
        }
        let cl = [0, 1, 2].map(|k| {
            let mut x = pt[k];
            if x > h[k] {
                x = h[k];
            }
            if x < -h[k] {
                x = -h[k];
            }
            x
        });
        let v = sub(pt, cl);
        let sign = if mi == 0 { 1.0f32 } else { -1.0 };
        let w = [u[0] * sign, u[1] * sign, u[2] * sign];
        let dv = (v[0] * w[0] + w[2] * v[2]) + w[1] * v[1];
        if dv > 0.0 {
            let d2 = (v[0] * v[0] + v[2] * v[2]) + v[1] * v[1];
            if !(d2 > 0.0) || !(d2 < r * r) {
                return miss;
            }
            let dist = sqrt0(d2);
            let depth = r - dist;
            let inv = 1.0 / dist;
            let nl = [v[0] * inv, v[1] * inv, v[2] * inv];
            let axis = dir_to_world(m, nl);
            let on_a = to_world(m, cl);
            let point = [on_a[0] - depth * axis[0], on_a[1] - depth * axis[1], on_a[2] - depth * axis[2]];
            return SegBox { depth_sq: depth * depth, on_a, point, axis };
        }
    }
    let mut best = f32::MAX;
    let mut idx = 0usize;
    if pens[0] > 0.0 && pens[0] < f32::MAX {
        best = pens[0];
    }
    for k in 1..6 {
        if pens[k] > 0.0 && pens[k] < best {
            best = pens[k];
            idx = k;
        }
    }
    let n = axes[idx];
    if idx < 3 {
        let sign = if flips[idx] { -1.0f32 } else { 1.0 };
        let axis = [sign * rows[idx][0], sign * rows[idx][1], sign * rows[idx][2]];
        let da = (a[2] * n[2] + a[0] * n[0]) + a[1] * n[1];
        let db = (bb[2] * n[2] + bb[0] * n[0]) + bb[1] * n[1];
        let chosen = if db > da { a } else { bb };
        let mut p = [chosen[0] - r * n[0], chosen[1] - r * n[1], chosen[2] - r * n[2]];
        for k in 0..3 {
            if p[k] > h[k] {
                p[k] = h[k];
            }
            if -h[k] > p[k] {
                p[k] = -h[k];
            }
        }
        let point = to_world(m, p);
        let on_a = [best * axis[0] + point[0], best * axis[1] + point[1], best * axis[2] + point[2]];
        SegBox { depth_sq: best * best, on_a, point, axis }
    } else {
        let k = idx - 3;
        let mut cbox = [0, 1, 2].map(|j| if n[j] < 0.0 { -h[j] } else { h[j] });
        cbox[k] = -h[k];
        let mut e = [0.0f32; 3];
        e[k] = h[k] + h[k];
        let (s, uu) = seg_seg_closest(cbox, e, a, d);
        let on_a = [e[0] * s + cbox[0], e[1] * s + cbox[1], e[2] * s + cbox[2]];
        let q = [d[0] * uu + a[0], d[1] * uu + a[1], d[2] * uu + a[2]];
        let p = [q[0] - r * n[0], q[1] - r * n[1], q[2] - r * n[2]];
        let on_a = to_world(m, on_a);
        let point = to_world(m, p);
        let axis = dir_to_world(m, n);
        SegBox { depth_sq: best * best, on_a, point, axis }
    }
}

/// Box-capsule 0x63db70 (pair table (4, 7)): [`seg_box`]; nothing on a miss; else the box face
/// most aligned with the axis against the capsule segment through the clipper; no clipped
/// point: one point at the test's capsule-side point, normal -axis, depth sqrt, index 1,
/// materials (box, capsule), owners (box, capsule).
pub fn box_capsule(b: &BoxShape, ob: Owner, c: &CapsuleShape, oc: Owner, list: &mut Vec<ContactPoint>, stats: &mut NarrowStats) {
    let sb = seg_box(b, c);
    if sb.depth_sq < 0.0 || sb.depth_sq.is_nan() {
        return;
    }
    let fb = box_feature(&b.rows(), b.position(), b.half, sb.axis, b.material, ob);
    let fc = capsule_feature(c, oc);
    let before = list.len();
    let axis_after = clip_axis_after(&fb, &fc, sb.axis);
    clip(list, &fb, &fc, sb.axis, stats);
    if list.len() == before {
        push_point(list, sb.point, axis_after, sqrt0(sb.depth_sq), 1, ob, oc, b.material, c.material);
    }
}

/// Capsule-capsule 0x63bd90 (pair table (7, 7)): closest core points (0x63ba60), one point when
/// their squared distance is in (1e-4, (rA + rB)^2]: on A's surface, normal from B toward A,
/// depth rA + rB - distance, index 0, owners and materials (A, B).
pub fn capsule_capsule(a: &CapsuleShape, oa: Owner, b: &CapsuleShape, ob: Owner, list: &mut Vec<ContactPoint>) {
    let da = sub(a.p0, a.p1);
    let db = sub(b.p0, b.p1);
    let (s, u) = seg_seg_closest_b(a.p1, da, b.p1, db);
    let ca = [da[0] * s + a.p1[0], da[1] * s + a.p1[1], da[2] * s + a.p1[2]];
    let cb = [db[0] * u + b.p1[0], db[1] * u + b.p1[1], db[2] * u + b.p1[2]];
    let diff = sub(ca, cb);
    let rr = b.radius + a.radius;
    let r2 = rr * rr;
    let d2 = (diff[2] * diff[2] + diff[1] * diff[1]) + diff[0] * diff[0];
    if !(d2 > MIN_SQ) || !(d2 <= r2) {
        return;
    }
    let dist = sqrt0(d2);
    let pen = rr - dist;
    if pen < 0.0 || pen.is_nan() {
        return;
    }
    let inv = 1.0 / dist;
    let n = [diff[0] * inv, diff[1] * inv, diff[2] * inv];
    let ra = a.radius;
    let p = [ca[0] - ra * n[0], ca[1] - ra * n[1], ca[2] - ra * n[2]];
    push_point(list, p, n, pen, 0, oa, ob, a.material, b.material);
}
