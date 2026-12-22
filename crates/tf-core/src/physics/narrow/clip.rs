//! Features and the clipper 0x626a80 (Sutherland-Hodgman 0x626660).

use super::{ContactPoint, NarrowStats, Owner, prepend};
use crate::physics::material::MaterialId;
use crate::physics::math::*;

/// The clipper's polygon buffers hold at most 50 points (asserted natively).
pub const MAX_POINTS: usize = 50;

/// A feature record (0x358 bytes, shape vtable +0x48): a polygon with its plane normal.
#[derive(Clone, Debug)]
pub struct Feature {
    /// +0x000 vertices (world).
    pub v: Vec<V3>,
    /// +0x320 face normal.
    pub normal: V3,
    /// +0x340 material.
    pub material: Option<MaterialId>,
    /// +0x348 owner.
    pub owner: Owner,
    /// +0x350 winding flag: set when the side planes need no flip.
    pub flag: bool,
    /// +0x354 radius (0 for boxes and triangles).
    pub radius: f32,
}

/// Box feature 0x62e860: always the face whose normal is most aligned with `dir` (|R_k . dir|,
/// strict >, the lowest axis wins a tie), as a 4-vertex quad wound clockwise about +R_k.
pub fn box_feature(rows: &[V3; 3], pos: V3, half: V3, dir: V3, material: Option<MaterialId>, owner: Owner) -> Feature {
    let mut best = -f32::MAX;
    let mut axis = 0;
    let mut sign = 1.0f32;
    for (k, r) in rows.iter().enumerate() {
        let d = (r[2] * dir[2] + r[1] * dir[1]) + dir[0] * r[0];
        if d.abs() > best {
            best = d.abs();
            axis = k;
            sign = if d < 0.0 { -1.0 } else { 1.0 };
        }
    }
    let n = scale(rows[axis], sign);
    let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
    let w = [n[0] * half[axis], n[1] * half[axis], n[2] * half[axis]];
    let u = scale(rows[j], half[j]);
    let vv = scale(rows[k], half[k]);
    let c = add(w, pos);
    let v = vec![
        add(add(c, u), vv),
        sub(add(c, u), vv),
        sub(sub(c, u), vv),
        add(sub(c, u), vv),
    ];
    Feature { v, normal: n, material, owner, flag: sign < 0.0, radius: 0.0 }
}

/// Triangle feature 0x6318d0: the three world vertices, normal unit((v2 - v0) x (v1 - v0)) (the
/// back side), flag set, null material.
pub fn triangle_feature(v: &[V3; 3], owner: Owner) -> Feature {
    let n = unit(cross(sub(v[2], v[0]), sub(v[1], v[0])));
    Feature { v: v.to_vec(), normal: n, material: None, owner, flag: true, radius: 0.0 }
}

/// Side plane: outward normal (not normalised) and offset.
#[derive(Clone, Copy, Debug)]
struct Plane {
    n: V3,
    w: f32,
}

/// Sutherland-Hodgman 0x626660: the polygon is clipped by each plane in order; a vertex is kept
/// when strictly inside (d < 0); a crossing edge emits ((b - a) t) + a with t = d0 / (dd0 - dd1).
fn clip_polygon(planes: &[Plane], input: &[V3]) -> Vec<V3> {
    let mut src: Vec<V3> = input.to_vec();
    for pl in planes {
        let mut dst = Vec::with_capacity(src.len() + 1);
        let n = src.len();
        for i in 0..n {
            let cur = src[i];
            let nxt = src[(i + 1) % n];
            let dd0 = (cur[0] * pl.n[0] + pl.n[2] * cur[2]) + pl.n[1] * cur[1];
            let dd1 = (nxt[0] * pl.n[0] + pl.n[1] * nxt[1]) + nxt[2] * pl.n[2];
            let d0 = dd0 - pl.w;
            let d1 = dd1 - pl.w;
            let in0 = d0 < 0.0;
            let in1 = d1 < 0.0;
            if in0 {
                dst.push(cur);
            }
            if in0 != in1 {
                let t = d0 / (dd0 - dd1);
                let d = sub(nxt, cur);
                dst.push([d[0] * t + cur[0], d[1] * t + cur[1], d[2] * t + cur[2]]);
            }
            debug_assert!(dst.len() < MAX_POINTS, "clipper buffer overflow");
        }
        src = dst;
    }
    src
}

/// The clipper 0x626a80(list, fa, fb, axis): the feature with fewer vertices is the incident one
/// (fa unless it has more), clipped by the side planes of the reference face; every clipped point
/// at or below the reference plane (depth >= 0) is linked at the head of `list` with normal
/// -axis (as passed), depth measured along the axis to the reference plane and the clip index
/// k + 1.
pub fn clip(list: &mut Vec<ContactPoint>, fa: &Feature, fb: &Feature, axis_in: V3, stats: &mut NarrowStats) {
    let nneg = neg(axis_in);
    let mut axis = axis_in;
    let (inc, rf) = if fa.v.len() > fb.v.len() {
        axis = nneg;
        (fb, fa)
    } else {
        (fa, fb)
    };
    if inc.v.len() == 1 || (inc.v.len() == 2 && rf.v.len() == 2) {
        // [OPEN] vertex / edge-edge branch: unreachable for boxes and triangles.
        stats.clip_point_branch += 1;
        return;
    }
    let n = rf.v.len();
    debug_assert!(n < MAX_POINTS);
    let planes: Vec<Plane> = (0..n)
        .map(|i| {
            let v = rf.v[i];
            let e = sub(rf.v[(i + 1) % n], v);
            let mut p = cross(axis, e);
            if !rf.flag {
                p = neg(p);
            }
            Plane { n: p, w: (p[2] * v[2] + v[0] * p[0]) + v[1] * p[1] }
        })
        .collect();
    let out = clip_polygon(&planes, &inc.v);
    let rsum = rf.radius + inc.radius;
    let nr = rf.normal;
    for (k, q) in out.iter().enumerate() {
        let d = sub(*q, rf.v[0]);
        let num = (d[2] * nr[2] + d[1] * nr[1]) + d[0] * nr[0];
        let den = (axis[2] * nr[2] + axis[1] * nr[1]) + nr[0] * axis[0];
        if den == 0.0 {
            continue;
        }
        let t = num / den + rsum;
        if !(t >= 0.0) {
            continue;
        }
        let p = [nneg[0] * inc.radius + q[0], nneg[1] * inc.radius + q[1], nneg[2] * inc.radius + q[2]];
        prepend(
            list,
            ContactPoint {
                point: p,
                normal: nneg,
                depth: t,
                index: k as u32 + 1,
                material_a: inc.material,
                material_b: rf.material,
                owner_a: inc.owner,
                owner_b: rf.owner,
            },
        );
    }
}
