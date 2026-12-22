//! Box vs static triangle 0x63a980 (pair table entry (2, 4)): one-sided 13-axis separating-axis
//! test in the box frame, the internal-edge normal fix 0x631a20, then the box face nearest the
//! axis is the reference feature and the triangle the incident polygon (physics-contacts.md
//! §3.3-3.4). The chosen axis points from the box toward the triangle; contact normals are that
//! axis (from the prop into the level) and points lie on the triangle.

use super::clip::{box_feature, clip, triangle_feature};
use super::{ContactPoint, NarrowStats, Owner};
use crate::physics::BodyId;
use crate::physics::host::Tri;
use crate::physics::math::*;
use crate::physics::shape::{BoxShape, flags};

const CROSS_MIN_SQ: f32 = f32::from_bits(0x3727_c5ac); // 1e-5
const EDGE_LEAN: f32 = f32::from_bits(0xba83_126f); // -0.001

/// Box frame transform 0x612040: R (v - P), each row dot in z, y, x order.
#[inline]
pub(crate) fn to_box(r: &[V3; 3], p: V3, v: V3) -> V3 {
    let d = sub(v, p);
    let dot = |a: V3| (d[2] * a[2] + d[1] * a[1]) + d[0] * a[0];
    [dot(r[0]), dot(r[1]), dot(r[2])]
}

/// min / max of three projections with the native compare chains.
#[inline]
fn range3(p: [f32; 3]) -> (f32, f32) {
    let mut mn = if p[0] >= p[1] { p[1] } else { p[0] };
    mn = if mn >= p[2] { p[2] } else { mn };
    let mut mx = if p[0] <= p[1] { p[1] } else { p[0] };
    mx = if mx <= p[2] { p[2] } else { mx };
    (mn, mx)
}

/// The separating-axis test. Returns the axis (world, box toward triangle) of least overlap, or
/// None when separated or when the box centre is behind the triangle plane.
pub fn sat(t: &[V3; 3], r: &[V3; 3], p: V3, h: V3) -> Option<V3> {
    let v = [to_box(r, p, t[0]), to_box(r, p, t[1]), to_box(r, p, t[2])];
    let e = [sub(v[1], v[0]), sub(v[2], v[1]), sub(v[0], v[2])];
    let n = unit(cross(e[0], e[1]));
    let d = (n[0] * v[0][0] + n[2] * v[0][2]) + n[1] * v[0][1];
    if d > 0.0 {
        return None;
    }
    let mut best = f32::MAX;
    let mut axis = [0.0f32; 3];
    // Box face axes.
    for i in 0..3 {
        let (mn, mx) = range3([v[0][i], v[1][i], v[2][i]]);
        let o1 = h[i] - mn;
        if o1 <= 0.0 {
            return None;
        }
        if o1 < best {
            best = o1;
            axis = r[i];
        }
        let o2 = mx - -h[i];
        if o2 < 0.0 {
            return None;
        }
        if o2 <= best {
            best = o2;
            axis = neg(r[i]);
        }
    }
    // Triangle normal (both ways; the second is never smaller while d <= 0).
    let rad = (n[2].abs() * h[2] + n[1].abs() * h[1]) + n[0].abs() * h[0];
    if -rad > d || d > rad {
        return None;
    }
    let rot = [
        (r[2][0] * n[2] + r[1][0] * n[1]) + n[0] * r[0][0],
        (r[2][1] * n[2] + r[0][1] * n[0]) + r[1][1] * n[1],
        (r[2][2] * n[2] + r[0][2] * n[0]) + r[1][2] * n[1],
    ];
    let a = d + rad;
    if a < best {
        best = a;
        axis = neg(rot);
    }
    let b = rad - d;
    if b < best {
        best = b;
        axis = neg(rot);
    }
    // Edge x box-axis cross products.
    const UNIT: [V3; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for ei in &e {
        for u in &UNIT {
            let c = cross(*ei, *u);
            if (c[0] * c[0] + c[2] * c[2]) + c[1] * c[1] < CROSS_MIN_SQ {
                continue;
            }
            let c = unit(c);
            let pr = |q: V3| (c[0] * q[0] + c[2] * q[2]) + c[1] * q[1];
            let (mn, mx) = range3([pr(v[0]), pr(v[1]), pr(v[2])]);
            let rad = (c[2].abs() * h[2] + c[1].abs() * h[1]) + c[0].abs() * h[0];
            let rz = (c[0] * r[0][2] + c[2] * r[2][2]) + c[1] * r[1][2];
            let rx = (c[2] * r[2][0] + c[1] * r[1][0]) + c[0] * r[0][0];
            let ry = (c[0] * r[0][1] + c[2] * r[2][1]) + c[1] * r[1][1];
            let o1 = rad - mn;
            if o1 <= 0.0 {
                return None;
            }
            if o1 < best {
                best = o1;
                axis = [rx, ry, rz];
            }
            let o2 = rad + mx;
            if o2 < 0.0 {
                return None;
            }
            if o2 < best {
                best = o2;
                axis = [-rx, -ry, -rz];
            }
        }
    }
    Some(axis)
}

/// Internal-edge fix 0x631a20 (world frame): if the in-plane part of the axis leans across an
/// edge (outward edge normal . t < -0.001; the least-leaning such edge, strict >) whose internal
/// bit is set, the axis becomes the triangle's back normal.
pub fn internal_edge_fix(t: &[V3; 3], edge_bits: u8, axis: V3) -> V3 {
    internal_edge_fix_side(t, edge_bits, axis, false)
}

/// [`internal_edge_fix`] with the routine's second argument: `front` set (the triangle-capsule
/// pair, whose axis points from the triangle toward the capsule) returns the front normal
/// -(-n) instead of the back normal.
pub fn internal_edge_fix_side(t: &[V3; 3], edge_bits: u8, axis: V3, front: bool) -> V3 {
    let n = unit(cross(sub(t[1], t[0]), sub(t[2], t[0])));
    let e = [sub(t[1], t[0]), sub(t[2], t[1]), sub(t[0], t[2])];
    let dot = (n[2] * axis[2] + n[1] * axis[1]) + n[0] * axis[0];
    let tn = unit(sub(axis, scale(n, dot)));
    let mut best = -f32::MAX;
    let mut idx = None;
    for (i, ei) in e.iter().enumerate() {
        let s = unit(cross(*ei, n));
        let di = (s[2] * tn[2] + s[1] * tn[1]) + s[0] * tn[0];
        if di < EDGE_LEAN && di > best {
            best = di;
            idx = Some(i);
        }
    }
    match idx {
        Some(i) if edge_bits & (1 << i) != 0 => {
            if front {
                neg(neg(n))
            } else {
                neg(n)
            }
        }
        _ => axis,
    }
}

/// The pair function: appends (prepends) the contact points of `tri` against the body's box.
pub fn box_triangle(tri: &Tri, body: BodyId, shape: &BoxShape, list: &mut Vec<ContactPoint>, stats: &mut NarrowStats) {
    box_triangle_owned(tri, Owner::Shape(body), shape, list, stats);
}

/// [`box_triangle`] with an explicit owner for the box (a compound child: [`Owner::Child`]). The triangle's node
/// identity (only the pre-test's fallback point carries it) is taken as its owner word [LAB: the static pair's
/// triangles have no node identity of their own in the port].
pub fn box_triangle_owned(tri: &Tri, owner: Owner, shape: &BoxShape, list: &mut Vec<ContactPoint>, stats: &mut NarrowStats) {
    box_triangle_node(tri, tri.owner, owner, shape, list, stats);
}

/// 0x63a980 with the triangle's node identity: flag 0x8 without 0x20 (a driven car's body box) runs the pre-test
/// 0x63a530 first ([`super::pretest`]); when it claims the pair the separating-axis path is skipped.
pub fn box_triangle_node(tri: &Tri, node: u32, owner: Owner, shape: &BoxShape, list: &mut Vec<ContactPoint>, stats: &mut NarrowStats) {
    if shape.flags & flags::CONTINUOUS != 0
        && shape.flags & flags::CONTINUOUS_STATIC == 0
        && super::pretest::pretest(tri, node, shape, owner, list, stats)
    {
        return;
    }
    let r = shape.rows();
    let p = shape.position();
    let Some(mut axis) = sat(&tri.v, &r, p, shape.half) else {
        return;
    };
    if shape.flags & flags::NO_EDGE_FIX == 0 {
        axis = internal_edge_fix(&tri.v, tri.internal_edges, axis);
    }
    let fb = box_feature(&r, p, shape.half, axis, shape.material, owner);
    let fa = triangle_feature(&tri.v, Owner::Triangle(tri.owner));
    clip(list, &fa, &fb, neg(axis), stats);
}
