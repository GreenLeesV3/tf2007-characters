//! Box vs box 0x63e4c0 with its separating-axis routine 0x63dd40: 15 axes tested for separation,
//! but only the six face axes can be chosen (the nine edge axes only reject). The normal points
//! from B toward A; A's face toward B is the incident polygon, B's face toward A the reference,
//! so contact points lie on A's face (the same convention as box-triangle, A in the level's role).

use super::clip::{box_feature, clip};
use super::{ContactPoint, NarrowStats, Owner};
use crate::physics::BodyId;
use crate::physics::math::*;
use crate::physics::shape::BoxShape;

/// Row multiply 0x6120d0 (out_i = M_i . v with per-row sum orders).
#[inline]
pub(crate) fn mul_rows(v: V3, m: &[V3; 3]) -> V3 {
    [
        (m[0][2] * v[2] + m[0][1] * v[1]) + v[0] * m[0][0],
        (m[1][0] * v[0] + m[1][2] * v[2]) + m[1][1] * v[1],
        (m[2][0] * v[0] + m[2][2] * v[2]) + m[2][1] * v[1],
    ]
}

/// The separating-axis routine: the face axis of least overlap, oriented from B toward A.
pub fn sat(a: &BoxShape, b: &BoxShape) -> Option<V3> {
    let (ra, rb) = (a.rows(), b.rows());
    let (pa, pb) = (a.position(), b.position());
    let (ha, hb) = (a.half, b.half);
    let d = sub(pb, pa);
    if (d[2] * d[2] + d[1] * d[1]) + d[0] * d[0] <= 0.0 {
        return None;
    }
    let t = mul_rows(d, &ra);
    let mut c = [[0.0f32; 3]; 3];
    let mut ac = [[0.0f32; 3]; 3];
    let mut ov = [0.0f32; 6];
    for i in 0..3 {
        c[i] = mul_rows(ra[i], &rb);
        ac[i] = abs(c[i]);
        ov[i] = (((ac[i][2] * hb[2] + ac[i][1] * hb[1]) + hb[0] * ac[i][0]) + ha[i]) - t[i].abs();
        if ov[i] < 0.0 {
            return None;
        }
    }
    for j in 0..3 {
        let tb = (t[0] * c[0][j] + t[1] * c[1][j]) + t[2] * c[2][j];
        ov[3 + j] = (((ac[2][j] * ha[2] + ac[1][j] * ha[1]) + ac[0][j] * ha[0]) + hb[j]) - tb.abs();
        if ov[3 + j] < 0.0 {
            return None;
        }
    }
    // Edge axes (rejection only): (first + second) - |tt| < 0 separates.
    let (ahx, ahy, ahz) = (ha[0], ha[1], ha[2]);
    let (bhx, bhy, bhz) = (hb[0], hb[1], hb[2]);
    let edges: [(f32, f32, f32); 9] = [
        (c[1][0] * t[2] - c[2][0] * t[1], ac[1][0] * ahz + ac[2][0] * ahy, ac[0][2] * bhy + ac[0][1] * bhz),
        (c[1][1] * t[2] - c[2][1] * t[1], ac[0][0] * bhz + ac[0][2] * bhx, ac[1][1] * ahz + ac[2][1] * ahy),
        (c[1][2] * t[2] - c[2][2] * t[1], ac[0][0] * bhy + ac[0][1] * bhx, ac[1][2] * ahz + ac[2][2] * ahy),
        (c[2][0] * t[0] - c[0][0] * t[2], ac[0][0] * ahz + ac[2][0] * ahx, ac[1][2] * bhy + ac[1][1] * bhz),
        (c[2][1] * t[0] - c[0][1] * t[2], ac[0][1] * ahz + ac[2][1] * ahx, ac[1][2] * bhx + ac[1][0] * bhz),
        (c[2][2] * t[0] - c[0][2] * t[2], ac[0][2] * ahz + ac[2][2] * ahx, ac[1][1] * bhx + ac[1][0] * bhy),
        (c[0][0] * t[1] - c[1][0] * t[0], ac[2][2] * bhy + ac[2][1] * bhz, ac[0][0] * ahy + ac[1][0] * ahx),
        (c[0][1] * t[1] - c[1][1] * t[0], ac[2][2] * bhx + ac[2][0] * bhz, ac[1][1] * ahx + ac[0][1] * ahy),
        (c[0][2] * t[1] - c[1][2] * t[0], ac[1][2] * ahx + ac[0][2] * ahy, ac[2][1] * bhx + ac[2][0] * bhy),
    ];
    for (tt, first, second) in edges {
        if (first + second) - tt.abs() < 0.0 {
            return None;
        }
    }
    let mut best = f32::MAX;
    let mut k = 0;
    for (i, o) in ov.iter().enumerate() {
        if *o < best {
            best = *o;
            k = i;
        }
    }
    let mut n = if k < 3 { ra[k] } else { rb[k - 3] };
    let dd = sub(pa, pb);
    if (dd[2] * n[2] + dd[0] * n[0]) + dd[1] * n[1] < 0.0 {
        n = neg(n);
    }
    Some(n)
}

/// The pair function for shapes A, B (A = the pair's first shape).
pub fn box_box(
    a_id: BodyId,
    a: &BoxShape,
    b_id: BodyId,
    b: &BoxShape,
    list: &mut Vec<ContactPoint>,
    stats: &mut NarrowStats,
) {
    box_box_owned(Owner::Shape(a_id), a, Owner::Shape(b_id), b, list, stats);
}

/// [`box_box`] with explicit owners (compound children: [`Owner::Child`]).
pub fn box_box_owned(
    a_owner: Owner,
    a: &BoxShape,
    b_owner: Owner,
    b: &BoxShape,
    list: &mut Vec<ContactPoint>,
    stats: &mut NarrowStats,
) {
    let Some(n) = sat(a, b) else {
        return;
    };
    let fa = box_feature(&a.rows(), a.position(), a.half, neg(n), a.material, a_owner);
    let fb = box_feature(&b.rows(), b.position(), b.half, n, b.material, b_owner);
    clip(list, &fa, &fb, neg(n), stats);
}
