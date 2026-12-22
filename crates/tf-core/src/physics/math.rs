//! Vector helpers with the engine's own operation order (DynoScene, research/notes/
//! physics-contacts.md). The oracle runs the x87 unit with the 24-bit precision control (FPCW
//! 0x7f): every register operation rounds to a 24-bit significand, so plain `f32` arithmetic in
//! the native order reproduces it (values below the f32 normal range are the only difference).
//! The sum order of every dot product matters for bit-exactness and is spelled out per call site.

pub type V3 = [f32; 3];
/// Row-vector (D3D) matrix: rows 0..2 = right / up / forward, row 3 = position.
pub type M4 = [f32; 16];

pub const IDENTITY: M4 = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

#[inline]
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
pub fn neg(a: V3) -> V3 {
    [-a[0], -a[1], -a[2]]
}
/// `s * v` per component.
#[inline]
pub fn scale(v: V3, s: f32) -> V3 {
    [s * v[0], s * v[1], s * v[2]]
}
#[inline]
pub fn abs(v: V3) -> V3 {
    [v[0].abs(), v[1].abs(), v[2].abs()]
}

/// Cross product a x b with the native helper's order (0x6124f0).
#[inline]
pub fn cross(a: V3, b: V3) -> V3 {
    [b[2] * a[1] - b[1] * a[2], b[0] * a[2] - b[2] * a[0], b[1] * a[0] - b[0] * a[1]]
}

/// Square root that returns 0 for negative input (0x61d7f0).
#[inline]
pub fn sqrt0(v: f32) -> f32 {
    if v < 0.0 { 0.0 } else { v.sqrt() }
}

/// Normalise (0x612700): squared length (x x + y y) + z z, reciprocal of the root (0 for a zero
/// vector), components multiplied by the reciprocal. Returns the vector and its length.
pub fn normalize(v: V3) -> (V3, f32) {
    let l2 = (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2];
    let l = sqrt0(l2);
    let inv = if l > 0.0 { 1.0 / l } else { 0.0 };
    (scale(v, inv), l)
}
#[inline]
pub fn unit(v: V3) -> V3 {
    normalize(v).0
}

#[inline]
pub fn row(m: &M4, r: usize) -> V3 {
    [m[4 * r], m[4 * r + 1], m[4 * r + 2]]
}
#[inline]
pub fn set_row(m: &mut M4, r: usize, v: V3) {
    m[4 * r] = v[0];
    m[4 * r + 1] = v[1];
    m[4 * r + 2] = v[2];
}

/// Quaternion (x, y, z, w) to rotation rows (0x625290).
pub fn quat_matrix(q: [f32; 4]) -> M4 {
    let (x2, y2, z2) = (q[0] + q[0], q[1] + q[1], q[2] + q[2]);
    let xx = x2 * q[0];
    let xy = y2 * q[0];
    let xz = z2 * q[0];
    let yy = y2 * q[1];
    let yz = z2 * q[1];
    let zz = z2 * q[2];
    let wx = x2 * q[3];
    let wy = y2 * q[3];
    let wz = z2 * q[3];
    [
        1.0 - (zz + yy),
        xy + wz,
        xz - wy,
        0.0,
        xy - wz,
        1.0 - (zz + xx),
        wx + yz,
        0.0,
        wy + xz,
        yz - wx,
        1.0 - (yy + xx),
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
}

/// Rotation rows to quaternion (0x625390): trace branch, else the largest diagonal element
/// (strict comparisons, x before y before z); not renormalised.
pub fn matrix_quat(m: &M4) -> [f32; 4] {
    let at = |r: usize, c: usize| m[4 * r + c];
    let tr = (at(1, 1) + at(0, 0)) + at(2, 2);
    if tr > 0.0 {
        let s = sqrt0(tr + 1.0);
        let f = 0.5 / s;
        [(at(1, 2) - at(2, 1)) * f, (at(2, 0) - at(0, 2)) * f, (at(0, 1) - at(1, 0)) * f, 0.5 * s]
    } else {
        let mut i = 0;
        if at(1, 1) > at(0, 0) {
            i = 1;
        }
        if at(2, 2) > at(i, i) {
            i = 2;
        }
        const NEXT: [usize; 3] = [1, 2, 0];
        let j = NEXT[i];
        let k = NEXT[j];
        let s = sqrt0((at(i, i) - (at(k, k) + at(j, j))) + 1.0);
        let mut q = [0.0f32; 4];
        q[i] = 0.5 * s;
        let f = if s == 0.0 { s } else { 0.5 / s };
        q[3] = (at(j, k) - at(k, j)) * f;
        q[j] = (at(j, i) + at(i, j)) * f;
        q[k] = (at(k, i) + at(i, k)) * f;
        q
    }
}

/// 3x3 product a * b (0x625090; translation zero, w one).
pub fn mat_mul3(a: &M4, b: &M4) -> M4 {
    [
        (a[0] * b[0] + a[2] * b[8]) + a[1] * b[4],
        (a[2] * b[9] + a[1] * b[5]) + a[0] * b[1],
        (a[2] * b[10] + a[1] * b[6]) + a[0] * b[2],
        0.0,
        (a[6] * b[8] + a[4] * b[0]) + a[5] * b[4],
        (a[6] * b[9] + a[5] * b[5]) + a[4] * b[1],
        (a[5] * b[6] + a[4] * b[2]) + a[6] * b[10],
        0.0,
        (a[10] * b[8] + a[8] * b[0]) + a[9] * b[4],
        (a[10] * b[9] + a[8] * b[1]) + a[9] * b[5],
        (a[9] * b[6] + a[8] * b[2]) + a[10] * b[10],
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
}

pub fn transpose3(m: &M4) -> M4 {
    let mut t = *m;
    for i in 0..3 {
        for j in 0..3 {
            t[4 * i + j] = m[4 * j + i];
        }
    }
    t
}

/// Inverse-inertia product I * a with the sum order used for body A rows and the velocity
/// integrator ((I8 z + I4 y) + I0 x, (I1 x + I9 z) + I5 y, (I2 x + I10 z) + I6 y).
#[inline]
pub fn iw_mul_a(i: &M4, a: V3) -> V3 {
    [
        (i[8] * a[2] + i[4] * a[1]) + i[0] * a[0],
        (i[1] * a[0] + i[9] * a[2]) + i[5] * a[1],
        (i[2] * a[0] + i[10] * a[2]) + i[6] * a[1],
    ]
}
/// The same product with the order used for body B rows ((I8 z + I4 y) + I0 x,
/// (I9 z + I5 y) + I1 x, (I10 z + I6 y) + I2 x).
#[inline]
pub fn iw_mul_b(i: &M4, a: V3) -> V3 {
    [
        (i[8] * a[2] + i[4] * a[1]) + i[0] * a[0],
        (i[9] * a[2] + i[5] * a[1]) + i[1] * a[0],
        (i[10] * a[2] + i[6] * a[1]) + i[2] * a[0],
    ]
}

/// Two tangents of the unit normal n (0x62fbe0, plane space; |n_z| > 1/sqrt 2 picks the y/z plane).
pub fn plane_space(n: V3) -> (V3, V3) {
    const LIMIT: f32 = f32::from_bits(0x3f35_04f3);
    if n[2].abs() > LIMIT {
        let a = n[1] * n[1] + n[2] * n[2];
        let k = 1.0 / sqrt0(a);
        let p = [0.0, -(k * n[2]), k * n[1]];
        let q = [k * a, -(p[2] * n[0]), n[0] * p[1]];
        (p, q)
    } else {
        let a = n[0] * n[0] + n[1] * n[1];
        let k = 1.0 / sqrt0(a);
        let p = [-(k * n[1]), k * n[0], 0.0];
        let q = [-(n[2] * p[1]), p[0] * n[2], k * a];
        (p, q)
    }
}

/// Matrix from rotation rows and a position.
pub fn matrix_from(rows: [V3; 3], position: V3) -> M4 {
    let mut m = IDENTITY;
    for (r, v) in rows.iter().enumerate() {
        set_row(&mut m, r, *v);
    }
    set_row(&mut m, 3, position);
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quaternion_round_trip_and_plane_space() {
        let q = unit4([0.1, -0.3, 0.2, 0.9]);
        let m = quat_matrix(q);
        let back = matrix_quat(&m);
        for k in 0..4 {
            assert!((q[k] - back[k]).abs() < 1e-6, "{q:?} {back:?}");
        }
        let (t1, t2) = plane_space([0.0, -1.0, 0.0]);
        assert_eq!(t1, [1.0, 0.0, 0.0]);
        assert_eq!([t2[0].abs(), t2[1], t2[2]], [0.0, 0.0, 1.0]);
    }

    fn unit4(q: [f32; 4]) -> [f32; 4] {
        let l = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        [q[0] / l, q[1] / l, q[2] / l, q[3] / l]
    }
}
