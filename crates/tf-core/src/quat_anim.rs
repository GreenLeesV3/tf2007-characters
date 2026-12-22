//! The in-game (quaternion) animation rows (private native-animation-oracle.md "Quaternion evaluator"): the
//! sampler 0x563b00 and the blend 0x565a90 that fill the context rows 0x5769a0 composes
//! (tf_core::pose::compose_pose_quaternion). Rows are 12 floats: T xyz, 0, quaternion xyzw, S xyz, 0. Node flag
//! groups: 2 translation, 1 rotation, 8 scale (absent: T 0, identity, S 1).
//!
//! - Rotation keys: the two bracketing keys' Euler triplets become integer angles (truncation, as the
//!   ordinary path's 0x6661ac) and quaternions (0x6166a0, half angles from the sine table 0x2c2b220); the second
//!   is negated when the 4D dot is negative; q = qa (1 - f) + qb f, normalised. The native normalises with SSE
//!   rsqrtps (about 12 bits: live norms 0.99988); here with an exact reciprocal square root [APPROXIMATION].
//! - Blend (0x565a90): T lerp (absent: T (1 - w)), S lerp (absent: S (1 - w) + w), rotation 0x617530 (an
//!   approximate slerp below a dot of 0.85, a normalised lerp above; absent: nlerp toward identity).
use crate::rotation::{angle_units, angle_units_single, in_game_precision, sine_table, sine_table_single};

pub type Row = [f32; 12];

/// Euler integer angles (x, y, z units) to a quaternion xyzw (0x6166a0).
pub fn quaternion_from_units(a: [i32; 3]) -> [f32; 4] {
    let t = if in_game_precision() { sine_table_single() } else { sine_table() };
    let sin_half = |u: i32| t[(((u / 2) >> 1) & 0x7fff) as usize];
    let cos_half = |u: i32| t[(((u / 2).wrapping_add(0x4000) >> 1) & 0x7fff) as usize];
    let (cx, sx) = (cos_half(a[0]), sin_half(a[0]));
    let (sy, cy) = (sin_half(a[1]), cos_half(a[1]));
    let (cz, sz) = (cos_half(a[2]), sin_half(a[2]));
    let (f7, f8) = (cz * cy, sz * sy);
    let w = f7 * cx + f8 * sx;
    let x = f7 * sx - f8 * cx;
    let (f5, f6) = (cz * sy, sz * cy);
    let y = f5 * cx + f6 * sx;
    let z = f6 * cx - f5 * sx;
    [x, y, z, w]
}

fn units(r: f32) -> Result<i32, String> {
    if in_game_precision() { angle_units_single(r) } else { angle_units(r) }.map_err(str::to_string)
}

fn normalised(q: [f32; 4]) -> [f32; 4] {
    let n = (q[0] * q[0] + q[2] * q[2] + q[1] * q[1] + q[3] * q[3]).sqrt();
    if n > 0.0 { q.map(|v| v / n) } else { [0.0, 0.0, 0.0, 1.0] }
}

fn dot(a: [f32; 4], b: [f32; 4]) -> f32 {
    b[1] * a[1] + b[3] * a[3] + b[0] * a[0] + b[2] * a[2]
}

/// The quaternion sampler 0x563b00 for one clip time: `left` / `right` are the bracketing keys' 9-float rows
/// (tf_formats::an3::Clip::sample_source_keys) and `flags` the clip's node flags.
pub fn sample(left: &[[f32; 9]], right: &[[f32; 9]], fraction: f32, flags: &[u8]) -> Result<Vec<Row>, String> {
    if left.len() != right.len() || flags.len() < left.len() {
        return Err("Quaternion sample dimensions disagree".into());
    }
    let f = fraction;
    let mut rows = Vec::with_capacity(left.len());
    for (n, (a, b)) in left.iter().zip(right).enumerate() {
        let flag = flags[n];
        let mut row = [0.0f32; 12];
        let lerp = |i: usize| (b[i] - a[i]) * f + a[i];
        if flag & 2 != 0 {
            row[0] = lerp(0);
            row[1] = lerp(1);
            row[2] = lerp(2);
        }
        let q = if flag & 1 != 0 {
            let qa = quaternion_from_units([units(a[3])?, units(a[4])?, units(a[5])?]);
            let mut qb = quaternion_from_units([units(b[3])?, units(b[4])?, units(b[5])?]);
            if dot(qa, qb) < 0.0 {
                qb = qb.map(|v| 0.0 - v);
            }
            normalised(std::array::from_fn(|i| qa[i] * (1.0 - f) + qb[i] * f))
        } else {
            [0.0, 0.0, 0.0, 1.0]
        };
        row[4..8].copy_from_slice(&q);
        if flag & 8 != 0 {
            row[8] = lerp(6);
            row[9] = lerp(7);
            row[10] = lerp(8);
        } else {
            row[8] = 1.0;
            row[9] = 1.0;
            row[10] = 1.0;
        }
        if row.iter().any(|v| !v.is_finite()) {
            return Err(format!("Quaternion sample node {n} is nonfinite"));
        }
        rows.push(row);
    }
    Ok(rows)
}

/// 0x617530: the blend of quaternion `a` toward `b` by `t` (b negated onto a's hemisphere first).
pub fn blend_quaternion(a: [f32; 4], b: [f32; 4], t: f32) -> [f32; 4] {
    let mut b = b;
    let mut d = dot(a, b);
    if d < 0.0 {
        d = -d;
        b = b.map(|v| 0.0 - v);
    }
    if d <= 0.85 {
        let half_pi = 1.570_796_4f32;
        let f5 = d * d * 0.223_403_66 + 2.218_480_8;
        let theta = d * 0.639_128_74 + ((f5 - d * 2.441_884_3).sqrt() - (d * 2.441_884_3 + f5).sqrt()) + half_pi;
        let inverse = 1.0 / (1.0 - d * d).sqrt();
        let sine = |x: f32| {
            let x = x * x;
            ((((2.315_401_4e-5 * x - 0.001_385_370_9) * x + 0.041_663_583) * x - 0.499_999_05) * x + 0.999_999_94) * inverse
        };
        let wb = sine(theta * t - half_pi);
        let wa = sine((1.0 - t) * theta - half_pi);
        return std::array::from_fn(|i| a[i] * wa + b[i] * wb);
    }
    normalised(std::array::from_fn(|i| a[i] * (1.0 - t) + b[i] * t))
}

/// The quaternion blend 0x565a90: blend the incoming clip's rows (`incoming`, its flags) into the current
/// rows by weight `w`; the current flags gain the incoming ones.
pub fn blend(current: &mut [Row], flags: &mut [u8], incoming: &[Row], incoming_flags: &[u8], w: f32) -> Result<(), String> {
    let n = current.len().min(incoming.len()).min(flags.len()).min(incoming_flags.len());
    for i in 0..n {
        let inc = incoming_flags[i];
        let (cur, src) = (&mut current[i], &incoming[i]);
        flags[i] |= inc;
        for k in 0..3 {
            cur[k] = if inc & 2 != 0 { (src[k] - cur[k]) * w + cur[k] } else { (1.0 - w) * cur[k] };
            cur[8 + k] = if inc & 8 != 0 { (src[8 + k] - cur[8 + k]) * w + cur[8 + k] } else { (1.0 - w) * cur[8 + k] + w };
        }
        let a = [cur[4], cur[5], cur[6], cur[7]];
        let q = if inc & 1 != 0 {
            blend_quaternion(a, [src[4], src[5], src[6], src[7]], w)
        } else {
            normalised([(1.0 - w) * a[0], (1.0 - w) * a[1], (1.0 - w) * a[2], (1.0 - w) * a[3] + w])
        };
        cur[4..8].copy_from_slice(&q);
        if cur.iter().any(|v| !v.is_finite()) {
            return Err(format!("Quaternion blend node {i} is nonfinite"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f32; 4], b: [f32; 4], tol: f32) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < tol)
    }

    #[test]
    fn units_quaternion_matches_axis_rotations() {
        // 90 deg about y = 16384 units: (0, sin 45, 0, cos 45).
        let h = std::f32::consts::FRAC_1_SQRT_2;
        assert!(close(quaternion_from_units([0, 16384, 0]), [0.0, h, 0.0, h], 1e-4));
        assert!(close(quaternion_from_units([16384, 0, 0]), [h, 0.0, 0.0, h], 1e-4));
        assert!(close(quaternion_from_units([0, 0, 16384]), [0.0, 0.0, h, h], 1e-4));
        assert!(close(quaternion_from_units([0, 0, 0]), [0.0, 0.0, 0.0, 1.0], 1e-6));
    }

    #[test]
    fn sampler_defaults_lerps_and_shortest_path() {
        let mut a = [0.0f32; 9];
        let mut b = [0.0f32; 9];
        a[0] = 1.0;
        b[0] = 3.0;
        a[6] = 1.0;
        b[6] = 2.0;
        // Rotations of +170 deg and -170 deg about y: the short way passes through 180, not 0.
        a[4] = 170f32.to_radians();
        b[4] = -170f32.to_radians();
        let rows = sample(&[a], &[b], 0.5, &[1 | 2 | 8]).unwrap();
        assert!((rows[0][0] - 2.0).abs() < 1e-6 && (rows[0][8] - 1.5).abs() < 1e-6);
        assert!(rows[0][5].abs() > 0.99, "half way is about 180 deg: {:?}", &rows[0][4..8]);
        let none = sample(&[a], &[b], 0.5, &[0]).unwrap();
        assert_eq!(&none[0][..], &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 0.0]);
    }

    #[test]
    fn approximate_slerp_tracks_the_exact_one() {
        // 0x617530's polynomial slerp below a dot of 0.85 stays within ~1e-3 of the exact slerp.
        let a = [0.0, 0.0, 0.0, 1.0];
        let angle = 120f32.to_radians();
        let b = [0.0, (angle / 2.0).sin(), 0.0, (angle / 2.0).cos()];
        for t in [0.0f32, 0.25, 0.5, 0.75, 1.0] {
            let q = blend_quaternion(a, b, t);
            let exact = [0.0, (angle * t / 2.0).sin(), 0.0, (angle * t / 2.0).cos()];
            assert!(close(q, exact, 2e-3), "t {t}: {q:?} vs {exact:?}");
        }
        // Absent incoming rotation: nlerp toward identity.
        let mut rows = vec![[0.0, 0.0, 0.0, 0.0, 0.0, b[1], 0.0, b[3], 2.0, 2.0, 2.0, 0.0]];
        let mut flags = vec![1 | 8];
        blend(&mut rows, &mut flags, &[[0.0; 12]], &[0], 1.0).unwrap();
        assert!(close([rows[0][4], rows[0][5], rows[0][6], rows[0][7]], [0.0, 0.0, 0.0, 1.0], 1e-6));
        assert!((rows[0][8] - 1.0).abs() < 1e-6);
    }
}
