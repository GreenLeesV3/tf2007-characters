//! Manifold reduction 0x633a80: only for lists of 5..255 points. Points are keyed by their
//! normal (11 bits per component), insertion-sorted (equal keys reverse their list order), and in
//! each run of 5 or more equal keys only the deepest point and the extremes along two tangents
//! survive. Output: runs in descending key order, each in its original relative order.

use super::ContactPoint;
use crate::physics::math::*;

const KEY_SCALE: f32 = f32::from_bits(0x401f_ae14); // 2.495

fn key(n: V3) -> i32 {
    let k = |c: f32| ((c + 1.0) * KEY_SCALE) as i32;
    (k(n[2]) << 22) | (k(n[1]) << 11) | k(n[0])
}

pub fn reduce(list: &mut Vec<ContactPoint>) {
    let cnt = list.len();
    if cnt >= 256 || cnt < 5 {
        return;
    }
    let keys: Vec<i32> = list.iter().map(|p| key(p.normal)).collect();
    // Insertion sort into a linked list: walk while key > cur.key, insert before the first
    // element whose key is >= the new key.
    let mut sorted: Vec<usize> = Vec::with_capacity(cnt);
    for i in 0..cnt {
        let at = sorted.iter().position(|&j| !(keys[i] > keys[j])).unwrap_or(sorted.len());
        sorted.insert(at, i);
    }
    let mut out: Vec<ContactPoint> = Vec::with_capacity(cnt);
    let mut s = 0;
    while s < cnt {
        let mut e = s + 1;
        while e < cnt && keys[sorted[e]] == keys[sorted[s]] {
            e += 1;
        }
        let run = &sorted[s..e];
        let first = &list[run[0]];
        let mut deep = run[0];
        let mut maxd = first.depth;
        let mut sum = first.normal;
        for &q in &run[1..] {
            if maxd < list[q].depth {
                deep = q;
                maxd = list[q].depth;
            }
            sum = add(sum, list[q].normal);
        }
        if run.len() < 5 {
            for &q in run {
                out.insert(0, list[q]);
            }
        } else {
            let sn = unit(sum);
            let tmp = [if sn[2] > 0.0 { -1.0 } else { 1.0 }, 1.0, 1.0];
            let u = cross(sn, tmp);
            let v = cross(u, sn);
            let (mut min_u, mut max_u, mut min_v, mut max_v) = (f32::MAX, -f32::MAX, f32::MAX, -f32::MAX);
            let (mut min_u_at, mut max_u_at, mut min_v_at, mut max_v_at) = (None, None, None, None);
            for &q in run {
                let p = list[q].point;
                let du = (u[0] * p[0] + u[1] * p[1]) + u[2] * p[2];
                let dv = (v[0] * p[0] + v[1] * p[1]) + v[2] * p[2];
                if du < min_u {
                    min_u = du;
                    min_u_at = Some(q);
                }
                if du > max_u {
                    max_u = du;
                    max_u_at = Some(q);
                }
                if dv < min_v {
                    min_v = dv;
                    min_v_at = Some(q);
                }
                if dv > max_v {
                    max_v = dv;
                    max_v_at = Some(q);
                }
            }
            for &q in run {
                let keep = q == deep || [min_u_at, max_u_at, min_v_at, max_v_at].contains(&Some(q));
                if keep {
                    out.insert(0, list[q]);
                }
            }
        }
        s = e;
    }
    *list = out;
}
