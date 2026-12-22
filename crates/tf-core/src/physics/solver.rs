//! Contact rows 0x642630 and the projected Gauss-Seidel solver 0x620b20 (physics-contacts.md §4):
//! per joint a normal row (lambda >= 0, bias 0.5 depth / h) and two plane-space friction rows
//! clamped to +-mu lambda_n (pyramid); no restitution, no CFM; warm start from the joints.

use super::body::{Body, rigid_flags};
use super::contact::ContactJoint;
use super::math::*;

#[derive(Clone, Copy, Debug)]
pub struct Row {
    pub ja: V3,
    pub aa: V3,
    pub jb: V3,
    pub ab: V3,
    pub mla: V3,
    pub maa: V3,
    pub mlb: V3,
    pub mab: V3,
    pub lo: f32,
    pub hi: f32,
    pub mu: f32,
    pub bias: f32,
    pub lambda: f32,
    pub m: f32,
    pub rhs: f32,
    /// Body indices (None = static side or a body without a world inverse inertia).
    pub a: Option<usize>,
    pub b: Option<usize>,
    /// Friction rows: index of their normal row.
    pub normal: Option<usize>,
}

/// The three rows of a contact joint between body A (None = static world) and body B.
pub fn joint_rows(j: &ContactJoint, a: Option<usize>, b: Option<usize>, bodies: &[Body], rows: &mut Vec<Row>) {
    let n = j.normal;
    let p = j.point;
    let pb = [n[0] * j.depth + p[0], n[1] * j.depth + p[1], n[2] * j.depth + p[2]];
    let ra = a.map(|i| sub(p, bodies[i].com)).unwrap_or([0.0; 3]);
    let rb = b.map(|i| sub(pb, bodies[i].com)).unwrap_or([0.0; 3]);
    let (t1, t2) = plane_space(n);
    let base = rows.len();
    let mk = |ja: V3, lo: f32, hi: f32, bias: f32, lambda: f32, normal: Option<usize>| {
        let jb = neg(ja);
        Row {
            ja,
            aa: cross(ra, ja),
            jb,
            ab: cross(rb, jb),
            mla: [0.0; 3],
            maa: [0.0; 3],
            mlb: [0.0; 3],
            mab: [0.0; 3],
            lo,
            hi,
            mu: j.mu,
            bias,
            lambda,
            m: 0.0,
            rhs: 0.0,
            a,
            b,
            normal,
        }
    };
    rows.push(mk(n, 0.0, f32::MAX, j.depth * 0.5, j.lambda[0], None));
    rows.push(mk(neg(t1), -f32::MAX, f32::MAX, 0.0, j.lambda[1], Some(base)));
    rows.push(mk(neg(t2), -f32::MAX, f32::MAX, 0.0, j.lambda[2], Some(base)));
}

/// PGS 0x620b20: set-up pass (effective masses, right-hand sides, warm start into the bodies'
/// dv / dw accumulators), then `iterations` sweeps over all rows in order.
pub fn solve(rows: &mut [Row], bodies: &mut [Body], h: f32, iterations: u32) {
    if rows.is_empty() {
        return;
    }
    let inv_h = 1.0 / h;
    for r in rows.iter_mut() {
        let mut d = 0.0f32;
        let mut vr = 0.0f32;
        if let Some(ia) = r.a {
            let ba = &bodies[ia];
            let (v, w) = (ba.v, ba.w);
            vr = ((((v[2] * r.ja[2] + v[1] * r.ja[1]) + r.ja[0] * v[0]) + w[2] * r.aa[2]) + w[1] * r.aa[1])
                + w[0] * r.aa[0];
            match ba.iw {
                None => r.a = None,
                Some(iw) => {
                    r.mla = scale(r.ja, ba.inv_mass);
                    r.maa = iw_mul_a(&iw, r.aa);
                    if ba.flags90 & rigid_flags::INF_MASS_VS_DYNAMIC != 0 && r.b.is_some() {
                        r.mla = [0.0; 3];
                        r.maa = [0.0; 3];
                    }
                    let (ml, ma) = (r.mla, r.maa);
                    d = ((((ml[2] * r.ja[2] + ml[1] * r.ja[1]) + r.ja[0] * ml[0]) + ma[2] * r.aa[2])
                        + ma[1] * r.aa[1])
                        + ma[0] * r.aa[0];
                    let ba = &mut bodies[ia];
                    for k in 0..3 {
                        ba.dv[k] = r.lambda * ml[k] + ba.dv[k];
                    }
                    for k in 0..3 {
                        ba.dw[k] = r.lambda * ma[k] + ba.dw[k];
                    }
                }
            }
        }
        if let Some(ib) = r.b {
            let bb = &bodies[ib];
            let (v, w) = (bb.v, bb.w);
            vr = (((((v[2] * r.jb[2] + v[1] * r.jb[1]) + v[0] * r.jb[0]) + vr) + r.ab[2] * w[2]) + r.ab[1] * w[1])
                + r.ab[0] * w[0];
            match bb.iw {
                None => r.b = None,
                Some(iw) => {
                    r.mlb = scale(r.jb, bb.inv_mass);
                    r.mab = iw_mul_b(&iw, r.ab);
                    if bb.flags90 & rigid_flags::INF_MASS_VS_DYNAMIC != 0 && r.a.is_some() {
                        r.mlb = [0.0; 3];
                        r.mab = [0.0; 3];
                    }
                    let (ml, ma) = (r.mlb, r.mab);
                    d = d + ((ml[2] * r.jb[2] + ml[1] * r.jb[1]) + ml[0] * r.jb[0]);
                    d = ((d + r.ab[2] * ma[2]) + r.ab[1] * ma[1]) + ma[0] * r.ab[0];
                    let bb = &mut bodies[ib];
                    for k in 0..3 {
                        bb.dv[k] = r.lambda * ml[k] + bb.dv[k];
                    }
                    for k in 0..3 {
                        bb.dw[k] = r.lambda * ma[k] + bb.dw[k];
                    }
                }
            }
        }
        let d = d + 0.0;
        r.m = if d == 0.0 { 1.0 } else { 1.0 / d };
        r.rhs = inv_h * r.bias - vr;
    }
    for _ in 0..iterations {
        for n in 0..rows.len() {
            if let Some(n0) = rows[n].normal {
                let hi = (rows[n0].lambda * rows[n].mu).abs();
                rows[n].hi = hi;
                rows[n].lo = -hi;
            }
            let r = &mut rows[n];
            let mut jv = 0.0f32;
            if let Some(ia) = r.a {
                let (dv, dw) = (bodies[ia].dv, bodies[ia].dw);
                jv = ((((dv[2] * r.ja[2] + dv[1] * r.ja[1]) + dv[0] * r.ja[0]) + r.aa[2] * dw[2]) + r.aa[1] * dw[1])
                    + r.aa[0] * dw[0];
            }
            if let Some(ib) = r.b {
                let (dv, dw) = (bodies[ib].dv, bodies[ib].dw);
                jv = jv + ((r.jb[2] * dv[2] + r.jb[1] * dv[1]) + dv[0] * r.jb[0]);
                jv = ((jv + r.ab[2] * dw[2]) + r.ab[1] * dw[1]) + r.ab[0] * dw[0];
            }
            let x = (r.rhs - jv) * r.m;
            let x = x + r.lambda;
            let capped = if x <= r.hi { x } else { r.hi };
            let clamped = if capped < r.lo { r.lo } else if x <= r.hi { x } else { r.hi };
            let delta = clamped - r.lambda;
            r.lambda = clamped;
            if let Some(ia) = r.a {
                let ba = &mut bodies[ia];
                for k in 0..3 {
                    ba.dv[k] = delta * r.mla[k] + ba.dv[k];
                }
                for k in 0..3 {
                    ba.dw[k] = delta * r.maa[k] + ba.dw[k];
                }
            }
            if let Some(ib) = r.b {
                let bb = &mut bodies[ib];
                for k in 0..3 {
                    bb.dv[k] = delta * r.mlb[k] + bb.dv[k];
                }
                for k in 0..3 {
                    bb.dw[k] = delta * r.mab[k] + bb.dw[k];
                }
            }
        }
    }
}
