//! Dynamic body: rigid state (rigid = phys+0x34, 0xa0 bytes) and the scene object flags
//! (phys, 0x80 bytes), physics-contacts.md §1.1-1.2, with the integrators 0x625900 / 0x625ad0,
//! the world inverse inertia 0x625d60, the matrix sync 0x625c80 and the sleep test 0x6231b0.

use super::math::*;
use super::compound::ShapeList;
use super::shape::BoxShape;

/// Rigid flags +0x90.
pub mod rigid_flags {
    /// 0x1: angular damping torque -60 w.
    pub const DAMP_ANGULAR: u32 = 0x1;
    /// 0x2: spin cap 10 rad/s.
    pub const CAP_SPIN: u32 = 0x2;
    /// 0x4: infinite mass against dynamic partners in the solver.
    pub const INF_MASS_VS_DYNAMIC: u32 = 0x4;
    /// Props (0x4f6050): damping + cap.
    pub const PROP: u32 = DAMP_ANGULAR | CAP_SPIN;
}

/// Scene object flags +0x2a.
pub mod phys_flags {
    pub const ACTIVE: u16 = 0x1;
    pub const ASLEEP: u16 = 0x2;
    pub const GRAVITY: u16 = 0x4;
    /// Skipped by the integrators.
    pub const FROZEN: u16 = 0x8;
}

const DAMPING: f32 = 60.0;
const SPIN_CAP_SQ: f32 = 100.0;
const SPIN_CAP: f32 = 10.0;
const QUIET_V_SQ: f32 = f32::from_bits(0x3b03_126f); // 0.002
const QUIET_W_SQ: f32 = f32::from_bits(0x3a83_126f); // 0.001
const WAKE_SQ: f32 = f32::from_bits(0x38d1_b717); // 0.0001
const SLEEP_TIME: f32 = 0.25;

#[derive(Clone, Debug)]
pub struct Body {
    /// +0x00 centre of mass (world).
    pub com: V3,
    /// +0x10 orientation (x, y, z, w).
    pub quat: [f32; 4],
    /// +0x20 / +0x30 linear and angular velocity (world).
    pub v: V3,
    pub w: V3,
    /// +0x40 centre-of-mass offset in the body frame.
    pub com_offset: V3,
    /// +0x50 / +0x60 force and torque accumulators.
    pub force: V3,
    pub torque: V3,
    /// The same slots during the solve: accumulated velocity / angular velocity changes.
    pub dv: V3,
    pub dw: V3,
    pub mass: f32,
    pub inv_mass: f32,
    /// +0x78 inverse inertia diagonal (body frame).
    pub inv_inertia: V3,
    /// +0x90 ([`rigid_flags`]).
    pub flags90: u32,
    /// +0x94 world inverse inertia, present while the body's island is being stepped.
    pub iw: Option<M4>,
    /// phys+0x2a ([`phys_flags`]) and the quiet-step counter phys+0x28.
    pub flags: u16,
    pub sleep_count: i16,
    /// phys+0x40 world matrix (rows right / up / forward, position).
    pub matrix: M4,
    /// The shape header: the box itself, or for a compound body the shape list's flags (0x06),
    /// group and material (its half extents are unused, the children are in [`Body::list`]).
    pub shape: BoxShape,
    /// Children of a compound body (shape type 8); `None` for a single box.
    pub list: Option<ShapeList>,
    /// Host entity thrown flag (entity +0xa9 & 8), read by [`super::host::thrown_flag_rule`].
    pub entity_thrown: bool,
    /// phys+0x4c, the time-of-impact fraction scratch.
    pub toi_s: f32,
    /// Broadphase box (shape AABB widened by 0.1 v for continuous shapes, 0x622e00).
    pub broadphase: (V3, V3),
    pub island: usize,
}

impl Body {
    pub fn is_asleep(&self) -> bool {
        self.flags & phys_flags::ASLEEP != 0
    }
    pub fn is_frozen(&self) -> bool {
        self.flags & phys_flags::FROZEN != 0
    }

    /// Box inertia 0x625690 + 0x624ea0: k = m / 3 (constant 0x3eaaaaab), I = (b^2 + c^2) k etc.,
    /// inverses stored (0 for a zero value).
    pub fn set_box_mass(&mut self, mass: f32, half: V3) {
        self.mass = mass;
        self.inv_mass = if mass == 0.0 { 0.0 } else { 1.0 / mass };
        let (xx, yy, zz) = (half[0] * half[0], half[1] * half[1], half[2] * half[2]);
        let k = mass * f32::from_bits(0x3eaa_aaab);
        let i = [(zz + yy) * k, (zz + xx) * k, (yy + xx) * k];
        self.inv_inertia = i.map(|v| if v == 0.0 { 0.0 } else { 1.0 / v });
    }

    /// World inverse inertia 0x625d60: (R^T D) R with R from the quaternion.
    pub fn world_inverse_inertia(&self) -> M4 {
        let r = quat_matrix(self.quat);
        let mut d = [0.0f32; 16];
        d[0] = self.inv_inertia[0];
        d[5] = self.inv_inertia[1];
        d[10] = self.inv_inertia[2];
        d[15] = 1.0;
        let t = mat_mul3(&transpose3(&r), &d);
        mat_mul3(&t, &r)
    }

    /// Gravity of the island step (0x634ce6): F.y = m g + F.y.
    pub fn apply_gravity(&mut self, g: f32) {
        if self.flags & phys_flags::GRAVITY != 0 {
            self.force[1] = self.mass * g + self.force[1];
        }
    }

    /// Velocity integration 0x625900: damping torque (flag 1) from the previous w, v += F h / m,
    /// w += Iw (tau h), then the spin cap (flag 2) on the new w; accumulators cleared.
    pub fn integrate_velocity(&mut self, h: f32, iw: &M4) {
        if self.flags90 & rigid_flags::DAMP_ANGULAR != 0 {
            for k in 0..3 {
                let d = self.w[k] * DAMPING;
                self.torque[k] = self.torque[k] - d;
            }
        }
        let s = h * self.inv_mass;
        for k in 0..3 {
            self.v[k] = s * self.force[k] + self.v[k];
        }
        let t = scale(self.torque, h);
        let i = |k: usize| iw[k];
        let w = self.w;
        self.w = [
            ((i(8) * t[2] + i(4) * t[1]) + t[0] * i(0)) + w[0],
            ((i(1) * t[0] + i(9) * t[2]) + i(5) * t[1]) + w[1],
            ((i(2) * t[0] + i(10) * t[2]) + i(6) * t[1]) + w[2],
        ];
        if self.flags90 & rigid_flags::CAP_SPIN != 0 {
            let s2 = (self.w[0] * self.w[0] + self.w[1] * self.w[1]) + self.w[2] * self.w[2];
            if s2 > SPIN_CAP_SQ {
                let k = SPIN_CAP / s2.sqrt();
                self.w = scale(self.w, k);
            }
        }
        self.force = [0.0; 3];
        self.torque = [0.0; 3];
    }

    /// Solver result 0x625f40: v = dv + v, w = w + dw.
    pub fn apply_solver_delta(&mut self) {
        for k in 0..3 {
            self.v[k] = self.dv[k] + self.v[k];
            self.w[k] = self.w[k] + self.dw[k];
        }
        self.dv = [0.0; 3];
        self.dw = [0.0; 3];
    }

    /// Position integration 0x625ad0: x += h v; q += (h/2) (w (x) q); q normalised.
    pub fn integrate_position(&mut self, h: f32) {
        let dx = scale(self.v, h);
        self.com = add(dx, self.com);
        let q = self.quat;
        let w = self.w;
        let c = cross(w, [q[0], q[1], q[2]]);
        let t = scale(w, q[3]);
        let dq = [t[0] + c[0], t[1] + c[1], t[2] + c[2], -((q[2] * w[2] + q[1] * w[1]) + w[0] * q[0])];
        let hh = h * 0.5;
        let mut n = [0.0f32; 4];
        for k in 0..4 {
            n[k] = dq[k] * hh + q[k];
        }
        let l = (((n[0] * n[0] + n[1] * n[1]) + n[2] * n[2]) + n[3] * n[3]).sqrt();
        let inverse = 1.0 / l;
        for v in &mut n {
            *v = inverse * *v;
        }
        self.quat = n;
        self.force = [0.0; 3];
        self.torque = [0.0; 3];
    }

    /// Matrix sync 0x625c80: rotation from the quaternion, position = com - c R.
    pub fn sync_matrix(&mut self) {
        let mut m = quat_matrix(self.quat);
        let c = self.com_offset;
        let z = (m[2] * c[0] + m[10] * c[2]) + m[6] * c[1];
        let x = (m[8] * c[2] + m[4] * c[1]) + c[0] * m[0];
        let y = (m[1] * c[0] + m[9] * c[2]) + m[5] * c[1];
        m[12] = self.com[0] - x;
        m[13] = self.com[1] - y;
        m[14] = self.com[2] - z;
        m[15] = 1.0;
        self.matrix = m;
        self.set_shape_matrix(&m);
    }

    /// Rigid state from the matrix (0x625c00, used by placement 0x623550 and the time-of-impact
    /// move 0x623370): q = matrix_quat, com = pos + c R (the z sum stored before the add).
    pub fn sync_from_matrix(&mut self) {
        let m = self.matrix;
        self.quat = matrix_quat(&m);
        let c = self.com_offset;
        let xs = (m[8] * c[2] + m[4] * c[1]) + c[0] * m[0];
        let ys = (m[9] * c[2] + m[5] * c[1]) + m[1] * c[0];
        let zs = (m[10] * c[2] + m[6] * c[1]) + m[2] * c[0];
        self.com = [xs + m[12], ys + m[13], m[14] + zs];
        self.set_shape_matrix(&m);
    }

    /// Shape matrix setter (vtable +4): the box 0x62f030, or the list 0x628650.
    pub fn set_shape_matrix(&mut self, m: &M4) {
        match &mut self.list {
            Some(l) => {
                self.shape.matrix = *m;
                l.set_matrix(m);
            }
            None => self.shape.set_matrix(m),
        }
    }

    /// Shape AABB (vtable +0x10): box 0x62dc70 or list 0x627dd0 (the stored union).
    pub fn shape_aabb(&self) -> (V3, V3) {
        match &self.list {
            Some(l) => l.aabb(),
            None => self.shape.aabb(),
        }
    }

    pub fn is_compound(&self) -> bool {
        self.list.is_some()
    }

    /// Broadphase box update 0x622e00.
    pub fn update_broadphase(&mut self) {
        let (mut lo, mut hi) = self.shape_aabb();
        if self.shape.flags & super::shape::flags::CONTINUOUS != 0 {
            for k in 0..3 {
                if self.v[k] > 0.0 {
                    hi[k] = self.v[k] * 0.1 + hi[k];
                } else {
                    lo[k] = self.v[k] * 0.1 + lo[k];
                }
            }
        }
        self.broadphase = (lo, hi);
    }

    /// Sleep test 0x6231b0 with inv_h = 1/h of the island pass. Quiet when |v|^2 < 0.002 and
    /// |w|^2 < 0.001; an awake quiet body counts and falls asleep when the counter exceeds
    /// trunc(0.25 inv_h); a moving awake body keeps its counter; an asleep body moving above
    /// 0.0001 wakes. Asleep: counter 0, v = w = 0.
    pub fn sleep_test(&mut self, inv_h: f32) {
        let vs = (self.v[0] * self.v[0] + self.v[1] * self.v[1]) + self.v[2] * self.v[2];
        let ws = (self.w[0] * self.w[0] + self.w[1] * self.w[1]) + self.w[2] * self.w[2];
        if vs < QUIET_V_SQ && ws < QUIET_W_SQ {
            if !self.is_asleep() {
                self.sleep_count = self.sleep_count.wrapping_add(1);
                let n = (inv_h * SLEEP_TIME) as i32;
                if i32::from(self.sleep_count) > n {
                    self.flags |= phys_flags::ASLEEP;
                }
            }
        } else if self.is_asleep() && (vs > WAKE_SQ || ws > WAKE_SQ) {
            self.flags &= !phys_flags::ASLEEP;
            self.sleep_count = 0;
        }
        if self.is_asleep() {
            self.sleep_count = 0;
            self.v = [0.0; 3];
            self.w = [0.0; 3];
        }
    }
}
