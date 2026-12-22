//! Time-of-impact cast: the conservative advancement 0x641c50 (a thin wrapper of 0x641980) over
//! the engine's GJK distance 0x6414a0 with the convex supports of boxes (0x62e770) and static
//! triangles (0x630900) (physics-contacts.md §5.3a).
//!
//! 0x641c50(A, B, end, start, n, t) moves shape A by D = end - start against a fixed B and calls
//! 0x641980 with a margin of 0.01. The static-pair sweep passes (triangle, box, 0, v h), so the
//! triangle travels by -v h; the box-box pair sweep passes (box A, box B, vA h, vB h). Both convex
//! radii are 0 (0x5bd340), so the cast stops once the GJK distance between the two cores is within
//! R = 0.01 (squared distance - R^2 <= 1e-4).
//!
//! The GJK is the same routine (and the same shared-simplex sub-steps 0x63ff30 / 0x63ff80 /
//! 0x640210 / 0x640640) the character controller uses (character-solver.md §4.2, ported in
//! `crate::solver` for the capsule); here it is written once more over [`Convex`] in plain f32,
//! which equals the x87 at the game's 24-bit precision control. Sum orders follow the native code
//! and are spelled out per call site.

use super::super::math::{M4, V3, neg, normalize, sqrt0, sub};

/// 0.001: advancement reach pad (0x6808fc) and the GJK absolute improvement threshold.
pub const MILLI: f32 = f32::from_bits(0x3a83_126f);
/// -0.001: "not approaching" bound of the advancement (0x6a9f44).
pub const NEGATIVE_MILLI: f32 = f32::from_bits(0xba83_126f);
/// Success band on squared distance minus R^2 (0x6828c0, 9.99999975e-5).
pub const SUCCESS: f32 = f32::from_bits(0x38d1_b717);
/// GJK 2/3-point progress threshold (0x68e424, -9.99999975e-5).
pub const GJK_PROGRESS: f32 = f32::from_bits(0xb8d1_b717);
/// GJK relative convergence factor (0x6f34a0, 1.0000001e-6).
pub const GJK_RELATIVE: f32 = f32::from_bits(0x3586_37be);
/// Margin pushed by 0x641c50 (0x3c23d70a).
pub const CAST_MARGIN: f32 = f32::from_bits(0x3c23_d70a);
/// Port-only safety bound of the (uncapped) native advancement loop; reaching it is reported.
pub const ADVANCEMENT_CAP: u32 = 10_000;

/// A convex shape as the GJK sees it (vtable at shape +0x10: slot 0 radius, slot 1 support).
pub trait Convex {
    /// Slot 0. Boxes and triangles both use 0x5bd340 (0.0).
    fn radius(&self) -> f32 {
        0.0
    }
    /// Slot 1: the support point for direction `d`.
    fn support(&self, d: V3) -> V3;
}

/// Box support 0x62e770 over the shape's half extents (+0x20, as currently shrunk) and its matrix
/// copy (+0x30).
pub struct BoxSupport<'a> {
    pub half: V3,
    pub m: &'a M4,
}

impl Convex for BoxSupport<'_> {
    /// The direction goes into the box frame (0x6120d0: x = (m2 dz + m1 dy) + dx m0,
    /// y = (m4 dx + m6 dz) + m5 dy, z = (m8 dx + m10 dz) + m9 dy); each half extent takes the sign
    /// of its local component (negative only when strictly below zero); the corner goes back to
    /// world space as x = (cy m4 + cz m8) + cx m0, y = (cx m1 + cy m5) + cz m9,
    /// z = (cx m2 + cy m6) + cz m10, plus the position row.
    fn support(&self, d: V3) -> V3 {
        let m = self.m;
        let h = self.half;
        let lx = (m[2] * d[2] + m[1] * d[1]) + d[0] * m[0];
        let ly = (m[4] * d[0] + m[6] * d[2]) + m[5] * d[1];
        let lz = (m[8] * d[0] + m[10] * d[2]) + m[9] * d[1];
        let pick = |l: f32, e: f32| if l < 0.0 { -e } else { e };
        let (cx, cy, cz) = (pick(lx, h[0]), pick(ly, h[1]), pick(lz, h[2]));
        let x = (cy * m[4] + cz * m[8]) + cx * m[0];
        let y = (cx * m[1] + cy * m[5]) + cz * m[9];
        let z = (cx * m[2] + cy * m[6]) + cz * m[10];
        [x + m[12], y + m[13], z + m[14]]
    }
}

/// Static triangle support 0x630900 (vertices at node +0x20/+0x30/+0x40).
pub struct TriSupport<'a> {
    pub v: &'a [V3; 3],
}

impl Convex for TriSupport<'_> {
    /// Dots (V.z d.z + V.y d.y) + d.x V.x; vertex 1 wins over 0 when strictly greater, vertex 2
    /// over the winner when strictly greater (ties keep the lower index).
    fn support(&self, d: V3) -> V3 {
        let dot = |p: V3| (p[2] * d[2] + p[1] * d[1]) + d[0] * p[0];
        let dots = [dot(self.v[0]), dot(self.v[1]), dot(self.v[2])];
        let mut best = 0;
        if dots[1] > dots[0] {
            best = 1;
        }
        if dots[2] > dots[best] {
            best = 2;
        }
        self.v[best]
    }
}

/// (a[o0] b[o0] + a[o1] b[o1]) + a[o2] b[o2].
#[inline]
fn dot(a: V3, b: V3, o: [usize; 3]) -> f32 {
    (a[o[0]] * b[o[0]] + a[o[1]] * b[o[1]]) + a[o[2]] * b[o[2]]
}

const XYZ: [usize; 3] = [0, 1, 2];
const YXZ: [usize; 3] = [1, 0, 2];
const YZX: [usize; 3] = [1, 2, 0];
const ZYX: [usize; 3] = [2, 1, 0];
const ZXY: [usize; 3] = [2, 0, 1];

#[inline]
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn mul(a: V3, s: f32) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
/// a x b with each product formed first and each component stored (0x6124f0).
#[inline]
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Minkowski support 0x640e20 (object {vtable 0x6aa628, A, B}): B is asked first with -d, then A
/// with d; the result is A - B.
fn minkowski(a: &impl Convex, b: &impl Convex, d: V3) -> V3 {
    let sb = b.support(neg(d));
    let sa = a.support(d);
    sub(sa, sb)
}

/// The shared simplex (global 0x2bf2c50): Minkowski points w (+0x00), the two shapes' support points
/// a (+0x40) and b (+0x80) that made them (moved with w; read only by the closest-point pass 0x63fc10),
/// the current closest vector v (+0xc0), the point count (+0xd0) and the largest squared length of any point stored
/// since the reset (+0xd4, kept by the store 0x63f980; only the distance query 0x641170 reads it).
pub(crate) struct Simplex {
    pub(crate) w: [V3; 4],
    pub(crate) a: [V3; 4],
    pub(crate) b: [V3; 4],
    pub(crate) count: usize,
    pub(crate) v: V3,
    pub(crate) max_len2: f32,
}

impl Simplex {
    pub(crate) fn new(v: V3) -> Self {
        Self { w: [[0.0; 3]; 4], a: [[0.0; 3]; 4], b: [[0.0; 3]; 4], count: 0, v, max_len2: 0.0 }
    }
    /// Store 0x63f980: the slot's three points, then +0xd4 = |w|^2 ((y y + z z) + x x) unless +0xd4 is larger.
    fn put(&mut self, slot: usize, w: (V3, V3, V3)) {
        let p = w.0;
        let len2 = (p[1] * p[1] + p[2] * p[2]) + p[0] * p[0];
        if !(self.max_len2 > len2) {
            self.max_len2 = len2;
        }
        self.w[slot] = w.0;
        self.a[slot] = w.1;
        self.b[slot] = w.2;
    }
    fn copy(&mut self, to: usize, from: usize) {
        self.w[to] = self.w[from];
        self.a[to] = self.a[from];
        self.b[to] = self.b[from];
    }
    fn swap01(&mut self) {
        self.w.swap(0, 1);
        self.a.swap(0, 1);
        self.b.swap(0, 1);
    }

    /// Insertion by count (0x63ff30 / 0x63ff80 / 0x640210 / 0x640640); returns "continue". `pa` / `pb` are the
    /// support points of the two shapes that made `w`.
    pub(crate) fn add(&mut self, w: V3, pa: V3, pb: V3) -> bool {
        let new = (w, pa, pb);
        match self.count {
            0 => {
                self.put(0, new);
                self.v = w;
                self.count = 1;
                true
            }
            1 => {
                let e = sub(self.w[0], w);
                let d = dot(e, w, YZX);
                if -d <= 0.0 {
                    self.put(0, new);
                    self.v = w;
                    self.count = 1;
                } else {
                    let lambda = -d / dot(e, e, ZYX);
                    self.v = add(mul(e, lambda), w);
                    self.put(1, new);
                    self.count = 2;
                }
                true
            }
            2 => self.add_to_segment(new),
            3 => self.add_to_triangle(new),
            _ => false,
        }
    }

    /// Progress test of the 2- and 3-point steps: (w - v) . v (z, y then x) below -1e-4.
    fn progress(&self, w: V3) -> bool {
        dot(sub(w, self.v), self.v, ZYX) < GJK_PROGRESS
    }

    /// v = w + e store((-1 / |e|^2) d).
    fn edge(w: V3, e: V3, d: f32) -> V3 {
        let lambda = (-1.0 / dot(e, e, XYZ)) * d;
        add(w, mul(e, lambda))
    }

    fn add_to_segment(&mut self, new: (V3, V3, V3)) -> bool {
        let w = new.0;
        if !self.progress(w) {
            return false;
        }
        // Orientation 0x640130: ((W1 - W0) x (w - W1)) . W0 (y, x then z) < 0 swaps the slots.
        let orientation = dot(cross(sub(self.w[1], self.w[0]), sub(w, self.w[1])), self.w[0], YXZ);
        if orientation < 0.0 {
            self.swap01();
        }
        let e0 = sub(self.w[0], w);
        let e1 = sub(self.w[1], w);
        let d0 = dot(e0, w, YZX);
        let d1 = dot(e1, w, YZX);
        if d0 == 0.0 || d1 == 0.0 {
            return false;
        }
        if d0 >= 0.0 && d1 >= 0.0 {
            self.put(0, new);
            self.v = w;
            self.count = 1;
            return true;
        }
        let n = cross(e0, e1);
        let m0 = cross(e0, n);
        if dot(m0, w, YZX) <= 0.0 && d0 < 0.0 {
            self.v = Self::edge(w, e0, d0);
            self.put(1, new);
            self.count = 2;
            return true;
        }
        let m1 = cross(n, e1);
        if dot(m1, w, YZX) <= 0.0 && d1 < 0.0 {
            self.v = Self::edge(w, e1, d1);
            self.put(0, new);
            self.count = 2;
            return true;
        }
        let lambda = dot(n, w, YZX) / dot(n, n, ZYX);
        self.v = mul(n, lambda);
        self.count = 3;
        if lambda > 0.0 {
            self.put(2, new);
        } else {
            self.copy(2, 0);
            self.put(0, new);
        }
        true
    }

    fn add_to_triangle(&mut self, new: (V3, V3, V3)) -> bool {
        let w = new.0;
        if !self.progress(w) {
            return false;
        }
        let e = [sub(self.w[0], w), sub(self.w[1], w), sub(self.w[2], w)];
        let d = e.map(|e| dot(e, w, ZXY));
        if d.contains(&0.0) {
            return false;
        }
        if d.iter().all(|&d| d >= 0.0) {
            self.put(0, new);
            self.v = w;
            self.count = 1;
            return true;
        }
        // Every side dot (z, x then y) is stored before the region tests and the face division.
        let side = |a: V3| dot(a, w, ZXY);
        let face = |n: V3, s: f32| mul(n, s / dot(n, n, XYZ));
        let x01 = cross(e[1], e[0]);
        let p = side(cross(x01, e[0]));
        let q = side(cross(e[1], x01));
        let s01 = side(x01);
        let x12 = cross(e[2], e[1]);
        let r = side(cross(x12, e[1]));
        let s = side(cross(e[2], x12));
        let s12 = side(x12);
        let x20 = cross(e[0], e[2]);
        let t = side(cross(x20, e[2]));
        let u = side(cross(e[0], x20));
        let s20 = side(x20);
        if s01 <= 0.0 && -p <= 0.0 && -q <= 0.0 {
            self.v = face(x01, s01);
            self.put(2, new);
            self.count = 3;
        } else if s12 <= 0.0 && -r <= 0.0 && -s <= 0.0 {
            self.v = face(x12, s12);
            self.put(0, new);
            self.count = 3;
        } else if r <= 0.0 && q <= 0.0 && d[1] <= 0.0 {
            self.v = Self::edge(w, e[1], d[1]);
            self.put(0, new);
            self.count = 2;
        } else if s20 <= 0.0 && -t <= 0.0 && -u <= 0.0 {
            self.v = face(x20, s20);
            self.put(1, new);
            self.count = 3;
        } else if p <= 0.0 && u <= 0.0 && d[0] <= 0.0 {
            self.v = Self::edge(w, e[0], d[0]);
            self.put(1, new);
            self.count = 2;
        } else if t <= 0.0 && s <= 0.0 && d[2] <= 0.0 {
            self.v = Self::edge(w, e[2], d[2]);
            self.copy(1, 2);
            self.put(0, new);
            self.count = 2;
        } else {
            // Origin inside the tetrahedron: v = 0, distance 0, stop.
            self.put(3, new);
            self.v = [0.0; 3];
            self.count = 4;
            return false;
        }
        true
    }
}

/// GJK distance 0x6414a0 between A moved by `offset` and B. `n` is the first search direction and
/// receives v after every insertion (v points from A's side towards B's). Returns the squared
/// distance, or f32::MAX once a support plane shows the shapes farther apart than `lmax2` allows
/// (squared reach). Also counts its calls in `calls`.
pub fn gjk(a: &impl Convex, b: &impl Convex, offset: V3, n: &mut V3, lmax2: f32) -> f32 {
    let mut simplex = Simplex::new(*n);
    let mut mu = f32::MAX;
    loop {
        let v = *n;
        let w = sub(offset, minkowski(a, b, v));
        // (0x6414a0 also stores the support points; nothing on this path reads them.)
        let vw = dot(w, v, YXZ);
        // Products compared, equality counts. (FLT_MAX * lmax2 is finite in the x87 register but
        // inf in f32; the comparison result is the same for any reachable vw.)
        if vw >= 0.0 && vw * vw >= mu * lmax2 {
            return f32::MAX;
        }
        if GJK_RELATIVE * mu >= mu - vw {
            return mu;
        }
        let go = if simplex.count > 3 { false } else { simplex.add(w, [0.0; 3], [0.0; 3]) };
        *n = simplex.v;
        let next = dot(simplex.v, simplex.v, XYZ);
        let improvement = mu - next;
        mu = next;
        if !go || !(improvement > MILLI) {
            return mu;
        }
    }
}

/// How a cast ended (exits of 0x641980).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CastOutcome {
    Hit,
    /// t >= 1 on entry (cannot happen: t starts at 0).
    MissStart,
    /// GJK distance <= 0: the cores already touch or overlap (deep penetration is not swept).
    MissCoreOverlap,
    /// n . D <= 0.001: not closing.
    MissNotApproaching,
    /// The advanced t is above 1.
    MissBeyond,
    /// t reached 1 without success.
    MissLoopEnd,
    /// Port-only safety exit (the native loop has no cap); counted as unresolved.
    IterationCap,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cast {
    pub outcome: CastOutcome,
    /// Fraction of D (*t after the call; also written on a miss).
    pub t: f32,
    /// Normalised GJK direction at exit (A towards B; the initial -D when GJK never ran an
    /// insertion that changed it).
    pub n: V3,
    /// Squared GJK distance of the last call (f32::MAX beyond reach).
    pub mu: f32,
    pub gjk_calls: u32,
}

impl Cast {
    pub fn hit(&self) -> bool {
        self.outcome == CastOutcome::Hit
    }
}

/// Conservative advancement 0x641980: A moves by `d` against B; margin added to the radii.
pub fn advance(a: &impl Convex, b: &impl Convex, d: V3, margin: f32) -> Cast {
    let mut t = 0.0f32;
    let mut n = neg(d);
    let r = b.radius() + (a.radius() + margin);
    let r2 = r * r;
    let length = sqrt0((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]);
    let reach = (length + r) + MILLI;
    let lmax2 = reach * reach;
    let mut out = Cast { outcome: CastOutcome::MissStart, t, n, mu: 0.0, gjk_calls: 0 };
    if t >= 1.0 {
        return out;
    }
    loop {
        if out.gjk_calls >= ADVANCEMENT_CAP {
            out.outcome = CastOutcome::IterationCap;
            return out;
        }
        let offset = mul(d, -t);
        out.gjk_calls += 1;
        let mu = gjk(a, b, offset, &mut n, lmax2);
        out.mu = mu;
        out.n = n;
        if mu <= 0.0 {
            out.outcome = CastOutcome::MissCoreOverlap;
            return out;
        }
        let q = sub(offset, n);
        n = normalize(n).0;
        out.n = n;
        let approach = -((n[2] * d[2] + n[1] * d[1]) + d[0] * n[0]);
        if approach >= NEGATIVE_MILLI {
            out.outcome = CastOutcome::MissNotApproaching;
            return out;
        }
        let rn = mul(n, r);
        let along = ((q[0] + rn[0]) * n[0] + (q[1] + rn[1]) * n[1]) + (q[2] + rn[2]) * n[2];
        let next = along / approach;
        t = next;
        out.t = t;
        if next < 0.0 {
            t = 0.0;
            out.t = t;
        } else if next > 1.0 {
            out.outcome = CastOutcome::MissBeyond;
            return out;
        }
        if mu - r2 <= SUCCESS {
            out.outcome = CastOutcome::Hit;
            return out;
        }
        if !(t < 1.0) {
            out.outcome = CastOutcome::MissLoopEnd;
            return out;
        }
    }
}

/// 0x641c50: D = end - start (componentwise), margin 0.01.
pub fn conservative_advance(a: &impl Convex, b: &impl Convex, end: V3, start: V3) -> Cast {
    advance(a, b, sub(end, start), CAST_MARGIN)
}

#[cfg(test)]
mod tests {
    use super::super::super::math::{IDENTITY, matrix_from};
    use super::*;

    const FLOOR: [V3; 3] = [[-4000.0, 0.0, -4000.0], [-4000.0, 0.0, 4000.0], [4000.0, 0.0, 4000.0]];

    #[test]
    fn constants_are_the_native_floats() {
        assert_eq!(MILLI, 0.001);
        assert_eq!(CAST_MARGIN, 0.01);
        assert!((SUCCESS - 1e-4).abs() < 1e-11);
        assert!((GJK_PROGRESS + 1e-4).abs() < 1e-11);
        assert!((GJK_RELATIVE - 1.000_000_1e-6).abs() < 1e-13);
    }

    #[test]
    fn box_support_takes_signs_in_the_box_frame_zero_counts_positive() {
        let m = IDENTITY;
        let b = BoxSupport { half: [1.0, 2.0, 3.0], m: &m };
        assert_eq!(b.support([-1.0, 0.0, 0.5]), [-1.0, 2.0, 3.0]);
        assert_eq!(b.support([0.0, -0.0, -1.0]), [1.0, 2.0, -3.0]);
        // Yawed 90 degrees about Y (rows right = (0,0,-1), up, forward = (1,0,0)), at (5, 1, 0).
        let m = matrix_from([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]], [5.0, 1.0, 0.0]);
        let b = BoxSupport { half: [1.0, 2.0, 3.0], m: &m };
        // +x world is the box's +z: the corner is 3 ahead in x; +y up; local x from -z world.
        assert_eq!(b.support([1.0, 1.0, 1.0]), [8.0, 3.0, 1.0]);
    }

    #[test]
    fn triangle_support_strict_greater_ties_keep_lower_index() {
        let t = TriSupport { v: &FLOOR };
        assert_eq!(t.support([0.0, 1.0, 0.0]), FLOOR[0]);
        assert_eq!(t.support([1.0, 0.0, 1.0]), FLOOR[2]);
        assert_eq!(t.support([0.0, 0.0, 1.0]), FLOOR[1]);
    }

    /// Unit box 1 above the floor triangle, moving straight down by 2 (the box is B and the
    /// triangle A moves up by 2, as the static-pair sweep sets it up).
    fn floor_cast(gap: f32, drop: f32) -> Cast {
        let m = matrix_from([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.3, 1.0 + gap, -0.2]);
        let b = BoxSupport { half: [1.0, 1.0, 1.0], m: &m };
        let t = TriSupport { v: &FLOOR };
        conservative_advance(&t, &b, [0.0; 3], [0.0, -drop, 0.0])
    }

    #[test]
    fn cast_stops_at_the_margin_before_the_floor() {
        let c = floor_cast(1.0, 2.0);
        assert!(c.hit(), "{c:?}");
        // Gap 1 closes to R = 0.01: t = 0.99 / 2 (to float precision), normal from the
        // triangle towards the box.
        assert!((c.t - 0.495).abs() < 1e-5, "{c:?}");
        assert!((c.n[1] - 1.0).abs() < 1e-6 && c.n[0].abs() < 1e-6, "{c:?}");
        assert!(c.mu - 0.01 * 0.01 <= SUCCESS);
    }

    #[test]
    fn cast_misses_beyond_reach_not_approaching_and_overlapping() {
        assert_eq!(floor_cast(3.0, 2.0).outcome, CastOutcome::MissBeyond);
        // Sliding along the floor: the triangle moves sideways.
        let m = matrix_from([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 1.5, 0.0]);
        let b = BoxSupport { half: [1.0, 1.0, 1.0], m: &m };
        let t = TriSupport { v: &FLOOR };
        let c = conservative_advance(&t, &b, [0.0; 3], [2.0, 0.0, 0.0]);
        assert_eq!(c.outcome, CastOutcome::MissNotApproaching, "{c:?}");
        // Already through the floor: GJK distance 0, nothing is swept.
        assert_eq!(floor_cast(-0.5, 2.0).outcome, CastOutcome::MissCoreOverlap);
    }

    #[test]
    fn far_targets_exit_on_the_first_gjk_with_flt_max() {
        // 20 m away, moving 0.5 per step: the support plane already rules out a hit.
        let c = floor_cast(20.0, 0.5);
        assert_eq!(c.mu, f32::MAX);
        assert_eq!(c.gjk_calls, 1);
        assert_eq!(c.outcome, CastOutcome::MissBeyond);
    }

    #[test]
    fn box_box_head_on_cast() {
        // Two unit boxes 3 apart (gap 1) on x, A moving +2: hit at (1 - 0.01) / 2.
        let ma = matrix_from([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [-1.5, 0.0, 0.0]);
        let mb = matrix_from([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [1.5, 0.25, 0.1]);
        let a = BoxSupport { half: [1.0, 1.0, 1.0], m: &ma };
        let b = BoxSupport { half: [1.0, 1.0, 1.0], m: &mb };
        let c = conservative_advance(&a, &b, [2.0, 0.0, 0.0], [0.0; 3]);
        assert!(c.hit(), "{c:?}");
        assert!((c.t - 0.495).abs() < 1e-5, "{c:?}");
        assert!((c.n[0] - 1.0).abs() < 1e-6, "{c:?}");
    }
}
