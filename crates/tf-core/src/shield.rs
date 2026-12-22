//! Block shield ("egg shield", research shield.md): opacity timing, the hit flash, the robot-form and
//! vehicle-form placement matrices, the hit-point projection and the spray frame.
//!
//! Matrices here are native row-vector affines (`v_world = v_local · M`): `Frame::rows` are the local
//! X / Y / Z axes and `t` the translation. A glam `Mat4` built with `from_cols_array` over a native
//! 16-float matrix has the same layout (column k = native row k); `Frame::from_mat4` / `to_mat4` use it.
use glam::{Mat4, Vec3};

/// Opacity target while the shield-up bit is set (0x4729f3, 0x3e4ccccd).
pub const BLOCK_TARGET: f32 = 0.2;
/// Drawn while the opacity is above this (0x465704, `[0x67c384]`).
pub const SHOW: f32 = 0.01;

/// Per-actor shield state: opacity `A+0x4bc`, target `A+0x4b8` and the shield-up bit
/// `A+0x630 & 0x100` as the last tick left it.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Shield {
    pub opacity: f32,
    pub target: f32,
    pub up: bool,
}

impl Shield {
    /// Tick step 7 (0x4729f3): the bit from the previous tick holds the target at 0.2.
    pub fn begin_tick(&mut self) {
        if self.up {
            self.target = BLOCK_TARGET;
        }
    }

    /// Flash 0x44ad60 (`A+0x630 & 8` suppression not modelled): target = opacity = 1.0.
    pub fn flash(&mut self) {
        self.target = 1.0;
        self.opacity = 1.0;
    }

    /// Steps 9-10: the bit is cleared each tick and set again by the block state's tick A 0x4105a0,
    /// except for Bonecrusher (14) and for Brawl (2) when the level object `[0x7186c0]` exists with
    /// level id `+0xc` = 0. `brawl_level_zero` is that level condition (false without a level).
    pub fn set_up(&mut self, blocking: bool, category: u8, brawl_level_zero: bool) {
        self.up = blocking && category != 14 && !(category == 2 && brawl_level_zero);
    }

    /// Step 15 (0x472ad8, seek 0x4ab000): O += (T - O)(1 - 2^(-5 dt)), then T := 0.
    pub fn seek(&mut self, dt: f32) {
        let k = 1.0 - (-5.0 * dt).exp2();
        self.opacity += (self.target - self.opacity) * k;
        self.target = 0.0;
    }

    /// Draw gate on the opacity (0x465704): strictly above 0.01.
    pub fn visible(&self) -> bool {
        self.opacity > SHOW
    }

    /// 0x5576d0: opacity >= 1 draws plain (1.0); 0 < O < 1 sets the global alpha override O.
    pub fn alpha(&self) -> f32 {
        self.opacity.min(1.0)
    }
}

/// An actor's susceptibility bytes after setup: 0x55 everywhere except EXPLOSION (byte 1 low) = 0.5
/// (0x4facf0(0.5) at 0x4717f8; live 55 53 55 55 55 55).
pub const ACTOR_SUSCEPTIBILITY: [u8; 6] = [0x55, 0x53, 0x55, 0x55, 0x55, 0x55];

/// The block state's bytes (init 0x4545f0 -> 0x4fae80(1)): PROJECTILE (byte 3 high), ARMOURPEN (byte 4
/// high) and MISSILE (byte 4 low) zeroed (live 55 53 55 05 00 55).
pub fn blocking_bytes(base: [u8; 6]) -> [u8; 6] {
    let mut b = base;
    b[3] &= 0x0f;
    b[4] = 0;
    b
}

/// SetPhysicsState immunities (0x43b5b0, AI-3) [Observed]: `immunetoshots=` -> 0x4fae80 (PROJECTILE byte 3 high,
/// ARMOURPEN byte 4 high, MISSILE byte 4 low), `immunetothrown=` -> 0x4facb0 (THROWN byte 0 low), `immunetomelee=`
/// -> 0x4faef0 (byte 1 high, byte 2 low); each writes nibble code 0 (factor 0.0) when immune, else 5 (1.0).
pub fn set_immunity(bytes: &mut [u8; 6], shots: Option<bool>, thrown: Option<bool>, melee: Option<bool>) {
    let code = |immune: bool| if immune { 0u8 } else { 5 };
    if let Some(i) = shots {
        let c = code(i);
        bytes[3] = (bytes[3] & 0x0f) | (c << 4);
        bytes[4] = (c << 4) | c;
    }
    if let Some(i) = thrown {
        bytes[0] = (bytes[0] & 0xf0) | code(i);
    }
    if let Some(i) = melee {
        let c = code(i);
        bytes[1] = (bytes[1] & 0x0f) | (c << 4);
        bytes[2] = (bytes[2] & 0xf0) | c;
    }
}

/// Damage factor of an impact while blocking. Block init 0x4545f0 saves the PROJECTILE (b3 hi),
/// ARMOURPEN (b4 hi) and MISSILE (b4 lo) nibbles of `A+0x9d2` and zeroes them with 0x4fae80(1);
/// block exit 0x410650 restores them. Impacts 10..13 / 14..17 / 18..20 read those nibbles
/// (0x4f3f20), so they take 0; every other impact keeps the default 1.0 (nibble 5).
pub fn block_susceptibility(impact: u8) -> f32 {
    let bytes = [0x55, 0x55, 0x55, 0x05, 0x00, 0x55];
    crate::firing::susceptibility(&bytes, impact)
}

/// 0x4f3e20 on a record's susceptibility bytes: immune to shots when the PROJECTILE nibble (byte 3 high) and both
/// ARMOURPEN / MISSILE nibbles (byte 4) are 0.
pub fn projectile_immune(bytes: &[u8; 6]) -> bool {
    bytes[3] & 0xf0 == 0 && bytes[4] == 0
}

/// The projectile-immune test 0x4f3e20 under the blocking set: PROJECTILE, MISSILE and ARMOURPEN
/// impacts (ids 10..20) reach a blocker as zero-damage hits and flash the shield (0x465160).
pub fn blocked_projectile(impact: u8) -> bool {
    (10..=20).contains(&impact)
}

/// Native row-vector affine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub rows: [Vec3; 3],
    pub t: Vec3,
}

impl Frame {
    pub const IDENTITY: Self = Self { rows: [Vec3::X, Vec3::Y, Vec3::Z], t: Vec3::ZERO };

    pub fn from_mat4(m: &Mat4) -> Self {
        Self { rows: [m.x_axis.truncate(), m.y_axis.truncate(), m.z_axis.truncate()], t: m.w_axis.truncate() }
    }

    pub fn to_mat4(&self) -> Mat4 {
        Mat4::from_cols(self.rows[0].extend(0.0), self.rows[1].extend(0.0), self.rows[2].extend(0.0), self.t.extend(1.0))
    }

    /// `self · other` (apply self, then other).
    pub fn then(&self, other: &Frame) -> Frame {
        let lin = |v: Vec3| other.rows[0] * v.x + other.rows[1] * v.y + other.rows[2] * v.z;
        Frame { rows: [lin(self.rows[0]), lin(self.rows[1]), lin(self.rows[2])], t: lin(self.t) + other.t }
    }
}

/// Sine and cosine of a 16-bit angle from the game's table (0x2c2b220: s at `a >> 1`, c at
/// `(a + 0x4000) >> 1`, 15-bit masks).
fn sin_cos(units: i32) -> (f32, f32) {
    let table = crate::rotation::sine_table();
    (table[((units >> 1) & 0x7fff) as usize], table[((units.wrapping_add(0x4000) >> 1) & 0x7fff) as usize])
}

/// 0x613a60: pre-multiply by a rotation about local Y: X' = cX - sZ, Z' = sX + cZ.
pub fn rot_y(m: &mut Frame, units: i32) {
    let (s, c) = sin_cos(units);
    let [x, _, z] = m.rows;
    m.rows[0] = x * c - z * s;
    m.rows[2] = x * s + z * c;
}

/// 0x613840: about local X: Y' = cY + sZ, Z' = cZ - sY.
pub fn rot_x(m: &mut Frame, units: i32) {
    let (s, c) = sin_cos(units);
    let [_, y, z] = m.rows;
    m.rows[1] = y * c + z * s;
    m.rows[2] = z * c - y * s;
}

/// 0x613c00: about local Z: X' = cX + sY, Y' = cY - sX.
pub fn rot_z(m: &mut Frame, units: i32) {
    let (s, c) = sin_cos(units);
    let [x, y, _] = m.rows;
    m.rows[0] = x * c + y * s;
    m.rows[1] = y * c - x * s;
}

/// One case of the robot-form table 0x439570 (shield.md 2.4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// Rotations applied to the bone matrix, in order: (axis 'x' / 'y' / 'z', 16-bit units).
    pub bone: &'static [(char, i32)],
    /// The actor matrix pre-multiplied by RotY(180 deg).
    pub flip: bool,
    pub scale: Vec3,
    /// ox / oz along the shield's own normalized X / Z rows, oy along world Y.
    pub offset: Vec3,
}

const RZ_M90: (char, i32) = ('z', 0xc000);

/// Category (`A+0x5e4`, G1 Megatron already mapped to 1) -> placement (jump table 0x439c24).
pub fn placement(category: u8) -> Placement {
    let p = |bone, flip, s: [f32; 3], o: [f32; 3]| Placement { bone, flip, scale: Vec3::from_array(s), offset: Vec3::from_array(o) };
    const OPTIMUS: &[(char, i32)] = &[RZ_M90, ('y', 0x4000)];
    const BEE: &[(char, i32)] = &[RZ_M90];
    const IRONHIDE: &[(char, i32)] = &[('x', 0xc000)];
    const MEGATRON: &[(char, i32)] = &[('y', 0x8000), ('x', 0xc000)];
    const TRIPLEC: &[(char, i32)] = &[RZ_M90, ('x', -0x1555)];
    const PICKUP: &[(char, i32)] = &[RZ_M90, ('y', 0xc000)];
    match category {
        1 => p(OPTIMUS, true, [1.3; 3], [0.0, 0.0, -0.65]),
        3 | 4 => p(BEE, true, [1.3; 3], [0.0, -0.5, 0.0]),
        7 => p(IRONHIDE, true, [1.3; 3], [0.0, -0.5, 0.0]),
        8 => p(MEGATRON, false, [1.5; 3], [0.45, -1.0, 1.5]),
        10 => p(OPTIMUS, true, [1.2; 3], [0.0, -0.5, 0.0]),
        11 => p(&[], true, [1.4; 3], [0.0, -0.8, 0.0]),
        15 => p(TRIPLEC, true, [1.0; 3], [0.0, 0.0, 0.0]),
        24 | 25 | 28 | 29 => p(TRIPLEC, true, [1.7, 1.3, 1.3], [0.0, -1.5, 0.0]),
        26 | 27 => p(PICKUP, true, [1.5; 3], [0.0, -0.2, 0.0]),
        30 | 31 => p(OPTIMUS, true, [1.5; 3], [0.0, -1.2, 0.0]),
        _ => p(BEE, false, [1.3; 3], [0.0, -0.5, 0.0]),
    }
}

/// Robot-form shield matrix 0x439570 (shield.md 2.3). `bone` = the model-space matrix of the `waist`
/// joint (`def+0x5e4`, copied by the pose callback; the native rotates `A+0x180` in place, this works
/// on a copy), `actor` = the actor matrix `A+0x100` (yaw basis x SCALE, position), `extent` = the
/// physics capsule's AABB half-extents (r, half-segment + r, r).
pub fn robot_matrix(category: u8, g1_megatron: bool, bone: &Frame, actor: &Frame, extent: Vec3) -> Frame {
    let c = if category == 8 && g1_megatron { 1 } else { category };
    let case = placement(c);
    let mut b = *bone;
    for &(axis, units) in case.bone {
        match axis {
            'x' => rot_x(&mut b, units),
            'y' => rot_y(&mut b, units),
            _ => rot_z(&mut b, units),
        }
    }
    let mut l = *actor;
    if case.flip {
        rot_y(&mut l, 0x8000);
    }
    let mut m = b.then(&l);
    let v = extent * case.scale;
    for k in 0..3 {
        m.rows[k] *= v[k];
    }
    let n0 = m.rows[0].normalize_or_zero();
    let n2 = m.rows[2].normalize_or_zero();
    m.t += n0 * case.offset.x + n2 * case.offset.z + Vec3::new(0.0, case.offset.y, 0.0);
    m
}

/// Vehicle-form shield matrix 0x44ca60 (shield.md 3): RotX(90 deg) · diag(1.5 ex, ex, 1.5 ez) ·
/// body, with e = the physics box half-extents (the y scale reads e.x again, a native quirk).
pub fn vehicle_matrix(extent: Vec3, body: &Frame) -> Frame {
    let s = Frame { rows: [Vec3::X * (1.5 * extent.x), Vec3::Y * extent.x, Vec3::Z * (1.5 * extent.z)], t: Vec3::ZERO };
    let r = Frame { rows: [Vec3::X, Vec3::Z, -Vec3::Y], t: Vec3::ZERO };
    r.then(&s).then(body)
}

/// Hit-point projection 0x44a7a0 onto the shield capsule built from the cached shield matrix
/// (robot form: radius |row 0|, half-segment 0.25 |row 1|, axis = row 1, centre = translation). A ray
/// from `position - 10 d` along d = normalize(position - p), length 20; on a hit the point becomes the
/// surface point, else it stays. `position` = the actor's model position (0x445460).
pub fn project_hit(shield: &Frame, position: Vec3, p: Vec3) -> Vec3 {
    let radius = shield.rows[0].length();
    let half = 0.25 * shield.rows[1].length();
    let axis = shield.rows[1].normalize_or_zero();
    let d = (position - p).normalize_or_zero();
    if radius <= 0.0 || d == Vec3::ZERO {
        return p;
    }
    let origin = position - d * 10.0;
    ray_capsule(origin, d, 20.0, shield.t - axis * half, shield.t + axis * half, radius).map_or(p, |t| origin + d * t)
}

/// First hit distance of a ray against a capsule (segment a-b, radius r), within `length`.
fn ray_capsule(o: Vec3, d: Vec3, length: f32, a: Vec3, b: Vec3, r: f32) -> Option<f32> {
    let mut best: Option<f32> = None;
    let mut take = |t: f32| {
        if (0.0..=length).contains(&t) && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    };
    let ab = b - a;
    let len2 = ab.length_squared();
    // Cylinder part.
    if len2 > 0.0 {
        let ao = o - a;
        let dd = d - ab * (d.dot(ab) / len2);
        let oo = ao - ab * (ao.dot(ab) / len2);
        let qa = dd.dot(dd);
        let qb = 2.0 * dd.dot(oo);
        let qc = oo.dot(oo) - r * r;
        let disc = qb * qb - 4.0 * qa * qc;
        if qa > 0.0 && disc >= 0.0 {
            let t = (-qb - disc.sqrt()) / (2.0 * qa);
            let s = (o + d * t - a).dot(ab) / len2;
            if (0.0..=1.0).contains(&s) {
                take(t);
            }
        }
    }
    // End spheres.
    for c in [a, b] {
        let oc = o - c;
        let qb = oc.dot(d);
        let disc = qb * qb - (oc.dot(oc) - r * r);
        if disc >= 0.0 {
            take(-qb - disc.sqrt());
        }
    }
    best
}

/// Spray frame 0x614c80 from identity: row 1 = dir, row 0 = normalize(dir x (0, 0, 1)), row 2 =
/// row 0 x dir (degenerate when dir is parallel to Z, as native).
pub fn spray_frame(dir: Vec3) -> [Vec3; 3] {
    let x = dir.cross(Vec3::Z).normalize_or_zero();
    [x, dir, x.cross(dir)]
}

/// Particle type of the flash spray: ShieldDec for a Decepticon (`def+0x28` == 1), else ShieldAuto.
pub fn spray_type(decepticon: bool) -> &'static str {
    if decepticon { "ShieldDec" } else { "ShieldAuto" }
}

/// A point through the affine.
pub fn transform_point(m: &Frame, p: Vec3) -> Vec3 {
    m.rows[0] * p.x + m.rows[1] * p.y + m.rows[2] * p.z + m.t
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn opacity_timing() {
        // Hold block: T = 0.2 each tick, O -> 0.2; release: O decays below 0.01 after ~0.86 s.
        let mut s = Shield::default();
        let dt = 1.0 / 60.0;
        s.set_up(true, 3, false);
        for _ in 0..240 {
            s.begin_tick();
            s.seek(dt);
        }
        assert!((s.opacity - 0.2).abs() < 1e-4, "{}", s.opacity);
        s.set_up(false, 3, false);
        let mut frames = 0;
        while s.visible() {
            s.begin_tick();
            s.seek(dt);
            frames += 1;
        }
        // log2(20) / 5 = 0.864 s = 51.9 frames.
        assert!((51..=53).contains(&frames), "{frames}");
        s.flash();
        assert_eq!(s.alpha(), 1.0);
        // Bonecrusher never raises the bit.
        s.set_up(true, 14, false);
        assert!(!s.up);
    }

    #[test]
    fn block_immunity() {
        assert_eq!(block_susceptibility(11), 0.0);
        assert_eq!(block_susceptibility(16), 0.0);
        assert_eq!(block_susceptibility(19), 0.0);
        assert_eq!(block_susceptibility(8), 1.0); // explosions still hurt
        assert_eq!(block_susceptibility(22), 1.0); // melee
        assert_eq!(blocking_bytes(ACTOR_SUSCEPTIBILITY), [0x55, 0x53, 0x55, 0x05, 0x00, 0x55]);
        assert_eq!(crate::firing::susceptibility(&ACTOR_SUSCEPTIBILITY, 8), 0.5);
    }

    #[test]
    fn bumblebee_worked_case() {
        // Identity bone at (0, 3, 0) in model space, actor at the origin facing native +Z, capsule
        // (1.69, 0.46475): Rz(-90) maps rows to (-Y, X, Z); flip negates rows 0 and 2 of the actor.
        let bone = Frame { t: Vec3::new(0.0, 3.0, 0.0), ..Frame::IDENTITY };
        let h = Vec3::new(1.69, 0.46475 + 1.69, 1.69);
        let m = robot_matrix(3, false, &bone, &Frame::IDENTITY, h);
        let close = |a: Vec3, b: Vec3| (a - b).length() < 1e-4;
        assert!(close(m.rows[0], Vec3::new(0.0, -1.0, 0.0) * 1.69 * 1.3), "{:?}", m.rows);
        assert!(close(m.rows[1], Vec3::new(-1.0, 0.0, 0.0) * 2.15475 * 1.3), "{:?}", m.rows);
        assert!(close(m.rows[2], Vec3::new(0.0, 0.0, -1.0) * 1.69 * 1.3), "{:?}", m.rows);
        assert!(close(m.t, Vec3::new(0.0, 2.5, 0.0)), "{:?}", m.t);
    }

    #[test]
    fn projection_lands_on_the_capsule() {
        let shield = Frame { rows: [Vec3::X * 2.0, Vec3::Y * 4.0, Vec3::Z * 2.0], t: Vec3::new(0.0, 3.0, 0.0) };
        let p = project_hit(&shield, Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, 3.0, 5.0));
        assert!((p - Vec3::new(0.0, 3.0, 2.0)).length() < 1e-4, "{p:?}");
        let f = spray_frame(Vec3::Y);
        assert!((f[0] - Vec3::X).length() < 1e-6 && f[1] == Vec3::Y);
    }
}

#[cfg(test)]
mod immunity_tests {
    use super::*;

    #[test]
    fn shot_immunity_makes_a_record_projectile_immune() {
        // The player's vehicle body (55 55 55 52 55 51) and an AI's (all 55) are not immune by default.
        assert!(!projectile_immune(&[0x55, 0x55, 0x55, 0x52, 0x55, 0x51]));
        assert!(!projectile_immune(&[0x55; 6]));
        let mut b = [0x55, 0x55, 0x55, 0x52, 0x55, 0x51];
        set_immunity(&mut b, Some(true), None, None);
        assert_eq!(b, [0x55, 0x55, 0x55, 0x02, 0x00, 0x51]);
        assert!(projectile_immune(&b));
        set_immunity(&mut b, Some(false), None, None);
        assert!(!projectile_immune(&b));
        // The blocking set is immune too.
        assert!(projectile_immune(&blocking_bytes(ACTOR_SUSCEPTIBILITY)));
    }
}
