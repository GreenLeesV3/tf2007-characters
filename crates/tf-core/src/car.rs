//! Ground vehicle physics of the player car forms (research/notes/vehicle-physics.md sections 1-7
//! with the oracle corrections of section 10, oracle-vehicle.md). Written from the prose specs and
//! a static read of the operation order of each routine (addresses are provenance only):
//!
//! - frame phase, in the order the oracle settled: nitro 0x430660 -> car frame update 0x6557a0
//!   -> player handling layer 0x42a300 -> input producer 0x453cc0 (block used by this frame's
//!   physics and by the NEXT frame's car update) -> scene step 0x622b60;
//! - scene step: at most two substeps of at most 1/30 s; per substep the car force callback
//!   0x655700 (launch burnout, in-air steering, drag, downforce, per wheel drive/brake,
//!   handbrake, suspension, tyre, spin and coast), world inverse inertia, gravity, velocity
//!   integration 0x625900, the parking contact solve (below), position/quaternion 0x625ad0 and
//!   the root matrix sync.
//!
//! Precision. Every native float store rounds to f32 here as well; intermediates are generic over
//! [`Ext`] as in the collision solver: [`F24`] models the 24-bit precision control with the x87
//! extended exponent range (0x7f, the oracle's primary run; plain `f32` differs only below
//! ~1e-38), `f64` stands in for the extended registers (0x37f). The 16-bit-angle sine table
//! follows the model too ([`sine_table_24`]: the startup initialiser ran under 0x7f).
//! [EMU] Against the private native suite (tf-tool `vehicle-suite`, simulated from the car init
//! through the 180-frame settle, no re-seeding): every compared frame of all 24 cases (0x7f, F24)
//! is bit-identical, parking frames included; the 6 bracket cases (0x37f, f64) pass with
//! last-bit differences only; the 62 recorded force-callback substeps are bit-identical.
//! [EMU] 2026-11-29, game world (research/notes/native_vehicle_contact_suite.py): the 24 cases
//! re-run with -14.715 / 4 iterations / slop 0.05 and the 8 body-contact cases (walls square and
//! at 30 degrees, 0.5 m and 0.7 m curbs, roof drop with the upright reset, ramp jump, Optimus wall
//! and roof drop) are bit-identical too, on [`LevelGround`].
//!
//! Host boundary. [`CarWorld`] supplies the wheel rays (mask 9), gravity and the constraint
//! solver iteration count (world+0x180), and optionally the static level triangles
//! ([`CarWorld::static_geometry`], the engine's static world query 0x6356f0 with internal-edge
//! bits) with the contact slop, the default material and the world raycast 0x621a90.
//! [`LevelGround`] replicates the oracle host (floor and level triangles, world raycasts against
//! the analytic plane y = 0); [`TriangleGround`] is the older wheel-ray-only host (two floor
//! triangles, the agent collection's Moller-Trumbore ray); [`FlatGround`] is an analytic plane for
//! hosts (not bit-identical: the native distance comes from the triangle test).
//!
//! Body contacts (research/notes/physics-contacts.md section 8, vehicle-physics.md section 6). The
//! car body is an ordinary engine box (0x620270: type 4, flags 0x07, collision group 2, material
//! car+0x220) in the game's world, with the one static pair every body gets. With static
//! geometry the island step runs, after the velocity integration, that pair's contact build: the
//! pair's triangle cache 0x638930 (car only, 0x622c50(1): query box = the shape AABB grown by 2,
//! kept while the AABB stays strictly inside), box vs triangle 0x63a980 for every cached triangle
//! (tf_core::physics narrowphase; for the shape-list bodies of Optimus / G1 Optimus / Shilka,
//! [`compound_boxes`], every child box in child order, children without material), the manifold
//! reduction, slop and persistence 0x633e80 (warm
//! started joints, friction min(car slot 0, default 0.5)) and the world callback
//! ([`CarWorld::on_body_contacts`]); the joints' rows follow the parking rows in the same PGS (island
//! constraint list first, then the pair). The wheel rays then go through the same cached triangle
//! list (car flag 0x40: 0x6577c0 -> 0x622c70 -> 0x6390b0), so they miss before the first build.
//! The car shape has no continuous bits unless it is the player's ([`Car::continuous_shape`], flag 0x08: the
//! box-triangle pre-test; in the rigid-body world also half steps once its island is rebuilt, physics::vehicle);
//! the car's own island step here has no time-of-impact pass [EMU]. The vehicle
//! update's upside-down rule 0x4310b0 ([`CarSim::upside_down`]): material 0.25 upright, 2.0 when
//! up.y < 0.1, and after more than 0x200 ticks (ftol(256 dt) per frame) of rest upside down the
//! upright reset 0x42e370 -> car reset 0x654b10 -> placement 0x654670 (world raycasts). Without
//! static geometry the port still only counts box corners below the host ground
//! ([`CarStats::unsupported_body_contacts`]). The parking constraint is ported from
//! research/notes/parking-constraint.md: one engine ContactJoint per wheel (0x6424c0/0x642500),
//! enabled while the parked timer is positive and the wheel ray hits, with friction coefficient
//! = the timer; rows built by 0x642630 (normal lambda >= 0 plus two plane-space friction rows
//! clamped to +-|lambda_n mu|) and solved by the engine's projected Gauss-Seidel solver 0x620b20
//! with warm starting from the joint's persistent accumulated impulses.
//!
//! Also ported: AI path steering 0x656af0 (input flag 0x40, `CarSim::ai_path`), the skid peak
//! 0x6544d0, the hit window tail 0x42ac20 fed by the contact pass's approaching-speed sum
//! ([`CarSim::hit_window_tail`]), and car-versus-prop islands in the props' rigid-body world
//! ([`CarIsland`], crate::physics::vehicle).
//!
//! Not ported (counted or documented): trailer hitch 0x655160, sleeping 0x6231b0 (never reached:
//! the car update wakes the body every frame), the collision damage / effects of the world callback
//! 0x50aa20 -> 0x50a850 beyond the contact speeds, the ram pass 0x430b30 (decoded,
//! physics-contacts.md 8.6b), car-versus-car pairs (skipped and counted). The drift-assist angle
//! uses the game's polynomial asin 0x652c90 at 24-bit precision (crate::rotation::asin_units; counted).
//! Precision of the body contacts: the narrowphase is the engine port's f32 (= the x87 at the
//! 24-bit precision control); rows and solve follow the car's [`Ext`] model.
use crate::physics::contact::{ContactJoint, build_joints};
use crate::physics::host::{StaticGeometry, Tri};
use crate::physics::material::{Material, MaterialId};
use crate::physics::narrow::{ContactPoint, NarrowStats, box_triangle::box_triangle, reduce::reduce};
use crate::physics::shape::{BoxShape, flags as shape_flags};
use crate::physics::BodyId;
use crate::rotation::sine_table;
use crate::solver::Ext;

pub type V3 = [f32; 3];
/// Row-vector (D3D) matrix: rows 0..2 = right/up/forward basis, row 3 = translation.
pub type M4 = [f32; 16];

/// Substep cap of the scene step 0x622b60 (float 0x3d088889) and its iteration cap.
pub const MAX_SUBSTEP: f32 = f32::from_bits(0x3d08_8889);
pub const MAX_SUBSTEPS: u32 = 2;
/// World gravity written by the world constructor 0x621730 (world+0x190; the native suite's world).
pub const DEFAULT_GRAVITY: f32 = -9.8;
/// Constraint solver iterations written by the world constructor (world+0x180; the suite's world).
pub const DEFAULT_SOLVER_ITERATIONS: u32 = 5;
/// The game's own physics world (manager init 0x50ac17): gravity -14.715 (setter 0x61f750) and 4
/// solver iterations (setter 0x61f760). Hosts reproducing the game return these from [`CarWorld`].
pub const GAME_GRAVITY: f32 = f32::from_bits(0xc16b_70a4);
pub const GAME_SOLVER_ITERATIONS: u32 = 4;
/// Contact slop (global 0x6f349c): engine default 0.01, the game's world 0.05 (0x50ac21 -> 0x626360).
pub const ENGINE_SLOP: f32 = f32::from_bits(0x3c23_d70a);
pub const GAME_SLOP: f32 = f32::from_bits(0x3d4c_cccd);
/// World default material slot 0 (world+0x2c, ctor 0x623730).
pub const DEFAULT_FRICTION: f32 = 0.5;
/// Car material slot 0 (car+0x220): 0.25 at init and upright, 2.0 upside down (up.y < 0.1),
/// 1.0 written in the frame of the upright reset (0x4310b0).
pub const CAR_FRICTION: f32 = f32::from_bits(0x3e80_0000);
pub const CAR_FRICTION_UPSIDE_DOWN: f32 = 2.0;
pub const CAR_FRICTION_RESET: f32 = 1.0;
const UPRIGHT_LIMIT: f32 = f32::from_bits(0x3dcc_cccd);
/// Upside-down rest ticks (vehicle+0xf4, +ftol(256 dt) per frame) above which 0x4310b0 resets.
pub const UPSIDE_DOWN_TICKS: i16 = 0x200;
/// Collision group of the car shape (0x655eb0: shape vtable +0xc (2)).
pub const CAR_GROUP: u8 = 2;
/// Triangle cache margin of the static pair (0x638930).
const CACHE_MARGIN: f32 = 2.0;
/// ContactJoint defaults and constants (0x6424c0, 0x642500, 0x642630, 0x62fbe0).
const CONTACT_DEFAULT_MU: f32 = 0.5;
const CONTACT_SLOP: f32 = f32::from_bits(0x3c23_d70a);
const CONTACT_BIAS_FACTOR: f32 = 0.5;
const PLANE_SPACE_LIMIT: f32 = f32::from_bits(0x3f35_04f3);
/// Wheel speed clamp of 0x657600 (30 mph reverse, 200 mph forward).
pub const WHEEL_SPEED_MIN: f32 = f32::from_bits(0xc156_8889);
pub const WHEEL_SPEED_MAX: f32 = f32::from_bits(0x42b2_c71d);
/// |v| -> speed fraction (1/50.06 m/s).
const SPEED_FRACTION: f32 = f32::from_bits(0x3ca3_a6a1);
/// gravity -> load normalisation factor (-0.101833).
const GRAVITY_SCALE: f32 = f32::from_bits(0xbdd0_8dd2);
const DEGREES_TO_UNITS: f32 = f32::from_bits(0x4336_0b61);
const RADIANS_TO_UNITS: f32 = f32::from_bits(0x4622_f983);
const UNITS_TO_DEGREES: f32 = f32::from_bits(0x3bb4_0000);
const ONE_THIRD: f32 = f32::from_bits(0x3eaa_aaab);
const STEER_SPEED: f32 = f32::from_bits(0x3d37_49fc);
const GRIP_SPEED: f32 = f32::from_bits(0x3c12_746b);
const ASSIST_SPEED_OFFSET: f32 = f32::from_bits(0x408f_05b0);
const ASSIST_SPEED_SCALE: f32 = f32::from_bits(0x3de5_1c7b);
const SKID_SCALE: f32 = f32::from_bits(0x3d88_8889);
/// Suspension spring and damping curves (0x6f36e4 / 0x6f36b8), indexed by int(10 c). The twelfth
/// entry is the word that follows each table in the image (read only at c = 1, weight 0).
const SPRING_CURVE: [f32; 12] =
    [-2000.0, -400.0, 1600.0, 3000.0, 4000.0, 4000.0, 4000.0, 12000.0, 28000.0, 40000.0, 100000.0, 1.0];
const DAMPING_CURVE: [f32; 12] =
    [4000.0, 3000.0, 2600.0, 2400.0, 2200.0, 2000.0, 1800.0, 1500.0, 1000.0, 600.0, 500.0, -2000.0];

/// car+0x3d2 bits.
pub mod flags {
    pub const ENABLED: u8 = 0x01;
    /// Input block present and active this frame.
    pub const ACTIVE: u8 = 0x02;
    /// Turn-around assist engaged (drive force selector).
    pub const TURN_ASSIST: u8 = 0x04;
    /// Set for 5 s after a heavy hit (host-owned here); disables the in-air attitude assist.
    pub const HIT_WINDOW: u8 = 0x20;
    /// Wheel rays through the body's agent collection (set on player cars; same host ray here).
    pub const AGENT_RAYS: u8 = 0x40;
    /// No-reverse flag (no native setter found).
    pub const NO_REVERSE: u8 = 0x80;
    /// AI reverse-escape mode (C+0x3d2 & 0x10, ai-vehicles.md 2.7).
    pub const AI_REVERSE: u8 = 0x10;
}

/// Input block (vehicle+0x530) +0x44 bits.
pub mod input_flags {
    pub const ACTIVE: u32 = 0x01;
    pub const ACCELERATE: u32 = 0x02;
    pub const BRAKE: u32 = 0x04;
    pub const HANDBRAKE: u32 = 0x08;
    pub const BOOST: u32 = 0x10;
    pub const AI: u32 = 0x40;
}

// ------------------------------------------------------------------------------------------
// Precision models.

/// x87 with the 24-bit precision control (FPCW 0x7f): every operation rounds its result to a
/// 24-bit significand, but register intermediates keep the extended exponent range (values below
/// the float normal range are not denormalised until stored). Stores round to f32. This is the
/// faithful model of the oracle's primary run; plain `f32` differs only for intermediates below
/// ~1e-38. Sums, quotients and roots round twice (53 then 24 bits): rare last-bit differences are
/// possible, none occurs in the native suite.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct F24(pub f64);

#[inline]
fn round24(x: f64) -> f64 {
    if !x.is_finite() || x == 0.0 {
        return x;
    }
    let bits = x.to_bits();
    let lsb = 1u64 << 29;
    let rest = bits & (lsb - 1);
    let mut b = bits & !(lsb - 1);
    if rest > lsb / 2 || (rest == lsb / 2 && b & lsb != 0) {
        b += lsb;
    }
    f64::from_bits(b)
}

impl std::ops::Add for F24 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        F24(round24(self.0 + o.0))
    }
}
impl std::ops::Sub for F24 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        F24(round24(self.0 - o.0))
    }
}
impl std::ops::Mul for F24 {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        F24(round24(self.0 * o.0))
    }
}
impl std::ops::Div for F24 {
    type Output = Self;
    fn div(self, o: Self) -> Self {
        F24(round24(self.0 / o.0))
    }
}
impl std::ops::Neg for F24 {
    type Output = Self;
    fn neg(self) -> Self {
        F24(-self.0)
    }
}
impl Ext for F24 {
    fn of(v: f32) -> Self {
        F24(f64::from(v))
    }
    fn st(self) -> f32 {
        self.0 as f32
    }
    fn root(self) -> Self {
        F24(round24(self.0.sqrt()))
    }
}

/// True for the 24-bit precision models (`f32`, [`F24`]), false for the extended model (`f64`).
fn is_24bit<X: Ext>() -> bool {
    e::<X>(1.0) + e(f32::from_bits(0x3300_0000)) == e(1.0)
}

// ------------------------------------------------------------------------------------------
// Arithmetic helpers (native helper semantics).

#[inline]
fn e<X: Ext>(v: f32) -> X {
    X::of(v)
}
/// x87 `fcom; test ah,5; jp` taken: a >= b (or unordered).
#[inline]
fn ge<X: Ext>(a: X, b: X) -> bool {
    !(a < b)
}
/// x87 `fcom; test ah,0x41; jne` taken: a <= b (or unordered).
#[inline]
fn le<X: Ext>(a: X, b: X) -> bool {
    !(a > b)
}
/// Register clamp chain (lo test first, then hi).
#[inline]
fn clamp_x<X: Ext>(v: X, lo: f32, hi: f32) -> X {
    if ge(v, e(lo)) {
        if le(v, e(hi)) { v } else { e(hi) }
    } else {
        e(lo)
    }
}
/// 0x653180 clamp(x, lo, hi) on stored arguments.
#[inline]
fn clamp_s(v: f32, lo: f32, hi: f32) -> f32 {
    clamp_x::<f32>(v, lo, hi)
}
/// 0x473930 lerp: a + (b - a) * clamp01(t), evaluated as (b - a) * t + a; result in a register.
#[inline]
fn lerp<X: Ext>(a: f32, b: f32, t: f32) -> X {
    let t = clamp_s(t, 0.0, 1.0);
    (e::<X>(b) - e(a)) * e(t) + e(a)
}
/// 0x61d7f0: sqrt for x >= 0, else 0.
#[inline]
fn root<X: Ext>(v: f32) -> X {
    if ge::<X>(e(v), e(0.0)) { e::<X>(v).root() } else { e(0.0) }
}
#[inline]
fn abs_bits(v: f32) -> f32 {
    f32::from_bits(v.to_bits() & 0x7fff_ffff)
}
/// (x*x + y*y) + z*z.
#[inline]
fn len_sq<X: Ext>(v: V3) -> X {
    (e::<X>(v[0]) * e(v[0]) + e::<X>(v[1]) * e(v[1])) + e::<X>(v[2]) * e(v[2])
}
#[inline]
fn sub3<X: Ext>(a: V3, b: V3) -> V3 {
    [(e::<X>(a[0]) - e(b[0])).st(), (e::<X>(a[1]) - e(b[1])).st(), (e::<X>(a[2]) - e(b[2])).st()]
}
#[inline]
fn add3<X: Ext>(a: V3, b: V3) -> V3 {
    [(e::<X>(a[0]) + e(b[0])).st(), (e::<X>(a[1]) + e(b[1])).st(), (e::<X>(a[2]) + e(b[2])).st()]
}
/// s * v per component, each stored (0x401810 / 0x4014e0).
#[inline]
fn scale3<X: Ext>(v: V3, s: X) -> V3 {
    [(s * e(v[0])).st(), (s * e(v[1])).st(), (s * e(v[2])).st()]
}
/// a x b (0x6124f0).
#[inline]
fn cross<X: Ext>(a: V3, b: V3) -> V3 {
    [
        (e::<X>(b[2]) * e(a[1]) - e::<X>(b[1]) * e(a[2])).st(),
        (e::<X>(b[0]) * e(a[2]) - e::<X>(b[2]) * e(a[0])).st(),
        (e::<X>(b[1]) * e(a[0]) - e::<X>(b[0]) * e(a[1])).st(),
    ]
}
/// normalise 0x612700: inverse = 1/sqrt(store(|v|^2)) (0 when not positive), components stored.
fn normalise<X: Ext>(v: V3) -> V3 {
    let l: X = root(len_sq::<X>(v).st());
    let inverse = if le(l, e(0.0)) { e(0.0) } else { e::<X>(1.0) / l };
    scale3(v, inverse)
}
#[inline]
fn row(m: &M4, r: usize) -> V3 {
    [m[4 * r], m[4 * r + 1], m[4 * r + 2]]
}
/// Point transform 0x611d70 (row-vector convention).
fn transform_point<X: Ext>(m: &M4, p: V3) -> V3 {
    let y = ((e::<X>(m[9]) * e(p[2]) + e::<X>(m[1]) * e(p[0])) + e::<X>(m[5]) * e(p[1])) + e(m[13]);
    let z = ((e::<X>(m[10]) * e(p[2]) + e::<X>(m[2]) * e(p[0])) + e::<X>(m[6]) * e(p[1])) + e(m[14]);
    let x = ((e::<X>(m[8]) * e(p[2]) + e::<X>(m[4]) * e(p[1])) + e::<X>(p[0]) * e(m[0])) + e(m[12]);
    [x.st(), y.st(), z.st()]
}
/// 4x4 product a * b (0x652e70; w column forced to (0,0,0,1)).
fn mat_mul4<X: Ext>(a: &M4, b: &M4) -> M4 {
    let p = |i: usize, j: usize| e::<X>(a[i]) * e(b[j]);
    let q = |j: usize, i: usize| e::<X>(b[j]) * e(a[i]);
    [
        (((p(0, 0) + p(3, 12)) + p(2, 8)) + q(4, 1)).st(),
        (((q(13, 3) + p(1, 5)) + q(9, 2)) + q(1, 0)).st(),
        (((q(10, 2) + q(2, 0)) + p(3, 14)) + q(6, 1)).st(),
        0.0,
        (((p(7, 12) + p(5, 4)) + q(0, 4)) + p(6, 8)).st(),
        (((q(9, 6) + p(5, 5)) + q(1, 4)) + p(7, 13)).st(),
        (((p(7, 14) + q(6, 5)) + q(10, 6)) + q(2, 4)).st(),
        0.0,
        (((p(9, 4) + p(8, 0)) + p(10, 8)) + p(11, 12)).st(),
        (((p(9, 5) + q(13, 11)) + q(9, 10)) + q(1, 8)).st(),
        (((p(10, 10) + p(8, 2)) + p(9, 6)) + p(11, 14)).st(),
        0.0,
        (((p(12, 0) + p(14, 8)) + q(4, 13)) + p(15, 12)).st(),
        (((p(15, 13) + p(14, 9)) + p(12, 1)) + p(13, 5)).st(),
        (((q(6, 13) + p(15, 14)) + p(14, 10)) + p(12, 2)).st(),
        1.0,
    ]
}
/// 3x3 product a * b (0x625090; translation zero, w one).
fn mat_mul3<X: Ext>(a: &M4, b: &M4) -> M4 {
    let p = |i: usize, j: usize| e::<X>(a[i]) * e(b[j]);
    let q = |j: usize, i: usize| e::<X>(b[j]) * e(a[i]);
    [
        ((p(0, 0) + p(2, 8)) + q(4, 1)).st(),
        ((p(2, 9) + q(5, 1)) + q(1, 0)).st(),
        ((q(10, 2) + q(6, 1)) + p(0, 2)).st(),
        0.0,
        ((p(6, 8) + p(4, 0)) + p(5, 4)).st(),
        ((p(6, 9) + p(5, 5)) + q(1, 4)).st(),
        ((p(5, 6) + p(4, 2)) + p(6, 10)).st(),
        0.0,
        ((p(10, 8) + p(8, 0)) + q(4, 9)).st(),
        ((p(10, 9) + q(1, 8)) + q(5, 9)).st(),
        ((q(6, 9) + p(8, 2)) + p(10, 10)).st(),
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
}
/// Quaternion (x, y, z, w) -> rotation rows (0x625290).
fn quat_matrix<X: Ext>(q: [f32; 4]) -> M4 {
    let (x2, y2, z2) = ((e::<X>(q[0]) + e(q[0])), (e::<X>(q[1]) + e(q[1])), (e::<X>(q[2]) + e(q[2])).st());
    let xx = (x2 * e(q[0])).st();
    let xy = (y2 * e(q[0])).st();
    let xz = (e::<X>(z2) * e(q[0])).st();
    let yy = (y2 * e(q[1])).st();
    let yz = (e::<X>(z2) * e(q[1])).st();
    let zz = (e::<X>(z2) * e(q[2])).st();
    let wx = (x2 * e(q[3])).st();
    let wy = y2 * e(q[3]);
    let wz = e::<X>(z2) * e(q[3]);
    let one = e::<X>(1.0);
    [
        (one - (e::<X>(zz) + e(yy))).st(),
        (e::<X>(xy) + wz).st(),
        (e::<X>(xz) - wy).st(),
        0.0,
        (e::<X>(xy) - wz).st(),
        (one - (e::<X>(zz) + e(xx))).st(),
        (e::<X>(wx) + e(yz)).st(),
        0.0,
        (wy + e(xz)).st(),
        (e::<X>(yz) - e(wx)).st(),
        (one - (e::<X>(yy) + e(xx))).st(),
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
}
fn transpose3(m: &M4) -> M4 {
    let mut t = *m;
    for i in 0..3 {
        for j in 0..3 {
            t[4 * i + j] = m[4 * j + i];
        }
    }
    t
}

/// The sine table 0x2c2b220 as the startup initialiser 0x61d880 fills it under the 24-bit precision
/// control: the product i * step is rounded to float before FSIN (FSIN itself is not affected by
/// the precision control). [EMU] Every steered wheel matrix of the 0x7f oracle run matches this
/// table; the 0x37f table is [`crate::rotation::sine_table`].
pub fn sine_table_24() -> &'static [f32] {
    crate::rotation::sine_table_single()
}

/// Sine-table pair (sin, cos) for a 16-bit angle (table 0x2c2b220 indexed (a >> 1) & 0x7fff), from
/// the table that matches the intermediate model.
fn table_sin_cos<X: Ext>(angle: i32) -> (f32, f32) {
    let t = if is_24bit::<X>() { sine_table_24() } else { sine_table() };
    (t[((angle >> 1) & 0x7fff) as usize], t[((angle.wrapping_add(0x4000) >> 1) & 0x7fff) as usize])
}
/// x87 fistp with truncation (the routines switch the rounding control to chop) applied to the
/// register value: the float store may round across an integer, which exact comparisons undo.
fn trunc_units<X: Ext>(v: X) -> i32 {
    let f = f64::from(v.st());
    if !f.is_finite() || f.abs() >= 16_777_216.0 {
        return if f.is_finite() { f.trunc().clamp(i32::MIN as f64, i32::MAX as f64) as i32 } else { i32::MIN };
    }
    let mut n = f.trunc() as i32;
    let at = |n: i32| e::<X>(n as f32);
    if v >= e(0.0) {
        if at(n) > v {
            n -= 1;
        }
    } else if at(n) < v {
        n += 1;
    }
    n
}

// ------------------------------------------------------------------------------------------
// Setup (DDRIVETYPE builders) and handling profiles.

/// Wheel descriptor registered by the builder (0x6531b0 / 0x657310).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelSetup {
    /// Body-local anchor (+0x40); anchor z < 0 is a rear wheel.
    pub anchor: V3,
    /// Descriptor byte 0 -> wheel flags bit 1.
    pub driven: bool,
    /// Descriptor steer factor (negated for rear wheels, clamped to +-1 at registration).
    pub steer: f32,
    pub radius: f32,
    /// Static grip p0c (+0xa8) and sliding grip p10 (+0xac).
    pub static_grip: f32,
    pub sliding_grip: f32,
    /// Suspension length s (+0xd0) and minimum hub distance m (+0xec).
    pub suspension_length: f32,
    pub minimum_distance: f32,
    /// Damping used when g'*v_up < 0 (+0xe0) and when >= 0 (+0xe4).
    pub damping_negative: f32,
    pub damping_positive: f32,
    /// Spring scale k (+0xdc).
    pub spring_scale: f32,
}

#[allow(clippy::too_many_arguments)]
const fn wheel(
    anchor: V3,
    driven: bool,
    steer: f32,
    radius: f32,
    static_grip: f32,
    sliding_grip: f32,
    suspension_length: f32,
    minimum_distance: f32,
    damping_negative: f32,
    damping_positive: f32,
    spring_scale: f32,
) -> WheelSetup {
    WheelSetup {
        anchor,
        driven,
        steer,
        radius,
        static_grip,
        sliding_grip,
        suspension_length,
        minimum_distance,
        damping_negative,
        damping_positive,
        spring_scale,
    }
}

/// Setup struct S as left by the per-type builder (defaults of 0x422630 where not written).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarSetup {
    pub native_type: u32,
    pub name: &'static str,
    /// S+0x40 box half extents (collision and inertia).
    pub half_extents: V3,
    /// S+0x50 centre of mass (body local).
    pub centre_of_mass: V3,
    /// S+0x60 inertia multipliers.
    pub inertia_scale: V3,
    /// S+0x70 mass (kg).
    pub mass: f32,
    /// S+0x80 drive force per driven wheel, S+0x84 brake force.
    pub drive_force: f32,
    pub brake_force: f32,
    /// S+0x88 / S+0x8c steering scales (low speed / high speed).
    pub steer_low: f32,
    pub steer_high: f32,
    /// S+0x94, S+0x98: longitudinal drag coefficient = product.
    pub drag: [f32; 2],
    /// S+0x9c downforce coefficient.
    pub downforce: f32,
    /// S+0xa0 launch timer initial value (reset to 0 by the car reset).
    pub launch: f32,
    /// S+0xa4 in-air steering torque factor.
    pub air_steer: f32,
    /// S+0xa8 parked suspension target.
    pub parked_target: f32,
    pub wheels: &'static [WheelSetup],
}

#[rustfmt::skip]
#[allow(clippy::excessive_precision, clippy::unreadable_literal)]
mod table {
    use super::*;
    // Generated from the private reports/scene-objects/vehicle-setup.json (builder constant
    // propagation, vehicle-dress.md) with the setup defaults of 0x422630.
    pub(super) const AMBULANCE_WHEELS: &[WheelSetup] = &[
        wheel([-0.8999999761581421, -0.30000001192092896, -1.2599999904632568], true, 0.0, 0.5, 4.0, 2.0, 1.0, 0.5, 0.5, 0.5, 0.5),
        wheel([0.8999999761581421, -0.30000001192092896, -1.2599999904632568], true, 0.0, 0.5, 4.0, 2.0, 1.0, 0.5, 0.5, 0.5, 0.5),
        wheel([-0.8999999761581421, -0.30000001192092896, 2.3399999141693115], false, 1.0, 0.5, 3.5, 2.0, 1.0, 0.5, 0.5, 0.5, 0.5),
        wheel([0.8999999761581421, -0.30000001192092896, 2.3399999141693115], false, 1.0, 0.5, 3.5, 2.0, 1.0, 0.5, 0.5, 0.5, 0.5),
    ];
    pub(super) const AMBULANCE: CarSetup = CarSetup { native_type: 4, name: "DDRIVETYPE_AMBULANCE", half_extents: [1.100000023841858, 0.800000011920929, 3.0], centre_of_mass: [0.0, -0.10000000149011612, 0.5], inertia_scale: [1.0, 2.8499999046325684, 1.0], mass: 300.0, drive_force: 750.0, brake_force: 2000.0, steer_low: 1.0, steer_high: 1.0, drag: [1.0, 0.75], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: AMBULANCE_WHEELS };
    pub(super) const BUMBLEBEECAR_WHEELS: &[WheelSetup] = &[
        wheel([-0.75, -0.30000001192092896, -1.4375], true, 0.0, 0.3319999873638153, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.75, -0.30000001192092896, -1.4375], true, 0.0, 0.3319999873638153, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([-0.75, -0.30000001192092896, 1.4375], false, 1.0, 0.3319999873638153, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.75, -0.30000001192092896, 1.4375], false, 1.0, 0.3319999873638153, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
    ];
    pub(super) const BUMBLEBEECAR: CarSetup = CarSetup { native_type: 26, name: "DDRIVETYPE_BUMBLEBEECAR", half_extents: [0.9375, 0.5, 2.625], centre_of_mass: [0.0, -0.20000000298023224, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 300.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [1.899999976158142, 0.800000011920929], downforce: 0.5, launch: 1.0, air_steer: 4.0, parked_target: 0.699999988079071, wheels: BUMBLEBEECAR_WHEELS };
    pub(super) const BUMBLEBEECAR_09_WHEELS: &[WheelSetup] = &[
        wheel([-0.75, -0.30000001192092896, -1.4375], true, 0.0, 0.3319999873638153, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.75, -0.30000001192092896, -1.4375], true, 0.0, 0.3319999873638153, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([-0.75, -0.30000001192092896, 1.4375], false, 1.0, 0.3319999873638153, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.75, -0.30000001192092896, 1.4375], false, 1.0, 0.3319999873638153, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
    ];
    pub(super) const BUMBLEBEECAR_09: CarSetup = CarSetup { native_type: 27, name: "DDRIVETYPE_BUMBLEBEECAR_09", half_extents: [0.9375, 0.5, 2.625], centre_of_mass: [0.0, -0.20000000298023224, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 300.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [1.899999976158142, 0.800000011920929], downforce: 0.5, launch: 1.0, air_steer: 4.0, parked_target: 0.699999988079071, wheels: BUMBLEBEECAR_09_WHEELS };
    pub(super) const BARRICADECAR_WHEELS: &[WheelSetup] = &[
        wheel([-0.800000011920929, -0.30000001192092896, -1.3650000095367432], true, 0.0, 0.3319999873638153, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.800000011920929, -0.30000001192092896, -1.3650000095367432], true, 0.0, 0.3319999873638153, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([-0.800000011920929, -0.30000001192092896, 1.3650000095367432], false, 1.0, 0.3319999873638153, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.800000011920929, -0.30000001192092896, 1.3650000095367432], false, 1.0, 0.3319999873638153, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
    ];
    pub(super) const BARRICADECAR: CarSetup = CarSetup { native_type: 28, name: "DDRIVETYPE_BARRICADECAR", half_extents: [0.9375, 0.5, 2.25], centre_of_mass: [0.0, -0.20000000298023224, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 300.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [1.899999976158142, 0.800000011920929], downforce: 0.25, launch: 1.0, air_steer: 4.0, parked_target: 0.699999988079071, wheels: BARRICADECAR_WHEELS };
    pub(super) const OPTIMUSCAR_WHEELS: &[WheelSetup] = &[
        wheel([-1.149999976158142, -0.30000001192092896, -2.3999998569488525], true, 0.0, 0.5659999847412109, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([1.149999976158142, -0.30000001192092896, -2.3999998569488525], true, 0.0, 0.5659999847412109, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.149999976158142, -0.30000001192092896, 3.75], false, 1.0, 0.5659999847412109, 3.5, 2.5, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([1.149999976158142, -0.30000001192092896, 3.75], false, 1.0, 0.5659999847412109, 3.5, 2.5, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([1.149999976158142, -0.30000001192092896, -3.75], true, 0.0, 0.5659999847412109, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.149999976158142, -0.30000001192092896, -3.75], true, 0.0, 0.5659999847412109, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const OPTIMUSCAR: CarSetup = CarSetup { native_type: 29, name: "DDRIVETYPE_OPTIMUSCAR", half_extents: [1.4249999523162842, 0.75, 4.5], centre_of_mass: [0.0, -0.10000000149011612, -0.25], inertia_scale: [1.0, 3.0, 1.0], mass: 750.0, drive_force: 4000.0, brake_force: 4000.0, steer_low: 0.800000011920929, steer_high: 1.25, drag: [2.8499999046325684, 2.25], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: OPTIMUSCAR_WHEELS };
    pub(super) const DRONECAR_WHEELS: &[WheelSetup] = &[
        wheel([-0.75, -0.30000001192092896, -1.350000023841858], true, 0.0, 0.3499999940395355, 5.0, 3.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.75, -0.30000001192092896, -1.350000023841858], true, 0.0, 0.3499999940395355, 5.0, 3.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([-0.75, -0.30000001192092896, 1.350000023841858], false, 1.0, 0.3499999940395355, 4.5, 3.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.75, -0.30000001192092896, 1.350000023841858], false, 1.0, 0.3499999940395355, 4.5, 3.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
    ];
    pub(super) const DRONECAR: CarSetup = CarSetup { native_type: 30, name: "DDRIVETYPE_DRONECAR", half_extents: [0.987500011920929, 0.5, 2.0], centre_of_mass: [0.0, -0.10000000149011612, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 300.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [1.899999976158142, 0.800000011920929], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 0.699999988079071, wheels: DRONECAR_WHEELS };
    pub(super) const DRONEFORKLIFT_WHEELS: &[WheelSetup] = &[
        wheel([-0.75, -0.6000000238418579, -0.875], true, 0.5, 0.3499999940395355, 5.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([0.75, -0.6000000238418579, -0.875], true, 0.5, 0.3499999940395355, 5.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-0.75, -0.6000000238418579, 0.875], true, 0.5, 0.3499999940395355, 4.5, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([0.75, -0.6000000238418579, 0.875], true, 0.5, 0.3499999940395355, 4.5, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const DRONEFORKLIFT: CarSetup = CarSetup { native_type: 34, name: "DDRIVETYPE_DRONEFORKLIFT", half_extents: [0.75, 1.0, 1.75], centre_of_mass: [0.0, -0.4000000059604645, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 600.0, drive_force: 500.0, brake_force: 400.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [1.899999976158142, 0.800000011920929], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 0.699999988079071, wheels: DRONEFORKLIFT_WHEELS };
    pub(super) const DRONECEMENTMIXER_WHEELS: &[WheelSetup] = &[
        wheel([-1.287500023841858, -1.2999999523162842, -2.744999885559082], true, 0.0, 0.6000000238418579, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.287500023841858, -1.2999999523162842, -2.744999885559082], true, 0.0, 0.6000000238418579, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.287500023841858, -1.2999999523162842, 3.3550000190734863], false, 1.0, 0.6000000238418579, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.287500023841858, -1.2999999523162842, 3.3550000190734863], false, 1.0, 0.6000000238418579, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.287500023841858, -1.2999999523162842, -1.2200000286102295], false, 0.0, 0.6000000238418579, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.287500023841858, -1.2999999523162842, -1.2200000286102295], false, 0.0, 0.6000000238418579, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const DRONECEMENTMIXER: CarSetup = CarSetup { native_type: 35, name: "DDRIVETYPE_DRONECEMENTMIXER", half_extents: [1.75, 1.25, 3.5999999046325684], centre_of_mass: [0.0, -0.699999988079071, -0.25], inertia_scale: [1.0, 4.0, 1.0], mass: 500.0, drive_force: 1000.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 1.0, drag: [2.8499999046325684, 0.949999988079071], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: DRONECEMENTMIXER_WHEELS };
    pub(super) const JAZZCAR_WHEELS: &[WheelSetup] = &[
        wheel([-0.7250000238418579, -0.20000000298023224, -1.1950000524520874], true, 0.0, 0.3449999988079071, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.7250000238418579, -0.20000000298023224, -1.1950000524520874], true, 0.0, 0.3449999988079071, 6.0, 4.0, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([-0.7250000238418579, -0.20000000298023224, 1.1950000524520874], false, 1.0, 0.3449999988079071, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
        wheel([0.7250000238418579, -0.20000000298023224, 1.1950000524520874], false, 1.0, 0.3449999988079071, 4.5, 2.5, 0.5, 0.5, 0.5, 0.5, 0.6000000238418579),
    ];
    pub(super) const JAZZCAR: CarSetup = CarSetup { native_type: 36, name: "DDRIVETYPE_JAZZCAR", half_extents: [0.9375, 0.5, 2.40625], centre_of_mass: [0.0, -0.10000000149011612, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 300.0, drive_force: 1500.0, brake_force: 3000.0, steer_low: 1.2000000476837158, steer_high: 0.800000011920929, drag: [1.5, 0.699999988079071], downforce: 0.25, launch: 1.0, air_steer: 4.0, parked_target: 0.699999988079071, wheels: JAZZCAR_WHEELS };
    pub(super) const BONECRUSHERCAR_WHEELS: &[WheelSetup] = &[
        wheel([-1.0, -0.8999999761581421, -2.859999895095825], true, 0.0, 0.6600000262260437, 5.0, 3.0, 1.0, 0.5, 0.5, 0.5, 0.75),
        wheel([1.0, -0.8999999761581421, -2.859999895095825], true, 0.0, 0.6600000262260437, 5.0, 3.0, 1.0, 0.5, 0.5, 0.5, 0.75),
        wheel([-1.0, -0.8999999761581421, 2.859999895095825], false, 1.0, 0.6600000262260437, 4.5, 3.0, 1.0, 0.5, 0.5, 0.5, 0.75),
        wheel([1.0, -0.8999999761581421, 2.859999895095825], false, 1.0, 0.6600000262260437, 4.5, 3.0, 1.0, 0.5, 0.5, 0.5, 0.75),
        wheel([-1.0, -0.8999999761581421, -1.000999927520752], true, 0.0, 0.6600000262260437, 5.0, 3.0, 1.0, 0.5, 0.5, 0.5, 0.75),
        wheel([1.0, -0.8999999761581421, -1.000999927520752], true, 0.0, 0.6600000262260437, 5.0, 3.0, 1.0, 0.5, 0.5, 0.5, 0.75),
    ];
    pub(super) const BONECRUSHERCAR: CarSetup = CarSetup { native_type: 37, name: "DDRIVETYPE_BONECRUSHERCAR", half_extents: [1.5, 1.5, 4.125], centre_of_mass: [0.0, -0.8500000238418579, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 600.0, drive_force: 4000.0, brake_force: 4000.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [1.5, 1.7000000476837158], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: BONECRUSHERCAR_WHEELS };
    pub(super) const IRONHIDECAR_WHEELS: &[WheelSetup] = &[
        wheel([-1.125, -0.699999988079071, -2.4000000953674316], true, 0.0, 0.574999988079071, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.125, -0.699999988079071, -2.4000000953674316], true, 0.0, 0.574999988079071, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.125, -0.699999988079071, 2.4000000953674316], false, 1.0, 0.574999988079071, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.125, -0.699999988079071, 2.4000000953674316], false, 1.0, 0.574999988079071, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const IRONHIDECAR: CarSetup = CarSetup { native_type: 39, name: "DDRIVETYPE_IRONHIDECAR", half_extents: [1.375, 0.800000011920929, 3.0], centre_of_mass: [0.0, -0.44999998807907104, -0.15000000596046448], inertia_scale: [1.0, 3.0, 1.0], mass: 500.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 1.0, drag: [2.8499999046325684, 0.75], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: IRONHIDECAR_WHEELS };
    pub(super) const BRAWLCAR_WHEELS: &[WheelSetup] = &[
        wheel([-2.25, -0.550000011920929, -2.25], true, 0.0, 0.5, 5.0, 3.0, 1.0, 0.5, 0.5, 0.5, 1.0),
        wheel([2.25, -0.550000011920929, -2.25], true, 0.0, 0.5, 5.0, 3.0, 1.0, 0.5, 0.5, 0.5, 1.0),
        wheel([-2.25, -0.550000011920929, 2.25], true, 1.0, 0.5, 4.5, 3.0, 1.0, 0.5, 0.5, 0.5, 1.0),
        wheel([2.25, -0.550000011920929, 2.25], true, 1.0, 0.5, 4.5, 3.0, 1.0, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const BRAWLCAR: CarSetup = CarSetup { native_type: 41, name: "DDRIVETYPE_BRAWLCAR", half_extents: [2.5, 0.75, 4.0], centre_of_mass: [0.0, -0.44999998807907104, 0.0], inertia_scale: [1.0, 2.0, 1.0], mass: 1500.0, drive_force: 1250.0, brake_force: 3000.0, steer_low: 0.800000011920929, steer_high: 0.800000011920929, drag: [2.5, 0.8999999761581421], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 0.699999988079071, wheels: BRAWLCAR_WHEELS };
    pub(super) const DRONEARMOURCAR_WHEELS: &[WheelSetup] = &[
        wheel([-1.287500023841858, -1.2999999523162842, -2.069999933242798], true, 0.0, 0.6000000238418579, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.287500023841858, -1.2999999523162842, -2.069999933242798], true, 0.0, 0.6000000238418579, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.287500023841858, -1.2999999523162842, 2.5299999713897705], false, 1.0, 0.6000000238418579, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.287500023841858, -1.2999999523162842, 2.5299999713897705], false, 1.0, 0.6000000238418579, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const DRONEARMOURCAR: CarSetup = CarSetup { native_type: 46, name: "DDRIVETYPE_DRONEARMOURCAR", half_extents: [1.75, 1.25, 3.5999999046325684], centre_of_mass: [0.0, -0.699999988079071, -0.25], inertia_scale: [1.0, 4.0, 1.0], mass: 500.0, drive_force: 1000.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 1.0, drag: [2.8499999046325684, 0.949999988079071], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: DRONEARMOURCAR_WHEELS };
    pub(super) const DRONEPICKUP_WHEELS: &[WheelSetup] = &[
        wheel([-1.1875, -0.699999988079071, -2.0], true, 0.0, 0.574999988079071, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.1875, -0.699999988079071, -2.0], true, 0.0, 0.574999988079071, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.1875, -0.699999988079071, 2.0], false, 1.0, 0.574999988079071, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.1875, -0.699999988079071, 2.0], false, 1.0, 0.574999988079071, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const DRONEPICKUP: CarSetup = CarSetup { native_type: 47, name: "DDRIVETYPE_DRONEPICKUP", half_extents: [1.375, 0.800000011920929, 3.0], centre_of_mass: [0.0, -0.30000001192092896, -0.25], inertia_scale: [1.0, 4.0, 1.0], mass: 500.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 1.0, drag: [2.8499999046325684, 0.949999988079071], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: DRONEPICKUP_WHEELS };
    pub(super) const DRONETOWTRUCK_WHEELS: &[WheelSetup] = &[
        wheel([-1.1875, -0.699999988079071, -2.700000047683716], true, 0.0, 0.574999988079071, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.1875, -0.699999988079071, -2.700000047683716], true, 0.0, 0.574999988079071, 3.0, 1.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.1875, -0.699999988079071, 2.700000047683716], false, 1.0, 0.574999988079071, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
        wheel([1.1875, -0.699999988079071, 2.700000047683716], false, 1.0, 0.574999988079071, 4.0, 3.0, 0.75, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const DRONETOWTRUCK: CarSetup = CarSetup { native_type: 48, name: "DDRIVETYPE_DRONETOWTRUCK", half_extents: [1.375, 0.800000011920929, 3.0], centre_of_mass: [0.0, -0.30000001192092896, -0.25], inertia_scale: [1.0, 4.0, 1.0], mass: 500.0, drive_force: 1500.0, brake_force: 2000.0, steer_low: 0.800000011920929, steer_high: 1.0, drag: [2.8499999046325684, 0.949999988079071], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: DRONETOWTRUCK_WHEELS };
    pub(super) const OPTIMUSCAR_G1_WHEELS: &[WheelSetup] = &[
        wheel([-1.225000023841858, -0.30000001192092896, -1.1040000915527344], true, 0.0, 0.6359999775886536, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([1.225000023841858, -0.30000001192092896, -1.1040000915527344], true, 0.0, 0.6359999775886536, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.225000023841858, -0.30000001192092896, 2.4000000953674316], false, 1.0, 0.6359999775886536, 3.5, 2.5, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([1.225000023841858, -0.30000001192092896, 2.4000000953674316], false, 1.0, 0.6359999775886536, 3.5, 2.5, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([1.225000023841858, -0.30000001192092896, -2.4000000953674316], true, 0.0, 0.6359999775886536, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
        wheel([-1.225000023841858, -0.30000001192092896, -2.4000000953674316], true, 0.0, 0.6359999775886536, 3.0, 2.0, 0.5, 0.5, 0.5, 0.5, 1.0),
    ];
    pub(super) const OPTIMUSCAR_G1: CarSetup = CarSetup { native_type: 51, name: "DDRIVETYPE_OPTIMUSCAR_G1", half_extents: [1.4249999523162842, 0.75, 3.5], centre_of_mass: [0.0, -0.10000000149011612, -0.25], inertia_scale: [1.0, 3.0, 1.0], mass: 750.0, drive_force: 4000.0, brake_force: 4000.0, steer_low: 0.800000011920929, steer_high: 1.25, drag: [2.8499999046325684, 2.25], downforce: 0.25, launch: 1.0, air_steer: 1.0, parked_target: 1.100000023841858, wheels: OPTIMUSCAR_G1_WHEELS };
}
use table::*;

/// Builder setup for a DDRIVETYPE index (wheeled ground types used by robot vehicle forms).
pub fn setup(native_type: u32) -> Option<&'static CarSetup> {
    Some(match native_type {
        4 => &AMBULANCE,
        26 => &BUMBLEBEECAR,
        27 => &BUMBLEBEECAR_09,
        28 => &BARRICADECAR,
        29 => &OPTIMUSCAR,
        30 => &DRONECAR,
        34 => &DRONEFORKLIFT,
        35 => &DRONECEMENTMIXER,
        36 => &JAZZCAR,
        37 => &BONECRUSHERCAR,
        39 => &IRONHIDECAR,
        41 => &BRAWLCAR,
        46 => &DRONEARMOURCAR,
        47 => &DRONEPICKUP,
        48 => &DRONETOWTRUCK,
        51 => &OPTIMUSCAR_G1,
        _ => return None,
    })
}

/// Extra collision boxes of a compound car body (setup S+0x10b0 count, entries at S+0x10c0 of 0x50
/// bytes: local matrix, half extents), read from the builders by the private
/// research/notes/vehicle_compound_survey.py [EMU]: with entries the car init 0x655eb0 builds the
/// body with 0x653440 instead of 0x620270: a shape list (type 8, flags 0x06; 0x627ad0) holding
/// the main box (half extents S+0x40, identity) then each extra box with its local matrix (child
/// world matrix = local x body matrix, 0x627720), inertia from the main box. Only Optimus, G1
/// Optimus and the Shilka (AI) have one; every other ground type is a single box.
pub fn compound_boxes(native_type: u32) -> &'static [(M4, V3)] {
    const fn at(y: f32, z: f32) -> M4 {
        [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, y, z, 1.0]
    }
    const OPTIMUS: &[(M4, V3)] = &[(at(1.5, 0.0), [1.425, 0.75, 1.25])];
    const OPTIMUS_G1: &[(M4, V3)] = &[(at(1.5, 1.0), [1.425, 0.75, 1.25])];
    const SHILKA: &[(M4, V3)] = &[(at(1.0, 0.0), [1.25, 0.3, 1.5])];
    match native_type {
        29 => OPTIMUS,
        51 => OPTIMUS_G1,
        13 => SHILKA,
        _ => &[],
    }
}

/// Handling globals block 0x6b6040 (per character profile, written by 0x42a180).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HandlingProfile {
    /// G40 drive force target; G44 drive force during the drift assist.
    pub drive_force: f32,
    pub assist_drive_force: f32,
    /// G48 (0 in every profile; would feed 0x625550, not ported).
    pub unused_48: f32,
    pub brake_force: f32,
    pub downforce: f32,
    pub steer_rate: f32,
    /// G58/G5c steering scales while accelerating at speed.
    pub steer_low_accelerating: f32,
    pub steer_high_accelerating: f32,
    /// G60/G64 steering scales coasting and at full lock.
    pub steer_low_coasting: f32,
    pub steer_high_coasting: f32,
    /// G68 low-speed steering scale accelerating from rest.
    pub steer_low_rest: f32,
    /// G6c/G70 base grips, G74/G78 full-lock grips.
    pub static_grip: f32,
    pub sliding_grip: f32,
    pub lock_static_grip: f32,
    pub lock_sliding_grip: f32,
    pub handbrake_memory_rate: f32,
    pub handbrake_steer_low: f32,
    pub handbrake_steer_high: f32,
    pub assist_ramp: f32,
    pub assist_torque: f32,
    pub assist_start: f32,
    pub assist_end: f32,
    pub assist_grip_scale: f32,
    /// G9c/Ga0 full-lock timer offset and maximum (s).
    pub lock_offset: f32,
    pub lock_max: f32,
}

macro_rules! profile {
    ($f0:expr, $brake:expr, $sa:expr, $lc:expr, $g:expr, $lg:expr, $ramp:expr, $torque:expr, $start:expr, $end:expr) => {
        HandlingProfile {
            drive_force: $f0,
            assist_drive_force: 500.0,
            unused_48: 0.0,
            brake_force: $brake,
            downforce: 0.25,
            steer_rate: 3.0,
            steer_low_accelerating: $sa,
            steer_high_accelerating: $sa,
            steer_low_coasting: $lc,
            steer_high_coasting: $lc,
            steer_low_rest: 2.0,
            static_grip: $g[0],
            sliding_grip: $g[1],
            lock_static_grip: $lg[0],
            lock_sliding_grip: $lg[1],
            handbrake_memory_rate: 3.0,
            handbrake_steer_low: 1.2,
            handbrake_steer_high: 1.2,
            assist_ramp: $ramp,
            assist_torque: $torque,
            assist_start: $start,
            assist_end: $end,
            assist_grip_scale: 0.4,
            lock_offset: 0.1,
            lock_max: 1.5,
        }
    };
}
/// Case 0x419a50 (slot 0 Optimus, 26 G1 Optimus).
pub const PROFILE_OPTIMUS: HandlingProfile =
    profile!(4000.0, 4000.0, 0.7, 1.5, [6.0, 2.0], [4.0, 2.0], 15.0, 0.0, 150.0, 155.0);
/// Case 0x419920 (slot 3 Jazz).
pub const PROFILE_JAZZ: HandlingProfile =
    profile!(2000.0, 5000.0, 0.3, 1.5, [6.0, 3.0], [4.0, 3.0], 15.0, 0.0, 150.0, 155.0);
/// Case 0x419af0 (slot 5 Ironhide).
pub const PROFILE_IRONHIDE: HandlingProfile =
    profile!(3000.0, 3000.0, 0.3, 1.5, [6.0, 2.0], [4.0, 2.0], 15.0, 0.0, 150.0, 155.0);
/// Case 0x419b90 (slot 20 DroneForklift). The writer leaves G9c/Ga0 untouched (process
/// globals); the static initial values 0.1/1.5 are used here.
pub const PROFILE_FORKLIFT: HandlingProfile =
    profile!(750.0, 5000.0, 0.4, 1.0, [3.0, 2.0], [5.0, 4.0], 3.5, 30.0, 20.0, 90.0);
/// Case 0x4199b0 (every other slot; also the static initial values).
pub const PROFILE_DEFAULT: HandlingProfile =
    profile!(2000.0, 5000.0, 0.3, 1.5, [6.0, 3.0], [4.0, 2.0], 15.0, 0.0, 150.0, 155.0);

/// Character slot index of the actor constructor's name compare (0x4709c0.., vehicle-dress.md
/// section 5). The G1 toggles (Optimus 26, Megatron 27) are host options; unknown names get 0.
pub fn character_slot(name: &str, g1: bool) -> u32 {
    match name.to_ascii_lowercase().as_str() {
        "optimusprime" => if g1 { 26 } else { 0 },
        "bumblebee" => 1,
        "bumblebee07" => 2,
        "jazz" => 3,
        "ratchet" => 4,
        "ironhide" => 5,
        "megatron" => if g1 { 27 } else { 6 },
        "starscream" => 7,
        "blackout" => 8,
        "barricade" => 9,
        "scorponok" => 10,
        "frenzy" => 11,
        "bonecrusher" => 12,
        "brawl" => 13,
        "triplec" => 14,
        "dronedefault" | "dronedefault_a" => 19,
        "droneforklift" | "droneforklift_a" => 20,
        "dronecement" | "dronecement_a" => 21,
        "dronemig" | "dronemig_a" => 22,
        "dronearmouredcar" | "dronearmouredcar_a" => 23,
        "dronepickuptruck" | "dronepickuptruck_a" => 24,
        "dronetowtruck" | "dronetowtruck_a" => 25,
        _ => 0,
    }
}

/// Profile selected by 0x42a180 for a character slot index (vehicle-dress.md section 5).
pub fn profile_for_slot(index: u32) -> HandlingProfile {
    match index {
        0 | 26 => PROFILE_OPTIMUS,
        3 => PROFILE_JAZZ,
        5 => PROFILE_IRONHIDE,
        20 => PROFILE_FORKLIFT,
        _ => PROFILE_DEFAULT,
    }
}

// ------------------------------------------------------------------------------------------
// State.

/// Rigid body (car+0x1ec).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// Centre of mass in the world (+0x00).
    pub position: V3,
    /// Orientation quaternion x, y, z, w (+0x10).
    pub orientation: [f32; 4],
    pub velocity: V3,
    pub angular_velocity: V3,
    /// Centre-of-mass offset in the root frame (+0x40).
    pub centre_of_mass: V3,
    /// Force and torque accumulators (+0x50, +0x60), cleared by the integrators.
    pub force: V3,
    pub torque: V3,
    pub mass: f32,
    pub inverse_mass: f32,
    /// Diagonal inverse inertia (+0x78); the off-diagonal terms are zero for cars.
    pub inverse_inertia: V3,
}

/// Physics wheel record (stride 0x100).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheel {
    pub setup: WheelSetup,
    /// Wheel world matrix (+0x00): RotY(steer) * T(hub) * Root, translation = world hub.
    pub matrix: M4,
    /// Contact point and normal (+0x50, +0x60).
    pub contact_point: V3,
    pub contact_normal: V3,
    /// Anchor in the world (+0x70, the suspension and tyre force point).
    pub anchor_world: V3,
    /// Lateral residual of the friction circle (+0x80, effects).
    pub slip_residual: V3,
    /// Hub in the root frame (+0x90).
    pub hub: V3,
    /// Registered steer factor (+0xa4).
    pub steer_factor: f32,
    pub static_grip: f32,
    pub sliding_grip: f32,
    /// Steer angle in degrees (+0xb0).
    pub steer: f32,
    /// Suspension force (+0xb4) and its smoothed value (+0xb8).
    pub load: f32,
    pub smoothed_load: f32,
    /// Spin integral (+0xbc) and wheel linear speed (+0xc0).
    pub spin: f32,
    pub speed: f32,
    /// Hit material byte (+0xc4).
    pub material: u32,
    /// Compression (+0xd4) and its previous value (+0xd8).
    pub compression: f32,
    pub previous_compression: f32,
    /// Smoothed hit distance (+0xe8).
    pub hit_smooth: f32,
    /// Parking ContactJoint (wheel+0xcc, created at car init with static body B): enabled flag
    /// (+0x14), set by the suspension each substep (hit and parked timer > 0); kept as is while
    /// the force callback does not run.
    pub parking: bool,
    /// Joint point (+0x20) and normal (+0x30): the wheel contact copied by 0x642500.
    pub parking_point: V3,
    pub parking_normal: V3,
    /// Depth correction clamp(depth - 0.01, 0, 0.01) (+0x2c; 0 for parking, depth 0).
    pub parking_depth: f32,
    /// Friction coefficient (+0x3c): 0.5 at creation, then the parked timer at each enable.
    pub parking_mu: f32,
    /// Accumulated impulses of the normal and two friction rows (+0x48/+0x4c/+0x50): the warm
    /// start, written back after every solve and never cleared while the car exists.
    pub parking_lambda: [f32; 3],
}

impl Wheel {
    pub fn new(setup: WheelSetup) -> Self {
        // 0x657310: the steer factor is negated for rear wheels and clamped to +-1.
        let steer = if setup.anchor[2] < 0.0 { -setup.steer } else { setup.steer };
        let steer_factor = if !(steer < -1.0) { if !(steer > 1.0) { steer } else { 1.0 } } else { -1.0 };
        Self {
            setup,
            matrix: identity(),
            contact_point: [0.0; 3],
            contact_normal: [0.0; 3],
            anchor_world: [0.0; 3],
            slip_residual: [0.0; 3],
            hub: setup.anchor,
            steer_factor,
            static_grip: setup.static_grip,
            sliding_grip: setup.sliding_grip,
            steer: 0.0,
            load: 0.0,
            smoothed_load: 0.0,
            spin: 0.0,
            speed: 0.0,
            material: 0,
            compression: 0.0,
            previous_compression: 0.0,
            // [HYPOTHESIS] zero from the record allocation; only affects the very first substeps.
            hit_smooth: 0.0,
            parking: false,
            parking_point: [0.0; 3],
            parking_normal: [0.0; 3],
            parking_depth: 0.0,
            parking_mu: CONTACT_DEFAULT_MU,
            parking_lambda: [0.0; 3],
        }
    }
    pub fn is_rear(&self) -> bool {
        self.setup.anchor[2] < 0.0
    }
}

pub fn identity() -> M4 {
    [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
}

/// Physics car (vehicle+0x150). Field comments give the native offsets.
#[derive(Clone, Debug, PartialEq)]
pub struct Car {
    pub body: Body,
    /// Physics root matrix (phys+0x40), synced from the body after every substep.
    pub root: M4,
    pub wheels: Vec<Wheel>,
    /// +0x90 half extents.
    pub half_extents: V3,
    /// +0xa0 setup centre of mass, +0xb0 current one (y lerps toward 0 in the air).
    pub setup_centre_of_mass: V3,
    pub centre_of_mass: V3,
    /// +0xc0 body velocity copy of the last car update.
    pub velocity: V3,
    /// +0xf0 current step (frame dt in the update, substep inside the force callback).
    pub dt: f32,
    pub mass: f32,
    pub inverse_mass: f32,
    /// +0x108 drive force F0, +0x10c brake force.
    pub drive_force: f32,
    pub brake_force: f32,
    /// +0x110 / +0x114 steering scales.
    pub steer_low: f32,
    pub steer_high: f32,
    /// +0x118, +0x11c drag factors (coefficient = product).
    pub drag: [f32; 2],
    /// +0x120 downforce, +0x124 launch counter-force scale.
    pub downforce: f32,
    pub launch_scale: f32,
    /// +0x12c lagged steer angle, +0x130 filtered steer, +0x134 max angle base,
    /// +0x138 steer angle (deg), +0x13c steer filter rate.
    pub steer_lag: f32,
    pub steer_filter: f32,
    pub steer_base: f32,
    pub steer_angle: f32,
    pub steer_rate: f32,
    /// +0x140 throttle state T in [-1, 1].
    pub throttle: f32,
    /// +0x144 |v|, +0x148 |vf|, +0x14c vf (signed forward speed), +0x150 speed fraction.
    pub speed: f32,
    pub abs_forward_speed: f32,
    pub forward_speed: f32,
    pub speed_fraction: f32,
    /// +0x15c in-air steering factor.
    pub air_steer: f32,
    /// +0x160 airborne fraction (smoothed), +0x164 raw.
    pub airborne: f32,
    pub airborne_raw: f32,
    /// +0x168 skid metric (effects).
    pub skid: f32,
    /// +0x198 skid peak (0x6544d0, read by the skid sound): seeks min(max |slip residual|, 5).
    pub skid_peak: f32,
    /// AI path state (ai-vehicles.md 2.6-2.7): filtered target speed +0x178, reverse accumulator
    /// +0x17c, reverse cooldown +0x180, blocked time +0x184 and target-speed sum +0x188, post-reverse
    /// ramp +0x190, stuck direction +0x1a4, escape start +0xd0.
    pub ai_target_speed: f32,
    pub ai_reverse_accum: f32,
    pub ai_reverse_cooldown: f32,
    pub ai_blocked_time: f32,
    pub ai_blocked_sum: f32,
    pub ai_post_reverse: f32,
    pub ai_stuck_dir: i8,
    pub ai_escape_start: V3,
    /// +0x16c turn-around assist gain, +0x170 launch timer, +0x174 engine multiplier.
    pub turn_assist: f32,
    pub launch: f32,
    pub engine_multiplier: f32,
    /// +0x194 parked timer, +0x19c parked suspension target.
    pub parked: f32,
    pub parked_target: f32,
    /// +0x3d2 flags ([`flags`]), +0x3d3 bit 1 = force callback enabled.
    pub flags: u8,
    pub callback_enabled: bool,
    /// Phys object +0x2a bit 0 (physics enabled) and bit 2 (gravity).
    pub physics_enabled: bool,
    pub gravity_enabled: bool,
    /// World gravity (world+0x190) seen by the last substep.
    pub gravity: f32,
    /// World solver iterations (world+0x180) seen by the last substep.
    pub solver_iterations: u32,
    /// Collision material slot 0 (car+0x220, the shape's material): see [`CAR_FRICTION`].
    pub material_friction: f32,
    /// Contact joints of the body's static pair (pair +0x18), kept across steps (warm start).
    pub body_joints: Vec<ContactJoint>,
    /// The static pair's triangle collection (pair +0x24): None until the first contact build.
    pub triangle_cache: Option<TriangleCache>,
    /// Extra boxes of a compound body ([`compound_boxes`]); empty for a single-box body.
    pub extra_boxes: &'static [(M4, V3)],
    /// Physics shape flag 0x08 (car+0x200 -> shape +4): set for the player's car by the activation 0x444690 ->
    /// 0x653250(1), cleared by 0x653250(0). On a single box it runs the box-triangle pre-test 0x63a530 before the
    /// separating-axis test (narrow::pretest); a shape list carries it on the list, its child boxes keep 0x07.
    pub continuous_shape: bool,
    /// The parking joints' wheel indices in the island constraint list order; empty = wheel N-1 first (the
    /// registration prepends). Each rebuild of the car's island by a world split (0x621f60 re-adds them at the head
    /// with 0x621960) reverses the island's list (physics-contacts.md "VEH-1 optimus_barrier frame 259" §3, "VEH-1
    /// car vs car oracle" §3); set by the world through `VehicleHooks::set_parking_order`.
    pub parking_list: Vec<usize>,
}

/// The car's static-pair triangle collection (0x638930; cache flag set by 0x622c50(1)): the query
/// box and the triangles in list order (the order the contact build and the wheel rays visit).
#[derive(Clone, Debug, PartialEq)]
pub struct TriangleCache {
    pub lo: V3,
    pub hi: V3,
    pub triangles: Vec<Tri>,
}

/// Rigid state from a matrix (0x625c00, via 0x623550 / 0x623370): quaternion 0x625390 and the
/// centre of mass = position + c R (c = the body's centre-of-mass offset).
fn body_from_matrix(body: &mut Body, m: &M4) {
    body.orientation = crate::physics::math::matrix_quat(m);
    let c = body.centre_of_mass;
    let xs = (m[8] * c[2] + m[4] * c[1]) + c[0] * m[0];
    let ys = (m[9] * c[2] + m[5] * c[1]) + m[1] * c[0];
    let zs = (m[10] * c[2] + m[6] * c[1]) + m[2] * c[0];
    body.position = [xs + m[12], ys + m[13], m[14] + zs];
}

/// Matrix placement 0x623550: the physics matrix takes the given rows (w column forced to
/// (0, 0, 0, 1) by 0x623370) and the rigid state follows it.
fn place_body(c: &mut Car, m: &M4) {
    let mut m = *m;
    m[3] = 0.0;
    m[7] = 0.0;
    m[11] = 0.0;
    m[15] = 1.0;
    c.root = m;
    body_from_matrix(&mut c.body, &m);
}

impl Car {
    /// The host's placement of a car that is already driving: matrix and velocity, nothing else reset.
    pub fn carry(&mut self, m: &M4, velocity: V3) {
        place_body(self, m);
        self.body.velocity = velocity;
        self.body.angular_velocity = [0.0; 3];
        self.velocity = velocity;
    }

    /// Wheel indices in the island constraint list order (see [`Car::parking_list`]).
    pub fn parking_order(&self) -> Vec<usize> {
        if self.parking_list.is_empty() { (0..self.wheels.len()).rev().collect() } else { self.parking_list.clone() }
    }

    /// Car init 0x655eb0 / 0x654f20 / 0x654b10 from a setup, placed at `root` (rotation rows
    /// orthonormal). The body orientation is derived from the root rotation.
    pub fn new<X: Ext>(setup: &CarSetup, root: M4) -> Self {
        let inverse_mass = if setup.mass == 0.0 { 0.0 } else { (e::<X>(1.0) / e(setup.mass)).st() };
        // Box inertia 0x625690, then the per-axis multipliers 0x624f40.
        let h = setup.half_extents;
        let (xx, yy, zz) = ((e::<X>(h[0]) * e(h[0])), (e::<X>(h[1]) * e(h[1])), (e::<X>(h[2]) * e(h[2])));
        let k = e::<X>(setup.mass) * e(ONE_THIRD);
        let inertia = [((zz + yy) * k).st(), ((zz + xx) * k).st(), ((yy + xx) * k).st()];
        let inverse = |i: f32, s: f32| {
            let a = if i == 0.0 { 0.0 } else { (e::<X>(1.0) / e(i)).st() };
            let b: X = if s == 0.0 { e(0.0) } else { e::<X>(1.0) / e(s) };
            (b * e(a)).st()
        };
        let inverse_inertia = [
            inverse(inertia[0], setup.inertia_scale[0]),
            inverse(inertia[1], setup.inertia_scale[1]),
            inverse(inertia[2], setup.inertia_scale[2]),
        ];
        let orientation = matrix_quaternion(&root);
        let com = setup.centre_of_mass;
        let offset = transform_point::<X>(&root, com);
        let mut car = Self {
            body: Body {
                position: offset,
                orientation,
                velocity: [0.0; 3],
                angular_velocity: [0.0; 3],
                centre_of_mass: com,
                force: [0.0; 3],
                torque: [0.0; 3],
                mass: setup.mass,
                inverse_mass,
                inverse_inertia,
            },
            root,
            wheels: setup.wheels.iter().map(|w| Wheel::new(*w)).collect(),
            half_extents: setup.half_extents,
            setup_centre_of_mass: com,
            centre_of_mass: com,
            velocity: [0.0; 3],
            dt: 1.0 / 30.0,
            mass: setup.mass,
            inverse_mass,
            drive_force: setup.drive_force,
            brake_force: setup.brake_force,
            steer_low: setup.steer_low,
            steer_high: setup.steer_high,
            drag: setup.drag,
            downforce: setup.downforce,
            launch_scale: 1.0,
            steer_lag: 0.0,
            steer_filter: 0.0,
            steer_base: 45.0,
            steer_angle: 0.0,
            steer_rate: 1.0,
            throttle: 0.0,
            speed: 0.0,
            abs_forward_speed: 0.0,
            forward_speed: 0.0,
            speed_fraction: 0.0,
            air_steer: setup.air_steer,
            airborne: 0.0,
            airborne_raw: 0.0,
            skid: 0.0,
            skid_peak: 0.0,
            ai_target_speed: 0.0,
            ai_reverse_accum: 0.0,
            ai_reverse_cooldown: 0.0,
            ai_blocked_time: 0.0,
            ai_blocked_sum: 0.0,
            ai_post_reverse: 0.0,
            ai_stuck_dir: 0,
            ai_escape_start: [0.0; 3],
            turn_assist: 0.0,
            launch: 0.0,
            engine_multiplier: 1.0,
            parked: 0.0,
            parked_target: setup.parked_target,
            flags: flags::ENABLED | flags::AGENT_RAYS,
            callback_enabled: false,
            physics_enabled: true,
            gravity_enabled: true,
            gravity: DEFAULT_GRAVITY,
            solver_iterations: DEFAULT_SOLVER_ITERATIONS,
            material_friction: CAR_FRICTION,
            body_joints: Vec::new(),
            triangle_cache: None,
            extra_boxes: compound_boxes(setup.native_type),
            continuous_shape: false,
            parking_list: Vec::new(),
        };
        // The init's placement (0x654b10 with no wheels yet -> 0x623550): the physics matrix is
        // the given matrix, the rigid state follows it.
        place_body(&mut car, &root);
        car
    }

    /// The car init's matrix for a spawn matrix (0x655eb0 -> 0x654b10 before the wheels exist):
    /// the position raised by the box half height along the up row.
    pub fn spawn_matrix<X: Ext>(setup: &CarSetup, spawn: M4) -> M4 {
        let mut m = spawn;
        let r = e::<X>(setup.half_extents[1]);
        for k in 0..3 {
            let off = (e::<X>(spawn[4 + k]) * r).st();
            m[12 + k] = (e::<X>(spawn[12 + k]) + e(off)).st();
        }
        m[15] = 1.0;
        m
    }

    /// Car reset 0x654b10(matrix): AI path state (0x656230), throttle, steer, launch, turn assist
    /// and engine multiplier cleared, centre of mass back to the setup value, wheels cleared
    /// (steer, speed, spin, load, slip residual), the matrix placed on the ground (0x654670) and
    /// raised by 0.2 max suspension length + half height + max wheel radius along its up row,
    /// rows re-orthonormalised when one is longer than 1 + 1e-6, the body placed (0x623550) with
    /// v = w = 0. Parking joints, body joints and the triangle cache are kept.
    pub fn reset<X: Ext>(&mut self, world: &impl CarWorld, m: &M4) {
        self.flags &= !flags::AI_REVERSE;
        self.ai_target_speed = 0.0;
        self.ai_reverse_accum = 0.0;
        self.ai_reverse_cooldown = 0.0;
        self.ai_post_reverse = 0.0;
        self.ai_stuck_dir = 0;
        self.throttle = 0.0;
        self.steer_filter = 0.0;
        self.steer_angle = 0.0;
        self.steer_lag = 0.0;
        self.centre_of_mass = self.setup_centre_of_mass;
        self.flags &= !flags::TURN_ASSIST;
        self.turn_assist = 0.0;
        self.launch = 0.0;
        self.engine_multiplier = 1.0;
        let (mut radius, mut length) = (0.0f32, 0.0f32);
        for w in &mut self.wheels {
            w.steer = 0.0;
            w.speed = 0.0;
            w.spin = 0.0;
            w.load = 0.0;
            w.slip_residual = [0.0; 3];
            if !(w.setup.radius <= radius) {
                radius = w.setup.radius;
            }
            if !(w.setup.suspension_length <= length) {
                length = w.setup.suspension_length;
            }
        }
        let mut p = self.ground_placement::<X>(world, m);
        let raise = (e::<X>(length) * e(0.2) + e(self.half_extents[1])) + e(radius);
        for k in 0..3 {
            let off = (e::<X>(p[4 + k]) * raise).st();
            p[12 + k] = (e::<X>(p[12 + k]) + e(off)).st();
        }
        p[15] = 1.0;
        // Squared row lengths: rows 0 and 1 sum (z z + y y) + x x, row 2 (x x + y y) + z z.
        let len2 = |r: usize| {
            let (x, y, z) = (e::<X>(p[4 * r]), e::<X>(p[4 * r + 1]), e::<X>(p[4 * r + 2]));
            if r == 2 { (x * x + y * y) + z * z } else { (z * z + y * y) + x * x }
        };
        let limit = e::<X>(f32::from_bits(0x3586_37be));
        let long = |l: X| !(l - e(1.0) < limit);
        if long(len2(0)) || long(len2(1)) || long(len2(2)) {
            let short = |l: X| l < limit;
            if short(len2(0)) || short(len2(1)) || short(len2(2)) {
                let pos = [p[12], p[13], p[14], p[15]];
                p = identity();
                p[12..16].copy_from_slice(&pos);
            }
            let r0 = normalise::<X>(row(&p, 0));
            p[0..3].copy_from_slice(&r0);
            p[3] = 1.0;
            let r1 = normalise::<X>(row(&p, 1));
            p[4..7].copy_from_slice(&r1);
            p[7] = 1.0;
            let r2 = cross::<X>(r0, r1);
            p[8..11].copy_from_slice(&r2);
            let r1 = cross::<X>(r2, r0);
            p[4..7].copy_from_slice(&r1);
        }
        place_body(self, &p);
        self.body.angular_velocity = [0.0; 3];
        self.body.velocity = [0.0; 3];
    }

    /// Ground placement 0x654670(matrix) for cars with at least four wheels: a world ray (mask 2)
    /// up from the position + 0.01 (25 m; on a hit the position becomes the hit point 1 m lower),
    /// then for the first four wheels a ray (mask 10) down from the anchor (x, 0, z) in that frame
    /// over the up distance + 2; when every ray hits, position = the mean hit point, right = p1 -
    /// p0, forward = p2 - p0, up = forward x right, then right and up normalised, forward = right x
    /// up, up = forward x right. Otherwise the matrix is kept.
    fn ground_placement<X: Ext>(&self, world: &impl CarWorld, m: &M4) -> M4 {
        if self.wheels.len() < 4 {
            return *m;
        }
        let mut l = *m;
        l[13] = (e::<X>(l[13]) + e(0.01)).st();
        let distance = match world.world_ray([l[12], l[13], l[14]], [0.0, 1.0, 0.0], 25.0, 2) {
            Some(h) => {
                l[12] = h.point[0];
                l[13] = (e::<X>(h.point[1]) - e(1.0)).st();
                l[14] = h.point[2];
                h.distance
            }
            None => {
                l[13] = (e::<X>(l[13]) + e(25.0)).st();
                25.0
            }
        };
        let length = (e::<X>(distance) + e(2.0)).st();
        let n = self.wheels.len().min(4);
        let mut hits = 0usize;
        let mut sum = [0.0f32; 3];
        let mut slots = [[0.0f32; 3]; 4];
        for (i, w) in self.wheels.iter().take(n).enumerate() {
            let origin = transform_point::<X>(&l, [w.setup.anchor[0], 0.0, w.setup.anchor[2]]);
            let slot = match world.world_ray(origin, [0.0, -1.0, 0.0], length, 10) {
                Some(h) => {
                    hits += 1;
                    h.point
                }
                None => [0.0; 3],
            };
            slots[i] = slot;
            for k in 0..3 {
                sum[k] = (e::<X>(sum[k]) + e(slot[k])).st();
            }
        }
        if hits != n {
            return *m;
        }
        let k = e::<X>(1.0) / e(n as f32);
        let mut out = [0.0f32; 16];
        let r0 = sub3::<X>(slots[1], slots[0]);
        let r2 = sub3::<X>(slots[2], slots[0]);
        out[0..3].copy_from_slice(&r0);
        out[8..11].copy_from_slice(&r2);
        let r1 = cross::<X>(r2, r0);
        out[4..7].copy_from_slice(&r1);
        for j in 0..3 {
            out[12 + j] = (e::<X>(sum[j]) * k).st();
        }
        out[15] = 1.0;
        let r0 = normalise::<X>(r0);
        out[0..3].copy_from_slice(&r0);
        let r1 = normalise::<X>(r1);
        out[4..7].copy_from_slice(&r1);
        let r2 = cross::<X>(r0, r1);
        out[8..11].copy_from_slice(&r2);
        let r1 = cross::<X>(r2, r0);
        out[4..7].copy_from_slice(&r1);
        out
    }

    /// Lowest world y of the collision box corners (diagnostic for the host contact check).
    pub fn box_corners(&self) -> [V3; 8] {
        let h = self.half_extents;
        let mut out = [[0.0; 3]; 8];
        for (i, c) in out.iter_mut().enumerate() {
            let p = [
                if i & 1 == 0 { -h[0] } else { h[0] },
                if i & 2 == 0 { -h[1] } else { h[1] },
                if i & 4 == 0 { -h[2] } else { h[2] },
            ];
            *c = transform_point::<f64>(&self.root, p);
        }
        out
    }
}

/// Rotation rows -> quaternion (x, y, z, w). APPROXIMATE (the native 0x623550 conversion is not
/// read); used for initial placement and the in-air attitude assist only.
pub fn matrix_quaternion(m: &M4) -> [f32; 4] {
    let (m00, m01, m02) = (f64::from(m[0]), f64::from(m[1]), f64::from(m[2]));
    let (m10, m11, m12) = (f64::from(m[4]), f64::from(m[5]), f64::from(m[6]));
    let (m20, m21, m22) = (f64::from(m[8]), f64::from(m[9]), f64::from(m[10]));
    let trace = m00 + m11 + m22;
    // Row-vector rows: m[0][1] = 2(xy + wz), m[1][0] = 2(xy - wz) (inverse of 0x625290).
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [(m12 - m21) / s, (m20 - m02) / s, (m01 - m10) / s, 0.25 * s]
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m12 - m21) / s]
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m20 - m02) / s]
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m01 - m10) / s]
    };
    [q[0] as f32, q[1] as f32, q[2] as f32, q[3] as f32]
}

impl Body {
    /// Central force 0x625710.
    pub fn apply_force<X: Ext>(&mut self, f: V3) {
        self.force = add3::<X>(self.force, f);
    }
    /// Force at a world point 0x625740: torque += (p - com) x f, force += f.
    pub fn apply_force_at<X: Ext>(&mut self, f: V3, p: V3) {
        let r = sub3::<X>(p, self.position);
        let t = cross::<X>(r, f);
        self.torque = add3::<X>(t, self.torque);
        self.force = add3::<X>(f, self.force);
    }
    /// Velocity of a world point 0x625870: v + w x (p - com).
    pub fn point_velocity<X: Ext>(&self, p: V3) -> V3 {
        let r = sub3::<X>(p, self.position);
        let w = cross::<X>(self.angular_velocity, r);
        add3::<X>(self.velocity, w)
    }
    /// World inverse inertia 0x625d60: (R^T D) R with R from the quaternion.
    pub fn world_inverse_inertia<X: Ext>(&self) -> M4 {
        let r = quat_matrix::<X>(self.orientation);
        let mut d = [0.0f32; 16];
        d[0] = self.inverse_inertia[0];
        d[5] = self.inverse_inertia[1];
        d[10] = self.inverse_inertia[2];
        d[15] = 1.0;
        let t = mat_mul3::<X>(&transpose3(&r), &d);
        mat_mul3::<X>(&t, &r)
    }
    /// Velocity integration 0x625900 (no angular damping or spin cap for cars).
    pub fn integrate_velocity<X: Ext>(&mut self, h: f32, iw: &M4) {
        let s = e::<X>(h) * e(self.inverse_mass);
        let dv = scale3::<X>(self.force, s);
        self.velocity = add3::<X>(dv, self.velocity);
        let t = scale3::<X>(self.torque, e(h));
        let i = |k: usize| e::<X>(iw[k]);
        let w = self.angular_velocity;
        self.angular_velocity = [
            (((i(8) * e(t[2]) + i(4) * e(t[1])) + e::<X>(t[0]) * i(0)) + e(w[0])).st(),
            (((i(1) * e(t[0]) + i(9) * e(t[2])) + i(5) * e(t[1])) + e(w[1])).st(),
            (((i(2) * e(t[0]) + i(10) * e(t[2])) + i(6) * e(t[1])) + e(w[2])).st(),
        ];
        self.force = [0.0; 3];
        self.torque = [0.0; 3];
    }
    /// Position integration 0x625ad0: x += h v; q += (h/2) (w (x) q); q normalised.
    pub fn integrate_position<X: Ext>(&mut self, h: f32) {
        let dx = scale3::<X>(self.velocity, e(h));
        self.position = add3::<X>(dx, self.position);
        let q = self.orientation;
        let w = self.angular_velocity;
        let c = cross::<X>(w, [q[0], q[1], q[2]]);
        let t = scale3::<X>(w, e(q[3]));
        let dq = [
            (e::<X>(t[0]) + e(c[0])).st(),
            (e::<X>(t[1]) + e(c[1])).st(),
            (e::<X>(t[2]) + e(c[2])).st(),
            (-((e::<X>(q[2]) * e(w[2]) + e::<X>(q[1]) * e(w[1])) + e::<X>(w[0]) * e(q[0]))).st(),
        ];
        let hh = e::<X>(h) * e(0.5);
        let mut n = [0.0f32; 4];
        for k in 0..4 {
            n[k] = (e::<X>(dq[k]) * hh + e(q[k])).st();
        }
        let l = (((e::<X>(n[0]) * e(n[0]) + e::<X>(n[1]) * e(n[1])) + e::<X>(n[2]) * e(n[2])) + e::<X>(n[3]) * e(n[3]))
            .root();
        let inverse = e::<X>(1.0) / l;
        for v in &mut n {
            *v = (inverse * e(*v)).st();
        }
        self.orientation = n;
        self.force = [0.0; 3];
        self.torque = [0.0; 3];
    }
    /// Root matrix sync 0x625c80: rotation from the quaternion, origin = com - c * R.
    pub fn root_matrix<X: Ext>(&self) -> M4 {
        let mut m = quat_matrix::<X>(self.orientation);
        let c = self.centre_of_mass;
        let r = |k: usize| e::<X>(m[k]);
        let z = (r(2) * e(c[0]) + r(10) * e(c[2])) + r(6) * e(c[1]);
        let x = (r(8) * e(c[2]) + r(4) * e(c[1])) + e::<X>(c[0]) * r(0);
        let y = (r(1) * e(c[0]) + r(9) * e(c[2])) + r(5) * e(c[1]);
        m[12] = (e::<X>(self.position[0]) - x).st();
        m[13] = (e::<X>(self.position[1]) - y).st();
        m[14] = (e::<X>(self.position[2]) - z).st();
        m[15] = 1.0;
        m
    }
}

/// Input block (vehicle+0x530): +0x44 flags, +0x40 steer, +0x30 drive scale, +0x34 AI flags.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InputBlock {
    pub flags: u32,
    pub steer: f32,
    pub drive_scale: f32,
    pub ai_flags: u32,
    /// AI layout (ai-vehicles.md 1.1): goal +0x00, arrival point +0x10 (car / native space), max speed
    /// +0x20 (m/s), drive gain s +0x24, arrival offset g +0x2c.
    pub goal: V3,
    pub arrival: V3,
    pub max_speed: f32,
    pub drive_gain: f32,
    pub arrive_offset: f32,
}

impl Default for InputBlock {
    fn default() -> Self {
        Self { flags: 0, steer: 0.0, drive_scale: 1.0, ai_flags: 0, goal: [0.0; 3], arrival: [0.0; 3], max_speed: AI_DEFAULT_MAX, drive_gain: 0.0, arrive_offset: 5.0 }
    }
}

/// mph -> m/s (0x4469444 = 0.4469444) and the AI defaults (park reset 0x419440: 200 mph cap).
pub const MPH_TO_MS: f32 = 0.4469444;
pub const AI_DEFAULT_MAX: f32 = 89.389;
/// AI speed law constants (0x656af0): 150 mph base, -10 mph reverse.
pub const AI_TOP: f32 = 67.04166;
pub const AI_REVERSE_SPEED: f32 = -4.469444;

impl InputBlock {
    /// CarDrive driver template 0x4194f0 copied by the driver frame 0x45e3d0 (0x419650): the goal and
    /// arrival point, max speed = mph x 0.4469444, s = clamp01(k mph / 50 mph), g = 10 - 9 s, scripted
    /// goal flag; active + AI path.
    pub fn ai_drive(goal: V3, arrival: V3, speed_mph: f32, k: f32) -> Self {
        let s = (k * MPH_TO_MS * 0.04474829).clamp(0.0, 1.0);
        Self { flags: input_flags::ACTIVE | input_flags::AI, steer: 0.0, drive_scale: 1.0, ai_flags: 0x01, goal, arrival, max_speed: speed_mph * MPH_TO_MS, drive_gain: s, arrive_offset: 10.0 - 9.0 * s }
    }

    /// Park reset 0x419440: active + handbrake, AI bit clear (the ordinary car path runs).
    pub fn ai_park() -> Self {
        Self { flags: input_flags::ACTIVE | input_flags::HANDBRAKE, ..Self::default() }
    }
}

/// Player controls for a car form (the actor action mask bits and the analogue steer).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Controls {
    /// Mask 0x40: accelerate. Together with `brake` it is a handbrake (native rule).
    pub accelerate: bool,
    /// Mask 0x80: brake / reverse.
    pub brake: bool,
    /// Mask 0x04: nitro boost.
    pub boost: bool,
    /// Mask 0x01: handbrake.
    pub handbrake: bool,
    /// Steering in [-1, 1] (analogue; |x| <= 0.05 counts as no steering input).
    pub steer: f32,
}

impl Controls {
    /// The oracle's actor+0x680 mask encoding.
    pub fn from_mask(mask: u32, steer: f32) -> Self {
        Self {
            accelerate: mask & 0x40 != 0,
            brake: mask & 0x80 != 0,
            boost: mask & 0x04 != 0,
            handbrake: mask & 0x01 != 0,
            steer,
        }
    }
}

/// Nitro state of the ground vehicle (vehicle+0xd0..0xd8, +0x7e1 bit 1).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Nitro {
    pub cooldown: f32,
    pub used: f32,
    pub start: f32,
    pub sound_on: bool,
}

impl Nitro {
    /// HUD meter value: clamp01(0.2 u) while fuel is used, else clamp01(0.2 cooldown).
    pub fn meter(&self) -> f32 {
        if self.used > 0.0 { clamp_s(self.used * 0.2, 0.0, 1.0) } else { clamp_s(self.cooldown * 0.2, 0.0, 1.0) }
    }
}

/// HUD nitro holder `H = [S+0x34]+8` (hud-radar-nitro.md 1): the remaining fraction DrawNitroCharge
/// draws (72 x H). One value for the player across forms; no per-vehicle tuning.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NitroMeter {
    pub held: f32,
}

impl Default for NitroMeter {
    fn default() -> Self {
        Self { held: 1.0 }
    }
}

impl NitroMeter {
    /// Vehicle writer 0x485870 at the end of the ground nitro 0x430660 / air boost 0x42cd80 frame:
    /// H = 1 - clamp01(0.2 u) while fuel is used, else 1 - clamp01(0.2 cd) during a cooldown, else H
    /// is left alone.
    pub fn vehicle(&mut self, used: f32, cooldown: f32) {
        if used > 0.0 {
            self.held = 1.0 - clamp_s(0.2 * used, 0.0, 1.0);
        } else if cooldown > 0.0 {
            self.held = 1.0 - clamp_s(0.2 * cooldown, 0.0, 1.0);
        }
    }

    /// On-foot refill 0x485660 (player not in vehicle form): H = 1 - max(0, (1 - H) - 0.05 dt).
    pub fn on_foot(&mut self, dt: f32) {
        self.held = 1.0 - ((1.0 - self.held) - 0.05 * dt).max(0.0);
    }

    /// Ground vehicle activation by the player 0x444690: fuel used u = 5 (1 - H). (Air boost fuel is
    /// not re-seeded.)
    pub fn seed_used(&self) -> f32 {
        (1.0 - self.held) * 5.0
    }
}

/// Process globals shared by every vehicle slot (handling timers and the nitro latch).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Globals {
    /// 0x6fb020 full-lock timer H, 0x6fb018 assist timer A, 0x6fb01c handbrake memory M.
    pub full_lock: f32,
    pub assist: f32,
    pub handbrake_memory: f32,
    /// 0x70f120: last steer sign was >= 0.
    pub last_sign_positive: bool,
    /// 0x6fb024 nitro latch.
    pub nitro_latch: bool,
}

/// Wheel ray result from the host.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelHit {
    pub distance: f32,
    pub normal: V3,
    /// Hit owner material byte (+0x14), stored at wheel+0xc4.
    pub material: u32,
}

/// Host world for the car.
pub trait CarWorld {
    /// World ray (mask 9) from `origin` along unit `direction`, up to `length`.
    fn wheel_ray(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit>;
    /// World gravity (world+0x190). Default: the world constructor's value (the native suite);
    /// the game's world uses [`GAME_GRAVITY`].
    fn gravity(&self) -> f32 {
        DEFAULT_GRAVITY
    }
    /// Constraint solver iterations (world+0x180). Default: the world constructor's value (the
    /// native suite); the game's world uses [`GAME_SOLVER_ITERATIONS`].
    fn solver_iterations(&self) -> u32 {
        DEFAULT_SOLVER_ITERATIONS
    }
    /// True when a collision-box corner penetrates the world. Only asked when the host has no
    /// [`CarWorld::static_geometry`] (no contact response is then applied; the port counts these).
    fn box_penetrates(&self, corners: &[V3; 8]) -> bool;
    /// The static level triangles (the static world's query 0x6356f0, with the internal-edge bits
    /// of node byte +0x14), visited in the engine's order. With geometry the body collides with
    /// the level and the wheel rays go through the body's cached triangle list (native agent
    /// rays) instead of [`CarWorld::wheel_ray`]. Default: none.
    fn static_geometry(&self) -> Option<&dyn StaticGeometry> {
        None
    }
    /// Contact slop (global 0x6f349c): [`ENGINE_SLOP`] by default, the game's world [`GAME_SLOP`].
    fn contact_slop(&self) -> f32 {
        ENGINE_SLOP
    }
    /// Friction of the world default material (world+0x2c), used by level triangles (the
    /// box-triangle path never reads a triangle material).
    fn default_friction(&self) -> f32 {
        DEFAULT_FRICTION
    }
    /// The world callback (world+0x194, game 0x50aa20) after each contact build of the body's
    /// static pair that produced points (depth already reduced by the slop; negative points made
    /// no joint). The game's callback applies collision damage, sounds and wakes (host side).
    fn on_body_contacts(&self, _points: &[ContactPoint]) {}
    /// The game's contact pass 0x50a850 runs on the car's contacts (the world callback 0x50aa20): the
    /// vehicle entity sums the approaching normal speeds ([`ContactSpeeds`]). The emulated oracles stub
    /// that callback, so the default is off; game hosts turn it on.
    fn contact_pass(&self) -> bool {
        false
    }
    /// World raycast 0x621a90 (used by the upright placement 0x654670, masks 2 and 10). Default:
    /// [`CarWorld::wheel_ray`].
    fn world_ray(&self, origin: V3, direction: V3, length: f32, _mask: u32) -> Option<WorldHit> {
        self.wheel_ray(origin, direction, length).map(|h| WorldHit {
            distance: h.distance,
            point: [
                origin[0] + direction[0] * h.distance,
                origin[1] + direction[1] * h.distance,
                origin[2] + direction[2] * h.distance,
            ],
            normal: h.normal,
        })
    }
}

/// World raycast result (hit +0x00 distance, +0x10 point, +0x20 normal).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldHit {
    pub distance: f32,
    pub point: V3,
    pub normal: V3,
}

/// Laboratory host replicating the contact oracle's level boundary
/// (research/notes/native_vehicle_contact_suite.py): static triangles with internal-edge bits
/// (queried by AABB, visited in reverse insertion order as the oracle's query links each node at
/// the list head), the world configuration, and world raycasts against the analytic plane y =
/// `ray_plane` only (the oracle's raycast boundary; level triangles are not seen by them).
#[derive(Clone, Debug)]
pub struct LevelGround {
    pub level: crate::physics::host::TriangleSoup,
    pub gravity: f32,
    pub solver_iterations: u32,
    pub slop: f32,
    pub default_friction: f32,
    /// World raycast plane height (None: world raycasts run against the triangles).
    pub ray_plane: Option<f32>,
    /// Intermediate model of the wheel ray: false = [`F24`], true = f64.
    pub extended: bool,
}

impl LevelGround {
    /// The oracle floor (two triangles +-4000 at y = 0, internal bits `edges` on their shared
    /// diagonal) plus `extra` triangles with their bits, in the engine's default world.
    pub fn oracle(extra: &[([V3; 3], u8)], floor_edges: [u8; 2]) -> Self {
        let (a, b, c, d) = ([-4000.0, 0.0, -4000.0], [-4000.0, 0.0, 4000.0], [4000.0, 0.0, 4000.0], [4000.0, 0.0, -4000.0]);
        let mut tris = vec![Tri::new([a, b, c], floor_edges[0]), Tri::new([a, c, d], floor_edges[1])];
        tris.extend(extra.iter().map(|(v, bits)| Tri::new(*v, *bits)));
        Self {
            level: crate::physics::host::TriangleSoup { tris, ..Default::default() },
            gravity: DEFAULT_GRAVITY,
            solver_iterations: DEFAULT_SOLVER_ITERATIONS,
            slop: ENGINE_SLOP,
            default_friction: DEFAULT_FRICTION,
            ray_plane: Some(0.0),
            extended: false,
        }
    }
    /// The game's world configuration (0x50ab60): gravity -14.715, 4 iterations, slop 0.05.
    pub fn game_world(mut self) -> Self {
        self.gravity = GAME_GRAVITY;
        self.solver_iterations = GAME_SOLVER_ITERATIONS;
        self.slop = GAME_SLOP;
        self
    }
    fn all_triangles_ray<X: Ext>(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        let mut best = length;
        let mut normal = None;
        for t in self.level.tris.iter().rev() {
            if let Some((distance, n)) = TriangleGround::triangle::<X>(&t.v, origin, direction, length) {
                if distance < best {
                    best = distance;
                    normal = Some(n);
                }
            }
        }
        let normal = normal?;
        (best < length).then_some(WheelHit { distance: best, normal, material: 0 })
    }
}

impl CarWorld for LevelGround {
    fn wheel_ray(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        if self.extended {
            self.all_triangles_ray::<f64>(origin, direction, length)
        } else {
            self.all_triangles_ray::<F24>(origin, direction, length)
        }
    }
    fn gravity(&self) -> f32 {
        self.gravity
    }
    fn solver_iterations(&self) -> u32 {
        self.solver_iterations
    }
    fn box_penetrates(&self, corners: &[V3; 8]) -> bool {
        corners.iter().any(|c| c[1] < 0.0)
    }
    fn static_geometry(&self) -> Option<&dyn StaticGeometry> {
        Some(&self.level)
    }
    fn contact_slop(&self) -> f32 {
        self.slop
    }
    fn default_friction(&self) -> f32 {
        self.default_friction
    }
    /// The oracle host's plane raycast (native_vehicle_common._level_ray, f64): one-sided (only
    /// rays travelling against the +Y normal), t = (y0 - o.y) / d.y in f64, hit when 0 <= t <=
    /// length, point = o + d t (f64, stored f32).
    fn world_ray(&self, origin: V3, direction: V3, length: f32, mask: u32) -> Option<WorldHit> {
        let Some(y0) = self.ray_plane else {
            return self.wheel_ray(origin, direction, length).map(|h| WorldHit {
                distance: h.distance,
                point: [
                    origin[0] + direction[0] * h.distance,
                    origin[1] + direction[1] * h.distance,
                    origin[2] + direction[2] * h.distance,
                ],
                normal: h.normal,
            });
        };
        let _ = mask;
        let o = origin.map(f64::from);
        let d = direction.map(f64::from);
        let denom = 0.0 + d[0] * 0.0 + d[1] * 1.0 + d[2] * 0.0;
        if denom >= 0.0 {
            return None;
        }
        let num = 0.0 + (0.0 - o[0]) * 0.0 + (f64::from(y0) - o[1]) * 1.0 + (0.0 - o[2]) * 0.0;
        let t = num / denom;
        if !(t >= 0.0 && t <= f64::from(length)) {
            return None;
        }
        Some(WorldHit {
            distance: t as f32,
            point: [(o[0] + d[0] * t) as f32, (o[1] + d[1] * t) as f32, (o[2] + d[2] * t) as f32],
            normal: [0.0, 1.0, 0.0],
        })
    }
}

/// Flat ground y = `height`, normal +Y (the oracle's host boundary).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlatGround {
    pub height: f32,
}

impl CarWorld for FlatGround {
    fn wheel_ray(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        if !(direction[1] < 0.0) {
            return None;
        }
        let distance = (origin[1] - self.height) / -direction[1];
        (distance >= 0.0 && distance <= length).then_some(WheelHit { distance, normal: [0.0, 1.0, 0.0], material: 0 })
    }
    fn box_penetrates(&self, corners: &[V3; 8]) -> bool {
        corners.iter().any(|c| c[1] < self.height)
    }
}

/// Laboratory host replicating the oracle's level boundary: static triangles (the oracle uses
/// two floor triangles at y = 0, +-4000) collected by the body's agent, and the agent
/// collection's ray 0x6390b0: every triangle through the one-sided Moller-Trumbore test 0x6310d0
/// in collection order (reverse of the list: the oracle query pushes at the list head); a hit
/// replaces the best one only when strictly nearer; the ray hits when best < length.
#[derive(Clone, Debug, PartialEq)]
pub struct TriangleGround {
    pub triangles: Vec<[V3; 3]>,
    /// Intermediate model of the ray: false = [`F24`] (0x7f), true = f64 (0x37f approximation).
    pub extended: bool,
}

impl TriangleGround {
    /// The oracle floor (native_vehicle_common.floor_triangles).
    pub fn oracle_floor() -> Self {
        let (a, b, c, d) = ([-4000.0, 0.0, -4000.0], [-4000.0, 0.0, 4000.0], [4000.0, 0.0, 4000.0], [4000.0, 0.0, -4000.0]);
        Self { triangles: vec![[a, b, c], [a, c, d]], extended: false }
    }

    /// 0x6310d0 with mask 9 (bit 2 clear: back faces culled). Returns (t, unit face normal).
    fn triangle<X: Ext>(t: &[V3; 3], origin: V3, dir: V3, max: f32) -> Option<(f32, V3)> {
        let e1 = sub3::<X>(t[1], t[0]);
        let e2 = sub3::<X>(t[2], t[0]);
        let n = cross::<X>(e1, e2);
        let facing = (e::<X>(n[2]) * e(dir[2]) + e::<X>(n[1]) * e(dir[1])) + e::<X>(n[0]) * e(dir[0]);
        if facing > e(0.0) {
            return None;
        }
        let pv = cross::<X>(dir, e2);
        let det = ((e::<X>(pv[2]) * e(e1[2]) + e::<X>(pv[1]) * e(e1[1])) + e::<X>(pv[0]) * e(e1[0])).st();
        if det < 1e-7 {
            return None;
        }
        let tv = sub3::<X>(origin, t[0]);
        let u = ((e::<X>(tv[2]) * e(pv[2]) + e::<X>(tv[1]) * e(pv[1])) + e::<X>(pv[0]) * e(tv[0])).st();
        if u < 0.0 || u > det {
            return None;
        }
        let qv = cross::<X>(tv, e1);
        let v = (e::<X>(qv[2]) * e(dir[2]) + e::<X>(qv[1]) * e(dir[1])) + e::<X>(qv[0]) * e(dir[0]);
        if v < e(0.0) || e::<X>(u) + v > e(det) {
            return None;
        }
        let along = (e::<X>(qv[2]) * e(e2[2]) + e::<X>(qv[1]) * e(e2[1])) + e::<X>(qv[0]) * e(e2[0]);
        let distance = (along * (e::<X>(1.0) / e(det))).st();
        if distance > max || distance < 0.0 {
            return None;
        }
        Some((distance, normalise::<X>(n)))
    }

    pub fn ray<X: Ext>(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        let mut best = length;
        let mut normal = None;
        for t in self.triangles.iter().rev() {
            if let Some((distance, n)) = Self::triangle::<X>(t, origin, direction, length) {
                if distance < best {
                    best = distance;
                    normal = Some(n);
                }
            }
        }
        let normal = normal?;
        (best < length).then_some(WheelHit { distance: best, normal, material: 0 })
    }
}

impl CarWorld for TriangleGround {
    fn wheel_ray(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        if self.extended { self.ray::<f64>(origin, direction, length) } else { self.ray::<F24>(origin, direction, length) }
    }
    fn box_penetrates(&self, corners: &[V3; 8]) -> bool {
        corners.iter().any(|c| c[1] < 0.0)
    }
}

/// Loud counters for port-only or approximate paths.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CarStats {
    pub substeps: u32,
    /// Substeps run as part of an island shared with props or other cars (VEH-1, [`CarIsland`]).
    pub shared_island_substeps: u32,
    /// Frames with the 0x42ac20 hit window running (attitude assist off).
    pub hit_window_frames: u32,
    /// Substeps that solved parking contact rows (native constraint; the name is kept for hosts).
    pub parking_locks: u32,
    /// Parking contact rows solved in total (3 per enabled wheel joint and substep).
    pub parking_rows: u32,
    /// Substeps with a box corner below the host ground while the host supplies no static
    /// geometry (no response applied).
    pub unsupported_body_contacts: u32,
    /// Contact builds of the body's static pair, triangle cache refreshes (static-world queries),
    /// contact points handed to the world callback, substeps that solved body joints and the
    /// body joint rows solved (3 per joint).
    pub body_contact_builds: u32,
    pub triangle_cache_queries: u32,
    pub body_contact_points: u32,
    pub body_contact_substeps: u32,
    pub body_rows: u32,
    /// Narrowphase paths the engine port counts as not decoded (must stay 0).
    pub narrow_open_paths: u32,
    /// Upright resets 0x42e370 after resting upside down.
    pub upright_resets: u32,
    pub air_attitude_corrections: u32,
    pub drift_assist_angles: u32,
    /// Frames whose input requested the AI steering path 0x656af0 (ported, `CarSim::ai_path`).
    pub ai_frames: u32,
}

/// One car form in the world: physics car, profile, input block and nitro.
#[derive(Clone, Debug, PartialEq)]
pub struct CarSim {
    pub car: Car,
    pub profile: HandlingProfile,
    pub input: InputBlock,
    pub nitro: Nitro,
    /// vehicle+0x7e0 bit 3: player-driven (nitro runs).
    pub player: bool,
    /// actor+0x62c bit 14: the handling layer runs for this slot.
    pub handling: bool,
    /// vehicle+0xf4: upside-down rest ticks (0x4310b0).
    pub upside_timer: i16,
    /// Skips the timer and the upright reset of 0x4310b0. The native gates [Observed]: vehicle+0x7e0 bit 7,
    /// set by 0x444820 while the wreck-removal timer vehicle+0xdc runs (removal 0x444690 when it ends;
    /// cleared with the timer at 0x4446f0), or the vehicle entity's held bit (vehicle+0x580 record +0xa9
    /// bit 4 = vehicle+0x629 bit 2, set by a pickup). The host sets this flag for a wrecked or carried car.
    /// The material rule still runs.
    pub flip_inhibit: bool,
    /// The vehicle entity record's contact speeds (+0x3c / +0x40), summed by the contact pass and
    /// cleared by the body sweep before every scene step.
    pub contact_speeds: ContactSpeeds,
    /// Handling slot +0x20: the hit window of 0x42ac20 (5 s after a step whose contact speeds summed
    /// to more than 75), which sets [`flags::HIT_WINDOW`] while it runs.
    pub hit_window: f32,
    pub stats: CarStats,
    /// The body's static-pair contact builds as the world callback 0x50aa20 sees them, for the host's entity
    /// contact list (0x4fa960) and effects (0x4f3140): (point, normal from the surface toward the car, the car's
    /// velocity before the solve). Drained by the host; capped at 64 so hosts that never drain stay bounded.
    pub static_contacts: Vec<(V3, V3, V3)>,
}

/// Entity record +0x3c (sum) and +0x40 (largest) of the approaching normal speeds of the contacts
/// handed to 0x50a850 (0x50a620 step 2, before the damage thresholds): s = (v_B(c) - v_A(c)) . n per
/// contact point, only s >= 0 counts (thrown-collision.md 2).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactSpeeds {
    pub sum: f32,
    pub max: f32,
}

impl ContactSpeeds {
    pub fn add(&mut self, s: f32) {
        if s < 0.0 {
            return;
        }
        self.sum += s;
        if s > self.max {
            self.max = s;
        }
    }
}

/// Hit-window threshold of 0x42ac20 (0x682d40) and the window length (5.0 written to slot+0x20).
pub const HIT_WINDOW_SPEED: f32 = 75.0;
pub const HIT_WINDOW_SECONDS: f32 = 5.0;

impl CarSim {
    pub fn new(car: Car, profile: HandlingProfile) -> Self {
        Self {
            car,
            profile,
            input: InputBlock::default(),
            nitro: Nitro::default(),
            player: true,
            handling: true,
            upside_timer: 0,
            flip_inhibit: false,
            contact_speeds: ContactSpeeds::default(),
            hit_window: 0.0,
            stats: CarStats::default(),
            static_contacts: Vec::new(),
        }
    }

    /// The body as the rigid-body world mirrors it (VEH-1).
    pub fn vehicle_state(&self) -> crate::physics::vehicle::VehicleState {
        let c = &self.car;
        crate::physics::vehicle::VehicleState {
            com: c.body.position,
            quat: c.body.orientation,
            v: c.body.velocity,
            w: c.body.angular_velocity,
            com_offset: c.body.centre_of_mass,
            matrix: c.root,
            mass: c.body.mass,
            inv_mass: c.body.inverse_mass,
            inv_inertia: c.body.inverse_inertia,
            half_extents: c.half_extents,
            friction: c.material_friction,
            extra_boxes: c.extra_boxes,
            wheels: c.wheels.len(),
            continuous_shape: c.continuous_shape,
        }
    }

    /// The words the ram pass 0x430b30 reads from this vehicle (physics::ram): player-driven V+0x7e0 bit 3, the input
    /// flags V+0x574, the last car update's speed V+0x294, nitro active V+0x7e1 bit 1 (the previous frame's nitro
    /// update), the half extents car+0x90. `ram_enabled` is V+0x7e1 bit 6 (host: the activation of a player car).
    pub fn ram_vehicle(&self, body: crate::physics::BodyId, words: crate::physics::RamWords, ram_enabled: bool) -> crate::physics::RamVehicle {
        crate::physics::RamVehicle {
            body,
            half_extents: self.car.half_extents,
            player: self.player,
            gate_674: false,
            gate_7d0: false,
            input_flags: self.input.flags,
            speed: self.car.speed,
            ram_enabled,
            nitro_active: self.nitro.sound_on,
            words,
            creatures: true,
        }
    }

    /// Velocities written into the car's mirror body by another vehicle's ram pass (or its own), and the record's
    /// contact speeds the push overwrote (entity +0x3c = +0x40 = s).
    pub fn take_ram_push(&mut self, v: V3, w: V3, speed: Option<f32>) {
        self.car.body.velocity = v;
        self.car.body.angular_velocity = w;
        if let Some(s) = speed {
            self.contact_speeds = ContactSpeeds { sum: s, max: s };
        }
    }

    /// Upside-down material and rest timer 0x4310b0 (vehicle update, before the nitro and the car
    /// frame): material 0.25 while up.y >= 0.1, else 2.0; the timer counts ftol(256 dt) per frame
    /// while |v| (the last car update's) < 1 and up.y < 0.1, else restarts; above 0x200 the
    /// material is 1.0 and the vehicle is reset upright (0x42e370) at its own position, with the
    /// rows right = Y x forward, up = Y, forward kept.
    pub fn upside_down<X: Ext>(&mut self, world: &impl CarWorld, dt: f32) {
        let up_y = self.car.root[5];
        let upright = !(up_y < UPRIGHT_LIMIT);
        self.car.material_friction = if upright { CAR_FRICTION } else { CAR_FRICTION_UPSIDE_DOWN };
        if self.flip_inhibit {
            return;
        }
        if !(self.car.speed < 1.0) || upright {
            self.upside_timer = 0;
        } else {
            let ticks = trunc_units(e::<X>(dt) * e(256.0)) as i16;
            self.upside_timer = self.upside_timer.wrapping_add(ticks);
        }
        if self.upside_timer > UPSIDE_DOWN_TICKS {
            self.car.material_friction = CAR_FRICTION_RESET;
            let fwd = row(&self.car.root, 2);
            let right = cross::<X>([0.0, 1.0, 0.0], fwd);
            let p = row(&self.car.root, 3);
            let m = [
                right[0], right[1], right[2], 0.0, 0.0, 1.0, 0.0, 1.0, fwd[0], fwd[1], fwd[2], self.car.root[11], p[0],
                p[1], p[2], self.car.root[15],
            ];
            self.upright_reset::<X>(world, &m);
            self.upside_timer = 0;
        }
    }

    /// Vehicle upright reset 0x42e370(matrix): input block cleared (flags & 0x80 kept, AI flags &
    /// 0xc0, max speed 200 mph, arrival offset 5, drive scale 1), car reset 0x654b10, nitro state
    /// and the upside-down timer zeroed. (The render copy and the AI path-node lookup 0x418ef0 are
    /// host side.)
    pub fn upright_reset<X: Ext>(&mut self, world: &impl CarWorld, m: &M4) {
        self.stats.upright_resets += 1;
        self.input = InputBlock {
            flags: self.input.flags & 0x80,
            steer: 0.0,
            drive_scale: 1.0,
            ai_flags: self.input.ai_flags & 0xc0,
            goal: [0.0; 3],
            arrival: [0.0; 3],
            max_speed: WHEEL_SPEED_MAX,
            drive_gain: 0.0,
            arrive_offset: 5.0,
        };
        self.car.reset::<X>(world, m);
        self.nitro = Nitro::default();
        self.upside_timer = 0;
    }

    /// One 60 Hz (or any dt) frame in the native phase order.
    pub fn frame<X: Ext>(&mut self, globals: &mut Globals, world: &impl CarWorld, controls: &Controls, dt: f32) {
        self.upside_down::<X>(world, dt);
        self.nitro::<X>(globals, dt);
        self.update::<X>(dt);
        if self.handling {
            self.handling::<X>(globals, controls.accelerate, dt);
            self.hit_window_tail::<X>(dt);
        }
        self.produce_input(controls);
        self.physics::<X>(world, dt);
    }

    /// Tail 0x42ac20 (after the handling layer 0x42a300, player slot): the vehicle entity's contact speed
    /// sum of the last scene step above 75 starts a 5 s window; while it runs (slot+0x20 > 0, minus dt
    /// per frame) car+0x3d2 bit 0x20 is set, which skips the in-air attitude assist 0x653fa0.
    pub fn hit_window_tail<X: Ext>(&mut self, dt: f32) {
        if self.contact_speeds.sum > HIT_WINDOW_SPEED {
            self.hit_window = HIT_WINDOW_SECONDS;
        }
        if self.hit_window > 0.0 {
            self.hit_window = (e::<X>(self.hit_window) - e(dt)).st();
            self.car.flags |= flags::HIT_WINDOW;
            self.stats.hit_window_frames += 1;
        } else {
            self.car.flags &= !flags::HIT_WINDOW;
        }
    }

    /// Body sweep 0x4fe100 -> 0x4faa10 -> 0x4f3450 at the start of the world step 0x504460: the
    /// entity's contact speeds are cleared before the scene step.
    pub fn sweep_entity(&mut self) {
        self.contact_speeds = ContactSpeeds::default();
    }

    /// The contact pass 0x50a850 on the car's static-pair points (A = the static world, B = the car):
    /// s = v_car(c) . n.
    fn contact_pass_static(&mut self, points: &[ContactPoint]) {
        let b = &self.car.body;
        for p in points {
            let r = [p.point[0] - b.position[0], p.point[1] - b.position[1], p.point[2] - b.position[2]];
            let w = b.angular_velocity;
            let v = [
                b.velocity[0] + (w[1] * r[2] - w[2] * r[1]),
                b.velocity[1] + (w[2] * r[0] - w[0] * r[2]),
                b.velocity[2] + (w[0] * r[1] - w[1] * r[0]),
            ];
            self.contact_speeds.add(v[0] * p.normal[0] + v[1] * p.normal[1] + v[2] * p.normal[2]);
        }
    }

    /// [`CarSim::frame`] up to the scene step: the host then steps the car's island in the rigid-body
    /// world (tf_core::physics::World::step_vehicle with a [`CarIsland`]).
    pub fn frame_before_physics<X: Ext>(&mut self, globals: &mut Globals, world: &impl CarWorld, controls: &Controls, dt: f32) {
        self.upside_down::<X>(world, dt);
        self.nitro::<X>(globals, dt);
        self.update::<X>(dt);
        if self.handling {
            self.handling::<X>(globals, controls.accelerate, dt);
            self.hit_window_tail::<X>(dt);
        }
        self.produce_input(controls);
        self.sweep_entity();
    }

    /// Ground nitro 0x430660 (frame start; edits the input block read by the car update).
    pub fn nitro<X: Ext>(&mut self, g: &mut Globals, dt: f32) {
        if !self.player {
            return;
        }
        self.car.engine_multiplier = 1.0;
        let n = &mut self.nitro;
        let held = self.input.flags & input_flags::BOOST != 0;
        if !g.nitro_latch && (held || n.start > 0.0) && le::<f32>(n.cooldown, 0.0) {
            if ge::<f32>(n.used, 5.0) {
                // Fuel exhausted: latch until the button is released, 5 s cooldown.
                g.nitro_latch = true;
                n.cooldown = 5.0;
            } else {
                if held && !n.sound_on {
                    n.start = 1.0;
                }
                n.sound_on = true;
                self.input.flags = (self.input.flags & !input_flags::BRAKE) | input_flags::ACCELERATE;
                let k = clamp_s((e::<X>(n.used) * e(0.5)).st(), 0.0, 1.0);
                self.car.engine_multiplier = ((e::<X>(1.0) - e(k)) * e(0.0) + e(1.3)).st();
                n.used = (e::<X>(dt) + e(n.used)).st();
            }
        } else {
            n.sound_on = false;
        }
        if g.nitro_latch && !held {
            g.nitro_latch = false;
        }
        if n.cooldown > 0.0 {
            n.cooldown = (e::<X>(n.cooldown) - e(dt)).st();
        } else {
            let u = e::<X>(n.used) - e::<X>(dt) * e(0.5);
            n.used = if u > e(0.0) { u.st() } else { 0.0 };
        }
        if n.start > 0.0 {
            n.start = (e::<X>(n.start) - e(dt)).st();
        }
    }

    /// Input producer 0x453cc0 for the player (written after the handling layer; used by this
    /// frame's physics and the next frame's car update).
    pub fn produce_input(&mut self, c: &Controls) {
        let mut f = (self.input.flags & 0x80) | input_flags::ACTIVE;
        if c.accelerate && c.brake {
            f |= input_flags::HANDBRAKE;
        } else if c.brake {
            f |= input_flags::BRAKE;
        } else if c.accelerate {
            f |= input_flags::ACCELERATE;
        }
        if c.boost {
            f |= input_flags::BOOST;
        }
        if c.handbrake {
            f |= input_flags::HANDBRAKE;
        }
        self.input.flags = f;
        self.input.drive_scale = 1.0;
        self.input.steer = if c.steer.abs() > 0.05 { c.steer } else { 0.0 };
    }

    /// AI vehicle frame: the driver's input block (CarDrive template or park reset) instead of the
    /// player's controls, then the car update with the AI path and the physics.
    pub fn frame_input<X: Ext>(&mut self, globals: &mut Globals, world: &impl CarWorld, input: InputBlock, dt: f32) {
        self.upside_down::<X>(world, dt);
        self.nitro::<X>(globals, dt);
        self.input = input;
        self.update_with::<X, _>(dt, Some(world));
        self.physics::<X>(world, dt);
    }

    /// [`CarSim::frame_input`] up to the scene step (see [`CarSim::frame_before_physics`]).
    pub fn frame_input_before_physics<X: Ext>(&mut self, globals: &mut Globals, world: &impl CarWorld, input: InputBlock, dt: f32) {
        self.upside_down::<X>(world, dt);
        self.nitro::<X>(globals, dt);
        self.input = input;
        self.update_with::<X, _>(dt, Some(world));
        self.sweep_entity();
    }

    /// Park reset 0x419440 body part: while parked the body velocity x 0.8 each frame (car speed >
    /// 0.001); returns the park input block.
    pub fn park_reset(&mut self) -> InputBlock {
        if self.car.speed > 0.001 {
            for v in &mut self.car.body.velocity {
                *v *= 0.8;
            }
        }
        InputBlock::ai_park()
    }

    /// Car frame update 0x6557a0(dt, input).
    pub fn update<X: Ext>(&mut self, dt: f32) {
        self.update_with::<X, FlatGround>(dt, None);
    }

    /// 0x6557a0 with the world the AI path's bumper probe uses.
    pub fn update_with<X: Ext, W: CarWorld>(&mut self, dt: f32, world: Option<&W>) {
        let c = &mut self.car;
        if c.flags & flags::ENABLED == 0 {
            return;
        }
        c.callback_enabled = false;
        if !c.physics_enabled {
            // Reset path 0x654630 -> 0x6574e0 per wheel: hubs settle to the parked target.
            for w in &mut c.wheels {
                w.hit_smooth = lerp::<X>(w.hit_smooth, c.parked_target, 0.1).st();
                w.hub = [w.setup.anchor[0], (e::<X>(w.setup.anchor[1]) + (e::<X>(w.setup.radius) - e(w.hit_smooth))).st(), w.setup.anchor[2]];
            }
            return;
        }
        c.dt = dt;
        let active = self.input.flags & input_flags::ACTIVE != 0;
        if active {
            c.flags |= flags::ACTIVE;
            // Steer shaping: clamp(sign(s) |s|^3 * 1.05, -1, 1) written back into the block.
            let s = self.input.steer;
            let sign = if s > 0.0 { 1.0 } else if s < 0.0 { -1.0 } else { 0.0 };
            let p = f64::from(abs_bits(s)).powf(3.0) as f32;
            self.input.steer = (e::<X>(p) * e(sign)).st();
            self.input.steer = clamp_s((e::<X>(self.input.steer) * e(1.05)).st(), -1.0, 1.0);
        } else {
            c.flags &= !flags::ACTIVE;
            c.throttle = 0.0;
            c.steer_filter = (e::<X>(c.steer_filter) * e(0.8)).st();
            c.steer_angle = (e::<X>(c.steer_angle) * e(0.8)).st();
        }
        // Kinematics.
        let v = c.body.velocity;
        c.velocity = v;
        let m = &c.root;
        c.forward_speed = ((e::<X>(v[2]) * e(m[10]) + e::<X>(v[1]) * e(m[9])) + e::<X>(v[0]) * e(m[8])).st();
        c.abs_forward_speed = abs_bits(c.forward_speed);
        let speed: X = root(len_sq::<X>(v).st());
        c.speed = speed.st();
        c.speed_fraction = clamp_x(speed * e(SPEED_FRACTION), 0.0, 1.0).st();
        if c.wheels.is_empty() {
            return;
        }
        c.callback_enabled = true;
        self.airborne::<X>();
        self.skid::<X>();
        if active && self.input.flags & input_flags::AI != 0 {
            self.stats.ai_frames += 1;
            self.ai_path(world);
        }
        self.steering::<X>();
        self.throttle::<X>();
        self.centre_of_mass::<X>();
        self.turn_assist::<X>();
        self.axle_coupling::<X>();
        self.skid_peak::<X>();
        self.air_attitude::<X>();
        self.parked_timer::<X>();
    }

    /// 0x6544d0 skid peak (audio-loops-2.md 1.2): 0 at once with any air time (airborne >= 0.01),
    /// else lerp toward min(max over wheels of |slip residual|, 5.0) at clamp01(30 dt).
    fn skid_peak<X: Ext>(&mut self) {
        let c = &mut self.car;
        if !(c.airborne < 0.01) {
            c.skid_peak = 0.0;
            return;
        }
        let mut m = 0.0f32;
        for w in &c.wheels {
            let r: X = root(len_sq::<X>(w.slip_residual).st());
            m = m.max(r.st());
        }
        let target = if m > 5.0 { 5.0 } else { m };
        c.skid_peak += (target - c.skid_peak) * (30.0 * c.dt).clamp(0.0, 1.0);
    }

    /// 0x653ec0 airborne fraction.
    fn airborne<X: Ext>(&mut self) {
        let c = &mut self.car;
        let mut n = e::<X>(0.0);
        for w in &c.wheels {
            if w.load > 0.01 {
                n = n + e(1.0);
            }
        }
        let raw = e::<X>(1.0) - n / e(c.wheels.len() as f32);
        c.airborne_raw = raw.st();
        let t = clamp_x(e::<X>(c.dt) * e(6.0), 0.0, 1.0);
        c.airborne = ((raw - e(c.airborne)) * t + e(c.airborne)).st();
    }

    /// 0x654380 skid metric (effects).
    fn skid<X: Ext>(&mut self) {
        let c = &mut self.car;
        let mut acc = e::<X>(0.0);
        for w in &c.wheels {
            acc = acc + len_sq::<X>(w.slip_residual);
        }
        let acc = acc.st();
        c.skid = if ge::<f32>(acc, 0.01) {
            let r: X = root(acc);
            clamp_x((r / e(c.wheels.len() as f32)) * e(SKID_SCALE), 0.0, 1.0).st()
        } else {
            0.0
        };
    }

    /// AI path 0x656af0 (ai-vehicles.md 2.3, 2.6, 2.7), entered with the input block's AI bit, instead of
    /// the ordinary steering 0x653cd0 and throttle 0x6542b0. Writes the steer angle in degrees, the
    /// throttle state and the accelerate / brake / handbrake bits. [f32 arithmetic: the x87 precision
    /// chain of the player path is not modelled for this function.]
    fn ai_path<W: CarWorld>(&mut self, world: Option<&W>) {
        let i = &mut self.input;
        let c = &mut self.car;
        let dt = c.dt;
        let m = c.root;
        let row = |k: usize| [m[4 * k], m[4 * k + 1], m[4 * k + 2]];
        let (r0, r2, p) = (row(0), row(2), row(3));
        let sub = |a: V3, b: V3| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let dot = |a: V3, b: V3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let len = |a: V3| dot(a, a).sqrt();
        let v = c.velocity;
        // No-reverse cancel 0x656270.
        if i.ai_flags & 4 != 0 {
            c.flags &= !flags::AI_REVERSE;
        }
        // Blocked probe 0x6567b0: stopped (|vf| <= 0.25), a 1 m bumper ray along +-r2 from the car end.
        let hit = if c.abs_forward_speed <= 0.25 {
            let sign = if c.ai_target_speed < 0.0 { -1.0 } else { 1.0 };
            let hz = c.half_extents[2] - 0.5;
            let origin = [p[0] + r2[0] * sign * hz, p[1] + r2[1] * sign * hz, p[2] + r2[2] * sign * hz];
            world.is_some_and(|w| w.wheel_ray(origin, [r2[0] * sign, r2[1] * sign, r2[2] * sign], 1.0).is_some())
        } else {
            false
        };
        if hit {
            c.ai_blocked_time += dt;
            c.ai_blocked_sum += c.ai_target_speed;
        } else {
            c.ai_blocked_time = 0.0;
            c.ai_blocked_sum = 0.0;
        }
        // Steering 2.3.
        let d = sub(i.goal, p);
        let dist = len(d);
        let dn = if dist > 0.0 { [d[0] / dist, d[1] / dist, d[2] / dist] } else { [0.0; 3] };
        let fwd = dot(d, r2);
        let lat = dot(v, r0);
        let a = f32::from(asin_units(dot(dn, r0))) * (360.0 / 65536.0);
        let theta = if fwd >= 0.0 { a.clamp(-60.0, 60.0) } else if a >= 0.0 { 60.0 } else { -60.0 };
        let mut delta = theta + lat.clamp(-60.0, 60.0);
        let reversing = c.flags & flags::AI_REVERSE != 0 || c.ai_target_speed < 0.0;
        if reversing {
            delta = -delta;
        }
        c.steer_filter = delta;
        c.steer_angle = delta;
        // Speed law 2.6.
        let mut spd = AI_TOP;
        let seg = sub(i.arrival, i.goal);
        let seg2 = dot(seg, seg);
        if seg2 >= 0.01 {
            let sn = [seg[0] / seg2.sqrt(), seg[1] / seg2.sqrt(), seg[2] / seg2.sqrt()];
            let f = if fwd < 0.0 { 1.0 } else { dot(dn, sn).clamp(-1.0, 1.0).acos().to_degrees() / 90.0 };
            spd = (spd - 25.0 * (1.0 + c.speed_fraction.clamp(0.0, 1.0)) * f * f).max(5.0);
        }
        let mut b = 25.0 + (50.0 - 25.0) * (c.speed * 0.04474829);
        if i.ai_flags & 0x20 != 0 {
            b = 25.0;
        }
        if i.ai_flags & 0x10 != 0 && c.forward_speed <= spd {
            b = 10.0;
        }
        if i.ai_flags & 1 != 0 {
            let g = i.arrive_offset;
            let cos_f = dot(dn, r2);
            let dd = if cos_f >= 0.707 && dist > fwd && seg2 > 0.0 { dist } else { fwd };
            let e = dd - g;
            if e.abs() < 2.5 {
                c.flags &= !flags::AI_REVERSE;
                i.ai_flags |= 4;
                spd = 0.0;
            } else {
                spd *= (e / (g + b)).clamp(-1.0, 1.0);
            }
        } else {
            spd *= ((dist - 2.5) / b).clamp(-1.0, 1.0);
        }
        if i.ai_flags & 4 != 0 && spd < 0.0 {
            spd = 0.0;
        }
        c.ai_target_speed += (spd.clamp(AI_REVERSE_SPEED, AI_TOP) - c.ai_target_speed) * (10.0 * dt).clamp(0.0, 1.0);
        // Stuck stop 0x656400.
        c.ai_stuck_dir = if c.ai_blocked_time > 0.15 { if c.ai_blocked_sum >= 0.0 { 1 } else { -1 } } else { 0 };
        if c.ai_stuck_dir != 0 {
            c.ai_target_speed = 0.0;
            c.throttle = 0.0;
            if c.ai_stuck_dir == -1 {
                c.flags &= !flags::AI_REVERSE;
                i.ai_flags |= 4;
            }
        }
        i.flags &= !(input_flags::ACCELERATE | input_flags::BRAKE | input_flags::HANDBRAKE);
        // Reverse escape 0x656940.
        if c.flags & flags::AI_REVERSE != 0 {
            if len(sub(p, c.ai_escape_start)).powi(2) > 100.0 || c.ai_blocked_time > 0.15 {
                c.flags &= !flags::AI_REVERSE;
                c.ai_reverse_cooldown = 5.0;
                c.ai_reverse_accum = 0.0;
                c.ai_stuck_dir = 0;
                c.ai_post_reverse = 5.0;
            }
            c.ai_target_speed = AI_REVERSE_SPEED;
        } else if i.ai_flags & 4 == 0 {
            if c.ai_reverse_cooldown > 0.0 {
                c.ai_reverse_cooldown -= dt;
            } else if c.ai_blocked_time > 0.15 && c.ai_stuck_dir == 1 {
                c.ai_reverse_accum += dt;
                if c.ai_reverse_accum > 1.0 {
                    c.flags |= flags::AI_REVERSE;
                    c.ai_escape_start = p;
                    c.ai_reverse_cooldown = 5.0;
                    c.ai_reverse_accum = 0.0;
                    c.ai_blocked_time = 0.0;
                    c.ai_blocked_sum = 0.0;
                }
            }
        }
        // Throttle 0x6565c0.
        let vf = c.forward_speed;
        let tgt = (i.drive_scale * i.max_speed).min(c.ai_target_speed);
        c.ai_target_speed = tgt;
        let err = tgt - vf;
        if err.abs() < 1.0 && tgt < 1.0 {
            i.flags |= input_flags::HANDBRAKE;
        } else {
            let mut gain = if i.ai_flags & 8 != 0 { 1.0 } else { 0.05 + (0.2 - 0.05) * i.drive_gain };
            if c.ai_post_reverse > 0.0 {
                c.ai_post_reverse = (c.ai_post_reverse - dt).max(0.0);
                gain *= 1.0 - 0.2 * c.ai_post_reverse;
            }
            c.throttle = (gain * err).clamp(-1.0, 1.0) * (1.0 - (2.0 * c.skid_peak).clamp(0.0, 1.0));
            i.flags |= if tgt > vf { input_flags::ACCELERATE } else { input_flags::BRAKE };
        }
        // Airborne (raw fraction > 0.25).
        if c.airborne_raw > 0.25 {
            c.ai_target_speed = vf;
            c.throttle = 0.0;
            i.flags &= !(input_flags::ACCELERATE | input_flags::BRAKE);
        }
        // Wheel angles 0x657260.
        let speed = len(v);
        for w in &mut c.wheels {
            w.steer = if w.steer_factor >= 0.01 {
                delta
            } else {
                let side = if w.setup.anchor[2] >= 0.0 { 0.2 } else { -0.2 };
                (delta * side * (1.0 - (0.1 * speed).min(1.0))).clamp(-90.0, 90.0)
            };
        }
    }

    /// 0x653cd0 ordinary steering (active input, not AI).
    fn steering<X: Ext>(&mut self) {
        let c = &mut self.car;
        if c.flags & flags::ACTIVE == 0 || self.input.flags & input_flags::AI != 0 {
            return;
        }
        c.steer_lag = lerp::<X>(c.steer_lag, c.steer_angle, (e::<X>(c.dt) * e(15.0)).st()).st();
        let q = if le::<f32>(c.speed_fraction, 0.05) { 0.05 } else { c.speed_fraction };
        let maximum = lerp::<X>(
            (e::<X>(c.steer_base) * e(c.steer_low)).st(),
            (e::<X>(c.steer_high) * e(6.0)).st(),
            q,
        )
        .st();
        // Dead zone 0x653c30 (0.1), written back into the input block.
        let s = self.input.steer;
        let span = e::<X>(1.0) - e(0.1);
        self.input.steer = if !(s < 0.0) {
            clamp_x((e::<X>(s) - e(0.1)) / span, 0.0, 1.0).st()
        } else {
            (clamp_x((-e::<X>(s) - e(0.1)) / span, 0.0, 1.0) * e(-1.0)).st()
        };
        let t = ((e::<X>(c.steer_rate) * e(c.dt)) * e(10.0)).st();
        let f = lerp::<X>(c.steer_filter, self.input.steer, t);
        c.steer_filter = f.st();
        let f = clamp_x(f, -1.0, 1.0);
        c.steer_filter = f.st();
        c.steer_angle = (f * e(maximum)).st();
        for w in &mut c.wheels {
            w.steer = (e::<X>(c.steer_angle) * e(w.steer_factor)).st();
        }
    }

    /// 0x6542b0 throttle state.
    fn throttle<X: Ext>(&mut self) {
        let c = &mut self.car;
        if c.flags & flags::ACTIVE == 0 {
            c.throttle = ((e::<X>(1.0) - e::<X>(c.dt) * e(1.2)) * e(c.throttle)).st();
            return;
        }
        let f = self.input.flags;
        if f & input_flags::AI != 0 {
            return;
        }
        c.throttle = if f & input_flags::BRAKE != 0 {
            let t = e::<X>(c.throttle) - e(c.dt);
            if ge(t, e(-1.0)) { if le(t, e(0.0)) { t.st() } else { 0.0 } } else { -1.0 }
        } else if f & input_flags::ACCELERATE != 0 {
            clamp_s((e::<X>(c.dt) + e(c.throttle)).st(), 0.0, 1.0)
        } else {
            ((e::<X>(1.0) - e::<X>(c.dt) * e(15.0)) * e(c.throttle)).st()
        };
    }

    /// 0x6554a0 centre-of-mass height (box centre in the air), copied into the body (0x624e80).
    fn centre_of_mass<X: Ext>(&mut self) {
        let c = &mut self.car;
        let target = if le::<f32>(c.airborne, 0.99) { c.setup_centre_of_mass[1] } else { 0.0 };
        let t = clamp_x(e::<X>(c.dt) * e(6.0), 0.0, 1.0);
        c.centre_of_mass[1] = ((e::<X>(target) - e(c.centre_of_mass[1])) * t + e(c.centre_of_mass[1])).st();
        c.body.centre_of_mass = c.centre_of_mass;
    }

    /// 0x653a40 turn-around assist.
    fn turn_assist<X: Ext>(&mut self) {
        let c = &mut self.car;
        c.flags &= !flags::TURN_ASSIST;
        if c.flags & flags::ACTIVE == 0 {
            return;
        }
        if c.speed < 0.0 || c.speed > 15.0 {
            c.turn_assist = 0.0;
            return;
        }
        let decay = lerp::<X>(c.turn_assist, 0.0, clamp_s((e::<X>(c.dt) * e(30.0)).st(), 0.0, 1.0)).st();
        c.turn_assist = decay;
        let wy = c.body.angular_velocity[1];
        let s = self.input.steer;
        let opposite = if wy > 0.0 { s < 0.0 } else if wy < 0.0 { s > 0.0 } else { true };
        if opposite && self.input.flags & input_flags::ACCELERATE != 0 {
            c.flags |= flags::TURN_ASSIST;
            c.turn_assist = lerp::<X>(decay, 1.0, clamp_s((e::<X>(c.dt) * e(6.0)).st(), 0.0, 1.0)).st();
        }
    }

    /// 0x653e50 axle coupling of wheel pairs (0,1), (2,3), ...
    fn axle_coupling<X: Ext>(&mut self) {
        let c = &mut self.car;
        let mut i = 0;
        while i + 1 < c.wheels.len() {
            let d = ((e::<X>(c.wheels[i].speed) - e(c.wheels[i + 1].speed)) * e(c.dt)) * e(6.0);
            c.wheels[i].speed = (e::<X>(c.wheels[i].speed) - d).st();
            c.wheels[i + 1].speed = (d + e(c.wheels[i + 1].speed)).st();
            i += 2;
        }
    }

    /// 0x653fa0 in-air attitude assist: RotX(pitch) RotZ(roll) (16-bit angles, chopped; 0x652de0 /
    /// 0x401130) times the physics matrix (3x3 products 0x653040, translation kept), placed with
    /// 0x623550 (the rigid state follows the matrix), then w x 0.9.
    fn air_attitude<X: Ext>(&mut self) {
        let c = &mut self.car;
        if c.flags & flags::HIT_WINDOW != 0 || !(c.airborne > 0.5) || !(abs_bits(c.forward_speed) >= 1.0) {
            return;
        }
        let mut d = normalise::<X>(c.body.velocity);
        d[1] = if !(d[1] < -0.25) { if !(d[1] > 0.25) { d[1] } else { 0.25 } } else { -0.25 };
        let d = normalise::<X>(d);
        let m = c.root;
        let a = (e::<X>(d[2]) * e(0.0) + e::<X>(d[0]) * e(0.0)) + e::<X>(d[1]) * e(-1.0);
        let b = (e::<X>(m[10]) * e(0.0) + e::<X>(m[9]) * e(-1.0)) + e::<X>(m[8]) * e(0.0);
        let pitch = ((a - b) * (e::<X>(c.dt) * e(3.0))).st();
        let roll = ((e::<X>(m[2]) * e(0.0) + e::<X>(m[1]) * e(-1.0)) + e::<X>(m[0]) * e(0.0)) * (e::<X>(c.dt) * e(3.0));
        let s = clamp_x(e::<X>(c.forward_speed) * e(0.2), 0.0, 1.0);
        let pitch = (e::<X>(pitch) * s).st();
        let roll = (roll * s).st();
        if abs_bits(pitch) < 0.001 && abs_bits(roll) < 0.001 {
            return;
        }
        self.stats.air_attitude_corrections += 1;
        let (sx, cx) = table_sin_cos::<X>(trunc_units(e::<X>(pitch) * e(RADIANS_TO_UNITS)));
        let (sz, cz) = table_sin_cos::<X>(trunc_units(e::<X>(roll) * e(RADIANS_TO_UNITS)));
        let mut rx = identity();
        rx[5] = cx;
        rx[6] = sx;
        rx[9] = -sx;
        rx[10] = cx;
        let mut rz = identity();
        rz[0] = cz;
        rz[1] = sz;
        rz[4] = -sz;
        rz[5] = cz;
        let mut out = mat_mul3::<X>(&mat_mul3::<X>(&rx, &rz), &c.root);
        out[12..16].copy_from_slice(&c.root[12..16]);
        place_body(c, &out);
        c.body.angular_velocity = scale3::<X>(c.body.angular_velocity, e(f32::from_bits(0x3f66_6666)));
    }

    /// 0x655650 parked timer.
    fn parked_timer<X: Ext>(&mut self) {
        let c = &mut self.car;
        let f = self.input.flags;
        let zero = if f & input_flags::ACTIVE != 0 {
            if f & input_flags::AI != 0 && self.input.ai_flags & 8 == 0 { true } else { f & 0x16 != 0 }
        } else {
            false
        };
        let t = if zero || c.speed > 1.0 {
            0.0
        } else if le::<f32>(c.parked, 0.01) {
            0.01
        } else {
            c.parked
        };
        c.parked = t;
        if t > 0.0 && c.speed < 1.0 {
            let t = e::<X>(t) + e(0.04);
            c.parked = if ge(t, e(10.0)) { 10.0 } else { t.st() };
        }
    }

    /// Player handling layer 0x42a300 (vehicle-slot phase, after the car update).
    pub fn handling<X: Ext>(&mut self, g: &mut Globals, accelerate_held: bool, dt: f32) {
        let p = self.profile;
        let c = &mut self.car;
        if c.airborne > 0.9 || c.forward_speed < 1.0 {
            return;
        }
        c.steer_rate = p.steer_rate;
        c.downforce = p.downforce;
        c.brake_force = p.brake_force;
        let (t110, t114) = if accelerate_held {
            let s = clamp_s((e::<X>(c.abs_forward_speed) * e(STEER_SPEED)).st(), 0.0, 1.0);
            let t = ((e::<X>(s) * e(dt)) * e(30.0)).st();
            (lerp::<X>(p.steer_low_rest, p.steer_low_accelerating, t).st(), p.steer_high_accelerating)
        } else {
            (p.steer_low_coasting, p.steer_high_coasting)
        };
        let t15 = (e::<X>(dt) * e(15.0)).st();
        let s110 = lerp::<X>(c.steer_low, t110, t15).st();
        c.steer_low = s110;
        let s114 = lerp::<X>(c.steer_high, t114, t15).st();
        c.steer_high = s114;
        let q = (e::<X>(c.speed) * e(GRIP_SPEED)).st();
        let span = e::<X>(p.lock_max) - e(p.lock_offset);
        let r = clamp_x((e::<X>(g.full_lock) - e(p.lock_offset)) / span, 0.0, 1.0).st();
        let mut x1 = lerp::<X>(lerp::<X>(p.static_grip, p.lock_static_grip, r).st(), p.static_grip, q).st();
        let mut x2 = lerp::<X>(lerp::<X>(p.sliding_grip, p.lock_sliding_grip, r).st(), p.sliding_grip, q).st();
        // Full-lock timer: reset on a steer sign flip.
        let s = self.input.steer;
        let flip = (s > 0.0 && !g.last_sign_positive) || (s < 0.0 && g.last_sign_positive);
        let h = if flip { 0.0 } else { g.full_lock };
        if abs_bits(s) > 0.75 {
            let h = e::<X>(h) + e(dt);
            g.full_lock = if ge(h, e(p.lock_max)) { p.lock_max } else { h.st() };
            g.last_sign_positive = !(s < 0.0);
        } else {
            let h = e::<X>(h) - e::<X>(dt) * e(5.0);
            g.full_lock = if le(h, e(0.0)) { 0.0 } else { h.st() };
        }
        let r2 = clamp_x((e::<X>(g.full_lock) - e(p.lock_offset)) / span, 0.0, 1.0);
        let t = ((e::<X>(dt) * r2) * e(30.0)).st();
        c.steer_low = lerp::<X>(s110, p.steer_low_coasting, t).st();
        c.steer_high = lerp::<X>(s114, p.steer_high_coasting, t).st();
        let t0 = (e::<X>(t) * e(0.0)).st();
        x1 = lerp::<X>(x1, p.lock_static_grip, t0).st();
        x2 = lerp::<X>(x2, p.lock_sliding_grip, t0).st();
        // Drift assist (live only when assist_torque != 0 through the angle thresholds).
        let d = normalise::<X>(c.velocity);
        let m = c.root;
        let sine = ((e::<X>(d[2]) * e(m[2]) + e::<X>(d[1]) * e(m[1])) + e::<X>(d[0]) * e(m[0])).st();
        if p.assist_start < 90.0 {
            // The native polynomial in f32 (exact at 24-bit precision); a wider Ext model may round its
            // intermediates differently, so the use stays counted for this profile.
            self.stats.drift_assist_angles += 1;
        }
        let beta = (e::<X>(f32::from(asin_units(sine))) * e(UNITS_TO_DEGREES)).st();
        let ramp = clamp_x((e::<X>(g.assist) - e(0.5)) / e(p.assist_ramp), 0.0, 1.0).st();
        let a = lerp::<X>(p.assist_start, 1.0, ramp).st();
        let b = lerp::<X>(p.assist_end, a, ramp);
        let inverse = e::<X>(1.0) / (b - e(a));
        let x = if !(beta < 0.0) {
            let x = e::<X>(beta) - e(a);
            if x > e(0.0) { x } else { e(0.0) }
        } else {
            let x = e::<X>(a) + e(beta);
            if x < e(0.0) { x } else { e(0.0) }
        };
        let y = clamp_x(x * inverse, -1.0, 1.0);
        let sc = clamp_x((e::<X>(c.forward_speed) - e(ASSIST_SPEED_OFFSET)) * e(ASSIST_SPEED_SCALE), 0.0, 1.0);
        let mut assist = (sc * y).st();
        if g.handbrake_memory > 0.0 {
            let mm = e::<X>(g.handbrake_memory) - e(dt);
            g.handbrake_memory = if le(mm, e(0.0)) { 0.0 } else { mm.st() };
            assist = ((e::<X>(1.0) - e::<X>(g.handbrake_memory) * e(0.5)) * e(assist)).st();
        }
        if self.input.flags & input_flags::HANDBRAKE != 0 {
            g.assist = 0.0;
            let t = (e::<X>(dt) * e(7.5)).st();
            let mm = e::<X>(p.handbrake_memory_rate) * e(dt) + e(g.handbrake_memory);
            g.handbrake_memory = if ge(mm, e(2.0)) { 2.0 } else { mm.st() };
            c.drive_force = lerp::<X>(c.drive_force, p.drive_force, t).st();
            c.steer_low = lerp::<X>(c.steer_low, p.handbrake_steer_low, t).st();
            c.steer_high = lerp::<X>(c.steer_high, p.handbrake_steer_high, t).st();
            for w in &mut c.wheels {
                let (b10, b0c) = if w.setup.anchor[2] < 0.0 {
                    ((e::<X>(p.lock_sliding_grip) * e(0.6)).st(), (e::<X>(p.lock_static_grip) * e(0.6)).st())
                } else {
                    ((e::<X>(x2) + e(x2)).st(), (e::<X>(x1) + e(x1)).st())
                };
                w.sliding_grip = lerp::<X>(w.sliding_grip, b10, t).st();
                w.static_grip = lerp::<X>(w.static_grip, b0c, t).st();
            }
            return;
        }
        let (tgt0c, tgt10) = if abs_bits(assist) > 0.0 {
            g.assist = (e::<X>(g.assist) + e(dt)).st();
            let k = ((e::<X>(c.body.mass) * e(p.assist_torque)) * e(assist)).st();
            let f = scale3::<X>(scale3::<X>(row(&m, 0), e(k)), e(-1.0));
            let point = add3::<X>(scale3::<X>(row(&m, 2), e(-2.0)), row(&m, 3));
            c.body.apply_force_at::<X>(f, point);
            let t0c = (e::<X>(p.assist_grip_scale) * e(x1)).st();
            let t10 = (e::<X>(p.assist_grip_scale) * e(x2)).st();
            c.drive_force = lerp::<X>(c.drive_force, p.assist_drive_force, ramp).st();
            (t0c, t10)
        } else {
            g.assist = 0.0;
            c.drive_force = lerp::<X>(c.drive_force, p.drive_force, (e::<X>(dt) * e(7.5)).st()).st();
            (x1, x2)
        };
        let t = (e::<X>(dt) * e(15.0)).st();
        for w in &mut c.wheels {
            w.sliding_grip = lerp::<X>(w.sliding_grip, tgt10, t).st();
            w.static_grip = lerp::<X>(w.static_grip, tgt0c, t).st();
        }
    }

    /// Scene step 0x622b60(dt, 1/30, 2): at most two substeps of at most 1/30 s.
    pub fn physics<X: Ext>(&mut self, world: &impl CarWorld, dt: f32) {
        self.sweep_entity();
        let mut remaining = dt;
        let mut i = 0;
        while remaining > 0.001 && i < MAX_SUBSTEPS {
            let h = if remaining < MAX_SUBSTEP { remaining } else { MAX_SUBSTEP };
            self.substep::<X>(world, h);
            remaining = (e::<X>(remaining) - e(h)).st();
            i += 1;
        }
    }

    /// Island step 0x634c30 for the car body (no time-of-impact passes).
    pub fn substep<X: Ext>(&mut self, world: &impl CarWorld, h: f32) {
        let iw = self.substep_integrate::<X>(world, h);
        self.substep_static_build(world);
        // Constraint rows and solve 0x620b20 (island constraint list = the parking joints first,
        // then the static pair's contact joints); the impulse sums are applied by 0x625f40 (every
        // substep, zero without rows) before the position integration.
        let c = &mut self.car;
        let (dv, dw, rows, body_rows) = solve_rows::<X>(c, h, &iw);
        if rows > 0 {
            self.stats.parking_locks += 1;
            self.stats.parking_rows += rows as u32;
        }
        if body_rows > 0 {
            self.stats.body_contact_substeps += 1;
            self.stats.body_rows += body_rows as u32;
        }
        self.substep_finish::<X>(world, dv, dw, h);
    }

    /// Island step parts 1-2: the force callback, gravity, world inverse inertia and velocity
    /// integration; returns the world inverse inertia.
    pub fn substep_integrate<X: Ext>(&mut self, world: &impl CarWorld, h: f32) -> M4 {
        self.stats.substeps += 1;
        self.car.gravity = world.gravity();
        self.car.solver_iterations = world.solver_iterations();
        if self.car.physics_enabled && self.car.callback_enabled {
            self.car.dt = h;
            self.force_callback::<X>(world);
        }
        let c = &mut self.car;
        let iw = c.body.world_inverse_inertia::<X>();
        if c.gravity_enabled {
            c.body.force[1] = (e::<X>(c.body.mass) * e(c.gravity) + e(c.body.force[1])).st();
        }
        c.body.integrate_velocity::<X>(h, &iw);
        iw
    }

    /// Island step part 3 for the body's static pair (0x638b70 -> 0x633e80), on the positions of
    /// the previous step, then the world callback.
    pub fn substep_static_build(&mut self, world: &impl CarWorld) {
        let c = &mut self.car;
        if let Some(geo) = world.static_geometry() {
            let mut narrow = NarrowStats::default();
            let (points, queried) = build_body_contacts(c, geo, world.contact_slop(), world.default_friction(), &mut narrow);
            self.stats.body_contact_builds += 1;
            self.stats.triangle_cache_queries += u32::from(queried);
            self.stats.narrow_open_paths += narrow.clip_point_branch as u32;
            if !points.is_empty() {
                self.stats.body_contact_points += points.len() as u32;
                world.on_body_contacts(&points);
                // Normals run from the car (B) into the level (A): flip them toward the car.
                let v = self.car.body.velocity;
                for p in &points {
                    if self.static_contacts.len() < 64 {
                        self.static_contacts.push((p.point, [-p.normal[0], -p.normal[1], -p.normal[2]], v));
                    }
                }
                if world.contact_pass() {
                    self.contact_pass_static(&points);
                }
            }
        }
    }

    /// Island step part 5: v += dv, w += dw (0x625f40), position integration and root sync.
    pub fn substep_finish<X: Ext>(&mut self, world: &impl CarWorld, dv: V3, dw: V3, h: f32) {
        let c = &mut self.car;
        let b = &mut c.body;
        for k in 0..3 {
            b.velocity[k] = (e::<X>(dv[k]) + e(b.velocity[k])).st();
            b.angular_velocity[k] = (e::<X>(b.angular_velocity[k]) + e(dw[k])).st();
        }
        c.body.integrate_position::<X>(h);
        c.root = c.body.root_matrix::<X>();
        if world.static_geometry().is_none() && world.box_penetrates(&c.box_corners()) {
            self.stats.unsupported_body_contacts += 1;
        }
    }

    /// Wheel ray 0x6577c0: with static geometry (car flag 0x40, agent rays) the ray runs over the
    /// body's cached triangle list (0x6390b0; a miss while the list does not exist yet), else the
    /// host's world ray.
    fn wheel_ray<X: Ext>(&self, world: &impl CarWorld, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        if world.static_geometry().is_none() || self.car.flags & flags::AGENT_RAYS == 0 {
            return world.wheel_ray(origin, direction, length);
        }
        let cache = self.car.triangle_cache.as_ref()?;
        let mut best = length;
        let mut normal = None;
        let mut material = 0;
        for t in &cache.triangles {
            if let Some((distance, n)) = TriangleGround::triangle::<X>(&t.v, origin, direction, length) {
                if distance < best {
                    best = distance;
                    normal = Some(n);
                    // The hit's surface record +0x14 & 0xff -> wheel +0xc4 (the skid loop class, AUD-8).
                    material = u32::from(t.class);
                }
            }
        }
        let normal = normal?;
        (best < length).then_some(WheelHit { distance: best, normal, material })
    }

    /// Per-substep force callback 0x655700.
    pub fn force_callback<X: Ext>(&mut self, world: &impl CarWorld) {
        self.launch::<X>();
        self.air_steer::<X>();
        self.drag::<X>();
        self.downforce::<X>();
        for i in 0..self.car.wheels.len() {
            self.wheel::<X>(world, i);
        }
    }

    /// 0x653890 launch burnout.
    fn launch<X: Ext>(&mut self) {
        let c = &mut self.car;
        let f = self.input.flags;
        if c.flags & flags::ACTIVE == 0 || f & input_flags::AI != 0 {
            return;
        }
        if c.launch > 0.0 {
            let k = clamp_s((e::<X>(c.forward_speed) * e(0.5)).st(), 0.0, 1.0);
            let mut v = scale3::<X>(row(&c.root, 2), e(-30.0));
            v = scale3::<X>(v, e(c.mass));
            v = scale3::<X>(v, e(c.launch));
            v = scale3::<X>(v, e(k));
            v = scale3::<X>(v, e(c.launch_scale));
            let v = scale3::<X>(v, e(0.5));
            c.body.apply_force::<X>(v);
            let l = if f & input_flags::ACCELERATE != 0 {
                e::<X>(c.launch) - e(c.dt)
            } else {
                e::<X>(c.launch) - e::<X>(c.dt) * e(6.0)
            };
            c.launch = clamp_s(l.st(), 0.0, 1.0);
        } else if le::<f32>(c.speed, 5.0)
            && f & input_flags::ACCELERATE != 0
            && c.launch < 0.01
            && c.throttle < 0.2
        {
            c.launch = 1.0;
        }
    }

    /// 0x655540 in-air steering torque.
    fn air_steer<X: Ext>(&mut self) {
        let c = &mut self.car;
        if c.flags & flags::ACTIVE == 0 {
            return;
        }
        if c.airborne < 0.5 || abs_bits(self.input.steer) < 0.1 {
            return;
        }
        let m = c.root;
        let point = add3::<X>(scale3::<X>(row(&m, 2), e(-2.0)), row(&m, 3));
        let mut f = scale3::<X>(row(&m, 0), e(-300.0));
        f = scale3::<X>(f, e(self.input.steer));
        f = scale3::<X>(f, e(c.air_steer));
        c.body.apply_force_at::<X>(f, point);
    }

    /// 0x6552a0 longitudinal drag along the body forward axis.
    fn drag<X: Ext>(&mut self) {
        let c = &mut self.car;
        let u = if ge::<f32>(c.forward_speed, 100.0) { 100.0 } else { c.forward_speed };
        let k = -(e::<X>(c.drag[1]) * e(c.drag[0]));
        let s = ((e::<X>(u) * e(u)) * k).st();
        let mut f = scale3::<X>(row(&c.root, 2), e(s));
        if u < 0.0 {
            f = [-f[0], -f[1], -f[2]];
        }
        c.body.apply_force::<X>(f);
    }

    /// 0x6553d0 downforce at the root origin.
    fn downforce<X: Ext>(&mut self) {
        let c = &mut self.car;
        if !le::<f32>(c.airborne, 0.4) || !(c.root[5] >= 0.707) {
            return;
        }
        let s = if ge::<f32>(c.speed, 100.0) { 100.0 } else { c.speed };
        let k = ((e::<X>(s) * e(s)) * e(c.downforce)).st();
        let up = row(&c.root, 1);
        let f = scale3::<X>([-up[0], -up[1], -up[2]], e(k));
        c.body.apply_force_at::<X>(f, row(&c.root, 3));
    }

    /// 0x653b80 drive force selector D (register result).
    fn drive_force<X: Ext>(&self) -> X {
        let c = &self.car;
        if c.flags & flags::TURN_ASSIST != 0 {
            let t = (e::<X>(c.turn_assist) * e(c.speed_fraction)).st();
            lerp::<X>((e::<X>(c.drive_force) * e(3.0)).st(), c.drive_force, t) * e(c.engine_multiplier)
        } else if c.launch > 0.01 {
            lerp::<X>(c.drive_force, (e::<X>(c.drive_force) * e(10.0)).st(), c.launch) * e(c.engine_multiplier)
        } else {
            (e::<X>(self.input.drive_scale) * e(c.engine_multiplier)) * e(c.drive_force)
        }
    }

    fn handbrake_lock(&mut self, i: usize) {
        let f = self.input.flags;
        let w = &mut self.car.wheels[i];
        if f & input_flags::ACTIVE != 0 && f & input_flags::HANDBRAKE != 0 && w.setup.anchor[2] < 0.0 {
            w.speed = 0.0;
        }
    }

    /// 0x658860 per-wheel substep.
    fn wheel<X: Ext>(&mut self, world: &impl CarWorld, i: usize) {
        // a. drive / brake on the wheel speed (0x657660; "per call", no h factor).
        let t = self.car.throttle;
        let ws = self.car.wheels[i].speed;
        let drive_case = if t > 0.0 { ge::<f32>(ws, 0.0) } else { le::<f32>(ws, 0.0) };
        let inc: X = if drive_case {
            if self.car.wheels[i].setup.driven {
                (self.drive_force::<X>() * e(t)) * e(self.car.inverse_mass)
            } else {
                e(0.0)
            }
        } else {
            (e::<X>(self.car.brake_force) * e(self.car.inverse_mass)) * e(t)
        };
        let ws = (inc + e(ws)).st();
        self.car.wheels[i].speed = if self.car.flags & flags::NO_REVERSE != 0 && ws < 0.0 { 0.0 } else { ws };
        // b. handbrake lock (rear wheels).
        self.handbrake_lock(i);
        // c. suspension, d. tyre.
        self.suspension::<X>(world, i);
        self.tyre::<X>(i);
        // e. handbrake lock again.
        self.handbrake_lock(i);
        // f. spin integral and speed clamp (0x657600).
        let c = &mut self.car;
        let w = &mut c.wheels[i];
        w.spin = (e::<X>(c.dt) * e(w.speed) + e(w.spin)).st();
        w.speed = if ge::<f32>(w.speed, WHEEL_SPEED_MIN) {
            if le::<f32>(w.speed, WHEEL_SPEED_MAX) { w.speed } else { WHEEL_SPEED_MAX }
        } else {
            WHEEL_SPEED_MIN
        };
        // g. coast (0x657710): move toward 0 by 10 h when |T| < 0.1.
        if abs_bits(c.throttle) < 0.1 {
            let d = e::<X>(c.dt) * e(10.0);
            if w.speed > 0.0 {
                let s = (e::<X>(w.speed) - d).st();
                w.speed = if !(s < 0.0) { s } else { 0.0 };
            } else if w.speed < 0.0 {
                let s = (d + e(w.speed)).st();
                w.speed = if !(s > 0.0) { s } else { 0.0 };
            }
        }
    }

    /// Suspension 0x657890: ray, hub, spring/damper force at the world anchor, parking contact.
    fn suspension<X: Ext>(&mut self, world: &impl CarWorld, i: usize) {
        // The ray first (pure inputs: the root and the wheel setup).
        let m = self.car.root;
        let setup = self.car.wheels[i].setup;
        let length = (e::<X>(setup.suspension_length) + e(setup.radius)).st();
        let up = row(&m, 1);
        let dir = normalise::<X>([-up[0], -up[1], -up[2]]);
        let anchor = transform_point::<X>(&m, setup.anchor);
        let hit = self.wheel_ray::<X>(world, anchor, dir, length).filter(|h| h.distance >= 0.0);
        let c = &mut self.car;
        let w = &mut c.wheels[i];
        let s = &w.setup;
        // The speed-dependent smoothing weight is clamped to [0.5, 0.5] natively.
        let smooth = 0.5f32;
        w.anchor_world = anchor;
        let (sin, cos) = table_sin_cos::<X>(trunc_units(e::<X>(w.steer) * e(DEGREES_TO_UNITS)));
        let hub_offset = |d: X| -> V3 {
            [
                (e::<X>((e::<X>(0.0) * d).st()) + e(s.anchor[0])).st(),
                (e::<X>((d * e(-1.0)).st()) + e(s.anchor[1])).st(),
                (e::<X>((e::<X>(0.0) * d).st()) + e(s.anchor[2])).st(),
            ]
        };
        w.hub = hub_offset(e::<X>(w.hit_smooth) - e(s.radius));
        let local = [
            cos, 0.0, -sin, 0.0, 0.0, 1.0, 0.0, 0.0, sin, 0.0, cos, 0.0, w.hub[0], w.hub[1], w.hub[2], 1.0,
        ];
        w.matrix = mat_mul4::<X>(&local, &m);
        let Some(hit) = hit else {
            w.contact_normal = [0.0; 3];
            w.contact_point = add3::<X>(scale3::<X>(dir, e(length)), w.anchor_world);
            w.previous_compression = w.compression;
            w.load = 0.0;
            w.compression = 1.0;
            w.hit_smooth = lerp::<X>(w.hit_smooth, length, smooth).st();
            w.material = 0;
            w.slip_residual = [0.0; 3];
            w.parking = false;
            return;
        };
        w.contact_normal = hit.normal;
        w.material = hit.material & 0xff;
        w.contact_point = add3::<X>(scale3::<X>(dir, e(hit.distance)), w.anchor_world);
        let smoothed = lerp::<X>(w.hit_smooth, hit.distance, smooth);
        w.hit_smooth = smoothed.st();
        let d = if smoothed > e(s.minimum_distance) { smoothed } else { e(s.minimum_distance) };
        let off = d - e(s.radius);
        w.hub = hub_offset(off);
        let world_hub = add3::<X>(scale3::<X>(dir, off), w.anchor_world);
        w.matrix[12] = world_hub[0];
        w.matrix[13] = world_hub[1];
        w.matrix[14] = world_hub[2];
        let vp = c.body.point_velocity::<X>(w.anchor_world);
        let compression =
            clamp_x((e::<X>(length) - e(hit.distance)) / e(length), 0.0, 1.0).st();
        let (spring, damping) = curves::<X>(compression);
        w.load = (e::<X>(spring) * e(s.spring_scale)).st();
        w.previous_compression = w.compression;
        w.compression = compression;
        let v_up = ((e::<X>(up[0]) * e(vp[0]) + e::<X>(up[2]) * e(vp[2])) + e::<X>(up[1]) * e(vp[1])).st();
        let gravity = c.gravity;
        let gs = e::<X>(gravity) * e(GRAVITY_SCALE);
        let f1 = (gs * e(w.load)).st();
        let gv = gs * e(v_up);
        let damp = if ge(gv, e(0.0)) { s.damping_positive } else { s.damping_negative };
        let f = (e::<X>(f1) - (gv * e(damp)) * e(damping)).st();
        let minimum = e::<X>(gravity) * e(50.0);
        w.load = if le(minimum, e(f)) { f } else { minimum.st() };
        let force = scale3::<X>(up, e(w.load));
        let at = w.anchor_world;
        c.body.apply_force_at::<X>(force, at);
        // Parking contact (0x658098): friction = the parked timer, Set(contact point, normal, 0).
        // The friction-only flag +0x44 = 1 stored before Set is dead (Set clears it).
        w.parking = c.parked > 0.0;
        if w.parking {
            w.parking_mu = c.parked;
            w.parking_point = w.contact_point;
            w.parking_normal = w.contact_normal;
            w.parking_depth = contact_depth::<X>(0.0);
        }
    }

    /// Tyre 0x658500 with the friction circle 0x6581b0 and side-slope loss 0x658110.
    fn tyre<X: Ext>(&mut self, i: usize) {
        let c = &mut self.car;
        let w = &mut c.wheels[i];
        let t = clamp_x(e::<X>(c.dt) * e(9.0), 0.0, 1.0);
        let ls = (e::<X>(w.load) - e(w.smoothed_load)) * t + e(w.smoothed_load);
        w.smoothed_load = ls.st();
        if !(ls >= e(0.0001)) {
            return;
        }
        let n = w.contact_normal;
        let m = w.matrix;
        let k = (e::<X>(m[10]) * e(n[2]) + e::<X>(m[9]) * e(n[1])) + e::<X>(n[0]) * e(m[8]);
        let p = scale3::<X>(n, k);
        let dir = normalise::<X>(sub3::<X>([m[8], m[9], m[10]], p));
        let dws = scale3::<X>(dir, e(w.speed));
        let vc = c.body.point_velocity::<X>(w.contact_point);
        let s0 = sub3::<X>(dws, vc);
        let k2 = (e::<X>(s0[2]) * e(n[2]) + e::<X>(s0[1]) * e(n[1])) + e::<X>(s0[0]) * e(n[0]);
        let q = scale3::<X>(n, k2);
        let slip = sub3::<X>(s0, q);
        let a_in = (e::<X>(c.inverse_mass) * e(w.smoothed_load)).st();
        // Friction circle 0x6581b0.
        let gs = e::<X>(c.gravity) * e(GRAVITY_SCALE);
        let mut a = (e::<X>(a_in) / gs).st();
        // Side-slope loss 0x658110.
        let r = &c.root;
        let d = abs_bits(((e::<X>(r[2]) * e(n[2]) + e::<X>(r[1]) * e(n[1])) + e::<X>(n[0]) * e(r[0])).st());
        if d > 0.2 {
            let x = clamp_x((e::<X>(d) - e(0.2)) * e(4.0), 0.0, 1.0);
            a = ((e::<X>(1.0) - x) * e(a)).st();
        }
        let sb = clamp_x(e::<X>(c.speed_fraction) - e(0.1), 0.0, 1.0);
        let sb = clamp_x(sb * sb, 0.0, 0.75);
        a = ((sb + e(1.0)) * e(a)).st();
        let magnitude: X = root(len_sq::<X>(slip).st());
        let limit = (e::<X>(a) * e(w.static_grip)).st();
        let out = if le(magnitude, e(limit)) {
            slip
        } else {
            let t = clamp_x((magnitude - e(limit)) * e(0.01), 0.0, 1.0).st();
            let b = (e::<X>(a) * e(w.sliding_grip)).st();
            let mag = lerp::<X>(limit, b, t).st();
            let u = normalise::<X>(slip);
            scale3::<X>(u, e(mag))
        };
        let res = sub3::<X>(out, slip);
        let kd = (e::<X>(res[2]) * e(dir[2]) + e::<X>(res[1]) * e(dir[1])) + e::<X>(dir[0]) * e(res[0]);
        let proj = scale3::<X>(dir, kd);
        let lateral = sub3::<X>(res, proj);
        w.slip_residual = sub3::<X>(proj, lateral);
        // Force out * mass at the world anchor; wheel reaction ws -= out . dir.
        let force = scale3::<X>(out, e(c.mass));
        let reaction = ((e::<X>(out[1]) * e(dir[1])) * e(-1.0) - e::<X>(out[2]) * e(dir[2]))
            - e::<X>(out[0]) * e(dir[0]);
        let reaction = reaction.st();
        w.speed = (e::<X>(reaction) + e(w.speed)).st();
        let at = w.anchor_world;
        c.body.apply_force_at::<X>(force, at);
    }
}

// ------------------------------------------------------------------------------------------
// Parking contact constraint (research/notes/parking-constraint.md sections 1-4).

/// 0x642500 depth correction: clamp(depth - 0.01, 0, 0.01) compared on the register value.
fn contact_depth<X: Ext>(depth: f32) -> f32 {
    let d = e::<X>(depth) - e(CONTACT_SLOP);
    if d < e(0.0) {
        0.0
    } else if le(d, e(CONTACT_SLOP)) {
        d.st()
    } else {
        CONTACT_SLOP
    }
}

/// Plane space 0x62fbe0: two tangents of the unit normal n.
fn plane_space<X: Ext>(n: V3) -> (V3, V3) {
    if abs_bits(n[2]) > PLANE_SPACE_LIMIT {
        let a = (e::<X>(n[1]) * e(n[1]) + e::<X>(n[2]) * e(n[2])).st();
        let k = e::<X>(1.0) / root::<X>(a);
        let k32 = k.st();
        let p = [0.0, (-(e::<X>(k32) * e(n[2]))).st(), (k * e(n[1])).st()];
        let q = [(e::<X>(k32) * e(a)).st(), (-(e::<X>(p[2]) * e(n[0]))).st(), (e::<X>(n[0]) * e(p[1])).st()];
        (p, q)
    } else {
        let a = (e::<X>(n[0]) * e(n[0]) + e::<X>(n[1]) * e(n[1])).st();
        let k = e::<X>(1.0) / root::<X>(a);
        let p = [(-(k * e(n[1]))).st(), (k * e(n[0])).st(), 0.0];
        let q = [(-(e::<X>(n[2]) * e(p[1]))).st(), (e::<X>(p[0]) * e(n[2])).st(), (k * e(a)).st()];
        (p, q)
    }
}

/// Which joint a solver row came from.
#[derive(Clone, Copy, Debug)]
enum RowOwner {
    /// A wheel's parking joint (the car is body A, B the static world).
    Wheel(usize),
    /// A contact joint of the body's static pair (A = the static world, the car is body B).
    Body(usize),
}

/// One solver row (stride 0xa0) between the car and the static world.
#[derive(Clone, Copy, Debug)]
struct ContactRow {
    owner: RowOwner,
    slot: usize,
    /// The car's Jacobian (JA of a parking row, JB of a body row), linear and angular.
    j: V3,
    a: V3,
    /// invMass J and Iw A of the car side (+0x40 / +0x50, or +0x60 / +0x70).
    ml: V3,
    ma: V3,
    lo: f32,
    hi: f32,
    mu: f32,
    bias: f32,
    lambda: f32,
    /// Effective mass (+0x2c) and right-hand side (+0x80).
    m: f32,
    b: f32,
    /// findex: the normal row of a friction row.
    normal: Option<usize>,
}

impl ContactRow {
    fn car_is_b(&self) -> bool {
        matches!(self.owner, RowOwner::Body(_))
    }
}

/// The static pair's contact build for the car (0x638b70 -> 0x633e80): the triangle cache
/// refresh 0x638930 (the AABB must stay strictly inside the cached box, else the box becomes the
/// AABB grown by 2 and the static world is queried again), box vs triangle 0x63a980 on every
/// cached triangle in list order, the reduction 0x633a80 and the joints (slop, min friction,
/// persistence). Returns the point list handed to the world callback and whether it queried.
fn build_body_contacts(
    c: &mut Car,
    geo: &dyn StaticGeometry,
    slop: f32,
    default_friction: f32,
    narrow: &mut NarrowStats,
) -> (Vec<ContactPoint>, bool) {
    // A single box carries the car material (car+0x220); the boxes of a compound body (0x653440)
    // carry none (the material is set on the shape list only): their points use the world
    // default on both sides.
    let compound = !c.extra_boxes.is_empty();
    let material = if compound { None } else { Some(MaterialId(1)) };
    let mut shapes = Vec::with_capacity(1 + c.extra_boxes.len());
    let main_flags = if !compound && c.continuous_shape {
        shape_flags::BOX_DEFAULT | shape_flags::CONTINUOUS
    } else {
        shape_flags::BOX_DEFAULT
    };
    let mut shape = BoxShape::new(c.half_extents, main_flags, CAR_GROUP, material);
    shape.set_matrix(&c.root);
    shapes.push(shape);
    for (local, half) in c.extra_boxes {
        let mut child = BoxShape::new(*half, shape_flags::BOX_DEFAULT, CAR_GROUP, None);
        child.set_matrix(&mat_mul4::<f32>(local, &c.root));
        shapes.push(child);
    }
    // Shape AABB (box 0x62dc70; shape list 0x627cc0: the union of the children's boxes).
    let (lo, hi) = if compound {
        let (mut lo, mut hi) = ([f32::MAX; 3], [-f32::MAX; 3]);
        for s in &shapes {
            let (l, h) = s.aabb();
            for k in 0..3 {
                lo[k] = if lo[k] <= l[k] { lo[k] } else { l[k] };
                hi[k] = if h[k] <= hi[k] { hi[k] } else { h[k] };
            }
        }
        (lo, hi)
    } else {
        shapes[0].aabb()
    };
    let inside = c.triangle_cache.as_ref().is_some_and(|t| {
        t.lo[0] < lo[0] && hi[0] < t.hi[0] && t.lo[1] < lo[1] && hi[1] < t.hi[1] && t.lo[2] < lo[2] && hi[2] < t.hi[2]
    });
    let queried = !inside;
    if queried {
        let lo = [lo[0] - CACHE_MARGIN, lo[1] - CACHE_MARGIN, lo[2] - CACHE_MARGIN];
        let hi = [hi[0] + CACHE_MARGIN, hi[1] + CACHE_MARGIN, hi[2] + CACHE_MARGIN];
        let mut triangles = Vec::new();
        geo.triangles_in_aabb(lo, hi, &mut triangles);
        c.triangle_cache = Some(TriangleCache { lo, hi, triangles });
    }
    let mut list = Vec::new();
    if let Some(cache) = &c.triangle_cache {
        // Per triangle the (2, type) pair function: box vs triangle 0x63a980, or for a shape list
        // 0x639200, which runs the child pairs in child order.
        for t in &cache.triangles {
            for (k, s) in shapes.iter().enumerate() {
                box_triangle(t, BodyId(k as u32), s, &mut list, narrow);
            }
        }
    }
    reduce(&mut list);
    let materials = [
        Material { friction: default_friction, ..Material::default() },
        Material { friction: c.material_friction, ..Material::default() },
    ];
    build_joints(&mut c.body_joints, &mut list, slop, &materials);
    (list, queried)
}

/// Rows of the enabled wheel joints (0x642630, island constraint order: wheel N-1 first after the
/// registration, which prepends; reversed by each island rebuild, [`Car::parking_order`]), then the rows of the static pair's contact joints (list order), the solver 0x620b20
/// with `car.solver_iterations` sweeps and the feedback (0x642490 / 0x6336f0). Returns the impulse
/// sums (dv, dw) to add to the body velocities and the parking / body row counts.
fn solve_rows<X: Ext>(c: &mut Car, h: f32, iw: &M4) -> (V3, V3, usize, usize) {
    let body = c.body;
    let mut rows: Vec<ContactRow> = Vec::new();
    let mk = |owner: RowOwner, slot: usize, j: V3, a: V3, lo: f32, hi: f32, mu: f32, bias: f32, lambda: f32, normal: Option<usize>| ContactRow {
        owner,
        slot,
        j,
        a,
        ml: [0.0; 3],
        ma: [0.0; 3],
        lo,
        hi,
        mu,
        bias,
        lambda,
        m: 0.0,
        b: 0.0,
        normal,
    };
    for i in c.parking_order() {
        let w = &c.wheels[i];
        if !w.parking {
            continue;
        }
        let n = w.parking_normal;
        let p = w.parking_point;
        let dp = w.parking_depth;
        let mut centre = [0.0f32; 3];
        for k in 0..3 {
            centre[k] = (e::<X>((e::<X>(n[k]) * e(dp)).st()) + e(p[k])).st();
        }
        let ra = sub3::<X>(centre, body.position);
        let (t1, t2) = plane_space::<X>(n);
        let base = rows.len();
        let bias = (e::<X>(dp) * e(CONTACT_BIAS_FACTOR)).st();
        let (mu, l) = (w.parking_mu, w.parking_lambda);
        let o = RowOwner::Wheel(i);
        rows.push(mk(o, 0, n, cross::<X>(ra, n), 0.0, f32::MAX, mu, bias, l[0], None));
        let m1 = [-t1[0], -t1[1], -t1[2]];
        rows.push(mk(o, 1, m1, cross::<X>(ra, m1), -f32::MAX, f32::MAX, mu, 0.0, l[1], Some(base)));
        let m2 = [-t2[0], -t2[1], -t2[2]];
        rows.push(mk(o, 2, m2, cross::<X>(ra, m2), -f32::MAX, f32::MAX, mu, 0.0, l[2], Some(base)));
    }
    let parking_rows = rows.len();
    // Contact joints: A = the static world (no rows terms), B = the car: JB = -JA with JA = n,
    // -t1, -t2; rB = (p + n depth) - com.
    for (ji, jt) in c.body_joints.iter().enumerate() {
        let n = jt.normal;
        let p = jt.point;
        let dp = jt.depth;
        let mut centre = [0.0f32; 3];
        for k in 0..3 {
            centre[k] = (e::<X>((e::<X>(n[k]) * e(dp)).st()) + e(p[k])).st();
        }
        let rb = sub3::<X>(centre, body.position);
        let (t1, t2) = plane_space::<X>(n);
        let base = rows.len();
        let bias = (e::<X>(dp) * e(CONTACT_BIAS_FACTOR)).st();
        let o = RowOwner::Body(ji);
        let jb = [-n[0], -n[1], -n[2]];
        rows.push(mk(o, 0, jb, cross::<X>(rb, jb), 0.0, f32::MAX, jt.mu, bias, jt.lambda[0], None));
        rows.push(mk(o, 1, t1, cross::<X>(rb, t1), -f32::MAX, f32::MAX, jt.mu, 0.0, jt.lambda[1], Some(base)));
        rows.push(mk(o, 2, t2, cross::<X>(rb, t2), -f32::MAX, f32::MAX, jt.mu, 0.0, jt.lambda[2], Some(base)));
    }
    let body_rows = rows.len() - parking_rows;
    let mut dv = [0.0f32; 3];
    let mut dw = [0.0f32; 3];
    if rows.is_empty() {
        return (dv, dw, 0, 0);
    }
    let inv_h = (e::<X>(1.0) / e(h)).st();
    let (v, om, im) = (body.velocity, body.angular_velocity, body.inverse_mass);
    let i = |k: usize| e::<X>(iw[k]);
    // Setup pass: relative velocity, M^-1 J, effective mass, warm start, rhs.
    for r in &mut rows {
        let (j, a) = (r.j, r.a);
        let (vrel, d);
        r.ml = [(e::<X>(im) * e(j[0])).st(), (e::<X>(im) * e(j[1])).st(), (e::<X>(im) * e(j[2])).st()];
        if r.car_is_b() {
            // Body B terms after an absent A (vrel and d start at 0).
            vrel = ((((((e::<X>(v[2]) * e(j[2]) + e::<X>(v[1]) * e(j[1])) + e::<X>(v[0]) * e(j[0])) + e(0.0))
                + e::<X>(a[2]) * e(om[2]))
                + e::<X>(a[1]) * e(om[1]))
                + e::<X>(a[0]) * e(om[0]))
            .st();
            r.ma = [
                ((i(8) * e(a[2]) + i(4) * e(a[1])) + i(0) * e(a[0])).st(),
                ((i(9) * e(a[2]) + i(5) * e(a[1])) + i(1) * e(a[0])).st(),
                ((i(10) * e(a[2]) + i(6) * e(a[1])) + i(2) * e(a[0])).st(),
            ];
            let (ml, ma) = (r.ml, r.ma);
            let d0 = e::<X>(0.0) + ((e::<X>(ml[2]) * e(j[2]) + e::<X>(ml[1]) * e(j[1])) + e::<X>(ml[0]) * e(j[0]));
            d = ((d0 + e::<X>(a[2]) * e(ma[2])) + e::<X>(a[1]) * e(ma[1])) + e::<X>(ma[0]) * e(a[0]);
        } else {
            vrel = (((((e::<X>(v[2]) * e(j[2]) + e::<X>(v[1]) * e(j[1])) + e::<X>(j[0]) * e(v[0]))
                + e::<X>(om[2]) * e(a[2]))
                + e::<X>(om[1]) * e(a[1]))
                + e::<X>(om[0]) * e(a[0]))
            .st();
            r.ma = [
                ((i(8) * e(a[2]) + i(4) * e(a[1])) + i(0) * e(a[0])).st(),
                ((i(1) * e(a[0]) + i(9) * e(a[2])) + i(5) * e(a[1])).st(),
                ((i(2) * e(a[0]) + i(10) * e(a[2])) + i(6) * e(a[1])).st(),
            ];
            let (ml, ma) = (r.ml, r.ma);
            d = ((((e::<X>(ml[2]) * e(j[2]) + e::<X>(ml[1]) * e(j[1])) + e::<X>(j[0]) * e(ml[0]))
                + e::<X>(ma[2]) * e(a[2]))
                + e::<X>(ma[1]) * e(a[1]))
                + e::<X>(ma[0]) * e(a[0]);
        }
        let (ml, ma) = (r.ml, r.ma);
        for k in 0..3 {
            dv[k] = (e::<X>((e::<X>(r.lambda) * e(ml[k])).st()) + e(dv[k])).st();
        }
        for k in 0..3 {
            dw[k] = (e::<X>((e::<X>(r.lambda) * e(ma[k])).st()) + e(dw[k])).st();
        }
        // cfm = 0.
        let d = d + e(0.0);
        r.m = if d == e(0.0) { 1.0 } else { (e::<X>(1.0) / d).st() };
        r.b = (e::<X>(inv_h) * e(r.bias) - e(vrel)).st();
    }
    // Iteration pass.
    for _ in 0..c.solver_iterations {
        for n in 0..rows.len() {
            if let Some(n0) = rows[n].normal {
                let hi = abs_bits((e::<X>(rows[n0].lambda) * e(rows[n].mu)).st());
                rows[n].hi = hi;
                rows[n].lo = -hi;
            }
            let r = &mut rows[n];
            let (j, a) = (r.j, r.a);
            let jv = if r.car_is_b() {
                let jv = e::<X>(0.0) + ((e::<X>(j[2]) * e(dv[2]) + e::<X>(j[1]) * e(dv[1])) + e::<X>(dv[0]) * e(j[0]));
                ((jv + e::<X>(a[2]) * e(dw[2])) + e::<X>(a[1]) * e(dw[1])) + e::<X>(a[0]) * e(dw[0])
            } else {
                ((((e::<X>(dv[2]) * e(j[2]) + e::<X>(dv[1]) * e(j[1])) + e::<X>(dv[0]) * e(j[0])) + e::<X>(a[2]) * e(dw[2]))
                    + e::<X>(a[1]) * e(dw[1]))
                    + e::<X>(a[0]) * e(dw[0])
            };
            let x = (e::<X>(r.b) - jv) * e(r.m);
            let x = x + e(r.lambda);
            let capped = if le(x, e(r.hi)) { x } else { e(r.hi) };
            let clamped = if capped < e(r.lo) { e(r.lo) } else if le(x, e(r.hi)) { x } else { e(r.hi) };
            let delta = (clamped - e(r.lambda)).st();
            r.lambda = clamped.st();
            for k in 0..3 {
                dv[k] = (e::<X>((e::<X>(delta) * e(r.ml[k])).st()) + e(dv[k])).st();
            }
            for k in 0..3 {
                dw[k] = (e::<X>((e::<X>(delta) * e(r.ma[k])).st()) + e(dw[k])).st();
            }
        }
    }
    for r in &rows {
        match r.owner {
            RowOwner::Wheel(w) => c.wheels[w].parking_lambda[r.slot] = r.lambda,
            RowOwner::Body(j) => c.body_joints[j].lambda[r.slot] = r.lambda,
        }
    }
    (dv, dw, parking_rows, body_rows)
}

/// Spring and damping curves 0x6573e0 for compression c: (0.75 A(c), 0.7 B(c)).
fn curves<X: Ext>(c: f32) -> (f32, f32) {
    let x = e::<X>(c) * e(10.0);
    let index = trunc_units(x).clamp(0, 10) as usize;
    let frac = x - e(index as f32);
    let frac_stored = frac.st();
    let a0 = SPRING_CURVE[index];
    let t = clamp_x(frac, 0.0, 1.0);
    let a = ((e::<X>(SPRING_CURVE[index + 1]) - e(a0)) * t + e(a0)).st();
    // The damping weight is the register fraction; the stored copy only feeds the clamp tests.
    let b0 = DAMPING_CURVE[index];
    let t = if !(frac_stored >= 0.0) {
        e(0.0)
    } else if !(frac_stored <= 1.0) {
        e(1.0)
    } else {
        frac
    };
    let b = ((e::<X>(DAMPING_CURVE[index + 1]) - e(b0)) * t + e(b0)).st();
    ((e::<X>(0.75) * e(a)).st(), (e::<X>(0.7) * e(b)).st())
}

/// Polynomial asin 0x652c90 in 16-bit angle units (crate::rotation::asin_units, bit-exact at the game's 24-bit
/// precision).
fn asin_units(s: f32) -> i16 {
    crate::rotation::asin_units(s)
}

/// The car as a vehicle of the rigid-body world (VEH-1, tf_core::physics::vehicle): alone in its island
/// it runs [`CarSim::substep`] unchanged; in an island shared with props or other cars the world runs the
/// island step with these parts (force callback .. velocity integration, the cached static pair, the parking
/// rows before the pairs' rows, one PGS, v += dv and the position integration).
pub struct CarIsland<'a, X: Ext, W: CarWorld> {
    pub sim: &'a mut CarSim,
    pub world: &'a W,
    _x: std::marker::PhantomData<X>,
}

impl<'a, X: Ext, W: CarWorld> CarIsland<'a, X, W> {
    pub fn new(sim: &'a mut CarSim, world: &'a W) -> Self {
        Self { sim, world, _x: std::marker::PhantomData }
    }
}

impl<X: Ext, W: CarWorld> crate::physics::vehicle::VehicleHooks for CarIsland<'_, X, W> {
    fn state(&self) -> crate::physics::vehicle::VehicleState {
        self.sim.vehicle_state()
    }
    fn solo_step(&mut self, h: f32) {
        self.sim.substep::<X>(self.world, h);
    }
    fn set_parking_order(&mut self, wheels: &[usize]) {
        self.sim.car.parking_list = wheels.to_vec();
    }
    fn adopt(&mut self, matrix: &M4, com: V3, quat: [f32; 4]) {
        let c = &mut self.sim.car;
        c.root = *matrix;
        c.body.position = com;
        c.body.orientation = quat;
    }
    fn integrate(&mut self, h: f32) -> M4 {
        self.sim.stats.shared_island_substeps += 1;
        self.sim.substep_integrate::<X>(self.world, h)
    }
    fn static_build(&mut self) {
        self.sim.substep_static_build(self.world);
    }
    fn constraint_rows(&self, me: usize, wheels: &[usize], _bodies: &[crate::physics::Body], rows: &mut Vec<crate::physics::solver::Row>) {
        let c = &self.sim.car;
        for w in wheels.iter().map(|&i| &c.wheels[i]).filter(|w| w.parking) {
            crate::physics::vehicle::parking_rows(me, c.body.position, w.parking_point, w.parking_normal, w.parking_depth, w.parking_mu, w.parking_lambda, rows);
        }
    }
    fn static_rows(&self, me: usize, bodies: &[crate::physics::Body], rows: &mut Vec<crate::physics::solver::Row>) {
        crate::physics::vehicle::static_joint_rows(me, &self.sim.car.body_joints, bodies, rows);
    }
    fn store(&mut self, wheels: &[usize], constraint: &[crate::physics::solver::Row], statics: &[crate::physics::solver::Row]) {
        let c = &mut self.sim.car;
        let mut at = 0;
        for &i in wheels {
            let w = &mut c.wheels[i];
            if !w.parking {
                continue;
            }
            w.parking_lambda = [constraint[at].lambda, constraint[at + 1].lambda, constraint[at + 2].lambda];
            at += 3;
        }
        for (j, r) in c.body_joints.iter_mut().zip(statics.chunks(3)) {
            j.lambda = [r[0].lambda, r[1].lambda, r[2].lambda];
        }
        if !constraint.is_empty() {
            self.sim.stats.parking_locks += 1;
            self.sim.stats.parking_rows += constraint.len() as u32;
        }
        if !statics.is_empty() {
            self.sim.stats.body_contact_substeps += 1;
            self.sim.stats.body_rows += statics.len() as u32;
        }
    }
    fn finish(&mut self, dv: V3, dw: V3, h: f32) {
        self.sim.substep_finish::<X>(self.world, dv, dw, h);
    }
    fn contact_speeds(&mut self, speeds: &[f32]) {
        if self.world.contact_pass() {
            for &s in speeds {
                self.sim.contact_speeds.add(s);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hit_window_follows_the_contact_speed_sum() {
        // 0x42ac20: a step whose contact speeds sum above 75 starts 5 s with car+0x3d2 bit 0x20; the
        // body sweep clears the sum before the next step; only approaching speeds (s >= 0) count.
        let identity = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let mut sim = CarSim::new(Car::new::<F24>(setup(4).expect("setup"), identity), profile_for_slot(0));
        let dt = 1.0 / 60.0;
        for s in [20.0, 20.0, 20.0, -50.0] {
            sim.contact_speeds.add(s);
        }
        sim.hit_window_tail::<F24>(dt);
        assert_eq!(sim.car.flags & flags::HIT_WINDOW, 0, "60 is not above 75");
        sim.contact_speeds.add(20.0);
        assert_eq!(sim.contact_speeds.max, 20.0);
        sim.hit_window_tail::<F24>(dt);
        assert_ne!(sim.car.flags & flags::HIT_WINDOW, 0);
        sim.sweep_entity();
        let mut frames = 1;
        loop {
            sim.hit_window_tail::<F24>(dt);
            if sim.car.flags & flags::HIT_WINDOW == 0 {
                break;
            }
            frames += 1;
        }
        // 5 s of frames at 1/60 (the timer is decremented on the frame that sets it).
        assert!((300..=301).contains(&frames), "{frames}");
    }

    /// A car at the origin facing +z (rows r0 = +x, r2 = +z) with one front and one rear wheel.
    fn ai_car(v: V3, target: f32) -> CarSim {
        let mut sim = CarSim::new(Car::new::<F24>(setup(4).expect("setup"), [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]), profile_for_slot(0));
        let c = &mut sim.car;
        c.flags |= flags::ACTIVE;
        c.dt = 1.0 / 60.0;
        c.velocity = v;
        c.speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        c.forward_speed = v[2];
        c.abs_forward_speed = v[2].abs();
        c.speed_fraction = 0.0;
        c.ai_target_speed = target;
        c.airborne_raw = 0.0;
        sim
    }

    #[test]
    fn ai_path_worked_cases() {
        // A: goal = u x 56 toward an opponent 30 ahead / 10 right; at rest.
        let u = [0.3162278f32, 0.0, 0.9486833];
        let goal = [u[0] * 56.0, 0.0, u[2] * 56.0];
        let arrival = [goal[0] + u[0], 0.0, goal[2] + u[2]];
        let mut sim = ai_car([0.0; 3], 0.0);
        sim.input = InputBlock::ai_drive(goal, arrival, 90.0, 100.0);
        sim.ai_path::<FlatGround>(None);
        assert!((sim.car.steer_angle - 18.435).abs() < 1e-2, "{}", sim.car.steer_angle);
        assert!((sim.car.ai_target_speed - 11.174).abs() < 1e-2 && (sim.car.throttle - 1.0).abs() < 1e-6);
        assert!(sim.input.flags & input_flags::ACCELERATE != 0);
        for w in &sim.car.wheels {
            let want = if w.steer_factor >= 0.01 { 18.435 } else if w.setup.anchor[2] < 0.0 { -3.687 } else { 3.687 };
            assert!((w.steer - want).abs() < 1e-2, "{} {}", w.steer, want);
        }
        // A2: sliding 3 m/s right at 30 m/s: delta = 21.435, target 44.507 -> capped 40.225, T = 1.
        let mut sim = ai_car([3.0, 0.0, 30.0], 40.0);
        sim.input = InputBlock::ai_drive(goal, arrival, 90.0, 100.0);
        sim.ai_path::<FlatGround>(None);
        assert!((sim.car.steer_angle - 21.435).abs() < 1e-2, "{}", sim.car.steer_angle);
        assert!((sim.car.ai_target_speed - 40.225).abs() < 1e-2 && (sim.car.throttle - 1.0).abs() < 1e-6);
        // B: goal behind-left: theta -60, reverse target -0.745 -> handbrake this frame.
        let mut sim = ai_car([0.0; 3], 0.0);
        let g = [-5.0f32, 0.0, -20.0];
        let n = (25.0f32 + 400.0).sqrt();
        sim.input = InputBlock::ai_drive(g, [g[0] - 5.0 / n, 0.0, g[2] - 20.0 / n], 90.0, 100.0);
        sim.ai_path::<FlatGround>(None);
        assert!((sim.car.steer_angle + 60.0).abs() < 1e-3, "{}", sim.car.steer_angle);
        assert!((sim.car.ai_target_speed + 0.745).abs() < 1e-2, "{}", sim.car.ai_target_speed);
        assert!(sim.input.flags & input_flags::HANDBRAKE != 0);
        // C: arrival (overshoot 0) 3 ahead at 2 m/s: arrived, target 1.667, throttle -0.067, brake.
        let mut sim = ai_car([0.0, 0.0, 2.0], 2.0);
        sim.input = InputBlock::ai_drive([0.0, 0.0, 3.0], [0.0, 0.0, 4.0], 90.0, 100.0);
        sim.ai_path::<FlatGround>(None);
        assert!(sim.input.ai_flags & 4 != 0);
        assert!((sim.car.ai_target_speed - 1.6667).abs() < 1e-3 && (sim.car.throttle + 0.0667).abs() < 1e-3, "{} {}", sim.car.ai_target_speed, sim.car.throttle);
        assert!(sim.input.flags & input_flags::BRAKE != 0);
    }

    #[test]
    fn nitro_meter_rules() {
        let mut m = NitroMeter::default();
        assert_eq!(m.held, 1.0);
        // 10 s of held boost: u = 5 -> empty; the 5 s cooldown keeps it at 0.
        m.vehicle(5.0, 5.0);
        assert_eq!(m.held, 0.0);
        m.vehicle(0.0, 5.0);
        assert_eq!(m.held, 0.0);
        // Refill at 0.5 u/s = 0.1 of the bar per second: u = 4 after 2 s.
        m.vehicle(4.0, 0.0);
        assert!((m.held - 0.2).abs() < 1e-6);
        // Nothing used, no cooldown: unchanged.
        m.vehicle(0.0, 0.0);
        assert!((m.held - 0.2).abs() < 1e-6);
        // Transform round trip: u = 5 (1 - H).
        assert!((m.seed_used() - 4.0).abs() < 1e-5);
        // On foot: 0.05 per second, 16 s from 0.2 to full.
        for _ in 0..160 {
            m.on_foot(0.1);
        }
        assert!((m.held - 1.0).abs() < 1e-4, "{}", m.held);
        m.on_foot(0.1);
        assert_eq!(m.held, 1.0);
    }

    #[test]
    fn setup_and_profile_tables() {
        for t in [4, 26, 27, 28, 29, 30, 34, 35, 36, 37, 39, 41, 46, 47, 48, 51] {
            let s = setup(t).unwrap();
            assert_eq!(s.native_type, t);
            assert!(!s.wheels.is_empty() && s.mass > 0.0 && s.wheels.iter().any(|w| w.driven));
        }
        assert!(setup(33).is_none(), "air forms have no ground setup");
        assert_eq!(profile_for_slot(1), PROFILE_DEFAULT);
        assert_eq!(profile_for_slot(26), PROFILE_OPTIMUS);
        assert_eq!(PROFILE_FORKLIFT.assist_torque, 30.0);
        // Rear steer factors are negated at registration (-0.0 for unsteered rear wheels).
        let w = Wheel::new(BUMBLEBEECAR_WHEELS[0]);
        assert_eq!(w.steer_factor.to_bits(), (-0.0f32).to_bits());
    }

    #[test]
    fn f24_keeps_the_extended_exponent_range() {
        let tiny = F24::of(1e-38) * F24::of(0.25);
        assert_eq!((tiny / F24::of(0.25)).st().to_bits(), 1e-38f32.to_bits());
        assert_ne!(((1e-38f32 * 0.25) / 0.25).to_bits(), 1e-38f32.to_bits(), "plain f32 denormalises");
        assert!(is_24bit::<F24>() && is_24bit::<f32>() && !is_24bit::<f64>());
        assert_eq!((F24::of(1.0) + F24::of(f32::EPSILON / 2.0)).st(), 1.0);
    }

    #[test]
    fn producer_maps_the_actor_mask() {
        let car = Car::new::<F24>(setup(26).unwrap(), identity());
        let mut sim = CarSim::new(car, PROFILE_DEFAULT);
        for (mask, flags) in [(0x00, 1), (0x40, 3), (0x80, 5), (0xc0, 9), (0x01, 9), (0x44, 0x13)] {
            sim.produce_input(&Controls::from_mask(mask, 0.0));
            assert_eq!(sim.input.flags, flags, "mask {mask:#x}");
        }
        sim.produce_input(&Controls::from_mask(0, 0.04));
        assert_eq!(sim.input.steer, 0.0, "analogue dead zone 0.05");
    }

    /// Cold start on flat ground (analytic host ray, no oracle parity claimed) from the oracle's
    /// BumbleBee init height (spawn 1.0 + box half height 0.5): the car drops, parks on its
    /// contact joints, settles near the native rest height, and full throttle follows the native
    /// acceleration curve. (Spawned with the wheels already touching, the parking joints hold the
    /// car at the contact height instead, as natively: the timer is live from the first frame.)
    #[test]
    fn bumblebee_settles_and_accelerates_on_flat_ground() {
        let mut root = identity();
        root[13] = 1.5;
        let mut sim = CarSim::new(Car::new::<F24>(setup(26).unwrap(), root), profile_for_slot(1));
        let mut g = Globals::default();
        let world = FlatGround::default();
        let idle = Controls::default();
        for _ in 0..180 {
            sim.frame::<F24>(&mut g, &world, &idle, 1.0 / 60.0);
        }
        assert!((sim.car.root[13] - 0.9637).abs() < 0.01, "rest height {}", sim.car.root[13]);
        assert!(sim.stats.parking_locks > 100 && sim.car.wheels.iter().all(|w| w.parking));
        // The normal rows carry the weight the springs do not (lambda >= 0).
        assert!(sim.car.wheels.iter().all(|w| w.parking_lambda[0] >= 0.0));
        let go = Controls { accelerate: true, ..Controls::default() };
        for _ in 0..61 {
            sim.frame::<F24>(&mut g, &world, &go, 1.0 / 60.0);
        }
        // Native vf at the same frame (suite BumbleBee/full_throttle frame 241, after the
        // 180-frame settle): 18.132 m/s.
        assert!((sim.car.forward_speed - 18.132).abs() < 0.01, "vf {}", sim.car.forward_speed);
        assert_eq!(sim.stats.unsupported_body_contacts, 0);
    }

    /// Contact joint pieces (parking-constraint.md sections 1, 3.2, 5) and the host inputs.
    #[test]
    fn parking_joint_constants_and_plane_space() {
        assert_eq!(contact_depth::<F24>(0.0), 0.0);
        assert_eq!(contact_depth::<F24>(0.015).to_bits(), (0.015f32 - CONTACT_SLOP).to_bits());
        assert_eq!(contact_depth::<F24>(1.0), CONTACT_SLOP);
        let (t1, t2) = plane_space::<F24>([0.0, 1.0, 0.0]);
        assert_eq!(t1.map(f32::to_bits), [(-1.0f32).to_bits(), 0, 0]);
        assert_eq!(t2.map(f32::to_bits), [(-0.0f32).to_bits(), (-0.0f32).to_bits(), 1.0f32.to_bits()]);
        let (p, q) = plane_space::<f64>([0.0, 0.0, 1.0]);
        assert_eq!((p, q), ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]));
        assert_eq!(GAME_GRAVITY, -14.715f32);
        assert_eq!((DEFAULT_GRAVITY.to_bits(), DEFAULT_SOLVER_ITERATIONS, GAME_SOLVER_ITERATIONS), (0xc11c_cccd, 5, 4));
        assert_eq!(FlatGround::default().solver_iterations(), DEFAULT_SOLVER_ITERATIONS);
    }

    /// The accumulated impulses persist while the joint is disabled (no rows, no change) and
    /// warm-start the next solve; the iteration count comes from the host world.
    #[test]
    fn parking_impulses_persist_and_iterations_come_from_the_world() {
        struct Game(FlatGround);
        impl CarWorld for Game {
            fn wheel_ray(&self, o: V3, d: V3, l: f32) -> Option<WheelHit> {
                self.0.wheel_ray(o, d, l)
            }
            fn gravity(&self) -> f32 {
                GAME_GRAVITY
            }
            fn solver_iterations(&self) -> u32 {
                GAME_SOLVER_ITERATIONS
            }
            fn box_penetrates(&self, c: &[V3; 8]) -> bool {
                self.0.box_penetrates(c)
            }
        }
        let mut root = identity();
        root[13] = 1.5;
        let mut sim = CarSim::new(Car::new::<F24>(setup(26).unwrap(), root), profile_for_slot(1));
        let mut g = Globals::default();
        let world = Game(FlatGround::default());
        for _ in 0..120 {
            sim.frame::<F24>(&mut g, &world, &Controls::default(), 1.0 / 60.0);
        }
        assert_eq!((sim.car.solver_iterations, sim.car.gravity), (4, GAME_GRAVITY));
        let lambda: Vec<[f32; 3]> = sim.car.wheels.iter().map(|w| w.parking_lambda).collect();
        assert!(lambda.iter().any(|l| l[0] > 0.0));
        // Disable every joint: the solve adds nothing and keeps the impulses.
        for w in &mut sim.car.wheels {
            w.parking = false;
        }
        sim.car.callback_enabled = false;
        let rows = sim.stats.parking_rows;
        sim.substep::<F24>(&world, 1.0 / 60.0);
        assert_eq!(sim.stats.parking_rows, rows);
        assert_eq!(sim.car.wheels.iter().map(|w| w.parking_lambda).collect::<Vec<_>>(), lambda);
    }

    /// AUD-8: with static geometry the wheels' agent rays report the hit triangle's terrain class (surface record
    /// +0x14) as the wheel material, which picks the skid loop.
    #[test]
    fn agent_rays_report_the_terrain_class() {
        use crate::physics::{Tri, TriangleSoup};
        struct Level(TriangleSoup);
        impl CarWorld for Level {
            fn wheel_ray(&self, _: V3, _: V3, _: f32) -> Option<WheelHit> {
                None
            }
            fn gravity(&self) -> f32 {
                GAME_GRAVITY
            }
            fn solver_iterations(&self) -> u32 {
                GAME_SOLVER_ITERATIONS
            }
            fn box_penetrates(&self, _: &[V3; 8]) -> bool {
                false
            }
            fn static_geometry(&self) -> Option<&dyn crate::physics::StaticGeometry> {
                Some(&self.0)
            }
        }
        let e = 400.0;
        let (a, b, c, d) = ([-e, 0.0, -e], [-e, 0.0, e], [e, 0.0, e], [e, 0.0, -e]);
        // Sand (class 3), front side up.
        let world = Level(TriangleSoup { tris: vec![Tri::new([a, b, c], 4).with_class(3), Tri::new([a, c, d], 1).with_class(3)], ..Default::default() });
        let mut root = identity();
        root[13] = 1.5;
        let mut sim = CarSim::new(Car::new::<F24>(setup(26).unwrap(), root), profile_for_slot(1));
        let mut g = Globals::default();
        for _ in 0..60 {
            sim.frame::<F24>(&mut g, &world, &Controls::default(), 1.0 / 60.0);
        }
        assert!(sim.car.wheels.iter().all(|w| w.material == 3), "{:?}", sim.car.wheels.iter().map(|w| w.material).collect::<Vec<_>>());
    }

    #[test]
    fn nitro_boosts_for_ten_seconds_then_cools_down() {
        let mut sim = CarSim::new(Car::new::<F24>(setup(26).unwrap(), identity()), PROFILE_DEFAULT);
        let mut g = Globals::default();
        let boost = Controls { accelerate: true, boost: true, ..Controls::default() };
        sim.produce_input(&boost);
        let mut boosted = 0;
        for _ in 0..720 {
            sim.nitro::<F24>(&mut g, 1.0 / 60.0);
            boosted += usize::from(sim.car.engine_multiplier == 1.3f32);
            sim.produce_input(&boost);
        }
        assert_eq!(boosted, 600, "fuel rises at a net 0.5/s while held: 10 s");
        assert!(g.nitro_latch && sim.nitro.cooldown > 0.0);
    }

    /// BumbleBee on the oracle floor in the game world, settled, at full throttle into a wall
    /// z = 14.5 facing -z (the contact suite's wall_square_20): the body joints stop the box at the
    /// wall (the box front stays within the slop + correction of the plane), friction 0.25.
    #[test]
    fn body_contacts_stop_the_car_at_a_wall() {
        let wall = |a: V3, b: V3, c: V3| ([a, b, c], 0u8);
        let (a, b, c, d) = ([-30.0, -1.0, 14.5], [30.0, -1.0, 14.5], [30.0, 10.0, 14.5], [-30.0, 10.0, 14.5]);
        // Front = cross(v1 - v0, v2 - v1) pointing -z.
        let world = LevelGround::oracle(&[wall(a, c, b), wall(a, d, c)], [4, 1]).game_world();
        let s = setup(26).unwrap();
        let mut spawn = identity();
        spawn[13] = 1.0;
        let mut sim = CarSim::new(Car::new::<F24>(s, Car::spawn_matrix::<F24>(s, spawn)), profile_for_slot(1));
        let mut g = Globals::default();
        for _ in 0..180 {
            sim.frame::<F24>(&mut g, &world, &Controls::default(), 1.0 / 60.0);
        }
        assert!(sim.car.body_joints.is_empty(), "no body contact while parked on the floor");
        let go = Controls { accelerate: true, ..Controls::default() };
        let mut max_front = f32::MIN;
        for _ in 0..240 {
            sim.frame::<F24>(&mut g, &world, &go, 1.0 / 60.0);
            for p in sim.car.box_corners() {
                max_front = max_front.max(p[2]);
            }
        }
        assert!(sim.stats.body_contact_substeps > 100, "{:?}", sim.stats);
        assert!(max_front < 14.5 + 0.35, "box front reached {max_front}");
        assert!(sim.car.body.velocity[2].abs() < 1.0, "still pushing against the wall: {:?}", sim.car.body.velocity);
        assert_eq!(sim.stats.unsupported_body_contacts, 0);
        assert_eq!(sim.stats.narrow_open_paths, 0);
        assert!(sim.car.body_joints.iter().all(|j| j.mu == CAR_FRICTION));
    }

    /// A BumbleBee dropped on its roof (contact suite roof_drop_slide): roof material 2.0, so the
    /// pair friction is the floor's 0.5; after more than 0x200 ticks at rest upside down the
    /// upright reset puts it back on its wheels.
    #[test]
    fn upside_down_car_slides_on_its_roof_then_resets_upright() {
        let world = LevelGround::oracle(&[], [4, 1]).game_world();
        let s = setup(26).unwrap();
        let spawn = [-1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.5, 0.0, 1.0];
        let mut sim = CarSim::new(Car::new::<F24>(s, Car::spawn_matrix::<F24>(s, spawn)), profile_for_slot(1));
        sim.car.body.velocity = [6.0, 0.0, 0.0];
        let mut g = Globals::default();
        let mut roof_mu = None;
        for _ in 0..420 {
            sim.frame::<F24>(&mut g, &world, &Controls::default(), 1.0 / 60.0);
            if roof_mu.is_none() {
                roof_mu = sim.car.body_joints.first().map(|j| j.mu);
            }
        }
        assert_eq!(roof_mu, Some(0.5));
        assert_eq!(sim.stats.upright_resets, 1);
        assert!(sim.car.root[5] > 0.99, "upright after the reset: up.y {}", sim.car.root[5]);
        assert_eq!(sim.car.material_friction, CAR_FRICTION);
        // [EMU] native root height at frame 420 of roof_drop_slide: 1.0495528.
        assert!((sim.car.root[13] - 1.049_552_8).abs() < 1e-6, "root y {}", sim.car.root[13]);
    }

    /// Optimus' body is a shape list: the cab box above the main box adds to the cache box.
    #[test]
    fn compound_bodies_from_the_builders() {
        assert_eq!(compound_boxes(29).len(), 1);
        assert_eq!(compound_boxes(51)[0].0[14], 1.0);
        assert!(compound_boxes(26).is_empty());
        let world = LevelGround::oracle(&[], [4, 1]).game_world();
        let s = setup(29).unwrap();
        let mut spawn = identity();
        spawn[13] = 1.2;
        let mut sim = CarSim::new(Car::new::<F24>(s, Car::spawn_matrix::<F24>(s, spawn)), profile_for_slot(0));
        sim.frame::<F24>(&mut Globals::default(), &world, &Controls::default(), 1.0 / 60.0);
        // [EMU] native-vehicle-suite-gameworld.json Optimus frame 1: cache hi.y 6.2 (main box top
        // 2.7 + cab 1.5, + 2 margin).
        let cache = sim.car.triangle_cache.as_ref().unwrap();
        assert_eq!(cache.hi[1], 6.2);
        assert_eq!(cache.lo[1], -0.79999995);
    }
}
