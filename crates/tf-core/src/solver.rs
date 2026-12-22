//! Native character collision solver (research/notes/character-solver.md), ported from the
//! prose specification: capsule core against static triangles, GJK distance with the
//! native simplex region order (spec 4.2), conservative-advancement sweep (4.1), the
//! six-iteration response loop in modes 0/1/2 (5), step-down (6), face depenetration (9)
//! and the per-solve flow (3), plus the caller wrapper around it (outer gravity,
//! inverse-dt conversion, X/Z restore).
//!
//! Precision. Every native `store` rounds to f32 here as well. Intermediates are generic over
//! [`Ext`]: `f64` models x87 extended precision (control word 0x37f/0x27f; f64 has 53 instead
//! of 64 mantissa bits, so rare last-bit differences are possible: the native suite shows five
//! losing casts on a diagonal floor edge whose direction comes out x/z-mirrored in the last bit
//! because of exactly this double rounding; no controller state is affected), `f32` models the
//! 24-bit precision control (0x7f; exponent range is not extended in this model).
//!
//! Clarifications of the prose spec, from a static read of the routines (no emulation):
//! - triangle support 0x630900 compares vertex 1's dot unrounded against vertex 0's stored dot
//!   (see [`triangle_support`]); this decides exact ties and is visible in the trajectories;
//! - the 3->4 simplex step 0x640640 stores every side dot (s, P.w, Q.w, ...) before the
//!   region tests and the face division;
//! - the 2->3 step 0x640210 sums the edge dots M0.w / M1.w in y, z, x order.
//!
//! Host. [`StaticWorld`] is a laboratory host replicating the oracle host of the native
//! suite: the query returns every triangle whose AABB overlaps the box (inclusive), and the
//! collection order is the REVERSE of the world list (the oracle pushes each match at the
//! list head). With kd meshes the character solver's query is the static world's triangle query
//! 0x6356f0: the meshes in the static AABB tree's shape order, every node at the one collection's head
//! (COLL-2 [EMU]: research/notes/native_static_query_oracle.py, 863/863). The static sphere sweep
//! (tf_core::sweep::static_sweep) walks the same tree order per shape ([`StaticWorld::sweep_lists`],
//! crate::static_tree, CAM-2 static sweep [EMU]).
//!
//! Depenetration and the stuck test (spec 9, 9a) run the engine's own capsule/triangle contact
//! generator 0x639d60 (face axis, then the three core/edge axes from the cached edge, the 1 cm
//! entry test, the internal-edge fix, segment clipping or one fallback point). It runs on the
//! solver's thread at the solver's precision (no control-word change anywhere in the physics
//! library): under the 24-bit model ([`Ext::EXTENDED`] false) the rigid-body engine's verified
//! `physics::narrow::capsule::tri_capsule` is called directly; under the extended model the
//! same routine is transcribed here with the native store points ([`capsule_triangle`]).
//!
//! Dynamic candidates (spec 3 step 7, 4, 5 steps 7 / 11): other characters' capsules and rigid bodies (prop boxes,
//! compound children) cast before the static collection (`DynamicShape`, `step_controller_dynamic`), 2026-12-01.
//! Body hits are reported to the host (`Log::body_contacts`, the per-hit callback 0x623930 -> 0x416940 at response
//! step 9, and `Log::step_down_press`, the step-down callback 0x4168b0), which pushes the bodies (COLL-1,
//! character-solver.md "COLL-1 push callback"). A character hit pushes nobody (0x416940 only calls the damage
//! pair). Natively no depenetration or stuck test runs against dynamic shapes (only the static list).
use crate::mover::{Controller, Profile};
use crate::static_tree::{LocalMatrix, StaticTree};
use glam::{Vec3, Vec4};
use std::marker::PhantomData;
use std::ops::{Add, Div, Mul, Neg, Sub};

/// Response-loop minimum displacement and fraction threshold (float32 9.99999974e-5).
pub const EPSILON_MOVE: f32 = f32::from_bits(0x38d1_b717);
/// Cast success band on squared distance (0x6828c0).
pub const EPSILON_SUCCESS: f32 = f32::from_bits(0x38d1_b717);
/// 0.001 constants (0x6808fc and the GJK/advancement thresholds).
pub const MILLI: f32 = f32::from_bits(0x3a83_126f);
/// Step-down blocked threshold (0x6a9f44).
pub const NEGATIVE_MILLI: f32 = f32::from_bits(0xba83_126f);
/// GJK 2/3-point progress threshold (0x68e424).
pub const GJK_PROGRESS: f32 = f32::from_bits(0xb8d1_b717);
/// GJK relative convergence factor (0x6f34a0).
pub const GJK_RELATIVE: f32 = f32::from_bits(0x3586_37be);
/// Rising-bit step-down gate (0x3c23d70a).
pub const RISING_GATE: f32 = f32::from_bits(0x3c23_d70a);
/// Broadphase pad added to the margin.
pub const QUERY_PAD: f32 = 0.01;
/// Surface word bits that bypass the walkable gate.
pub const SURFACE_WALKABLE_BITS: u16 = 0x1004;
/// Safety bound for the native (uncapped) advancement loop; reaching it is reported.
pub const ADVANCEMENT_CAP: u32 = 10_000;
/// Contact generator: minimum squared penetration (0x6828c0) and degenerate squared lengths.
pub const CONTACT_MIN_SQ: f32 = f32::from_bits(0x38d1_b717);
/// Internal-edge check threshold on (face normal . axis) (0x686c40, 0.01).
pub const EDGE_FIX_DOT: f32 = f32::from_bits(0x3c23_d70a);
/// Capsule shape flags (ctor 0x629840): bit 0x10 would skip the internal-edge fix.
pub const CAPSULE_FLAGS: u8 = 0x07;

/// Native flag bits at controller+0x7c.
pub mod flags {
    pub const LAUNCH_MOTION: u32 = 0x1;
    pub const STEP_DOWN_DISABLED: u32 = 0x2;
    pub const CONTACT: u32 = 0x4;
    pub const SUPPORT: u32 = 0x8;
    pub const PREVIOUS_CONTACT: u32 = 0x10;
}

/// Intermediate (FPU register) arithmetic. `of` loads a stored float, `st` stores one.
pub trait Ext:
    Copy
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
{
    /// True when intermediates are wider than a stored float (x87 precision control 0x37f/0x27f);
    /// false for the 24-bit model, where every register result already equals a stored f32.
    const EXTENDED: bool = false;
    fn of(v: f32) -> Self;
    fn st(self) -> f32;
    fn root(self) -> Self;
}

impl Ext for f64 {
    const EXTENDED: bool = true;
    fn of(v: f32) -> Self {
        f64::from(v)
    }
    fn st(self) -> f32 {
        self as f32
    }
    fn root(self) -> Self {
        self.sqrt()
    }
}

impl Ext for f32 {
    fn of(v: f32) -> Self {
        v
    }
    fn st(self) -> f32 {
        self
    }
    fn root(self) -> Self {
        self.sqrt()
    }
}

#[inline]
fn x<X: Ext>(v: f32) -> X {
    X::of(v)
}

const XYZ: [usize; 3] = [0, 1, 2];
const XZY: [usize; 3] = [0, 2, 1];
const YXZ: [usize; 3] = [1, 0, 2];
const YZX: [usize; 3] = [1, 2, 0];
const ZYX: [usize; 3] = [2, 1, 0];
const ZXY: [usize; 3] = [2, 0, 1];

/// (a[o0]*b[o0] + a[o1]*b[o1]) + a[o2]*b[o2], unrounded.
#[inline]
fn dot<X: Ext>(a: Vec3, b: Vec3, o: [usize; 3]) -> X {
    (x::<X>(a[o[0]]) * x(b[o[0]]) + x::<X>(a[o[1]]) * x(b[o[1]])) + x::<X>(a[o[2]]) * x(b[o[2]])
}

#[inline]
fn len2<X: Ext>(a: Vec3, o: [usize; 3]) -> X {
    dot(a, a, o)
}

#[inline]
fn sub<X: Ext>(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        (x::<X>(a.x) - x(b.x)).st(),
        (x::<X>(a.y) - x(b.y)).st(),
        (x::<X>(a.z) - x(b.z)).st(),
    )
}

#[inline]
fn add<X: Ext>(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        (x::<X>(a.x) + x(b.x)).st(),
        (x::<X>(a.y) + x(b.y)).st(),
        (x::<X>(a.z) + x(b.z)).st(),
    )
}

#[inline]
fn scale<X: Ext>(a: Vec3, s: X) -> Vec3 {
    Vec3::new((x::<X>(a.x) * s).st(), (x::<X>(a.y) * s).st(), (x::<X>(a.z) * s).st())
}

/// a x b; products in registers, each component stored (0x6124f0).
#[inline]
fn cross<X: Ext>(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        (x::<X>(a.y) * x(b.z) - x::<X>(a.z) * x(b.y)).st(),
        (x::<X>(a.z) * x(b.x) - x::<X>(a.x) * x(b.z)).st(),
        (x::<X>(a.x) * x(b.y) - x::<X>(a.y) * x(b.x)).st(),
    )
}

/// Native square root helper 0x61d7f0: 0 for non-positive input.
#[inline]
fn root<X: Ext>(v: X) -> X {
    if v > x(0.0) { v.root() } else { x(0.0) }
}

/// normalise 0x612700: l = sqrt(store(|v|^2)), inverse 0 for l = 0, components stored.
pub fn normalise<X: Ext>(v: Vec3) -> Vec3 {
    let l = root::<X>(x(len2::<X>(v, XYZ).st()));
    let inverse = if l > x(0.0) { x::<X>(1.0) / l } else { x(0.0) };
    scale(v, inverse)
}

/// One static triangle node; `surface` is the surface record's word +0x18 when a record exists.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Triangle {
    pub vertices: [Vec3; 3],
    pub surface: Option<u16>,
}

/// Inclusive AABB overlap of a triangle and a box.
fn overlaps(t: &Triangle, minimum: Vec3, maximum: Vec3) -> bool {
    (0..3).all(|k| {
        let lo = t.vertices.iter().map(|v| v[k]).fold(f32::INFINITY, f32::min);
        let hi = t.vertices.iter().map(|v| v[k]).fold(f32::NEG_INFINITY, f32::max);
        lo <= maximum[k] && hi >= minimum[k]
    })
}

/// The character query mask [Observed live, The Suburbs, BumbleBee, batch 95]: the solver (0x624b79) ORs the
/// global 0x2bf2a94 (0xff7f between queries) with word +0x1a of `[[[C+0xc]+0xc]+0xc]` (the capsule shape's
/// material), which reads 0, so the mask is 0xff7f. Quads with word 0x80 (the level-edge walls) are therefore
/// solid for characters: live, BumbleBee's list held quads 9632 / 9633 (word 0x80) and he stopped 1.65 m (his
/// radius) short of them on open grass. Words 0x40 / 0x08 / 0x04 / 0x01 are skipped. (An earlier read of the
/// shape's own word +0x1a, 0xcdcd, was one link short.)
pub const CHARACTER_QUERY_MASK: u16 = 0xff7f;

/// One kind-5 static mesh of a level (tf_formats::nu20::kd_terrain) in a [`StaticWorld`]: its
/// triangles sit in the world's list from `first[quad]` on (one, or two for a true quad).
#[derive(Clone, Debug, PartialEq)]
pub struct KdHost {
    pub terrain: std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>,
    pub first: Vec<u32>,
    /// The mesh's local matrix (vtable +4 0x629e20): queries move the box to local space (0x62a890) and the
    /// hosted triangles are the emitted ones through the matrix (0x611d70).
    pub matrix: Option<LocalMatrix>,
}

/// One static mesh to host: its kd terrain and an optional local matrix ([`StaticWorld::from_kd_placed`]).
#[derive(Clone, Debug, PartialEq)]
pub struct KdMesh {
    pub terrain: std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>,
    pub matrix: Option<LocalMatrix>,
}

/// The level loader's static-shape insert order (0x620945-0x620a1f): it counts down, so the last collected mesh
/// is inserted first [Observed static read; the shape array in primitive order is INFERRED].
pub fn loader_insert_order(meshes: usize) -> Vec<usize> {
    (0..meshes).rev().collect()
}

/// Static-triangle host (see module docs for the query order contract): the laboratory list, or
/// a level's kind-5 meshes queried through their kd trees ([`StaticWorld::from_kd`]).
#[derive(Clone, Debug, PartialEq)]
pub struct StaticWorld {
    pub triangles: Vec<Triangle>,
    /// Static body +0x1e bit0 (set by the native static-body constructor).
    pub static_body: bool,
    /// Per-triangle node byte +0x14 (bit i: edge v_i -> v_(i+1) is internal, used by the
    /// internal-edge fix of the contact generator). Empty or short = 0 (the oracle host).
    pub internal_edges: Vec<u8>,
    /// Per-triangle node owner word +0x18 (low 5 bits pick the contact generator's edge-cache
    /// slot). Empty or short = 0 (the oracle host).
    pub owner_words: Vec<u32>,
    /// Kind-5 level meshes; when present the query walks their kd trees instead of the list.
    pub kd: Vec<KdHost>,
    /// Query mask for the kd meshes' surface words (0x2bf2a94 during the query).
    pub query_mask: u16,
    /// Lookup grid over `triangles` for a host's plain list (no kd meshes) [host]; None = scan them all.
    pub grid: Option<std::sync::Arc<crate::grid::Grid>>,
    /// Terrain class (surface record +0x14) per triangle; empty = unknown (lab).
    pub classes: Vec<u8>,
    /// The kd meshes are hosted in a z-mirrored frame (the testbed's lab frame): the query box is
    /// mirrored back to native before the traversal ([`StaticWorld::from_kd_mirrored_z`]).
    pub mirror_z: bool,
    /// Triangles `0..kd_triangles` belong to the kd meshes; any after them are extra list triangles
    /// (the lab's body spheres), tested one by one and listed before the meshes' [LAB].
    pub kd_triangles: usize,
    /// The static world's AABB tree over the kd meshes (native frame), built in the loader's insert order.
    pub tree: StaticTree,
}

impl StaticWorld {
    pub fn new(triangles: Vec<Triangle>) -> Self {
        Self {
            triangles,
            static_body: true,
            internal_edges: Vec::new(),
            owner_words: Vec::new(),
            kd: Vec::new(),
            grid: None,
            query_mask: 0,
            classes: Vec::new(),
            mirror_z: false,
            kd_triangles: 0,
            tree: StaticTree::default(),
        }
    }

    /// [`StaticWorld::from_kd`] in a z-mirrored frame (the testbed's lab frame, native = (x, y, -z)):
    /// every vertex mirrored and the order turned to (v0, v2, v1) so the fronts (one-sided
    /// depenetration) still face out; the internal-edge bits follow their edges (bit 0 <-> bit 2).
    /// The query order is the native one. [LAB: exact-t ties between vertices of one triangle can
    /// resolve differently from the native frame, since the support visits the vertices in the turned
    /// order.]
    pub fn from_kd_mirrored_z(terrains: Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>>, query_mask: u16) -> Self {
        let mut w = Self::from_kd(terrains, query_mask);
        let m = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
        for t in &mut w.triangles {
            let [a, b, c] = t.vertices;
            t.vertices = [m(a), m(c), m(b)];
        }
        for bits in &mut w.internal_edges {
            let b = *bits;
            *bits = (b & !0b111) | ((b & 1) << 2) | (b & 2) | ((b >> 2) & 1);
        }
        w.mirror_z = true;
        w
    }

    /// A level's static world from its kind-5 static meshes (primitive order, no local matrices), in native
    /// coordinates, inserted into the static AABB tree in the loader's count-down order ([`loader_insert_order`]).
    /// Every triangle carries its node words (edge bits +0x14, owner +0x18) and its surface word / class.
    pub fn from_kd(terrains: Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>>, query_mask: u16) -> Self {
        let insert = loader_insert_order(terrains.len());
        Self::from_kd_placed(terrains.into_iter().map(|terrain| KdMesh { terrain, matrix: None }).collect(), &insert, query_mask)
    }

    /// [`StaticWorld::from_kd`] with local matrices and an explicit tree insert order (`insert` = mesh indices in
    /// 0x636310 call order). A matrix mesh hosts its emitted triangles through the matrix (0x611d70) and enters the
    /// tree with its transformed box (0x62ac00).
    pub fn from_kd_placed(meshes: Vec<KdMesh>, insert: &[usize], query_mask: u16) -> Self {
        let mut w = Self::new(Vec::new());
        w.query_mask = query_mask;
        let mut boxes = Vec::with_capacity(meshes.len());
        for KdMesh { terrain, matrix } in meshes {
            boxes.push(crate::static_tree::mesh_box(&terrain, matrix.as_ref()));
            let mut first = Vec::with_capacity(terrain.quads.len());
            for q in 0..terrain.quads.len() as u32 {
                first.push(w.triangles.len() as u32);
                for t in terrain.triangles(q) {
                    let vertices = match &matrix {
                        Some(m) => t.vertices.map(|p| Vec3::from_array(m.point(p))),
                        None => t.vertices.map(Vec3::from_array),
                    };
                    w.triangles.push(Triangle { vertices, surface: t.surface.map(|s| s.mask) });
                    w.internal_edges.push(t.edge_bits);
                    w.owner_words.push(t.owner);
                    w.classes.push(t.surface.map_or(0, |s| s.class));
                }
            }
            w.kd.push(KdHost { terrain, first, matrix });
        }
        w.tree = StaticTree::build(&boxes, insert);
        w.kd_triangles = w.triangles.len();
        w
    }

    /// The kd box in native coordinates for a box in the hosted frame (z mirrored back for a mirrored host).
    fn native_box(&self, minimum: Vec3, maximum: Vec3) -> (Vec3, Vec3) {
        if self.mirror_z {
            (Vec3::new(minimum.x, minimum.y, -maximum.z), Vec3::new(maximum.x, maximum.y, -minimum.z))
        } else {
            (minimum, maximum)
        }
    }

    /// Mesh `mesh`'s triangles for a native-frame box, in emission order: the kd traversal 0x62a550 (box moved to
    /// local space first for a matrix mesh, 0x62a890), per quad (v2, v1, v0) and for a true quad (v0, v3, v2).
    fn mesh_emitted(&self, mesh: usize, minimum: Vec3, maximum: Vec3, mask: u16, out: &mut Vec<usize>) {
        let h = &self.kd[mesh];
        let (minimum, maximum) = match &h.matrix {
            Some(m) => m.box_to_local(minimum, maximum),
            None => (minimum, maximum),
        };
        for q in h.terrain.query(minimum.to_array(), maximum.to_array(), mask) {
            let first = h.first[q as usize] as usize;
            out.push(first);
            let quad = h.terrain.quads[q as usize];
            if quad.v[2] != quad.v[3] {
                out.push(first + 1);
            }
        }
    }

    /// The static sphere sweep's shapes for a box in the hosted frame, in sweep order, each with its triangles in
    /// test order (camera.md "CAM-2 static sweep gather and ties"): first the lab's extra triangles (mesh None,
    /// reversed) when there are any [LAB], then the kd meshes the static AABB tree walk overlaps (0x6355e0, linked at
    /// the head, so reverse visit order), each with its kd gather reversed (0x629c80 head insertion). A world without
    /// kd meshes is one list shape (overlapping triangles, last-listed first).
    pub fn sweep_lists(&self, minimum: Vec3, maximum: Vec3, mask: u16) -> Vec<(Option<usize>, Vec<usize>)> {
        if self.kd.is_empty() {
            return vec![(None, self.query_masked(minimum, maximum, mask))];
        }
        let mut out = Vec::new();
        if self.kd_triangles < self.triangles.len() {
            let mut extra: Vec<usize> = (self.kd_triangles..self.triangles.len()).filter(|i| overlaps(&self.triangles[*i], minimum, maximum)).collect();
            extra.reverse();
            out.push((None, extra));
        }
        let (lo, hi) = self.native_box(minimum, maximum);
        for mesh in self.tree.shape_list(lo, hi) {
            let mut list = Vec::new();
            self.mesh_emitted(mesh, lo, hi, mask, &mut list);
            list.reverse();
            out.push((Some(mesh), list));
        }
        out
    }

    /// Builds the lookup grid for a plain triangle list.
    pub fn with_grid(mut self, cell: f32) -> Self {
        let boxes = self.triangles.iter().map(|t| {
            let [a, b, c] = t.vertices;
            (a.min(b).min(c).to_array(), a.max(b).max(c).to_array())
        });
        self.grid = Some(std::sync::Arc::new(crate::grid::Grid::build(boxes, cell)));
        self
    }

    /// Terrain class of triangle `index` (surface record +0x14), when known.
    pub fn class(&self, index: usize) -> Option<u8> {
        self.classes.get(index).copied()
    }

    /// Node words (+0x14 internal-edge bits, +0x18 owner word) of triangle `index`.
    pub fn node_words(&self, index: usize) -> (u8, u32) {
        (self.internal_edges.get(index).copied().unwrap_or(0), self.owner_words.get(index).copied().unwrap_or(0))
    }

    /// Collection order for a query box: every triangle whose AABB overlaps the box
    /// (inclusive bounds), last-listed first.
    pub fn query(&self, minimum: Vec3, maximum: Vec3) -> Vec<usize> {
        self.query_masked(minimum, maximum, self.query_mask)
    }

    /// [`StaticWorld::query`] with another surface mask (the camera's sweep uses the resting 0xff7f).
    pub fn query_masked(&self, minimum: Vec3, maximum: Vec3, mask: u16) -> Vec<usize> {
        if !self.kd.is_empty() {
            // The triangle query 0x6356f0 (static world vtable +0x28; the solver's broadphase 0x624af0 step 6):
            // the AABB tree walk 0x6355e0 links the overlapped meshes at the shape-list head, then each shape's
            // kd traversal 0x62a550 lists quads and the emitter 0x62b600 makes (v2, v1, v0) and (v0, v3, v2),
            // every node pushed at the one collection's head (0x629c80); 0x623770 frees the links (COLL-2 [EMU]).
            let (lo, hi) = self.native_box(minimum, maximum);
            let mut list = Vec::new();
            for mesh in self.tree.shape_list(lo, hi) {
                self.mesh_emitted(mesh, lo, hi, mask, &mut list);
            }
            // Extra triangles live in the hosted frame.
            list.extend((self.kd_triangles..self.triangles.len()).filter(|i| overlaps(&self.triangles[*i], minimum, maximum)));
            list.reverse();
            return list;
        }
        let mut list: Vec<usize> = match &self.grid {
            // Triangles appended after the grid was built (the lab's spheres) are tested one by one.
            Some(g) => g.candidates(minimum.to_array(), maximum.to_array()).into_iter().map(|i| i as usize).chain(g.len()..self.triangles.len()).filter(|&i| overlaps(&self.triangles[i], minimum, maximum)).collect(),
            None => self.triangles.iter().enumerate().filter(|(_, t)| overlaps(t, minimum, maximum)).map(|(i, _)| i).collect(),
        };
        list.reverse();
        list
    }
}

/// Capsule as segment core plus radius (spec 2). `top` = P0, `bottom` = P1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule {
    pub top: Vec3,
    pub bottom: Vec3,
    pub radius: f32,
}

impl Capsule {
    /// Transform update 0x628960 with identity rotation (up = +Y).
    pub fn at<X: Ext>(position: Vec3, half_segment: f32, radius: f32) -> Self {
        let offset = scale::<X>(Vec3::Y, x(half_segment));
        Self { top: add::<X>(position, offset), bottom: sub::<X>(position, offset), radius }
    }

    /// Support 0x628eb0: top only when (P0-P1).d > 0 strictly.
    pub fn support<X: Ext>(&self, d: Vec3) -> Vec3 {
        let s = sub::<X>(self.top, self.bottom);
        if dot::<X>(s, d, ZYX) > x(0.0) { self.top } else { self.bottom }
    }

    /// Bounds 0x6288e0 (no margin).
    pub fn bounds<X: Ext>(&self) -> (Vec3, Vec3) {
        let lo = self.top.min(self.bottom);
        let hi = self.top.max(self.bottom);
        let r = x::<X>(self.radius);
        (
            Vec3::new((x::<X>(lo.x) - r).st(), (x::<X>(lo.y) - r).st(), (x::<X>(lo.z) - r).st()),
            Vec3::new((x::<X>(hi.x) + r).st(), (x::<X>(hi.y) + r).st(), (x::<X>(hi.z) + r).st()),
        )
    }
}

/// Triangle support 0x630900: largest dot (z, y then x), strict greater wins. All three dots
/// are stored, but the second vertex's dot is compared while still in a register against the
/// first vertex's stored dot (the third is compared stored against stored). An exact tie
/// between vertices 0 and 1 therefore picks vertex 1 whenever storing rounded dot 0 down.
/// (Clarification of spec 4.2 "ties keep the lower index", from a static read of 0x630900.)
fn triangle_support<X: Ext>(t: &[Vec3; 3], d: Vec3) -> Vec3 {
    let dots: [X; 3] = [dot(t[0], d, ZYX), dot(t[1], d, ZYX), dot(t[2], d, ZYX)];
    let stored = dots.map(|v| v.st());
    let mut best = 0;
    if dots[1] > x(stored[0]) {
        best = 1;
    }
    if stored[2] > stored[best] {
        best = 2;
    }
    t[best]
}

/// Shared GJK simplex (0x2bf2c50): Minkowski points only; A/B points are never read.
struct Simplex {
    w: [Vec3; 4],
    count: usize,
    v: Vec3,
}

impl Simplex {
    /// Insertion subroutines 0x63ff30 / 0x63ff80 / 0x640210 / 0x640640. Returns continue.
    fn add<X: Ext>(&mut self, w: Vec3) -> bool {
        match self.count {
            0 => {
                self.w[0] = w;
                self.v = w;
                self.count = 1;
                true
            }
            1 => {
                let e = sub::<X>(self.w[0], w);
                let d: X = dot(e, w, YZX);
                if -d <= x(0.0) {
                    self.w[0] = w;
                    self.v = w;
                    self.count = 1;
                } else {
                    let lambda = -d / len2::<X>(e, ZYX);
                    self.v = add::<X>(scale::<X>(e, lambda), w);
                    self.w[1] = w;
                    self.count = 2;
                }
                true
            }
            2 => self.add_to_segment::<X>(w),
            3 => self.add_to_triangle::<X>(w),
            _ => false,
        }
    }

    fn progress<X: Ext>(&self, w: Vec3) -> bool {
        let g: X = dot(sub::<X>(w, self.v), self.v, ZYX);
        g < x(GJK_PROGRESS)
    }

    /// v = w + e * store((-1/|e|^2) * d).
    fn edge<X: Ext>(w: Vec3, e: Vec3, d: f32) -> Vec3 {
        let lambda = ((x::<X>(-1.0) / len2::<X>(e, XYZ)) * x(d)).st();
        add::<X>(w, scale::<X>(e, x(lambda)))
    }

    fn add_to_segment<X: Ext>(&mut self, w: Vec3) -> bool {
        if !self.progress::<X>(w) {
            return false;
        }
        let orientation: X =
            dot(cross::<X>(sub::<X>(self.w[1], self.w[0]), sub::<X>(w, self.w[1])), self.w[0], YXZ);
        if orientation < x(0.0) {
            self.w.swap(0, 1);
        }
        let e0 = sub::<X>(self.w[0], w);
        let e1 = sub::<X>(self.w[1], w);
        let d0 = dot::<X>(e0, w, YZX).st();
        let d1 = dot::<X>(e1, w, YZX).st();
        if d0 == 0.0 || d1 == 0.0 {
            return false;
        }
        if d0 >= 0.0 && d1 >= 0.0 {
            self.w[0] = w;
            self.v = w;
            self.count = 1;
            return true;
        }
        let n = cross::<X>(e0, e1);
        let m0 = cross::<X>(e0, n);
        if dot::<X>(m0, w, YZX) <= x(0.0) && d0 < 0.0 {
            self.v = Self::edge::<X>(w, e0, d0);
            self.w[1] = w;
            self.count = 2;
            return true;
        }
        let m1 = cross::<X>(n, e1);
        if dot::<X>(m1, w, YZX) <= x(0.0) && d1 < 0.0 {
            self.v = Self::edge::<X>(w, e1, d1);
            self.w[0] = w;
            self.count = 2;
            return true;
        }
        let lambda = (dot::<X>(n, w, YZX) / len2::<X>(n, ZYX)).st();
        self.v = scale::<X>(n, x(lambda));
        self.count = 3;
        if lambda > 0.0 {
            self.w[2] = w;
        } else {
            self.w[2] = self.w[0];
            self.w[0] = w;
        }
        true
    }

    fn add_to_triangle<X: Ext>(&mut self, w: Vec3) -> bool {
        if !self.progress::<X>(w) {
            return false;
        }
        // Spec 4.2 count 3; side dots stored (static read of 0x640640).
        let e = [sub::<X>(self.w[0], w), sub::<X>(self.w[1], w), sub::<X>(self.w[2], w)];
        let d = e.map(|e| dot::<X>(e, w, ZXY).st());
        if d.contains(&0.0) {
            return false;
        }
        if d.iter().all(|&d| d >= 0.0) {
            self.w[0] = w;
            self.v = w;
            self.count = 1;
            return true;
        }
        // Every side dot is stored before the region tests and the face division.
        let side = |a: Vec3| dot::<X>(a, w, ZXY).st();
        let face = |n: Vec3, s: f32| scale::<X>(n, x((x::<X>(s) / len2::<X>(n, XYZ)).st()));
        let x01 = cross::<X>(e[1], e[0]);
        let p = side(cross::<X>(x01, e[0]));
        let q = side(cross::<X>(e[1], x01));
        let s01 = side(x01);
        let x12 = cross::<X>(e[2], e[1]);
        let r = side(cross::<X>(x12, e[1]));
        let s = side(cross::<X>(e[2], x12));
        let s12 = side(x12);
        let x20 = cross::<X>(e[0], e[2]);
        let t = side(cross::<X>(x20, e[2]));
        let u = side(cross::<X>(e[0], x20));
        let s20 = side(x20);
        let zero = 0.0f32;
        if s01 <= zero && -p <= zero && -q <= zero {
            self.v = face(x01, s01);
            self.w[2] = w;
            self.count = 3;
        } else if s12 <= zero && -r <= zero && -s <= zero {
            self.v = face(x12, s12);
            self.w[0] = w;
            self.count = 3;
        } else if r <= zero && q <= zero && d[1] <= 0.0 {
            self.v = Self::edge::<X>(w, e[1], d[1]);
            self.w[0] = w;
            self.count = 2;
        } else if s20 <= zero && -t <= zero && -u <= zero {
            self.v = face(x20, s20);
            self.w[1] = w;
            self.count = 3;
        } else if p <= zero && u <= zero && d[0] <= 0.0 {
            self.v = Self::edge::<X>(w, e[0], d[0]);
            self.w[1] = w;
            self.count = 2;
        } else if t <= zero && s <= zero && d[2] <= 0.0 {
            self.v = Self::edge::<X>(w, e[2], d[2]);
            self.w[1] = self.w[2];
            self.w[0] = w;
            self.count = 2;
        } else {
            self.w[3] = w;
            self.v = Vec3::ZERO;
            self.count = 4;
            return false;
        }
        true
    }
}

/// GJK distance 0x6414a0 between the capsule core and the triangle, the capsule offset by
/// `offset` (= -t*D). `n` is the initial search vector and receives v after every insertion.
/// Returns the squared distance mu, or f32::MAX when separated beyond `lmax2`.
pub fn gjk<X: Ext>(capsule: &Capsule, triangle: &[Vec3; 3], offset: Vec3, n: &mut Vec3, lmax2: f32) -> f32 {
    gjk_shape::<X>(capsule, &|d| triangle_support::<X>(triangle, d), offset, n, lmax2)
}

/// `gjk` against any convex core given by its support function (dynamic candidates: another capsule's segment).
fn gjk_shape<X: Ext>(capsule: &Capsule, other: &dyn Fn(Vec3) -> Vec3, offset: Vec3, n: &mut Vec3, lmax2: f32) -> f32 {
    let mut simplex = Simplex { w: [Vec3::ZERO; 4], count: 0, v: *n };
    let mut mu = f32::MAX;
    loop {
        let v = simplex.v;
        let support = sub::<X>(capsule.support::<X>(v), other(-v));
        let w = sub::<X>(offset, support);
        let vw: X = dot(w, v, YXZ);
        if vw >= x(0.0) && vw * vw >= x::<X>(mu) * x(lmax2) {
            return f32::MAX;
        }
        if x::<X>(GJK_RELATIVE) * x(mu) >= x::<X>(mu) - vw {
            return mu;
        }
        if simplex.count > 3 {
            return mu;
        }
        let go = simplex.add::<X>(w);
        *n = simplex.v;
        let next = len2::<X>(simplex.v, XYZ).st();
        let improvement = (x::<X>(mu) - x(next)).st();
        mu = next;
        if !go || !(improvement > MILLI) {
            return mu;
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CastOutcome {
    Hit,
    MissStart,
    MissCoreOverlap,
    MissNotApproaching,
    MissBeyond,
    MissLoopEnd,
    /// Port-only safety exit (the native loop has no cap). Counted in [`Stats`].
    IterationCap,
}

impl CastOutcome {
    /// Outcome names used by the native suite trace.
    pub fn native_name(self) -> &'static str {
        match self {
            Self::Hit => "hit",
            Self::MissStart => "miss_start_t_ge_1",
            Self::MissCoreOverlap => "miss_core_overlap_dist_sq_le_0",
            Self::MissNotApproaching => "miss_not_approaching",
            Self::MissBeyond => "miss_t_gt_1",
            Self::MissLoopEnd => "miss_loop_t_ge_1",
            Self::IterationCap => "port_iteration_cap",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CastResult {
    pub outcome: CastOutcome,
    pub t: f32,
    /// Squared core distance at the last GJK call (f32::MAX when separated beyond reach).
    pub distance_sq: f32,
    /// Normalised GJK vector (capsule towards triangle) at exit.
    pub direction: Vec3,
    pub loops: u32,
}

/// Conservative advancement 0x641980: capsule A along `d` against triangle B (radius 0).
pub fn cast<X: Ext>(capsule: &Capsule, triangle: &[Vec3; 3], d: Vec3, margin: f32) -> CastResult {
    cast_shape::<X>(capsule, &|v| triangle_support::<X>(triangle, v), 0.0, d, margin)
}

/// 0x641980 against any convex core B with radius `radius` (R = A.radius + margin + B.radius, spec 4.1).
fn cast_shape<X: Ext>(capsule: &Capsule, other: &dyn Fn(Vec3) -> Vec3, radius: f32, d: Vec3, margin: f32) -> CastResult {
    let mut t = 0.0f32;
    let mut n = -d;
    let r = (x::<X>((x::<X>(capsule.radius) + x(margin)).st()) + x(radius)).st();
    let r2 = (x::<X>(r) * x(r)).st();
    let length = root::<X>(x(len2::<X>(d, XYZ).st()));
    let reach = length + x(r) + x(MILLI);
    let lmax2 = (reach * reach).st();
    let mut out = CastResult { outcome: CastOutcome::MissStart, t, distance_sq: 0.0, direction: n, loops: 0 };
    if t >= 1.0 {
        return out;
    }
    loop {
        if out.loops >= ADVANCEMENT_CAP {
            out.outcome = CastOutcome::IterationCap;
            return out;
        }
        out.loops += 1;
        let offset = scale::<X>(d, -x::<X>(t));
        let mu = gjk_shape::<X>(capsule, other, offset, &mut n, lmax2);
        out.distance_sq = mu;
        out.direction = n;
        out.t = t;
        if mu <= 0.0 {
            out.outcome = CastOutcome::MissCoreOverlap;
            return out;
        }
        let q = sub::<X>(offset, n);
        n = normalise::<X>(n);
        out.direction = n;
        let approach = -dot::<X>(n, d, ZYX);
        if approach >= x(NEGATIVE_MILLI) {
            out.outcome = CastOutcome::MissNotApproaching;
            return out;
        }
        let rn = scale::<X>(n, x(r));
        let along = ((x::<X>(q.x) + x(rn.x)) * x(n.x) + (x::<X>(q.y) + x(rn.y)) * x(n.y))
            + (x::<X>(q.z) + x(rn.z)) * x(n.z);
        let next = (along / approach).st();
        t = next;
        out.t = t;
        if next < 0.0 {
            t = 0.0;
            out.t = t;
        } else if next > 1.0 {
            out.outcome = CastOutcome::MissBeyond;
            return out;
        }
        if x::<X>(mu) - x(r2) <= x(EPSILON_SUCCESS) {
            out.outcome = CastOutcome::Hit;
            return out;
        }
        if !(t < 1.0) {
            out.outcome = CastOutcome::MissLoopEnd;
            return out;
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepResult {
    pub fraction: f32,
    /// Obstacle towards capsule, normalised (w = 1 natively).
    pub normal: Vec3,
    /// Winning triangle (world index); None = no hit.
    pub triangle: Option<usize>,
    pub surface: Option<u16>,
    /// Winning dynamic candidate (index into the solve's candidate list) when it beat every triangle.
    pub dynamic: Option<usize>,
}

/// A dynamic candidate of the solve (C+0xa4 / +0xa8, broadphase world+0x60, spec 3 step 7): another body's
/// convex core, the Minkowski sum of a segment a..b (a sphere or a box centre when a == b), a box with the half
/// axes `axes` (zero for capsules and spheres) and the radius. `character` = its hit-type object answers 3 (another
/// character): never ground, the < 0.3 normal shaping (spec 5 steps 7 / 11). `body` = the host's handle of a
/// rigid body (props), reported back through the contact callbacks; None for characters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicShape {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f32,
    pub axes: [Vec3; 3],
    pub character: bool,
    pub body: Option<u32>,
}

impl DynamicShape {
    /// Another character's capsule: its controller's body centre ± the profile's segment half, its radius.
    pub fn character(c: &crate::mover::Controller) -> Self {
        let h = Vec3::Y * c.profile.half_segment;
        Self { a: c.position - h, b: c.position + h, radius: c.profile.radius, axes: [Vec3::ZERO; 3], character: true, body: None }
    }
    /// An oriented box of a rigid body (`axes` = the rows scaled by the half extents); cast with the character's
    /// margin as conservative advancement 0x6307b0, like a triangle.
    pub fn body_box(centre: Vec3, axes: [Vec3; 3], body: u32) -> Self {
        Self { a: centre, b: centre, radius: 0.0, axes, character: false, body: Some(body) }
    }
    /// A capsule (a == b: a sphere) child of a rigid body.
    pub fn body_capsule(a: Vec3, b: Vec3, radius: f32, body: u32) -> Self {
        Self { a, b, radius, axes: [Vec3::ZERO; 3], character: false, body: Some(body) }
    }

    fn support(&self, d: Vec3) -> Vec3 {
        let mut p = if d.dot(self.b) > d.dot(self.a) { self.b } else { self.a };
        for axis in self.axes {
            p += if d.dot(axis) >= 0.0 { axis } else { -axis };
        }
        p
    }
    fn bounds(&self) -> (Vec3, Vec3) {
        let r = Vec3::splat(self.radius) + self.axes.iter().map(|a| a.abs()).sum::<Vec3>();
        (self.a.min(self.b) - r, self.a.max(self.b) + r)
    }
}

/// One rigid-body hit reported to the host (callback 0x623930 -> 0x416940, response step 9, every mode): the hit
/// body, the sweep normal N (towards the character), the controller velocity before this hit's projection, the
/// capsule centre and profile at the hit (for the deepest-contact helper 0x624020) and the response mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyContact {
    pub shape: DynamicShape,
    pub normal: Vec3,
    pub velocity: Vec3,
    pub position: Vec3,
    pub half_segment: f32,
    pub radius: f32,
    pub margin: f32,
    pub mode: u8,
}

/// One contact point of the capsule/triangle generator 0x639d60 (a 0x40-byte native node).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    /// +0x00: on the capsule surface (clipped core point or the test's surface point, moved by r).
    pub point: Vec3,
    /// +0x10: unit normal. Depenetration calls the pair as (capsule, triangle), so the dispatcher
    /// negates it: triangle towards capsule. The stuck test calls (triangle, capsule): capsule
    /// into the triangle, as the generator makes it.
    pub normal: Vec3,
    /// +0x24: penetration depth (against the bare radius).
    pub depth: f32,
    /// +0x28: 1-based clip index (the fallback point has 1).
    pub index: u32,
    /// The single fallback point (owners node, capsule) instead of a clipped core point
    /// (owners capsule, node).
    pub fallback: bool,
}

/// Clamp 0x63ba20 (> 1 gives 1, then < 0 gives 0, NaN passes).
#[inline]
fn clamp_unit(v: f32) -> f32 {
    if v > 1.0 {
        1.0
    } else if v < 0.0 {
        0.0
    } else {
        v
    }
}

/// Closest points of the segments a + s d and b + u e (0x63ed20). Returns (s, u). The
/// determinant, the numerators and the edge parameter stay in registers natively.
fn segment_closest<X: Ext>(a: Vec3, d: Vec3, b: Vec3, e: Vec3) -> (f32, f32) {
    let r = sub::<X>(a, b);
    let aa = len2::<X>(d, XYZ).st();
    let ee = len2::<X>(e, XYZ).st();
    let f = dot::<X>(r, e, ZXY).st();
    if aa <= CONTACT_MIN_SQ {
        if ee <= CONTACT_MIN_SQ {
            return (0.0, 0.0);
        }
        let t = x::<X>(f) / x(ee);
        let u = if t > x(1.0) {
            1.0
        } else if t < x(0.0) {
            0.0
        } else {
            t.st()
        };
        return (0.0, u);
    }
    let c = dot::<X>(r, d, ZXY).st();
    if ee <= CONTACT_MIN_SQ {
        return (clamp_unit((-(x::<X>(c) / x(aa))).st()), 0.0);
    }
    let b_ = dot::<X>(d, e, XZY).st();
    let denominator = x::<X>(ee) * x(aa) - x::<X>(b_) * x(b_);
    let mut s = if denominator == x(0.0) {
        0.0
    } else {
        clamp_unit(((x::<X>(b_) * x(f) - x::<X>(c) * x(ee)) / denominator).st())
    };
    let t = (x::<X>(b_) * x(s) + x(f)) / x(ee);
    let mut u = t.st();
    if t < x(0.0) {
        u = 0.0;
        s = clamp_unit((-(x::<X>(c) / x(aa))).st());
    } else if t > x(1.0) {
        u = 1.0;
        s = clamp_unit(((x::<X>(b_) - x(c)) / x(aa)).st());
    }
    (s, u)
}

/// Interval overlap 0x6393b0: capsule interval [lo, hi] (widened by r) against the triangle
/// interval [tmin, tmax]. Needs tmax > lo and hi > tmin; the smaller of tmax - lo and hi - tmin
/// (compared in registers) is the penetration, taking the second flips the axis and the flag.
fn interval<X: Ext>(hi: f32, lo: f32, tmax: f32, tmin: f32, axis: &mut Vec3, flag: &mut bool) -> Option<f32> {
    if !(tmax > lo) || !(hi > tmin) {
        return None;
    }
    let p1 = x::<X>(tmax) - x(lo);
    let p2 = x::<X>(hi) - x(tmin);
    if p2 < p1 {
        *flag = !*flag;
        *axis = -*axis;
        Some(p2.st())
    } else {
        Some(p1.st())
    }
}

/// Segment-triangle test 0x639420: face axis (one-sided: nothing when the core midpoint is
/// behind the winding normal), then the three core/edge axes starting at `cache[key & 31]`; a
/// separating edge is stored in the cache. Returns (squared penetration in registers, point on
/// the capsule surface, unit axis from the triangle towards the capsule).
fn segment_triangle<X: Ext>(t: &[Vec3; 3], key: u32, c: &Capsule, cache: &mut [u8; 32]) -> Option<(X, Vec3, Vec3)> {
    let (p0, p1) = (c.top, c.bottom);
    let r = x::<X>(c.radius);
    let d = sub::<X>(p0, p1);
    let e = [sub::<X>(t[1], t[0]), sub::<X>(t[2], t[1]), sub::<X>(t[0], t[2])];
    let n = normalise::<X>(cross::<X>(e[0], e[1]));
    let middle = scale::<X>(add::<X>(p1, p0), x(0.5));
    if dot::<X>(sub::<X>(t[0], middle), n, ZXY) > x(0.0) {
        return None;
    }
    let plane = dot::<X>(t[0], n, ZYX).st();
    // 0x6392a0: the bottom end point's projection stays in a register for the compare.
    let mut flag = false;
    let f1 = dot::<X>(p1, n, ZYX);
    let f2 = dot::<X>(p0, n, ZYX).st();
    let (low, high) = if f1 < x(f2) {
        (f1.st(), f2)
    } else {
        flag = true;
        (f2, f1.st())
    };
    let mut axis = n;
    let mut best = interval::<X>((x::<X>(high) + r).st(), (x::<X>(low) - r).st(), plane, plane, &mut axis, &mut flag)?;
    let mut point = if flag { p0 } else { p1 };
    let slot = (key & 31) as usize;
    let start = i32::from(cache[slot]);
    for i in 0..3i32 {
        let k = ((i + start) % 3) as usize;
        let (s, u) = segment_closest::<X>(p1, d, t[k], e[k]);
        let on_core = add::<X>(scale::<X>(d, x(s)), p1);
        let on_edge = add::<X>(scale::<X>(e[k], x(u)), t[k]);
        let mut direction = sub::<X>(on_core, on_edge);
        let mut l2 = len2::<X>(direction, XZY);
        if !(l2 > x(MILLI)) {
            direction = cross::<X>(d, e[k]);
            l2 = len2::<X>(direction, XZY);
            if l2 < x(CONTACT_MIN_SQ) {
                continue;
            }
        }
        let inverse = x::<X>(1.0) / root::<X>(x(l2.st()));
        direction = scale::<X>(direction, inverse);
        // 0x639300: min / max of the three vertex projections (stored results).
        let pr = t.map(|v| dot::<X>(v, direction, ZYX).st());
        let (tmin, tmax) = (pr[0].min(pr[1]).min(pr[2]), pr[0].max(pr[1]).max(pr[2]));
        let b0 = dot::<X>(direction, p1, YZX).st();
        let b1 = dot::<X>(direction, p0, YZX).st();
        let (lo, hi) = if b0 < b1 {
            (b0, b1)
        } else {
            flag = !flag;
            (b1, b0)
        };
        let Some(pen) = interval::<X>((x::<X>(hi) + r).st(), (x::<X>(lo) - r).st(), tmax, tmin, &mut direction, &mut flag) else {
            cache[slot] = k as u8;
            return None;
        };
        if pen < best {
            best = pen;
            axis = direction;
            point = on_core;
        }
    }
    Some((x::<X>(best) * x(best), sub::<X>(point, scale::<X>(axis, r)), axis))
}

/// Internal-edge fix 0x631a20 with its front-side argument set (the capsule pair): when the
/// axis, taken into the triangle plane, picks an edge (the side normal with the largest dot
/// below -0.001) whose bit is set, the front face normal replaces the axis.
fn internal_edge_fix<X: Ext>(t: &[Vec3; 3], bits: u8, axis: Vec3) -> Vec3 {
    let n = normalise::<X>(cross::<X>(sub::<X>(t[1], t[0]), sub::<X>(t[2], t[0])));
    let e = [sub::<X>(t[1], t[0]), sub::<X>(t[2], t[1]), sub::<X>(t[0], t[2])];
    let along = dot::<X>(n, axis, ZYX);
    let tangent = normalise::<X>(sub::<X>(axis, scale::<X>(n, along)));
    let mut best = f32::MIN;
    let mut chosen = None;
    for (i, edge) in e.iter().enumerate() {
        let side = normalise::<X>(cross::<X>(*edge, n));
        let lean = dot::<X>(side, tangent, ZYX);
        if lean >= x(NEGATIVE_MILLI) {
            continue;
        }
        // The first two compare the stored dot, the third the register value.
        let take = if i < 2 { lean.st() > best } else { lean > x(best) };
        if take {
            best = lean.st();
            chosen = Some(i);
        }
    }
    match chosen {
        Some(i) if bits & (1 << i) != 0 => n,
        _ => axis,
    }
}

/// The capsule/triangle contact generator 0x639d60 with every native store (for the extended
/// model; under the 24-bit model this equals `physics::narrow::capsule::tri_capsule`, which the
/// solver then calls, see [`capsule_triangle`]). Points are returned head first with the
/// generator's own normal (capsule into the triangle).
///
/// 1. [`segment_triangle`]; nothing unless the squared penetration is at least 1e-4.
/// 2. Internal-edge fix when (face normal . axis) <= 0.01 or the stored squared penetration
///    exceeds the radius.
/// 3. Clipper 0x626a80 / 0x626660: the core segment (bottom, top) is clipped by the triangle's
///    side planes (axis x edge); each point at depth = (q - v0).nb / (axis'.nb) + r >= 0 (nb the
///    back normal, axis' = -axis) becomes q - r axis with normal -axis, index k + 1.
/// 4. No clipped point: the test's surface point, normal -axis, depth sqrt(stored pen^2), index 1.
pub fn capsule_triangle_extended<X: Ext>(t: &[Vec3; 3], bits: u8, key: u32, c: &Capsule, cache: &mut [u8; 32]) -> Vec<Contact> {
    let mut points = Vec::new();
    let Some((depth_sq, surface_point, mut axis)) = segment_triangle::<X>(t, key, c, cache) else {
        return points;
    };
    if depth_sq < x(CONTACT_MIN_SQ) {
        return points;
    }
    let depth_sq = depth_sq.st();
    if CAPSULE_FLAGS & 0x10 == 0 {
        let face = normalise::<X>(cross::<X>(sub::<X>(t[1], t[0]), sub::<X>(t[2], t[0])));
        if dot::<X>(face, axis, ZYX) <= x(EDGE_FIX_DOT) || depth_sq > c.radius {
            axis = internal_edge_fix::<X>(t, bits, axis);
        }
    }
    let inward = -axis;
    let back = normalise::<X>(cross::<X>(sub::<X>(t[2], t[0]), sub::<X>(t[1], t[0])));
    let planes: [(Vec3, f32); 3] = std::array::from_fn(|i| {
        let p = cross::<X>(inward, sub::<X>(t[(i + 1) % 3], t[i]));
        (p, dot::<X>(p, t[i], ZXY).st())
    });
    let mut polygon = vec![c.bottom, c.top];
    for (normal, offset) in planes {
        let mut kept = Vec::with_capacity(polygon.len() + 1);
        for i in 0..polygon.len() {
            let (current, next) = (polygon[i], polygon[(i + 1) % polygon.len()]);
            let dd0 = dot::<X>(current, normal, XZY).st();
            let dd1 = dot::<X>(next, normal, XYZ).st();
            let d0 = (x::<X>(dd0) - x(offset)).st();
            let d1 = (x::<X>(dd1) - x(offset)).st();
            let (in0, in1) = (d0 < 0.0, d1 < 0.0);
            if in0 {
                kept.push(current);
            }
            if in0 != in1 {
                let s = x::<X>(d0) / (x::<X>(dd0) - x(dd1));
                kept.push(add::<X>(scale::<X>(sub::<X>(next, current), s), current));
            }
        }
        polygon = kept;
    }
    let radii = (x::<X>(0.0) + x(c.radius)).st();
    let denominator = dot::<X>(inward, back, ZYX);
    for (k, q) in polygon.iter().enumerate() {
        if denominator == x(0.0) {
            continue;
        }
        let depth = dot::<X>(sub::<X>(*q, t[0]), back, ZYX) / denominator + x(radii);
        if !(depth >= x(0.0)) {
            continue;
        }
        let point = add::<X>(scale::<X>(inward, x(c.radius)), *q);
        points.insert(0, Contact { point, normal: inward, depth: depth.st(), index: k as u32 + 1, fallback: false });
    }
    if points.is_empty() {
        let depth = root::<X>(x(depth_sq)).st();
        points.push(Contact { point: surface_point, normal: inward, depth, index: 1, fallback: true });
    }
    points
}

/// The rigid-body engine's triangle-capsule pair (verified at the 24-bit precision control).
/// Returns the points head first and the number of unported clipper branches it met.
fn capsule_triangle_shared(t: &[Vec3; 3], bits: u8, key: u32, c: &Capsule, half_segment: f32, cache: &mut [u8; 32]) -> (Vec<Contact>, u32) {
    use crate::physics::compound::CapsuleShape;
    use crate::physics::host::Tri;
    use crate::physics::narrow::{NarrowCtx, NarrowStats, Owner, capsule::tri_capsule};
    use crate::physics::world::BodyId;
    let tri = Tri { v: t.map(|v| v.to_array()), internal_edges: bits, material: None, owner: key, class: 0 };
    let shape = CapsuleShape {
        radius: c.radius,
        half_length: half_segment,
        p0: c.top.to_array(),
        p1: c.bottom.to_array(),
        flags: CAPSULE_FLAGS,
        material: None,
    };
    let mut stats = NarrowStats::default();
    let mut list = Vec::new();
    let mut ctx = NarrowCtx { stats: &mut stats, edge_cache: cache, meshes: &[], query_mask: 0 };
    tri_capsule(&tri, 0, &shape, Owner::Shape(BodyId(0)), &mut list, &mut ctx);
    let points = list
        .iter()
        .map(|p| Contact {
            point: Vec3::from_array(p.point),
            normal: Vec3::from_array(p.normal),
            depth: p.depth,
            index: p.index,
            fallback: matches!(p.owner_a, Owner::Node(_)),
        })
        .collect();
    (points, u32::try_from(stats.clip_point_branch).unwrap_or(u32::MAX))
}

/// Capsule/triangle contact generator 0x639d60 at the model's precision: the shared rigid-body
/// routine under the 24-bit model, [`capsule_triangle_extended`] under the extended model. The
/// second value counts unported clipper branches (vertex / edge-edge incident features; never
/// reached by a capsule against a triangle).
pub fn capsule_triangle<X: Ext>(t: &[Vec3; 3], bits: u8, key: u32, c: &Capsule, half_segment: f32, cache: &mut [u8; 32]) -> (Vec<Contact>, u32) {
    if X::EXTENDED {
        (capsule_triangle_extended::<X>(t, bits, key, c, cache), 0)
    } else {
        capsule_triangle_shared(t, bits, key, c, half_segment, cache)
    }
}

/// The deepest point of one pair call (0x623c00: scan from the head, strictly greater replaces).
pub fn deepest(points: &[Contact]) -> Option<Contact> {
    let mut best = None;
    let mut depth = f32::MIN;
    for p in points {
        if depth < p.depth {
            depth = p.depth;
            best = Some(*p);
        }
    }
    best
}

/// Controller tuning (spec 1) plus the capsule profile.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub profile: Profile,
    pub inner_gravity: f32,
    pub outer_gravity: f32,
    pub step_down: f32,
    /// controller+0x70, cos 45 deg.
    pub walkable_cos: f32,
    /// controller+0x74, cos 30 deg.
    pub strict_cos: f32,
}

impl Settings {
    pub fn new(profile: Profile) -> Self {
        Self {
            profile,
            inner_gravity: crate::mover::INNER_GRAVITY,
            outer_gravity: crate::mover::OUTER_GRAVITY,
            step_down: crate::mover::STEP_DOWN,
            walkable_cos: crate::mover::SLOPE_THRESHOLD,
            strict_cos: 0.866_025_4,
        }
    }
}

/// Native controller state touched by the solver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Character {
    /// Capsule centre (controller+0x50).
    pub position: Vec3,
    /// Controller velocity (controller+0x10).
    pub velocity: Vec3,
    /// Body-state velocity copy written by the caller wrapper.
    pub body_velocity: Vec3,
    pub flags: u32,
    /// controller+0x80.
    pub stuck: i16,
    /// controller+0x82.
    pub misses: i16,
    /// controller+0x90 (w = 1 once written).
    pub ground_normal: Vec4,
    /// controller+0xa0 (surface word of the last ground triangle with a record).
    pub ground_surface: Option<u16>,
    /// Body word +0x2a bit0.
    pub active: bool,
    /// Body word +0x2a bit2.
    pub gravity: bool,
    /// The contact generator's edge-start cache (global 0x2bf2c28[32] natively, shared by every
    /// capsule/triangle query of the engine; zero at load). HOST: carried per character here.
    pub edge_cache: [u8; 32],
}

impl Character {
    pub fn new(position: Vec3, velocity: Vec3, flags: u32) -> Self {
        Self {
            position,
            velocity,
            body_velocity: Vec3::ZERO,
            flags,
            stuck: 0,
            misses: 0,
            ground_normal: Vec4::ZERO,
            ground_surface: None,
            active: true,
            gravity: true,
            edge_cache: [0; 32],
        }
    }
}

/// Trace events named as in the native suite (research reports), for comparison.
#[derive(Clone, Debug, PartialEq)]
pub enum Trace {
    Displacement(Vec3),
    Iteration { index: u32, mode: u8, remaining: Vec3, position: Vec3 },
    ExitMinDisplacement,
    Cast { triangle: usize, capsule: Capsule, displacement: Vec3, margin: f32, result: CastResult },
    Sweep(SweepResult),
    ExitNoHit(Vec3),
    Classified { ground: bool, flags: u32 },
    Projected { remaining: Vec3, velocity: Vec3 },
    ExitReversed,
    ExitGroundFound(Vec3),
    StepDownBegin(Vec3),
    StepDownAfter { position: Vec3, returned: bool, flags: u32 },
    StepDownRestore,
    /// One pair call 0x626570 (depenetration: capsule first, normals negated; stuck test:
    /// triangle first): every point head first and the edge cache after the call.
    PairContacts { triangle: usize, stuck: bool, points: Vec<Contact>, cache: [u8; 32] },
    PenetrationContact(Contact),
    Depenetrate { contact: Contact, position: Vec3 },
}

/// Loud counters for port-only paths.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Contact-generation paths that are not ported: the clipper's vertex / edge-edge incident
    /// branches (unreachable for a capsule against a triangle). The generator itself is exact
    /// since 2026-11-29 (it used to count the approximate edge / vertex stand-in here).
    pub approximate_contacts: u32,
    pub cast_iteration_caps: u32,
    /// Sweeps whose nearest hit was a dynamic candidate (another character; COLL-1).
    pub dynamic_hits: u32,
}

/// Diagnostics sink. `trace` is filled only when Some.
#[derive(Clone, Debug, Default)]
pub struct Log {
    pub trace: Option<Vec<Trace>>,
    pub stats: Stats,
    /// Rigid-body hits of this solve, in order (the host's push callback 0x416940).
    pub body_contacts: Vec<BodyContact>,
    /// The step-down's last hit when it was a rigid body (global 0x2bf2020; callback 0x4168b0 presses it down).
    pub step_down_press: Option<BodyContact>,
    /// Last query box and collection order (world indices).
    pub query: Option<(Vec3, Vec3, Vec<usize>)>,
}

impl Log {
    pub fn tracing() -> Self {
        Self { trace: Some(Vec::new()), ..Self::default() }
    }
    fn push(&mut self, event: impl FnOnce() -> Trace) {
        if let Some(trace) = &mut self.trace {
            trace.push(event());
        }
    }
}

struct Solve<'a, X: Ext> {
    world: &'a StaticWorld,
    settings: &'a Settings,
    list: Vec<usize>,
    /// The host's dynamic candidates and the ones overlapping this solve's broadphase box.
    dynamic: &'a [DynamicShape],
    dynamic_list: Vec<usize>,
    /// Global 0x2bf2020: the body of the current response iteration's hit (dynamic candidates only here).
    last_hit: Option<usize>,
    log: &'a mut Log,
    _x: PhantomData<X>,
}

impl<X: Ext> Solve<'_, X> {
    fn capsule(&self, c: &Character) -> Capsule {
        let p = &self.settings.profile;
        Capsule::at::<X>(c.position, p.half_segment, p.radius)
    }

    /// Sweep 0x623e00 over the static collection in list order.
    fn sweep(&mut self, c: &Character, d: Vec3) -> SweepResult {
        let capsule = self.capsule(c);
        let margin = self.settings.profile.margin;
        let mut best = 1.0f32;
        // Dynamic candidates first (owner != self, rigid type), then the static collection; t < best strictly.
        let mut dynamic_winner: Option<(usize, Vec3)> = None;
        for &k in &self.dynamic_list {
            let shape = self.dynamic[k];
            let result = cast_shape::<X>(&capsule, &|v| shape.support(v), shape.radius, d, margin);
            if result.outcome == CastOutcome::IterationCap {
                self.log.stats.cast_iteration_caps += 1;
            }
            if result.outcome == CastOutcome::Hit && result.t < best {
                best = result.t;
                dynamic_winner = Some((k, result.direction));
            }
        }
        let mut winner: Option<(usize, Vec3)> = None;
        for &index in &self.list {
            let triangle = &self.world.triangles[index].vertices;
            let result = cast::<X>(&capsule, triangle, d, margin);
            if result.outcome == CastOutcome::IterationCap {
                self.log.stats.cast_iteration_caps += 1;
            }
            self.log.push(|| Trace::Cast { triangle: index, capsule, displacement: d, margin, result });
            if result.outcome == CastOutcome::Hit && result.t < best {
                best = result.t;
                winner = Some((index, result.direction));
            }
        }
        match (winner, dynamic_winner) {
            (Some((index, direction)), _) => SweepResult {
                fraction: best,
                normal: normalise::<X>(scale::<X>(direction, x(-1.0))),
                triangle: Some(index),
                surface: self.world.triangles[index].surface,
                dynamic: None,
            },
            (None, Some((k, direction))) => {
                self.log.stats.dynamic_hits += 1;
                SweepResult {
                fraction: best,
                normal: normalise::<X>(scale::<X>(direction, x(-1.0))),
                triangle: None,
                surface: None,
                dynamic: Some(k),
            }
            }
            (None, None) => SweepResult { fraction: 1.0, normal: Vec3::ZERO, triangle: None, surface: None, dynamic: None },
        }
    }

    /// Response loop 0x624390. Returns true only when the step-down found ground.
    fn response(&mut self, c: &mut Character, mut d: Vec3, mode: u8) -> bool {
        let original = d;
        let mut first_normal = Vec3::ZERO;
        for index in 0..6u32 {
            self.log.push(|| Trace::Iteration { index, mode, remaining: d, position: c.position });
            if len2::<X>(d, XYZ) <= x(EPSILON_MOVE) {
                self.log.push(|| Trace::ExitMinDisplacement);
                return false;
            }
            // Step 2: the last-hit global is cleared before each sweep (after the minimum-move exit).
            self.last_hit = None;
            let sweep = self.sweep(c, d);
            self.log.push(|| Trace::Sweep(sweep));
            let f = sweep.fraction;
            if f > EPSILON_MOVE {
                c.position = add::<X>(c.position, scale::<X>(d, x(f)));
                d = scale::<X>(d, x::<X>(1.0) - x(f));
            }
            if sweep.triangle.is_none() && sweep.dynamic.is_none() {
                self.log.push(|| Trace::ExitNoHit(c.position));
                return false;
            }
            let mut n = sweep.normal;
            let surface = sweep.surface.unwrap_or(0);
            let dynamic = sweep.dynamic.map(|k| self.dynamic[k]);
            let character_hit = dynamic.is_some_and(|s| s.character);
            let gate = surface & SURFACE_WALKABLE_BITS != 0 || n.y > self.settings.walkable_cos;
            // A dynamic body is not static (+0x1e bit0 clear): the cos30 gate applies; a character is never ground.
            let static_hit = sweep.triangle.is_some() && self.world.static_body;
            let ground = !character_hit && gate && (mode & 1 != 0 || static_hit || n.y > self.settings.strict_cos);
            if ground {
                c.flags |= flags::CONTACT;
                c.ground_normal = n.extend(1.0);
                c.ground_surface = sweep.surface;
            }
            let fl = c.flags;
            self.log.push(|| Trace::Classified { ground, flags: fl });
            // Steps 5 and 9: last hit = this body; the per-hit callback 0x623930 (body type 2) before the step-down
            // return and before the projection, with the unclipped velocity.
            self.last_hit = sweep.dynamic;
            if let Some(shape) = dynamic.filter(|s| s.body.is_some()) {
                let p = &self.settings.profile;
                self.log.body_contacts.push(BodyContact { shape, normal: n, velocity: c.velocity, position: c.position, half_segment: p.half_segment, radius: p.radius, margin: p.margin, mode });
            }
            if ground && mode & 1 != 0 {
                self.log.push(|| Trace::ExitGroundFound(c.position));
                return true;
            }
            if character_hit {
                // Spec 5 step 11: a character hit while not rising and with contact on the previous solve drops the
                // horizontal normal when the push into it is small (0 < h < 0.3); the hook 0x416940 would push the
                // other body [not modelled: the other character is not moved].
                if c.flags & flags::LAUNCH_MOTION == 0 && c.flags & flags::PREVIOUS_CONTACT != 0 {
                    let h = -(n.x * d.x + n.z * d.z);
                    if 0.0 < h && h < 0.3 {
                        n.x = 0.0;
                        n.z = 0.0;
                    }
                    n = normalise::<X>(n);
                }
            } else if !ground && d.y < 0.0 {
                let h = normalise::<X>(Vec3::new(n.x, 0.0, n.z));
                let k = (-dot::<X>(h, d, XYZ)).st();
                if k > 0.0 {
                    d = add::<X>(d, scale::<X>(h, x(k)));
                }
            }
            if c.flags & flags::CONTACT != 0 {
                let k = (-dot::<X>(n, d, XYZ)).st();
                if k > 0.0 {
                    d = add::<X>(d, scale::<X>(n, x(k)));
                }
                let k = (-dot::<X>(n, c.velocity, ZYX)).st();
                if k > 0.0 {
                    c.velocity = add::<X>(c.velocity, scale::<X>(n, x(k)));
                }
            } else {
                d = cross::<X>(n, cross::<X>(d, n));
            }
            let velocity = c.velocity;
            self.log.push(|| Trace::Projected { remaining: d, velocity });
            if index == 0 {
                first_normal = n;
            } else if index == 1 && dot::<X>(first_normal, n, ZYX) < x(0.0) {
                let e = cross::<X>(n, first_normal);
                d = scale::<X>(e, x(dot::<X>(e, d, XYZ).st()));
            }
            if dot::<X>(original, d, XYZ) < x(0.0) {
                self.log.push(|| Trace::ExitReversed);
                return false;
            }
        }
        false
    }

    /// Step-down 0x624a30.
    fn step_down(&mut self, c: &mut Character) {
        let entry = c.position;
        self.log.push(|| Trace::StepDownBegin(entry));
        let returned = self.response(c, Vec3::new(0.0, self.settings.step_down, 0.0), 1);
        let (position, fl) = (c.position, c.flags);
        self.log.push(|| Trace::StepDownAfter { position, returned, flags: fl });
        // 0x624aa2: the step-down's last hit body (with a rigid record) gets callback 0x4168b0, before the undo test.
        if let Some(shape) = self.last_hit.map(|k| self.dynamic[k]).filter(|s| s.body.is_some()) {
            let p = &self.settings.profile;
            self.log.step_down_press = Some(BodyContact { shape, normal: Vec3::ZERO, velocity: c.velocity, position: c.position, half_segment: p.half_segment, radius: p.radius, margin: p.margin, mode: 1 });
        }
        if !(x::<X>(c.position.y) - x(entry.y) < x(NEGATIVE_MILLI)) {
            c.flags |= flags::CONTACT;
        }
        if c.flags & flags::CONTACT == 0 {
            self.log.push(|| Trace::StepDownRestore);
            c.position = entry;
        }
    }

    /// One generic-pair call 0x626570 between the capsule and triangle `index`. Depenetration
    /// (0x623c00) passes (capsule, triangle): the types are swapped for the table, so every new
    /// point's normal is negated (triangle towards capsule). The stuck test (0x623880) passes
    /// (triangle, capsule): normals stay as generated.
    fn pair(&mut self, c: &mut Character, index: usize, stuck: bool) -> Vec<Contact> {
        let capsule = self.capsule(c);
        let world = self.world;
        let (bits, key) = world.node_words(index);
        let t = &world.triangles[index].vertices;
        let half = self.settings.profile.half_segment;
        let (mut points, unported) = capsule_triangle::<X>(t, bits, key, &capsule, half, &mut c.edge_cache);
        self.log.stats.approximate_contacts += unported;
        if !stuck {
            for p in &mut points {
                p.normal = -p.normal;
            }
        }
        let cache = c.edge_cache;
        self.log.push(|| Trace::PairContacts { triangle: index, stuck, points: points.clone(), cache });
        points
    }

    /// Depenetration 0x624920 over the queried list.
    fn depenetrate(&mut self, c: &mut Character) {
        for i in 0..self.list.len() {
            let index = self.list[i];
            let points = self.pair(c, index, false);
            let Some(contact) = deepest(&points) else { continue };
            self.log.push(|| Trace::PenetrationContact(contact));
            if contact.depth > MILLI {
                let position = c.position;
                self.log.push(|| Trace::Depenetrate { contact, position });
                let push = scale::<X>(contact.normal, x(contact.depth));
                self.response(c, push, 0);
            }
        }
    }

    /// Per-solve flow 0x624af0 (spec 3).
    fn run(&mut self, c: &mut Character, dt: f32) {
        if !c.active {
            return;
        }
        let start = c.position;
        let s = self.settings;
        if c.flags & flags::CONTACT == 0 && c.gravity {
            c.velocity.y = (x::<X>(dt) * x(s.inner_gravity) + x(c.velocity.y)).st();
        }
        let d = scale::<X>(c.velocity, x(dt));
        self.log.push(|| Trace::Displacement(d));
        let (mut lo, mut hi) = self.capsule(c).bounds::<X>();
        let pad = x::<X>(s.profile.margin) + x(QUERY_PAD);
        for k in 0..3 {
            lo[k] = (x::<X>(lo[k]) - pad).st();
            hi[k] = (x::<X>(hi[k]) + pad).st();
        }
        lo.y = (x::<X>(s.step_down) + x(lo.y)).st();
        for k in 0..3 {
            if d[k] > 0.0 {
                hi[k] = (x::<X>(hi[k]) + x(d[k])).st();
            } else {
                lo[k] = (x::<X>(lo[k]) + x(d[k])).st();
            }
        }
        self.list = self.world.query(lo, hi);
        self.dynamic_list = (0..self.dynamic.len())
            .filter(|&k| {
                let (a, b) = self.dynamic[k].bounds();
                a.x <= hi.x && b.x >= lo.x && a.y <= hi.y && b.y >= lo.y && a.z <= hi.z && b.z >= lo.z
            })
            .collect();
        self.log.query = Some((lo, hi, self.list.clone()));
        let previous = if c.flags & flags::CONTACT != 0 { flags::PREVIOUS_CONTACT } else { 0 };
        c.flags = (c.flags & !(flags::CONTACT | flags::PREVIOUS_CONTACT)) | previous;
        let y0 = c.position.y;
        self.depenetrate(c);
        self.response(c, d, 2);
        let run_step_down = if c.flags & flags::STEP_DOWN_DISABLED != 0 {
            false
        } else if c.flags & flags::LAUNCH_MOTION != 0 {
            (x::<X>(c.position.y) - x(y0)).st().abs() <= RISING_GATE
        } else {
            true
        };
        if run_step_down {
            self.step_down(c);
        }
        if c.flags & flags::CONTACT != 0 {
            c.flags = (c.flags & !flags::LAUNCH_MOTION) | flags::SUPPORT;
            c.velocity.y = 0.0;
            c.misses = 0;
        } else if c.misses >= 2 {
            c.flags &= !flags::SUPPORT;
        } else {
            c.misses += 1;
        }
        // Stuck test 0x623880: stops at the first triangle that produces a point.
        let mut overlap = false;
        for i in 0..self.list.len() {
            if !self.pair(c, self.list[i], true).is_empty() {
                overlap = true;
                break;
            }
        }
        let delta = sub::<X>(c.position, start);
        if overlap && len2::<X>(delta, ZYX) < x(MILLI) {
            c.stuck = c.stuck.wrapping_add(1);
        } else {
            c.stuck = 0;
        }
    }
}

/// One native solve (spec 3) on `character` against `world`.
pub fn solve<X: Ext>(character: &mut Character, settings: &Settings, world: &StaticWorld, dt: f32, log: &mut Log) {
    solve_dynamic::<X>(character, settings, world, &[], dt, log);
}

/// `solve` with the host's dynamic candidates (other characters, bodies).
pub fn solve_dynamic<X: Ext>(character: &mut Character, settings: &Settings, world: &StaticWorld, dynamic: &[DynamicShape], dt: f32, log: &mut Log) {
    Solve::<X> { world, settings, list: Vec::new(), dynamic, dynamic_list: Vec::new(), last_hit: None, log, _x: PhantomData }.run(character, dt);
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepReport {
    pub after_outer_y: f32,
    pub after_wrapper_y: f32,
    pub contact: bool,
}

/// Caller wrapper plus solve: outer gravity, velocity*dt (+extra) * (1/dt), solve, body
/// velocity copy and restoration of the pre-wrapper X/Z velocity (only solver Y survives).
pub fn step<X: Ext>(
    character: &mut Character,
    settings: &Settings,
    world: &StaticWorld,
    dt: f32,
    extra_displacement: Vec3,
    log: &mut Log,
) -> Result<StepReport, String> {
    step_pulled::<X>(character, settings, world, dt, extra_displacement, None, log)
}

/// The `A+0x300` point term of the mover 0x44a040 (helper 0x406850, look-target-0x300.md).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pull {
    /// `A+0x62b & 1` (on wall): no term, the gravity bit is left alone.
    OnWall,
    /// Point unset (0,0,0,1): body gravity bit 4 set, no term.
    Unset,
    /// The raw gap `A+0x300 - A+0x920`, added whole to this tick's displacement (no speed, clamp or dt
    /// term); body gravity bit 4 cleared.
    Gap(Vec3),
}

/// `step` with the 0x406850 term. The outer gravity stage runs first with the gravity bit as the tick
/// began; the term then sets or clears the bit for the inner solver. `None` = no term (host paths that
/// manage the bit themselves).
pub fn step_pulled<X: Ext>(
    character: &mut Character,
    settings: &Settings,
    world: &StaticWorld,
    dt: f32,
    extra_displacement: Vec3,
    pull: Option<Pull>,
    log: &mut Log,
) -> Result<StepReport, String> {
    step_pulled_dynamic::<X>(character, settings, world, &[], dt, extra_displacement, pull, log)
}

/// `step_pulled` with dynamic candidates.
#[allow(clippy::too_many_arguments)]
pub fn step_pulled_dynamic<X: Ext>(
    character: &mut Character,
    settings: &Settings,
    world: &StaticWorld,
    dynamic: &[DynamicShape],
    dt: f32,
    extra_displacement: Vec3,
    pull: Option<Pull>,
    log: &mut Log,
) -> Result<StepReport, String> {
    if !dt.is_finite() || dt <= 0.0 || !character.velocity.is_finite() || !extra_displacement.is_finite() {
        return Err("Invalid solver step".into());
    }
    let saved = character.velocity;
    let mut actor = character.velocity;
    if character.gravity {
        actor.y = (x::<X>(actor.y) + x::<X>(dt) * x(settings.outer_gravity)).st();
    }
    let after_outer_y = actor.y;
    let mut extra_displacement = extra_displacement;
    match pull {
        Some(Pull::Gap(gap)) if gap.is_finite() => {
            extra_displacement += gap;
            character.gravity = false;
        }
        Some(Pull::Gap(_)) => return Err("Invalid pull point".into()),
        Some(Pull::Unset) => character.gravity = true,
        Some(Pull::OnWall) | None => {}
    }
    let proposed = add::<X>(scale::<X>(actor, x(dt)), extra_displacement);
    let inverse = (x::<X>(1.0) / x(dt)).st();
    character.velocity = scale::<X>(proposed, x(inverse));
    let after_wrapper_y = character.velocity.y;
    solve_dynamic::<X>(character, settings, world, dynamic, dt, log);
    if !character.position.is_finite() || !character.velocity.is_finite() {
        return Err("Solver produced a non-finite state".into());
    }
    character.body_velocity = character.velocity;
    character.velocity = Vec3::new(saved.x, character.velocity.y, saved.z);
    Ok(StepReport { after_outer_y, after_wrapper_y, contact: character.flags & flags::CONTACT != 0 })
}

/// Solver state that `mover::Controller` does not carry.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ControllerExtras {
    pub step_down_disabled: bool,
    pub stuck: i16,
    pub ground_normal: Vec4,
    pub ground_surface: Option<u16>,
    /// The contact generator's edge-start cache ([`Character::edge_cache`]).
    pub edge_cache: [u8; 32],
}

/// Run one native step on a `mover::Controller` (x87 extended model) against `world`.
pub fn step_controller(
    controller: &mut Controller,
    extras: &mut ControllerExtras,
    world: &StaticWorld,
    dt: f32,
    extra_displacement: Vec3,
    log: &mut Log,
) -> Result<StepReport, String> {
    step_controller_pulled(controller, extras, world, dt, extra_displacement, None, log)
}

/// `step_controller` with the `A+0x300` term (see `Pull`); the gravity bit is written back.
pub fn step_controller_pulled(
    controller: &mut Controller,
    extras: &mut ControllerExtras,
    world: &StaticWorld,
    dt: f32,
    extra_displacement: Vec3,
    pull: Option<Pull>,
    log: &mut Log,
) -> Result<StepReport, String> {
    step_controller_dynamic(controller, extras, world, &[], dt, extra_displacement, pull, log)
}

/// `step_controller_pulled` with the host's dynamic candidates (other characters' capsules, spec 3 step 7).
#[allow(clippy::too_many_arguments)]
pub fn step_controller_dynamic(
    controller: &mut Controller,
    extras: &mut ControllerExtras,
    world: &StaticWorld,
    dynamic: &[DynamicShape],
    dt: f32,
    extra_displacement: Vec3,
    pull: Option<Pull>,
    log: &mut Log,
) -> Result<StepReport, String> {
    let s = controller.support;
    let mut c = Character {
        position: controller.position,
        velocity: controller.velocity,
        body_velocity: controller.body_velocity,
        flags: (s.launch_motion as u32) * flags::LAUNCH_MOTION
            | (extras.step_down_disabled as u32) * flags::STEP_DOWN_DISABLED
            | (s.current_contact as u32) * flags::CONTACT
            | (s.supported as u32) * flags::SUPPORT
            | (s.previous_contact as u32) * flags::PREVIOUS_CONTACT,
        stuck: extras.stuck,
        misses: s.missed_contacts,
        ground_normal: extras.ground_normal,
        ground_surface: extras.ground_surface,
        active: true,
        gravity: controller.body_gravity,
        edge_cache: extras.edge_cache,
    };
    let report = step_pulled_dynamic::<f64>(&mut c, &Settings::new(controller.profile), world, dynamic, dt, extra_displacement, pull, log)?;
    controller.body_gravity = c.gravity;
    controller.position = c.position;
    controller.velocity = c.velocity;
    controller.body_velocity = c.body_velocity;
    controller.support.launch_motion = c.flags & flags::LAUNCH_MOTION != 0;
    controller.support.current_contact = c.flags & flags::CONTACT != 0;
    controller.support.supported = c.flags & flags::SUPPORT != 0;
    controller.support.previous_contact = c.flags & flags::PREVIOUS_CONTACT != 0;
    controller.support.missed_contacts = c.misses;
    extras.stuck = c.stuck;
    extras.ground_normal = c.ground_normal;
    extras.ground_surface = c.ground_surface;
    extras.edge_cache = c.edge_cache;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mover::DEFAULT_MARGIN;

    const R: f32 = 1.689_999_9;
    const M: f32 = 0.2;

    fn v(a: [f64; 3]) -> Vec3 {
        Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32)
    }

    struct Recorded {
        tri: [[f64; 3]; 3],
        top: [f64; 3],
        bottom: [f64; 3],
        d: [f64; 3],
        outcome: CastOutcome,
        t: f64,
        distance_sq: f64,
        direction: [f64; 3],
    }

    fn replay(r: &Recorded) {
        let capsule = Capsule { top: v(r.top), bottom: v(r.bottom), radius: R };
        let tri = [v(r.tri[0]), v(r.tri[1]), v(r.tri[2])];
        let out = cast::<f64>(&capsule, &tri, v(r.d), M);
        assert_eq!(out.outcome, r.outcome, "{out:?}");
        let close = |a: f32, b: f64| (f64::from(a) - b).abs() <= 2e-6 + 2e-6 * b.abs();
        assert!(close(out.t, r.t), "t {} vs {}", out.t, r.t);
        assert!(close(out.distance_sq, r.distance_sq), "mu {} vs {}", out.distance_sq, r.distance_sq);
        for k in 0..3 {
            assert!(close(out.direction[k], r.direction[k]), "dir {:?} vs {:?}", out.direction, r.direction);
        }
    }

    const FLOOR_A: [[f64; 3]; 3] = [[-100.0, 0.0, -100.0], [-100.0, 0.0, 100.0], [100.0, 0.0, 100.0]];
    const FLOOR_B: [[f64; 3]; 3] = [[-100.0, 0.0, -100.0], [100.0, 0.0, 100.0], [100.0, 0.0, -100.0]];

    #[test]
    fn constants_match_native_words() {
        assert_eq!(EPSILON_MOVE, 1e-4);
        assert_eq!(MILLI, 0.001);
        assert_eq!(RISING_GATE, 0.01);
        assert!((GJK_RELATIVE - 1.000_000_1e-6).abs() < 1e-13);
    }

    #[test]
    fn recorded_cast_floor_edge_step_down_hit() {
        // wall-head-on step 1, step-down cast against the floor triangle beside the diagonal.
        replay(&Recorded {
            tri: FLOOR_A,
            top: [0.10000000894069672, 2.819499969482422, 0.0],
            bottom: [0.10000000894069672, 1.8899999856948853, 0.0],
            d: [0.0, -0.4000000059604645, 0.0],
            outcome: CastOutcome::Hit,
            t: 0.003307759528979659,
            distance_sq: 3.5720996856689453,
            direction: [-0.026452604681253433, -0.999299943447113, 0.026456642895936966],
        });
    }

    #[test]
    fn recorded_cast_resting_floor_t_zero() {
        replay(&Recorded {
            tri: FLOOR_B,
            top: [0.0, 2.819499969482422, 0.0],
            bottom: [0.0, 1.8899999856948853, 0.0],
            d: [0.10000000894069672, -0.008166668005287647, 0.0],
            outcome: CastOutcome::Hit,
            t: 0.0,
            distance_sq: 3.5720999240875244,
            direction: [0.0, -1.0, 0.0],
        });
    }

    #[test]
    fn recorded_cast_gjk_early_termination_drift() {
        // Spec 7: GJK stops on the 0.001 improvement test, mu 5.544 instead of 3.572.
        replay(&Recorded {
            tri: FLOOR_B,
            top: [0.020333334803581238, 2.819499969482422, 0.0],
            bottom: [0.020333334803581238, 1.8899999856948853, 0.0],
            d: [0.0, -0.4000000059604645, 0.0],
            outcome: CastOutcome::MissBeyond,
            t: 1.1615878343582153,
            distance_sq: 5.544282913208008,
            direction: [0.004647449590265751, -0.9999892115592957, 0.0],
        });
    }

    #[test]
    fn recorded_cast_slope_three_loops() {
        replay(&Recorded {
            tri: [[-40.0, -14.558809280395508, -40.0], [-40.0, -14.558809280395508, 40.0], [40.0, 14.558809280395508, 40.0]],
            top: [0.2748546600341797, 3.040834426879883, 0.0],
            bottom: [0.2748546600341797, 2.111334800720215, 0.0],
            d: [0.0, -0.4000000059604645, 0.0],
            outcome: CastOutcome::Hit,
            t: 0.3001718819141388,
            distance_sq: 3.5720980167388916,
            direction: [0.10259318351745605, -0.9633072018623352, 0.2480199784040451],
        });
    }

    #[test]
    fn recorded_cast_step_riser_edge() {
        replay(&Recorded {
            tri: [[5.0, 0.5, -50.0], [5.0, 0.5, 50.0], [50.0, 0.5, 50.0]],
            top: [3.3999993801116943, 2.819499969482422, 0.0],
            bottom: [3.3999993801116943, 1.8899999856948853, 0.0],
            d: [0.0, -0.4000000059604645, 0.0],
            outcome: CastOutcome::Hit,
            t: 0.9599229693412781,
            distance_sq: 3.5720996856689453,
            direction: [0.8465611934661865, -0.5322914123535156, 0.0],
        });
    }

    #[test]
    fn recorded_cast_valley_and_steep_not_approaching() {
        replay(&Recorded {
            tri: [[0.0, 0.0, -20.0], [0.0, 0.0, 20.0], [20.0, 34.64101791381836, 20.0]],
            top: [0.6833333373069763, 6.210750102996826, 0.0],
            bottom: [0.6833333373069763, 5.281250476837158, 0.0],
            d: [0.0, -0.4000000059604645, 0.0],
            outcome: CastOutcome::Hit,
            t: 0.7942045331001282,
            distance_sq: 3.572099447250366,
            direction: [0.8660253882408142, -0.4999999701976776, 0.0],
        });
        replay(&Recorded {
            tri: [[-40.0, -69.28203582763672, -40.0], [40.0, 69.28203582763672, 40.0], [40.0, 69.28203582763672, -40.0]],
            top: [0.027568699792027473, 4.7572479248046875, 0.0],
            bottom: [0.027568699792027473, 3.8277482986450195, 0.0],
            d: [-0.17320507764816284, -0.30000004172325134, 0.0],
            outcome: CastOutcome::MissNotApproaching,
            t: 0.0,
            distance_sq: 3.5720982551574707,
            direction: [0.866025447845459, -0.4999999701976776, 0.0],
        });
    }

    #[test]
    fn recorded_cast_ceiling() {
        replay(&Recorded {
            tri: [[-100.0, 6.0, -100.0], [100.0, 6.0, -100.0], [100.0, 6.0, 100.0]],
            top: [0.0, 3.871166706085205, 0.0],
            bottom: [0.0, 2.941666603088379, 0.0],
            d: [0.0, 0.24250003695487976, 0.0],
            outcome: CastOutcome::Hit,
            t: 0.9848794937133789,
            distance_sq: 3.5720999240875244,
            direction: [0.0, 1.0, 0.0],
        });
    }

    /// A flat 16 x 16 floor of four quads in a two-leaf kd tree (split on x at 0).
    fn kd_floor(mask_quad: Option<u16>) -> tf_formats::nu20::kd_terrain::KdTerrain {
        use tf_formats::nu20::kd_terrain::{KdLeaf, KdNode, KdTerrain, Quad, Surface};
        let vertices: Vec<[f32; 3]> = vec![
            [-8.0, 0.0, -8.0], [0.0, 0.0, -8.0], [8.0, 0.0, -8.0],
            [-8.0, 0.0, 8.0], [0.0, 0.0, 8.0], [8.0, 0.0, 8.0],
            [-8.0, 0.0, 0.0], [0.0, 0.0, 0.0], [8.0, 0.0, 0.0],
        ];
        // Bounds word: min x / y / z and max x / y / z vertex selectors.
        let quad = |v: [u16; 4]| {
            let vs: Vec<[f32; 3]> = v.iter().map(|i| vertices[usize::from(*i)]).collect();
            let pick = |axis: usize, max: bool| {
                (0..4u16).fold(0u16, |best, k| {
                    let (b, c) = (vs[usize::from(best)][axis], vs[usize::from(k)][axis]);
                    if (max && c > b) || (!max && c < b) { k } else { best }
                })
            };
            let bounds = pick(0, false) | pick(1, false) << 2 | pick(2, false) << 4 | pick(0, true) << 6 | pick(1, true) << 8 | pick(2, true) << 10;
            Quad { v, bounds }
        };
        // Leaf 0 (far child, x <= 0): quads 0, 1; leaf 1 (near child, x >= 0): quads 2, 3.
        let quads = vec![quad([0, 6, 7, 1]), quad([6, 3, 4, 7]), quad([1, 7, 8, 2]), quad([7, 4, 5, 8])];
        let leaf = |first: u32, lo: f32, hi: f32| KdLeaf { min: [lo, 0.0, -8.0], max: [hi, 0.0, 8.0], first, count: 2 };
        KdTerrain {
            version: 4,
            vertices,
            quads,
            nodes: vec![
                KdNode { far_max: 0.0, near_min: 0.0, child: 2, axis: 0 },
                KdNode { far_max: 0.0, near_min: 0.0, child: 1, axis: 3 },
                KdNode { far_max: 0.0, near_min: 0.0, child: 0, axis: 3 },
            ],
            leaves: vec![leaf(0, -8.0, 0.0), leaf(2, 0.0, 8.0)],
            surfaces: vec![Surface { class: 1, mask: 0 }, Surface { class: 0, mask: mask_quad.unwrap_or(0) }],
            quad_surface: vec![0, 0, u8::from(mask_quad.is_some()), 0],
            edges: vec![0x0102, 0, 0, 0],
        }
    }

    #[test]
    fn kd_host_lists_quads_in_traversal_order_head_first() {
        let w = StaticWorld::from_kd(vec![std::sync::Arc::new(kd_floor(None))], CHARACTER_QUERY_MASK);
        assert_eq!(w.triangles.len(), 8);
        // Quad 0's triangles: (v2, v1, v0) and (v0, v3, v2), owner | 0x20000, edge bytes split.
        assert_eq!(w.triangles[0].vertices, [Vec3::new(0.0, 0.0, 0.0), Vec3::new(-8.0, 0.0, 0.0), Vec3::new(-8.0, 0.0, -8.0)]);
        assert_eq!(w.node_words(0), (0x02, 0));
        assert_eq!(w.node_words(1), (0x01, 0x20000));
        assert_eq!(w.class(0), Some(1));
        // The far child (node 2 = leaf 0: quads 0, 1) is popped first; the nodes are pushed at the
        // head, so the collection is the emission reversed.
        let all = w.query(Vec3::splat(-10.0), Vec3::splat(10.0));
        assert_eq!(all, vec![7, 6, 5, 4, 3, 2, 1, 0]);
        // A box right of x = 0.5 prunes the far child (its upper bound 0 < 0.5).
        assert_eq!(w.query(Vec3::new(0.5, -1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)), vec![7, 6, 5, 4]);
        // The character mask 0xff7f keeps a level-edge wall quad (word 0x80) and skips a word-0x08 quad.
        let m = StaticWorld::from_kd(vec![std::sync::Arc::new(kd_floor(Some(0x80)))], CHARACTER_QUERY_MASK);
        assert_eq!(m.query(Vec3::splat(-10.0), Vec3::splat(10.0)), vec![7, 6, 5, 4, 3, 2, 1, 0]);
        let m = StaticWorld::from_kd(vec![std::sync::Arc::new(kd_floor(Some(0x08)))], CHARACTER_QUERY_MASK);
        assert_eq!(m.query(Vec3::splat(-10.0), Vec3::splat(10.0)), vec![7, 6, 3, 2, 1, 0]);
    }

    #[test]
    fn mirrored_kd_host_mirrors_triangles_box_and_edge_bits() {
        let native = StaticWorld::from_kd(vec![std::sync::Arc::new(kd_floor(None))], CHARACTER_QUERY_MASK);
        let lab = StaticWorld::from_kd_mirrored_z(vec![std::sync::Arc::new(kd_floor(None))], CHARACTER_QUERY_MASK);
        let m = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
        let [a, b, c] = native.triangles[0].vertices;
        assert_eq!(lab.triangles[0].vertices, [m(a), m(c), m(b)]);
        // Edge bits follow their edges: native 0x02 (edge v1->v2) stays bit 1; 0x01 (v0->v1) -> bit 2.
        assert_eq!((lab.node_words(0).0, lab.node_words(1).0), (0x02, 0x04));
        // The mirror keeps each front on the same side (here the synthetic floor's fronts face down).
        let up = |t: &Triangle| {
            let [a, b, c] = t.vertices;
            (b - a).cross(c - a).y
        };
        assert!(up(&native.triangles[0]) * up(&lab.triangles[0]) > 0.0);
        // A lab box at z in [-1, -0.5] is native z in [0.5, 1]: same list as the native query.
        assert_eq!(
            lab.query(Vec3::new(0.5, -1.0, -1.0), Vec3::new(1.0, 1.0, -0.5)),
            native.query(Vec3::new(0.5, -1.0, 0.5), Vec3::new(1.0, 1.0, 1.0))
        );
    }

    #[test]
    fn kd_floor_walk_matches_the_list_host() {
        // The same flat floor through the kd host and the list host: a walk and a landing agree bit
        // for bit (no exact-t ties on a flat floor, so the order cannot matter).
        let kd = StaticWorld::from_kd(vec![std::sync::Arc::new(kd_floor(None))], CHARACTER_QUERY_MASK);
        let list = StaticWorld::new(kd.triangles.clone());
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let settings = Settings::new(profile);
        let start = Character::new(Vec3::new(-3.0, profile.center_offset + 0.3, -2.0), Vec3::new(4.0, 0.0, 3.0), 0);
        let (mut a, mut b) = (start, start);
        for _ in 0..90 {
            let mut log = Log::default();
            step::<f64>(&mut a, &settings, &kd, 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
            step::<f64>(&mut b, &settings, &list, 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
            assert_eq!(a, b);
        }
        assert!(a.flags & flags::CONTACT != 0);
    }

    fn floor_world() -> StaticWorld {
        let t = |a: [[f64; 3]; 3]| Triangle { vertices: [v(a[0]), v(a[1]), v(a[2])], surface: None };
        StaticWorld::new(vec![t(FLOOR_A), t(FLOOR_B)])
    }

    #[test]
    fn another_character_blocks_the_capsule() {
        // Walking into another character's capsule stops at the two radii plus the margin (spec 4.1 R), it is
        // never ground, and with no candidate the walk passes through.
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let settings = Settings::new(profile);
        let world = floor_world();
        let y = profile.center_offset;
        let other = DynamicShape {
            a: Vec3::new(-25.0, y - profile.half_segment, 10.0),
            b: Vec3::new(-25.0, y + profile.half_segment, 10.0),
            radius: profile.radius,
            axes: [Vec3::ZERO; 3],
            character: true,
            body: None,
        };
        let start = Character::new(Vec3::new(-30.0, y, 10.0), Vec3::new(6.0, 0.0, 0.0), 0);
        let (mut blocked, mut free) = (start, start);
        for _ in 0..120 {
            let mut log = Log::default();
            step_pulled_dynamic::<f64>(&mut blocked, &settings, &world, &[other], 1.0 / 60.0, Vec3::ZERO, None, &mut log).unwrap();
            step::<f64>(&mut free, &settings, &world, 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
        }
        let gap = -25.0 - blocked.position.x;
        let reach = 2.0 * profile.radius + profile.margin;
        assert!((gap - reach).abs() < 0.05, "stopped {gap} short, reach {reach}");
        assert!(free.position.x > -20.0, "no candidate: walked on to {}", free.position.x);
        assert!((blocked.position.y - y).abs() < 0.01, "stays on the floor");
    }

    #[test]
    fn resting_on_floor_keeps_contact_and_support() {
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let settings = Settings::new(profile);
        let mut c = Character::new(Vec3::new(-30.0, profile.center_offset, 10.0), Vec3::ZERO, 0);
        let mut log = Log::default();
        for _ in 0..3 {
            step::<f64>(&mut c, &settings, &floor_world(), 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
        }
        assert_eq!(c.position, Vec3::new(-30.0, profile.center_offset, 10.0));
        assert_eq!(c.flags, flags::CONTACT | flags::SUPPORT | flags::PREVIOUS_CONTACT);
        assert_eq!(c.ground_normal, Vec4::new(0.0, 1.0, 0.0, 1.0));
        assert_eq!((c.misses, c.stuck, log.stats), (0, 0, Stats::default()));
    }

    #[test]
    fn sunk_capsule_is_pushed_to_touching_along_face_normal() {
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let settings = Settings::new(profile);
        let mut c = Character::new(Vec3::new(-30.0, profile.center_offset - 0.5, 10.0), Vec3::ZERO, 0);
        let mut log = Log::default();
        step::<f64>(&mut c, &settings, &floor_world(), 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
        assert!((profile.foot(c.position) + 0.2).abs() < 1e-6);
        let mut flipped = floor_world();
        for t in &mut flipped.triangles {
            t.vertices.swap(1, 2);
        }
        let mut c = Character::new(Vec3::new(-30.0, profile.center_offset - 0.5, 10.0), Vec3::ZERO, 0);
        let before = c.position;
        step::<f64>(&mut c, &settings, &flipped, 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
        assert_eq!(c.position.y, before.y, "back faces produce no contact");
    }

    /// xorshift32 in [lo, hi).
    fn uniform(state: &mut u32, lo: f32, hi: f32) -> f32 {
        *state ^= *state << 13;
        *state ^= *state >> 17;
        *state ^= *state << 5;
        lo + (hi - lo) * (*state >> 8) as f32 / (1u32 << 24) as f32
    }

    #[test]
    fn extended_generator_at_24_bits_equals_the_rigid_body_routine() {
        // The transcription with native store points must collapse to the verified f32 routine
        // when every register result is a stored float.
        let mut seed = 0x2468_ace1u32;
        let (mut with_points, mut fallbacks, mut clipped, mut cache_writes) = (0, 0, 0, 0);
        for _ in 0..20_000 {
            let mut r = |lo, hi| uniform(&mut seed, lo, hi);
            let t = [Vec3::new(r(-3.0, 3.0), r(-3.0, 3.0), r(-3.0, 3.0)), Vec3::new(r(-3.0, 3.0), r(-3.0, 3.0), r(-3.0, 3.0)), Vec3::new(r(-3.0, 3.0), r(-3.0, 3.0), r(-3.0, 3.0))];
            let bottom = Vec3::new(r(-2.0, 2.0), r(-2.0, 2.0), r(-2.0, 2.0));
            let axis = Vec3::new(r(-1.0, 1.0), r(-1.0, 1.0), r(-1.0, 1.0));
            let top = bottom + axis * r(0.0, 2.0);
            let capsule = Capsule { top, bottom, radius: r(0.2, 2.0) };
            let bits = (r(0.0, 8.0) as u8) & 7;
            let key = r(0.0, 64.0) as u32;
            let cache: [u8; 32] = std::array::from_fn(|_| (r(0.0, 3.0) as u8).min(2));
            let (mut a, mut b) = (cache, cache);
            let extended = capsule_triangle_extended::<f32>(&t, bits, key, &capsule, &mut a);
            let (shared, unported) = capsule_triangle_shared(&t, bits, key, &capsule, 0.5, &mut b);
            assert_eq!(unported, 0);
            assert_eq!(a, b, "cache");
            assert_eq!(extended.len(), shared.len(), "{t:?} {capsule:?}");
            for (p, q) in extended.iter().zip(&shared) {
                let bits3 = |v: Vec3| v.to_array().map(f32::to_bits);
                assert_eq!((bits3(p.point), bits3(p.normal), p.depth.to_bits(), p.index, p.fallback),
                           (bits3(q.point), bits3(q.normal), q.depth.to_bits(), q.index, q.fallback), "{t:?} {capsule:?}");
            }
            with_points += usize::from(!shared.is_empty());
            fallbacks += usize::from(shared.first().is_some_and(|p| p.fallback));
            clipped += usize::from(shared.first().is_some_and(|p| !p.fallback));
            cache_writes += usize::from(b != cache);
        }
        assert!(with_points > 2_000 && fallbacks > 100 && clipped > 1_000 && cache_writes > 100,
                "{with_points} {fallbacks} {clipped} {cache_writes}");
    }

    #[test]
    fn outside_corner_overlap_is_pushed_out_along_the_edge_direction() {
        // A wall face x = 4 (facing -x) ending at the vertical edge z = 4; the core 1.4 from the
        // edge diagonally: one fallback point on the edge axis, depth r - 1.4.
        let t = [Vec3::new(4.0, -5.0, 4.0), Vec3::new(4.0, 30.0, 50.0), Vec3::new(4.0, 30.0, 4.0)];
        let a = 1.4 * std::f32::consts::FRAC_1_SQRT_2;
        let capsule = Capsule::at::<f64>(Vec3::new(4.0 - a, 2.35475, 4.0 - a), 0.46475, R);
        let mut cache = [0; 32];
        let points = capsule_triangle_extended::<f64>(&t, 0, 0, &capsule, &mut cache);
        assert_eq!(points.len(), 1);
        let p = points[0];
        assert!(p.fallback && p.index == 1);
        assert!((p.depth - (R - 1.4)).abs() < 1e-4, "{p:?}");
        assert!((p.normal - Vec3::new(1.0, 0.0, 1.0).normalize()).length() < 1e-5, "{p:?}");
    }

    #[test]
    fn pull_gap_moves_the_whole_gap_in_one_tick_without_gravity() {
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        // Free space well above the floor; gravity bit already off (as the DroneMig hook leaves it).
        let mut controller = Controller::new(profile, Vec3::new(-30.0, 40.0, 10.0));
        controller.body_gravity = false;
        let mut extras = ControllerExtras::default();
        let mut log = Log::default();
        let start = controller.position;
        let gap = Vec3::new(1.5, -0.25, 2.0);
        step_controller_pulled(&mut controller, &mut extras, &floor_world(), 1.0 / 60.0, Vec3::ZERO, Some(Pull::Gap(gap)), &mut log).unwrap();
        assert!((controller.position - (start + gap)).length() < 1e-4, "{:?}", controller.position - start);
        assert!(!controller.body_gravity);
        // Unset: the bit comes back on; the outer stage of this tick still ran without it.
        let before = controller.position;
        step_controller_pulled(&mut controller, &mut extras, &floor_world(), 1.0 / 60.0, Vec3::ZERO, Some(Pull::Unset), &mut log).unwrap();
        assert!(controller.body_gravity);
        assert!(controller.position.y < before.y);
        // On wall: the bit is left alone.
        controller.body_gravity = false;
        step_controller_pulled(&mut controller, &mut extras, &floor_world(), 1.0 / 60.0, Vec3::ZERO, Some(Pull::OnWall), &mut log).unwrap();
        assert!(!controller.body_gravity);
    }

    #[test]
    fn controller_adapter_round_trips_support_bits() {
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let mut controller = Controller::new(profile, Vec3::new(-30.0, 0.3, 10.0));
        let mut extras = ControllerExtras::default();
        let mut log = Log::default();
        step_controller(&mut controller, &mut extras, &floor_world(), 1.0 / 60.0, Vec3::ZERO, &mut log).unwrap();
        assert!(controller.support.current_contact && controller.support.supported);
        assert!(controller.foot().y.abs() < 1e-6);
        assert_eq!(extras.ground_normal, Vec4::new(0.0, 1.0, 0.0, 1.0));
    }
}

