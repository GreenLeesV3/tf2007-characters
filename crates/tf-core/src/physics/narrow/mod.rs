//! Narrowphase: box vs static triangle (0x63a980), box vs box (0x63e4c0), the feature clipper
//! (0x626a80 / 0x626660), the manifold reduction (0x633a80) and the time-of-impact cast
//! (conservative advancement 0x641c50 over the GJK 0x6414a0).
//!
//! Point lists follow the engine's linked lists: index 0 is the head and the clipper links every
//! new point at the head, so a list reads in reverse generation order.

pub mod advance;
pub mod box_box;
pub mod box_triangle;
pub mod capsule;
pub mod clip;
pub mod mesh;
pub mod pretest;
pub mod reduce;
pub mod sphere;

use super::BodyId;
use super::compound::{CapsuleShape, MeshChildShape, SphereShape};
use super::host::Tri;
use super::material::MaterialId;
use super::math::V3;
use super::shape::BoxShape;

/// Feature owner (point +0x34 / +0x38, joint +0x18 / +0x1c), used for persistence matching.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Owner {
    /// A static triangle node, by its host owner word (node +0x18): box-triangle and
    /// triangle-sphere points.
    Triangle(u32),
    /// A static triangle node by its identity (the node pointer): the triangle-capsule pair
    /// 0x639d60 overrides the feature owner with the node itself. A static pair refresh
    /// reuses pooled identities in emission order, allowing matching joints to warm-start.
    Node(u32),
    /// A body's box shape.
    Shape(BodyId),
    /// Child `n` (list order) of a compound body's shape list: the points of a list pair carry
    /// the child shapes as owners (0x639200 runs the child pairs).
    Child(BodyId, u16),
}

/// A shape handed to a pair function, with its owner and type byte (+0x05).
#[derive(Clone, Copy, Debug)]
pub enum ShapeRef<'a> {
    /// Type 2: a static triangle node; `node` is its per-query identity ([`Owner::Node`]).
    Tri { tri: &'a Tri, node: u32 },
    /// Type 4.
    Box(&'a BoxShape, Owner),
    /// Type 6.
    Sphere(&'a SphereShape, Owner),
    /// Type 7.
    Capsule(&'a CapsuleShape, Owner),
    /// Type 1: a kd-mesh child.
    Mesh(&'a MeshChildShape, Owner),
}

impl ShapeRef<'_> {
    /// The shape type byte (+0x05) that orders a pair and indexes the pair table.
    pub fn type_byte(&self) -> u8 {
        match self {
            ShapeRef::Mesh(..) => 1,
            ShapeRef::Tri { .. } => 2,
            ShapeRef::Box(..) => 4,
            ShapeRef::Sphere(..) => 6,
            ShapeRef::Capsule(..) => 7,
        }
    }
}

/// Mutable state the pair functions touch besides the point list.
pub struct NarrowCtx<'a> {
    pub stats: &'a mut NarrowStats,
    /// The triangle-capsule edge-start cache 0x2bf2c28[32] (a global natively: one per engine,
    /// here one per world), indexed by the triangle's owner word & 31; the segment-triangle test
    /// starts its three edge tests at the stored edge and stores the edge that separated.
    pub edge_cache: &'a mut [u8; 32],
    /// The world's kd meshes (kd-mesh children) and the query mask global 0x2bf2a94.
    pub meshes: &'a [std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>],
    pub query_mask: u16,
}

/// The generic pair 0x626570 over the pair table filled by 0x626390: the shape with the lower
/// type byte goes first; when the two were swapped, the normals of the new points are negated
/// (owners, points and depths stay as the function made them). Pairs the table has no function
/// for produce nothing.
pub fn generic(a: ShapeRef, b: ShapeRef, list: &mut Vec<ContactPoint>, ctx: &mut NarrowCtx) {
    let before = list.len();
    let swapped = a.type_byte() > b.type_byte();
    let (lo, hi) = if swapped { (b, a) } else { (a, b) };
    match (lo, hi) {
        (ShapeRef::Tri { tri, node }, ShapeRef::Box(s, o)) => box_triangle::box_triangle_node(tri, node, o, s, list, ctx.stats),
        (ShapeRef::Tri { tri, node }, ShapeRef::Capsule(c, o)) => capsule::tri_capsule(tri, node, c, o, list, ctx),
        (ShapeRef::Tri { tri, .. }, ShapeRef::Sphere(s, o)) => sphere::tri_sphere(tri, s, o, list),
        (ShapeRef::Box(sa, oa), ShapeRef::Box(sb, ob)) => box_box::box_box_owned(oa, sa, ob, sb, list, ctx.stats),
        (ShapeRef::Box(s, oa), ShapeRef::Capsule(c, ob)) => capsule::box_capsule(s, oa, c, ob, list, ctx.stats),
        (ShapeRef::Box(s, oa), ShapeRef::Sphere(p, ob)) => sphere::box_sphere(s, oa, p, ob, list),
        (ShapeRef::Sphere(sa, oa), ShapeRef::Sphere(sb, ob)) => sphere::sphere_sphere(sa, oa, sb, ob, list, ctx.stats),
        (ShapeRef::Sphere(s, oa), ShapeRef::Capsule(c, ob)) => sphere::sphere_capsule(s, oa, c, ob, list),
        (ShapeRef::Capsule(ca, oa), ShapeRef::Capsule(cb, ob)) => capsule::capsule_capsule(ca, oa, cb, ob, list),
        (ShapeRef::Mesh(m, _), other @ (ShapeRef::Box(..) | ShapeRef::Sphere(..) | ShapeRef::Capsule(..))) => mesh::mesh_pair(m, other, list, ctx),
        _ => {}
    }
    if swapped {
        // New points are linked at the head of the list.
        let added = list.len() - before;
        for p in list.iter_mut().take(added) {
            p.normal = [-p.normal[0], -p.normal[1], -p.normal[2]];
        }
    }
}

/// A contact point (0x40 bytes, ctor 0x6264b0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPoint {
    /// +0x00: on the incident feature (the level surface for box-triangle, shape A's face for
    /// box-box).
    pub point: V3,
    /// +0x10: unit normal from shape B into shape A (from the prop into the level).
    pub normal: V3,
    /// +0x24: penetration; reduced by the slop in the contact build before the callback.
    pub depth: f32,
    /// +0x28: 1-based position in the clipped polygon.
    pub index: u32,
    /// +0x2c / +0x30 materials of the incident (A) and reference (B) feature.
    pub material_a: Option<MaterialId>,
    pub material_b: Option<MaterialId>,
    /// +0x34 / +0x38 owners.
    pub owner_a: Owner,
    pub owner_b: Owner,
}

/// Prepend to an engine list (head = index 0).
#[inline]
pub(crate) fn prepend(list: &mut Vec<ContactPoint>, p: ContactPoint) {
    list.insert(0, p);
}

/// Counters for native paths no recorded case reaches (kept loud, never silent).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NarrowStats {
    /// Shape flag 0x8 without 0x20 (a driven car's body box): triangle-box pre-tests 0x63a530 run, of them the
    /// back-side skips and the single fallback points (pretest.rs).
    pub alt_triangle_path: u64,
    pub pretest_back_side: u64,
    pub pretest_single_points: u64,
    /// Clipper vertex / edge-edge branch [OPEN] (never reached by boxes, triangles and capsules:
    /// spheres and capsule-capsule pairs have their own point functions).
    pub clip_point_branch: u64,
    /// Sphere-sphere pairs with coincident centres: the native function asserts ("Two
    /// Concentric Spheres!!"); the port makes no point and counts them.
    pub concentric_spheres: u64,
    /// Kd-mesh pairs whose query listed more than the native collection's 500 quads (0x1f4: the native append
    /// asserts); the port keeps the first 500 and counts them.
    pub mesh_quads_capped: u64,
    /// Kd-mesh pairs run (0x63b8d0) and the mesh triangles they tested.
    pub mesh_pairs: u64,
    pub mesh_triangles: u64,
}
