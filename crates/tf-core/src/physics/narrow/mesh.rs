//! Kd-mesh child against a box, sphere or capsule: the pair 0x63b8d0 (table entries (1, 3..7)) and its triangle
//! loop 0x63b450 (physics-contacts.md 12).
//!
//! 1. The other shape's box (vtable +0x10) is moved into the mesh's local space (0x62a890 through the inverse
//!    matrix) and the kd tree lists the overlapped quads in traversal order (query 0x62b5b0 -> 0x62a550 into a
//!    collection of at most 500), with the surface mask global 0x2bf2a94 ORed with the other shape's word
//!    `[+0xc]+0x1a` while it runs (null material: unchanged). The word is [EMU] here: the oracles' allocator fill
//!    0xcdcd. Live, the player capsule's material word reads 0 (batch 95); props' materials are unmeasured.
//! 2. Per listed quad, a stack triangle node (vtable 0x6a0470, type 2, no material) takes (v2, v1, v0) through the
//!    mesh matrix (0x611d70), edge byte = the quad's edge word low byte, owner word = the quad index, and runs the
//!    (2, type) pair function with it as shape A; then, unless v2 == v3, (v0, v3, v2) with the high byte and owner
//!    | 0x20000. The node is the same stack object for every triangle, so its identity (the capsule pair's owner)
//!    is one constant.
use super::{ContactPoint, MeshChildShape, NarrowCtx, ShapeRef};
use crate::physics::host::Tri;

/// The stack triangle node's identity ([`super::Owner::Node`]) for the mesh pair's triangles.
pub const MESH_NODE: u32 = 0xffff_fffe;
/// The collection capacity 0x1f4 (pushed at 0x63b935).
pub const MAX_QUADS: usize = 500;
/// The material word +0x1a as the EMU oracles see it (allocator fill). [INFERRED for props: unmeasured live; the
/// player capsule's material reads 0 live, so props may too: only matters for prop meshes with non-zero quad words.]
pub const MATERIAL_WORD: u16 = 0xcdcd;

pub fn mesh_pair(m: &MeshChildShape, other: ShapeRef, list: &mut Vec<ContactPoint>, ctx: &mut NarrowCtx) {
    let Some(terrain) = ctx.meshes.get(m.mesh as usize).cloned() else { return };
    let ((lo, hi), material) = match other {
        ShapeRef::Box(s, _) => (s.aabb(), s.material.is_some()),
        ShapeRef::Sphere(s, _) => (s.aabb(), s.material.is_some()),
        ShapeRef::Capsule(c, _) => (c.aabb(), c.material.is_some()),
        _ => return,
    };
    let mask = if material { ctx.query_mask | MATERIAL_WORD } else { ctx.query_mask };
    let (llo, lhi) = match &m.matrix {
        Some(x) => x.box_to_local(glam::Vec3::from_array(lo), glam::Vec3::from_array(hi)),
        None => (glam::Vec3::from_array(lo), glam::Vec3::from_array(hi)),
    };
    let mut quads = terrain.query(llo.to_array(), lhi.to_array(), mask);
    ctx.stats.mesh_pairs += 1;
    if quads.len() > MAX_QUADS {
        ctx.stats.mesh_quads_capped += 1;
        quads.truncate(MAX_QUADS);
    }
    for q in quads {
        for t in terrain.triangles(q) {
            let v = match &m.matrix {
                Some(x) => t.vertices.map(|p| x.point(p)),
                None => t.vertices,
            };
            let tri = Tri { v, internal_edges: t.edge_bits, material: None, owner: t.owner, class: 0 };
            ctx.stats.mesh_triangles += 1;
            super::generic(ShapeRef::Tri { tri: &tri, node: MESH_NODE }, other, list, ctx);
        }
    }
}
