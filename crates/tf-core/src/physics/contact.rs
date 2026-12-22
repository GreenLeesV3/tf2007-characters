//! Contact joints (0x60 bytes, vtable 0x6aa650; ctor 0x6424c0, update 0x642500) and the per-pair
//! contact build 0x633e80 (physics-contacts.md §3.6): slop reduction, min friction, persistence
//! matching by (clip index, owner A, owner B) with warm-started impulses.

use super::material::{Material, MaterialId, pair_friction};
use super::math::V3;
use super::narrow::{ContactPoint, Owner};

const DEPTH_OFFSET: f32 = f32::from_bits(0x3c23_d70a); // 0.01

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactJoint {
    /// +0x20 point (on shape A's side: the level surface for static pairs).
    pub point: V3,
    /// +0x2c clamp(d - 0.01, 0, 0.01) of the slop-reduced depth d.
    pub depth: f32,
    /// +0x30 normal from B into A.
    pub normal: V3,
    /// +0x3c friction.
    pub mu: f32,
    /// +0x40 clip index.
    pub index: u32,
    /// +0x18 / +0x1c owners.
    pub owner_a: Owner,
    pub owner_b: Owner,
    /// +0x48 / +0x4c / +0x50 accumulated impulses (normal, tangent 1, tangent 2): warm start.
    pub lambda: [f32; 3],
}

/// Joint depth 0x642500: clamp(d - 0.01, 0, 0.01), both tests strict.
pub fn joint_depth(d: f32) -> f32 {
    let x = d - DEPTH_OFFSET;
    if x < 0.0 {
        0.0
    } else if x > DEPTH_OFFSET {
        DEPTH_OFFSET
    } else {
        x
    }
}

impl ContactJoint {
    fn update(&mut self, p: &ContactPoint) {
        self.point = p.point;
        self.normal = p.normal;
        self.depth = joint_depth(p.depth);
    }
}

/// Turns a reduced point list into the pair's joints. Every point's depth is reduced by the
/// slop in place (the list then goes to the callback); points still negative make no joint.
/// Matched joints keep their impulses; new joints start from zero; unmatched old joints are
/// destroyed. The new joint list reads in reverse point order (each joint is linked at the head).
pub fn build_joints(
    joints: &mut Vec<ContactJoint>,
    points: &mut [ContactPoint],
    slop: f32,
    materials: &[Material],
) {
    let friction = |m: Option<MaterialId>| materials[m.unwrap_or(MaterialId::DEFAULT).0 as usize].friction;
    let mut old = std::mem::take(joints);
    let mut fresh: Vec<ContactJoint> = Vec::with_capacity(points.len());
    for p in points.iter_mut() {
        p.depth = p.depth - slop;
        if p.depth < 0.0 {
            continue;
        }
        let mu = pair_friction(friction(p.material_a), friction(p.material_b));
        let found = old.iter().position(|j| j.index == p.index && j.owner_a == p.owner_a && j.owner_b == p.owner_b);
        let mut j = match found {
            Some(i) => old.remove(i),
            None => ContactJoint {
                point: [0.0; 3],
                depth: 0.0,
                normal: [0.0; 3],
                mu,
                index: p.index,
                owner_a: p.owner_a,
                owner_b: p.owner_b,
                lambda: [0.0; 3],
            },
        };
        j.update(p);
        j.mu = mu;
        fresh.insert(0, j);
    }
    *joints = fresh;
}
