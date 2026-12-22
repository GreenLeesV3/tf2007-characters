//! Box shape (type 4, 0x70 bytes, ctor 0x62f050, vtable 0x6aa218). Props and car bodies are boxes;
//! POLE / SMALL / CYLINDER hold types are boxes too (physics-contacts.md §2).

use super::material::MaterialId;
use super::math::{M4, V3, row};

/// Shape flag byte +0x04.
pub mod flags {
    /// Bits 0x1 / 0x2 / 0x4 set for every box (0x4 again on add).
    pub const BOX_DEFAULT: u8 = 0x07;
    /// Bit 0x1, required (with [`CONTINUOUS_STATIC`]) by the static-pair sweep.
    pub const ENABLED: u8 = 0x01;
    /// Bit 0x4: the body gets a static-world pair when added (0x622340 at 0x62246f). Character capsules clear it
    /// (0x623810, COLL-12).
    pub const STATIC_PAIR: u8 = 0x04;
    /// 0x08: continuous (time-of-impact pair; broadphase box widened by 0.1 v).
    pub const CONTINUOUS: u8 = 0x08;
    /// 0x10: skip the internal-edge normal fix of the triangle test.
    pub const NO_EDGE_FIX: u8 = 0x10;
    /// 0x20: continuous against static geometry.
    pub const CONTINUOUS_STATIC: u8 = 0x20;
    /// Both continuous bits, as the throw sets them (0x44d77a) and the contact rule clears them.
    pub const THROWN: u8 = CONTINUOUS | CONTINUOUS_STATIC;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxShape {
    /// +0x20 half extents.
    pub half: V3,
    /// +0x04 flags ([`flags`]).
    pub flags: u8,
    /// +0x06 collision group 0..15 (props use 3).
    pub group: u8,
    /// +0x0c material (None = the world default).
    pub material: Option<MaterialId>,
    /// +0x30..+0x6c: the shape's own copy of the body matrix (rows right / up / forward and the
    /// position), written by the shape's matrix setter (vtable +4) after every matrix sync.
    pub matrix: M4,
    /// World AABB half extents kept in the matrix row w slots (+0x3c/+0x4c/+0x5c), recomputed
    /// only when the matrix is set (0x62dd50), not when the half extents change.
    pub extent: V3,
}

impl BoxShape {
    pub fn new(half: V3, flags: u8, group: u8, material: Option<MaterialId>) -> Self {
        let mut s = Self { half, flags, group, material, matrix: super::math::IDENTITY, extent: [0.0; 3] };
        s.set_matrix(&super::math::IDENTITY);
        s
    }
    /// Shape matrix setter (vtable +4, 0x62f030) and the extent update 0x62dd50:
    /// ext_x = (|m00| hx + |m20| hz) + |m10| hy, ext_y = (|m11| hy + |m21| hz) + |m01| hx,
    /// ext_z = (|m12| hy + |m22| hz) + |m02| hx.
    pub fn set_matrix(&mut self, m: &M4) {
        self.matrix = *m;
        let h = self.half;
        let a = |i: usize| m[i].abs();
        self.extent = [
            (a(0) * h[0] + a(8) * h[2]) + a(4) * h[1],
            (a(5) * h[1] + a(9) * h[2]) + a(1) * h[0],
            (a(6) * h[1] + a(10) * h[2]) + a(2) * h[0],
        ];
    }
    pub fn rows(&self) -> [V3; 3] {
        [row(&self.matrix, 0), row(&self.matrix, 1), row(&self.matrix, 2)]
    }
    pub fn position(&self) -> V3 {
        row(&self.matrix, 3)
    }
    /// AABB (vtable +0x10, 0x62dc70): lo = pos - ext, hi = ext + pos from the stored extents.
    pub fn aabb(&self) -> (V3, V3) {
        let p = self.position();
        let e = self.extent;
        ([p[0] - e[0], p[1] - e[1], p[2] - e[2]], [e[0] + p[0], e[1] + p[1], e[2] + p[2]])
    }
}

/// Inclusive AABB overlap.
pub fn aabb_overlap(a: &(V3, V3), b: &(V3, V3)) -> bool {
    (0..3).all(|k| a.0[k] <= b.1[k] && a.1[k] >= b.0[k])
}
