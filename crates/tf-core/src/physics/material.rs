//! Physics material (0x1c bytes, ctor 0x623730). Slot +0 is the friction coefficient; the pair
//! coefficient is the smaller of the two (contact build 0x633e80). Slot +0x10 (0.1 by default) is
//! not read by any contact code (no restitution exists in the contact rows) and is kept only as
//! data for hosts.

/// Index into the world's material table; [`MaterialId::DEFAULT`] is the world default
/// (world+0x2c), used wherever the engine finds a null material pointer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct MaterialId(pub u32);

impl MaterialId {
    pub const DEFAULT: MaterialId = MaterialId(0);
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// +0x00 friction (default 0.5).
    pub friction: f32,
    /// +0x10 (default 0.1): never read by the contact pipeline [Observed].
    pub unused_0x10: f32,
}

impl Default for Material {
    fn default() -> Self {
        Self { friction: 0.5, unused_0x10: f32::from_bits(0x3dcc_cccd) }
    }
}

/// Pair friction: min(a, b) with the native compare (`a < b ? a : b`).
#[inline]
pub fn pair_friction(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}
