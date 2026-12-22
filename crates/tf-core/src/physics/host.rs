//! Host boundary (physics-contacts.md §6.1): static triangles by AABB and the contact listener.

use super::BodyId;
use super::material::MaterialId;
use super::math::V3;
use super::narrow::ContactPoint;
use super::shape::flags as shape_flags;

/// One static level triangle (a type-2 node of the static world).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tri {
    /// World vertices, one-sided: the front is where cross(v1 - v0, v2 - v1) points.
    pub v: [V3; 3],
    /// Node byte +0x14: bit i marks edge v_i -> v_(i+1) as internal (shared with a coplanar or
    /// concave neighbour); the internal-edge fix then uses the face normal across that edge.
    pub internal_edges: u8,
    /// Node +0x0c. [Observed] The box-triangle path never reads it (the triangle side of every
    /// contact point carries a null material, i.e. the world default); kept for hosts and counted
    /// in [`super::Stats::triangle_materials_ignored`] when set.
    pub material: Option<MaterialId>,
    /// Node +0x18, the contact owner used by joint persistence matching (0 in the oracle level).
    pub owner: u32,
    /// The surface record's +0x14 low byte (KdTerrain ctor 0x62b033): the terrain class (0 Unused, 1 Tarmac, 2 Grass,
    /// 3 Sand, 4 Mud, 5 Building; 6 / 7 / 128 unnamed). A wheel ray keeps it as the wheel material (character-sounds.md
    /// "AUD-8"); 0 when the host has none.
    pub class: u8,
}

impl Tri {
    pub fn new(v: [V3; 3], internal_edges: u8) -> Self {
        Self { v, internal_edges, material: None, owner: 0, class: 0 }
    }
    /// The terrain class of the triangle's surface record.
    pub fn with_class(mut self, class: u8) -> Self {
        self.class = class;
        self
    }
}

/// Static geometry query (static world vtable +0x28, 0x6356f0).
pub trait StaticGeometry {
    /// Append the triangles whose bounds overlap [lo, hi] in the order the engine visits them.
    fn triangles_in_aabb(&self, lo: V3, hi: V3, out: &mut Vec<Tri>);
}

/// A plain triangle list. The engine's static collection links each queried node at the head of
/// its list, so overlapping triangles are visited in reverse insertion order, as the oracle's
/// level query does [HOST].
#[derive(Clone, Debug, Default)]
pub struct TriangleSoup {
    pub tris: Vec<Tri>,
    /// Lookup grid over `tris` [host]; None = scan them all.
    pub grid: Option<std::sync::Arc<crate::grid::Grid>>,
}

impl TriangleSoup {
    pub fn with_grid(mut self, cell: f32) -> Self {
        let boxes = self.tris.iter().map(|t| {
            let f = |pick: fn(f32, f32) -> f32| [0, 1, 2].map(|k| pick(pick(t.v[0][k], t.v[1][k]), t.v[2][k]));
            (f(f32::min), f(f32::max))
        });
        self.grid = Some(std::sync::Arc::new(crate::grid::Grid::build(boxes, cell)));
        self
    }
}

impl StaticGeometry for TriangleSoup {
    fn triangles_in_aabb(&self, lo: V3, hi: V3, out: &mut Vec<Tri>) {
        let mut test = |t: &Tri| {
            let inside = (0..3).all(|k| {
                let mn = t.v[0][k].min(t.v[1][k]).min(t.v[2][k]);
                let mx = t.v[0][k].max(t.v[1][k]).max(t.v[2][k]);
                mn <= hi[k] && mx >= lo[k]
            });
            if inside {
                out.push(*t);
            }
        };
        match &self.grid {
            Some(g) => g.candidates(lo, hi).into_iter().rev().for_each(|i| test(&self.tris[i as usize])),
            None => self.tris.iter().rev().for_each(test),
        }
    }
}

/// No static geometry.
pub struct NoGeometry;
impl StaticGeometry for NoGeometry {
    fn triangles_in_aabb(&self, _: V3, _: V3, _: &mut Vec<Tri>) {}
}

/// The pair handed to the contact listener. Slot `a` is `None` for the static world pair (the
/// static world is shape A of every static pair; the body is B).
#[derive(Clone, Copy, Debug)]
pub struct PairView {
    pub a: Option<BodyId>,
    pub b: BodyId,
    /// Host entity "thrown" flags (entity +0xa9 & 8) of the two bodies (false for static).
    pub thrown: [bool; 2],
    /// Shape flag bytes of the two shapes (0 for the static world).
    pub shape_flags: [u8; 2],
}

/// What the listener asks the world to change after a contact build.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContactAction {
    /// Clear shape flags 0x28 (continuous) of shape A / shape B.
    pub clear_continuous: [bool; 2],
}

/// World contact callback (world+0x194, game 0x50aa20): called once per pair build that produced
/// points, after the joints are made and before the solve, with the full reduced point list
/// (depth already reduced by the slop; negative points did not make joints).
pub trait ContactListener {
    fn on_contacts(&mut self, pair: &PairView, points: &[ContactPoint]) -> ContactAction;
}

/// Ignores contacts.
pub struct NullListener;
impl ContactListener for NullListener {
    fn on_contacts(&mut self, _: &PairView, _: &[ContactPoint]) -> ContactAction {
        ContactAction::default()
    }
}

/// The one physics-changing rule of the game callback (§6.3): when either entity is thrown,
/// every shape of the pair that has flag 0x20 loses flags 0x28.
pub fn thrown_flag_rule(pair: &PairView) -> ContactAction {
    let mut out = ContactAction::default();
    if pair.thrown[0] || pair.thrown[1] {
        for k in 0..2 {
            out.clear_continuous[k] = pair.shape_flags[k] & shape_flags::CONTINUOUS_STATIC != 0;
        }
    }
    out
}

/// Listener applying only [`thrown_flag_rule`].
pub struct GameRules;
impl ContactListener for GameRules {
    fn on_contacts(&mut self, pair: &PairView, _: &[ContactPoint]) -> ContactAction {
        thrown_flag_rule(pair)
    }
}
