//! Engine-free rigid-body contacts: the game's own physics engine ("DynoScene") for props and
//! car bodies, ported from research/notes/physics-contacts.md and a static read of the native
//! routines (addresses are provenance only; behaviour described in our own words).
//!
//! - Bodies are boxes (props: PhysObjType Size / 2 clamped to >= 0.4, solid-box inertia, angular
//!   damping -60 w and a 10 rad/s spin cap). World: gravity -14.715 on Y, 4 PGS iterations,
//!   slop 0.05, default friction 0.5 ([`WorldConfig::default`]).
//! - Box vs static triangles: one-sided 13-axis SAT in the box frame, the internal-edge fix,
//!   reference box face vs incident triangle clipping, manifold reduction (> 4 points).
//! - Box vs box: 15-axis rejection, face axes only for the normal, the same clipper.
//! - Compound bodies (shape list, type 8; [`compound`]): level props built from the scene's
//!   dynamics block; every pair function runs per child (0x639200 / 0x639240), points owned by
//!   the children; mass centre from the children's volumes, inertia of the list's AABB box.
//!   Children are boxes, capsules (type 7) and spheres (type 6); capsules and spheres have their
//!   own pair functions against triangles, boxes, capsules and spheres ([`narrow::capsule`],
//!   [`narrow::sphere`], dispatched by the generic pair [`narrow::generic`]).
//! - Joints: points at least `slop` deep; joint depth clamp(d - slop - 0.01, 0, 0.01); friction
//!   min(slot 0 of both materials); persistence by (clip index, owners) with warm start.
//! - Solver: normal + two plane-space friction rows per joint (pyramid, +-mu lambda_n), bias
//!   0.5 depth / h, no restitution, no CFM, fixed row order.
//! - Stepping: <= 2 steps of <= 1/30 s per call; thrown islands (flag 4) run two half steps and
//!   the time-of-impact pass; sleep after more than trunc(0.25 / h) quiet steps.
//! - Time of impact: pairs with a continuous shape above 40 m/s relative speed are swept with the
//!   conservative advancement 0x641c50 over the engine GJK (box and triangle supports), against
//!   the triangles overlapping the start-of-step box (static pair, box shrunk by slop + 0.011)
//!   or the other box (box-box pair, both shrunk by slop / 2 + 0.05).
//!
//! Precision: plain `f32` in the native operation order, which equals the x87 at the game's
//! 24-bit precision control. Order of bodies, pairs, joints and rows is deterministic and follows
//! the engine's lists.
//!
//! [EMU] replay: tf-tool `rigid-suite` against research/reports/native-rigid-suite.json.
//! [OPEN] (counted in [`Stats`], never silent): the alternative triangle path 0x63a530, the
//! port-only cap of the uncapped advancement loop (`toi_unresolved_sweeps`), the clipper's vertex / edge-edge
//! branches, the first-shape order of pairs that overlap on creation, concentric sphere pairs (a native assertion),
//! generic joints other than contacts, island controllers; triangle-mesh children (shape types 1 / 3) are refused when
//! a body is built ([`CompoundError::UnsupportedChild`]).

pub mod body;
pub mod broadphase;
pub mod compound;
pub mod contact;
pub mod host;
pub mod island;
pub mod material;
pub mod math;
pub mod narrow;
pub mod ram;
pub mod shape;
pub mod solver;
pub mod vehicle;
pub mod world;

pub use body::{Body, phys_flags, rigid_flags};
pub use compound::{
    CapsuleShape, Child, ChildShape, CompoundDesc, CompoundError, Primitive, PrimitiveKind, ShapeList, SphereShape,
};
pub use contact::ContactJoint;
pub use host::{
    ContactAction, ContactListener, GameRules, NoGeometry, NullListener, PairView, StaticGeometry, Tri,
    TriangleSoup, thrown_flag_rule,
};
pub use material::{Material, MaterialId};
pub use narrow::{ContactPoint, Owner};
pub use narrow::advance::{Cast, CastOutcome};
pub use ram::{EntityRecord, RamLog, RamVehicle, RamWords};
pub use world::{BodyId, BoxDesc, CastLog, StepLog, Stats, World, WorldConfig};

#[cfg(test)]
mod tests;
