//! The physics world (0x1a0 bytes, ctor 0x621730) with the game configuration of 0x50ab60, the
//! body API and the scene step 0x622b60 / world step 0x622ab0.

use super::body::{Body, phys_flags, rigid_flags};
use super::compound::{ChildShape, CompoundDesc, ShapeList};
use super::contact::ContactJoint;
use super::host::{ContactListener, PairView, StaticGeometry};
use super::island::{Island, PairRef};
use super::material::{Material, MaterialId};
use super::math::*;
use super::narrow::advance::Cast;
use super::narrow::{ContactPoint, NarrowStats};
use super::shape::{BoxShape, flags as shape_flags};

/// Game gravity on Y (0x50ac86 -> 0x61f750; engine default -9.8).
pub const GAME_GRAVITY: f32 = f32::from_bits(0xc16b_70a4);
/// PGS iterations (0x50ac56 -> 0x61f760; engine default 5).
pub const GAME_ITERATIONS: u32 = 4;
/// Contact slop (0x50ac21 -> 0x626360, global 0x6f349c; engine default 0.01).
pub const GAME_SLOP: f32 = f32::from_bits(0x3d4c_cccd);
/// Scene step split: at most two steps of at most 1/30 s (0x504460 -> 0x622b60).
pub const MAX_STEP: f32 = f32::from_bits(0x3d08_8889);
pub const MAX_STEPS: u32 = 2;
/// The port's fixed tick, float 1/60 as the game passes it.
pub const TICK: f32 = 1.0 / 60.0;
/// Smallest prop half extent (0x4f6050).
pub const PROP_MIN_HALF: f32 = f32::from_bits(0x3ecc_cccd);
/// Prop collision group (prop pool 0x4fb8f0).
pub const PROP_GROUP: u8 = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BodyId(pub u32);

#[derive(Clone, Debug)]
pub struct WorldConfig {
    pub gravity: f32,
    pub iterations: u32,
    pub slop: f32,
    /// World default material (world+0x2c), used for null material pointers.
    pub default_material: Material,
    /// Collision filter (world+0x68): pairs collide when bit `group_b` of word `group_a` is set.
    pub filter: [u16; 16],
    /// Collision group of the static world shape. [INFERRED: 0; irrelevant with the default
    /// all-bits filter.]
    pub static_group: u8,
    /// The contact notify 0x505d80 of the game callback 0x50aa20 (§6.3): a dynamic pair's contact build with points
    /// unpins a body whose record holds a pin timer (E+0x8a > 0) when the other body moves faster than 1 m/s
    /// (|v|² > 1); see [`super::ram`]. The vector replays turn it off (their harnesses stub the callback).
    pub contact_unpin: bool,
}

impl Default for WorldConfig {
    /// The game's world (0x50ab60): -14.715, 4 iterations, slop 0.05, friction 0.5.
    fn default() -> Self {
        Self {
            gravity: GAME_GRAVITY,
            iterations: GAME_ITERATIONS,
            slop: GAME_SLOP,
            default_material: Material::default(),
            filter: [0xffff; 16],
            static_group: 0,
            contact_unpin: true,
        }
    }
}

impl WorldConfig {
    /// The bare engine constructor 0x621730 (-9.8, 5 iterations, slop 0.01).
    pub fn engine_defaults() -> Self {
        Self { gravity: -9.8, iterations: 5, slop: f32::from_bits(0x3c23_d70a), ..Self::default() }
    }
    pub fn collides(&self, ga: u8, gb: u8) -> bool {
        (self.filter[usize::from(ga & 15)] >> (gb & 15)) & 1 != 0
    }
}

/// A dynamic box body to add.
#[derive(Clone, Debug)]
pub struct BoxDesc {
    pub half_extents: V3,
    pub mass: f32,
    pub material: Option<MaterialId>,
    /// Placement matrix rows (right / up / forward) and position (0x623550).
    pub rows: [V3; 3],
    pub position: V3,
    /// Centre-of-mass offset in the body frame.
    pub com_offset: V3,
    /// Rigid flags +0x90 ([`rigid_flags`]).
    pub rigid_flags: u32,
    pub gravity: bool,
    pub group: u8,
    pub shape_flags: u8,
    /// Spawn asleep (the prop spawn does; a pickup, throw or hit wakes it).
    pub asleep: bool,
}

impl BoxDesc {
    /// A prop body from PhysObjType Size / Mass (§2): half extents = size / 2 clamped to >= 0.4,
    /// solid-box inertia, angular damping + spin cap, group 3, gravity on, awake, identity.
    pub fn prop(size: V3, mass: f32) -> Self {
        let half = size.map(|s| {
            let h = s * 0.5;
            if PROP_MIN_HALF > h { PROP_MIN_HALF } else { h }
        });
        Self {
            half_extents: half,
            mass,
            material: None,
            rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            position: [0.0; 3],
            com_offset: [0.0; 3],
            rigid_flags: rigid_flags::PROP,
            gravity: true,
            group: PROP_GROUP,
            shape_flags: shape_flags::BOX_DEFAULT,
            asleep: false,
        }
    }
    pub fn at(mut self, rows: [V3; 3], position: V3) -> Self {
        self.rows = rows;
        self.position = position;
        self
    }
    pub fn with_material(mut self, m: MaterialId) -> Self {
        self.material = Some(m);
        self
    }
}

/// A dynamic-dynamic pair (shape A, shape B) with its joints.
#[derive(Clone, Debug)]
pub struct DynPair {
    pub a: usize,
    pub b: usize,
    pub joints: Vec<ContactJoint>,
}

/// Per-call log of the last [`World::step`] (diagnostics and vector replay).
#[derive(Clone, Debug, Default)]
pub struct StepLog {
    /// Island steps run (their h; two of h/2 are half steps).
    pub island_steps: Vec<f32>,
    /// Time-of-impact pass calls (remaining time on entry).
    pub toi_calls: Vec<f32>,
    /// Callback invocations: the pair and its point list.
    pub callbacks: Vec<(PairView, Vec<ContactPoint>)>,
    /// Conservative-advancement casts (0x641c50) in call order.
    pub casts: Vec<CastLog>,
}

/// One time-of-impact cast as the vector replay compares it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CastLog {
    /// Static-pair sweep (shape A = a level triangle) or box-box pair sweep.
    pub static_pair: bool,
    pub cast: Cast,
}

/// Cumulative counters, including the [OPEN] paths (never silent).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub narrow: NarrowStats,
    pub triangle_queries: u64,
    /// Triangles that carried a material the box-triangle path does not read.
    pub triangle_materials_ignored: u64,
    /// Conservative-advancement casts (0x641c50) run by the time-of-impact sweeps, and how many
    /// returned a hit.
    pub toi_casts: u64,
    pub toi_cast_hits: u64,
    /// Casts that ended on the port-only iteration cap of the (uncapped) native advancement loop,
    /// treated as no hit. Never reached by the oracle cases; must stay 0.
    pub toi_unresolved_sweeps: u64,
    /// BEGIN events for two bodies that already have a pair (port guard: the incremental sweep-and-prune
    /// alternates BEGIN / END per couple, so this must stay 0).
    pub begin_existing_pair: u64,
    /// Broadphase boxes changed outside the world API (e.g. a host writing `Body::broadphase`): their proxy
    /// moves run at the next overlap pass in body index order instead of at the move itself.
    pub proxy_catch_ups: u64,
    /// Pins released by the contact notify ([`WorldConfig::contact_unpin`]).
    pub contact_unpins: u64,
}

pub struct World {
    pub config: WorldConfig,
    pub(crate) materials: Vec<Material>,
    pub(crate) bodies: Vec<Body>,
    /// Joints of each body's pair with the static world (body index order).
    pub(crate) static_joints: Vec<Vec<ContactJoint>>,
    pub(crate) pairs: Vec<Option<DynPair>>,
    pub(crate) islands: Vec<Island>,
    /// Sweep-and-prune proxy boxes (the endpoint values the broadphase holds, 0x635200), one per body.
    pub(crate) proxies: Vec<(V3, V3)>,
    /// Overlap events queued by proxy moves (0x632750: broadphase +0x30 count, +0x38 array), consumed in order
    /// by the overlap pass [`World::overlap_pass`] (0x6221e0).
    pub(crate) events: Vec<super::broadphase::OverlapEvent>,
    pub log: StepLog,
    pub stats: Stats,
    /// The triangle-capsule edge-start cache (native global 0x2bf2c28[32], zero at start).
    pub edge_cache: [u8; 32],
    /// The kd meshes of the bodies' kind-5 children ([`super::compound::MeshChildShape::mesh`] indexes this).
    pub meshes: Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>>,
    /// The kd query's surface mask global 0x2bf2a94 (0xff7f at rest live; a mesh pair ORs the other shape's
    /// material word +0x1a: [`super::narrow::mesh::MATERIAL_WORD`], EMU).
    pub query_mask: u16,
    /// Static triangle node identities ([`super::narrow::Owner::Node`]), as the game's pool allocator 0x401900 hands
    /// the 0x50-byte nodes out (COLL-9): a static-pair refresh frees the pair's old nodes in list order (head =
    /// last emitted) onto a LIFO free list, then the query pops one per emitted triangle (a fresh identity when the
    /// list is empty). So a refresh that emits the same triangles in the same order gets the same identities back
    /// and the capsule joints warm-start. [Observed: 0x401900 / 0x401950 and the node destructor 0x5d3bf0 push and
    /// pop size class 4 at 0x2bf1dc8; 0x623d10 frees from the list head. EMU: the rigid suite's host now pops the
    /// same list. INFERRED: the game's other users of the class (character queries) are not modelled.]
    pub(crate) node_pool: Vec<u32>,
    pub(crate) node_fresh: u32,
    /// Per body: its static pair's current nodes in emission order.
    pub(crate) static_nodes: Vec<Vec<u32>>,
    /// Vehicle mirror bodies and their materials ([`super::vehicle`]); their islands are stepped by
    /// [`World::step_vehicle`].
    pub(crate) vehicles: Vec<(usize, MaterialId)>,
    pub(crate) vstats: super::vehicle::VehicleStats,
    /// Islands stepped by [`World::step_vehicle`] since the last [`World::step`]: that step neither
    /// splits nor steps them again (one island step per scene step, as natively).
    pub(crate) vehicle_islands: Vec<usize>,
    /// The no-collide pair set world+0x20 (0x6218a0 insert / 0x621900 erase, read by the overlap filter 0x6221e0 and
    /// the character solver's candidate filter 0x623d40): sorted body index pairs that never form a pair.
    pub(crate) no_collide: std::collections::BTreeSet<(usize, usize)>,
    /// Contact builds since the host last drained them (capped at 4096).
    pub contact_log: Vec<ContactBuild>,
    /// The host entity record fields of each body (body index order) that the vehicle ram pass reads and writes
    /// ([`super::ram`]).
    pub(crate) records: Vec<super::ram::EntityRecord>,
}

/// One contact build: bodies (A, B as in the pair; A is None for the static world), the reduced points (point,
/// normal from B into A) and both velocities before the solve (zero for the static world).
#[derive(Clone, Debug)]
pub struct ContactBuild {
    pub a: Option<BodyId>,
    pub b: BodyId,
    pub points: Vec<(V3, V3)>,
    pub velocity: [V3; 2],
}

impl World {
    /// The game's collision filter 0x50ab60 (0x61f770 clears both bits of each pair): group 6 (the player's air
    /// sphere and hull) touches none of 1-6, group 5 (air hulls) none of 5-8, group 7 none of 0-5 and 7, group 8
    /// none of 1-5 (vehicle-physics.md "VEH-18" V18.1, thrown-collision.md 2).
    pub fn game_filter() -> [u16; 16] {
        let mut f = [0xffffu16; 16];
        let mut clear = |a: usize, b: usize| {
            f[a] &= !(1 << b);
            f[b] &= !(1 << a);
        };
        for b in 1..=6 {
            clear(6, b);
        }
        for b in 5..=8 {
            clear(5, b);
        }
        for b in (0..=5).chain([7]) {
            clear(7, b);
        }
        for b in 1..=5 {
            clear(8, b);
        }
        f
    }

    /// A crashing air form's hull as a falling body (0x42d620, vehicle-physics.md "VEH-18" V18.4): the hull capsule
    /// (radius `radius`, core half length `half`, axis along the body's forward row: child transform RotX(0x4000)),
    /// `mass` (2000), capsule inertia, group 6, gravity on, unfrozen, with a static pair, placed at `rows` / `position`.
    pub fn add_falling_hull(&mut self, radius: f32, half: f32, mass: f32, rows: [V3; 3], position: V3) -> BodyId {
        self.add_hull(radius, half, mass, 6, true, true, rows, position)
    }

    /// The air form's hull while flying (0x41a430 in the ctor 0x43f550, V18.1): the same capsule, frozen every
    /// frame (a kinematic body placed at the drawn matrix), no gravity; the player's in group 6 with a static pair,
    /// an AI's in group 5 without one (a moving wall for cars, props and robots). Place it with
    /// [`World::place_kinematic_rows`].
    pub fn add_air_hull(&mut self, player: bool, rows: [V3; 3], position: V3) -> BodyId {
        let id = self.add_hull(2.0, 8.0, 2000.0, if player { 6 } else { 5 }, player, false, rows, position);
        self.bodies[id.0 as usize].flags |= phys_flags::FROZEN;
        id
    }

    #[allow(clippy::too_many_arguments)]
    fn add_hull(&mut self, radius: f32, half: f32, mass: f32, group: u8, static_pair: bool, gravity: bool, rows: [V3; 3], position: V3) -> BodyId {
        let capsule = super::compound::CapsuleShape::new(radius, half);
        let it = capsule.inertia(mass);
        // The capsule's own axis is its Y; the child turns it onto the body's Z (I_z = the axial term).
        let local = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let d = CompoundDesc {
            children: vec![super::compound::Child { local: Some(local), shape: ChildShape::Capsule(capsule) }],
            mass,
            inv_mass: 1.0 / mass,
            inv_inertia: [1.0 / it[0], 1.0 / it[2], 1.0 / it[1]],
            com_offset: [0.0; 3],
            rigid_flags: 0,
            rows,
            position,
            group,
            shape_flags: (super::compound::LIST_FLAGS | shape_flags::ENABLED) & if static_pair { 0xff } else { !shape_flags::STATIC_PAIR },
            material: None,
            gravity,
            asleep: false,
            meshes: Vec::new(),
        };
        self.add_compound(&d)
    }

    /// The hull tail 0x46a2c4..0x46a3a4: matrix = the drawn rows and position, v = `velocity`, w = 0, frozen, woken.
    pub fn place_kinematic_rows(&mut self, id: BodyId, rows: [V3; 3], position: V3, velocity: V3) {
        let b = self.body_mut(id);
        for (r, row) in rows.iter().enumerate() {
            b.matrix[4 * r] = row[0];
            b.matrix[4 * r + 1] = row[1];
            b.matrix[4 * r + 2] = row[2];
        }
        b.matrix[12] = position[0];
        b.matrix[13] = position[1];
        b.matrix[14] = position[2];
        b.sync_from_matrix();
        b.v = velocity;
        b.w = [0.0; 3];
        b.flags = (b.flags | phys_flags::FROZEN) & !phys_flags::ASLEEP;
        b.update_broadphase();
        self.move_proxy(id.0 as usize);
        self.wake(id);
    }

    /// The player air form's sphere (0x42ba70 -> 0x620340): radius 5 (jet model) / 9 (heli model), 1000 kg, solid
    /// sphere inertia, group 6, no gravity, with a static pair (flags 7) and the default material (friction 0.5).
    /// [LAB: the continuous / time-of-impact flags 0x28 are not set; the sphere moves at most ~1.4 m per 60 Hz step.]
    pub fn add_air_sphere(&mut self, radius: f32, position: V3) -> BodyId {
        let mass = 1000.0;
        let i = 0.4 * mass * radius * radius;
        let d = CompoundDesc {
            children: vec![super::compound::Child { local: None, shape: ChildShape::Sphere(super::compound::SphereShape::new(radius)) }],
            mass,
            inv_mass: 1.0 / mass,
            inv_inertia: [1.0 / i; 3],
            com_offset: [0.0; 3],
            rigid_flags: 0,
            rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            position,
            group: 6,
            shape_flags: super::compound::LIST_FLAGS | shape_flags::ENABLED,
            material: None,
            gravity: false,
            asleep: false,
            meshes: Vec::new(),
        };
        self.add_compound(&d)
    }

    /// 0x6218a0: the two bodies stop forming pairs (an existing pair is left until it separates).
    pub fn add_no_collide(&mut self, a: BodyId, b: BodyId) {
        let (a, b) = (a.0 as usize, b.0 as usize);
        self.no_collide.insert((a.min(b), a.max(b)));
    }
    /// 0x621900: the exact inverse.
    pub fn remove_no_collide(&mut self, a: BodyId, b: BodyId) {
        let (a, b) = (a.0 as usize, b.0 as usize);
        self.no_collide.remove(&(a.min(b), a.max(b)));
    }
    pub fn is_no_collide(&self, a: BodyId, b: BodyId) -> bool {
        let (a, b) = (a.0 as usize, b.0 as usize);
        self.no_collide.contains(&(a.min(b), a.max(b)))
    }
    /// Whether the body has contact joints with another body (not the static world), excluding `except`.
    pub fn touches_body(&self, id: BodyId, except: Option<BodyId>) -> bool {
        self.dynamic_pairs().any(|(a, b, j)| {
            let other = if a == id { b } else if b == id { a } else { return false };
            !j.is_empty() && Some(other) != except
        })
    }
    pub fn new(config: WorldConfig) -> Self {
        let materials = vec![config.default_material];
        Self {
            config,
            materials,
            bodies: Vec::new(),
            static_joints: Vec::new(),
            pairs: Vec::new(),
            islands: Vec::new(),
            proxies: Vec::new(),
            events: Vec::new(),
            log: StepLog::default(),
            stats: Stats::default(),
            edge_cache: [0; 32],
            meshes: Vec::new(),
            query_mask: 0xff7f,
            node_pool: Vec::new(),
            node_fresh: 0,
            static_nodes: Vec::new(),
            vehicles: Vec::new(),
            vstats: Default::default(),
            vehicle_islands: Vec::new(),
            no_collide: std::collections::BTreeSet::new(),
            contact_log: Vec::new(),
            records: Vec::new(),
        }
    }

    pub fn add_material(&mut self, m: Material) -> MaterialId {
        self.materials.push(m);
        MaterialId(self.materials.len() as u32 - 1)
    }
    pub fn material_mut(&mut self, id: MaterialId) -> &mut Material {
        &mut self.materials[id.0 as usize]
    }

    /// Adds a box body in the prop spawn order: placement 0x623550 (rigid state from the matrix),
    /// box set-up (inertia 0x625690, flags), add 0x622340 (own island with its static pair).
    pub fn add_box(&mut self, d: &BoxDesc) -> BodyId {
        let matrix = matrix_from(d.rows, d.position);
        let mut shape = BoxShape::new(d.half_extents, d.shape_flags, d.group, d.material);
        shape.set_matrix(&matrix);
        let mut b = Body {
            com: [0.0; 3],
            quat: [0.0, 0.0, 0.0, 1.0],
            v: [0.0; 3],
            w: [0.0; 3],
            com_offset: d.com_offset,
            force: [0.0; 3],
            torque: [0.0; 3],
            dv: [0.0; 3],
            dw: [0.0; 3],
            mass: 0.0,
            inv_mass: 0.0,
            inv_inertia: [0.0; 3],
            flags90: d.rigid_flags,
            iw: None,
            flags: phys_flags::ACTIVE | if d.gravity { phys_flags::GRAVITY } else { 0 },
            sleep_count: 0,
            matrix,
            shape,
            list: None,
            entity_thrown: false,
            toi_s: 0.0,
            broadphase: ([0.0; 3], [0.0; 3]),
            island: 0,
        };
        b.sync_from_matrix();
        b.set_box_mass(d.mass, d.half_extents);
        if d.asleep {
            b.flags |= phys_flags::ASLEEP;
        }
        b.update_broadphase();
        self.insert_body(b)
    }

    /// Adds a compound body (shape list, type 8) built from a level body template in the prop
    /// spawn order of [`CompoundDesc`]: placement 0x623550 (the rigid state from the matrix with
    /// the template's centre-of-mass offset, children matrices local x body), add 0x622340.
    pub fn add_compound(&mut self, d: &CompoundDesc) -> BodyId {
        let matrix = matrix_from(d.rows, d.position);
        let mut header = BoxShape::new([0.0; 3], d.shape_flags, d.group, d.material);
        header.extent = [0.0; 3];
        let mut b = Body {
            com: [0.0; 3],
            quat: [0.0, 0.0, 0.0, 1.0],
            v: [0.0; 3],
            w: [0.0; 3],
            com_offset: d.com_offset,
            force: [0.0; 3],
            torque: [0.0; 3],
            dv: [0.0; 3],
            dw: [0.0; 3],
            mass: d.mass,
            inv_mass: d.inv_mass,
            inv_inertia: d.inv_inertia,
            flags90: d.rigid_flags,
            iw: None,
            flags: phys_flags::ACTIVE | if d.gravity { phys_flags::GRAVITY } else { 0 },
            sleep_count: 0,
            matrix,
            shape: header,
            list: Some(ShapeList::new({
                let base = self.meshes.len() as u32;
                self.meshes.extend(d.meshes.iter().cloned());
                d.children
                    .iter()
                    .map(|c| {
                        let mut c = *c;
                        if let ChildShape::Mesh(k) = &mut c.shape {
                            k.mesh += base;
                        }
                        c
                    })
                    .collect()
            })),
            entity_thrown: false,
            toi_s: 0.0,
            broadphase: ([0.0; 3], [0.0; 3]),
            island: 0,
        };
        for c in &mut b.list.as_mut().expect("list").children {
            if let ChildShape::Box(s) = &mut c.shape {
                s.group = d.group;
            }
        }
        b.sync_from_matrix();
        if d.asleep {
            b.flags |= phys_flags::ASLEEP;
        }
        b.update_broadphase();
        self.insert_body(b)
    }

    /// A character capsule as a frozen world body (0x620410 / 0x4293d0 / 0x623810; physics-contacts.md "COLL-12"):
    /// a list with one capsule child (`radius`, segment half `half` along the up row) carrying `material` (the
    /// character's own material, friction 0.0), mass MASS with zero inverse inertia, the frozen bit (never integrated,
    /// dropped from every contact row while its velocity still counts: a kinematic obstacle), no gravity, no static
    /// pair (shape flags 0x12). Move it every tick with [`World::place_kinematic`].
    pub fn add_kinematic_capsule(&mut self, radius: f32, half: f32, mass: f32, group: u8, material: MaterialId, position: V3) -> BodyId {
        let mut capsule = super::compound::CapsuleShape::new(radius, half);
        capsule.material = Some(material);
        let d = CompoundDesc {
            children: vec![super::compound::Child { local: None, shape: ChildShape::Capsule(capsule) }],
            mass,
            inv_mass: 1.0 / mass,
            inv_inertia: [0.0; 3],
            com_offset: [0.0; 3],
            rigid_flags: 0,
            rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            position,
            group,
            shape_flags: (super::compound::LIST_FLAGS | shape_flags::NO_EDGE_FIX) & !shape_flags::STATIC_PAIR,
            material: Some(material),
            gravity: false,
            asleep: false,
            meshes: Vec::new(),
        };
        let id = self.add_compound(&d);
        self.bodies[id.0 as usize].flags |= phys_flags::FROZEN;
        id
    }

    /// The controller update 0x416f00 for a capsule body: placed at `position` (upright), velocity = the
    /// controller's solved velocity (0x417008), frozen again (0x416f2e), awake.
    pub fn place_kinematic(&mut self, id: BodyId, position: V3, velocity: V3) {
        let b = self.body_mut(id);
        b.matrix[12] = position[0];
        b.matrix[13] = position[1];
        b.matrix[14] = position[2];
        b.sync_from_matrix();
        b.v = velocity;
        b.w = [0.0; 3];
        b.flags = (b.flags | phys_flags::FROZEN) & !phys_flags::ASLEEP;
        b.update_broadphase();
        self.move_proxy(id.0 as usize);
    }

    /// Add 0x622340 (physics-contacts.md "VEH-1 optimus_barrier frame 259"): the broadphase proxy is inserted
    /// (0x632b10: a BEGIN (other, new) for every proxy it overlaps) and the overlap pass 0x6221e0 runs at once, so
    /// a body added onto another one joins that body's island; then the static-world pair (0x622160 -> 0x621db0,
    /// only with shape flag 0x4, 0x62246f: character capsules have none), which makes the body's own island when
    /// it has none yet; a body still without an island gets an empty one.
    pub(crate) fn insert_body(&mut self, mut b: Body) -> BodyId {
        let index = self.bodies.len();
        let continuous = b.shape.flags & shape_flags::CONTINUOUS != 0;
        let awake = !b.is_asleep();
        b.island = super::island::NO_ISLAND;
        self.proxies.push(b.broadphase);
        self.bodies.push(b);
        self.static_joints.push(Vec::new());
        self.static_nodes.push(Vec::new());
        self.records.push(super::ram::EntityRecord::default());
        self.insert_proxy(index);
        self.overlap_pass();
        if self.bodies[index].shape.flags & shape_flags::STATIC_PAIR != 0 {
            self.link_pair(PairRef::Static(index));
        }
        if self.bodies[index].island == super::island::NO_ISLAND {
            self.bodies[index].island = self.islands.len();
            self.islands.push(Island {
                bodies: vec![index],
                pairs: Vec::new(),
                flags: (if awake { Island::AWAKE } else { 0 }) | if continuous { Island::HALF_STEPS } else { 0 },
                alive: true,
                split_pending: false,
                constraints: Vec::new(),
            });
        }
        BodyId(index as u32)
    }

    /// Every vehicle mirror body ([`World::add_vehicle`]), parked ones included.
    pub fn vehicle_bodies(&self) -> Vec<BodyId> {
        self.vehicles.iter().map(|(k, _)| BodyId(*k as u32)).collect()
    }

    pub fn body(&self, id: BodyId) -> &Body {
        &self.bodies[id.0 as usize]
    }
    pub fn body_mut(&mut self, id: BodyId) -> &mut Body {
        &mut self.bodies[id.0 as usize]
    }
    pub fn body_count(&self) -> usize {
        self.bodies.len()
    }
    pub fn matrix(&self, id: BodyId) -> M4 {
        self.body(id).matrix
    }
    pub fn velocity(&self, id: BodyId) -> (V3, V3) {
        let b = self.body(id);
        (b.v, b.w)
    }
    pub fn is_asleep(&self, id: BodyId) -> bool {
        self.body(id).is_asleep()
    }
    pub fn set_velocity(&mut self, id: BodyId, v: V3, w: V3) {
        let b = self.body_mut(id);
        b.v = v;
        b.w = w;
    }
    /// A refresh frees nodes in reverse emission order and immediately pops them again.
    /// Keep the common prefix in place and only move the surplus between lists.
    pub(crate) fn refresh_static_nodes(&mut self, b: usize, count: usize) {
        let ids = &mut self.static_nodes[b];
        if ids.len() > count {
            self.node_pool.extend(ids.drain(count..).rev());
        }
        while ids.len() < count {
            let id = self.node_pool.pop().unwrap_or_else(|| {
                self.node_fresh = self.node_fresh.wrapping_add(1);
                self.node_fresh
            });
            ids.push(id);
        }
    }
    /// Wake 0x622f50: asleep bit and counter cleared, island marked awake.
    pub fn wake(&mut self, id: BodyId) {
        let b = &mut self.bodies[id.0 as usize];
        b.flags &= !phys_flags::ASLEEP;
        b.sleep_count = 0;
        let i = b.island;
        self.islands[i].flags |= Island::AWAKE;
    }
    /// Sleep 0x622c20: asleep bit set, counter cleared (nothing else).
    pub fn sleep(&mut self, id: BodyId) {
        let b = self.body_mut(id);
        b.flags |= phys_flags::ASLEEP;
        b.sleep_count = 0;
    }
    /// The throw (0x44d730): shape flags |= 0x28 (continuous), island flag 4 (two half steps per
    /// frame and the time-of-impact pass until the island is rebuilt), entity thrown flag.
    pub fn set_thrown(&mut self, id: BodyId) {
        let b = &mut self.bodies[id.0 as usize];
        b.shape.flags |= shape_flags::THROWN;
        b.entity_thrown = true;
        let i = b.island;
        self.islands[i].flags |= Island::HALF_STEPS;
    }
    /// Joints of the body's static-world pair (list order).
    pub fn static_joints(&self, id: BodyId) -> &[ContactJoint] {
        &self.static_joints[id.0 as usize]
    }
    /// Dynamic pairs: (shape A, shape B, joints).
    pub fn dynamic_pairs(&self) -> impl Iterator<Item = (BodyId, BodyId, &[ContactJoint])> {
        self.pairs
            .iter()
            .flatten()
            .map(|p| (BodyId(p.a as u32), BodyId(p.b as u32), p.joints.as_slice()))
    }
    /// The island flags of the body's island (0x1 awake, 0x4 half steps).
    pub fn island_flags(&self, id: BodyId) -> u8 {
        self.islands[self.body(id).island].flags
    }

    /// Scene step 0x622b60(dt, 1/30, 2): up to two steps of at most 1/30 s while more than 0.001 s
    /// remains (the rest is dropped). At the port's fixed 1/60 tick this is one world step.
    pub fn step(&mut self, dt: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener) {
        self.log = StepLog::default();
        let hmax = if dt < MAX_STEP { dt } else { MAX_STEP };
        if !(dt > 0.001) {
            return;
        }
        let mut rem = dt;
        let mut i = 0;
        loop {
            if i >= MAX_STEPS {
                break;
            }
            let h = if rem > hmax { hmax } else { rem };
            self.world_step(h, host, listener);
            self.vehicle_islands.clear();
            rem = rem - h;
            i += 1;
            if !(rem > 0.001) {
                break;
            }
        }
    }

    /// World step 0x622ab0: the overlap events queued since the last pass (0x622a30 / 0x6221e0), the pending
    /// island splits (0x621f60), then every awake island (two island steps of h/2 when its flag 4 is set; each
    /// body moves its broadphase proxy as the island integrates it), then the overlap events again (0x622b1b).
    fn world_step(&mut self, h: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener) {
        self.overlap_pass();
        self.split_islands();
        // The world's island list (world+8) takes every new island at its head (0x622340 ->
        // 0x61f970), so islands step newest first [Observed for added bodies, EMU: toi_box_box_75
        // steps the resting box's island before the thrown one; a split's rebuilt islands are made by
        // 0x621db0, which links them at the head too, Observed]. Independent islands do not interact
        // within a step: only the order of steps and listener calls depends on it.
        for i in (0..self.islands.len()).rev() {
            let isl = &self.islands[i];
            if !isl.alive || isl.flags & Island::AWAKE == 0 {
                continue;
            }
            // A vehicle's island steps with the vehicle (World::step_vehicle), as does an island it
            // stepped in this scene step and which has not split yet.
            if self.vehicle_islands.contains(&i) || isl.bodies.iter().any(|&b| self.vehicles.iter().any(|v| v.0 == b)) {
                continue;
            }
            if isl.flags & Island::HALF_STEPS != 0 {
                let hh = h * 0.5;
                self.island_step(i, hh, host, listener);
                self.island_step(i, hh, host, listener);
            } else {
                self.island_step(i, h, host, listener);
            }
        }
        self.overlap_pass();
    }
}
