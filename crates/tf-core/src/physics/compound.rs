//! Compound shapes: the engine's shape list (type 8, 0x80 bytes, ctor 0x627ad0, vtable 0x6aa018),
//! the capsule child (type 7, 0x40 bytes, ctor 0x629840, vtable 0x6aa070) and the sphere child
//! (type 6, 0x30 bytes, ctor 0x636a00, vtable 0x6aa470), with the mass rules of a level-loaded
//! body (physics-contacts.md §10, §11).
//!
//! Layout of the list [Observed]: +0x04 flags 0x06 (no bit 0x1: the static and generic pair
//! sweeps never run for it), +0x05 type 8, +0x06 group, +0x08 owner, +0x0c material (none for
//! level props), +0x10..+0x4c its matrix, +0x50 / +0x60 AABB lo / hi, +0x70 child count (s16),
//! +0x72 capacity, +0x74 child shape pointers, +0x78 child local-matrix pointers (null = the
//! list matrix itself; level data points into the scene's matrix table).
//!
//! - Matrix setter 0x628650: copy the matrix, each child gets local x list (0x627720) or the list
//!   matrix, then the AABB union 0x627cc0.
//! - Group setter 0x6275c0: the list and every child.
//! - Inflate (vtable +0x30, 0x627630): every child (box: half += d; capsule: radius += d).
//! - Volume (vtable +0x38, 0x627660): sum of the children (box 0x62dbd0 ((hz hy) hx) 8; capsule
//!   0x628df0 2 (r^2 pi') len + (r^2 pi') r 4/3 with the engine's pi' = 3.1415789).
//! - Mass properties (vtable +0x3c, 0x627fe0): see [`list_mass`].

use super::math::*;
use super::shape::BoxShape;

/// Engine "pi" used by the capsule volume (0x6aa0bc = 0x40490fa1, 3.1415789).
pub const ENGINE_PI: f32 = f32::from_bits(0x4049_0fa1);
const FOUR_THIRDS: f32 = f32::from_bits(0x3faa_aaab);
const ONE_TWELFTH: f32 = f32::from_bits(0x3daa_aaab);
/// Smallest child mass that contributes to the centre of mass (0x632180: strictly greater).
const MIN_CHILD_MASS: f32 = f32::from_bits(0x3727_c5ac);
/// The shape inflation a prop template gets from the prop manager (0x4f61f0: vtable +0x30(0.2)).
pub const PROP_TEMPLATE_INFLATE: f32 = f32::from_bits(0x3e4c_cccd);
/// Template masses below this are replaced by the PhysObjType Mass (0x4f61f0, constant 0x682920).
pub const PROP_TEMPLATE_MASS_LIMIT: f32 = 50.0;
/// Shape list flag byte (0x627ad0 and the clone 0x627e10).
pub const LIST_FLAGS: u8 = 0x06;

/// Flag byte of a capsule / sphere child (ctors 0x629840 / 0x636a00 and the clones 0x629890 /
/// 0x636ad0: 0x06 | 0x01); bit 0x10 would skip the triangle-capsule internal-edge fix.
pub const CHILD_FLAGS: u8 = 0x07;
/// Engine "4 pi" of the sphere volume (0x6aa4bc = 0x41490fa1, 12.566316).
pub const ENGINE_FOUR_PI: f32 = f32::from_bits(0x4149_0fa1);
const ONE_THIRD: f32 = f32::from_bits(0x3eaa_aaab);
const TWO_FIFTHS: f32 = f32::from_bits(0x3ecc_cccd);

/// Capsule (type 7, 0x40 bytes): radius +0x2c, half length of the core segment +0x3c along the
/// matrix up row, end points +0x20 / +0x30 (0x628960: up * len + pos and pos - up * len).
/// The capsule's convex radius (0x6363f0) is its radius; its support 0x628eb0 returns the end
/// point with the larger dot. Feature (vtable +0x48, 0x628f50): the segment p1 -> p0 with the
/// radius, the shape's material and the shape as owner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CapsuleShape {
    pub radius: f32,
    pub half_length: f32,
    pub p0: V3,
    pub p1: V3,
    /// +0x04 ([`CHILD_FLAGS`]).
    pub flags: u8,
    /// +0x0c (none for level-body children: the world default).
    pub material: Option<super::material::MaterialId>,
}

impl CapsuleShape {
    pub fn new(radius: f32, half_length: f32) -> Self {
        let mut c = Self { radius, half_length, p0: [0.0; 3], p1: [0.0; 3], flags: CHILD_FLAGS, material: None };
        c.set_matrix(&IDENTITY);
        c
    }
    /// Inertia 0x628e20 (diagonal): I_x = I_z = ((r^2) m) 0.25 + ((2 (len + r))^2 m) / 12,
    /// I_y = ((r^2) m) 0.5. Used only by a capsule that is a body's own shape (the list mass
    /// replaces the inertia by its AABB box).
    pub fn inertia(&self, mass: f32) -> V3 {
        let l = (self.half_length + self.radius) + (self.half_length + self.radius);
        let rr = (self.radius * self.radius) * mass;
        let side = ((l * l) * mass) * ONE_TWELFTH + rr * f32::from_bits(0x3e80_0000);
        [side, rr * 0.5, side]
    }
    pub fn set_matrix(&mut self, m: &M4) {
        let l = self.half_length;
        self.p0 = [l * m[4] + m[12], l * m[5] + m[13], l * m[6] + m[14]];
        self.p1 = [m[12] - l * m[4], m[13] - l * m[5], m[14] - l * m[6]];
    }
    /// AABB 0x6288e0: per-axis min / max of the end points, then -r / +r.
    pub fn aabb(&self) -> (V3, V3) {
        let r = self.radius;
        let mut lo = [0.0; 3];
        let mut hi = [0.0; 3];
        for k in 0..3 {
            let (a, b) = (self.p0[k], self.p1[k]);
            hi[k] = r + if a > b { a } else { b };
            lo[k] = (if a < b { a } else { b }) - r;
        }
        (lo, hi)
    }
    /// Volume 0x628df0.
    pub fn volume(&self) -> f32 {
        let a = (self.radius * self.radius) * ENGINE_PI;
        let b = a * self.half_length;
        (b + b) + (a * self.radius) * FOUR_THIRDS
    }
}

/// Sphere (type 6, 0x30 bytes, ctor 0x636a00, vtable 0x6aa470): centre +0x20 (the matrix
/// position, setter 0x6364d0), radius +0x2c (convex radius 0x6363f0, support 0x6363c0 = the
/// centre). Feature (0x636970): one point (the centre) with the radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereShape {
    pub radius: f32,
    pub centre: V3,
    /// +0x04 ([`CHILD_FLAGS`]).
    pub flags: u8,
    /// +0x0c (none for level-body children: the world default).
    pub material: Option<super::material::MaterialId>,
}

impl SphereShape {
    pub fn new(radius: f32) -> Self {
        Self { radius, centre: [0.0; 3], flags: CHILD_FLAGS, material: None }
    }
    /// 0x6364d0: the centre is the matrix position row.
    pub fn set_matrix(&mut self, m: &M4) {
        self.centre = [m[12], m[13], m[14]];
    }
    /// AABB 0x636400: centre - r and r + centre.
    pub fn aabb(&self) -> (V3, V3) {
        let (c, r) = (self.centre, self.radius);
        ([c[0] - r, c[1] - r, c[2] - r], [r + c[0], r + c[1], r + c[2]])
    }
    /// Volume 0x636660: ((r r) 4pi') / 3 [Observed: the engine's sphere volume lacks one factor r,
    /// so a sphere child's share of a list's mass is 4/3 pi' r^2, not r^3].
    pub fn volume(&self) -> f32 {
        ((self.radius * self.radius) * ENGINE_FOUR_PI) * ONE_THIRD
    }
    /// Inertia 0x636680 (diagonal): ((r r) m) 0.4.
    pub fn inertia(&self, mass: f32) -> V3 {
        let i = ((self.radius * self.radius) * mass) * TWO_FIFTHS;
        [i, i, i]
    }
}

/// One child of a shape list.
/// A kd-mesh child (primitive kind 5, shape type 1, ctor 0x62aef0, vtable 0x6aa0c8): flags +0x04 = 0x06, the mesh's
/// box from its kd leaves (+0x20 / +0x30, bounds pass 0x629ea0), and the matrix the list hands it (set-matrix
/// 0x629e20: +0x40, its inverse 0x6144a0 at +0x80, flag +0x1c). `mesh` indexes the world's mesh table (a
/// [`CompoundDesc`]'s own `meshes` until [`super::World::add_compound`] moves them there). Volume 1.0 (vtable +0x38,
/// 0x404810), mass properties the generic point mass 0x61f670 (centre (0, 0, 0), no inertia), inflate a no-op
/// (+0x30 = 0x4be0c0). Pairs (1, 3..7) 0x63b8d0 and (1, 8) 0x63b970; nothing against triangles (1, 2) or the static
/// world (physics-contacts.md 12).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshChildShape {
    pub mesh: u32,
    pub lo: V3,
    pub hi: V3,
    pub matrix: Option<crate::static_tree::LocalMatrix>,
    pub flags: u8,
}

impl MeshChildShape {
    pub const FLAGS: u8 = 0x06;
    pub fn new(mesh: u32, terrain: &tf_formats::nu20::kd_terrain::KdTerrain) -> Self {
        let (lo, hi) = crate::static_tree::mesh_box(terrain, None);
        Self { mesh, lo, hi, matrix: None, flags: Self::FLAGS }
    }
    /// 0x62b110: the box through the matrix (0x62ac00) when one is set, else the local box.
    pub fn aabb(&self) -> (V3, V3) {
        match &self.matrix {
            Some(m) => m.box_to_world(self.lo, self.hi),
            None => (self.lo, self.hi),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChildShape {
    Box(BoxShape),
    Capsule(CapsuleShape),
    Sphere(SphereShape),
    Mesh(MeshChildShape),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Child {
    /// Local matrix (row-vector order, as the level data stores it) or none (the list matrix).
    pub local: Option<M4>,
    pub shape: ChildShape,
}

impl Child {
    pub fn set_matrix(&mut self, list: &M4) {
        let m = match &self.local {
            Some(l) => mat_mul4(l, list),
            None => *list,
        };
        match &mut self.shape {
            ChildShape::Box(b) => b.set_matrix(&m),
            ChildShape::Capsule(c) => c.set_matrix(&m),
            ChildShape::Sphere(s) => s.set_matrix(&m),
            ChildShape::Mesh(k) => k.matrix = Some(crate::static_tree::LocalMatrix::new(m)),
        }
    }
    pub fn aabb(&self) -> (V3, V3) {
        match &self.shape {
            ChildShape::Box(b) => b.aabb(),
            ChildShape::Capsule(c) => c.aabb(),
            ChildShape::Sphere(s) => s.aabb(),
            ChildShape::Mesh(k) => k.aabb(),
        }
    }
    /// Box 0x62dbd0 / capsule 0x628df0 / sphere 0x636660.
    pub fn volume(&self) -> f32 {
        match &self.shape {
            ChildShape::Box(b) => ((b.half[2] * b.half[1]) * b.half[0]) * 8.0,
            ChildShape::Capsule(c) => c.volume(),
            ChildShape::Sphere(s) => s.volume(),
            ChildShape::Mesh(_) => 1.0,
        }
    }
    /// Vtable +0x30 (box 0x62e740; capsule and sphere share 0x6288d0: radius = d + radius).
    pub fn inflate(&mut self, d: f32) {
        match &mut self.shape {
            ChildShape::Box(b) => b.half = b.half.map(|h| d + h),
            ChildShape::Capsule(c) => c.radius = d + c.radius,
            ChildShape::Sphere(s) => s.radius = d + s.radius,
            ChildShape::Mesh(_) => {}
        }
    }
}

/// Shape list state (the list's own flags, group and material stay in the body's header shape).
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeList {
    pub children: Vec<Child>,
    pub matrix: M4,
    /// +0x50 / +0x60.
    pub lo: V3,
    pub hi: V3,
}

impl ShapeList {
    pub fn new(children: Vec<Child>) -> Self {
        let mut s = Self { children, matrix: IDENTITY, lo: [0.0; 3], hi: [0.0; 3] };
        s.set_matrix(&IDENTITY);
        s
    }
    /// 0x628650 then the union 0x627cc0 (lo = child < cur ? child : cur, hi = cur < child ? child : cur).
    pub fn set_matrix(&mut self, m: &M4) {
        self.matrix = *m;
        let (mut lo, mut hi) = ([f32::MAX; 3], [-f32::MAX; 3]);
        for c in &mut self.children {
            c.set_matrix(m);
            let (l, h) = c.aabb();
            for k in 0..3 {
                lo[k] = if l[k] < lo[k] { l[k] } else { lo[k] };
                hi[k] = if hi[k] < h[k] { h[k] } else { hi[k] };
            }
        }
        self.lo = lo;
        self.hi = hi;
    }
    pub fn aabb(&self) -> (V3, V3) {
        (self.lo, self.hi)
    }
    pub fn volume(&self) -> f32 {
        let mut v = 0.0f32;
        for c in &self.children {
            v = c.volume() + v;
        }
        v
    }
    pub fn inflate(&mut self, d: f32) {
        for c in &mut self.children {
            c.inflate(d);
        }
    }
}

/// Mass properties of a list (0x627fe0 into a cleared accumulator 0x632020) in the list's current
/// frame (identity for a level body: the phys ctor's matrix, set by 0x622f10 before the call):
/// - each child gets mass vol_i (mass / V) and its centre of mass at its local translation
///   (child centre 0 moved by 0x6323b0); children of at most 1e-5 kg are skipped by the
///   accumulation 0x632180: c = (m_i c_i + m c) (1 / (m_i + m));
/// - the inertia is then replaced (0x632410) by a solid box of the list AABB's size:
///   I_x = ((2h_y)^2 + (2h_z)^2) (m / 12) etc. with h = hi - (hi + lo) 0.5, mass = `mass`.
/// Returns (centre of mass, inertia diagonal). Masses below 1e-5 leave the accumulator cleared.
pub fn list_mass(list: &ShapeList, mass: f32) -> Option<(V3, V3)> {
    if !(mass >= MIN_CHILD_MASS) {
        return None;
    }
    let ratio = mass / list.volume();
    let (mut am, mut ac) = (0.0f32, [0.0f32; 3]);
    for c in &list.children {
        let cm = c.volume() * ratio;
        // A kd-mesh child's mass properties are the generic 0x61f670: its centre (0, 0, 0) is not moved by its
        // local matrix, so it weighs in at the list origin (EMU, native_rigid_suite mesh_tree_hits_box).
        let cc = match (&c.local, &c.shape) {
            (_, ChildShape::Mesh(_)) | (None, _) => [0.0; 3],
            (Some(l), _) => [0.0 + l[12], 0.0 + l[13], 0.0 + l[14]],
        };
        if cm > MIN_CHILD_MASS {
            let total = cm + am;
            let s = [cm * cc[0] + am * ac[0], cm * cc[1] + am * ac[1], cm * cc[2] + am * ac[2]];
            let inv = 1.0 / total;
            ac = [s[0] * inv, s[1] * inv, s[2] * inv];
            am = total;
        }
    }
    let h = [0usize, 1, 2].map(|k| list.hi[k] - (list.hi[k] + list.lo[k]) * 0.5);
    let f = h.map(|x| x + x);
    let (xx, yy, zz) = (f[0] * f[0], f[1] * f[1], f[2] * f[2]);
    let k = mass * ONE_TWELFTH;
    Some((ac, [(yy + zz) * k, (zz + xx) * k, (xx + yy) * k]))
}

/// Inverse of a diagonal inertia through the engine's 3x3 cofactor inverse 0x6144a0:
/// det = (Iy Iz) Ix, then (Iy Iz) / det, (Ix Iz) / det, (Iy Ix) / det as products with 1 / det.
pub fn cofactor_inverse_diag(i: V3) -> V3 {
    let det = (i[1] * i[2]) * i[0];
    let f = if det == 0.0 { 0.0 } else { 1.0 / det };
    [(i[1] * i[2]) * f, (i[0] * i[2]) * f, (i[1] * i[0]) * f]
}

/// A collision primitive of a level body (scene dynamics block, primitive record kind byte), as
/// the shape builder 0x620500 turns it into a shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PrimitiveKind {
    /// Kind 3: box 0x62f050 with half extents = the three parameters.
    Box { half: V3 },
    /// Kind 2: capsule 0x629840 with radius r = (p.z < p.x ? p.x : p.z) and core half length
    /// p.y - r (the capsule's axis is the local up row).
    Capsule { radius: f32, half_length: f32 },
    /// Kind 1: sphere 0x636a00 (type 6, radius p.x; p.y / p.z unused).
    Sphere { radius: f32 },
    /// Kinds 4 / 5: triangle meshes 0x638710 / 0x62aef0 (types 3 / 1) [OPEN].
    Mesh { kind: u8 },
}

impl PrimitiveKind {
    /// From the record's kind byte and its three parameters (+0x08 / +0x0c / +0x10).
    pub fn from_record(kind: u8, p: V3) -> Option<Self> {
        Some(match kind {
            3 => PrimitiveKind::Box { half: p },
            2 => {
                let r = if p[2] < p[0] { p[0] } else { p[2] };
                PrimitiveKind::Capsule { radius: r, half_length: p[1] - r }
            }
            1 => PrimitiveKind::Sphere { radius: p[0] },
            4 | 5 => PrimitiveKind::Mesh { kind },
            _ => return None,
        })
    }
}

/// One primitive of a level body with its local matrix (row-vector order) or none.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Primitive {
    pub kind: PrimitiveKind,
    pub local: Option<M4>,
    /// Record +0x06: the mesh index of a kind-4 / kind-5 primitive (the scene's mesh table), else None.
    pub mesh: Option<u16>,
}

/// Why a level body cannot be built by the port (never silently replaced).
#[derive(Clone, Debug, PartialEq)]
pub enum CompoundError {
    /// No primitives: 0x620500 returns no shape and the body gets none.
    NoPrimitives,
    /// A single primitive without a local matrix is used directly (not as a list); its own mass
    /// properties (box 0x61f670 / 0x62e670) are [OPEN].
    SinglePrimitiveWithoutMatrix,
    /// A kind-4 mesh child (shape type 3, 0x638710: no city template uses one, prop census), or a kind-5 child whose mesh is
    /// not in the table handed to [`CompoundDesc::level_prop_with_meshes`].
    UnsupportedChild(PrimitiveKind),
    /// Template mass below 1e-5: the list mass properties stay cleared [OPEN: not in the data].
    MassTooSmall(f32),
}

/// A compound (shape list) body to add with [`super::World::add_compound`]: children with their
/// final (inflated) sizes, the rigid mass state of the cloned template, placement and flags.
#[derive(Clone, Debug)]
pub struct CompoundDesc {
    pub children: Vec<Child>,
    pub mass: f32,
    pub inv_mass: f32,
    /// Inverse inertia diagonal (body frame).
    pub inv_inertia: V3,
    /// Centre-of-mass offset in the body frame (the list's mass centre).
    pub com_offset: V3,
    pub rigid_flags: u32,
    pub rows: [V3; 3],
    pub position: V3,
    pub group: u8,
    /// The list's flag byte (0x06).
    pub shape_flags: u8,
    pub material: Option<super::material::MaterialId>,
    pub gravity: bool,
    pub asleep: bool,
    /// The kd meshes of the kind-5 children ([`MeshChildShape::mesh`] indexes this).
    pub meshes: Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>>,
}

impl CompoundDesc {
    /// A level prop from its level body template (the scene dynamics block: primitives in record
    /// order and the record mass +0x00) and its PhysObjType Mass, following the game:
    /// 1. level load 0x622730 -> 0x620500: the shape list (children in primitive order, local
    ///    matrices), list mass properties [`list_mass`] at the record mass in the identity frame,
    ///    rigid body 0x6262e0 (flags +0x90 cleared, inverse inertia by the cofactor inverse,
    ///    centre-of-mass offset = the mass centre);
    /// 2. prop manager 0x4f61f0 (per PhysObjType whose SpecialName names the body): children
    ///    inflated by 0.2, flags +0x90 |= 1 (angular damping only: no spin cap), and when the
    ///    template mass is below 50 the mass becomes Mass with the inverse inertia scaled by
    ///    1 / (Mass / m) (0x625550); the template leaves the world;
    /// 3. prop spawn 0x4fbbd0 -> 0x4f60f0: a clone (0x623650: list 0x627e10, boxes 0x62f050
    ///    copies of the half extents with flags 0x07, rigid 0x6261e0: mass, 1 / mass, offset,
    ///    inverse inertia and flag bits 0-1), collision group 3; the box set-up 0x4f6050 (0.4
    ///    clamp, box inertia, flags |= 3) is skipped for these props.
    pub fn level_prop(primitives: &[Primitive], record_mass: f32, physobj_mass: f32) -> Result<Self, CompoundError> {
        Self::level_prop_with_meshes(primitives, record_mass, physobj_mass, &[])
    }

    /// [`CompoundDesc::level_prop`] with the scene's kind-5 mesh table (`tf_formats::nu20::kd_terrain::parse`), so
    /// kd-mesh children (PO_treeNorLrg, CURRGEN) are built as [`MeshChildShape`]s.
    pub fn level_prop_with_meshes(
        primitives: &[Primitive],
        record_mass: f32,
        physobj_mass: f32,
        table: &[std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>],
    ) -> Result<Self, CompoundError> {
        if primitives.is_empty() {
            return Err(CompoundError::NoPrimitives);
        }
        if primitives.len() == 1 && primitives[0].local.is_none() {
            return Err(CompoundError::SinglePrimitiveWithoutMatrix);
        }
        let mut children = Vec::with_capacity(primitives.len());
        let mut meshes: Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>> = Vec::new();
        let mut used: Vec<u16> = Vec::new();
        for p in primitives {
            let shape = match p.kind {
                PrimitiveKind::Box { half } => {
                    ChildShape::Box(BoxShape::new(half, super::shape::flags::BOX_DEFAULT, 0, None))
                }
                PrimitiveKind::Capsule { radius, half_length } => ChildShape::Capsule(CapsuleShape::new(radius, half_length)),
                PrimitiveKind::Sphere { radius } => ChildShape::Sphere(SphereShape::new(radius)),
                PrimitiveKind::Mesh { kind: 5 } if p.mesh.is_some_and(|k| usize::from(k) < table.len()) => {
                    let k = p.mesh.expect("mesh index");
                    let at = used.iter().position(|&u| u == k).unwrap_or_else(|| {
                        used.push(k);
                        meshes.push(table[usize::from(k)].clone());
                        used.len() - 1
                    });
                    ChildShape::Mesh(MeshChildShape::new(at as u32, &meshes[at]))
                }
                other @ PrimitiveKind::Mesh { .. } => return Err(CompoundError::UnsupportedChild(other)),
            };
            children.push(Child { local: p.local, shape });
        }
        let mut list = ShapeList::new(children);
        let (com, inertia) = list_mass(&list, record_mass).ok_or(CompoundError::MassTooSmall(record_mass))?;
        let mut mass = record_mass;
        let mut inv_mass = if mass == 0.0 { 0.0 } else { 1.0 / mass };
        let mut inv_inertia = cofactor_inverse_diag(inertia);
        list.inflate(PROP_TEMPLATE_INFLATE);
        let flags = super::body::rigid_flags::DAMP_ANGULAR;
        if mass < PROP_TEMPLATE_MASS_LIMIT {
            let r = if physobj_mass == 0.0 || mass == 0.0 { 0.0 } else { physobj_mass / mass };
            let s = if r == 0.0 { 0.0 } else { 1.0 / r };
            inv_inertia = inv_inertia.map(|v| s * v);
            mass = physobj_mass;
            inv_mass = if mass == 0.0 { 0.0 } else { 1.0 / mass };
        }
        // The clone recomputes 1 / mass (0x6261e0), the same value.
        let inv_mass = if mass == 0.0 { 0.0 } else { inv_mass };
        // The loaded template's list box (the inertia above) has the kd mesh through its record matrix, but the
        // spawned prop places the mesh with the body matrix alone (EMU: its +0x40 equals the body matrix and the
        // world list box holds the raw mesh bounds; native_rigid_suite mesh_tree_hits_box, PO_treeNorLrg) [which
        // step drops the local matrix (the clone 0x4f60f0 or the spawn) is not decoded].
        let children = list
            .children
            .into_iter()
            .map(|c| if matches!(c.shape, ChildShape::Mesh(_)) { Child { local: None, ..c } } else { c })
            .collect();
        Ok(Self {
            children,
            mass,
            inv_mass,
            inv_inertia,
            com_offset: com,
            rigid_flags: flags,
            rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            position: [0.0; 3],
            group: super::world::PROP_GROUP,
            shape_flags: LIST_FLAGS,
            material: None,
            gravity: true,
            asleep: false,
            meshes,
        })
    }
    pub fn at(mut self, rows: [V3; 3], position: V3) -> Self {
        self.rows = rows;
        self.position = position;
        self
    }
}

/// The 4x4 product 0x627720 (a x b, row vectors) with the engine's sum orders (as the car's
/// compound boxes use it).
pub fn mat_mul4(a: &M4, b: &M4) -> M4 {
    let p = |i: usize, j: usize| a[i] * b[j];
    [
        ((p(0, 0) + p(3, 12)) + p(2, 8)) + p(1, 4),
        ((p(3, 13) + p(1, 5)) + p(2, 9)) + p(0, 1),
        ((p(2, 10) + p(0, 2)) + p(3, 14)) + p(1, 6),
        0.0,
        ((p(7, 12) + p(5, 4)) + p(4, 0)) + p(6, 8),
        ((p(6, 9) + p(5, 5)) + p(4, 1)) + p(7, 13),
        ((p(7, 14) + p(5, 6)) + p(6, 10)) + p(4, 2),
        0.0,
        ((p(9, 4) + p(8, 0)) + p(10, 8)) + p(11, 12),
        ((p(9, 5) + p(11, 13)) + p(10, 9)) + p(8, 1),
        ((p(10, 10) + p(8, 2)) + p(9, 6)) + p(11, 14),
        0.0,
        ((p(12, 0) + p(14, 8)) + p(13, 4)) + p(15, 12),
        ((p(15, 13) + p(14, 9)) + p(12, 1)) + p(13, 5),
        ((p(13, 6) + p(15, 14)) + p(14, 10)) + p(12, 2),
        1.0,
    ]
}
