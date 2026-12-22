//! The physics ("dynamics") block of an NU20 v1 level scene (GSC): rigid-body records and their
//! collision primitives, as the engine's level loader reads them (scene + 0x154 in memory, the
//! metadata header g + 0x150 in the file; loader 0x622730 -> shape builder 0x620500). Layout
//! from a private static read of those routines; field names describe the code that reads them.
//!
//! Block (i32 words; pointers are self-relative like the rest of the metadata):
//! +0x00 version (the loader needs > 9; < 0xc lacks the +0x48 / +0x4c tables; < 0xf has old body
//! flags), +0x04 body count, +0x08 body table (0x20 bytes each), +0x14 primitive count, +0x18
//! primitive table (0x14 bytes), +0x28 / +0x30 kind-4 mesh tables, +0x34 matrix count, +0x38
//! matrix table (0x40 bytes, row-vector 4x4), +0x3c kind-5 count, +0x40 kind-5 table (0x30 bytes),
//! +0x44 the static world's own kind-5 shape, +0x48 per-kind-5 words.
//!
//! Body record: +0x00 mass (f32), +0x04 f32 (no reader found), +0x08 name pointer (0 in the
//! files; the body is matched by its scene special's name), +0x0c flags (0x01 dynamic: a rigid
//! body is made; 0x02 platform; 0x04 phys flag via 0x622c00; 0x10 added to the world at load),
//! +0x0e special index (s16, -1 none: the special's placement matrix places the body), +0x10
//! matrix index (s16, used when there is no special).
//!
//! Primitive record: +0x00 kind (1 sphere, 2 capsule, 3 box, 4 / 5 meshes), +0x02 body index
//! (s16, -1 = the static world), +0x04 local matrix index (s16, -1 none), +0x06 mesh index
//! (kinds 4 / 5), +0x08 / +0x0c / +0x10 parameters (box: half extents; capsule: radius and
//! half height; sphere: radius). Kinds 4 / 5 mesh payloads are not decoded here.
use super::Reader;
use super::scene::{open, special_count, special_name};

#[derive(Debug, Clone, serde::Serialize)]
pub struct DynoBlock {
    pub version: u32,
    pub bodies: Vec<DynoBody>,
    pub primitives: Vec<DynoPrimitive>,
    pub matrices: Vec<[f32; 16]>,
    /// Count of the kind-5 mesh table (+0x3c; payloads not decoded).
    pub mesh5_count: u32,
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct DynoBody {
    pub mass: f32,
    pub word_04: f32,
    pub flags: u8,
    pub special: Option<u16>,
    /// The scene special's name (what the prop manager's SpecialName lookup matches).
    pub special_name: Option<String>,
    pub matrix: Option<u16>,
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct DynoPrimitive {
    pub kind: u8,
    pub body: Option<u16>,
    pub matrix: Option<u16>,
    pub mesh: Option<u16>,
    /// Raw parameters (not checked for finiteness: kinds 1 / 5 leave unused slots undefined).
    pub params: [f32; 3],
}

impl DynoBody {
    pub const DYNAMIC: u8 = 0x01;
    pub const PLATFORM: u8 = 0x02;
    pub const ADD_TO_WORLD: u8 = 0x10;
}

fn index(v: i16) -> Option<u16> {
    (v >= 0).then_some(v as u16)
}

fn raw(r: &Reader<'_>, at: usize) -> Result<f32, String> {
    Ok(f32::from_bits(r.u32(at)?))
}

/// Reads the scene's dynamics block; `Ok(None)` when the scene has none.
pub fn parse(data: &[u8]) -> Result<Option<DynoBlock>, String> {
    let (r, g, d) = open(data)?;
    let Some(b) = r.ptr(g + 0x150)? else {
        return Ok(None);
    };
    r.table(b, 1, 0x50)?;
    let version = r.u32(b)?;
    if version <= 9 {
        return Err(format!("dynamics block version {version} (the loader needs > 9)"));
    }
    let count = |at: usize, limit: u32| -> Result<usize, String> {
        let n = r.i32(b + at)?;
        if n < 0 || n as u32 > limit {
            return Err(format!("dynamics block count {n} at +{at:#x} implausible"));
        }
        Ok(n as usize)
    };
    let names: Vec<Option<String>> = {
        let n = special_count(&r, d)?;
        (0..n).map(|i| special_name(&r, d, i)).collect::<Result<_, _>>()?
    };
    let nb = count(4, 100_000)?;
    let np = count(0x14, 1_000_000)?;
    let nm = count(0x34, 1_000_000)?;
    let mut matrices = Vec::with_capacity(nm);
    if nm > 0 {
        let at = r.required_ptr(b + 0x38)?;
        r.table(at, nm, 0x40)?;
        for i in 0..nm {
            let mut m = [0.0f32; 16];
            for (k, v) in m.iter_mut().enumerate() {
                *v = raw(&r, at + 0x40 * i + 4 * k)?;
            }
            matrices.push(m);
        }
    }
    let mut bodies = Vec::with_capacity(nb);
    if nb > 0 {
        let at = r.required_ptr(b + 8)?;
        r.table(at, nb, 0x20)?;
        for i in 0..nb {
            let e = at + 0x20 * i;
            let special = index(r.u16(e + 0xe)? as i16);
            let matrix = index(r.u16(e + 0x10)? as i16);
            if let Some(m) = matrix {
                if usize::from(m) >= nm {
                    return Err(format!("body {i} matrix index {m} out of range"));
                }
            }
            bodies.push(DynoBody {
                mass: raw(&r, e)?,
                word_04: raw(&r, e + 4)?,
                flags: r.bytes(e + 0xc, 1)?[0],
                special,
                special_name: special.and_then(|s| names.get(usize::from(s)).cloned().flatten()),
                matrix,
            });
        }
    }
    let mut primitives = Vec::with_capacity(np);
    if np > 0 {
        let at = r.required_ptr(b + 0x18)?;
        r.table(at, np, 0x14)?;
        for i in 0..np {
            let e = at + 0x14 * i;
            let body = index(r.u16(e + 2)? as i16);
            let matrix = index(r.u16(e + 4)? as i16);
            if let Some(m) = matrix {
                if usize::from(m) >= nm {
                    return Err(format!("primitive {i} matrix index {m} out of range"));
                }
            }
            if let Some(bi) = body {
                if usize::from(bi) >= nb {
                    return Err(format!("primitive {i} body index {bi} out of range"));
                }
            }
            primitives.push(DynoPrimitive {
                kind: r.bytes(e, 1)?[0],
                body,
                matrix,
                mesh: index(r.u16(e + 6)? as i16),
                params: [raw(&r, e + 8)?, raw(&r, e + 0xc)?, raw(&r, e + 0x10)?],
            });
        }
    }
    Ok(Some(DynoBlock {
        version,
        bodies,
        primitives,
        matrices,
        mesh5_count: r.u32(b + 0x3c)?,
    }))
}

impl DynoBlock {
    /// Primitives of body `i` in record order (the order 0x620500 adds them to the list).
    pub fn body_primitives(&self, i: usize) -> impl Iterator<Item = &DynoPrimitive> {
        self.primitives.iter().filter(move |p| p.body == Some(i as u16))
    }
    /// First body whose special name matches case-insensitively (0x65e9a0 compare).
    pub fn find(&self, name: &str) -> Option<usize> {
        self.bodies
            .iter()
            .position(|b| b.special_name.as_deref().is_some_and(|n| n.eq_ignore_ascii_case(name)))
    }
}
