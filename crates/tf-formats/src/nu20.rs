//! Bounded reader for the measured Transformers (2007) PC character NU20 v1 layout.
//! Independently implemented from local structural measurements and public MIT format
//! references: Loomirr/TTGames-Workshop formats/classic-pc and AlubJ/BactaTank-Classic.
//! Matrices retain file order (D3D row-vector storage); column-vector consumers can
//! use `Mat4::from_cols_array`. No axis, unit, material-shader, or animation conversion
//! is silently applied. This is not a reader for every game using the NU20 signature.

use std::collections::{BTreeMap, BTreeSet};

pub mod dyno;
pub mod kd_terrain;
pub mod scene;

#[derive(Debug, Clone)]
pub struct Model {
    pub bones: Vec<Bone>,
    pub pois: Vec<Poi>,
    /// DEFINEPOI's numeric ID indexes this remap, not the physical POI table.
    /// A source 0xff is an explicitly absent locator, not record zero.
    pub poi_map: Vec<Option<usize>>,
    /// DEFINEJOINT's numeric ID indexes this remap to a bone (header +0x174 count, +0x178 bytes; the pose
    /// evaluator reads it at 0x577102). 0xff is an absent joint.
    pub joint_map: Vec<Option<usize>>,
    pub meshes: Vec<Mesh>,
    pub textures: Vec<Texture>,
    pub materials: Vec<Material>,
    pub layers: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct Poi {
    /// Bone-local locator matrix in raw NU20 coordinates. With no bone owner,
    /// the native resolver uses this matrix directly in character model space.
    pub local: [f32; 16],
    pub bone: Option<usize>,
}

#[derive(Debug, Clone)]
pub struct Bone {
    pub name: String,
    pub parent: Option<usize>,
    pub bind_local: [f32; 16],
    pub inverse_bind: [f32; 16],
    /// Separate matrix in the 96-byte bone record; retained for animation research.
    pub record_matrix: [f32; 16],
}

#[derive(Debug, Clone)]
pub struct Texture {
    /// Opaque identity from the TST0 record, not a filename or proven digest algorithm.
    pub content_id: [u8; 16],
    /// A complete DDS file, or absent if this logical texture has no local payload.
    pub dds: Option<Vec<u8>>,
    /// Additional logical cubemap slots refer to their first slot, without cloning DDS.
    pub cube_face_of: Option<usize>,
    pub width: u32,
    pub height: u32,
}

/// Lightweight texture inventory for an on-demand source resolver. Logical slots
/// preserve material indices. Only physical DDS owners have a payload offset.
#[derive(Debug, Clone)]
pub struct TextureEntry {
    pub content_id: [u8; 16],
    pub width: u32,
    pub height: u32,
    pub cube_face_of: Option<usize>,
    pub payload_offset: Option<usize>,
    pub payload_len: usize,
}

#[derive(Debug, Clone)]
pub struct Material {
    pub base_texture: Option<usize>,
    /// Original reference, including the measured 0x4000 missing-payload marker.
    pub base_texture_encoded: u16,
    pub base_texture_flags: u16,
    /// Native material address codes: 0 repeat, 1 clamp, 2 mirror, 3 border.
    pub address_u: u8,
    pub address_v: u8,
    /// Raw native render-state bits. The host must report unsupported combinations.
    pub render_flags: u32,
    /// Native low-nibble blend code: 0 opaque, 1 alpha blend, 2 alpha-additive,
    /// 3 reverse subtract, 10 alpha-test-only. Other codes are retained, not guessed.
    pub alpha_mode: u8,
    /// Independent alpha-test code: 0/1 disabled; 5 uses alpha_ref; other values
    /// above 1 use zero. Native comparison is GREATER, except mode 10 uses GEQUAL.
    pub alpha_test: u8,
    pub alpha_ref: u8,
    /// Native culling code: 0/1 opposite winding, 2 none, 3 preserves prior state.
    pub cull_mode: u8,
    pub vertex_format: u32,
    /// Stored byte colour, normalized. The native shader ignores its RGB on a textured
    /// layer 0 and uses it only for untextured surfaces (material-shading.md).
    pub color: [f32; 4],
    /// layer_kOpacities.r (+0xd8): multiplies texture and vertex alpha.
    pub opacity: f32,
    /// Render-bucket sort priority (+0x76); buckets draw in ascending order.
    pub sort_priority: i16,
    /// Floats +0x80..+0x8c. In game the colour pass draws only the copy of a byte-identical geometry group whose
    /// vector is non-zero (1,1,1,1); its all-zero copies (the B / C passes) are drawn only into the shadow map
    /// [Observed live, BarricadeCar, REND-2]. No reader: the selector 0x56a100 keys on +0xf8 (Shading::layer1_op),
    /// which picks the same copies in every shipped duplicate group (run log 341).
    pub pass_weights: [f32; 4],
    /// Uber-shader inputs (private material-shading.md section 2).
    pub shading: Shading,
}

/// Per-material inputs of the native uber-shader. Texture slots are logical indices.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Shading {
    /// Feature bits D (+0xb4): 0 normal map, 2 Fresnel, 3 Phong, 5 cube env, 6 layer 1,
    /// 10 refraction, 12 lighting disabled, ...
    pub features: u32,
    pub layer1_texture: Option<usize>,
    /// Layer-1 combine op (+0xf8): 1 over, 2 add, 3 subtract, 4 multiply, 0xff absent.
    pub layer1_op: u8,
    pub specular_texture: Option<usize>,
    pub normal_texture: Option<usize>,
    pub cube_texture: Option<usize>,
    pub layer0_diffuse: [f32; 4],
    pub layer1_diffuse: [f32; 4],
    /// layer_kOpacities (+0xd8..+0xe4).
    pub opacities: [f32; 4],
    pub ambient: [f32; 4],
    pub glow: [f32; 4],
    /// specular_specular (+0x128), used when there is no reflectivity map.
    pub specular_color: [f32; 4],
    pub specular_intensity: f32,
    pub specular_power: f32,
    pub bump_scale: f32,
    pub env_intensity: f32,
    pub env_diffuse_weight: f32,
    pub env_hdr_weight: f32,
    pub fresnel_min: f32,
    pub fresnel_exponent: f32,
    /// Byte +0xfb != 0 negates the tangent frame.
    pub bitangent_flip: bool,
}

#[derive(Debug, Clone)]
pub struct Mesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub uvs2: Vec<[f32; 2]>,
    pub colors: Vec<[f32; 4]>,
    pub tangents: Vec<[f32; 4]>,
    /// Triangle-list indices, with strip winding and degenerate removal applied.
    pub indices: Vec<u32>,
    /// Direct skeleton indices, after resolving the mesh's eight-entry palette.
    /// Empty for a rigid mesh. Only the first three weights are stored by this format.
    pub joints: Vec<[u16; 4]>,
    pub weights: Vec<[f32; 4]>,
    pub material_index: Option<usize>,
    /// A present owner makes positions bone-local. Without one, positions are in
    /// model space; joints distinguish skins from measured unskinned shared draws.
    pub rigid_bone: Option<usize>,
    pub layer_index: usize,
    pub source_mesh: usize,
}

pub(crate) struct Reader<'a> {
    data: &'a [u8],
    metadata: usize,
}
impl<'a> Reader<'a> {
    pub(crate) fn bytes(&self, at: usize, len: usize) -> Result<&'a [u8], String> {
        let end = at.checked_add(len).ok_or("NU20 extent overflow")?;
        self.data
            .get(at..end)
            .ok_or_else(|| format!("NU20 truncated span at {at:#x}, length {len}"))
    }
    pub(crate) fn u16(&self, at: usize) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.bytes(at, 2)?.try_into().unwrap()))
    }
    pub(crate) fn u32(&self, at: usize) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.bytes(at, 4)?.try_into().unwrap()))
    }
    pub(crate) fn i32(&self, at: usize) -> Result<i32, String> {
        Ok(self.u32(at)? as i32)
    }
    pub(crate) fn float(&self, at: usize) -> Result<f32, String> {
        let value = f32::from_bits(self.u32(at)?);
        if value.is_finite() {
            Ok(value)
        } else {
            Err(format!("NU20 non-finite float at {at:#x}"))
        }
    }
    pub(crate) fn vector<const N: usize>(&self, at: usize) -> Result<[f32; N], String> {
        let mut out = [0.0; N];
        for (i, value) in out.iter_mut().enumerate() {
            *value = self.float(at + 4 * i)?;
        }
        Ok(out)
    }
    pub(crate) fn ptr(&self, at: usize) -> Result<Option<usize>, String> {
        self.table(at, 1, 4)?;
        let relative = self.i32(at)?;
        if relative == 0 {
            return Ok(None);
        }
        let target = at as i64 + i64::from(relative);
        if target < self.metadata as i64 || target >= self.data.len() as i64 {
            return Err(format!("NU20 metadata pointer outside region at {at:#x}"));
        }
        Ok(Some(target as usize))
    }
    pub(crate) fn required_ptr(&self, at: usize) -> Result<usize, String> {
        self.ptr(at)?
            .ok_or_else(|| format!("NU20 null required pointer at {at:#x}"))
    }
    pub(crate) fn table(&self, at: usize, count: usize, stride: usize) -> Result<(), String> {
        if count > 1_000_000 || at < self.metadata {
            return Err("NU20 invalid metadata table".into());
        }
        let size = count.checked_mul(stride).ok_or("NU20 table overflow")?;
        self.bytes(at, size)?;
        Ok(())
    }
    pub(crate) fn string(&self, at: usize) -> Result<String, String> {
        self.table(at, 1, 1)?;
        let bytes = &self.data[at..self.data.len().min(at + 4096)];
        let end = bytes
            .iter()
            .position(|v| *v == 0)
            .ok_or("NU20 unterminated string")?;
        Ok(bytes[..end].iter().map(|v| char::from(*v)).collect())
    }
}

/// Texture descriptors/DDS payloads and the vertex/index buffer lists that precede
/// metadata in every payload-first NU20 v1 file (characters and scenes).
/// One logical texture slot: dimensions, identity and the byte span of its DDS payload.
pub(crate) struct TextureSpan {
    pub content_id: [u8; 16],
    pub span: Option<(usize, usize)>,
    pub cube_face_of: Option<usize>,
    pub width: u32,
    pub height: u32,
}

/// Walk the leading payload as spans only (scenes can be hundreds of MB).
pub(crate) fn payload_spans<'a>(
    r: &Reader<'a>,
    data: &'a [u8],
    p: usize,
) -> Result<(Vec<TextureSpan>, [Vec<&'a [u8]>; 2]), String> {
    let texture_entries = texture_index(data)?;
    let texture_count = r.u16(4)? as usize;
    let mut textures = Vec::with_capacity(texture_count);
    let mut cursor = 6;
    while textures.len() < texture_count {
        let width = r.i32(cursor)?;
        let height = r.i32(cursor + 4)?;
        let len = r.u32(cursor + 20)? as usize;
        let slots = if width < 0 { 6 } else { 1 };
        if width == i32::MIN || height < 0 || textures.len() + slots > texture_count {
            return Err("NU20 invalid texture dimensions or logical slot count".into());
        }
        cursor += 24;
        if cursor.checked_add(len).ok_or("NU20 texture overflow")? > p {
            return Err("NU20 texture overlaps metadata".into());
        }
        let span = if len == 0 {
            None
        } else {
            if len < 128 || r.bytes(cursor, 4)? != b"DDS " {
                return Err("NU20 texture is not a complete DDS header".into());
            }
            Some((cursor, len))
        };
        let owner = textures.len();
        for face in 0..slots {
            textures.push(TextureSpan {
                content_id: texture_entries[textures.len()].content_id,
                span: if face == 0 { span } else { None },
                cube_face_of: (face > 0).then_some(owner),
                width: width.unsigned_abs(),
                height: height as u32,
            });
        }
        cursor += len;
    }
    let mut buffers = [Vec::new(), Vec::new()];
    for list in &mut buffers {
        let count = r.u16(cursor)? as usize;
        cursor += 2;
        if count > 4096 {
            return Err("NU20 too many buffers".into());
        }
        for _ in 0..count {
            let len = r.u32(cursor)? as usize;
            cursor += 4;
            if cursor.checked_add(len).ok_or("NU20 buffer overflow")? > p {
                return Err("NU20 buffer overlaps metadata".into());
            }
            list.push(r.bytes(cursor, len)?);
            cursor += len;
        }
    }
    if cursor > p || p - cursor > 256 || r.bytes(cursor, p - cursor)?.iter().any(|v| *v != 0) {
        return Err("NU20 unsupported payload padding".into());
    }
    Ok((textures, buffers))
}

impl TextureSpan {
    pub(crate) fn materialize(&self, data: &[u8]) -> Texture {
        Texture {
            content_id: self.content_id,
            dds: self.span.map(|(at, len)| data[at..at + len].to_vec()),
            cube_face_of: self.cube_face_of,
            width: self.width,
            height: self.height,
        }
    }
}

/// Texture descriptors/DDS payloads and the vertex/index buffer lists that precede
/// metadata in every payload-first NU20 v1 file (characters and scenes).
fn payload<'a>(r: &Reader<'a>, data: &'a [u8], p: usize) -> Result<(Vec<Texture>, [Vec<&'a [u8]>; 2]), String> {
    let (spans, buffers) = payload_spans(r, data, p)?;
    Ok((spans.iter().map(|t| t.materialize(data)).collect(), buffers))
}

/// Material table at g+8/g+0xc, shared by characters and scenes.
fn packed(r: &Reader<'_>, at: usize) -> Result<[f32; 4], String> {
    let c = r.bytes(at, 4)?;
    Ok([0, 1, 2, 3].map(|k| f32::from(c[k]) / 255.0))
}

fn slot(r: &Reader<'_>, at: usize, texture_count: usize) -> Result<Option<usize>, String> {
    let v = r.i32(at)?;
    if v < 0 {
        return Ok(None);
    }
    let index = (v as usize) & 0x3fff;
    if v as usize & !0x7fff != 0 || index >= texture_count {
        return Err(format!("NU20 material texture slot {at:#x} value {v:#x} outside logical table"));
    }
    Ok(Some(index))
}

fn shading(r: &Reader<'_>, at: usize, texture_count: usize) -> Result<Shading, String> {
    Ok(Shading {
        features: r.u32(at + 0xb4)?,
        layer1_texture: slot(r, at + 0xbc, texture_count)?,
        layer1_op: r.bytes(at + 0xf8, 1)?[0],
        specular_texture: slot(r, at + 0xfc, texture_count)?,
        normal_texture: slot(r, at + 0x100, texture_count)?,
        cube_texture: slot(r, at + 0x104, texture_count)?,
        layer0_diffuse: packed(r, at + 0xc8)?,
        layer1_diffuse: packed(r, at + 0xcc)?,
        opacities: r.vector(at + 0xd8)?,
        ambient: packed(r, at + 0x11c)?,
        glow: packed(r, at + 0x120)?,
        specular_color: packed(r, at + 0x128)?,
        specular_intensity: r.float(at + 0x12c)?,
        specular_power: r.float(at + 0x130)?,
        bump_scale: r.float(at + 0x134)?,
        env_intensity: r.float(at + 0x13c)?,
        env_diffuse_weight: r.float(at + 0x140)?,
        env_hdr_weight: r.float(at + 0x248)?,
        fresnel_min: r.float(at + 0x144)?,
        fresnel_exponent: r.float(at + 0x148)?,
        bitangent_flip: r.bytes(at + 0xfb, 1)?[0] != 0,
    })
}

pub(crate) fn parse_materials(r: &Reader<'_>, g: usize, texture_count: usize) -> Result<Vec<Material>, String> {
    let material_count = r.u32(g + 0x0c)? as usize;
    let material_table = r.required_ptr(g + 8)?;
    r.table(material_table, material_count, 4)?;
    let mut materials = Vec::with_capacity(material_count);
    for i in 0..material_count {
        let at = r.required_ptr(material_table + i * 4)?;
        r.table(at, 1, 0x274)?;
        let texture = r.u16(at + 0x74)?;
        let base_texture_flags = if texture == 0xffff {
            0
        } else {
            texture & 0xc000
        };
        if base_texture_flags != 0 && base_texture_flags != 0x4000 {
            return Err("NU20 unsupported base texture reference flags".into());
        }
        let index = usize::from(texture & 0x3fff);
        let base_texture = if texture == 0xffff {
            None
        } else if index >= texture_count {
            return Err("NU20 base texture index outside logical table".into());
        } else {
            Some(index)
        };
        let c = r.bytes(at + 0xc8, 4)?;
        let sampler_flags = r.u32(at + 0x40)?;
        materials.push(Material {
            base_texture,
            base_texture_encoded: texture,
            base_texture_flags,
            address_u: ((sampler_flags >> 8) & 3) as u8,
            address_v: ((sampler_flags >> 10) & 3) as u8,
            render_flags: sampler_flags,
            alpha_mode: (sampler_flags & 15) as u8,
            alpha_test: ((sampler_flags >> 20) & 7) as u8,
            alpha_ref: ((sampler_flags >> 23) & 255) as u8,
            cull_mode: ((sampler_flags >> 12) & 3) as u8,
            vertex_format: r.u32(at + 0x1f0)?,
            opacity: r.float(at + 0xd8)?,
            sort_priority: r.u16(at + 0x76)? as i16,
            pass_weights: r.vector(at + 0x80)?,
            shading: shading(r, at, texture_count)?,
            color: [
                c[0] as f32 / 255.0,
                c[1] as f32 / 255.0,
                c[2] as f32 / 255.0,
                c[3] as f32 / 255.0,
            ],
        });
    }

    Ok(materials)
}

pub(crate) fn triangle_list(strip: &[u16]) -> Vec<u32> {
    let mut out = Vec::with_capacity(strip.len().saturating_sub(2) * 3);
    for (i, t) in strip.windows(3).enumerate() {
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            continue;
        }
        let tri = if i % 2 == 0 {
            [t[0], t[1], t[2]]
        } else {
            [t[1], t[0], t[2]]
        };
        out.extend(tri.map(u32::from));
    }
    out
}

/// Read only texture descriptors and identities, without copying DDS or geometry.
/// Matching identities may still have different DDS encodings; callers must apply
/// an explicit source-selection policy and report ambiguous candidates.
pub fn texture_index(data: &[u8]) -> Result<Vec<TextureEntry>, String> {
    if data.len() > 256 * 1024 * 1024 {
        return Err("NU20 file exceeds 256 MiB limit".into());
    }
    let mut r = Reader { data, metadata: 0 };
    let p = r.u32(0)? as usize + 4;
    if r.bytes(p, 4)? != b"NU20" || r.u32(p + 8)? != 1 {
        return Err("Unsupported NU20 texture inventory envelope".into());
    }
    let extent = r.i32(p + 4)?;
    if extent >= 0 || p as i64 - i64::from(extent) != data.len() as i64 {
        return Err("NU20 texture inventory metadata extent mismatch".into());
    }
    r.metadata = p;
    let g = p + 32 + r.u32(p + 28)? as usize;
    let count = r.u16(4)? as usize;
    if r.u32(g)? as usize != count {
        return Err("NU20 logical texture counts disagree".into());
    }
    if count == 0 {
        return Ok(Vec::new());
    }
    let table = r.required_ptr(g + 4)?;
    r.table(table, count, 4)?;
    let mut out = Vec::with_capacity(count);
    let mut cursor = 6usize;
    while out.len() < count {
        let w = r.i32(cursor)?;
        let h = r.i32(cursor + 4)?;
        let size = r.u32(cursor + 20)? as usize;
        let slots = if w < 0 { 6 } else { 1 };
        if w == i32::MIN || h < 0 || out.len() + slots > count {
            return Err("NU20 invalid texture dimensions/slot extent".into());
        }
        cursor += 24;
        let end = cursor
            .checked_add(size)
            .ok_or("NU20 texture size overflow")?;
        if end > p {
            return Err("NU20 texture data overlaps metadata".into());
        }
        if size != 0 && (size < 128 || r.bytes(cursor, 4)? != b"DDS ") {
            return Err("NU20 invalid DDS texture payload".into());
        }
        if size != 0 && (r.u32(cursor + 12)? != h as u32 || r.u32(cursor + 16)? != w.unsigned_abs())
        {
            return Err("NU20 DDS dimensions disagree with texture descriptor".into());
        }
        let owner = out.len();
        for face in 0..slots {
            let record = r.required_ptr(table + out.len() * 4)?;
            r.table(record, 1, 40)?;
            let width = r.u32(record)?;
            let height = r.u32(record + 4)?;
            if face == 0 && (width != w.unsigned_abs() || height != h as u32) {
                return Err("NU20 texture metadata/payload dimensions disagree".into());
            }
            let content_id = r.bytes(record + 8, 16)?.try_into().unwrap();
            out.push(TextureEntry {
                content_id,
                width,
                height,
                cube_face_of: if face == 0 { None } else { Some(owner) },
                payload_offset: if size != 0 && face == 0 {
                    Some(cursor)
                } else {
                    None
                },
                payload_len: if face == 0 { size } else { 0 },
            });
        }
        cursor = end;
    }
    Ok(out)
}

/// Parse the supported PC character file without retaining a borrow of its bytes.
/// Every primitive, vertex format, layer assignment, and active skin weight is checked.
pub fn parse(data: &[u8]) -> Result<Model, String> {
    if data.len() > 256 * 1024 * 1024 {
        return Err("NU20 file exceeds 256 MiB limit".into());
    }
    let mut r = Reader { data, metadata: 0 };
    let p = (r.u32(0)? as usize)
        .checked_add(4)
        .ok_or("NU20 offset overflow")?;
    if r.bytes(p, 4)? != b"NU20" {
        return Err("Not a supported payload-first NU20 character file".into());
    }
    let size = r.i32(p + 4)?;
    if size >= 0 || p as i64 - i64::from(size) != data.len() as i64 || r.u32(p + 8)? != 1 {
        return Err("Unsupported NU20 metadata extent or version (expected v1)".into());
    }
    r.metadata = p;
    let mut chunks = BTreeSet::new();
    let mut at = p + 16;
    loop {
        let tag: [u8; 4] = r.bytes(at, 4)?.try_into().unwrap();
        let length = r.u32(at + 4)? as usize;
        if length < 8 || !chunks.insert(tag) {
            return Err("NU20 invalid or duplicate chunk".into());
        }
        r.table(at, 1, length)?;
        at += length;
        if &tag == b"VBIB" {
            break;
        }
    }
    if !chunks.contains(b"HEAD") || !chunks.contains(b"CDAT") {
        return Err("NU20 missing character chunks".into());
    }
    let g = p + 32 + r.u32(p + 28)? as usize;
    r.table(g, 1, 0x1d0)?;

    let (textures, buffers) = payload(&r, data, p)?;

    let bone_count = r.u32(g + 0x164)? as usize;
    if bone_count == 0 || bone_count > 255 {
        return Err("NU20 invalid bone count".into());
    }
    let bone_table = r.required_ptr(g + 0x168)?;
    r.table(bone_table, bone_count, 96 + 64 + 64)?;
    let mut bones = Vec::with_capacity(bone_count);
    for i in 0..bone_count {
        let at = bone_table + i * 96;
        let parent_byte = r.bytes(at + 80, 1)?[0];
        let parent = if parent_byte == 255 {
            None
        } else {
            Some(usize::from(parent_byte))
        };
        if parent.is_some_and(|parent| parent >= bone_count || parent == i) {
            return Err("NU20 invalid bone parent".into());
        }
        bones.push(Bone {
            name: r.string(r.required_ptr(at + 76)?)?,
            parent,
            record_matrix: r.vector(at)?,
            bind_local: r.vector(bone_table + bone_count * 96 + i * 64)?,
            inverse_bind: r.vector(bone_table + bone_count * 160 + i * 64)?,
        });
    }
    for bone in &bones {
        let mut parent = bone.parent;
        let mut depth = 0;
        while let Some(index) = parent {
            depth += 1;
            if depth >= bone_count {
                return Err("NU20 cyclic bone hierarchy".into());
            }
            parent = bones[index].parent;
        }
    }

    let materials = parse_materials(&r, g, textures.len())?;

    let mesh_header = (g + 0x1cc) as i64 + i64::from(r.i32(g + 0x1cc)?) + 16;
    if mesh_header < p as i64 {
        return Err("NU20 mesh header outside metadata".into());
    }
    let mesh_header = mesh_header as usize;
    let mesh_count = r.u32(mesh_header + 4)? as usize;
    if mesh_count == 0 {
        return Err("NU20 character contains no meshes".into());
    }
    let mesh_table = r.required_ptr(mesh_header)?;
    r.table(mesh_table, mesh_count, 4)?;
    let mut records = Vec::with_capacity(mesh_count);
    let mut record_lookup = BTreeMap::new();
    for i in 0..mesh_count {
        let at = r.required_ptr(mesh_table + i * 4)?;
        r.table(at, 1, 40)?;
        if record_lookup.insert(at, i).is_some() {
            return Err("NU20 duplicate mesh record".into());
        }
        records.push(at);
    }
    let joint_map_count = r.u32(g + 0x174)? as usize;
    if joint_map_count > 4096 {
        return Err("NU20 joint map exceeds bounded byte-record layout".into());
    }
    let mut joint_map = Vec::with_capacity(joint_map_count);
    if joint_map_count > 0 {
        let table = r.required_ptr(g + 0x178)?;
        for (logical, byte) in r.bytes(table, joint_map_count)?.iter().copied().enumerate() {
            let bone = (byte != 255).then_some(usize::from(byte));
            if bone.is_some_and(|index| index >= bone_count) {
                return Err(format!("NU20 joint mapping {logical} references an invalid bone"));
            }
            joint_map.push(bone);
        }
    }
    let poi_count = r.u32(g + 0x17c)? as usize;
    let poi_map_count = r.u32(g + 0x184)? as usize;
    if poi_count > 255 || poi_map_count > 4096 {
        return Err("NU20 POI count exceeds bounded byte-record layout".into());
    }
    let mut pois = Vec::with_capacity(poi_count);
    if poi_count > 0 {
        let table = r.required_ptr(g + 0x180)?;
        r.table(table, poi_count, 80)?;
        for i in 0..poi_count {
            let at = table + i * 80;
            let local: [f32; 16] = r.vector(at)?;
            if local[3] != 0.0 || local[7] != 0.0 || local[11] != 0.0 || local[15] != 1.0 {
                return Err(format!("NU20 POI {i} has a non-affine local matrix"));
            }
            let byte = r.bytes(at + 0x44, 1)?[0];
            let bone = if byte == 255 {
                None
            } else {
                Some(usize::from(byte))
            };
            if bone.is_some_and(|index| index >= bone_count) {
                return Err(format!("NU20 POI {i} bone index is outside skeleton"));
            }
            // Offset 0x40 is opaque source metadata; the measured native locator
            // resolver does not dereference it. It is not a valid name pointer.
            if r.bytes(at + 0x45, 11)?.iter().any(|byte| *byte != 0) {
                return Err(format!("NU20 POI {i} has unsupported trailing fields"));
            }
            pois.push(Poi { local, bone });
        }
    }
    let mut poi_map = Vec::with_capacity(poi_map_count);
    if poi_map_count > 0 {
        let table = r.required_ptr(g + 0x188)?;
        r.table(table, poi_map_count, 1)?;
        for (logical, byte) in r.bytes(table, poi_map_count)?.iter().copied().enumerate() {
            let record = if byte == 255 {
                None
            } else {
                Some(usize::from(byte))
            };
            if record.is_some_and(|index| index >= poi_count) {
                return Err(format!(
                    "NU20 POI mapping {logical} references an invalid record"
                ));
            }
            poi_map.push(record);
        }
    }
    let layer_count = r.u32(g + 0x18c)? as usize;
    let layer_table = r.required_ptr(g + 0x190)?;
    r.table(layer_table, layer_count, 20)?;
    let display = r.required_ptr(g + 0x10c)?;
    let command_count = r.u32(display + 4)? as usize;
    r.table(display + 0x98, command_count, 16)?;
    let mut layers = Vec::with_capacity(layer_count);
    let mut assignments = Vec::new();
    let mut seen = vec![false; mesh_count];
    for layer in 0..layer_count {
        let at = layer_table + layer * 20;
        layers.push(r.string(r.required_ptr(at)?)?);
        for field in [4, 8, 12, 16] {
            let Some(target) = r.ptr(at + field)? else {
                continue;
            };
            let rigid = field == 4 || field == 12;
            if rigid {
                r.table(target, bone_count, 4)?;
            }
            for b in 0..if rigid { bone_count } else { 1 } {
                let object = if rigid {
                    r.ptr(target + b * 4)?
                } else {
                    Some(target)
                };
                let Some(object) = object else {
                    continue;
                };
                let special = r.required_ptr(object + 8)?;
                r.table(special, 1, 0xb4)?;
                let transform: [f32; 16] = r.vector(special)?;
                let identity = [
                    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                ];
                if transform
                    .iter()
                    .zip(identity)
                    .any(|(a, b)| (a - b).abs() > 0.00001)
                {
                    return Err(
                        "NU20 nonidentity object transform needs explicit composition".into(),
                    );
                }
                let Some(model) = r.ptr(special + 0xb0)? else {
                    continue;
                };
                let count = r.u32(model)? as usize;
                if count == 0 {
                    continue;
                }
                let mats = r.required_ptr(model + 4)?;
                let cmds = r.required_ptr(model + 8)?;
                r.table(mats, count, 4)?;
                r.table(cmds, count, 4)?;
                for j in 0..count {
                    let command = r.u32(cmds + j * 4)? as usize;
                    if command >= command_count {
                        return Err("NU20 draw command index outside table".into());
                    }
                    let command = display + 0x98 + command * 16;
                    if r.u32(command)? != 0x82 {
                        return Err("NU20 unsupported mesh draw command".into());
                    }
                    let record = r.required_ptr(command + 4)?;
                    let mesh = *record_lookup
                        .get(&record)
                        .ok_or("NU20 draw references unknown mesh")?;
                    let material = r.i32(mats + j * 4)?;
                    if material < 0 || material as usize >= materials.len() {
                        return Err("NU20 draw material outside table".into());
                    }
                    if assignments.len() >= 1_000_000 {
                        return Err("NU20 excessive draw assignments".into());
                    }
                    assignments.push((
                        mesh,
                        material as usize,
                        if rigid { Some(b) } else { None },
                        layer,
                    ));
                    seen[mesh] = true;
                }
            }
        }
    }
    if seen.iter().any(|v| !v) {
        return Err("NU20 unassigned mesh: cannot infer its material or skeleton ownership".into());
    }
    let mut meshes = Vec::with_capacity(assignments.len());
    let mut total_vertices = 0usize;
    for (source_mesh, material, rigid_bone, layer_index) in assignments {
        let q = records[source_mesh];
        if r.u32(q)? != 6 {
            return Err("NU20 unsupported primitive (expected triangle strip)".into());
        }
        let triangle_count = r.u16(q + 4)? as usize;
        let stride = r.u16(q + 6)? as usize;
        let palette = r.bytes(q + 8, 8)?;
        let first_vertex = r.u32(q + 16)? as usize;
        let vertex_count = r.u32(q + 20)? as usize;
        let first_index = r.u32(q + 24)? as usize;
        let ib = r.u32(q + 28)? as usize;
        let vb = r.u32(q + 36)? as usize;
        if vertex_count > 65536 {
            return Err("NU20 vertex count exceeds 16-bit mesh index domain".into());
        }
        total_vertices = total_vertices
            .checked_add(vertex_count)
            .ok_or("NU20 expanded vertex count overflow")?;
        if total_vertices > 4_000_000 {
            return Err("NU20 expanded geometry exceeds 4M vertices".into());
        }
        let format = materials[material].vertex_format;
        let (expected_stride, uv_count, tangent, skin) = match format {
            0x909 => (28, 1, false, false),
            0x28909 => (36, 1, false, true),
            0x28929 => (40, 1, true, true),
            0x1109 => (36, 2, false, false),
            0x109 => (20, 0, false, false),
            0x28109 => (28, 0, false, true),
            0x929 => (32, 1, true, false),
            _ => {
                return Err(format!(
                    "NU20 unsupported measured vertex format {format:#x}"
                ));
            }
        };
        // Five measured Hi files mix unskinned tangent meshes into the shared
        // object alongside skins. Their palette is entirely unused (0xff), and
        // the object transform is identity as checked above. Do not invent a
        // bone owner or skin weights for these model-space draws.
        let unskinned_shared = !skin
            && rigid_bone.is_none()
            && format == 0x929
            && palette.iter().all(|value| *value == 255);
        if stride != expected_stride || (skin == rigid_bone.is_some() && !unskinned_shared) {
            return Err(format!(
                "NU20 vertex format/stride/rigid ownership disagreement: format={format:#x}, stride={stride}, expected_stride={expected_stride}, rigid_bone={rigid_bone:?}, source_mesh={source_mesh}"
            ));
        }
        let vertex_bytes = *buffers[0].get(vb).ok_or("NU20 missing vertex buffer")?;
        let index_bytes = *buffers[1].get(ib).ok_or("NU20 missing index buffer")?;
        let start = first_vertex
            .checked_mul(stride)
            .ok_or("NU20 vertex offset overflow")?;
        let length = vertex_count
            .checked_mul(stride)
            .ok_or("NU20 vertex span overflow")?;
        let end = start
            .checked_add(length)
            .ok_or("NU20 vertex end overflow")?;
        let verts = vertex_bytes
            .get(start..end)
            .ok_or("NU20 vertex range outside buffer")?;
        let index_start = first_index
            .checked_mul(2)
            .ok_or("NU20 index offset overflow")?;
        let index_end = index_start
            .checked_add((triangle_count + 2) * 2)
            .ok_or("NU20 index end overflow")?;
        let strip_bytes = index_bytes
            .get(index_start..index_end)
            .ok_or("NU20 strip outside buffer")?;
        let strip: Vec<u16> = strip_bytes
            .chunks_exact(2)
            .map(|v| u16::from_le_bytes([v[0], v[1]]))
            .collect();
        if strip.iter().any(|v| usize::from(*v) >= vertex_count) {
            return Err("NU20 mesh index outside vertex range".into());
        }
        let mut mesh = Mesh {
            positions: Vec::with_capacity(vertex_count),
            normals: Vec::with_capacity(vertex_count),
            uvs: Vec::new(),
            uvs2: Vec::new(),
            colors: Vec::with_capacity(vertex_count),
            tangents: Vec::new(),
            indices: triangle_list(&strip),
            joints: Vec::new(),
            weights: Vec::new(),
            material_index: Some(material),
            rigid_bone,
            layer_index,
            source_mesh,
        };
        let vr = Reader {
            data: verts,
            metadata: 0,
        };
        for i in 0..vertex_count {
            let v = i * stride;
            mesh.positions.push(vr.vector(v)?);
            let n = vr.bytes(v + 12, 4)?;
            mesh.normals.push([
                n[0] as f32 / 127.5 - 1.0,
                n[1] as f32 / 127.5 - 1.0,
                n[2] as f32 / 127.5 - 1.0,
            ]);
            let mut offset = v + 16;
            if tangent {
                let t = vr.bytes(offset, 4)?;
                mesh.tangents.push([
                    t[0] as f32 / 127.5 - 1.0,
                    t[1] as f32 / 127.5 - 1.0,
                    t[2] as f32 / 127.5 - 1.0,
                    t[3] as f32 / 127.5 - 1.0,
                ]);
                offset += 4;
            }
            // D3DCOLOR: bytes B, G, R, A.
            let c = vr.bytes(offset, 4)?;
            mesh.colors.push([
                c[2] as f32 / 255.0,
                c[1] as f32 / 255.0,
                c[0] as f32 / 255.0,
                c[3] as f32 / 255.0,
            ]);
            offset += 4;
            if uv_count > 0 {
                mesh.uvs.push(vr.vector(offset)?);
                offset += 8;
            }
            if uv_count > 1 {
                mesh.uvs2.push(vr.vector(offset)?);
                offset += 8;
            }
            if skin {
                let w = vr.bytes(offset, 4)?;
                let j = vr.bytes(offset + 4, 4)?;
                if w[3] != 255
                    || j[3] != 255
                    || u16::from(w[0]) + u16::from(w[1]) + u16::from(w[2]) != 255
                {
                    return Err("NU20 unsupported skin weight encoding".into());
                }
                let mut joints = [0; 4];
                let mut weights = [0.0; 4];
                for k in 0..3 {
                    weights[k] = w[k] as f32 / 255.0;
                    if w[k] == 0 {
                        continue;
                    }
                    let bone = *palette
                        .get(j[k] as usize)
                        .ok_or("NU20 skin index outside palette")?;
                    if usize::from(bone) >= bone_count {
                        return Err("NU20 skin palette outside skeleton".into());
                    }
                    joints[k] = u16::from(bone);
                }
                mesh.joints.push(joints);
                mesh.weights.push(weights);
            }
        }
        meshes.push(mesh);
    }
    Ok(Model {
        bones,
        pois,
        poi_map,
        joint_map,
        meshes,
        textures,
        materials,
        layers,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Entirely synthetic one-bone, one-material, one-strip character. Distinct
    /// tangent, colour, UV and skin values detect a shifted 40-byte vertex layout.
    fn skinned_tangent_fixture() -> Vec<u8> {
        fn word(d: &mut [u8], at: usize, value: u32) {
            d[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        fn short(d: &mut [u8], at: usize, value: u16) {
            d[at..at + 2].copy_from_slice(&value.to_le_bytes());
        }
        fn pointer(d: &mut [u8], at: usize, target: usize) {
            word(d, at, (target as i32 - at as i32) as u32);
        }
        fn identity(d: &mut [u8], at: usize) {
            for offset in [0, 20, 40, 60] {
                word(d, at + offset, 1.0f32.to_bits());
            }
        }
        let mut d = vec![0u8; 4096];
        word(&mut d, 0, 252);
        short(&mut d, 6, 1);
        word(&mut d, 8, 120);
        for i in 0..3 {
            let v = 12 + i * 40;
            let position = [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]][i];
            for (axis, value) in position.iter().enumerate() {
                word(&mut d, v + axis * 4, value.to_bits());
            }
            d[v + 12..v + 16].copy_from_slice(&[127, 127, 255, 255]);
            d[v + 16..v + 20].copy_from_slice(&[255, 127, 127, 255]);
            d[v + 20..v + 24].copy_from_slice(&[10, 20, 30, 40]);
            word(&mut d, v + 24, (i as f32 * 0.25).to_bits());
            word(&mut d, v + 28, 0.5f32.to_bits());
            d[v + 32..v + 36].copy_from_slice(&[255, 0, 0, 255]);
            d[v + 36..v + 40].copy_from_slice(&[0, 255, 255, 255]);
        }
        short(&mut d, 132, 1);
        word(&mut d, 134, 6);
        for i in 0..3 {
            short(&mut d, 138 + i * 2, i as u16);
        }
        d[256..260].copy_from_slice(b"NU20");
        word(&mut d, 260, (-3840i32) as u32);
        word(&mut d, 264, 1);
        for (at, tag) in [(272, b"HEAD"), (288, b"CDAT"), (304, b"VBIB")] {
            d[at..at + 4].copy_from_slice(tag);
            word(&mut d, at + 4, 16);
        }
        word(&mut d, 284, 32);
        let g = 320;
        pointer(&mut d, g + 8, 1040);
        word(&mut d, g + 12, 1);
        pointer(&mut d, g + 0x10c, 1920);
        word(&mut d, g + 0x164, 1);
        pointer(&mut d, g + 0x168, 800);
        word(&mut d, g + 0x18c, 1);
        pointer(&mut d, g + 0x190, 1664);
        pointer(&mut d, g + 0x1cc, 1552);
        for at in [800, 896, 960] {
            identity(&mut d, at);
        }
        pointer(&mut d, 876, 1024);
        d[880] = 255;
        d[1024..1029].copy_from_slice(b"root\0");
        pointer(&mut d, 1040, 1056);
        short(&mut d, 1056 + 0x74, 0xffff);
        // Real files mark every absent texture slot with -1.
        for slot in [0xbc, 0xfc, 0x100, 0x104] {
            word(&mut d, 1056 + slot, 0xffff_ffff);
        }
        d[1056 + 0xc8..1056 + 0xcc].fill(255);
        word(&mut d, 1056 + 0x1f0, 0x28929);
        pointer(&mut d, 1568, 1584);
        word(&mut d, 1572, 1);
        pointer(&mut d, 1584, 1600);
        word(&mut d, 1600, 6);
        short(&mut d, 1604, 1);
        short(&mut d, 1606, 40);
        word(&mut d, 1620, 3);
        pointer(&mut d, 1664, 1696);
        pointer(&mut d, 1672, 1712);
        d[1696..1701].copy_from_slice(b"body\0");
        pointer(&mut d, 1720, 1728);
        identity(&mut d, 1728);
        pointer(&mut d, 1904, 2100);
        word(&mut d, 1924, 1);
        word(&mut d, 2072, 0x82);
        pointer(&mut d, 2076, 1600);
        word(&mut d, 2100, 1);
        pointer(&mut d, 2104, 2120);
        pointer(&mut d, 2108, 2124);
        d
    }

    #[test]
    fn poi_remapping_preserves_bone_local_offsets_and_explicit_absence() {
        let mut data = skinned_tangent_fixture();
        let g = 320;
        let mut word = |at: usize, value: u32| {
            data[at..at + 4].copy_from_slice(&value.to_le_bytes());
        };
        word(g + 0x17c, 2);
        word(g + 0x180, (2304 - (g + 0x180)) as u32);
        word(g + 0x184, 3);
        word(g + 0x188, (2464 - (g + 0x188)) as u32);
        for (record, position) in [(2304, [1.0f32, 2.0, 3.0]), (2384, [4.0, 5.0, 6.0])] {
            for offset in [0, 20, 40, 60] {
                word(record + offset, 1.0f32.to_bits());
            }
            for (axis, value) in position.into_iter().enumerate() {
                word(record + 48 + axis * 4, value.to_bits());
            }
        }
        data[2304 + 0x44] = 0;
        data[2384 + 0x44] = 255;
        data[2464..2467].copy_from_slice(&[1, 0, 255]);
        let model = parse(&data).unwrap();
        assert_eq!(model.poi_map, vec![Some(1), Some(0), None]);
        assert_eq!(model.pois.len(), 2);
        assert_eq!(model.pois[0].bone, Some(0));
        assert_eq!(&model.pois[0].local[12..15], &[1.0, 2.0, 3.0]);
        assert_eq!(model.pois[1].bone, None);
        assert_eq!(&model.pois[1].local[12..15], &[4.0, 5.0, 6.0]);
        data[2464] = 2;
        assert!(parse(&data).unwrap_err().contains("POI mapping"));
        data[2464] = 1;
        data[2304 + 0x44] = 1;
        assert!(parse(&data).unwrap_err().contains("POI 0 bone index"));
        data[2304 + 0x44] = 0;
        data[2304 + 0x45] = 1;
        assert!(
            parse(&data)
                .unwrap_err()
                .contains("POI 0 has unsupported trailing")
        );
    }

    #[test]
    fn skinned_tangent_layout_preserves_channels_and_checks_weights() {
        let mut data = skinned_tangent_fixture();
        let model = parse(&data).unwrap();
        assert_eq!(model.meshes.len(), 1);
        assert_eq!(model.materials[0].address_u, 0);
        assert_eq!(model.materials[0].address_v, 0);
        let mesh = &model.meshes[0];
        assert_eq!(
            mesh.positions,
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]
        );
        assert_eq!(mesh.indices, vec![0, 1, 2]);
        assert_eq!(mesh.rigid_bone, None);
        assert_eq!(mesh.tangents.len(), 3);
        assert_eq!(mesh.normals[0][2], 1.0);
        assert_eq!(mesh.tangents[0][0], 1.0);
        // Stored bytes 10, 20, 30, 40 are a D3DCOLOR (B, G, R, A) -> RGBA (30, 20, 10, 40).
        assert_eq!(
            mesh.colors[0],
            [30.0 / 255.0, 20.0 / 255.0, 10.0 / 255.0, 40.0 / 255.0]
        );
        assert_eq!(mesh.uvs, vec![[0.0, 0.5], [0.25, 0.5], [0.5, 0.5]]);
        assert_eq!(mesh.joints, vec![[0, 0, 0, 0]; 3]);
        assert_eq!(mesh.weights, vec![[1.0, 0.0, 0.0, 0.0]; 3]);
        data[12 + 32] = 254;
        assert!(parse(&data).unwrap_err().contains("skin weight encoding"));
        data[12 + 32] = 255;
        data[1606..1608].copy_from_slice(&36u16.to_le_bytes());
        assert!(parse(&data).unwrap_err().contains("format/stride"));
    }

    #[test]
    fn material_address_modes_preserve_both_axes_and_border() {
        let mut data = skinned_tangent_fixture();
        for u in 0u8..4 {
            for v in 0u8..4 {
                let flags = 0x3e10_2010u32 | (u32::from(u) << 8) | (u32::from(v) << 10);
                data[1056 + 0x40..1056 + 0x44].copy_from_slice(&flags.to_le_bytes());
                let model = parse(&data).unwrap();
                assert_eq!(model.materials[0].address_u, u);
                assert_eq!(model.materials[0].address_v, v);
            }
        }
    }

    #[test]
    fn material_render_state_fields_preserve_independent_alpha_and_culling() {
        let mut data = skinned_tangent_fixture();
        for mode in 0u8..16 {
            for test in 0u8..8 {
                let flags = u32::from(mode)
                    | (u32::from(mode % 4) << 12)
                    | (u32::from(test) << 20)
                    | (u32::from(17 + test * 31) << 23);
                data[1056 + 0x40..1056 + 0x44].copy_from_slice(&flags.to_le_bytes());
                let model = parse(&data).unwrap();
                let material = &model.materials[0];
                assert_eq!(material.render_flags, flags);
                assert_eq!(material.alpha_mode, mode);
                assert_eq!(material.alpha_test, test);
                assert_eq!(material.alpha_ref, 17 + test * 31);
                assert_eq!(material.cull_mode, mode % 4);
            }
        }
    }

    #[test]
    fn unskinned_shared_draw_keeps_model_space_without_invented_joints() {
        let mut data = skinned_tangent_fixture();
        let packed: Vec<u8> = (0..3)
            .flat_map(|i| data[12 + i * 40..12 + i * 40 + 32].iter().copied())
            .collect();
        data[12..256].fill(0);
        data[8..12].copy_from_slice(&96u32.to_le_bytes());
        data[12..108].copy_from_slice(&packed);
        data[108..110].copy_from_slice(&1u16.to_le_bytes());
        data[110..114].copy_from_slice(&6u32.to_le_bytes());
        data[114..120].copy_from_slice(&[0, 0, 1, 0, 2, 0]);
        data[1056 + 0x1f0..1056 + 0x1f4].copy_from_slice(&0x929u32.to_le_bytes());
        data[1606..1608].copy_from_slice(&32u16.to_le_bytes());
        data[1608..1616].fill(255);
        let model = parse(&data).unwrap();
        let mesh = &model.meshes[0];
        assert_eq!(mesh.rigid_bone, None);
        assert!(mesh.joints.is_empty());
        assert!(mesh.weights.is_empty());
        assert_eq!(mesh.positions[1], [1.0, 0.0, 0.0]);
        assert_eq!(mesh.uvs[2], [0.5, 0.5]);
        assert_eq!(mesh.indices, vec![0, 1, 2]);
        data[1608] = 0;
        let error = parse(&data).unwrap_err();
        assert!(error.contains("format=0x929"));
        assert!(error.contains("rigid_bone=None"));
        assert!(error.contains("source_mesh=0"));
    }

    #[test]
    fn rejects_foreign_and_truncated_files() {
        for length in 0..80 {
            assert!(parse(&vec![0; length]).is_err());
        }
    }
    #[test]
    fn strip_parity_includes_degenerate_vertices() {
        assert_eq!(triangle_list(&[0, 1, 2, 2, 3, 4]), vec![0, 1, 2, 3, 2, 4]);
        assert_eq!(triangle_list(&[0, 1, 2, 3]), vec![0, 1, 2, 2, 1, 3]);
    }
    #[test]
    fn metadata_pointers_cannot_reach_payload() {
        let mut b = [0u8; 32];
        b[20..24].copy_from_slice(&(-16i32).to_le_bytes());
        let r = Reader {
            data: &b,
            metadata: 16,
        };
        assert!(r.ptr(20).is_err());
        assert_eq!(r.ptr(24).unwrap(), None);
    }
}
