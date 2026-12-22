//! Named "special" objects in NU20 v1 level scenes (GSC), e.g. vehicle wheels and lights.
//! Layout from the private scene-objects specification: display block D = g+0x10c,
//! command table D+8 (16-byte records), object entries `{n, rel material[n], rel
//! command[n]}`, special records of 0xd0 bytes at D+0x70 (count D+0x6c), name at +0xb4.
//! Vertex layout follows the native declaration builder (material +0x1f0 bits).
//! Geometry is object-local; callers supply the placement (e.g. a wheel matrix).
use super::{Material, Mesh, Reader, Texture, parse_materials, payload_spans, triangle_list};

#[derive(Debug, Clone)]
pub struct SceneObject {
    pub name: String,
    pub special_index: usize,
    pub bbox_min: [f32; 3],
    pub bbox_max: [f32; 3],
    /// Placement matrix stored with the record (row-vector order). Wheels and lights
    /// are drawn with the vehicle's matrices instead; retained for inspection.
    pub placement: [f32; 16],
    pub meshes: Vec<Mesh>,
    /// Only the materials and textures this object uses, re-indexed.
    pub materials: Vec<Material>,
    pub textures: Vec<Texture>,
    /// FACEON billboards (display command 0x8f), one group per command.
    pub faceons: Vec<FaceOnGroup>,
    /// Display commands that are neither GEOMCALL nor FACEON.
    pub unsupported: Vec<String>,
}

/// One FACEON command: camera-facing quads drawn with one material (vehicle-dress.md, FACEON).
#[derive(Debug, Clone)]
pub struct FaceOnGroup {
    pub material_index: usize,
    pub quads: Vec<FaceOn>,
}

/// Six vertices sharing a centre and colour; each corner has a UV and a +/- half-size offset
/// that the vertex shader expands in the camera plane.
#[derive(Debug, Clone)]
pub struct FaceOn {
    pub centre: [f32; 3],
    /// Linear RGBA from the D3DCOLOR.
    pub color: [f32; 4],
    pub corners: [([f32; 2], [f32; 2]); 6],
}

#[derive(Debug, Clone, Copy)]
enum Kind {
    F3,
    P4,
    C4,
    F2,
    Uv(usize, bool),
}

/// Stream-0 elements and stride as the native builder lays them out.
fn layout(format: u32) -> (Vec<(&'static str, usize, Kind)>, usize) {
    let mut out = vec![("position", Kind::F3, 12)];
    let mut tri = |name, packed: u32, float: u32| {
        if format & packed != 0 {
            out.push((name, Kind::P4, 4));
        } else if format & float != 0 {
            out.push((name, Kind::F3, 12));
        }
    };
    tri("normal", 0x8 | 0x88_0000, 0x4);
    tri("tangent", 0x20 | 0x100_0000, 0x10);
    tri("binormal", 0x80 | 0x200_0000, 0x40);
    if format & 0x100 != 0 {
        out.push(("color0", Kind::C4, 4));
    }
    if format & 0x600 != 0 {
        out.push(("color1", Kind::C4, 4));
    }
    let uvs = ((format >> 11) & 7) as usize;
    if uvs > 0 {
        let half = format & 0x800_0000 != 0;
        out.push(("uv", Kind::Uv(uvs, half), if half { 4 } else { 8 } * uvs));
    }
    if format & 0x8000 != 0 {
        out.push(("blendweight", Kind::P4, 4));
    } else if format & 0x4000 != 0 {
        out.push(("blendweight", Kind::F2, 8));
    }
    if format & 0x2_0000 != 0 {
        out.push(("blendindices", Kind::P4, 4));
    } else if format & 0x1_0000 != 0 {
        out.push(("blendindices", Kind::F3, 12));
    }
    if format & 0x400_0000 != 0 {
        out.push(("texcoord6", Kind::P4, 4));
        out.push(("texcoord7", Kind::C4, 4));
    }
    let mut offset = 0;
    let elements = out
        .into_iter()
        .map(|(name, kind, size)| {
            let at = offset;
            offset += size;
            (name, at, kind)
        })
        .collect();
    (elements, offset)
}

fn half(bits: u16) -> f32 {
    let sign = if bits & 0x8000 != 0 { -1.0 } else { 1.0 };
    let exponent = i32::from((bits >> 10) & 0x1f);
    let mantissa = f32::from(bits & 0x3ff);
    sign * match exponent {
        0 => mantissa * 2f32.powi(-24),
        31 => f32::INFINITY,
        e => (1.0 + mantissa / 1024.0) * 2f32.powi(e - 15),
    }
}

/// Names of every special record, in table order (unnamed records are skipped).
pub fn names(data: &[u8]) -> Result<Vec<String>, String> {
    let (r, _, d) = open(data)?;
    let mut out = Vec::new();
    for i in 0..special_count(&r, d)? {
        if let Some(name) = special_name(&r, d, i)? {
            out.push(name);
        }
    }
    Ok(out)
}

pub(super) fn open(data: &[u8]) -> Result<(Reader<'_>, usize, usize), String> {
    let mut r = Reader { data, metadata: 0 };
    let p = (r.u32(0)? as usize).checked_add(4).ok_or("NU20 offset overflow")?;
    if r.bytes(p, 4)? != b"NU20" || r.u32(p + 8)? != 1 {
        return Err("Not a payload-first NU20 v1 scene".into());
    }
    let extent = r.i32(p + 4)?;
    if extent >= 0 || p as i64 - i64::from(extent) != data.len() as i64 {
        return Err("NU20 scene metadata extent mismatch".into());
    }
    r.metadata = p;
    let g = p + 32 + r.u32(p + 28)? as usize;
    let d = r.required_ptr(g + 0x10c)?;
    Ok((r, g, d))
}

pub(super) fn special_count(r: &Reader<'_>, d: usize) -> Result<usize, String> {
    let count = r.u32(d + 0x6c)? as usize;
    if count > 200_000 {
        return Err("NU20 scene special count implausible".into());
    }
    Ok(count)
}

pub(super) fn special_name(r: &Reader<'_>, d: usize, i: usize) -> Result<Option<String>, String> {
    let table = r.required_ptr(d + 0x70)?;
    let at = table + i * 0xd0;
    r.table(at, 1, 0xd0)?;
    r.ptr(at + 0xb4)?.map(|n| r.string(n)).transpose()
}

/// Find the first special whose name matches case-insensitively (native rule) and
/// decode its LOD-0 geometry, materials and textures.
pub fn object(data: &[u8], name: &str) -> Result<Option<SceneObject>, String> {
    let (r, g, d) = open(data)?;
    let mut found = None;
    for i in 0..special_count(&r, d)? {
        if special_name(&r, d, i)?.is_some_and(|n| n.eq_ignore_ascii_case(name)) {
            found = Some(i);
            break;
        }
    }
    let Some(index) = found else { return Ok(None) };
    let record = r.required_ptr(d + 0x70)? + index * 0xd0;
    let (spans, buffers) = payload_spans(&r, data, r.metadata)?;
    let all_materials = parse_materials(&r, g, spans.len())?;
    let command_count = r.u32(d + 4)? as usize;
    let commands = r.required_ptr(d + 8)?;
    r.table(commands, command_count, 16)?;
    let mut object = SceneObject {
        name: special_name(&r, d, index)?.unwrap_or_default(),
        special_index: index,
        bbox_min: r.vector(record + 0x80)?,
        bbox_max: r.vector(record + 0x90)?,
        placement: r.vector(record)?,
        meshes: Vec::new(),
        materials: Vec::new(),
        textures: Vec::new(),
        faceons: Vec::new(),
        unsupported: Vec::new(),
    };
    let Some(entry) = r.ptr(record + 0xb0)? else {
        return Ok(Some(object));
    };
    let slots = r.u32(entry)? as usize;
    if slots > 4096 {
        return Err("NU20 scene object entry count implausible".into());
    }
    let (mats, cmds) = if slots > 0 {
        (r.required_ptr(entry + 4)?, r.required_ptr(entry + 8)?)
    } else {
        (0, 0)
    };
    let mut material_map = std::collections::BTreeMap::new();
    let mut texture_map = std::collections::BTreeMap::new();
    for slot in 0..slots {
        let material = r.i32(mats + slot * 4)?;
        let command = r.u32(cmds + slot * 4)? as usize;
        if command >= command_count || material < 0 || material as usize >= all_materials.len() {
            return Err("NU20 scene object references outside its tables".into());
        }
        let at = commands + command * 16;
        let kind = r.bytes(at, 1)?[0];
        if kind != 0x82 && kind != 0x8f {
            object.unsupported.push(format!("slot {slot}: display command {kind:#x}"));
            continue;
        }
        let local_material = *material_map.entry(material as usize).or_insert_with(|| {
            let mut m = all_materials[material as usize].clone();
            if let Some(t) = m.base_texture {
                let next = texture_map.len();
                m.base_texture = Some(*texture_map.entry(t).or_insert(next));
            }
            object.materials.push(m);
            object.materials.len() - 1
        });
        let format = object.materials[local_material].vertex_format;
        if kind == 0x8f {
            let quads = faceons(&r, &buffers, r.required_ptr(at + 4)?, format)?;
            object.faceons.push(FaceOnGroup { material_index: local_material, quads });
            continue;
        }
        object
            .meshes
            .push(mesh(&r, &buffers, r.required_ptr(at + 4)?, format, local_material, slot)?);
    }
    let mut ordered: Vec<_> = texture_map.into_iter().collect();
    ordered.sort_by_key(|(_, local)| *local);
    object.textures = ordered.into_iter().map(|(t, _)| spans[t].materialize(data)).collect();
    Ok(Some(object))
}

/// FACEON record {u32 0, u32 count, u32 vertex buffer, u32 first vertex}: a non-indexed list of
/// 6 vertices per quad, stride 32 (position, D3DCOLOR, UV, then the corner offset that format
/// bit 0x200000 adds).
fn faceons(r: &Reader<'_>, buffers: &[Vec<&[u8]>; 2], q: usize, format: u32) -> Result<Vec<FaceOn>, String> {
    r.table(q, 1, 16)?;
    let count = r.u32(q + 4)? as usize;
    let vb = r.u32(q + 8)? as usize;
    let first = r.u32(q + 12)? as usize;
    let (elements, base) = layout(format & !0x20_0000);
    if format & 0x20_0000 == 0 || base != 24 || elements.iter().map(|e| e.0).collect::<Vec<_>>() != ["position", "color0", "uv"] {
        return Err(format!("NU20 FACEON format {format:#x} is not position/colour/uv + offset"));
    }
    if count > 4096 {
        return Err("NU20 FACEON count implausible".into());
    }
    let stride = 32;
    let bytes = buffers[0]
        .get(vb)
        .and_then(|b| b.get(first * stride..(first + 6 * count) * stride))
        .ok_or("NU20 FACEON vertices outside buffer")?;
    let vr = Reader { data: bytes, metadata: 0 };
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let at = |k: usize| (6 * i + k) * stride;
        let centre = vr.vector(at(0))?;
        let c = vr.bytes(at(0) + 12, 4)?;
        let mut corners = [([0.0; 2], [0.0; 2]); 6];
        for (k, corner) in corners.iter_mut().enumerate() {
            if vr.vector::<3>(at(k))? != centre || vr.bytes(at(k) + 12, 4)? != c {
                return Err("NU20 FACEON vertices of one quad disagree on centre or colour".into());
            }
            *corner = (vr.vector(at(k) + 16)?, vr.vector(at(k) + 24)?);
        }
        out.push(FaceOn { centre, color: [2, 1, 0, 3].map(|k| f32::from(c[k]) / 255.0), corners });
    }
    Ok(out)
}

fn mesh(
    r: &Reader<'_>,
    buffers: &[Vec<&[u8]>; 2],
    q: usize,
    format: u32,
    material: usize,
    slot: usize,
) -> Result<Mesh, String> {
    r.table(q, 1, 40)?;
    if r.u32(q)? != 6 {
        return Err("NU20 scene mesh is not a triangle strip".into());
    }
    let triangles = r.u16(q + 4)? as usize;
    let stride = r.u16(q + 6)? as usize;
    let first_vertex = r.u32(q + 16)? as usize;
    let vertex_count = r.u32(q + 20)? as usize;
    let first_index = r.u32(q + 24)? as usize;
    let ib = r.u32(q + 28)? as usize;
    let vb = r.u32(q + 36)? as usize;
    let (elements, expected) = layout(format);
    if stride != expected {
        return Err(format!("NU20 scene mesh stride {stride} != native layout {expected} for {format:#x}"));
    }
    if elements.iter().any(|(n, _, _)| n.starts_with("blend")) {
        return Err(format!("NU20 skinned format {format:#x} in a scene object is unsupported"));
    }
    if vertex_count > 65536 {
        return Err("NU20 scene mesh vertex count exceeds 16-bit domain".into());
    }
    let vertices = buffers[0]
        .get(vb)
        .and_then(|b| b.get(first_vertex * stride..(first_vertex + vertex_count) * stride))
        .ok_or("NU20 scene vertex range outside buffer")?;
    let strip_bytes = buffers[1]
        .get(ib)
        .and_then(|b| b.get(first_index * 2..(first_index + triangles + 2) * 2))
        .ok_or("NU20 scene strip outside buffer")?;
    let strip: Vec<u16> = strip_bytes.chunks_exact(2).map(|v| u16::from_le_bytes([v[0], v[1]])).collect();
    if strip.iter().any(|v| usize::from(*v) >= vertex_count) {
        return Err("NU20 scene index outside vertex range".into());
    }
    let mut out = Mesh {
        positions: Vec::with_capacity(vertex_count),
        normals: Vec::new(),
        uvs: Vec::new(),
        uvs2: Vec::new(),
        colors: Vec::new(),
        tangents: Vec::new(),
        indices: triangle_list(&strip),
        joints: Vec::new(),
        weights: Vec::new(),
        material_index: Some(material),
        rigid_bone: None,
        layer_index: 0,
        source_mesh: slot,
    };
    let vr = Reader { data: vertices, metadata: 0 };
    for i in 0..vertex_count {
        let v = i * stride;
        for (name, at, kind) in &elements {
            let at = v + at;
            match (*name, *kind) {
                ("position", Kind::F3) => out.positions.push(vr.vector(at)?),
                ("normal", Kind::P4) => {
                    let n = vr.bytes(at, 4)?;
                    out.normals.push([0, 1, 2].map(|k| f32::from(n[k]) / 127.5 - 1.0));
                }
                ("normal", Kind::F3) => out.normals.push(vr.vector(at)?),
                ("tangent", Kind::P4) => {
                    let t = vr.bytes(at, 4)?;
                    out.tangents.push([0, 1, 2, 3].map(|k| f32::from(t[k]) / 127.5 - 1.0));
                }
                ("color0", Kind::C4) => {
                    let c = vr.bytes(at, 4)?;
                    // D3DCOLOR: bytes B, G, R, A.
                    out.colors.push([2, 1, 0, 3].map(|k| f32::from(c[k]) / 255.0));
                }
                ("uv", Kind::Uv(count, is_half)) => {
                    let read = |k: usize| -> Result<[f32; 2], String> {
                        if is_half {
                            Ok([half(vr.u16(at + 4 * k)?), half(vr.u16(at + 4 * k + 2)?)])
                        } else {
                            vr.vector(at + 8 * k)
                        }
                    };
                    out.uvs.push(read(0)?);
                    if count > 1 {
                        out.uvs2.push(read(1)?);
                    }
                }
                _ => {} // binormal, colour1, texcoord6/7: kept raw by the private extractor only.
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_layout_sizes_for_measured_wheel_and_light_formats() {
        assert_eq!(layout(0x929).1, 32);
        assert_eq!(layout(0x909).1, 28);
        assert_eq!(layout(0x901).1, 24); // no normal bits: position, colour, one UV
        assert_eq!(layout(0x28909).1, 36);
        assert_eq!(layout(0x1109).1, 36);
        assert_eq!(half(0x3c00), 1.0);
        assert_eq!(half(0xc000), -2.0);
    }
}
