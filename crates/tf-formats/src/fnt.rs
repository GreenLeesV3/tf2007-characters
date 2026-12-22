//! `.fnt` bitmap fonts (e.g. `gui\fonts\newtransformerfont_pc.fnt`; research notes hud-font-popups.md
//! 1.2): a relocatable image. `+0x00` = file offset of the relocation table (`i32 n`, then `n` entries
//! `e`; entry k at `at = R + 4 + 4k` names the slot `at + e`, which holds a self-relative pointer).
//! `+0x04` -> the font object G, `+0x08` -> an embedded DDS (the atlas). G: glyph count `+0x0c`, char
//! map count `+0x10`, cell height `+0x14`, base `+0x18`, space advance `+0x1c`, tracking `+0x24`,
//! glyph table `+0x34` (12-byte `x, y, w` texel records; height = the cell height), char map `+0x38`
//! (`u16 codepoint, u16 glyph`, sorted, `FFFF` padded).
use anyhow::{Context, Result, bail, ensure};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq)]
pub struct Font {
    pub height: f32,
    pub base: f32,
    pub space: f32,
    pub tracking: f32,
    /// Glyph records (x, y, w) in atlas texels.
    pub glyphs: Vec<[f32; 3]>,
    /// Codepoint -> glyph index.
    pub map: BTreeMap<u16, u16>,
    /// Byte range of the embedded DDS atlas.
    pub atlas: std::ops::Range<usize>,
}

fn u32_at(b: &[u8], o: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(b.get(o..o + 4).context("fnt: read past the end")?.try_into()?))
}

fn f32_at(b: &[u8], o: usize) -> Result<f32> {
    Ok(f32::from_bits(u32_at(b, o)?))
}

pub fn parse(b: &[u8]) -> Result<Font> {
    let r = u32_at(b, 0)? as usize;
    let n = u32_at(b, r)? as i32;
    ensure!((0..4096).contains(&n), "fnt: relocation count {n}");
    // Slot -> target (file offsets) for every relocated pointer.
    let mut targets = BTreeMap::new();
    for k in 0..n as usize {
        let at = r + 4 + 4 * k;
        let e = u32_at(b, at)? as i32;
        let slot = (at as i64 + i64::from(e)) as usize;
        let v = u32_at(b, slot)? as i32;
        if v != 0 {
            targets.insert(slot, (slot as i64 + i64::from(v)) as usize);
        }
    }
    let ptr = |slot: usize| targets.get(&slot).copied().with_context(|| format!("fnt: no relocated pointer at {slot:#x}"));
    let g = ptr(4)?;
    let dds = ptr(8)?;
    ensure!(b.get(dds..dds + 4) == Some(b"DDS ".as_slice()), "fnt: no embedded DDS at {dds:#x}");
    let count = u32_at(b, g + 0x0c)? as usize;
    let map_count = u32_at(b, g + 0x10)? as usize;
    ensure!(count < 4096 && map_count < 65536, "fnt: counts {count} / {map_count}");
    let table = ptr(g + 0x34)?;
    let map_at = ptr(g + 0x38)?;
    let mut glyphs = Vec::with_capacity(count);
    for i in 0..count {
        let o = table + 12 * i;
        glyphs.push([f32_at(b, o)?, f32_at(b, o + 4)?, f32_at(b, o + 8)?]);
    }
    let mut map = BTreeMap::new();
    for i in 0..map_count {
        let o = map_at + 4 * i;
        let cp = u16::from_le_bytes(b.get(o..o + 2).context("fnt map")?.try_into()?);
        let gi = u16::from_le_bytes(b.get(o + 2..o + 4).context("fnt map")?.try_into()?);
        if cp == 0xffff {
            break;
        }
        if usize::from(gi) >= count {
            bail!("fnt: char {cp:#x} maps to glyph {gi} of {count}");
        }
        map.insert(cp, gi);
    }
    // The atlas runs up to the relocation table (the image's last block).
    let end = if r > dds { r } else { b.len() };
    Ok(Font { height: f32_at(b, g + 0x14)?, base: f32_at(b, g + 0x18)?, space: f32_at(b, g + 0x1c)?, tracking: f32_at(b, g + 0x24)?, glyphs, map, atlas: dds..end })
}

/// One laid-out glyph quad in virtual pixels (x0, top, width, height) and its atlas rect (texels).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quad {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
    pub rect: [f32; 4],
}

impl Font {
    /// Glyph index of a codepoint (0x5f4270: a miss tries U+25A1 then '?').
    pub fn glyph(&self, c: char) -> Option<u16> {
        let cp = u32::from(c);
        let cp = if cp == 0xac { 0x20 } else { cp };
        let find = |cp: u32| u16::try_from(cp).ok().and_then(|cp| self.map.get(&cp).copied());
        find(cp).or_else(|| find(0x25a1)).or_else(|| find(u32::from('?')))
    }

    /// GUI text layout (0x602800 with F = 3, tracking 2.0 [GUI loader], tabular digits): style size
    /// W, H; returns the quads for a single line starting at `x` and vertically centred on `y`, and
    /// the measured width (tracking after every glyph). Quad width = w W / 16, advance (w + 2) W / 16,
    /// height = cell H / 32 x 480 / 224.
    pub fn layout(&self, text: &str, x: f32, y: f32, size: [f32; 2], tracking: f32) -> (Vec<Quad>, f32) {
        let sx = size[0] / 16.0;
        let h = self.height * size[1] / 32.0 * (480.0 / 224.0);
        let zero = self.glyph('0').and_then(|g| self.glyphs.get(usize::from(g))).map_or(0.0, |g| g[2]);
        let mut pen = x;
        let mut quads = Vec::new();
        for c in text.chars() {
            let Some(gi) = self.glyph(c) else { continue };
            let [gx, gy, gw] = self.glyphs[usize::from(gi)];
            let digit = c.is_ascii_digit();
            let advance = if gi == 0x20 { self.space } else if digit { zero } else { gw };
            if gi != 0x20 {
                let x0 = if digit { pen + (zero - gw) * sx } else { pen };
                quads.push(Quad { x: x0, y: y - h / 2.0, w: gw * sx, h, rect: [gx, gy, gx + gw, gy + self.height] });
            }
            pen += (advance + tracking) * sx;
        }
        (quads, pen - x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tiny synthetic font: G at 0x10, glyphs at 0x60, map at 0x88, DDS at 0xa0, relocs at 0xb0.
    fn synthetic() -> Vec<u8> {
        let mut b = vec![0u8; 0xd0];
        let put = |b: &mut Vec<u8>, o: usize, v: u32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put(&mut b, 0, 0xb0);
        // Self-relative pointers.
        put(&mut b, 4, (0x10i32 - 4) as u32);
        put(&mut b, 8, (0xa0i32 - 8) as u32);
        let g = 0x10;
        put(&mut b, g + 0x0c, 3);
        put(&mut b, g + 0x10, 3);
        put(&mut b, g + 0x14, 36f32.to_bits());
        put(&mut b, g + 0x18, 36f32.to_bits());
        put(&mut b, g + 0x1c, 9f32.to_bits());
        put(&mut b, g + 0x34, (0x60i32 - (g as i32 + 0x34)) as u32);
        put(&mut b, g + 0x38, (0x88i32 - (g as i32 + 0x38)) as u32);
        for (i, r) in [[0.0f32, 0.0, 0.0], [240.0, 72.0, 16.0], [331.0, 72.0, 16.0]].iter().enumerate() {
            for (k, v) in r.iter().enumerate() {
                put(&mut b, 0x60 + 12 * i + 4 * k, v.to_bits());
            }
        }
        // '0' -> 1, '4' -> 2, terminator.
        b[0x88..0x8c].copy_from_slice(&[0x30, 0, 1, 0]);
        b[0x8c..0x90].copy_from_slice(&[0x34, 0, 2, 0]);
        b[0x90..0x94].copy_from_slice(&[0xff, 0xff, 0xff, 0xff]);
        b[0xa0..0xa4].copy_from_slice(b"DDS ");
        // Relocations: 4 slots (root, dds, glyph table, char map), entries relative to their position.
        put(&mut b, 0xb0, 4);
        for (k, slot) in [4usize, 8, g + 0x34, g + 0x38].iter().enumerate() {
            let at = 0xb0 + 4 + 4 * k;
            put(&mut b, at, (*slot as i32 - at as i32) as u32);
        }
        b
    }

    #[test]
    fn parse_and_layout() {
        let f = parse(&synthetic()).unwrap();
        assert_eq!((f.height, f.space, f.glyphs.len(), f.map.len()), (36.0, 9.0, 3, 2));
        assert_eq!(f.glyph('4'), Some(2));
        assert_eq!(f.atlas, 0xa0..0xb0);
        // "40" at SPEEDOWHITE (9,7), tracking 2: tabular digits 18 x 0.5625 = 10.125 each.
        let (q, width) = f.layout("40", 0.0, 100.0, [9.0, 7.0], 2.0);
        assert_eq!(q.len(), 2);
        assert!((width - 20.25).abs() < 1e-4, "{width}");
        assert!((q[0].w - 9.0).abs() < 1e-4 && (q[1].x - 10.125).abs() < 1e-4, "{q:?}");
        assert!((q[0].h - 16.875).abs() < 1e-3 && (q[0].y - (100.0 - 16.875 / 2.0)).abs() < 1e-3);
        assert_eq!(q[1].rect, [240.0, 72.0, 256.0, 108.0]);
    }
}
