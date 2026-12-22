//! Mipmaps for the game's one-level DDS files. The game creates its model textures with
//! `D3DXCreateTextureFromFileInMemory` (texture creation helper 0x554a80 -> 0x5efe70), whose defaults build the
//! whole chain with a box filter, and samples them with linear mip filtering. The top level is kept bit for bit;
//! the smaller ones are box filtered and compressed again here [the block encoder is ours, not D3DX's].
use std::borrow::Cow;

type Block = [[u8; 4]; 16];

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Dxt1,
    Dxt3,
    Dxt5,
}

impl Kind {
    fn size(self) -> usize {
        if self == Kind::Dxt1 { 8 } else { 16 }
    }
}

/// The file with its full mipmap chain, or the file as it is when it already has one or is not a power-of-two
/// DXT1, DXT3 or DXT5 picture or cube.
pub fn with_mips(dds: &[u8]) -> Cow<'_, [u8]> {
    build(dds).map_or(Cow::Borrowed(dds), Cow::Owned)
}

fn build(dds: &[u8]) -> Option<Vec<u8>> {
    let word = |at: usize| Some(u32::from_le_bytes(dds.get(at..at + 4)?.try_into().ok()?));
    if dds.get(..4)? != b"DDS " || word(28)? > 1 {
        return None;
    }
    let kind = match dds.get(84..88)? {
        b"DXT1" => Kind::Dxt1,
        b"DXT3" => Kind::Dxt3,
        b"DXT5" => Kind::Dxt5,
        _ => return None,
    };
    let (height, width, caps2) = (word(12)? as usize, word(16)? as usize, word(112)?);
    if !width.is_power_of_two() || !height.is_power_of_two() || width.max(height) > 8192 || caps2 & 0x20_0000 != 0 {
        return None;
    }
    let faces = match caps2 & 0xfe00 {
        0 => 1,
        0xfe00 => 6,
        _ => return None,
    };
    let bytes = |w: usize, h: usize| w.div_ceil(4) * h.div_ceil(4) * kind.size();
    let top = bytes(width, height);
    if dds.len() != 128 + faces * top {
        return None;
    }
    let levels = width.max(height).ilog2() + 1;
    let mut out = dds[..128].to_vec();
    for (at, value) in [(8, word(8)? | 0x2_0000), (28, levels), (108, word(108)? | 0x40_0008)] {
        out[at..at + 4].copy_from_slice(&value.to_le_bytes());
    }
    for face in dds[128..].chunks_exact(top) {
        out.extend_from_slice(face);
        let (mut w, mut h, mut pixels) = (width, height, decode(face, width, height, kind));
        while w.max(h) > 1 {
            let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
            pixels = (0..nw * nh)
                .map(|i| {
                    let (x, y) = (i % nw * w / nw, i / nw * h / nh);
                    let (x1, y1) = ((x + 1).min(w - 1), (y + 1).min(h - 1));
                    let four = [y * w + x, y * w + x1, y1 * w + x, y1 * w + x1];
                    std::array::from_fn(|c| ((four.iter().map(|&p| u32::from(pixels[p][c])).sum::<u32>() + 2) / 4) as u8)
                })
                .collect();
            (w, h) = (nw, nh);
            for by in 0..h.div_ceil(4) {
                for bx in 0..w.div_ceil(4) {
                    let block = std::array::from_fn(|i| pixels[(by * 4 + i / 4).min(h - 1) * w + (bx * 4 + i % 4).min(w - 1)]);
                    encode(&block, kind, &mut out);
                }
            }
        }
    }
    Some(out)
}

fn decode(data: &[u8], w: usize, h: usize, kind: Kind) -> Vec<[u8; 4]> {
    let mut out = vec![[0; 4]; w * h];
    let across = w.div_ceil(4);
    for (n, bytes) in data.chunks_exact(kind.size()).enumerate() {
        let block = decode_block(bytes, kind);
        for (i, texel) in block.iter().enumerate() {
            let (x, y) = (n % across * 4 + i % 4, n / across * 4 + i / 4);
            if x < w && y < h {
                out[y * w + x] = *texel;
            }
        }
    }
    out
}

fn from565(c: u16) -> [i32; 3] {
    let (r, g, b) = (i32::from(c >> 11), i32::from(c >> 5 & 63), i32::from(c & 31));
    [r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2]
}

fn to565(c: [f32; 3]) -> u16 {
    let q = |v: f32, top: f32| (v.clamp(0.0, 255.0) * top / 255.0).round() as u16;
    q(c[0], 31.0) << 11 | q(c[1], 63.0) << 5 | q(c[2], 31.0)
}

/// The four colours of a block; `None` is the transparent one of DXT1's three-colour mode.
fn palette(a: u16, b: u16, three: bool) -> [Option<[i32; 3]>; 4] {
    let (p, q) = (from565(a), from565(b));
    let mix = |x: i32, y: i32, d: i32| Some(std::array::from_fn(|i| (p[i] * x + q[i] * y) / d));
    if three { [Some(p), Some(q), mix(1, 1, 2), None] } else { [Some(p), Some(q), mix(2, 1, 3), mix(1, 2, 3)] }
}

fn alphas(a: u8, b: u8) -> [i32; 8] {
    let (x, y) = (i32::from(a), i32::from(b));
    std::array::from_fn(|i| match (i as i32, a > b) {
        (0, _) => x,
        (1, _) => y,
        (i, true) => ((8 - i) * x + (i - 1) * y) / 7,
        (6, false) => 0,
        (7, false) => 255,
        (i, false) => ((6 - i) * x + (i - 1) * y) / 5,
    })
}

fn decode_block(bytes: &[u8], kind: Kind) -> Block {
    let color = &bytes[kind.size() - 8..];
    let (a, b) = (u16::from_le_bytes([color[0], color[1]]), u16::from_le_bytes([color[2], color[3]]));
    let colors = palette(a, b, kind == Kind::Dxt1 && a <= b);
    let bits = u32::from_le_bytes(color[4..8].try_into().unwrap());
    let low = u64::from_le_bytes(bytes[..8].try_into().unwrap());
    let ramp = alphas(bytes[0], bytes[1]);
    std::array::from_fn(|i| {
        let c = colors[(bits >> (2 * i) & 3) as usize];
        let alpha = match kind {
            Kind::Dxt1 => if c.is_some() { 255 } else { 0 },
            Kind::Dxt3 => (low >> (4 * i) & 15) as i32 * 17,
            Kind::Dxt5 => ramp[(low >> (16 + 3 * i) & 7) as usize],
        };
        let c = c.unwrap_or([0; 3]);
        [c[0] as u8, c[1] as u8, c[2] as u8, alpha as u8]
    })
}

fn encode(block: &Block, kind: Kind, out: &mut Vec<u8>) {
    match kind {
        Kind::Dxt1 => {}
        Kind::Dxt3 => {
            let bits = block.iter().enumerate().fold(0u64, |s, (i, t)| s | ((u64::from(t[3]) + 8) / 17) << (4 * i));
            out.extend(bits.to_le_bytes());
        }
        Kind::Dxt5 => {
            let (high, low) = block.iter().fold((0, 255), |(h, l), t| (t[3].max(h), t[3].min(l)));
            let ramp = alphas(high, low);
            let mut bits = u64::from(high) | u64::from(low) << 8;
            if high > low {
                for (i, t) in block.iter().enumerate() {
                    let best = (0..8).min_by_key(|&k| (ramp[k] - i32::from(t[3])).abs()).unwrap();
                    bits |= (best as u64) << (16 + 3 * i);
                }
            }
            out.extend(bits.to_le_bytes());
        }
    }
    let solid = |t: &[u8; 4]| kind != Kind::Dxt1 || t[3] >= 128;
    let texels: Vec<[f32; 3]> = block.iter().filter(|t| solid(t)).map(|t| [f32::from(t[0]), f32::from(t[1]), f32::from(t[2])]).collect();
    let three = texels.len() < 16;
    let (from, to) = ends(&texels);
    let (mut a, mut b) = (to565(from), to565(to));
    // The order of the two colours is what selects DXT1's mode.
    if (a < b) != three {
        std::mem::swap(&mut a, &mut b);
    }
    let colors = palette(a, b, kind == Kind::Dxt1 && a <= b);
    let mut bits = 0u32;
    for (i, t) in block.iter().enumerate() {
        let best = if solid(t) {
            let far = |c: [i32; 3]| (0..3).map(|k| (c[k] - i32::from(t[k])).pow(2)).sum::<i32>();
            (0..4).min_by_key(|&k| colors[k].map_or(i32::MAX, far)).unwrap()
        } else {
            3
        };
        bits |= (best as u32) << (2 * i);
    }
    out.extend(a.to_le_bytes());
    out.extend(b.to_le_bytes());
    out.extend(bits.to_le_bytes());
}

/// The two ends of the texels along their main direction.
fn ends(texels: &[[f32; 3]]) -> ([f32; 3], [f32; 3]) {
    if texels.is_empty() {
        return ([0.0; 3], [0.0; 3]);
    }
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mean: [f32; 3] = std::array::from_fn(|i| texels.iter().map(|t| t[i]).sum::<f32>() / texels.len() as f32);
    let off = |t: &[f32; 3]| -> [f32; 3] { std::array::from_fn(|i| t[i] - mean[i]) };
    // Power iteration, from the texel farthest from the mean.
    let mut axis = texels.iter().map(off).max_by(|a, b| dot(*a, *a).total_cmp(&dot(*b, *b))).unwrap();
    for _ in 0..4 {
        let next = texels.iter().map(off).fold([0.0; 3], |s: [f32; 3], t| {
            let d = dot(t, axis);
            std::array::from_fn(|i| s[i] + t[i] * d)
        });
        let length = dot(next, next).sqrt();
        if length < 1e-3 {
            return (mean, mean);
        }
        axis = next.map(|v| v / length);
    }
    let (low, high) = texels.iter().map(|t| dot(off(t), axis)).fold((f32::MAX, f32::MIN), |(l, h), d| (l.min(d), h.max(d)));
    let at = |d: f32| std::array::from_fn(|i| mean[i] + axis[i] * d);
    (at(high), at(low))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn file(code: &[u8; 4], w: u32, h: u32, caps2: u32, data: Vec<u8>) -> Vec<u8> {
        let mut f = vec![0; 128];
        f[..4].copy_from_slice(b"DDS ");
        for (at, v) in [(4, 124), (12, h), (16, w), (112, caps2)] {
            f[at..at + 4].copy_from_slice(&u32::to_le_bytes(v));
        }
        f[84..88].copy_from_slice(code);
        f.extend(data);
        f
    }

    fn picture(kind: Kind, n: usize, texel: impl Fn(usize, usize) -> [u8; 4]) -> Vec<u8> {
        let mut out = Vec::new();
        for b in 0..n / 4 * (n / 4) {
            let (bx, by) = (b % (n / 4) * 4, b / (n / 4) * 4);
            encode(&std::array::from_fn(|i| texel(bx + i % 4, by + i / 4)), kind, &mut out);
        }
        out
    }

    #[test]
    fn keeps_the_top_level_and_adds_the_whole_chain() {
        for (code, kind) in [(b"DXT1", Kind::Dxt1), (b"DXT3", Kind::Dxt3), (b"DXT5", Kind::Dxt5)] {
            let top = picture(kind, 16, |x, _| [if x < 8 { 255 } else { 0 }, 0, 0, 255]);
            let source = file(code, 16, 16, 0, top.clone());
            let out = with_mips(&source);
            // 16, 8, 4, 2, 1: 16 + 4 + 1 + 1 + 1 blocks.
            assert_eq!(out.len(), 128 + 23 * kind.size());
            assert_eq!((out[28], &out[128..128 + top.len()]), (5, &top[..]));
            let small = decode_block(&out[128 + 20 * kind.size()..][..kind.size()], kind);
            assert_eq!((small[0], small[3]), ([255, 0, 0, 255], [0, 0, 0, 255]));
            let last = decode_block(&out[out.len() - kind.size()..], kind)[0];
            assert!((i32::from(last[0]) - 128).abs() <= 8 && last[3] == 255, "{last:?}");
            // A file that has its chain is left alone.
            assert!(matches!(with_mips(&out), Cow::Borrowed(_)));
        }
    }

    #[test]
    fn blocks_survive_coding() {
        let ramp: Block = std::array::from_fn(|i| [(i * 17) as u8, (255 - i * 17) as u8, 128, (i * 17) as u8]);
        for kind in [Kind::Dxt3, Kind::Dxt5] {
            let mut bytes = Vec::new();
            encode(&ramp, kind, &mut bytes);
            for (a, b) in decode_block(&bytes, kind).iter().zip(&ramp) {
                assert!((0..4).all(|c| (i32::from(a[c]) - i32::from(b[c])).abs() <= 48), "{a:?} {b:?}");
            }
        }
        let mut holes = ramp.map(|t| [t[0], t[1], t[2], 255]);
        holes[5][3] = 0;
        let mut bytes = Vec::new();
        encode(&holes, Kind::Dxt1, &mut bytes);
        let alpha = decode_block(&bytes, Kind::Dxt1).map(|t| t[3]);
        assert!(alpha.iter().enumerate().all(|(i, &a)| a == if i == 5 { 0 } else { 255 }));
    }

    #[test]
    fn cubes_go_face_by_face_and_other_files_are_untouched() {
        let data: Vec<u8> = (0..6u8).flat_map(|f| picture(Kind::Dxt1, 4, move |_, _| [f * 40, 0, 0, 255])).collect();
        let source = file(b"DXT1", 4, 4, 0xfe00, data.clone());
        let out = with_mips(&source);
        assert_eq!(out.len(), 128 + 6 * 3 * 8);
        for f in 0..6 {
            assert_eq!(out[128 + f * 24..][..8], data[f * 8..][..8]);
            assert_eq!(decode_block(&out[128 + f * 24 + 16..][..8], Kind::Dxt1)[0], decode_block(&data[f * 8..][..8], Kind::Dxt1)[0]);
        }
        for odd in [file(b"DXT1", 12, 12, 0, vec![0; 72]), file(b"DXT1", 4, 4, 0, vec![0; 7]), vec![1, 2, 3]] {
            assert!(matches!(with_mips(&odd), Cow::Borrowed(_)));
        }
    }
}
