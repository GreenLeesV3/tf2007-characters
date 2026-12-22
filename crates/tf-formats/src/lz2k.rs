//! Independent implementation from the documented LH5-style LZ2K bitstream.
//! Format reference: OpenSagaDev/nudat (MIT); see docs/FORMATS.md.
use anyhow::{Context, Result, bail, ensure};

struct Bits<'a> {
    bytes: &'a [u8],
    bit: usize,
}
impl Bits<'_> {
    fn read(&mut self, count: usize) -> Result<usize> {
        ensure!(
            count <= 16 && self.bit + count <= self.bytes.len() * 8,
            "Truncated LZ2K bits"
        );
        let mut value = 0;
        for _ in 0..count {
            value =
                (value << 1) | usize::from((self.bytes[self.bit / 8] >> (7 - self.bit % 8)) & 1);
            self.bit += 1;
        }
        Ok(value)
    }
}

struct Tree {
    constant: Option<usize>,
    counts: [usize; 17],
    first_code: [usize; 17],
    first_symbol: [usize; 17],
    symbols: Vec<usize>,
}
impl Tree {
    fn constant(symbol: usize, max: usize) -> Result<Self> {
        ensure!(symbol < max, "Constant Huffman symbol outside alphabet");
        Ok(Self {
            constant: Some(symbol),
            counts: [0; 17],
            first_code: [0; 17],
            first_symbol: [0; 17],
            symbols: Vec::new(),
        })
    }
    fn new(lengths: &[usize]) -> Result<Self> {
        let mut tree = Self {
            constant: None,
            counts: [0; 17],
            first_code: [0; 17],
            first_symbol: [0; 17],
            symbols: Vec::new(),
        };
        for &length in lengths {
            ensure!(length <= 16, "Huffman code too long");
            if length > 0 {
                tree.counts[length] += 1;
            }
        }
        let mut code = 0;
        let mut first = 0;
        for length in 1..=16 {
            code = (code + tree.counts[length - 1]) * 2;
            ensure!(
                code + tree.counts[length] <= 1 << length,
                "Oversubscribed Huffman tree"
            );
            tree.first_code[length] = code;
            tree.first_symbol[length] = first;
            first += tree.counts[length];
            for (symbol, &value) in lengths.iter().enumerate() {
                if value == length {
                    tree.symbols.push(symbol);
                }
            }
        }
        ensure!(!tree.symbols.is_empty(), "Empty Huffman tree");
        Ok(tree)
    }
    fn symbol(&self, bits: &mut Bits) -> Result<usize> {
        if let Some(symbol) = self.constant {
            return Ok(symbol);
        }
        let mut code = 0;
        for length in 1..=16 {
            code = code * 2 + bits.read(1)?;
            if code >= self.first_code[length] {
                let index = code - self.first_code[length];
                if index < self.counts[length] {
                    return Ok(self.symbols[self.first_symbol[length] + index]);
                }
            }
        }
        bail!("Invalid Huffman code")
    }
}

fn small_tree(bits: &mut Bits, alphabet: usize, count_bits: usize, special: bool) -> Result<Tree> {
    let count = bits.read(count_bits)?;
    if count == 0 {
        return Tree::constant(bits.read(count_bits)?, alphabet);
    }
    ensure!(count <= alphabet, "Huffman count exceeds alphabet");
    let mut lengths = vec![0; alphabet];
    let mut index = 0;
    while index < count {
        let mut length = bits.read(3)?;
        if length == 7 {
            while bits.read(1)? == 1 {
                length += 1;
                ensure!(length <= 16, "Excessive Huffman length");
            }
        }
        lengths[index] = length;
        index += 1;
        if special && index == 3 {
            index += bits.read(2)?;
            ensure!(index <= count, "Zero run exceeds pre-tree");
        }
    }
    Tree::new(&lengths)
}

fn literal_tree(bits: &mut Bits, pre: &Tree) -> Result<Tree> {
    let count = bits.read(9)?;
    if count == 0 {
        return Tree::constant(bits.read(9)?, 510);
    }
    ensure!(count <= 510, "Literal alphabet too large");
    let mut lengths = vec![0; 510];
    let mut index = 0;
    while index < count {
        let symbol = pre.symbol(bits)?;
        if symbol <= 2 {
            let run = match symbol {
                0 => 1,
                1 => bits.read(4)? + 3,
                _ => bits.read(9)? + 20,
            };
            index += run;
            ensure!(index <= count, "Zero run exceeds literal tree");
        } else {
            lengths[index] = symbol - 2;
            index += 1;
        }
    }
    Tree::new(&lengths)
}

pub fn decompress(bytes: &[u8], expected: usize) -> Result<Vec<u8>> {
    ensure!(
        expected > 0 && expected <= super::MAX_ASSET as usize,
        "Invalid LZ2K output size"
    );
    let mut bits = Bits { bytes, bit: 0 };
    let mut out = Vec::with_capacity(expected);
    while out.len() < expected {
        let tokens = bits.read(16)?;
        ensure!(tokens > 0, "Zero-token LZ2K block");
        let pre = small_tree(&mut bits, 19, 5, true)?;
        let literal = literal_tree(&mut bits, &pre)?;
        let distance = small_tree(&mut bits, 14, 4, false)?;
        for token in 0..tokens {
            let symbol = literal.symbol(&mut bits)?;
            if symbol < 256 {
                out.push(symbol as u8);
            } else {
                let length = symbol - 253;
                let p = distance.symbol(&mut bits)?;
                let offset = if p == 0 {
                    1
                } else {
                    1 + (1 << (p - 1)) + bits.read(p - 1)?
                };
                ensure!(offset <= out.len(), "LZ2K match before history");
                ensure!(out.len() + length <= expected, "LZ2K match overruns output");
                for _ in 0..length {
                    let byte = out[out.len() - offset];
                    out.push(byte);
                }
            }
            ensure!(out.len() <= expected, "LZ2K literal overruns output");
            if out.len() == expected {
                ensure!(token + 1 == tokens, "Unused tokens after output filled");
                break;
            }
        }
    }
    // The stream has no end marker. Only zero padding up to the final byte is accepted.
    ensure!(
        bits.bytes.len() * 8 - bits.bit < 8,
        "Unconsumed LZ2K whole bytes: {}",
        (bits.bytes.len() * 8 - bits.bit) / 8
    );
    while bits.bit < bits.bytes.len() * 8 {
        ensure!(bits.read(1)? == 0, "Nonzero LZ2K padding");
    }
    Ok(out)
}

pub fn chunks(bytes: &[u8], expected: usize) -> Result<Vec<u8>> {
    let mut at = 0usize;
    let mut out = Vec::with_capacity(expected);
    while at < bytes.len() {
        let h = bytes
            .get(at..at + 12)
            .context("Truncated LZ2K chunk header")?;
        ensure!(&h[..4] == b"LZ2K", "Unsupported compressed chunk magic");
        let decoded = u32::from_le_bytes(h[4..8].try_into()?) as usize;
        let stored = u32::from_le_bytes(h[8..12].try_into()?) as usize;
        ensure!(
            decoded > 0 && stored > 0 && decoded <= expected - out.len(),
            "Invalid LZ2K chunk sizes"
        );
        at += 12;
        let payload = bytes
            .get(at..at + stored)
            .context("Truncated LZ2K chunk payload")?;
        if stored == decoded {
            out.extend_from_slice(payload);
        } else {
            out.extend(
                decompress(payload, decoded).with_context(|| format!("chunk at {}", at - 12))?,
            );
        }
        at += stored;
    }
    ensure!(
        out.len() == expected,
        "LZ2K decoded size mismatch: {} vs {expected}",
        out.len()
    );
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn overlapping_copy_uses_distance_symbol_one_as_two() {
        let mut bits = Vec::new();
        for symbol in [65usize, 66, 256] {
            for (value, width) in [
                (1, 16),
                (0, 5),
                (0, 5),
                (0, 9),
                (symbol, 9),
                (0, 4),
                (if symbol == 256 { 1 } else { 0 }, 4),
            ] {
                for bit in (0..width).rev() {
                    bits.push(((value >> bit) & 1) as u8);
                }
            }
        }
        while bits.len() % 8 != 0 {
            bits.push(0);
        }
        let bytes = bits
            .chunks_exact(8)
            .map(|chunk| chunk.iter().fold(0u8, |a, b| (a << 1) | b))
            .collect::<Vec<_>>();
        assert_eq!(decompress(&bytes, 5).unwrap(), b"ABABA");
        assert!(decompress(&bytes, 4).is_err());
    }
    #[test]
    fn constant_trees_and_truncation() {
        let data = [0, 3, 0, 0, 4, 0x10, 0];
        assert_eq!(decompress(&data, 3).unwrap(), b"AAA");
        for n in 0..data.len() {
            assert!(decompress(&data[..n], 3).is_err());
        }
        assert!(decompress(&data, 2).is_err());
        let mut trailing = data.to_vec();
        trailing.push(0);
        assert!(decompress(&trailing, 3).is_err());
    }
    #[test]
    fn raw_chunk_and_size_mismatch() {
        let mut data = b"LZ2K".to_vec();
        data.extend(3u32.to_le_bytes());
        data.extend(3u32.to_le_bytes());
        data.extend(b"ABC");
        assert_eq!(chunks(&data, 3).unwrap(), b"ABC");
        assert!(chunks(&data, 2).is_err());
        assert!(chunks(&data, 4).is_err());
    }
    #[test]
    fn canonical_and_oversubscribed() {
        let t = Tree::new(&[1, 2, 2]).unwrap();
        let mut b = Bits {
            bytes: &[0b01011000],
            bit: 0,
        };
        assert_eq!(t.symbol(&mut b).unwrap(), 0);
        assert_eq!(t.symbol(&mut b).unwrap(), 1);
        assert_eq!(t.symbol(&mut b).unwrap(), 2);
        assert!(Tree::new(&[1, 1, 1]).is_err());
    }
}
