//! Bounded parsers, independent of any renderer. See docs/FORMATS.md for evidence.
use anyhow::{Context, Result, ensure};
pub mod ai2;
pub mod guic;
pub mod fnt;
pub mod audio_cfg;
pub mod wav;
pub mod an3;
pub mod lz2k;
pub mod mips;
pub mod nu20;
pub mod par;
pub mod ptl;
pub mod rtl;
pub mod spline_dat;
pub mod mappings;
use serde::Serialize;
use std::collections::{BTreeMap, HashSet};

pub const MAX_TABLE: u64 = 16 * 1024 * 1024;
pub const MAX_ASSET: u32 = 256 * 1024 * 1024;

#[derive(Debug, Clone, Serialize)]
pub struct Entry {
    pub path: String,
    pub offset: u64,
    pub stored: u32,
    pub decoded: u32,
    pub flags: u32,
    pub name_hash: u32,
}

pub fn name_hash(path: &str) -> u32 {
    path.bytes().fold(0x811c9dc5u32, |hash, byte| {
        (hash ^ u32::from(byte.to_ascii_uppercase())).wrapping_mul(0x199933)
    })
}

pub fn normalize_path(path: &str) -> Result<String> {
    ensure!(path.is_ascii(), "Non-ASCII asset path");
    let path = path.replace('/', "\\").to_ascii_lowercase();
    ensure!(
        !path.is_empty() && !path.contains(':') && !path.starts_with('\\'),
        "Invalid asset path"
    );
    ensure!(
        path.split('\\')
            .all(|p| !p.is_empty() && p != "." && p != ".."),
        "Unsafe asset path"
    );
    Ok(path)
}

pub fn table_envelope(header: [u8; 8], archive_size: u64) -> Result<(u64, u32)> {
    let encoded = i32::from_le_bytes(header[..4].try_into().unwrap());
    let length = u32::from_le_bytes(header[4..].try_into().unwrap());
    let offset = if encoded < 0 {
        (-i64::from(encoded) * 256) as u64
    } else {
        encoded as u64
    };
    ensure!(
        u64::from(length) <= MAX_TABLE && length >= 16,
        "Invalid table size {length}"
    );
    ensure!(
        offset >= 8 && offset.checked_add(u64::from(length)) == Some(archive_size),
        "Table does not end at archive EOF"
    );
    Ok((offset, length))
}

struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}
impl<'a> Cursor<'a> {
    fn bytes(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(n).context("Cursor overflow")?;
        let bytes = self.data.get(self.pos..end).context("Truncated table")?;
        self.pos = end;
        Ok(bytes)
    }
    fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.bytes(4)?.try_into()?))
    }
    fn i16(&mut self) -> Result<i16> {
        Ok(i16::from_le_bytes(self.bytes(2)?.try_into()?))
    }
}

pub fn parse_table(data: &[u8], table_offset: u64) -> Result<Vec<Entry>> {
    ensure!(
        data.len() as u64 <= MAX_TABLE,
        "Table memory bound exceeded"
    );
    let mut cursor = Cursor { data, pos: 0 };
    ensure!(
        cursor.u32()? as i32 == -2,
        "Unsupported DAT table type (expected -2)"
    );
    let count = cursor.u32()? as usize;
    ensure!(count > 0 && count <= 100000, "Invalid file count {count}");
    let mut entries = Vec::with_capacity(count);
    for index in 0..count {
        let sector = cursor.u32()?;
        let stored = cursor.u32()?;
        let decoded = cursor.u32()?;
        let packed = cursor.u32()?;
        let offset = u64::from(sector) * 256 + u64::from(packed >> 24);
        ensure!(
            offset >= 8 && offset + u64::from(stored) <= table_offset,
            "Entry {index} exceeds payload bounds"
        );
        ensure!(
            stored <= MAX_ASSET && decoded <= MAX_ASSET,
            "Entry {index} exceeds memory budget"
        );
        let flags = packed & 0xffffff;
        ensure!(
            flags == 0 || flags == 2,
            "Unknown storage flags {flags} at {index}"
        );
        ensure!(
            flags != 0 || stored == decoded,
            "Raw entry size mismatch at {index}"
        );
        entries.push(Entry {
            path: String::new(),
            offset,
            stored,
            decoded,
            flags,
            name_hash: 0,
        });
    }
    let nodes = cursor.u32()? as usize;
    ensure!(nodes > 0 && nodes <= 100000, "Invalid node count");
    let mut records = Vec::with_capacity(nodes);
    for _ in 0..nodes {
        records.push((cursor.i16()?, cursor.i16()?, cursor.u32()? as i32));
    }
    let text_len = cursor.u32()? as usize;
    let text = cursor.bytes(text_len)?;
    let mut current = String::new();
    let mut prefixes: Vec<String> = Vec::with_capacity(nodes);
    let mut names = BTreeMap::new();
    for (index, (next, prev, offset)) in records.into_iter().enumerate() {
        if prev != 0 {
            ensure!(
                prev >= 0 && (prev as usize) < index,
                "Invalid name backlink at {index}"
            );
            current.clone_from(&prefixes[prev as usize]);
        }
        prefixes.push(current.clone());
        let name = if offset < 0 {
            ""
        } else {
            let tail = text
                .get(offset as usize..)
                .context("Name offset outside pool")?;
            let end = tail
                .iter()
                .position(|b| *b == 0)
                .context("Unterminated name")?;
            std::str::from_utf8(&tail[..end]).context("Non-UTF8 archive name")?
        };
        if next > 0 {
            if !name.is_empty() {
                current.push_str(name);
                current.push('\\');
            }
        } else {
            let path = normalize_path(&format!("{current}{name}"))?;
            ensure!(
                names.insert(name_hash(&path), path).is_none(),
                "Name hash collision"
            );
        }
    }
    ensure!(
        names.len() == count,
        "Leaf/file count mismatch: {} vs {count}",
        names.len()
    );
    let mut seen = HashSet::new();
    for entry in &mut entries {
        let hash = cursor.u32()?;
        ensure!(seen.insert(hash), "Duplicate file hash {hash:08x}");
        entry.path = names
            .remove(&hash)
            .with_context(|| format!("Unresolved filename hash {hash:08x}"))?;
        entry.name_hash = hash;
    }
    ensure!(names.is_empty(), "Unmapped name nodes");
    ensure!(cursor.bytes(8)? == [0u8; 8], "Unknown nonzero DAT trailer");
    ensure!(
        cursor.pos == data.len(),
        "Trailing table bytes: {}",
        data.len() - cursor.pos
    );
    Ok(entries)
}

/// Decode raw or chunked LZ2K storage, with exact outer byte accounting.
pub fn decode(entry: &Entry, bytes: Vec<u8>) -> Result<Vec<u8>> {
    ensure!(
        bytes.len() == entry.stored as usize,
        "Truncated payload {}",
        entry.path
    );
    if entry.flags == 0 {
        ensure!(
            bytes.len() == entry.decoded as usize,
            "Decoded size mismatch"
        );
        Ok(bytes)
    } else {
        lz2k::chunks(&bytes, entry.decoded as usize).with_context(|| entry.path.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> Vec<u8> {
        let mut out = Vec::new();
        for v in [(-2i32) as u32, 1, 8, 4, 4, 0, 1] {
            out.extend(v.to_le_bytes());
        }
        out.extend(0i16.to_le_bytes());
        out.extend(0i16.to_le_bytes());
        out.extend(0i32.to_le_bytes());
        out.extend(6u32.to_le_bytes());
        out.extend(b"a.cfg\0");
        out.extend(name_hash("a.cfg").to_le_bytes());
        out.extend([0u8; 8]);
        out
    }
    #[test]
    fn synthetic_table_and_every_truncation() {
        let data = fixture();
        let parsed = parse_table(&data, 4096).unwrap();
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].path, "a.cfg");
        assert_eq!(parsed[0].offset, 2048);
        let mut unaligned = data.clone();
        unaligned[23] = 128;
        assert_eq!(parse_table(&unaligned, 4096).unwrap()[0].offset, 2176);
        for end in 0..data.len() {
            assert!(
                parse_table(&data[..end], 4096).is_err(),
                "accepted truncation {end}"
            );
        }
    }
    #[test]
    fn refuses_bad_hash_bounds_flags_and_trailer() {
        let data = fixture();
        for offset in [8, 20, 42, 46] {
            let mut bad = data.clone();
            bad[offset] = 0xff;
            assert!(
                parse_table(&bad, 4096).is_err(),
                "accepted mutation {offset}"
            );
        }
    }
    #[test]
    fn encoded_offset_and_unsafe_paths() {
        let mut h = [0u8; 8];
        h[..4].copy_from_slice(&(-16i32).to_le_bytes());
        h[4..].copy_from_slice(&32u32.to_le_bytes());
        assert_eq!(table_envelope(h, 4128).unwrap(), (4096, 32));
        assert!(table_envelope(h, 4127).is_err());
        for p in ["../x", "C:\\x", "\\x", "a//b", "a/./b", ""] {
            assert!(normalize_path(p).is_err());
        }
        assert_eq!(normalize_path("Chars/A.CFG").unwrap(), "chars\\a.cfg");
    }
}
