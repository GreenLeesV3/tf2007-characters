//! Read the verified installation in place. No unpacking is required to mount it.
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{Read, Seek, SeekFrom},
    path::{Path, PathBuf},
};
use tf_formats::{Entry, normalize_path};

pub const DEFAULT_INSTALL: &str = r"C:\Program Files (x86)\Activision\Transformers - The Game";
pub const EXE_SHA256: &str = "5aa3bd490f5b97f614a154fdca98cae845bb62c783c48e56042f19ac14aeefd0";
pub mod catalog;
pub mod extension;
pub mod scenes;
pub mod textures;

#[derive(Debug, Clone, Serialize)]
pub struct LocatedEntry {
    pub archive: String,
    #[serde(flatten)]
    pub entry: Entry,
}
#[derive(Debug, Serialize)]
pub struct ArchiveInfo {
    pub name: String,
    pub bytes: u64,
    pub table_offset: u64,
    pub entries: usize,
}
pub struct GameSource {
    root: PathBuf,
    pub archives: Vec<ArchiveInfo>,
    pub entries: Vec<LocatedEntry>,
    index: BTreeMap<String, usize>,
}

pub fn file_hash(path: &Path) -> Result<String> {
    let mut file = File::open(path)?;
    let mut hash = Sha256::new();
    let mut buffer = [0u8; 65536];
    loop {
        let n = file.read(&mut buffer)?;
        if n == 0 {
            break;
        }
        hash.update(&buffer[..n]);
    }
    Ok(format!("{:x}", hash.finalize()))
}

impl GameSource {
    /// The verified executable contains the renderer's original missing-image DDS.
    /// Locate by content fingerprint, keeping build-specific addresses out of source.
    pub fn missing_texture(&self) -> Result<Vec<u8>> {
        const HASH: &str = "e498bed2f322b0ac0913d600b198e779ce4d77b9995770c22e1aafb29038840c";
        let bytes = std::fs::read(self.root.join("Transformers.exe"))?;
        ensure!(
            format!("{:x}", Sha256::digest(&bytes)) == EXE_SHA256,
            "Executable changed since source mount"
        );
        let mut found = None;
        for (offset, magic) in bytes.windows(4).enumerate() {
            if magic != b"DDS " {
                continue;
            }
            if let Some(dds) = bytes.get(offset..offset + 640) {
                if format!("{:x}", Sha256::digest(dds)) == HASH {
                    ensure!(found.is_none(), "Ambiguous native missing-image payload");
                    found = Some(dds.to_vec());
                }
            }
        }
        found.context("Verified native missing-image DDS not found")
    }
    /// A compiled-in name table of the verified executable (pointer array to NUL-terminated
    /// names), located by content: the unique pair of adjacent pointers to `first` and `second`.
    /// Used for the fixed projectile/explosion/impact enums, which the original resolves by
    /// name against such tables. No build-specific address is kept in source.
    pub fn enum_names(&self, first: &str, second: &str, count: usize) -> Result<Vec<String>> {
        let bytes = std::fs::read(self.root.join("Transformers.exe"))?;
        ensure!(
            format!("{:x}", Sha256::digest(&bytes)) == EXE_SHA256,
            "Executable changed since source mount"
        );
        let u16_at = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let pe = u32_at(60) as usize;
        let sections = u16_at(pe + 6) as usize;
        let image_base = u32_at(pe + 52);
        let table = pe + 24 + u16_at(pe + 20) as usize;
        // (virtual address, virtual size, raw offset, raw size)
        let spans: Vec<(u32, u32, usize, usize)> = (0..sections)
            .map(|i| {
                let at = table + i * 40;
                (u32_at(at + 12), u32_at(at + 8), u32_at(at + 20) as usize, u32_at(at + 16) as usize)
            })
            .collect();
        let to_offset = |va: u32| -> Option<usize> {
            let rva = va.checked_sub(image_base)?;
            spans.iter().find_map(|&(v, size, raw, raw_size)| {
                (rva >= v && rva < v + size.max(raw_size as u32) && ((rva - v) as usize) < raw_size)
                    .then(|| raw + (rva - v) as usize)
            })
        };
        let to_va = |offset: usize| -> Option<u32> {
            spans.iter().find_map(|&(v, _, raw, raw_size)| {
                (offset >= raw && offset < raw + raw_size).then(|| image_base + v + (offset - raw) as u32)
            })
        };
        let name_at = |va: u32| -> Option<String> {
            let start = to_offset(va)?;
            let end = start + bytes.get(start..)?.iter().take(64).position(|&b| b == 0)?;
            let text = std::str::from_utf8(&bytes[start..end]).ok()?;
            (!text.is_empty() && text.bytes().all(|b| b.is_ascii_graphic())).then(|| text.to_string())
        };
        let starts = |name: &str| -> std::collections::HashSet<u32> {
            let needle = [name.as_bytes(), b"\0"].concat();
            bytes
                .windows(needle.len())
                .enumerate()
                .filter(|(o, w)| *w == needle.as_slice() && (*o == 0 || bytes[o - 1] == 0))
                .filter_map(|(o, _)| to_va(o))
                .collect()
        };
        let (a, b) = (starts(first), starts(second));
        let mut found = None;
        for offset in (0..bytes.len().saturating_sub(8)).step_by(4) {
            if a.contains(&u32_at(offset)) && b.contains(&u32_at(offset + 4)) {
                ensure!(found.is_none(), "Ambiguous native name table starting {first}, {second}");
                found = Some(offset);
            }
        }
        let offset = found.with_context(|| format!("Native name table starting {first}, {second} not found"))?;
        (0..count)
            .map(|i| {
                let va = u32_at(offset + 4 * i);
                name_at(va).with_context(|| format!("Name table entry {i} is not a name"))
            })
            .collect()
    }
    /// The SFX enum's sample rows {sample-name pointer, enum value, -1} (12 bytes each), located by
    /// content as the longest contiguous run of such rows: enum value -> audio_ng sample name
    /// (audio.md 2.3). No build-specific address is kept in source.
    pub fn sfx_samples(&self, count: usize) -> Result<Vec<Option<String>>> {
        let bytes = std::fs::read(self.root.join("Transformers.exe"))?;
        ensure!(format!("{:x}", Sha256::digest(&bytes)) == EXE_SHA256, "Executable changed since source mount");
        let u16_at = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let pe = u32_at(60) as usize;
        let sections = u16_at(pe + 6) as usize;
        let image_base = u32_at(pe + 52);
        let table = pe + 24 + u16_at(pe + 20) as usize;
        let spans: Vec<(u32, u32, usize, usize)> = (0..sections)
            .map(|i| {
                let at = table + i * 40;
                (u32_at(at + 12), u32_at(at + 8), u32_at(at + 20) as usize, u32_at(at + 16) as usize)
            })
            .collect();
        let name_at = |va: u32| -> Option<String> {
            let rva = va.checked_sub(image_base)?;
            let start = spans.iter().find_map(|&(v, size, raw, raw_size)| {
                (rva >= v && rva < v + size.max(raw_size as u32) && ((rva - v) as usize) < raw_size).then(|| raw + (rva - v) as usize)
            })?;
            let end = start + bytes.get(start..)?.iter().take(64).position(|&b| b == 0)?;
            let text = std::str::from_utf8(&bytes[start..end]).ok()?;
            (!text.is_empty() && text.bytes().all(|b| b.is_ascii_graphic())).then(|| text.to_string())
        };
        let row = |o: usize| -> Option<(u32, String)> {
            let (ptr, value, end) = (u32_at(o), u32_at(o + 4), u32_at(o + 8));
            (end == u32::MAX && (value as usize) < count).then_some(())?;
            Some((value, name_at(ptr)?))
        };
        let (mut best, mut run_start, mut run) = ((0usize, 0usize), 0usize, 0usize);
        let mut offset = 0;
        while offset + 12 <= bytes.len() {
            if row(offset).is_some() {
                if run == 0 {
                    run_start = offset;
                }
                run += 1;
                if run > best.1 {
                    best = (run_start, run);
                }
                offset += 12;
            } else {
                run = 0;
                offset += 4;
            }
        }
        ensure!(best.1 >= count / 2, "SFX sample rows not found");
        let mut out = vec![None; count];
        for i in 0..best.1 {
            if let Some((value, name)) = row(best.0 + 12 * i) {
                out[value as usize].get_or_insert(name);
            }
        }
        Ok(out)
    }
    /// The global effect table's rows {particle-type name pointer, flag byte, own index, handle -1}
    /// (16 bytes each, effect-table.md 1), located by content: the run whose row i carries index i and a
    /// -1 handle, starting at the "CarSmoke1" row. Returns the `count` particle-type names in PFX order.
    pub fn effect_rows(&self, count: usize) -> Result<Vec<String>> {
        let bytes = std::fs::read(self.root.join("Transformers.exe"))?;
        ensure!(format!("{:x}", Sha256::digest(&bytes)) == EXE_SHA256, "Executable changed since source mount");
        let u16_at = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let pe = u32_at(60) as usize;
        let sections = u16_at(pe + 6) as usize;
        let image_base = u32_at(pe + 52);
        let table = pe + 24 + u16_at(pe + 20) as usize;
        let spans: Vec<(u32, u32, usize, usize)> = (0..sections)
            .map(|i| {
                let at = table + i * 40;
                (u32_at(at + 12), u32_at(at + 8), u32_at(at + 20) as usize, u32_at(at + 16) as usize)
            })
            .collect();
        let name_at = |va: u32| -> Option<String> {
            let rva = va.checked_sub(image_base)?;
            let start = spans.iter().find_map(|&(v, size, raw, raw_size)| {
                (rva >= v && rva < v + size.max(raw_size as u32) && ((rva - v) as usize) < raw_size).then(|| raw + (rva - v) as usize)
            })?;
            let end = start + bytes.get(start..)?.iter().take(64).position(|&b| b == 0)?;
            let text = std::str::from_utf8(&bytes[start..end]).ok()?;
            (!text.is_empty() && text.bytes().all(|b| b.is_ascii_graphic())).then(|| text.to_string())
        };
        let rows_at = |o: usize| -> Option<Vec<String>> {
            (0..count)
                .map(|i| {
                    let r = o + 16 * i;
                    (r + 16 <= bytes.len() && u32_at(r + 8) as usize == i && u32_at(r + 12) == u32::MAX).then_some(())?;
                    name_at(u32_at(r))
                })
                .collect()
        };
        let mut found = None;
        for offset in (0..bytes.len().saturating_sub(16 * count)).step_by(4) {
            if u32_at(offset + 8) == 0 && u32_at(offset + 12) == u32::MAX && u32_at(offset + 24) == 1 {
                if let Some(rows) = rows_at(offset).filter(|r| r.first().is_some_and(|n| n == "CarSmoke1")) {
                    ensure!(found.is_none(), "Ambiguous effect table");
                    found = Some(rows);
                }
            }
        }
        found.context("Effect table (CarSmoke1 row run) not found")
    }
    pub fn open(root: impl AsRef<Path>) -> Result<Self> {
        let root = root.as_ref().to_path_buf();
        for name in ["Transformers.exe", "Transformers_Lo.DAT", "Transformers_Hi.DAT"] {
            ensure!(
                root.join(name).is_file(),
                "{name} not found in {}. Set TF_GAME_DIR to the folder the game is installed in (docs/INSTALL.md)",
                root.display()
            );
        }
        let hash = file_hash(&root.join("Transformers.exe"))?;
        ensure!(
            hash == EXE_SHA256,
            "Unsupported Transformers.exe in {}: SHA-256 {hash}, expected {EXE_SHA256} (docs/INSTALL.md)",
            root.display()
        );
        let mut result = Self {
            root,
            archives: Vec::new(),
            entries: Vec::new(),
            index: BTreeMap::new(),
        };
        // Explicit project policy: Hi overrides Lo when the same virtual path exists.
        // Original engine precedence is not yet verified.
        for name in ["Transformers_Lo.DAT", "Transformers_Hi.DAT"] {
            let mut file = File::open(result.root.join(name))?;
            let bytes = file.metadata()?.len();
            let mut header = [0u8; 8];
            file.read_exact(&mut header)?;
            let (offset, len) = tf_formats::table_envelope(header, bytes)?;
            file.seek(SeekFrom::Start(offset))?;
            let mut table = vec![0u8; len as usize];
            file.read_exact(&mut table)?;
            let entries =
                tf_formats::parse_table(&table, offset).with_context(|| name.to_string())?;
            result.archives.push(ArchiveInfo {
                name: name.into(),
                bytes,
                table_offset: offset,
                entries: entries.len(),
            });
            for entry in entries {
                result
                    .index
                    .insert(entry.path.clone(), result.entries.len());
                result.entries.push(LocatedEntry {
                    archive: name.into(),
                    entry,
                });
            }
        }
        ensure!(!result.index.is_empty(), "Empty installation");
        Ok(result)
    }
    pub fn unique_entries(&self) -> impl Iterator<Item = &LocatedEntry> {
        self.index.values().map(|i| &self.entries[*i])
    }
    pub fn lookup(&self, path: &str) -> Result<&LocatedEntry> {
        let path = normalize_path(path)?;
        self.index
            .get(&path)
            .map(|i| &self.entries[*i])
            .with_context(|| format!("Missing asset {path}"))
    }
    pub fn read_entry(&self, entry: &LocatedEntry) -> Result<Vec<u8>> {
        ensure!(
            self.archives
                .iter()
                .any(|archive| archive.name == entry.archive),
            "Unknown archive handle"
        );
        ensure!(
            entry.entry.stored <= tf_formats::MAX_ASSET
                && entry.entry.decoded <= tf_formats::MAX_ASSET,
            "Asset allocation limit exceeded"
        );
        let mut file = File::open(self.root.join(&entry.archive))?;
        file.seek(SeekFrom::Start(entry.entry.offset))?;
        let mut data = vec![0; entry.entry.stored as usize];
        file.read_exact(&mut data)?;
        tf_formats::decode(&entry.entry, data)
    }
    pub fn read(&self, path: &str) -> Result<Vec<u8>> {
        self.read_entry(self.lookup(path)?)
    }
}
