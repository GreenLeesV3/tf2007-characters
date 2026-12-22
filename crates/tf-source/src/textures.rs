//! Resolve shared DDS identities without extracting or retaining the model corpus in memory.
use crate::{GameSource, LocatedEntry};
use anyhow::{Context, Result, ensure};
use std::collections::BTreeMap;

struct Location {
    asset: LocatedEntry,
    offset: usize,
    length: usize,
    width: u32,
    height: u32,
}
pub struct SharedTextures {
    entries: BTreeMap<[u8; 16], Vec<Location>>,
    /// Decoded source models read while resolving (a transform model's textures live in the
    /// robot model: without this every texture decompressed the whole file again).
    decoded: std::sync::Mutex<BTreeMap<String, std::sync::Arc<Vec<u8>>>>,
    pub model_files: usize,
    pub payloads: usize,
}
impl SharedTextures {
    pub fn build(source: &GameSource) -> Result<Self> {
        let mut result = Self {
            entries: BTreeMap::new(),
            decoded: Default::default(),
            model_files: 0,
            payloads: 0,
        };
        // Keep both archives: missing Hi references may point to payloads stored only in Lo.
        for asset in source
            .entries
            .iter()
            .filter(|e| e.entry.path.ends_with(".ghg"))
        {
            let data = source.read_entry(asset)?;
            let textures = tf_formats::nu20::texture_index(&data)
                .map_err(anyhow::Error::msg)
                .with_context(|| asset.entry.path.clone())?;
            result.model_files += 1;
            for texture in textures {
                if let Some(offset) = texture.payload_offset {
                    result
                        .entries
                        .entry(texture.content_id)
                        .or_default()
                        .push(Location {
                            asset: asset.clone(),
                            offset,
                            length: texture.payload_len,
                            width: texture.width,
                            height: texture.height,
                        });
                    result.payloads += 1;
                }
            }
        }
        ensure!(
            result.model_files > 0 && result.payloads > 0,
            "Empty shared texture index"
        );
        Ok(result)
    }
    pub fn resolve(
        &self,
        source: &GameSource,
        owner: &LocatedEntry,
        id: &[u8; 16],
        width: u32,
        height: u32,
    ) -> Result<Option<Vec<u8>>> {
        let Some(locations) = self.entries.get(id) else {
            return Ok(None);
        };
        let folder = owner
            .entry
            .path
            .rsplit_once('\\')
            .map(|p| p.0)
            .unwrap_or("");
        let rank = |location: &Location| {
            let same_folder =
                location.asset.entry.path.rsplit_once('\\').map(|p| p.0) == Some(folder);
            let same_archive = location.asset.archive == owner.archive;
            match (same_folder, same_archive) {
                (true, true) => 0,
                (true, false) => 1,
                (false, true) => 2,
                (false, false) => 3,
            }
        };
        let compatible =
            |location: &&Location| location.width == width && location.height == height;
        let Some(best) = locations.iter().filter(compatible).map(&rank).min() else {
            return Ok(None);
        };
        let mut chosen: Option<Vec<u8>> = None;
        for candidate in locations
            .iter()
            .filter(compatible)
            .filter(|c| rank(c) == best)
        {
            let key = format!("{}|{}", candidate.asset.archive, candidate.asset.entry.path);
            let cached = self.decoded.lock().ok().and_then(|m| m.get(&key).cloned());
            let file = match cached {
                Some(file) => file,
                None => {
                    let file = std::sync::Arc::new(source.read_entry(&candidate.asset)?);
                    if let Ok(mut m) = self.decoded.lock() {
                        if m.len() >= 32 {
                            m.clear();
                        }
                        m.insert(key, file.clone());
                    }
                    file
                }
            };
            let bytes = file
                .get(candidate.offset..candidate.offset + candidate.length)
                .context("Shared texture span outside source")?;
            if let Some(previous) = &chosen {
                ensure!(
                    previous == bytes,
                    "Ambiguous shared texture ID at equal source priority; refusing arbitrary selection"
                );
            } else {
                chosen = Some(bytes.to_vec());
            }
        }
        Ok(chosen)
    }
}

/// Serializable form of the shared texture index (private derived data), valid only for the
/// archives it was built from.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct SharedTextureRows {
    pub archives: Vec<(String, u64)>,
    pub model_files: usize,
    /// (content id, archive, path, offset, length, width, height)
    pub rows: Vec<([u8; 16], String, String, usize, usize, u32, u32)>,
}

impl SharedTextures {
    pub fn to_rows(&self, source: &GameSource) -> SharedTextureRows {
        SharedTextureRows {
            archives: source.archives.iter().map(|a| (a.name.clone(), a.bytes)).collect(),
            model_files: self.model_files,
            rows: self
                .entries
                .iter()
                .flat_map(|(id, locations)| {
                    locations.iter().map(move |l| {
                        (*id, l.asset.archive.clone(), l.asset.entry.path.clone(), l.offset, l.length, l.width, l.height)
                    })
                })
                .collect(),
        }
    }

    /// Rebuild from rows when they match these archives; None when stale or unresolvable.
    pub fn from_rows(source: &GameSource, rows: SharedTextureRows) -> Option<Self> {
        let archives: Vec<(String, u64)> = source.archives.iter().map(|a| (a.name.clone(), a.bytes)).collect();
        if rows.archives != archives {
            return None;
        }
        let by_key: BTreeMap<(&str, &str), &LocatedEntry> =
            source.entries.iter().map(|e| ((e.archive.as_str(), e.entry.path.as_str()), e)).collect();
        let mut result = Self { entries: BTreeMap::new(), decoded: Default::default(), model_files: rows.model_files, payloads: 0 };
        for (id, archive, path, offset, length, width, height) in rows.rows {
            let asset = (*by_key.get(&(archive.as_str(), path.as_str()))?).clone();
            result.entries.entry(id).or_default().push(Location { asset, offset, length, width, height });
            result.payloads += 1;
        }
        (result.payloads > 0).then_some(result)
    }
}
