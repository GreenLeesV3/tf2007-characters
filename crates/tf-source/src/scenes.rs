//! Resolve level-scene objects (vehicle wheels/lights) the way the native MODEL lookup
//! does: `NAME_NG` first, then `NAME`, each across the level's SCENE list (PLATFORM
//! block chosen by detail) and then `stuff\things`. A runtime-only fallback scene the
//! native also searches is not reproduced. Decoded scenes are not retained.
use crate::GameSource;
use anyhow::{Context, Result};
use tf_core::vehicle_dress::{Detail, level_scenes, skin_models};
use tf_formats::nu20::scene::{SceneObject, object};

pub const THINGS_SCENE: &str = "stuff\\things_pc.gsc";

#[derive(Debug, Clone)]
pub struct Resolved {
    pub scene: String,
    pub model_name: String,
    pub object: SceneObject,
    /// Scenes named by level.cfg that are absent from the archives (e.g. HooverExt).
    pub missing_scenes: Vec<String>,
}

fn text(source: &GameSource, path: &str) -> Result<String> {
    Ok(String::from_utf8_lossy(&source.read(path)?).into_owned())
}

/// Archive paths of a level's scenes, in native search order, plus missing ones.
pub fn scene_paths(source: &GameSource, level: &str, detail: Detail) -> Result<(Vec<String>, Vec<String>)> {
    let folder = level.to_ascii_lowercase();
    let cfg = text(source, &format!("levels\\{folder}\\level.cfg"))?;
    let base = cfg
        .lines()
        .find_map(|l| {
            let mut w = l.split_whitespace();
            w.next().filter(|k| k.eq_ignore_ascii_case("PATH")).and(w.next())
        })
        .map(|p| p.replace('/', "\\").to_ascii_lowercase())
        .with_context(|| format!("level {level} has no PATH"))?;
    let (mut present, mut missing) = (Vec::new(), Vec::new());
    for scene in level_scenes(&cfg, detail) {
        let path = format!("{base}\\{}_pc.gsc", scene.to_ascii_lowercase());
        if source.lookup(&path).is_ok() {
            present.push(path);
        } else {
            missing.push(path);
        }
    }
    present.push(THINGS_SCENE.into());
    Ok((present, missing))
}

/// The level's vehicleskins.cfg text, via its LevelLocal INCLUDE.
pub fn vehicle_skins(source: &GameSource, level: &str) -> Result<String> {
    let local = text(source, &format!("levels\\{}\\levellocal.cfg", level.to_ascii_lowercase()))?;
    let include = local
        .lines()
        .filter_map(|l| {
            let mut w = l.split(';').next()?.split_whitespace();
            w.next().filter(|k| k.eq_ignore_ascii_case("INCLUDE")).and(w.next())
        })
        .find(|p| p.to_ascii_lowercase().ends_with("vehicleskins.cfg"))
        .with_context(|| format!("level {level} includes no vehicleskins.cfg"))?;
    text(source, &include.replace('/', "\\").to_ascii_lowercase())
}

/// Resolve an OBJECTSKIN for a level: its first MODEL, by the native name/scene order.
pub fn resolve_skin(source: &GameSource, level: &str, skin: &str, detail: Detail) -> Result<Option<Resolved>> {
    let skins = vehicle_skins(source, level)?;
    let Some(model) = skin_models(&skins, skin).into_iter().next() else {
        return Ok(None);
    };
    let (scenes, missing_scenes) = scene_paths(source, level, detail)?;
    for name in [format!("{model}_NG"), model.clone()] {
        for scene in &scenes {
            let data = source.read(scene)?;
            if let Some(object) = object(&data, &name).map_err(anyhow::Error::msg).with_context(|| scene.clone())? {
                return Ok(Some(Resolved { scene: scene.clone(), model_name: name, object, missing_scenes }));
            }
        }
    }
    Ok(None)
}

/// Names of the special records in one scene (lowercase), keyed to the archive entry they came
/// from so a changed install invalidates them.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct SceneNames {
    pub archive: String,
    pub decoded: u32,
    pub names: std::collections::BTreeSet<String>,
}

/// Lookup index over scene files: lets a resolve read only the scene that holds the object
/// instead of decompressing every scene of a level (hundreds of MB for city). Search order and
/// first-match semantics are unchanged.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct SceneIndex {
    pub scenes: std::collections::BTreeMap<String, SceneNames>,
}

impl SceneIndex {
    /// Whether `scene` holds a special named `name` (case-insensitive), indexing it on first use.
    /// Returns (contains, newly indexed).
    pub fn contains(&mut self, source: &GameSource, scene: &str, name: &str) -> Result<(bool, bool)> {
        let entry = source.lookup(scene)?;
        let (archive, decoded) = (entry.archive.clone(), entry.entry.decoded);
        let mut added = false;
        let fresh = self.scenes.get(scene).is_some_and(|s| s.archive == archive && s.decoded == decoded);
        if !fresh {
            let data = source.read(scene)?;
            let names = tf_formats::nu20::scene::names(&data)
                .map_err(anyhow::Error::msg)
                .with_context(|| scene.to_string())?
                .into_iter()
                .map(|n| n.to_ascii_lowercase())
                .collect();
            self.scenes.insert(scene.to_string(), SceneNames { archive, decoded, names });
            added = true;
        }
        Ok((self.scenes[scene].names.contains(&name.to_ascii_lowercase()), added))
    }
}

/// `resolve_skin` through the index: same order, but only the matching scene is decoded.
/// Returns the resolution and whether the index grew.
pub fn resolve_skin_indexed(
    source: &GameSource,
    index: &mut SceneIndex,
    level: &str,
    skin: &str,
    detail: Detail,
) -> Result<(Option<Resolved>, bool)> {
    let skins = vehicle_skins(source, level)?;
    let Some(model) = skin_models(&skins, skin).into_iter().next() else {
        return Ok((None, false));
    };
    let (scenes, missing_scenes) = scene_paths(source, level, detail)?;
    let mut grew = false;
    for name in [format!("{model}_NG"), model.clone()] {
        for scene in &scenes {
            let (has, added) = index.contains(source, scene, &name)?;
            grew |= added;
            if !has {
                continue;
            }
            let data = source.read(scene)?;
            if let Some(object) = object(&data, &name).map_err(anyhow::Error::msg).with_context(|| scene.clone())? {
                return Ok((Some(Resolved { scene: scene.clone(), model_name: name, object, missing_scenes }), grew));
            }
        }
    }
    Ok((None, grew))
}
