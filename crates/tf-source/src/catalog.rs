//! Configuration inventory; source units and ordering retained, not a gameplay interpreter.
use crate::GameSource;
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
use tf_core::Directive;

#[derive(Debug, Clone, Serialize)]
pub struct SourcedDirective {
    pub path: String,
    #[serde(flatten)]
    pub directive: Directive,
}
#[derive(Debug, Clone, Serialize)]
pub struct CharacterRecord {
    pub config: String,
    pub name: String,
    pub side: Option<String>,
    pub directory: Option<String>,
    pub object: Option<String>,
    pub abilities: Vec<String>,
    pub tuning: BTreeMap<String, Vec<String>>,
    pub includes: Vec<String>,
    pub model_files: usize,
    pub animation_files: usize,
    pub directives: Vec<SourcedDirective>,
    pub status: String,
    /// Labelled extension (not native): borrowed rows and their donor (`extension.rs`).
    pub extension: Option<crate::extension::Extension>,
}
impl CharacterRecord {
    /// Observed human asset families in the verified PC build; excluded by project scope.
    /// Keep source inventories intact so exclusions remain auditable.
    pub fn is_human(&self) -> bool {
        matches!(
            self.directory.as_deref(),
            Some("chars\\buildingguy" | "chars\\mikaela" | "chars\\sam" | "chars\\pedestrians")
        )
    }
}
#[derive(Debug, Clone, Serialize)]
pub struct Catalog {
    pub scanned_configs: usize,
    pub characters: Vec<CharacterRecord>,
    pub configs_without_character: usize,
    pub errors: Vec<String>,
}
fn read_config(source: &GameSource, path: &str) -> Result<Vec<Directive>> {
    let bytes = source.read(path)?;
    ensure!(!bytes.contains(&0), "Binary text configuration: {path}");
    let text: String = bytes.iter().map(|b| char::from(*b)).collect();
    Ok(tf_core::directives(&text))
}
/// A config expanded with its INCLUDEs, rows tagged with the file they came from.
pub fn expand_config(source: &GameSource, path: &str, out: &mut Vec<SourcedDirective>) -> Result<()> {
    expand(source, path, &mut Vec::new(), out)
}
fn expand(
    source: &GameSource,
    path: &str,
    stack: &mut Vec<String>,
    out: &mut Vec<SourcedDirective>,
) -> Result<()> {
    let path = tf_formats::normalize_path(path)?;
    ensure!(
        stack.len() < 64 && !stack.contains(&path),
        "Include cycle/depth: {stack:?} -> {path}"
    );
    ensure!(out.len() < 100000, "Configuration expansion bound");
    stack.push(path.clone());
    for directive in read_config(source, &path)? {
        if directive.key.eq_ignore_ascii_case("INCLUDE") {
            expand(
                source,
                directive
                    .arguments
                    .first()
                    .context("INCLUDE without path")?
                    .trim_matches('"'),
                stack,
                out,
            )?;
        }
        out.push(SourcedDirective {
            path: path.clone(),
            directive,
        });
    }
    stack.pop();
    Ok(())
}
pub fn inspect(source: &GameSource) -> Result<Catalog> {
    let mut result = Catalog {
        scanned_configs: 0,
        characters: Vec::new(),
        configs_without_character: 0,
        errors: Vec::new(),
    };
    for entry in source
        .unique_entries()
        .filter(|e| e.entry.path.starts_with("chars\\") && e.entry.path.ends_with(".cfg"))
    {
        let path = &entry.entry.path;
        result.scanned_configs += 1;
        let direct = read_config(source, path)?;
        let Some(name) = direct
            .iter()
            .find(|d| d.key.eq_ignore_ascii_case("CHARACTER"))
            .and_then(|d| d.arguments.first())
        else {
            result.configs_without_character += 1;
            continue;
        };
        let mut rows = Vec::new();
        if let Err(error) = expand(source, path, &mut Vec::new(), &mut rows) {
            result.errors.push(format!("{path}: {error:#}"));
            continue;
        }
        let extension = match crate::extension::apply(source, name, &mut rows) {
            Ok(e) => e,
            Err(error) => {
                result.errors.push(format!("{path}: extension: {error:#}"));
                None
            }
        };
        let mut c = CharacterRecord {
            config: path.clone(),
            name: name.clone(),
            side: None,
            directory: None,
            object: None,
            abilities: Vec::new(),
            tuning: BTreeMap::new(),
            includes: Vec::new(),
            model_files: 0,
            animation_files: 0,
            directives: rows,
            status: match &extension {
                Some(e) => format!("EXTENSION (not native), borrowed from {}", e.donor),
                None => "CONFIG INVENTORIED; assets and gameplay not yet ported".into(),
            },
            extension,
        };
        let mut dependencies = BTreeSet::new();
        for row in &c.directives {
            dependencies.insert(row.path.clone());
            let d = &row.directive;
            match d.key.to_ascii_lowercase().as_str() {
                "side" => c.side = d.arguments.first().cloned(),
                "path" => {
                    c.directory = d
                        .arguments
                        .first()
                        .map(|p| p.replace('/', "\\").to_ascii_lowercase())
                }
                "object" => c.object = d.arguments.first().cloned(),
                "enableability" => c.abilities.extend(d.arguments.iter().cloned()),
                "animcontrol" => {
                    if let Some(key) = d.arguments.first() {
                        c.tuning
                            .insert(format!("AnimControl.{key}"), d.arguments[1..].to_vec());
                    }
                }
                "mass" | "energy" | "jumppower" | "jumpmovementscale" | "scale" | "radius"
                | "weapontype" | "comboname" => {
                    c.tuning
                        .insert(d.key.to_ascii_uppercase(), d.arguments.clone());
                }
                _ => {}
            }
        }
        c.includes = dependencies.into_iter().collect();
        if let Some(dir) = &c.directory {
            let prefix = format!("{dir}\\");
            for asset in source
                .unique_entries()
                .filter(|e| e.entry.path.starts_with(&prefix))
            {
                if asset.entry.path.ends_with(".ghg") {
                    c.model_files += 1;
                }
                if asset.entry.path.ends_with(".an3") {
                    c.animation_files += 1;
                }
            }
        }
        result.characters.push(c);
    }
    ensure!(
        result.scanned_configs > 0 && !result.characters.is_empty(),
        "Empty character catalog"
    );
    Ok(result)
}
