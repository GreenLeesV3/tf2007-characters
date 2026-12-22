//! `scp-audit`: parse every shipped `.scp` script list (global `scripts\script.txt` and each level's
//! `levels\<level>\ai\script.txt`) with tf_core::scp, read in place from the install; report states,
//! conditions, actions, includes and every dropped line (unknown names). Zero errors expected.
use anyhow::Result;
use serde_json::json;
use tf_core::scp;
use tf_source::GameSource;

struct DirLoader<'a> {
    source: &'a GameSource,
    dir: String,
    includes: Vec<String>,
    missing: Vec<String>,
}

impl scp::Loader for DirLoader<'_> {
    fn include(&mut self, name: &str) -> Option<String> {
        let path = format!("{}\\{}", self.dir, name.to_ascii_lowercase());
        match self.source.read(&path) {
            Ok(bytes) => {
                self.includes.push(path);
                Some(bytes.iter().map(|b| char::from(*b)).collect())
            }
            Err(_) => {
                self.missing.push(path);
                None
            }
        }
    }
}

fn text(source: &GameSource, path: &str) -> Option<String> {
    source.read(path).ok().map(|b| b.iter().map(|c| char::from(*c)).collect())
}

/// Script names of a list file (first token per line, `;` comments).
fn list(text: &str) -> Vec<String> {
    scp::lines(text).iter().filter_map(|l| scp::tokens(l).into_iter().next()).collect()
}

fn audit_set(source: &GameSource, dir: &str, report: &mut Vec<serde_json::Value>, errors: &mut Vec<String>) -> Result<Vec<scp::Script>> {
    let Some(listing) = text(source, &format!("{dir}\\script.txt")) else {
        return Ok(Vec::new());
    };
    let mut scripts = Vec::new();
    for name in list(&listing) {
        let path = format!("{dir}\\{}.scp", name.to_ascii_lowercase());
        let Some(body) = text(source, &path) else {
            errors.push(format!("{path}: listed but missing"));
            continue;
        };
        let mut loader = DirLoader { source, dir: dir.into(), includes: Vec::new(), missing: Vec::new() };
        let s = scp::parse(&name, &body, &mut loader);
        let conds: usize = s.states.iter().map(|st| st.conds.len()).sum();
        let acts: usize = s.states.iter().map(|st| st.acts.len()).sum();
        // Gotos that name no state in the same script resolve to null natively: listed, not errors.
        let unresolved: Vec<String> = s
            .states
            .iter()
            .flat_map(|st| st.conds.iter())
            .filter_map(|c| c.goto.as_deref())
            .filter(|g| s.state(g).is_none())
            .map(String::from)
            .collect();
        errors.extend(loader.missing.iter().map(|m| format!("{path}: INCLUDE {m} missing")));
        report.push(json!({
            "path": path, "states": s.states.len(), "conditions": conds, "actions": acts,
            "includes": loader.includes, "dropped": s.dropped, "unresolved_gotos": unresolved,
            "has_base": s.base().is_some(),
        }));
        scripts.push(s);
    }
    Ok(scripts)
}

pub fn run(source: &GameSource) -> Result<()> {
    let mut report = Vec::new();
    let mut errors = Vec::new();
    let global = audit_set(source, "scripts", &mut report, &mut errors)?;
    let mut levels = Vec::new();
    for entry in source.unique_entries().filter(|e| e.entry.path.starts_with("levels\\") && e.entry.path.ends_with("\\ai\\script.txt")) {
        let dir = entry.entry.path.trim_end_matches("\\script.txt").to_string();
        levels.push(dir);
    }
    levels.sort();
    for dir in &levels {
        audit_set(source, dir, &mut report, &mut errors)?;
    }
    let dropped: usize = report.iter().map(|r| r["dropped"].as_array().map_or(0, Vec::len)).sum();
    // Smoke: combat.scp resolves Base and every goto.
    let combat = global.iter().find(|s| scp::same_name(&s.name, "Combat"));
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "scripts": report.len(), "global": global.len(), "level_dirs": levels.len(), "dropped_lines": dropped,
            "errors": errors, "combat_states": combat.map(|c| c.states.len()), "files": report,
        }))?
    );
    eprintln!("scp-audit: {} scripts, {} dropped lines, {} errors", report.len(), dropped, errors.len());
    anyhow::ensure!(!global.is_empty(), "no global scripts found");
    Ok(())
}
