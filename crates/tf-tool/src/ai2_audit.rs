//! `ai2-audit`: parse every shipped `.ai2` path-network file in place (tf_formats::ai2), validate the
//! next-hop tables, and assert the per-file counts of the static census (ai-navigation.md 2.1).
use anyhow::{Result, ensure};
use serde_json::json;
use tf_source::GameSource;

/// (file name, networks, nodes, links, unreachable ordered pairs) from the census.
const CENSUS: &[(&str, usize, usize, usize, usize)] = &[
    ("airbase.ai2", 3, 289, 362, 0),
    ("city.ai2", 2, 293, 431, 13085),
    ("cybertron.ai2", 1, 64, 92, 498),
    ("cybertrondcon.ai2", 1, 68, 78, 627),
    ("demotranquility\\ai\\tranquility.ai2", 7, 835, 1084, 320),
    ("hooverext.ai2", 2, 137, 146, 0),
    ("hooverint.ai2", 1, 62, 80, 0),
    ("qatar.ai2", 3, 332, 493, 0),
    ("testtranquility\\ai\\tranquility.ai2", 7, 809, 1032, 320),
];

pub fn run(source: &GameSource) -> Result<()> {
    let mut paths: Vec<String> = source.unique_entries().map(|e| e.entry.path.clone()).filter(|p| p.ends_with(".ai2")).collect();
    paths.sort();
    let mut files = Vec::new();
    let mut errors = Vec::new();
    let mut matched = 0;
    for path in &paths {
        let bytes = source.read(path)?;
        let a = match tf_formats::ai2::parse(&bytes) {
            Ok(a) => a,
            Err(e) => {
                errors.push(format!("{path}: {e:#}"));
                continue;
            }
        };
        let mut chains = 0usize;
        for n in &a.networks {
            if let Err(e) = n.validate() {
                errors.push(format!("{path}: {e:#}"));
            }
            // Every reachable pair's next-hop chain ends at the goal (tf_core::nav::route_cost finite).
            let k = n.nodes.len();
            for i in 0..k {
                for j in 0..k {
                    if i != j && n.hop(i, j) != 0xff {
                        chains += 1;
                        if tf_core::nav::route_cost(n, i, j, 0) == f32::MAX {
                            errors.push(format!("{path} {}: route {i}->{j} does not terminate", n.name));
                        }
                    }
                }
            }
        }
        let nodes: usize = a.networks.iter().map(|n| n.nodes.len()).sum();
        let links: usize = a.networks.iter().map(|n| n.links.len()).sum();
        let unreachable: usize = a.networks.iter().map(|n| n.unreachable_pairs()).sum();
        let flags = a.networks.iter().flat_map(|n| n.links.iter()).fold(0u32, |f, l| f | l.dir[0] as u32 | l.dir[1] as u32);
        if let Some(c) = CENSUS.iter().find(|c| path.ends_with(c.0) && (c.0.contains('\\') || !path.contains("tranquility"))) {
            matched += 1;
            if (c.1, c.2, c.3, c.4) != (a.networks.len(), nodes, links, unreachable) {
                errors.push(format!("{path}: census {:?} != parsed {:?}", (c.1, c.2, c.3, c.4), (a.networks.len(), nodes, links, unreachable)));
            }
        }
        files.push(json!({
            "path": path, "version": a.version, "networks": a.networks.len(), "nodes": nodes, "links": links,
            "unreachable_pairs": unreachable, "route_chains": chains, "dir_flag_bits": format!("{flags:#x}"), "groups": a.groups.len(),
            "areas": a.areas, "locators": a.locators.len(), "locator_sets": a.locator_sets.len(),
            "zones": a.networks.iter().map(|n| u32::from(n.zones)).sum::<u32>(),
            "tail_bytes": bytes.len() - a.tail_offset,
        }));
    }
    println!("{}", serde_json::to_string_pretty(&json!({"files": files, "errors": errors, "census_matched": matched}))?);
    eprintln!("ai2-audit: {} files, {} census rows matched, {} errors", files.len(), matched, errors.len());
    ensure!(errors.is_empty(), "ai2-audit: {} errors", errors.len());
    ensure!(matched == CENSUS.len(), "ai2-audit: {matched} of {} census files found", CENSUS.len());
    Ok(())
}
