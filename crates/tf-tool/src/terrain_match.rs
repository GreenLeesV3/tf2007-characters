//! `terrain-match LIVE.jsonl SCENE[,SCENE...] [json]`: checks the decoded kind-5 static meshes
//! (tf_formats::nu20::kd_terrain) against the live game's character collision lists
//! (research/scripts/live_terrain.py: the controller's queried triangle nodes, head first).
//! Per live node: the quad named by the owner word (low 17 bits; bit 0x20000 = second triangle)
//! must exist in some static mesh with bit-identical vertices in the emitter's order, the same
//! edge byte and the same surface class / word. Per sample: the emission order (the list reversed,
//! since every node is pushed at the head) must follow the kd tree's fixed depth-first order
//! within each mesh (any query box lists a subsequence of it), and mesh changes give the static
//! shape order.
use anyhow::{Context, Result};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use tf_formats::nu20::dyno;
use tf_formats::nu20::kd_terrain::{self, KdTerrain};
use tf_source::GameSource;

struct Mesh {
    label: String,
    terrain: KdTerrain,
    /// Depth-first rank of every quad (the traversal order with an all-overlapping box).
    rank: Vec<u32>,
}

fn dfs_rank(t: &KdTerrain) -> Vec<u32> {
    let all = t.dfs_order();
    let mut rank = vec![u32::MAX; t.quads.len()];
    for (i, q) in all.iter().enumerate() {
        rank[*q as usize] = i as u32;
    }
    rank
}

fn bits(v: &Value) -> Option<[u32; 3]> {
    let a = v.as_array()?;
    Some([
        (a.first()?.as_f64()? as f32).to_bits(),
        (a.get(1)?.as_f64()? as f32).to_bits(),
        (a.get(2)?.as_f64()? as f32).to_bits(),
    ])
}

pub fn run(source: &GameSource, live: &str, scenes: &str, out: Option<&str>) -> Result<()> {
    let mut meshes = Vec::new();
    for s in scenes.split(',') {
        let data = source.read(s)?;
        let m = kd_terrain::parse(&data).map_err(anyhow::Error::msg)?.context("no dynamics block")?;
        let block = dyno::parse(&data).map_err(anyhow::Error::msg)?.context("no dynamics block")?;
        for p in block.primitives.iter().filter(|p| p.body.is_none() && p.kind == 5) {
            let k = usize::from(p.mesh.context("kind 5 without mesh")?);
            let t = m.table[k].clone();
            meshes.push(Mesh { label: format!("{s}#{k}{}", if p.matrix.is_some() { "+matrix" } else { "" }), rank: dfs_rank(&t), terrain: t });
        }
        if let Some(t) = m.static_shape {
            meshes.push(Mesh { label: format!("{s}#static"), rank: dfs_rank(&t), terrain: t });
        }
    }
    let text = std::fs::read_to_string(live)?;
    let (mut nodes, mut matched, mut unmatched, mut edge_diff, mut surface_diff) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut per_mesh: BTreeMap<String, usize> = BTreeMap::new();
    let (mut samples, mut order_ok, mut order_bad) = (0usize, 0usize, 0usize);
    let mut shape_orders: BTreeMap<String, usize> = BTreeMap::new();
    let mut examples = Vec::new();
    let mut set_stats: BTreeMap<String, usize> = BTreeMap::new();
    for line in text.lines() {
        let s: Value = serde_json::from_str(line)?;
        let list = s["nodes"].as_array().cloned().unwrap_or_default();
        if list.is_empty() {
            continue;
        }
        samples += 1;
        // Emission order = list reversed.
        let mut emitted: Vec<(usize, u32, bool)> = Vec::new();
        for n in list.iter().rev() {
            nodes += 1;
            let owner = n["owner"].as_u64().unwrap_or(0) as u32;
            let (quad, second) = (owner & 0x1ffff, owner & 0x20000 != 0);
            let v: Option<Vec<[u32; 3]>> = n["v"].as_array().map(|a| a.iter().filter_map(bits).collect());
            let hit = meshes.iter().enumerate().find(|(_, m)| {
                (quad as usize) < m.terrain.quads.len()
                    && m.terrain.triangles(quad).iter().any(|t| {
                        (t.owner == owner)
                            && v.as_ref().is_some_and(|v| {
                                v.len() == 3 && (0..3).all(|i| (0..3).all(|k| t.vertices[i][k].to_bits() == v[i][k]))
                            })
                    })
            });
            match hit {
                Some((mi, m)) => {
                    matched += 1;
                    *per_mesh.entry(m.label.clone()).or_default() += 1;
                    let t = m.terrain.triangles(quad).into_iter().find(|t| t.owner == owner).expect("found above");
                    if u64::from(t.edge_bits) != n["edge"].as_u64().unwrap_or(999) {
                        edge_diff += 1;
                    }
                    let live_surface = n["surface"].as_array().map(|a| (a[0].as_u64().unwrap_or(0), a[1].as_u64().unwrap_or(0)));
                    let ours = t.surface.map(|s| (u64::from(s.class), u64::from(s.mask)));
                    if live_surface != ours {
                        surface_diff += 1;
                        if examples.len() < 10 {
                            examples.push(json!({"frame": s["frame"], "owner": owner, "live": n["surface"], "decoded": ours}));
                        }
                    }
                    emitted.push((mi, quad, second));
                }
                None => {
                    unmatched += 1;
                    if examples.len() < 10 {
                        examples.push(json!({"frame": s["frame"], "unmatched": n}));
                    }
                }
            }
        }
        // Query set (BumbleBee capsule r 1.65, half segment 0.45375, margin 0.2, pad 0.01, step-down
        // -0.4): quads overlapping the box shrunk by the per-frame motion must be listed (unless
        // masked); listed quads must overlap the box grown by it. Masked quads in range are counted.
        if let (Some(c), Some(v)) = (s["centre"].as_array(), s["vel"].as_array()) {
            let c: Vec<f32> = c.iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect();
            let v: Vec<f32> = v.iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect();
            let e = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() * 0.04 + 0.002;
            let (r, h, pad) = (1.65f32, 0.45375f32, 0.21f32);
            let mut lo = [c[0] - r - pad, c[1] - h - r - pad - 0.4, c[2] - r - pad];
            let mut hi = [c[0] + r + pad, c[1] + h + r + pad, c[2] + r + pad];
            let listed: std::collections::BTreeSet<(usize, u32)> = emitted.iter().map(|(m, q, _)| (*m, *q)).collect();
            for (mi, m) in meshes.iter().enumerate() {
                let inner = m.terrain.query([lo[0] + e, lo[1] + e, lo[2] + e], [hi[0] - e, hi[1] - e, hi[2] - e], 0);
                for q in inner {
                    let masked = m.terrain.surface(q as usize).is_some_and(|s| s.mask != 0);
                    if masked {
                        *set_stats.entry("masked_in_range".into()).or_default() += 1;
                        if listed.contains(&(mi, q)) {
                            *set_stats.entry("masked_listed".into()).or_default() += 1;
                        }
                    } else if !listed.contains(&(mi, q)) {
                        *set_stats.entry("missing".into()).or_default() += 1;
                    } else {
                        *set_stats.entry("inner_listed".into()).or_default() += 1;
                    }
                }
            }
            for k in 0..3 {
                lo[k] -= e;
                hi[k] += e;
            }
            for (mi, q) in &listed {
                let outer = meshes[*mi].terrain.query(lo, hi, 0);
                if !outer.contains(q) {
                    *set_stats.entry("listed_outside_box".into()).or_default() += 1;
                }
            }
        }
        // Order: per mesh, (rank, second) must not decrease; record the mesh sequence.
        let mut ok = true;
        let mut last: BTreeMap<usize, (u32, bool)> = BTreeMap::new();
        let mut seq: Vec<usize> = Vec::new();
        for (mi, q, second) in &emitted {
            let key = (meshes[*mi].rank[*q as usize], *second);
            if let Some(prev) = last.get(mi) {
                if key < *prev {
                    ok = false;
                }
            }
            last.insert(*mi, key);
            if seq.last() != Some(mi) {
                seq.push(*mi);
            }
        }
        if seq.len() > 1 {
            *shape_orders.entry(seq.iter().map(|m| meshes[*m].label.clone()).collect::<Vec<_>>().join(" -> ")).or_default() += 1;
        }
        if ok { order_ok += 1 } else { order_bad += 1 }
    }
    let report = json!({"live": live, "scenes": scenes, "samples": samples, "nodes": nodes, "matched": matched,
        "unmatched": unmatched, "edge_byte_differences": edge_diff, "surface_differences": surface_diff,
        "per_mesh": per_mesh, "order_consistent_samples": order_ok, "order_violations": order_bad,
        "shape_orders": shape_orders, "query_set": set_stats, "examples": examples});
    println!("{}", serde_json::to_string_pretty(&json!({"samples": samples, "nodes": nodes, "matched": matched, "unmatched": unmatched,
        "edge_byte_differences": edge_diff, "surface_differences": surface_diff, "per_mesh": per_mesh,
        "order_consistent_samples": order_ok, "order_violations": order_bad, "shape_orders": shape_orders, "query_set": set_stats}))?);
    if let Some(path) = out {
        std::fs::write(path, serde_json::to_vec_pretty(&report)?)?;
    }
    Ok(())
}

/// `terrain-masked SCENE`: centroid, bounds and surface of every static quad with a non-zero
/// surface word (where the query mask decides collision).
pub fn masked(source: &GameSource, scene: &str) -> Result<()> {
    let data = source.read(scene)?;
    let m = kd_terrain::parse(&data).map_err(anyhow::Error::msg)?.context("no dynamics block")?;
    let block = dyno::parse(&data).map_err(anyhow::Error::msg)?.context("no dynamics block")?;
    for p in block.primitives.iter().filter(|p| p.body.is_none() && p.kind == 5) {
        let k = usize::from(p.mesh.context("mesh")?);
        let t = &m.table[k];
        for (qi, q) in t.quads.iter().enumerate() {
            let Some(s) = t.surface(qi).filter(|s| s.mask != 0) else { continue };
            let (lo, hi) = t.quad_bounds(q);
            println!("{k} {qi} class {} word {:#06x} lo {:.1} {:.1} {:.1} hi {:.1} {:.1} {:.1}", s.class, s.mask, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
        }
    }
    Ok(())
}
