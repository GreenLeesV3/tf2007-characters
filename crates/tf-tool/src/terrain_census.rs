//! `terrain-census [json]`: every scene's static collision terrain (tf_formats::nu20::kd_terrain),
//! checked against the invariants the game's kd traversal 0x62a550 relies on:
//! - each quad's bounds word selects its true per-axis min / max vertices;
//! - every quad sits in exactly one leaf, inside the leaf box;
//! - below an internal node on axis a, the near subtree's quads have min[a] >= near_min and the far
//!   subtree's quads have max[a] <= far_max (so pruning never drops an overlapping quad);
//! plus the surface class / mask histograms. Errors are counted per scene; the run fails on any.
use anyhow::Result;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use tf_formats::nu20::dyno;
use tf_formats::nu20::kd_terrain::{self, KdTerrain};
use tf_source::GameSource;

fn subtree_quads(t: &KdTerrain, node: usize, out: &mut Vec<usize>) {
    let mut stack = vec![node];
    while let Some(i) = stack.pop() {
        let n = t.nodes[i];
        if n.axis == 3 {
            let l = t.leaves[usize::from(n.child)];
            out.extend((l.first..l.first + l.count).map(|q| q as usize));
        } else {
            stack.push(i + 1);
            stack.push(usize::from(n.child));
        }
    }
}

fn check(t: &KdTerrain) -> Value {
    let mut bounds_bad = 0usize;
    let mut degenerate = 0usize;
    for q in &t.quads {
        let vs: Vec<[f32; 3]> = q.v.iter().map(|i| t.vertices[usize::from(*i)]).collect();
        let (lo, hi) = t.quad_bounds(q);
        for a in 0..3 {
            let min = vs.iter().map(|v| v[a]).fold(f32::INFINITY, f32::min);
            let max = vs.iter().map(|v| v[a]).fold(f32::NEG_INFINITY, f32::max);
            if lo[a] != min || hi[a] != max {
                bounds_bad += 1;
                break;
            }
        }
        let tri = |a: [f32; 3], b: [f32; 3], c: [f32; 3]| {
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let w = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
            (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt()
        };
        if tri(vs[2], vs[1], vs[0]) == 0.0 || (q.v[2] != q.v[3] && tri(vs[0], vs[3], vs[2]) == 0.0) {
            degenerate += 1;
        }
    }
    let mut hits = vec![0u32; t.quads.len()];
    let mut outside_leaf = 0usize;
    for l in &t.leaves {
        for qi in l.first..l.first + l.count {
            hits[qi as usize] += 1;
            let (lo, hi) = t.quad_bounds(&t.quads[qi as usize]);
            if (0..3).any(|a| lo[a] < l.min[a] || hi[a] > l.max[a]) {
                outside_leaf += 1;
            }
        }
    }
    let unlisted = hits.iter().filter(|h| **h == 0).count();
    let multi = hits.iter().filter(|h| **h > 1).count();
    let (mut near_bad, mut far_bad) = (0usize, 0usize);
    for (i, n) in t.nodes.iter().enumerate() {
        if n.axis == 3 {
            continue;
        }
        let a = usize::from(n.axis);
        let (mut near, mut far) = (Vec::new(), Vec::new());
        subtree_quads(t, i + 1, &mut near);
        subtree_quads(t, usize::from(n.child), &mut far);
        near_bad += near.iter().filter(|q| t.quad_bounds(&t.quads[**q]).0[a] < n.near_min).count();
        far_bad += far.iter().filter(|q| t.quad_bounds(&t.quads[**q]).1[a] > n.far_max).count();
    }
    let mut classes: BTreeMap<String, usize> = BTreeMap::new();
    let mut masks: BTreeMap<String, usize> = BTreeMap::new();
    let mut tris = 0usize;
    for (qi, q) in t.quads.iter().enumerate() {
        tris += if q.v[2] == q.v[3] { 1 } else { 2 };
        if let Some(s) = t.surface(qi) {
            *classes.entry(s.class.to_string()).or_default() += 1;
            *masks.entry(format!("{:#06x}", s.mask)).or_default() += 1;
        }
    }
    let errors = bounds_bad + outside_leaf + unlisted + multi + near_bad + far_bad;
    json!({"version": t.version, "vertices": t.vertices.len(), "quads": t.quads.len(), "triangles": tris,
        "nodes": t.nodes.len(), "leaves": t.leaves.len(), "surfaces": t.surfaces,
        "quad_classes": classes, "quad_masks": masks,
        "checks": {"bounds_word_mismatch": bounds_bad, "degenerate_quads": degenerate, "outside_leaf": outside_leaf,
            "unlisted_quads": unlisted, "quads_in_several_leaves": multi, "near_bound_violations": near_bad,
            "far_bound_violations": far_bad},
        "errors": errors})
}

pub fn run(source: &GameSource, out: Option<&str>) -> Result<()> {
    let mut scenes: Vec<String> =
        source.unique_entries().map(|e| e.entry.path.clone()).filter(|p| p.to_ascii_lowercase().ends_with(".gsc")).collect();
    scenes.sort();
    scenes.dedup();
    let (mut rows, mut meshes, mut errors, mut parse_errors, mut quads, mut static_quads) = (Vec::new(), 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut classes: BTreeMap<String, usize> = BTreeMap::new();
    let mut edge_words = 0usize;
    let mut unsupported: Vec<String> = Vec::new();
    for s in &scenes {
        let data = source.read(s)?;
        let parsed = kd_terrain::parse(&data).and_then(|m| Ok((m, dyno::parse(&data)?)));
        match parsed {
            Ok((Some(m), Some(block))) => {
                let mut static_kinds: BTreeMap<String, usize> = BTreeMap::new();
                let mut static_meshes = Vec::new();
                for p in block.primitives.iter().filter(|p| p.body.is_none()) {
                    *static_kinds.entry(format!("kind{}", p.kind)).or_default() += 1;
                    if p.kind == 5 {
                        static_meshes.extend(p.mesh.map(|x| (usize::from(x), p.matrix)));
                    }
                }
                let mut mesh_rows = Vec::new();
                for (k, t) in m.table.iter().chain(m.static_shape.iter()).enumerate() {
                    meshes += 1;
                    quads += t.quads.len();
                    edge_words += t.edges.iter().filter(|e| **e != 0).count();
                    let mut row = check(t);
                    errors += row["errors"].as_u64().unwrap_or(0) as usize;
                    let is_static = static_meshes.iter().any(|(i, _)| *i == k) || k == m.table.len();
                    if is_static {
                        static_quads += t.quads.len();
                        for (c, v) in row["quad_classes"].as_object().into_iter().flatten() {
                            *classes.entry(c.clone()).or_default() += v.as_u64().unwrap_or(0) as usize;
                        }
                    }
                    let nonzero_edges = t.edges.iter().filter(|e| **e != 0).count();
                    row["mesh"] = json!(k);
                    row["static"] = json!(is_static);
                    row["edge_words"] = json!(t.edges.len());
                    row["nonzero_edge_words"] = json!(nonzero_edges);
                    let mut bits: BTreeMap<String, usize> = BTreeMap::new();
                    for e in &t.edges {
                        *bits.entry(format!("{:#04x}", e & 0xff)).or_default() += 1;
                    }
                    row["edge_low_bytes"] = json!(bits);
                    // Small props keep only the summary.
                    if !is_static {
                        row.as_object_mut().map(|o| o.remove("surfaces"));
                    }
                    mesh_rows.push(row);
                }
                rows.push(json!({"scene": s, "dyno_version": block.version, "static_primitives": static_kinds,
                    "static_meshes": static_meshes.iter().map(|(i, mtx)| json!({"mesh": i, "matrix": mtx})).collect::<Vec<_>>(),
                    "static_shape": m.static_shape.is_some(), "meshes": mesh_rows}));
            }
            Ok(_) => rows.push(json!({"scene": s, "dyno": null})),
            // Scenes the NU20 scene opener cannot read at all (the spline-only scenes) are listed,
            // not failed: they carry no dynamics block for the opener to reach.
            Err(e) if e.contains("metadata pointer outside region") && kd_terrain::parse(&data).is_err() && s.to_ascii_lowercase().contains("splines") => {
                unsupported.push(s.clone());
                rows.push(json!({"scene": s, "unsupported_scene": e}));
            }
            Err(e) => {
                parse_errors += 1;
                rows.push(json!({"scene": s, "error": e}));
            }
        }
    }
    let report = json!({"executable_sha256": tf_source::EXE_SHA256, "scenes": scenes.len(), "meshes": meshes,
        "quads": quads, "static_quads": static_quads, "static_quad_classes": classes, "nonzero_edge_words": edge_words,
        "check_errors": errors, "parse_errors": parse_errors, "unsupported_scenes": unsupported, "rows": rows});
    println!(
        "terrain-census: {} scenes, {meshes} kind-5 meshes, {quads} quads ({static_quads} static), static classes {classes:?}, {edge_words} non-zero edge words, {errors} check errors, {parse_errors} parse errors, unsupported {unsupported:?}",
        scenes.len()
    );
    if let Some(path) = out {
        std::fs::write(path, serde_json::to_vec_pretty(&report)?)?;
    }
    anyhow::ensure!(errors == 0 && parse_errors == 0, "terrain census found errors");
    Ok(())
}
