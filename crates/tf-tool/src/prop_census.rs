//! `prop-census [level] [json]`: where every PhysObjType of a level gets its collision shape.
//!
//! The prop manager (0x4f61f0) looks each PhysObjType's SpecialName up among the rigid bodies the
//! level loader made from the scenes' dynamics blocks (0x621d10, case-insensitive); a match
//! becomes the prop's template (a compound body: shape list of boxes / capsules / spheres, mass rules of
//! `CompoundDesc::level_prop`), anything else uses the prop pool's box sized from Size
//! (`BoxDesc::prop`). Both platforms are listed: CURRGEN scenes with physobjtypes.ini, NEXTGEN
//! scenes with physobjtypes_ng.ini [INFERRED pairing: the _NG names sit next to each other in
//! the executable; the NEXTGEN scene list is used when ModelHighRes is set].
use anyhow::Result;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use tf_core::physics::{BoxDesc, ChildShape, CompoundDesc, Primitive, PrimitiveKind, World, WorldConfig};
use tf_core::vehicle_dress::Detail;
use tf_formats::nu20::dyno::{self, DynoBlock};
use tf_source::GameSource;

/// The level body `i` of `block` as the port's primitives (record order, local matrices).
pub fn body_primitives(block: &DynoBlock, i: usize) -> Vec<Result<Primitive, u8>> {
    block
        .body_primitives(i)
        .map(|p| {
            let kind = PrimitiveKind::from_record(p.kind, p.params).ok_or(p.kind)?;
            Ok(Primitive { kind, local: p.matrix.map(|m| block.matrices[usize::from(m)]), mesh: p.mesh })
        })
        .collect()
}

fn r6(x: f32) -> f64 {
    (f64::from(x) * 1e6).round() / 1e6
}
fn v6(v: &[f32]) -> Vec<f64> {
    v.iter().map(|x| r6(*x)).collect()
}

pub fn run(source: &GameSource, level: &str, out: Option<&str>) -> Result<()> {
    let mut report = Vec::new();
    for (detail, platform, ini) in [
        (Detail::Low, "CURRGEN", "physobjtypes.ini"),
        (Detail::High, "NEXTGEN", "physobjtypes_ng.ini"),
    ] {
        let (scenes, missing) = tf_source::scenes::scene_paths(source, level, detail)?;
        let mut blocks: Vec<(String, DynoBlock)> = Vec::new();
        let mut mesh_tables: Vec<Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>>> = Vec::new();
        let mut scene_rows = Vec::new();
        for s in &scenes {
            let data = source.read(s)?;
            let block = dyno::parse(&data).map_err(|e| anyhow::anyhow!("{s}: {e}"))?;
            match block {
                Some(b) => {
                    let mut kinds: BTreeMap<String, usize> = BTreeMap::new();
                    for p in &b.primitives {
                        let owner = if p.body.is_some() { "body" } else { "static" };
                        *kinds.entry(format!("kind{}_{owner}", p.kind)).or_default() += 1;
                    }
                    scene_rows.push(json!({"scene": s, "version": b.version, "bodies": b.bodies.len(),
                        "dynamic_bodies": b.bodies.iter().filter(|x| x.flags & 1 != 0).count(),
                        "primitives": b.primitives.len(), "matrices": b.matrices.len(), "primitive_kinds": kinds}));
                    blocks.push((s.clone(), b));
                    let meshes = tf_formats::nu20::kd_terrain::parse(&data).map_err(|e| anyhow::anyhow!("{s}: {e}"))?;
                    mesh_tables.push(meshes.map(|m| m.table.into_iter().map(std::sync::Arc::new).collect()).unwrap_or_default());
                }
                None => scene_rows.push(json!({"scene": s, "dyno": null})),
            }
        }
        let path = format!("levels\\{}\\{ini}", level.to_ascii_lowercase());
        // A level may ship one platform's list only: that platform is reported as missing, not fatal.
        let Ok(bytes) = source.read(&path) else {
            report.push(json!({"platform": platform, "physobjtypes": path, "missing": true, "scenes": scene_rows}));
            continue;
        };
        let text = String::from_utf8_lossy(&bytes).into_owned();
        let types = tf_core::pickup::parse_physobj_types(&text);
        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
        let mut rows = Vec::new();
        let mut matched_bodies = std::collections::BTreeSet::new();
        for t in &types {
            let hits: Vec<(usize, usize)> = blocks
                .iter()
                .enumerate()
                .filter_map(|(k, (_, b))| b.find(&t.name).map(|i| (k, i)))
                .collect();
            // Dynamic bodies only (flag 0x1: the loader gives them a rigid body; 0x4f61f0 needs one).
            let hit = hits.iter().copied().find(|&(k, i)| blocks[k].1.bodies[i].flags & 1 != 0);
            let row = match hit {
                None => {
                    *counts.entry("pool_box".into()).or_default() += 1;
                    let d = BoxDesc::prop(t.size.to_array(), t.mass);
                    let mut w = World::new(WorldConfig::default());
                    let id = w.add_box(&d);
                    json!({"name": t.name, "global_id": t.global_id, "source": "pool_box", "mass": t.mass,
                        "half_extents": v6(&d.half_extents), "inv_inertia": v6(&w.body(id).inv_inertia),
                        "rigid_flags": d.rigid_flags})
                }
                Some((k, i)) => {
                    matched_bodies.insert((k, i));
                    let (scene, b) = (&blocks[k].0, &blocks[k].1);
                    let body = &b.bodies[i];
                    let prims = body_primitives(b, i);
                    let raw: Vec<Value> = b
                        .body_primitives(i)
                        .map(|p| json!({"kind": p.kind, "params": v6(&p.params),
                            "local": p.matrix.map(|m| v6(&b.matrices[usize::from(m)]))}))
                        .collect();
                    let unknown = prims.iter().find_map(|p| p.as_ref().err().copied());
                    let built = match unknown {
                        Some(k) => Err(format!("unknown primitive kind {k}")),
                        None => {
                            let p: Vec<Primitive> = prims.into_iter().map(|p| p.expect("checked")).collect();
                            CompoundDesc::level_prop_with_meshes(&p, body.mass, t.mass, &mesh_tables[k]).map_err(|e| format!("{e:?}"))
                        }
                    };
                    let base = json!({"name": t.name, "global_id": t.global_id, "scene": scene, "body": i,
                        "record_mass": body.mass, "physobj_mass": t.mass, "record_flags": body.flags,
                        "record_special": body.special, "size": v6(&t.size.to_array()),
                        "duplicates": hits.len(), "primitives": raw});
                    match built {
                        Ok(d) => {
                            let capsules = d.children.iter().filter(|c| matches!(c.shape, ChildShape::Capsule(_))).count();
                            let spheres = d.children.iter().filter(|c| matches!(c.shape, ChildShape::Sphere(_))).count();
                            let meshes = d.children.iter().filter(|c| matches!(c.shape, ChildShape::Mesh(_))).count();
                            let key = if meshes > 0 {
                                "compound_with_meshes"
                            } else if spheres > 0 {
                                "compound_with_spheres"
                            } else if capsules > 0 {
                                "compound_with_capsules"
                            } else {
                                "compound_boxes"
                            };
                            *counts.entry(key.into()).or_default() += 1;
                            let children: Vec<Value> = d
                                .children
                                .iter()
                                .map(|c| match &c.shape {
                                    ChildShape::Box(s) => json!({"kind": "box", "half_extents": v6(&s.half),
                                        "local_translation": c.local.map(|l| v6(&l[12..15]))}),
                                    ChildShape::Capsule(s) => json!({"kind": "capsule", "radius": r6(s.radius),
                                        "half_length": r6(s.half_length), "local_translation": c.local.map(|l| v6(&l[12..15]))}),
                                    ChildShape::Sphere(s) => json!({"kind": "sphere", "radius": r6(s.radius),
                                        "local_translation": c.local.map(|l| v6(&l[12..15]))}),
                                    ChildShape::Mesh(s) => json!({"kind": "kd_mesh", "quads": d.meshes[s.mesh as usize].quads.len(),
                                        "local_bounds": [v6(&s.lo), v6(&s.hi)], "local_translation": c.local.map(|l| v6(&l[12..15]))}),
                                })
                                .collect();
                            let mut v = base;
                            v["source"] = json!(key);
                            v["children"] = json!(children);
                            v["mass"] = json!(d.mass);
                            v["inv_inertia"] = json!(v6(&d.inv_inertia));
                            v["com_offset"] = json!(v6(&d.com_offset));
                            v["rigid_flags"] = json!(d.rigid_flags);
                            v
                        }
                        Err(e) => {
                            *counts.entry(format!("unsupported: {}", e.split('(').next().unwrap_or(&e))).or_default() += 1;
                            let mut v = base;
                            v["source"] = json!("unsupported");
                            v["error"] = json!(e);
                            v
                        }
                    }
                }
            };
            rows.push(row);
        }
        let unused: Vec<Value> = blocks
            .iter()
            .enumerate()
            .flat_map(|(k, (s, b))| {
                let matched = &matched_bodies;
                b.bodies.iter().enumerate().filter(move |(i, x)| x.flags & 1 != 0 && !matched.contains(&(k, *i))).map(
                    move |(i, x)| json!({"scene": s, "body": i, "name": x.special_name, "flags": x.flags}),
                )
            })
            .collect();
        println!("{platform}: {} PhysObjTypes ({path}), scenes {}", types.len(), scenes.join(", "));
        for (k, v) in &counts {
            println!("  {k:<34} {v}");
        }
        println!("  dynamic level bodies without a PhysObjType: {}", unused.len());
        for r in &rows {
            if r["source"] != "pool_box" {
                let kids = r["children"].as_array().map_or(0, Vec::len);
                println!(
                    "    {:<28} {:<24} children {kids} mass {} inv_inertia {} com {}",
                    r["name"].as_str().unwrap_or(""),
                    r["source"].as_str().unwrap_or(""),
                    r["mass"],
                    r["inv_inertia"],
                    r["com_offset"]
                );
            }
        }
        report.push(json!({"platform": platform, "physobjtypes": path, "scenes": scene_rows,
            "missing_scenes": missing, "counts": counts, "types": rows, "unused_dynamic_bodies": unused}));
    }
    if let Some(path) = out {
        std::fs::write(path, serde_json::to_string_pretty(&json!({"level": level, "platforms": report}))?)?;
        println!("report: {path}");
    }
    Ok(())
}
