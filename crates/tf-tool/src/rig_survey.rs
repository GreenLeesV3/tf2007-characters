//! Rig measurements for the labelled extensions (Sector7Drone tuning donor, Ratchet retarget):
//! model size from skinned vertices and bind-world bones, and a by-name bone comparison of two rigs
//! (bind / record rotation agreement, bone lengths) plus the node flags their clips carry.
use anyhow::{Result, ensure};
use serde_json::json;
use tf_source::GameSource;

type M = [f32; 16];

/// Column-major product a * b.
fn mul(a: &M, b: &M) -> M {
    let mut r = [0.0; 16];
    for c in 0..4 {
        for row in 0..4 {
            r[c * 4 + row] = (0..4).map(|k| a[k * 4 + row] * b[c * 4 + k]).sum();
        }
    }
    r
}

fn translation(m: &M) -> [f32; 3] {
    [m[12], m[13], m[14]]
}

/// Angle (degrees) between the rotation parts of two matrices (columns normalised).
fn rotation_angle(a: &M, b: &M) -> f32 {
    let col = |m: &M, c: usize| {
        let v = [m[c * 4], m[c * 4 + 1], m[c * 4 + 2]];
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-9);
        [v[0] / l, v[1] / l, v[2] / l]
    };
    // trace(A^T B) = sum of column dot products.
    let trace: f32 = (0..3).map(|c| {
        let (x, y) = (col(a, c), col(b, c));
        x[0] * y[0] + x[1] * y[1] + x[2] * y[2]
    }).sum();
    ((trace - 1.0) / 2.0).clamp(-1.0, 1.0).acos().to_degrees()
}

fn stripped(name: &str) -> String {
    name.rsplit(':').next().unwrap_or(name).to_ascii_lowercase()
}

fn bind_world(model: &tf_formats::nu20::Model) -> Vec<M> {
    let mut world: Vec<M> = Vec::with_capacity(model.bones.len());
    for b in &model.bones {
        let w = match b.parent {
            Some(p) if p < world.len() => mul(&world[p], &b.bind_local),
            _ => b.bind_local,
        };
        world.push(w);
    }
    world
}

fn size(model: &tf_formats::nu20::Model) -> serde_json::Value {
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    let mut count = 0usize;
    for mesh in model.meshes.iter().filter(|m| m.rigid_bone.is_none() && !m.joints.is_empty()) {
        for p in &mesh.positions {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
            count += 1;
        }
    }
    let world = bind_world(model);
    let mut blo = [f32::MAX; 3];
    let mut bhi = [f32::MIN; 3];
    for w in &world {
        let t = translation(w);
        for i in 0..3 {
            blo[i] = blo[i].min(t[i]);
            bhi[i] = bhi[i].max(t[i]);
        }
    }
    json!({
        "bones": model.bones.len(), "skinned_vertices": count,
        "poi_map": model.poi_map.iter().map(|p| p.map(|i| {
            let poi = &model.pois[i];
            json!({"poi": i, "bone": poi.bone.map(|b| model.bones[b].name.clone()), "at": [poi.local[12], poi.local[13], poi.local[14]]})
        })).collect::<Vec<_>>(),
        "skin_min": lo, "skin_max": hi,
        "skin_height": if count > 0 { hi[1] - lo[1] } else { 0.0 },
        "bone_min": blo, "bone_max": bhi, "bone_height": bhi[1] - blo[1],
    })
}

fn model(source: &GameSource, path: &str) -> Result<tf_formats::nu20::Model> {
    tf_formats::nu20::parse(&source.read(path)?).map_err(anyhow::Error::msg)
}

/// `rig-survey size <model>...` or `rig-survey compare <target model> <donor model> [<target clip> <donor clip>]`.
pub fn run(source: &GameSource, args: &[String]) -> Result<()> {
    match args.first().map(String::as_str) {
        Some("size") => {
            let mut out = serde_json::Map::new();
            for path in &args[1..] {
                out.insert(path.clone(), size(&model(source, path)?));
            }
            println!("{}", serde_json::to_string_pretty(&out)?);
        }
        Some("compare") => {
            ensure!(args.len() >= 3, "compare <target model> <donor model> [<target clip> <donor clip>]");
            let (t, d) = (model(source, &args[1])?, model(source, &args[2])?);
            let clip = |i: usize| -> Result<Option<tf_formats::an3::Clip>> {
                Ok(match args.get(i) {
                    Some(p) => Some(tf_formats::an3::parse(&source.read(p)?).map_err(anyhow::Error::msg)?),
                    None => None,
                })
            };
            let (tc, dc) = (clip(3)?, clip(4)?);
            let (tw, dw) = (bind_world(&t), bind_world(&d));
            let names: Vec<String> = d.bones.iter().map(|b| stripped(&b.name)).collect();
            let mut rows = Vec::new();
            for (i, b) in t.bones.iter().enumerate() {
                let n = stripped(&b.name);
                let j = names.iter().position(|x| *x == n);
                let parent = |m: &tf_formats::nu20::Model, k: usize| m.bones[k].parent.map(|p| stripped(&m.bones[p].name));
                let len = |m: &M| {
                    let v = translation(m);
                    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
                };
                rows.push(json!({
                    "i": i, "name": n, "donor": j,
                    "same_parent": j.map(|j| parent(&t, i) == parent(&d, j)),
                    "bind_rot_deg": j.map(|j| rotation_angle(&b.bind_local, &d.bones[j].bind_local)),
                    "record_rot_deg": j.map(|j| rotation_angle(&b.record_matrix, &d.bones[j].record_matrix)),
                    "world_rot_deg": j.map(|j| rotation_angle(&tw[i], &dw[j])),
                    "len": len(&b.bind_local), "donor_len": j.map(|j| len(&d.bones[j].bind_local)),
                    "world_y": tw[i][13], "donor_world_y": j.map(|j| dw[j][13]),
                    "flag": tc.as_ref().and_then(|c| c.node_flags.get(i).copied()),
                    "donor_flag": j.and_then(|j| dc.as_ref().and_then(|c| c.node_flags.get(j).copied())),
                }));
            }
            println!("{}", serde_json::to_string_pretty(&json!({
                "target": args[1], "donor": args[2],
                "target_nodes": tc.as_ref().map(|c| c.node_count), "donor_nodes": dc.as_ref().map(|c| c.node_count),
                "target_bones": t.bones.len(), "donor_bones": d.bones.len(),
                "rows": rows,
            }))?);
        }
        _ => anyhow::bail!("rig-survey size <model>... | compare <target> <donor> [<target clip> <donor clip>]"),
    }
    Ok(())
}
