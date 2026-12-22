//! `kd-dump <scene> <special name> [out.json]`: one dynamic level body of a scene with its primitives (kind, raw
//! parameter bits, local matrix, mesh index) and every kind-5 mesh it uses (the KdTerrain tables as parsed), for the
//! private emulator oracles that build the body through the game's own loader (research/notes/native_rigid_suite.py).
use anyhow::{Context, Result, anyhow};
use serde_json::json;
use tf_formats::nu20::{dyno, kd_terrain};
use tf_source::GameSource;

pub fn run(source: &GameSource, scene: &str, name: &str, out: Option<&str>) -> Result<()> {
    let data = source.read(scene)?;
    let block = dyno::parse(&data).map_err(|e| anyhow!(e))?.context("no dynamics block")?;
    let meshes = kd_terrain::parse(&data).map_err(|e| anyhow!(e))?.context("no kd meshes")?;
    let i = block.find(name).with_context(|| format!("no body named {name}"))?;
    let body = &block.bodies[i];
    let mut prims = Vec::new();
    let mut used = Vec::new();
    for p in block.body_primitives(i) {
        if p.kind == 5 {
            if let Some(k) = p.mesh {
                used.push(k);
            }
        }
        prims.push(json!({
            "kind": p.kind, "params_bits": p.params.map(f32::to_bits), "matrix": p.matrix.map(|m| block.matrices[usize::from(m)].map(f32::to_bits)),
            "mesh": p.mesh,
        }));
    }
    used.sort_unstable();
    used.dedup();
    let mesh_json: Vec<_> = used.iter().map(|&k| json!({"index": k, "terrain": meshes.table[usize::from(k)]})).collect();
    let report = json!({
        "scene": scene, "name": name, "body": i, "mass_bits": body.mass.to_bits(), "flags": body.flags,
        "primitives": prims, "meshes": mesh_json,
    });
    let text = serde_json::to_string(&report)?;
    match out {
        Some(p) => std::fs::write(p, text)?,
        None => println!("{text}"),
    }
    println!("KD-DUMP {name}: {} primitives, meshes {:?}", report["primitives"].as_array().map_or(0, Vec::len), used);
    Ok(())
}
