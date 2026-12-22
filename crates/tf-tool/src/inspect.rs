//! Private model inspection: materials, texture bindings, layers and per-mesh vertex
//! colour statistics, with optional DDS export for local review. Output paths must be
//! outside the source repository (research folder); nothing here is shipped.
use anyhow::{Result, ensure};
use serde_json::json;
use std::{fs, path::PathBuf};
use tf_source::GameSource;

pub fn model(source: &GameSource, path: &str, output: &str) -> Result<()> {
    let data = source.read(path)?;
    let model = tf_formats::nu20::parse(&data).map_err(anyhow::Error::msg)?;
    let output = PathBuf::from(output);
    ensure!(
        !output.components().any(|c| c.as_os_str() == "port"),
        "Inspection output must stay outside the source repository"
    );
    fs::create_dir_all(&output)?;
    let mut textures = Vec::new();
    for (index, texture) in model.textures.iter().enumerate() {
        if let Some(dds) = &texture.dds {
            fs::write(output.join(format!("texture-{index:03}.dds")), dds)?;
        }
        textures.push(json!({
            "index": index, "width": texture.width, "height": texture.height,
            "has_payload": texture.dds.is_some(), "cube_face_of": texture.cube_face_of,
            "id": texture.content_id.iter().map(|b| format!("{b:02x}")).collect::<String>(),
        }));
    }
    let materials = model
        .materials
        .iter()
        .enumerate()
        .map(|(index, m)| {
            json!({
                "index": index, "color": m.color, "base_texture": m.base_texture,
                "encoded": m.base_texture_encoded, "flags": m.base_texture_flags,
                "render_flags": format!("{:#010x}", m.render_flags), "alpha_mode": m.alpha_mode,
                "vertex_format": format!("{:#x}", m.vertex_format),
            })
        })
        .collect::<Vec<_>>();
    let meshes = model
        .meshes
        .iter()
        .enumerate()
        .map(|(index, mesh)| {
            let n = mesh.colors.len().max(1) as f32;
            let mut mean = [0.0f32; 4];
            let mut min = [f32::MAX; 4];
            let mut max = [f32::MIN; 4];
            for c in &mesh.colors {
                for k in 0..4 {
                    mean[k] += c[k] / n;
                    min[k] = min[k].min(c[k]);
                    max[k] = max[k].max(c[k]);
                }
            }
            json!({
                "index": index, "material": mesh.material_index, "vertices": mesh.positions.len(),
                "triangles": mesh.indices.len() / 3, "layer": mesh.layer_index,
                "layer_name": model.layers.get(mesh.layer_index),
                "rigid_bone": mesh.rigid_bone, "skinned": !mesh.joints.is_empty(),
                "colors": mesh.colors.len(), "color_mean": mean, "color_min": min, "color_max": max,
                "uv2": !mesh.uvs2.is_empty(),
            })
        })
        .collect::<Vec<_>>();
    let report = json!({
        "path": path, "bones": model.bones.len(), "layers": model.layers,
        "bone_names": model.bones.iter().map(|b| b.name.clone()).collect::<Vec<_>>(),
        "bone_parents": model.bones.iter().map(|b| b.parent).collect::<Vec<_>>(),
        "textures": textures, "materials": materials, "meshes": meshes,
    });
    fs::write(output.join("model.json"), serde_json::to_vec_pretty(&report)?)?;
    println!(
        "{path}: {} meshes, {} materials, {} textures, layers {:?}",
        model.meshes.len(),
        model.materials.len(),
        model.textures.len(),
        model.layers
    );
    Ok(())
}
