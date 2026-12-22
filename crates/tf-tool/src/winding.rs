//! Inside-out geometry audit: for every mesh of every character model and of the vehicle
//! wheel/light scene objects, compare each triangle's winding (geometric normal of the native
//! index order) with its averaged vertex normals. A model renders correctly when its meshes
//! agree with the dominant convention; a mesh whose triangles mostly disagree is drawn
//! inside-out by any loader that trusts the winding (or lit inside-out if it trusts normals).
//! Native culling per material is reported alongside (code 2 = two-sided).
use anyhow::Result;
use serde_json::{Value, json};
use std::fs;
use tf_source::GameSource;

#[derive(Default, Clone, Copy)]
struct Count {
    agree: usize,
    disagree: usize,
    degenerate: usize,
}

fn count(positions: &[[f32; 3]], normals: &[[f32; 3]], indices: &[u32]) -> Count {
    let mut c = Count::default();
    if normals.len() != positions.len() {
        return c;
    }
    let v = |i: u32| tf_core::glam::Vec3::from_array(positions[i as usize]);
    let n = |i: u32| tf_core::glam::Vec3::from_array(normals[i as usize]);
    for t in indices.chunks_exact(3) {
        if t.iter().any(|&i| i as usize >= positions.len()) {
            c.degenerate += 1;
            continue;
        }
        let geo = (v(t[1]) - v(t[0])).cross(v(t[2]) - v(t[0]));
        let avg = n(t[0]) + n(t[1]) + n(t[2]);
        let d = geo.dot(avg);
        if geo.length_squared() < 1e-14 || avg.length_squared() < 1e-8 {
            c.degenerate += 1;
        } else if d > 0.0 {
            c.agree += 1;
        } else {
            c.disagree += 1;
        }
    }
    c
}

pub fn audit(source: &GameSource, output: &str) -> Result<()> {
    let catalog = tf_source::catalog::inspect(source)?;
    let mut models = Vec::new();
    let mut flagged = Vec::new();
    let (mut total_agree, mut total_disagree) = (0usize, 0usize);
    let mut seen = std::collections::BTreeSet::new();
    for c in &catalog.characters {
        if c.is_human() {
            continue;
        }
        let (Some(dir), Some(object)) = (&c.directory, &c.object) else { continue };
        let Some(stem) = object.to_ascii_lowercase().strip_suffix(".ghg").map(str::to_owned) else { continue };
        let path = format!("{dir}\\{stem}_pc.ghg");
        if !seen.insert(path.to_ascii_lowercase()) {
            continue;
        }
        let Ok(bytes) = source.read(&path) else { continue };
        let Ok(model) = tf_formats::nu20::parse(&bytes) else { continue };
        let mut meshes = Vec::new();
        for (i, m) in model.meshes.iter().enumerate() {
            let k = count(&m.positions, &m.normals, &m.indices);
            total_agree += k.agree;
            total_disagree += k.disagree;
            let cull = m.material_index.and_then(|i| model.materials.get(i)).map(|mat| mat.cull_mode);
            let row = json!({"mesh": i, "agree": k.agree, "disagree": k.disagree, "degenerate": k.degenerate,
                "cull": cull, "layer": m.layer_index, "triangles": m.indices.len() / 3});
            if k.disagree > k.agree && k.disagree >= 4 {
                flagged.push(json!({"model": path, "character": c.name, "mesh": row.clone()}));
            }
            meshes.push(row);
        }
        models.push(json!({"model": path, "character": c.name, "meshes": meshes}));
    }
    // Vehicle scene objects drawn by the lab (wheels and lights).
    let mut scene = Vec::new();
    let names = ["BumbleBeeCar", "BumbleBee07Car", "BarricadeCar", "OptimusPrimeCar", "G1OptimusPrimeCar", "JazzCar",
        "IronhideVeh", "BoneCrusherCar", "DroneDefaultCar", "DroneForkliftCar", "DroneCementCar", "DroneArmouredCarCar",
        "DronePickupTruckCar", "DroneTowTruckCar", "RatchetCar"];
    let mut skins = std::collections::BTreeSet::new();
    for name in names {
        let Some(d) = tf_core::vehicle_dress::for_vehicle(name) else { continue };
        if let Some(w) = d.wheel_skin {
            skins.insert(w);
        }
        if let Some(l) = tf_core::vehicle_dress::lights(d.native_type) {
            skins.extend([l.brake, l.reverse, l.head, l.back].into_iter().flatten());
        }
    }
    for skin in skins {
        for level in ["city", "tranquility2", "airbase", "qatar", "hooverint", "cybertron"] {
            let Ok(Some(found)) = tf_source::scenes::resolve_skin(source, level, skin, tf_core::vehicle_dress::Detail::High) else {
                continue;
            };
            let mut meshes = Vec::new();
            for (i, m) in found.object.meshes.iter().enumerate() {
                let k = count(&m.positions, &m.normals, &m.indices);
                let row = json!({"mesh": i, "agree": k.agree, "disagree": k.disagree, "has_normals": m.normals.len() == m.positions.len()});
                if k.disagree > k.agree && k.disagree >= 4 {
                    flagged.push(json!({"scene_skin": skin, "level": level, "mesh": row.clone()}));
                }
                meshes.push(row);
            }
            scene.push(json!({"skin": skin, "level": level, "model": found.model_name, "meshes": meshes}));
            break;
        }
    }
    let report: Value = json!({
        "convention": "agree = geometric normal of the native index order points with the vertex normals",
        "totals": {"agree": total_agree, "disagree": total_disagree},
        "flagged": flagged, "models": models, "scene_objects": scene,
    });
    fs::write(output, serde_json::to_vec_pretty(&report)?)?;
    println!(
        "winding: {} models, triangles agree {} disagree {}; {} flagged meshes",
        report["models"].as_array().map_or(0, Vec::len),
        total_agree,
        total_disagree,
        report["flagged"].as_array().map_or(0, Vec::len)
    );
    for f in report["flagged"].as_array().into_iter().flatten().take(40) {
        println!("  {f}");
    }
    Ok(())
}
