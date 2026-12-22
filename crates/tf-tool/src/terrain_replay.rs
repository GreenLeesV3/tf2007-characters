//! `terrain-replay LIVE.jsonl SCENE [json]`: the port's character solver on a level's decoded static
//! meshes (StaticWorld::from_kd, character mask) against the live game's controller samples
//! (research/scripts/live_terrain.py). BumbleBee's capsule (TERRINFO profile r 1.65, half segment
//! 0.45375, centre offset 2.30375, margin 0.2).
//! - Rest: every live sample in contact, re-solved once in place with no horizontal motion, must
//!   keep its height, contact and the live ground normal.
//! - Motion: from each sample, the frames to the next one (GUI frame counter) are solved with the
//!   next sample's horizontal velocity (the wrapper restores the input X/Z velocity, so the live
//!   value is the frame's command) and dt = elapsed / frames; the result is compared with the next
//!   sample's centre. Sampling jitter (~1 ms) bounds the horizontal agreement to a few cm.
use anyhow::{Context, Result};
use tf_core::glam::Vec3;
use serde_json::{Value, json};
use std::sync::Arc;
use tf_core::mover::Profile;
use tf_core::solver::{self, CHARACTER_QUERY_MASK, Character, Log, Settings, StaticWorld};
use tf_formats::nu20::{dyno, kd_terrain};
use tf_source::GameSource;

fn v3(v: &Value) -> Option<Vec3> {
    let a = v.as_array()?;
    Some(Vec3::new(a.first()?.as_f64()? as f32, a.get(1)?.as_f64()? as f32, a.get(2)?.as_f64()? as f32))
}

pub fn world(source: &GameSource, scene: &str) -> Result<StaticWorld> {
    let data = source.read(scene)?;
    let m = kd_terrain::parse(&data).map_err(anyhow::Error::msg)?.context("no dynamics block")?;
    let block = dyno::parse(&data).map_err(anyhow::Error::msg)?.context("no dynamics block")?;
    let mut terrains = Vec::new();
    for p in block.primitives.iter().filter(|p| p.body.is_none() && p.kind == 5) {
        anyhow::ensure!(p.matrix.is_none(), "static mesh with a local matrix (not hosted)");
        terrains.push(Arc::new(m.table[usize::from(p.mesh.context("mesh")?)].clone()));
    }
    terrains.extend(m.static_shape.map(Arc::new));
    Ok(StaticWorld::from_kd(terrains, CHARACTER_QUERY_MASK))
}

pub fn run(source: &GameSource, live: &str, scene: &str, out: Option<&str>) -> Result<()> {
    let w = world(source, scene)?;
    let profile = Profile { radius: 1.65, half_segment: 0.45375, center_offset: 2.30375, margin: 0.2 };
    let settings = Settings::new(profile);
    let rows: Vec<Value> = std::fs::read_to_string(live)?.lines().map(serde_json::from_str).collect::<Result<_, _>>()?;
    let (mut rest_n, mut rest_dy_max, mut rest_contact_lost, mut rest_normal_max) = (0usize, 0f32, 0usize, 0f32);
    let mut rest_climb = 0usize;
    let (mut motion_n, mut err_h, mut err_v) = (0usize, Vec::new(), Vec::new());
    let (mut err_v_path, mut err_h_path): (Vec<f32>, Vec<f32>) = (Vec::new(), Vec::new());
    let mut worst = Vec::new();
    let mut per_sample = Vec::new();
    for pair in rows.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        let (Some(pa), Some(va), Some(pb), Some(vb)) = (v3(&a["centre"]), v3(&a["vel"]), v3(&b["centre"]), v3(&b["vel"])) else { continue };
        let fa = a["flags"].as_u64().unwrap_or(0) as u32;
        let mk = |p: Vec3, v: Vec3| {
            let mut c = Character::new(p, v, fa);
            c.misses = a["miss"].as_i64().unwrap_or(0) as i16;
            c.stuck = a["stuck"].as_i64().unwrap_or(0) as i16;
            c
        };
        // Rest (climbing samples, step-down disabled by the wall driver, are counted apart).
        if fa & solver::flags::CONTACT != 0 && fa & solver::flags::STEP_DOWN_DISABLED != 0 {
            rest_climb += 1;
        } else if fa & solver::flags::CONTACT != 0 {
            let mut c = mk(pa, Vec3::ZERO);
            let mut log = Log::default();
            solver::step::<f64>(&mut c, &settings, &w, 1.0 / 115.0, Vec3::ZERO, &mut log).map_err(anyhow::Error::msg)?;
            rest_n += 1;
            rest_dy_max = rest_dy_max.max((c.position.y - pa.y).abs());
            if c.flags & solver::flags::CONTACT == 0 {
                rest_contact_lost += 1;
            }
            if let Some(n) = v3(&a["normal"]) {
                rest_normal_max = rest_normal_max.max((c.ground_normal.truncate() - n).length());
            }
        }
        // Motion.
        let frames = b["frame"].as_i64().unwrap_or(0) - a["frame"].as_i64().unwrap_or(0);
        let elapsed = (b["t"].as_f64().unwrap_or(0.0) - a["t"].as_f64().unwrap_or(0.0)) as f32;
        if !(1..=8).contains(&frames) || elapsed <= 0.0 {
            continue;
        }
        let dt = elapsed / frames as f32;
        let solve = |dt: f32| -> Result<Character> {
            let mut c = mk(pa, Vec3::new(vb.x, va.y, vb.z));
            for _ in 0..frames {
                c.velocity.x = vb.x;
                c.velocity.z = vb.z;
                let mut log = Log::default();
                solver::step::<f64>(&mut c, &settings, &w, dt, Vec3::ZERO, &mut log).map_err(anyhow::Error::msg)?;
            }
            Ok(c)
        };
        let c = solve(dt)?;
        // Timing-free variant: dt from the live horizontal distance (moving samples only), so only
        // the height the solver finds along the same path is compared.
        let speed = Vec3::new(vb.x, 0.0, vb.z).length();
        let travelled = Vec3::new(pb.x - pa.x, 0.0, pb.z - pa.z).length();
        if speed > 2.0 && travelled > 0.01 {
            let c2 = solve(travelled / speed / frames as f32)?;
            err_v_path.push((c2.position.y - pb.y).abs());
            err_h_path.push(Vec3::new(c2.position.x - pb.x, 0.0, c2.position.z - pb.z).length());
        }
        motion_n += 1;
        let eh = Vec3::new(c.position.x - pb.x, 0.0, c.position.z - pb.z).length();
        let ev = (c.position.y - pb.y).abs();
        per_sample.push(json!({"t": a["t"], "frame": a["frame"], "frames": frames, "state": a["state"], "flags": fa, "flags_next": b["flags"],
            "flags_port": c.flags, "eh": eh, "ev": ev, "port": c.position.to_array(), "live": pb.to_array(), "start": pa.to_array(),
            "cmd": [vb.x, vb.z], "dt": dt}));
        err_h.push(eh);
        err_v.push(ev);
        if ev > 0.02 && worst.len() < 20 {
            worst.push(json!({"frame": a["frame"], "frames": frames, "dt": dt, "port": c.position.to_array(), "live": pb.to_array(),
                "flags_port": c.flags, "flags_live": b["flags"], "start": pa.to_array()}));
        }
    }
    let q = |v: &mut Vec<f32>, p: f64| -> f32 {
        if v.is_empty() {
            return 0.0;
        }
        v.sort_by(|a, b| a.total_cmp(b));
        v[((v.len() - 1) as f64 * p) as usize]
    };
    let report = json!({"live": live, "scene": scene, "triangles": w.triangles.len(),
        "rest": {"samples": rest_n, "max_dy": rest_dy_max, "contact_lost": rest_contact_lost, "max_normal_diff": rest_normal_max, "climbing_samples_skipped": rest_climb},
        "motion": {"samples": motion_n,
            "horizontal": {"median": q(&mut err_h, 0.5), "p95": q(&mut err_h, 0.95), "max": q(&mut err_h, 1.0)},
            "vertical": {"median": q(&mut err_v, 0.5), "p95": q(&mut err_v, 0.95), "max": q(&mut err_v, 1.0)},
            "path_timed": {"samples": err_v_path.len(), "vertical": {"median": q(&mut err_v_path, 0.5), "p95": q(&mut err_v_path, 0.95), "max": q(&mut err_v_path, 1.0)},
                "horizontal": {"median": q(&mut err_h_path, 0.5), "p95": q(&mut err_h_path, 0.95), "max": q(&mut err_h_path, 1.0)}}},
        "worst_vertical": worst, "samples": per_sample});
    println!("{}", serde_json::to_string_pretty(&json!({"rest": report["rest"], "motion": report["motion"], "worst": report["worst_vertical"].as_array().map(|w| w.iter().take(4).cloned().collect::<Vec<_>>())}))?);
    if let Some(path) = out {
        std::fs::write(path, serde_json::to_vec_pretty(&report)?)?;
    }
    Ok(())
}

/// `terrain-push SCENE X Y Z VX VZ SECONDS [MASK]`: BumbleBee's capsule centred at (X, Y, Z) on the level's static
/// meshes, driven at the horizontal velocity (VX, VZ) for SECONDS at 60 Hz (character mask unless MASK, hex).
/// Prints the start, the end and the frames in contact; a wall shows as the end short of start + v * t.
pub fn push(source: &GameSource, scene: &str, a: &[String]) -> Result<()> {
    anyhow::ensure!(a.len() == 6 || a.len() == 7, "terrain-push SCENE X Y Z VX VZ SECONDS [MASK]");
    let v: Vec<f32> = a[..6].iter().map(|s| s.parse::<f32>().with_context(|| s.clone())).collect::<Result<_>>()?;
    let mut w = world(source, scene)?;
    if let Some(m) = a.get(6) {
        w.query_mask = u16::from_str_radix(m.trim_start_matches("0x"), 16).with_context(|| m.clone())?;
    }
    let settings = Settings::new(Profile { radius: 1.65, half_segment: 0.45375, center_offset: 2.30375, margin: 0.2 });
    let start = Vec3::new(v[0], v[1], v[2]);
    let mut c = Character::new(start, Vec3::new(v[3], 0.0, v[4]), solver::flags::CONTACT);
    let frames = (v[5] * 60.0).round() as usize;
    let mut contact = 0;
    for _ in 0..frames {
        c.velocity.x = v[3];
        c.velocity.z = v[4];
        let mut log = Log::default();
        solver::step::<f64>(&mut c, &settings, &w, 1.0 / 60.0, Vec3::ZERO, &mut log).map_err(anyhow::Error::msg)?;
        contact += usize::from(c.flags & solver::flags::CONTACT != 0);
    }
    println!("{}", json!({"mask": format!("{:#06x}", w.query_mask), "start": start.to_array(), "end": c.position.to_array(),
        "free_end": (start + Vec3::new(v[3], 0.0, v[4]) * (frames as f32 / 60.0)).to_array(), "frames": frames, "contact_frames": contact}));
    Ok(())
}

