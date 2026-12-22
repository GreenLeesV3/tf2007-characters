//! `pose-replay <capture.json> [model]`: the port's pose composition (tf_core::pose) on the native inputs captured
//! live from 0x577050 (research/scripts/frida_pose.js: sampled rows, node flags, the actor root callback) against
//! the native output matrices (ANIM-3). The rig (bind, record, parents) comes from the model file
//! (default chars\bumblebee\robot_pc.ghg). Native outputs are row-vector, native frame; the port's world matrices
//! are column-vector in the lab frame (z mirrored), so a native M compares as F M^T F.
use anyhow::{Context, Result, anyhow};
use tf_core::glam::Mat4;
use tf_source::GameSource;

pub fn run(source: &GameSource, capture: &str, model: &str) -> Result<()> {
    let text = std::fs::read_to_string(capture).with_context(|| capture.to_string())?;
    let calls: Vec<serde_json::Value> = serde_json::from_str(&text)?;
    let m = tf_formats::nu20::parse(&source.read(model)?).map_err(|e| anyhow!(e))?;
    let bind: Vec<[f32; 16]> = m.bones.iter().map(|b| b.bind_local).collect();
    let record: Vec<[f32; 16]> = m.bones.iter().map(|b| b.record_matrix).collect();
    let parents: Vec<Option<usize>> = m.bones.iter().map(|b| b.parent).collect();
    let f = Mat4::from_scale(tf_core::glam::Vec3::new(1.0, 1.0, -1.0));
    let mut worst = (0.0f32, 0usize, 0usize);
    let mut per_call = Vec::new();
    for (k, c) in calls.iter().enumerate() {
        let raw: Vec<Vec<f32>> = c["rows"]
            .as_array()
            .ok_or_else(|| anyhow!("call {k}: no rows"))?
            .iter()
            .map(|r| r.as_array().unwrap().iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect())
            .collect();
        let flags: Vec<u8> = c["flags"].as_array().unwrap().iter().map(|x| x.as_u64().unwrap_or(0) as u8).collect();
        // The actor root callback (0x437880) clears the first evaluated local root translation (pose.rs).
        let callback = c["callback"].as_str().is_some_and(|s| s != "0x0");
        let quaternion = c["ctx6"].as_u64().unwrap_or(0) != 0;
        let pose = if quaternion {
            // Context byte +6 set: the quaternion evaluator 0x5769a0 on the full 12-float rows.
            let rows: Vec<[f32; 12]> = raw.iter().map(|v| std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0))).collect();
            tf_core::pose::compose_pose_quaternion(&parents, &flags, &rows, callback)
        } else {
            let rows: Vec<[f32; 9]> = raw
                .iter()
                .map(|v| if v.len() >= 12 { [v[0], v[1], v[2], v[4], v[5], v[6], v[8], v[9], v[10]] } else { std::array::from_fn(|i| v[i]) })
                .collect();
            tf_core::pose::compose_pose_with_root_callback(&bind, &record, &parents, &flags, &rows, callback)
        }
        .map_err(|e| anyhow!("call {k}: {e}"))?;
        let outputs = c["outputs"].as_array().unwrap();
        let mut call_worst = (0.0f32, 0usize);
        for (b, o) in outputs.iter().enumerate().take(pose.world.len()) {
            let v: Vec<f32> = o.as_array().unwrap().iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect();
            // Native row-vector memory = column-vector column order: from_cols_array gives the column-vector form.
            let native = Mat4::from_cols_array(&v.try_into().map_err(|_| anyhow!("bad matrix"))?);
            let expected = f * native * f;
            let got = pose.world[b];
            let d = (expected - got).to_cols_array().iter().fold(0.0f32, |a, x| a.max(x.abs()));
            if k == 0 && std::env::var("POSE_DEBUG").is_ok() {
                println!("bone {b:2} parent {:?} flag {:3} d {d:.4} native t {:?} port t {:?}", parents[b], flags.get(b).copied().unwrap_or(0),
                    expected.w_axis.truncate().to_array().map(|x| (x * 1000.0).round() / 1000.0), got.w_axis.truncate().to_array().map(|x| (x * 1000.0).round() / 1000.0));
            }
            if d > call_worst.0 {
                call_worst = (d, b);
            }
            if d > worst.0 {
                worst = (d, k, b);
            }
        }
        per_call.push(call_worst);
    }
    for (k, (d, b)) in per_call.iter().enumerate() {
        println!("call {k:2}: max |native - port| {d:.3e} (bone {b})");
    }
    println!("{} calls, {} bones: worst {:.3e} at call {} bone {}", calls.len(), m.bones.len(), worst.0, worst.1, worst.2);
    Ok(())
}
