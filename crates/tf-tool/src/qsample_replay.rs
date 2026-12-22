//! `qsample-replay <capture.json> [clip-folder-prefix]`: the port's quaternion sampler (tf_core::quat_anim::sample
//! over tf_formats::an3::Clip::sample_source_keys) on the clip and time of each live 0x563b00 call
//! (research/scripts/frida_qsample.js) against the native rows (ANIM-3). The clip is found among the folder's
//! .an3 files (default chars\bumblebee\) by its header fields and first node flags; the time is tried as the
//! captured value and one more (the callers pass external frame - 1).
use anyhow::{Context, Result, anyhow};
use tf_source::GameSource;

pub fn run(source: &GameSource, capture: &str, prefix: &str) -> Result<()> {
    let text = std::fs::read_to_string(capture).with_context(|| capture.to_string())?;
    let calls: Vec<serde_json::Value> = serde_json::from_str(&text)?;
    let prefix = prefix.to_ascii_lowercase();
    let mut clips = Vec::new();
    for e in source.unique_entries() {
        let p = e.entry.path.to_ascii_lowercase();
        if p.starts_with(&prefix) && p.ends_with(".an3") && !p[prefix.len()..].contains('\\') {
            if let Ok(c) = tf_formats::an3::parse(&source.read(&e.entry.path)?) {
                clips.push((e.entry.path.clone(), c));
            }
        }
    }
    println!("{} clips under {prefix}", clips.len());
    let mut worst = 0.0f32;
    for (k, c) in calls.iter().enumerate() {
        let header: Vec<usize> = c["header"].as_array().unwrap().iter().map(|v| v.as_u64().unwrap_or(0) as usize).collect();
        let first: Vec<u8> = c["first_flags"].as_array().unwrap().iter().map(|v| v.as_u64().unwrap_or(0) as u8).collect();
        let frame = c["frame"].as_f64().unwrap_or(0.0) as f32;
        let rows: Vec<Vec<f32>> = c["rows"].as_array().unwrap().iter().map(|r| r.as_array().unwrap().iter().map(|v| v.as_f64().unwrap_or(0.0) as f32).collect()).collect();
        let start = c["start"].as_u64().unwrap_or(0) as usize;
        let mut best: Option<(f32, String, f32)> = None;
        for (path, clip) in &clips {
            let shape = [clip.node_count, clip.frame_count, clip.original_frame_count, usize::from(clip.first_frame)];
            if shape != [header[0], header[1], header[3], header[5]] || clip.node_flags.get(..first.len()) != Some(&first[..]) {
                continue;
            }
            for t in [frame, frame + 1.0] {
                let Ok((left, right, f)) = clip.sample_source_keys(t) else { continue };
                let port = tf_core::quat_anim::sample(&left, &right, f, &clip.node_flags).map_err(|e| anyhow!(e))?;
                let mut d = 0.0f32;
                for (i, native) in rows.iter().enumerate() {
                    let Some(p) = port.get(start + i) else { continue };
                    // Quaternions are compared up to sign.
                    let q = (4..8).map(|j| (p[j] - native[j]).abs()).fold(0.0, f32::max);
                    let qn = (4..8).map(|j| (p[j] + native[j]).abs()).fold(0.0, f32::max);
                    let ts = [0, 1, 2, 8, 9, 10].iter().map(|&j| (p[j] - native[j]).abs()).fold(0.0, f32::max);
                    d = d.max(q.min(qn)).max(ts);
                }
                if best.as_ref().is_none_or(|b| d < b.0) {
                    best = Some((d, path.clone(), t));
                }
            }
        }
        match best {
            Some((d, path, t)) => {
                worst = worst.max(d);
                println!("call {k:2}: frame {frame:8.3} -> {path} at {t:.3}: max |native - port| {d:.3e}");
            }
            None => println!("call {k:2}: frame {frame:8.3}: no clip with header {header:?}"),
        }
    }
    println!("worst {worst:.3e}");
    Ok(())
}
