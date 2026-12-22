//! `sweep-triangle-replay <native-sweep-triangle.json>`: tf_core::sweep::triangle against the CAM-2 emulator vectors
//! of the game's own 0x631320 (research/notes/native_sweep_triangle_oracle.py). Pass per vector: the hit flag equals
//! the native al, and on a hit the travel's bits equal hit+0x00 (camera.md "CAM-2 0x631320 vectors").
use anyhow::{Context, Result, anyhow};
use tf_core::glam::Vec3;

fn bits(v: &serde_json::Value) -> f32 {
    f32::from_bits(u32::from_str_radix(v.as_str().unwrap_or("7fc00000"), 16).unwrap_or(0x7fc0_0000))
}

fn v3(v: &serde_json::Value) -> Vec3 {
    Vec3::new(bits(&v[0]), bits(&v[1]), bits(&v[2]))
}

pub fn run(path: &str) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: serde_json::Value = serde_json::from_str(&text)?;
    let vectors = d["vectors"].as_array().ok_or_else(|| anyhow!("no vectors"))?;
    let (mut hits, mut failures) = (0usize, Vec::new());
    for (k, v) in vectors.iter().enumerate() {
        let (i, o) = (&v["input"], &v["output"]);
        let tri = [v3(&i["v0"]), v3(&i["v1"]), v3(&i["v2"])];
        let mode = i["mode"].as_u64().unwrap_or(2);
        let t = tf_core::sweep::triangle(v3(&i["origin"]), v3(&i["dir"]), bits(&i["len"]), bits(&i["radius"]), &tri, 1, mode & 8 != 0);
        let al = o["ret_al"].as_u64() == Some(1);
        hits += usize::from(al);
        let ok = match t {
            Some(t) => al && o["hit0"].as_str().is_some_and(|h| u32::from_str_radix(h, 16).ok() == Some(t.to_bits())),
            None => !al,
        };
        if !ok {
            failures.push(format!("vector {k}: port {t:?} native al {al} hit0 {}", o["hit0"]));
        }
    }
    for f in failures.iter().take(12) {
        println!("FAIL {f}");
    }
    println!("SWEEP-TRIANGLE-REPLAY passed={} vectors={} native_hits={hits} failures={}", failures.is_empty() && !vectors.is_empty(), vectors.len(), failures.len());
    if failures.is_empty() && !vectors.is_empty() { Ok(()) } else { Err(anyhow!("{} of {} vectors differ", failures.len(), vectors.len())) }
}
