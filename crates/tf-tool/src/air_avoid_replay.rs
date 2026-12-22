//! `air-avoid-replay <native-air-avoid.json>`: tf_core::flight::ai_avoid against every call of the AI-10 emulator
//! oracle (research/notes/native_air_avoid_oracle.py: the game's own 0x42bd10 under Unicorn). Each row's `in` state
//! and the recorded sweep result (hit, out+0, out+0x20) are fed in; the request (origin, direction, length, radius)
//! and the `out` P, climb, timer (and V on hits) must match bit for bit.
use anyhow::{Context, Result, anyhow};
use tf_core::flight::{AirState, ai_avoid};
use tf_core::glam::Vec3;

fn v3(v: &serde_json::Value) -> Vec3 {
    let a = |i: usize| v.get(i).and_then(|x| x.as_f64()).unwrap_or(f64::NAN) as f32;
    Vec3::new(a(0), a(1), a(2))
}

fn f(v: &serde_json::Value) -> f32 {
    v.as_f64().unwrap_or(f64::NAN) as f32
}

fn same(a: f32, b: f32) -> bool {
    a.to_bits() == b.to_bits() || (a == 0.0 && b == 0.0)
}

fn same3(a: Vec3, b: Vec3) -> bool {
    same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z)
}

pub fn run(path: &str) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: serde_json::Value = serde_json::from_str(&text)?;
    let (mut calls, mut failures) = (0usize, Vec::new());
    for s in d["scenarios"].as_array().ok_or_else(|| anyhow!("no scenarios"))? {
        let name = s["name"].as_str().unwrap_or("?");
        for (k, r) in s["rows"].as_array().ok_or_else(|| anyhow!("{name}: no rows"))?.iter().enumerate() {
            let (i, o, ret, call) = (&r["in"], &r["out"], &r["sweep_return"], &r["sweep_call"]);
            let mut st = AirState::from_native(v3(&i["P"]), v3(&i["V"]), Vec3::Z, 0.0, 0.0);
            st.previous_position = v3(&i["P_prev"]);
            st.climb_smooth = f(&i["climb_2b0"]);
            st.avoid_timer = f(&i["timer_328"]);
            let hit = ret["hit"].as_bool() == Some(true);
            let result = hit.then(|| (f(&ret["out_0"]), v3(&ret["out_20"])));
            // The oracle's `hit` already applies 0x61fe60's strict d < len; ai_avoid re-applies it (same answer).
            let req = ai_avoid(&mut st, f(&r["dt"]), |_| result);
            calls += 1;
            let mut bad = Vec::new();
            if !same3(req.origin, v3(&call["origin"])) {
                bad.push("origin");
            }
            if !same3(req.dir, v3(&call["dir"])) {
                bad.push("dir");
            }
            if !same(req.len, f(&call["len_20"])) {
                bad.push("len");
            }
            if !same(req.radius, f(&call["radius_2c"])) {
                bad.push("radius");
            }
            if !same3(st.position, v3(&o["P"])) {
                bad.push("P");
            }
            if !same(st.climb_smooth, f(&o["climb_2b0"])) {
                bad.push("climb");
            }
            if !same(st.avoid_timer, f(&o["timer_328"])) {
                bad.push("timer");
            }
            if hit && !same3(st.velocity, v3(&o["V"])) {
                bad.push("V");
            }
            if !bad.is_empty() {
                failures.push(format!("{name}[{k}]: {bad:?} P {:?} vs {:?}, climb {} vs {}", st.position, v3(&o["P"]), st.climb_smooth, f(&o["climb_2b0"])));
            }
        }
    }
    for f in failures.iter().take(12) {
        println!("FAIL {f}");
    }
    println!("AIR-AVOID-REPLAY passed={} calls={calls} failures={}", failures.is_empty() && calls > 0, failures.len());
    if failures.is_empty() && calls > 0 { Ok(()) } else { Err(anyhow!("{} of {calls} calls differ", failures.len())) }
}
