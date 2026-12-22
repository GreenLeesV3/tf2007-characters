//! The lab course autotest: run every lane and check the outcomes against the native suite.
use super::Harness;
use bevy::prelude::*;
use tf_bevy::{actor::Control, course::*};

/// Autotest timeline: per lane teleport, run forward, record.
pub const LANE_FRAMES: u32 = 220;
pub const FIRST_LANE: u32 = 100;
pub const END: u32 = FIRST_LANE + LANE_FRAMES * LANES.len() as u32 + 10;

pub fn drive(h: &Harness, keys: &mut ButtonInput<KeyCode>, control: &mut Control, results: &mut Vec<serde_json::Value>) {
    if h.frame == 60 {
        keys.press(KeyCode::Tab);
    }
    if h.frame == 61 {
        keys.release(KeyCode::Tab);
    }
    if h.frame < FIRST_LANE {
        return;
    }
    let lane = ((h.frame - FIRST_LANE) / LANE_FRAMES) as usize;
    let local = (h.frame - FIRST_LANE) % LANE_FRAMES;
    if lane >= LANES.len() {
        return;
    }
    match local {
        0 => control.teleport = Some(lane_origin(lane)),
        10 => {
            keys.press(KeyCode::KeyW);
            keys.press(KeyCode::ShiftLeft);
        }
        150 => keys.press(KeyCode::F12),
        151 => keys.release(KeyCode::F12),
        190 => {
            keys.release(KeyCode::KeyW);
            keys.release(KeyCode::ShiftLeft);
        }
        210 => {
            let foot = control.mover.map(|m| m.foot()).unwrap_or(control.position);
            let progress = (foot - lane_origin(lane)).dot(forward());
            results.push(serde_json::json!({
                "lane": LANES[lane], "foot_y": foot.y, "progress": progress,
                "peak_foot": control.jump_stats.peak_foot,
                "radius": control.mover.map(|m| m.profile.radius),
                "flags": control.mover.map(|m| m.flag_bits()),
            }));
        }
        _ => {}
    }
}

/// Expected outcomes from the native suite, for the BumbleBee-sized default capsule.
pub fn check(results: &[serde_json::Value]) -> Vec<String> {
    let mut failures = Vec::new();
    let get = |lane: &str, key: &str| {
        results
            .iter()
            .find(|r| r["lane"] == lane)
            .and_then(|r| r[key].as_f64())
            .unwrap_or(f64::NAN)
    };
    let radius = results.first().and_then(|r| r["radius"].as_f64()).unwrap_or(f64::NAN);
    let mut expect = |ok: bool, what: String| {
        if !ok {
            failures.push(what);
        }
    };
    // Peaks over the run: lanes are short enough that a running character crosses them.
    expect(get("ramp20", "peak_foot") > 6.0, format!("20 deg ramp should be climbed: peak {}", get("ramp20", "peak_foot")));
    expect(get("ramp44", "peak_foot") > 6.0, format!("44 deg ramp should be climbed: peak {}", get("ramp44", "peak_foot")));
    expect(get("ramp46", "peak_foot") < 0.6, format!("46 deg ramp should block: peak {}", get("ramp46", "peak_foot")));
    let s3 = get("step0.3", "peak_foot");
    expect((0.29..0.31).contains(&s3), format!("0.3 step should be climbed: peak {s3}"));
    let s5 = get("step0.5", "peak_foot");
    expect((0.49..0.51).contains(&s5), format!("0.5 step should be climbed: peak {s5}"));
    let s10 = get("step1.0", "peak_foot");
    expect(s10 < 0.05, format!("1.0 step should block: peak {s10}"));
    let wall = get("wall", "progress");
    let limit = f64::from(WALL_FACE) - radius - 0.2;
    expect((limit - 0.2..=limit + 0.01).contains(&wall), format!("wall stop {wall} vs radius+skin limit {limit}"));
    failures
}
