//! Untracked list (2026-12-06): replay the native recoil scheduler oracle (research notes/
//! native_recoil_schedule_oracle.py: 0x438da0 run natively on a synthetic robot actor) through
//! tf_core::damage::schedule and compare every output bit for bit.

use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use tf_core::damage::{schedule, Victim};
use tf_core::glam::Vec3;

fn f(v: &Value, k: &str) -> f32 {
    v[k].as_f64().unwrap_or(0.0) as f32
}
fn u(v: &Value, k: &str) -> u64 {
    v[k].as_u64().unwrap_or(0)
}
fn b(v: &Value, k: &str) -> bool {
    v[k].as_bool().unwrap_or(false)
}
fn v3(v: &Value) -> Vec3 {
    Vec3::new(v[0].as_f64().unwrap_or(0.0) as f32, v[1].as_f64().unwrap_or(0.0) as f32, v[2].as_f64().unwrap_or(0.0) as f32)
}
/// A 16-bit word dumped as little-endian hex bytes.
fn word(hex: &str) -> u64 {
    let bytes: Vec<u8> = (0..hex.len()).step_by(2).filter_map(|i| u8::from_str_radix(&hex[i..i + 2], 16).ok()).collect();
    u64::from(u16::from_le_bytes([bytes[0], bytes[1]]))
}

pub fn run(path: &str, out: &str) -> Result<()> {
    let data: Value = serde_json::from_str(&std::fs::read_to_string(path).with_context(|| path.to_string())?)?;
    let position = v3(&data["position"]);
    let mass: Vec<f32> = data["mass_table"].as_array().context("mass_table")?.iter().map(|x| x.as_f64().unwrap_or(0.0) as f32).collect();
    let (mut rows, mut failures, mut launches) = (0usize, 0usize, 0usize);
    let mut by_field = BTreeMap::<String, usize>::new();
    let mut first = Vec::<Value>::new();
    let mut check = |field: &str, native: u64, port: u64, row: &Value| {
        if native != port {
            *by_field.entry(field.to_string()).or_default() += 1;
            if first.len() < 40 {
                first.push(json!({"field": field, "native": native, "port": port, "input": row["input"]}));
            }
            1
        } else {
            0
        }
    };
    for row in data["rows"].as_array().context("rows")? {
        rows += 1;
        let (i, o) = (&row["input"], &row["out"]);
        let mut v = Victim::new(1000.0, u(i, "size") as u8, false, [0, 1, 2, 3, 4]);
        v.category = u(i, "category") as u8;
        v.vehicle_form = b(i, "vehicle");
        v.timer = f(i, "timer");
        v.accumulated = f(i, "acc");
        v.level = u(i, "level") as u8;
        v.impact = u(i, "impact") as u8;
        v.attacker_class = u(i, "attacker") as u8;
        v.source = v3(&i["source"]);
        let up = Some((f(i, "speed"), f(i, "up")));
        let m = mass[u(i, "mass") as usize];
        let r = schedule(&mut v, position, b(i, "airborne"), b(i, "wall"), up, m, b(i, "recover"), f(i, "dt"));
        let calls = o["calls"].as_array().context("calls")?;
        let switched = calls.iter().any(|c| c[0] == "state" && c[1] == 15);
        failures += check("state_0xf", switched as u64, r.is_some() as u64, row);
        failures += check("timer", u(o, "timer_bits"), u64::from(v.timer.to_bits()), row);
        failures += check("accumulated", u(o, "acc_bits"), u64::from(v.accumulated.to_bits()), row);
        failures += check("level", u(o, "level"), u64::from(v.level), row);
        failures += check("impact", u(o, "impact"), u64::from(v.impact), row);
        failures += check("attacker", u(o, "attacker"), u64::from(v.attacker_class), row);
        if switched {
            failures += check("last_damage", u(o, "last_bits"), u64::from(v.last_damage.to_bits()), row);
            failures += check("last_kind", u(o, "kind"), u64::from(v.last_kind), row);
        }
        let launch = calls.iter().find(|c| c[0] == "launch");
        let r = r.as_ref();
        // The heading word (both A+0x5fe and A+0x600) whenever the impact has an impact velocity.
        let heading_written = r.and_then(|r| r.heading);
        let native_heading = word(o["heading"].as_str().unwrap_or("0000"));
        if let Some(h) = heading_written {
            failures += check("heading", native_heading, u64::from(h), row);
            failures += check("heading_target", word(o["heading_target"].as_str().unwrap_or("0000")), u64::from(h), row);
        } else {
            failures += check("heading_unwritten", native_heading, 0, row);
        }
        // The impulse launch 0x405350(dir, magnitude, 0.001) unless A+0x628 bit 26 is set (no setter found; the port
        // always launches, so bit-26 rows only check that the native skips it).
        let port_impulse = r.and_then(|r| r.impulse);
        if b(i, "b26") {
            failures += check("launch_skipped_b26", launch.is_some() as u64, 0, row);
            continue;
        }
        failures += check("launch", launch.is_some() as u64, port_impulse.is_some() as u64, row);
        if let (Some(c), Some(p)) = (launch, port_impulse) {
            launches += 1;
            let dir = Vec3::new(c[1][0].as_f64().unwrap_or(0.0) as f32, c[1][1].as_f64().unwrap_or(0.0) as f32, c[1][2].as_f64().unwrap_or(0.0) as f32);
            let mag = c[2].as_f64().unwrap_or(0.0) as f32;
            let native = dir * mag;
            for (k, (n, q)) in [native.x, native.y, native.z].into_iter().zip([p.x, p.y, p.z]).enumerate() {
                failures += check(&format!("impulse_{k}"), u64::from(n.to_bits()), u64::from(q.to_bits()), row);
            }
        }
    }
    let report = json!({"rows": rows, "launches": launches, "failures": failures, "by_field": by_field, "first": first});
    std::fs::write(out, serde_json::to_string_pretty(&report)?)?;
    println!("recoil oracle: rows {rows} launches {launches} failures {failures} {by_field:?}; wrote {out}");
    Ok(())
}
