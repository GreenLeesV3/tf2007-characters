//! Untracked list (2026-12-06): replay the native damage-helper oracle (research notes/
//! native_damage_helpers_oracle.py: the size-class factor 0x407870, melee rounding 0x40e2e0, the health-floor
//! clamp 0x43af00 and the player mercy tick 0x404ec0, run natively) through tf_core::damage, bit for bit.

use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use tf_core::damage::{floor_clamp, melee_round, mercy_tick, size_factor, Victim};

fn f(v: &Value, k: &str) -> f32 {
    v[k].as_f64().unwrap_or(0.0) as f32
}
fn u(v: &Value, k: &str) -> u64 {
    v[k].as_u64().unwrap_or(0)
}

pub fn run(path: &str, out: &str) -> Result<()> {
    let data: Value = serde_json::from_str(&std::fs::read_to_string(path).with_context(|| path.to_string())?)?;
    let mut by_field = BTreeMap::<String, usize>::new();
    let mut first = Vec::<Value>::new();
    let (mut rows, mut failures) = (0usize, 0usize);
    let mut check = |what: &str, native: u64, port: u64, row: &Value| {
        rows += 1;
        if native != port {
            failures += 1;
            *by_field.entry(what.to_string()).or_default() += 1;
            if first.len() < 40 {
                first.push(json!({"what": what, "native": native, "port": port, "row": row}));
            }
        }
    };
    for r in data["size"].as_array().context("size")? {
        let mut v = Victim::new(1000.0, u(r, "size") as u8, r["player"].as_bool().unwrap_or(false), [0; 5]);
        v.attacker_class = u(r, "attacker") as u8;
        check("size_factor", u(r, "factor_bits"), u64::from(size_factor(&v).to_bits()), r);
    }
    for r in data["melee_round"].as_array().context("melee_round")? {
        check("melee_round", u(r, "out_bits"), u64::from(melee_round(u(r, "impact") as u8, f(r, "dmg")).to_bits()), r);
    }
    for r in data["floor"].as_array().context("floor")? {
        let mut v = Victim::new(1000.0, 0, false, [0; 5]);
        v.floor = f(r, "floor");
        v.health = f(r, "health");
        check("floor_clamp", u(r, "out_bits"), u64::from(floor_clamp(&v, f(r, "dmg")).to_bits()), r);
    }
    for r in data["mercy"].as_array().context("mercy")? {
        let mut v = Victim::new(1000.0, 0, true, [0; 5]);
        v.energy_raw = u(r, "energy") as i32;
        v.mercy = f(r, "mercy");
        v.tick_damage = f(r, "tick");
        mercy_tick(&mut v, f(r, "dt"));
        check("mercy", u(r, "mercy_bits"), u64::from(v.mercy.to_bits()), r);
        check("tick_damage", u(r, "tick_bits"), u64::from(v.tick_damage.to_bits()), r);
    }
    let report = json!({"rows": rows, "failures": failures, "by_field": by_field, "first": first});
    std::fs::write(out, serde_json::to_string_pretty(&report)?)?;
    println!("damage helpers oracle: checks {rows} failures {failures} {by_field:?}; wrote {out}");
    Ok(())
}
