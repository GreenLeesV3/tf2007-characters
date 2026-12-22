//! Untracked list (2026-12-06): replay the native category-filter oracle (research notes/
//! native_category_filter_oracle.py: the dispatcher 0x44f060 for every non-boss category with its shared tail,
//! and the DroneMig tick 0x4462a0, run natively on a synthetic actor) through tf_core::damage and compare every
//! output bit for bit.

use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use tf_core::damage::{category_filter, mig_tick, Victim};

fn f(v: &Value, k: &str) -> f32 {
    v[k].as_f64().unwrap_or(0.0) as f32
}
fn u(v: &Value, k: &str) -> u64 {
    v[k].as_u64().unwrap_or(0)
}
fn b(v: &Value, k: &str) -> bool {
    v[k].as_bool().unwrap_or(false)
}

fn victim(i: &Value) -> Victim {
    let mut v = Victim::new(f(i, "max_health"), 0, b(i, "player"), [0; 5]);
    v.health = f(i, "health");
    v.max_health = f(i, "max_health");
    v.category = u(i, "category") as u8;
    v.vehicle_form = b(i, "vehicle");
    v.blocking = b(i, "blocking");
    v.level = u(i, "level") as u8;
    v.impact = u(i, "impact") as u8;
    v.mig_phase = u(i, "phase") as i32;
    v.mig_timer = f(i, "timer");
    v.mig_saved = f(i, "saved");
    v.now = f(i, "now");
    v.mig_stamp = f(i, "stamp");
    v
}

struct Tally {
    rows: usize,
    failures: usize,
    by_field: BTreeMap<String, usize>,
    first: Vec<Value>,
}

impl Tally {
    fn check(&mut self, what: &str, field: &str, native: u64, port: u64, row: &Value) {
        if native != port {
            self.failures += 1;
            *self.by_field.entry(format!("{what}.{field}.c{}", row["input"]["category"])).or_default() += 1;
            if self.first.len() < 60 {
                self.first.push(json!({"what": what, "field": field, "native": native, "port": port, "input": row["input"]}));
            }
        }
    }
}

fn mig_words(t: &mut Tally, what: &str, v: &Victim, row: &Value) {
    let o = &row["out"];
    t.check(what, "phase", u(o, "phase"), v.mig_phase as u32 as u64, row);
    t.check(what, "timer", u(o, "timer_bits"), v.mig_timer.to_bits() as u64, row);
    t.check(what, "saved", u(o, "saved_bits"), v.mig_saved.to_bits() as u64, row);
    t.check(what, "stamp", u(o, "stamp_bits"), v.mig_stamp.to_bits() as u64, row);
}

pub fn run(path: &str, out: &str) -> Result<()> {
    let data: Value = serde_json::from_str(&std::fs::read_to_string(path).with_context(|| path.to_string())?)?;
    let pos = |k: &str| -> [f32; 3] {
        let a = &data[k];
        [0, 1, 2].map(|j| a[j].as_f64().unwrap_or(0.0) as f32)
    };
    let (actor, hit) = (pos("actor_pos"), pos("hit_pos"));
    let mut t = Tally { rows: 0, failures: 0, by_field: BTreeMap::new(), first: Vec::new() };
    let mut knocks = 0usize;
    let mut max_push_err = 0.0f32;
    for row in data["filters"].as_array().context("filters")? {
        t.rows += 1;
        let (i, o) = (&row["input"], &row["out"]);
        let mut v = victim(i);
        let impact = u(i, "impact") as u8;
        let damage = category_filter(&mut v, impact, f(i, "dmg"), f(i, "raw"));
        t.check("filter", "dmg", u(o, "dmg_bits"), damage.to_bits() as u64, row);
        t.check("filter", "level", u(o, "level"), v.level as u64, row);
        t.check("filter", "impact", u(o, "impact"), v.impact as u64, row);
        if matches!(v.category, 22 | 23) {
            mig_words(&mut t, "filter", &v, row);
        }
        // SHOCKWAVE on a blocker: the additive launch 0x404c80 (2 m/s from the hit point, hold 0.5 s).
        let native_knock = o["velocity"].as_array().is_some_and(|a| a.iter().any(|x| x.as_f64() != Some(0.0)));
        let knock = std::mem::take(&mut v.shock_knock);
        t.check("filter", "knock", native_knock as u64, knock as u64, row);
        if knock && native_knock {
            knocks += 1;
            let p = tf_core::damage::shock_knock_push(tf_core::glam::Vec3::from_array(actor), tf_core::glam::Vec3::from_array(hit));
            for j in 0..3 {
                let n = o["velocity"][j].as_f64().unwrap_or(0.0) as f32;
                max_push_err = max_push_err.max((n - p[j]).abs());
            }
            t.check("filter", "hold_438", u64::from(f(o, "hold_438").to_bits()), u64::from(0.5f32.to_bits()), row);
        }
    }
    let mut tick_rows = 0usize;
    for row in data["ticks"].as_array().context("ticks")? {
        t.rows += 1;
        tick_rows += 1;
        let i = &row["input"];
        let mut v = victim(i);
        mig_tick(&mut v, f(i, "dt"));
        mig_words(&mut t, "tick", &v, row);
    }
    if max_push_err > 1e-6 {
        t.failures += 1;
        t.by_field.insert("filter.push_vector".into(), 1);
    }
    let report = json!({"rows": t.rows, "tick_rows": tick_rows, "failures": t.failures, "by_field": t.by_field,
        "knocks": knocks, "max_push_err": max_push_err, "first": t.first});
    std::fs::write(out, serde_json::to_string_pretty(&report)?)?;
    println!("category oracle: rows {} (ticks {tick_rows}) failures {} knocks {knocks} push err {max_push_err:e} {:?}; wrote {out}",
        t.rows, t.failures, t.by_field);
    Ok(())
}
