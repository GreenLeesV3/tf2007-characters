//! Untracked list (2026-12-06): replay the native creature hit pipeline oracle (research notes/
//! native_hit_pipeline_oracle.py: 0x464e90 + 0x464960 run natively on a synthetic robot actor) through
//! tf_core::damage::hit_with and compare the victim fields, the state callbacks and the death switch bit for bit.

use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use tf_core::damage::{hit_with, HitHooks, Impact, Outcome, Query, Victim};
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

/// Records the state callbacks the way the native host stubs do.
struct Hooks {
    answer: u64,
    queries: usize,
    notifies: usize,
}

impl HitHooks for Hooks {
    fn notify(&mut self, _v: &Victim, _raw: f32) {
        self.notifies += 1;
    }
    fn query(&mut self, _v: &Victim) -> Query {
        self.queries += 1;
        match self.answer {
            1 => Query::React,
            3 => Query::PhysicsOnly,
            _ => Query::Refuse,
        }
    }
}

pub fn run(path: &str, out: &str) -> Result<()> {
    let data: Value = serde_json::from_str(&std::fs::read_to_string(path).with_context(|| path.to_string())?)?;
    let hp = data["hit_point"].as_array().context("hit_point")?;
    let source = Vec3::new(hp[0].as_f64().unwrap_or(0.0) as f32, hp[1].as_f64().unwrap_or(0.0) as f32, hp[2].as_f64().unwrap_or(0.0) as f32);
    let (mut rows, mut checks, mut failures) = (0usize, 0usize, 0usize);
    let mut by_field = BTreeMap::<String, usize>::new();
    let mut outcomes = BTreeMap::<String, usize>::new();
    let mut first = Vec::<Value>::new();
    for row in data["rows"].as_array().context("rows")? {
        rows += 1;
        let (i, o) = (&row["input"], &row["out"]);
        let player = b(i, "player");
        let mut v = Victim::new(1000.0, 3, player, [0, 1, 2, 3, 4]);
        v.category = u(i, "category") as u8;
        v.health = f(i, "health");
        v.max_health = 1000.0;
        v.invulnerable = f(i, "invulnerable");
        v.floor = f(i, "floor");
        v.melee_immune = b(i, "melee_immune");
        v.melee_weapon_immune = b(i, "weapon_immune");
        v.level = u(i, "level") as u8;
        v.mercy = f(i, "mercy");
        v.pickedup_thrown = b(i, "pickedup");
        // Vehicle form with its physics body (A+0x628 bits 12 and 18): the body record R+0x9c0 takes the damage.
        v.vehicle_body = b(i, "vehicle");
        v.now = 50.0;
        // The synthetic actor is zeroed: DroneMig phase A+0x7c0 = 0.
        v.mig_phase = 0;
        let impact = Impact {
            id: u(i, "impact") as u8,
            kind: u(i, "kind") as u8,
            recoil: u(i, "recoil") as u8,
            damage: f(i, "dmg"),
            no_player_recoil: b(i, "no_player_recoil"),
            ..Impact::default()
        };
        let mut hooks = Hooks { answer: u(i, "query"), queries: 0, notifies: 0 };
        let outcome = hit_with(&mut v, &impact, 1.0, 1, source, &mut hooks, 1.0 / 60.0);
        *outcomes.entry(format!("{outcome:?}").split([' ', '{']).next().unwrap_or("").to_string()).or_default() += 1;
        let calls = o["calls"].as_array().context("calls")?;
        let count = |name: &str| calls.iter().filter(|c| c[0] == name).count() as u64;
        let death_native = calls.iter().any(|c| c[0] == "state" && c[1] == 16) as u64;
        let flyback_native = calls.iter().any(|c| c[0] == "feedback" && c[1] == 0) as u64;
        let (death_port, flyback_port) = match outcome {
            Outcome::Applied { lethal, death, .. } => (death as u64, (lethal && !death) as u64),
            _ => (0, 0),
        };
        let mut fields: Vec<(&str, u64, u64)> = vec![
            ("health", u(o, "health_bits"), u64::from(v.health.to_bits())),
            ("last_damage", u(o, "last_bits"), u64::from(v.last_damage.to_bits())),
            ("last_kind", u(o, "kind"), u64::from(v.last_kind)),
            ("impact", u(o, "impact"), u64::from(v.impact)),
            ("level", u(o, "level"), u64::from(v.level)),
            ("attacker", u(o, "attacker"), u64::from(v.attacker_class)),
            ("timer", u(o, "timer_bits"), u64::from(v.timer.to_bits())),
            ("accumulated", u(o, "acc_bits"), u64::from(v.accumulated.to_bits())),
            ("invulnerable", u(o, "invuln_bits"), u64::from(v.invulnerable.to_bits())),
            ("death_switch", death_native, death_port),
            ("flyback_lethal", flyback_native, flyback_port),
            ("query_calls", count("query"), hooks.queries as u64),
            ("notify_calls", count("notify"), hooks.notifies as u64),
        ];
        if player {
            fields.push(("tick_damage", u(o, "tick_bits"), u64::from(v.tick_damage.to_bits())));
        }
        if count("book") > 0 {
            let s = o["source"].as_array().context("source")?;
            for (k, n) in s.iter().enumerate() {
                let n = n.as_f64().unwrap_or(0.0) as f32;
                fields.push((["source_x", "source_y", "source_z"][k], u64::from(n.to_bits()), u64::from(v.source[k].to_bits())));
            }
        }
        for (name, native, port) in fields {
            checks += 1;
            if native != port {
                failures += 1;
                *by_field.entry(name.to_string()).or_default() += 1;
                if first.len() < 40 {
                    first.push(json!({"field": name, "native": native, "port": port, "input": i, "outcome": format!("{outcome:?}")}));
                }
            }
        }
    }
    let report = json!({"rows": rows, "checks": checks, "failures": failures, "by_field": by_field, "outcomes": outcomes, "first": first});
    std::fs::write(out, serde_json::to_string_pretty(&report)?)?;
    println!("hit pipeline oracle: rows {rows} checks {checks} failures {failures} {by_field:?} outcomes {outcomes:?}; wrote {out}");
    Ok(())
}
