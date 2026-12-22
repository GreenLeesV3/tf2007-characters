//! COMB-25: replay the native boss filter / tick oracle (research notes/native_boss_filter_oracle.py, the game's own
//! filters 0x43aa40 .. 0x43adc0, the window close 0x438080 and the per-category ticks on a synthetic actor) through
//! tf_core::boss and compare every output word bit for bit.

use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use tf_core::boss::{Boss, Facts, Window};

fn word(input: &Value, key: &str, off: u32) -> u32 {
    input[key][off.to_string()].as_u64().unwrap_or(0) as u32
}
fn float(input: &Value, off: u32) -> f32 {
    input["floats"][off.to_string()].as_f64().unwrap_or(0.0) as f32
}
fn win_off(cat: u8) -> u32 {
    if cat == 8 { 0x7d4 } else { 0x7c0 }
}

fn boss_from(cat: u8, input: &Value) -> Boss {
    let wo = win_off(cat);
    let s = word(input, "words", wo);
    let mut b = Boss { initialised: true, ..Default::default() };
    if !matches!(cat, 7 | 16) {
        b.win = Window {
            open: s & 1 != 0,
            no_thrown_min: s & 2 != 0,
            melee_opens: s & 4 != 0,
            last_hit: float(input, wo + 4),
            saved: float(input, wo + 8),
        };
    }
    match cat {
        7 => {
            b.phase = s as i32;
            b.ih_flags = word(input, "words", 0x7c4);
            b.saved = float(input, 0x7d4);
            b.req = word(input, "words", 0x7dc);
        }
        8 => {
            b.phase = word(input, "words", 0x7c0) as i32;
            b.req = word(input, "words", 0x7e8);
        }
        16 => b.phase = s as i32,
        3 | 4 | 28 | 29 => b.aux = word(input, "words", 0x7cc),
        _ => {}
    }
    b
}

fn facts_from(cat: u8, input: &Value) -> Facts {
    let delay = match cat {
        7 | 8 => word(input, "words", 0x7d0) & 1 != 0,
        28 | 29 => word(input, "words", 0x7cc) & 1 != 0,
        _ => false,
    };
    Facts {
        player: input["player"].as_bool().unwrap_or(false),
        now: input["now"].as_f64().unwrap_or(0.0) as f32,
        health: input["health"].as_f64().unwrap_or(0.0) as f32,
        raw: input["raw"].as_f64().unwrap_or(0.0) as f32,
        charge_delay: delay,
        charging: input["charging"].as_bool().unwrap_or(false),
        size_large: input["large"].as_bool().unwrap_or(false),
        level_id_5: input["level_id"].as_u64() == Some(5),
    }
}

/// The native words the port models after a call, as (offset, value).
fn port_words(cat: u8, b: &Boss) -> Vec<(u32, u32)> {
    let wo = win_off(cat);
    let mut v = Vec::new();
    if !matches!(cat, 7 | 16 | 24 | 25) {
        let s = b.win.open as u32 | (b.win.no_thrown_min as u32) << 1 | (b.win.melee_opens as u32) << 2;
        v.push((wo, s));
        v.push((wo + 4, b.win.last_hit.to_bits()));
        v.push((wo + 8, b.win.saved.to_bits()));
    }
    match cat {
        7 => {
            v.push((0x7c0, b.phase as u32));
            v.push((0x7c4, b.ih_flags));
            v.push((0x7d4, b.saved.to_bits()));
            v.push((0x7dc, b.req));
        }
        8 => {
            v.push((0x7c0, b.phase as u32));
            v.push((0x7e8, b.req));
        }
        16 => v.push((0x7c0, b.phase as u32)),
        3 | 4 | 28 | 29 => v.push((0x7cc, b.aux)),
        _ => {}
    }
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
            *self.by_field.entry(format!("{what}.{field}")).or_default() += 1;
            if self.first.len() < 40 {
                self.first.push(json!({"what": what, "field": field, "native": native, "port": port,
                    "category": row["category"], "input": row["input"]}));
            }
        }
    }
}

fn compare_words(t: &mut Tally, what: &str, cat: u8, b: &Boss, row: &Value) {
    let words = &row["out"]["words"];
    for (off, v) in port_words(cat, b) {
        let n = words[format!("{off:#x}")].as_u64().context("word").unwrap_or(u64::MAX);
        // The S word: only bits 0..2 are the window (Megatron's S bit 1 / 2 are the spawn bits, kept).
        let n = if off == win_off(cat) && !matches!(cat, 7 | 16) { n & 7 } else { n };
        t.check(what, &format!("{off:#x}"), n, v as u64, row);
    }
}

pub fn run(path: &str, out: &str) -> Result<()> {
    let data: Value = serde_json::from_str(&std::fs::read_to_string(path).with_context(|| path.to_string())?)?;
    let sentinel = data["sentinel_level"].as_u64().unwrap_or(7) as u8;
    let mut t = Tally { rows: 0, failures: 0, by_field: BTreeMap::new(), first: Vec::new() };
    let mut unmodeled = BTreeMap::<String, usize>::new();
    for row in data["filters"].as_array().context("filters")? {
        t.rows += 1;
        let cat = row["category"].as_u64().unwrap_or(0) as u8;
        let input = &row["input"];
        let impact = input["impact"].as_u64().unwrap_or(0) as u8;
        let dmg = input["dmg"].as_f64().unwrap_or(0.0) as f32;
        let mut b = boss_from(cat, input);
        let f = facts_from(cat, input);
        let h = b.filter(cat, impact, dmg, &f);
        let mut level = h.level.unwrap_or(sentinel);
        if let Some(mx) = h.max_level {
            level = level.min(mx);
        }
        let o = &row["out"];
        t.check("filter", "dmg", o["dmg_bits"].as_u64().unwrap_or(0), h.damage.to_bits() as u64, row);
        t.check("filter", "level", o["level"].as_u64().unwrap_or(0), level as u64, row);
        t.check("filter", "impact", o["impact"].as_u64().unwrap_or(0), if h.clear_impact { 0 } else { impact as u64 }, row);
        let inv = o["inv"].as_f64().unwrap_or(0.0) as f32;
        t.check("filter", "inv", inv.to_bits() as u64, h.invulnerable.unwrap_or(0.0).to_bits() as u64, row);
        t.check("filter", "flashes", o["flashes"].as_u64().unwrap_or(0), b.flashes as u64, row);
        compare_words(&mut t, "filter", cat, &b, row);
        if o["ps60"].as_u64() != Some(0xffff_ffff) {
            *unmodeled.entry("prompt flag [0x76145c]+0x60 bit 1 cleared (Barricade hint)".into()).or_default() += 1;
        }
        if o["hint"].as_u64() != Some(0) {
            *unmodeled.entry("hint word 0x77074c |= 0x100000 (BumbleBee)".into()).or_default() += 1;
        }
    }
    for row in data["zero_damage"].as_array().context("zero_damage")? {
        t.rows += 1;
        let cat = row["category"].as_u64().unwrap_or(0) as u8;
        let input = &row["input"];
        let impact = input["impact"].as_u64().unwrap_or(0) as u8;
        let mut b = boss_from(cat, input);
        let player = input["player"].as_bool().unwrap_or(false);
        let h = b.zero_damage(cat, player);
        let o = &row["out"];
        let (level, imp) = match h {
            Some(h) => (h.level.unwrap_or(sentinel), if h.clear_impact { 0 } else { impact }),
            None => (sentinel, impact),
        };
        t.check("zero", "level", o["level"].as_u64().unwrap_or(0), level as u64, row);
        t.check("zero", "impact", o["impact"].as_u64().unwrap_or(0), imp as u64, row);
        t.check("zero", "flashes", o["flashes"].as_u64().unwrap_or(0), b.flashes as u64, row);
        compare_words(&mut t, "zero", cat, &b, row);
    }
    for row in data["ticks"].as_array().context("ticks")? {
        t.rows += 1;
        let cat = row["category"].as_u64().unwrap_or(0) as u8;
        let input = &row["input"];
        let mut b = boss_from(cat, input);
        let f = facts_from(cat, input);
        b.tick(cat, f.health, f.now, f.level_id_5);
        compare_words(&mut t, "tick", cat, &b, row);
    }
    let report = json!({"rows": t.rows, "failures": t.failures, "by_field": t.by_field, "first": t.first,
        "unmodeled_side_effects": unmodeled});
    std::fs::write(out, serde_json::to_string_pretty(&report)?)?;
    println!("boss oracle: rows {} failures {} {:?}; unmodeled {:?}; wrote {out}", t.rows, t.failures, t.by_field, unmodeled);
    Ok(())
}
