//! Replays the private native weapons suite (research reports native-weapons-suite.json,
//! produced by research/notes/native_weapons_suite.py) through tf_core::firing.
//!
//! * definitions: the shipped cfg blocks are parsed by tf_core (weapons::Catalog ->
//!   firing::Definitions) and compared with the natively parsed records;
//! * weapon timing: canFire/consume/tick per frame with the recorded trigger pattern;
//! * projectiles: one persistent 32-slot pool and one global LCG (seed 0 at machine start)
//!   across all cases in recorded order, as in the oracle machine; per tick the projectile
//!   state, the static-level ray queries, reflect calls, explosion range tests and event counts
//!   are compared, and the damageables after each case.
//!
//! Tolerance 2e-6 abs + 2e-6 rel for floats; integers, flags and counts exact.
//! Host fixture (mirrors the harness, [HOST]): analytic one-sided planes (ground y = 0, wall
//! z = wall_z, evaluated in f64 like the harness), axis-aligned 1 m target boxes (half extent
//! 0.5, the harness default) found before the static level and clipping its ray, explosion
//! candidates in reverse insertion order (the engine order seen in the recording), shape point
//! query = clamp to the box, no solids, the lock target id 0x1234 moving at constant velocity.
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fs;
use tf_core::firing::{
    Damageable, Definitions, EnumTables, Event, FiringHost, Lcg, Lock, LockTarget, Pool, Projectile, Ref,
    SegmentHit, SpawnRequest, WeaponState, NATIVE_DT,
};
use tf_core::glam::Vec3;
use tf_core::weapons::Catalog;
use tf_source::GameSource;

const LOCK_ID: u32 = 0x1234;

fn f(v: &Value) -> Result<f32> {
    let n = v.as_f64().context("Non-numeric value")? as f32;
    ensure!(n.is_finite(), "Nonfinite value");
    Ok(n)
}
fn i(v: &Value) -> Result<i64> {
    v.as_i64().or_else(|| v.as_bool().map(i64::from)).context("Non-integer value")
}
fn v3(v: &Value) -> Result<Vec3> {
    let a = v.as_array().context("Missing vector")?;
    ensure!(a.len() >= 3, "Wrong vector size");
    Ok(Vec3::new(f(&a[0])?, f(&a[1])?, f(&a[2])?))
}
fn close(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() <= 2e-6 + 2e-6 * expected.abs()
}

#[derive(Default)]
struct Check {
    scalars: usize,
    exact: usize,
    differing_bits: usize,
    max_error: f64,
    failures: usize,
    first_failure_tick: Option<i64>,
    samples: Vec<Value>,
}
impl Check {
    fn fail(&mut self, tick: i64, value: Value) {
        self.failures += 1;
        self.first_failure_tick.get_or_insert(tick);
        if self.samples.len() < 40 {
            self.samples.push(value);
        }
    }
    fn scalar(&mut self, tick: i64, label: &str, actual: f32, expected: f32) {
        self.scalars += 1;
        if actual.to_bits() != expected.to_bits() && actual != expected {
            self.differing_bits += 1;
            if self.samples.len() < 40 {
                self.samples.push(json!({"tick": tick, "field": label, "actual": actual, "expected": expected, "within_tolerance": true}));
            }
        }
        let error = (f64::from(actual) - f64::from(expected)).abs();
        if error.is_finite() {
            self.max_error = self.max_error.max(error);
        }
        if !close(f64::from(actual), f64::from(expected)) {
            self.fail(tick, json!({"tick": tick, "field": label, "actual": actual, "expected": expected}));
        }
    }
    fn vector(&mut self, tick: i64, label: &str, actual: Vec3, expected: Vec3) {
        for (axis, (a, e)) in actual.to_array().iter().zip(expected.to_array()).enumerate() {
            self.scalar(tick, &format!("{label}[{axis}]"), *a, e);
        }
    }
    fn discrete(&mut self, tick: i64, label: &str, actual: i64, expected: i64) {
        self.exact += 1;
        if actual != expected {
            self.fail(tick, json!({"tick": tick, "field": label, "actual": actual, "expected": expected}));
        }
    }
    fn summary(&self) -> Value {
        json!({"float_fields": self.scalars, "exact_fields": self.exact, "failures": self.failures,
            "float_fields_not_bit_identical": self.differing_bits, "max_abs_error": self.max_error,
            "first_failure_tick": self.first_failure_tick, "samples": self.samples})
    }
}

// ------------------------------------------------------------------ host fixture

struct Target {
    centre: Vec3,
    half: f32,
    damageable: Damageable,
}

#[derive(Default)]
struct Host {
    wall_z: f32,
    targets: Vec<Target>,
    lock: Option<(Vec3, Vec3)>,
    level_rays: Vec<Value>,
    events: Vec<Event>,
}

impl Host {
    /// The harness's analytic static level (native_vehicle_common._level_ray), in f64.
    fn level_ray(&mut self, o: Vec3, d: Vec3, length: f32, mask: u32) -> Option<(Vec3, Vec3, f32)> {
        let planes = [([0.0f64, 0.0, 0.0], [0.0f64, 1.0, 0.0], "ground"), ([0.0, 0.0, f64::from(self.wall_z)], [0.0, 0.0, -1.0], "wall")];
        let (o64, d64) = (o.to_array().map(f64::from), d.to_array().map(f64::from));
        let mut best = f64::from(length);
        let mut found = None;
        for (point, normal, name) in planes {
            let denom = (0..3).fold(0.0, |s, k| s + d64[k] * normal[k]);
            if denom >= 0.0 {
                continue;
            }
            let t = (0..3).fold(0.0, |s, k| s + (point[k] - o64[k]) * normal[k]) / denom;
            if (0.0..=best).contains(&t) {
                best = t;
                found = Some((normal, name));
            }
        }
        let mut rec = json!({"origin": o.to_array(), "dir": d.to_array(), "length": length, "mask": mask});
        let result = found.map(|(normal, name)| {
            let t = best as f32;
            rec["distance"] = json!(t);
            rec["plane"] = json!(name);
            let p = Vec3::new(
                (o64[0] + d64[0] * f64::from(t)) as f32,
                (o64[1] + d64[1] * f64::from(t)) as f32,
                (o64[2] + d64[2] * f64::from(t)) as f32,
            );
            (p, Vec3::new(normal[0] as f32, normal[1] as f32, normal[2] as f32), t)
        });
        self.level_rays.push(rec);
        result
    }

    /// Ray against an axis-aligned box (slab test in f32); hit axis snapped to the face.
    fn box_ray(t: &Target, o: Vec3, d: Vec3, length: f32) -> Option<(f32, Vec3, Vec3)> {
        let (lo, hi) = (t.centre - Vec3::splat(t.half), t.centre + Vec3::splat(t.half));
        let (mut near, mut far, mut axis) = (f32::NEG_INFINITY, f32::INFINITY, 0usize);
        for a in 0..3 {
            if d[a] == 0.0 {
                if o[a] < lo[a] || o[a] > hi[a] {
                    return None;
                }
                continue;
            }
            let (t1, t2) = ((lo[a] - o[a]) / d[a], (hi[a] - o[a]) / d[a]);
            let (n, x) = if t1 < t2 { (t1, t2) } else { (t2, t1) };
            if n > near {
                near = n;
                axis = a;
            }
            far = far.min(x);
        }
        if near > far || near < 0.0 || near > length {
            return None;
        }
        let mut p = Vec3::new(d.x * near + o.x, d.y * near + o.y, d.z * near + o.z);
        let face = if d[axis] > 0.0 { lo[axis] } else { hi[axis] };
        p[axis] = face;
        let mut n = Vec3::splat(-0.0);
        n[axis] = if d[axis] > 0.0 { -1.0 } else { 1.0 };
        Some((near, p, n))
    }
}

impl FiringHost for Host {
    fn segment(&mut self, origin: Vec3, dir: Vec3, length: f32, mask: u32, _team_filter: u32) -> Option<SegmentHit> {
        let mut best: Option<SegmentHit> = None;
        for (id, t) in self.targets.iter().enumerate() {
            if let Some((dist, point, normal)) = Self::box_ray(t, origin, dir, length) {
                if best.is_none_or(|b| dist < b.distance) {
                    best = Some(SegmentHit { point, normal, distance: dist, body: Some(id as u32) });
                }
            }
        }
        if mask & 0x10 == 0 {
            let clip = best.map_or(length, |b| b.distance);
            if let Some((point, normal, distance)) = self.level_ray(origin, dir, clip, mask) {
                return Some(SegmentHit { point, normal, distance, body: None });
            }
        }
        best
    }
    fn impact_ray(&mut self, origin: Vec3, dir: Vec3, length: f32) -> Option<Vec3> {
        self.level_ray(origin, dir, length, 0x0e).map(|h| h.0)
    }
    fn point_in_solid(&mut self, _point: Vec3) -> bool {
        false
    }
    fn lock_target(&mut self, _target: u32) -> Option<LockTarget> {
        self.lock.map(|(position, velocity)| LockTarget { id: LOCK_ID, position, velocity })
    }
    fn explosion_candidates(&mut self, centre: Vec3, radius: f32) -> Vec<u32> {
        (0..self.targets.len())
            .rev()
            .filter(|&k| {
                let t = &self.targets[k];
                let q = centre.clamp(t.centre - Vec3::splat(t.half), t.centre + Vec3::splat(t.half));
                q.distance(centre) <= radius
            })
            .map(|k| k as u32)
            .collect()
    }
    fn closest_point(&mut self, body: u32, point: Vec3) -> Vec3 {
        let t = &self.targets[body as usize];
        let (lo, hi) = (t.centre - Vec3::splat(t.half), t.centre + Vec3::splat(t.half));
        Vec3::new(point.x.clamp(lo.x, hi.x), point.y.clamp(lo.y, hi.y), point.z.clamp(lo.z, hi.z))
    }
    fn damageable(&mut self, body: u32) -> Option<&mut Damageable> {
        self.targets.get_mut(body as usize).map(|t| &mut t.damageable)
    }
    fn event(&mut self, event: Event) {
        self.events.push(event);
    }
}

// ------------------------------------------------------------------ definitions

fn tables(records: &Value) -> Result<EnumTables> {
    let mut t = EnumTables::default();
    for (name, p) in records["projectiles"].as_object().context("projectiles")? {
        t.projectiles.insert(name.to_ascii_lowercase(), i(&p["index"])? as u8);
    }
    for (name, x) in records["explosions"].as_object().context("explosions")? {
        t.explosions.insert(name.to_ascii_lowercase(), i(&x["index"])? as u16);
    }
    // impacttypes record read by the harness at 0x724298 + 0xc·0x18.
    t.impacts.insert("impact_projectile_med".into(), 0x0c);
    Ok(t)
}

fn compare_definitions(defs: &Definitions, records: &Value, c: &mut Check) -> Result<()> {
    let mut diag = tf_core::firing::Diagnostics::default();
    for (name, r) in records["weapons"].as_object().context("weapons")? {
        let w = defs.weapon(name, &mut diag);
        let t = -1;
        c.discrete(t, &format!("{name}.defined"), i64::from(w.defined), 1);
        for (label, a, e) in [
            ("clip", i64::from(w.clip), i(&r["clip"])?),
            ("ammo", i64::from(w.ammo), i(&r["ammo"])?),
            ("bullets_per_shot", i64::from(w.bullets_per_shot), i(&r["bullets_per_shot"])?),
            ("max_active", i64::from(w.max_active), i(&r["max_active"])?),
            ("close_damage", i64::from(w.close_damage), i(&r["close_damage"])?),
            ("tracer_rate", i64::from(w.tracer_rate), i(&r["tracer_rate"])?),
            ("projectile", i64::from(w.projectile), i(&r["projectile"])?),
        ] {
            c.discrete(t, &format!("{name}.{label}"), a, e);
        }
        for (label, a, key) in [
            ("post_fire_delay", w.post_fire_delay, "post_fire_delay"),
            ("reload_time", w.reload_time, "reload_time"),
            ("fast_reload_time", w.fast_reload_time, "fast_reload_time"),
            ("rate", w.rate, "rate_24"),
            ("hold_burst", w.hold_burst, "hold_burst"),
            ("rotary_radius", w.rotary_radius, "rotary_radius"),
        ] {
            c.scalar(t, &format!("{name}.{label}"), a, f(&r[key])?);
        }
    }
    for (name, r) in records["projectiles"].as_object().context("projectiles")? {
        let p = defs.projectile(i(&r["index"])? as u8);
        let t = -1;
        for (label, a, key) in [
            ("min_speed", p.min_speed, "min_speed"),
            ("min_speed_multiplier", p.min_speed_multiplier, "min_speed_mult"),
            ("peak_speed_modifier", p.peak_speed_modifier, "peak_mod"),
            ("acceleration", p.acceleration, "accel"),
            ("gravity", p.gravity, "gravity"),
            ("lift_time", p.lift_time, "lift_time"),
            ("lift_speed", p.lift_speed, "lift_speed"),
            ("lock_speed", p.lock_speed, "lock_speed"),
            ("range", p.range, "range"),
            ("reflect", p.reflect, "reflect"),
            ("life", p.life, "life"),
            ("detonate_time", p.detonate_time, "detonate_time"),
            ("heat_seek", p.heat_seek, "heat_seek"),
        ] {
            c.scalar(t, &format!("{name}.{label}"), a, f(&r[key])?);
        }
        let spread = r["spread"].as_array().context("spread")?;
        for k in 0..3 {
            c.scalar(t, &format!("{name}.spread[{k}]"), p.spread[k], f(&spread[k])?);
        }
        c.scalar(t, &format!("{name}.spread_set"), if p.spread_set { 1.0 } else { 0.0 }, f(&spread[3])?);
        c.discrete(t, &format!("{name}.flags"), i64::from(p.flags), i(&r["flags_a0"])?);
        c.discrete(t, &format!("{name}.explosion"), i64::from(p.explosion), i(&r["explosion"])?);
        c.discrete(t, &format!("{name}.trail_rate"), i64::from(p.trail_rate), i(&r["trail_rate"])?);
        c.discrete(t, &format!("{name}.sound_is_none"), i64::from(p.sound == Ref::None), i64::from(i(&r["sound"])? == 0xd9));
        c.discrete(t, &format!("{name}.trail_is_none"), i64::from(p.trail == Ref::None), i64::from(i(&r["trail"])? == 0x2c));
    }
    for (name, r) in records["explosions"].as_object().context("explosions")? {
        let x = defs.explosion(i(&r["index"])? as u16);
        let t = -1;
        c.discrete(t, &format!("{name}.defined"), i64::from(x.defined), 1);
        for (label, a, key) in [
            ("force", x.force, "force"),
            ("radius", x.radius, "radius"),
            ("force_physics_scale", x.force_physics_scale, "force_physics_scale"),
            ("force_damage_scale", x.force_damage_scale, "force_damage_scale"),
            ("camera_shake_time", x.camera_shake_time, "camera_shake_time"),
            ("knockback_radius", x.knockback_radius, "knockback_radius"),
            ("recoil_radius", x.recoil_radius, "recoil_radius"),
        ] {
            c.scalar(t, &format!("{name}.{label}"), a, f(&r[key])?);
        }
        c.discrete(t, &format!("{name}.impact_type"), i64::from(x.impact_type), i(&r["impact_type"])?);
        // The handler stores the integer 1 in a float field; the report printed it as a float.
        let bits = (r["is_weapon_impact"].as_f64().context("is_weapon_impact")? as f32).to_bits();
        c.discrete(t, &format!("{name}.is_weapon_impact"), i64::from(x.is_weapon_impact), i64::from(bits));
    }
    let imp = &records["impact_projectile_med"];
    let d = defs.impact(0x0c);
    c.scalar(-1, "IMPACT_PROJECTILE_MED.damage", d.damage, f(&imp["damage"])?);
    c.discrete(-1, "IMPACT_PROJECTILE_MED.flags", i64::from(d.flags()), i(&imp["flags_14"])?);
    Ok(())
}

// ------------------------------------------------------------------ timing

fn timing(defs: &Definitions, run: &Value) -> Result<Value> {
    let name = run["weapon"].as_str().context("weapon")?;
    let mut diag = tf_core::firing::Diagnostics::default();
    let mut w = WeaponState::new(&defs.weapon(name, &mut diag));
    let mut c = Check::default();
    let mut shots = 0;
    let rows = run["rows"].as_array().context("rows")?;
    for row in rows {
        let frame = i(&row["frame"])?;
        let held = row["held"].as_bool().context("held")?;
        let mut fired = false;
        if held && w.can_fire(1) {
            w.consume(1, false);
            fired = true;
            shots += 1;
        }
        if let Err(e) = w.tick(NATIVE_DT, 0) {
            bail!("{name} frame {frame}: {e}");
        }
        c.discrete(frame, "fired", i64::from(fired), i64::from(row["fired"].as_bool().context("fired")?));
        c.discrete(frame, "ammo", i64::from(w.ammo), i(&row["ammo"])?);
        c.discrete(frame, "counter", i64::from(w.counter), i(&row["counter_30"])?);
        c.scalar(frame, "cooldown", w.cooldown, f(&row["cooldown_10"])?);
        c.scalar(frame, "slow_timer", w.slow_timer, f(&row["slow_timer_18"])?);
        c.scalar(frame, "fast_timer", w.fast_timer, f(&row["fast_timer_20"])?);
    }
    c.discrete(-1, "shots", shots, i(&run["shots"])?);
    Ok(json!({"weapon": name, "pattern": run["pattern"], "frames": rows.len(), "shots": shots, "check": c.summary()}))
}

// ------------------------------------------------------------------ projectiles

fn compare_state(c: &mut Check, tick: i64, p: &Projectile, s: &Value) -> Result<()> {
    for (label, a, key) in [
        ("pos", p.pos, "pos_60"),
        ("dir", p.dir, "dir_70"),
        ("impact", p.impact, "impact_80"),
        ("prev", p.prev, "prev_90"),
        ("wobble", p.wobble, "hellfire_b0"),
    ] {
        c.vector(tick, label, a, v3(&s[key])?);
    }
    for (label, a, key) in [
        ("speed", p.speed, "speed_dc"),
        ("launch_speed", p.launch_speed, "peak_e0"),
        ("gravity", p.gravity, "gravity_d4"),
        ("life", p.life, "life_e8"),
        ("carried", p.carried, "carried_f0"),
        ("heat_seek", p.heat_seek, "heat_seek_f4"),
        ("turn_timer", p.turn_timer, "turn_timer_f8"),
        ("elapsed", p.elapsed, "elapsed_104"),
        ("s0", p.s0, "s0_108"),
        ("m", p.m, "m_10c"),
    ] {
        c.scalar(tick, label, a, f(&s[key])?);
    }
    for (label, a, key) in [
        ("flags_fc", i64::from(p.flags_fc), "flags_fc"),
        ("flags_d0", i64::from(p.flags_d0()), "flags_d0"),
        ("slot_index", i64::from(p.slot_index), "slot_index_100"),
        ("lock_flags", i64::from(p.lock_flags), "lock_flags_14"),
        ("team", i64::from(p.team), "team_c0"),
    ] {
        c.discrete(tick, label, a, i(&s[key])?);
    }
    Ok(())
}

fn compare_rays(c: &mut Check, tick: i64, actual: &[Value], expected: &Value) -> Result<()> {
    let expected = expected.as_array().context("level_rays")?;
    c.discrete(tick, "level_ray_count", actual.len() as i64, expected.len() as i64);
    for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
        c.vector(tick, &format!("ray{k}.origin"), v3(&a["origin"])?, v3(&e["origin"])?);
        c.vector(tick, &format!("ray{k}.dir"), v3(&a["dir"])?, v3(&e["dir"])?);
        c.scalar(tick, &format!("ray{k}.length"), f(&a["length"])?, f(&e["length"])?);
        c.discrete(tick, &format!("ray{k}.mask"), i(&a["mask"])?, i(&e["mask"])?);
        c.discrete(tick, &format!("ray{k}.hit"), i64::from(a.get("distance").is_some()), i64::from(e.get("distance").is_some()));
        if let (Some(ad), Some(ed)) = (a.get("distance"), e.get("distance")) {
            c.scalar(tick, &format!("ray{k}.distance"), f(ad)?, f(ed)?);
        }
    }
    Ok(())
}

fn compare_events(c: &mut Check, tick: i64, events: &[Event], expected: &Value) -> Result<()> {
    let expected = expected.as_array().context("events")?;
    let count = |name: &str| expected.iter().filter(|e| e["stub"] == name).count() as i64;
    let mine = |pred: &dyn Fn(&Event) -> bool| events.iter().filter(|e| pred(e)).count() as i64;
    c.discrete(tick, "trail_events", mine(&|e| matches!(e, Event::Trail { .. })), count("trail_emit"));
    c.discrete(tick, "explosions", mine(&|e| matches!(e, Event::Explosion { .. })), count("pad_rumble"));
    c.discrete(tick, "destruction_events", mine(&|e| matches!(e, Event::Destruction { .. })), count("destruction_response"));
    let reflects: Vec<_> = events.iter().filter_map(|e| if let Event::Reflect { normal, factor, .. } = e { Some((*normal, *factor)) } else { None }).collect();
    let native_reflects: Vec<_> = expected.iter().filter(|e| e["stub"] == "reflect").collect();
    c.discrete(tick, "reflect_count", reflects.len() as i64, native_reflects.len() as i64);
    for (k, ((n, fct), e)) in reflects.iter().zip(&native_reflects).enumerate() {
        c.vector(tick, &format!("reflect{k}.normal"), *n, v3(&e["normal"])?);
        c.scalar(tick, &format!("reflect{k}.factor"), *fct, f(&e["factor"])?);
    }
    let areas: Vec<_> = events.iter().filter_map(|e| if let Event::AreaTest { distance, limit, .. } = e { Some((*distance, *limit)) } else { None }).collect();
    let native_areas: Vec<_> = expected.iter().filter(|e| e["stub"] == "area_test").collect();
    c.discrete(tick, "area_test_count", areas.len() as i64, native_areas.len() as i64);
    for (k, ((d, l), e)) in areas.iter().zip(&native_areas).enumerate() {
        c.scalar(tick, &format!("area{k}.distance"), *d, f(&e["distance"])?);
        c.scalar(tick, &format!("area{k}.limit"), *l, f(&e["limit"])?);
    }
    Ok(())
}

/// Harness inputs per scenario (native_weapons_suite.py `cases`): muzzle, raw direction, lock.
fn scenario(name: &str) -> (Vec3, Vec3, Option<(Vec3, Vec3)>) {
    let muzzle = Vec3::new(0.0, 1.0, 0.0);
    match name {
        "lock_moving_target" => (muzzle, Vec3::Z, Some((Vec3::new(10.0, 1.0, 40.0), Vec3::new(5.0, 0.0, 0.0)))),
        "explosion_immune_target_oblique" => (muzzle, Vec3::new(0.0570488, 0.0, 0.9983714), None),
        _ => (muzzle, Vec3::Z, None),
    }
}

fn target_from(after: &Value) -> Result<Target> {
    let sus = after["susceptibility_a2"].as_array().context("susceptibility")?;
    let flags = after["flags_a8_ab"].as_array().context("flags")?;
    let mut susceptibility = [0u8; 6];
    for (k, v) in sus.iter().enumerate().take(6) {
        susceptibility[k] = i(v)? as u8;
    }
    let max = i(&after["max_88"])? as i16;
    Ok(Target {
        centre: v3(&after["position"])?,
        half: 0.5,
        damageable: Damageable {
            radius: f(&after["radius_20"])?,
            health: f32::from(max),
            max_health: max,
            damage_accum: 0.0,
            last_damage: 0.0,
            susceptibility,
            flags_a8: i(&flags[0])? as u8,
            flags_a9: 0,
            flags_aa: i(&flags[2])? as u8,
            flags_ab: i(&flags[3])? as u8,
            mask: i(&after["mask_44"])? as u32,
            creature: None,
            counter_8c: 0,
            timer_90: 0,
            last_hit_position: Vec3::ZERO,
        },
    })
}

fn projectile_case(defs: &Definitions, pool: &mut Pool, rng: &mut Lcg, case: &Value, weapons: &Value) -> Result<Value> {
    let weapon = case["weapon"].as_str().context("weapon")?;
    let name = case["scenario"].as_str().context("scenario")?;
    ensure!(case["status"] == "ok", "native case {weapon}/{name} did not complete");
    let mut c = Check::default();
    let (muzzle, direction, lock) = scenario(name);
    let targets_after = case["targets_after"].as_array().context("targets_after")?;
    let mut host = Host { wall_z: f(&case["wall_z"])?, lock, ..Default::default() };
    for t in targets_after {
        host.targets.push(target_from(t)?);
    }
    let seed_at_spawn = rng.seed;
    let spawn = &case["spawn"];
    c.discrete(-1, "pool_counter_at_spawn", i64::from(pool.frame_counter), i(&spawn["pool_frame_counter"])?);
    let request = SpawnRequest {
        projectile: i(&weapons[weapon]["projectile"])? as u8,
        muzzle,
        direction,
        team: 0,
        lock: lock.map(|_| Lock { target: 1, flags: 1, lock_type: 0 }),
        s0: 1.0,
        m: 0.0,
        shooter_velocity: Some(Vec3::ZERO),
        bullets_per_shot: 1,
        shooter_speed: 0.0,
        owner: None,
        loud_plasma: false,
    };
    let slot = pool.spawn(defs, &request, rng, &mut host).context("spawn returned no projectile")?;
    c.discrete(-1, "slot", slot as i64, 0);
    compare_state(&mut c, -1, &pool.slots[slot], &spawn["state"])?;
    compare_rays(&mut c, -1, &std::mem::take(&mut host.level_rays), &spawn["rays_at_spawn"])?;
    let sounds = host.events.iter().filter(|e| matches!(e, Event::SpawnSound { .. })).count() as i64;
    let native_sounds = spawn["stubs_at_spawn"].as_array().context("stubs")?.iter().filter(|e| e["stub"] == "audio_spawn").count() as i64;
    c.discrete(-1, "spawn_sound", sounds, native_sounds);
    host.events.clear();
    let rows = case["rows"].as_array().context("rows")?;
    let mut ticks = 0;
    for row in rows {
        let tick = i(&row["tick"])?;
        if let Some((pos, vel)) = host.lock.as_mut() {
            // Harness: position = f32(position + velocity·DT) evaluated in f64.
            let dt = f64::from(NATIVE_DT);
            *pos = Vec3::new(
                (f64::from(pos.x) + f64::from(vel.x) * dt) as f32,
                (f64::from(pos.y) + f64::from(vel.y) * dt) as f32,
                (f64::from(pos.z) + f64::from(vel.z) * dt) as f32,
            );
            if let Some(tp) = row.get("target_position") {
                c.vector(tick, "target_position", *pos, v3(tp)?);
            }
        }
        c.discrete(tick, "pool_counter_before", i64::from(pool.frame_counter), i(&row["pool_counter_before"])?);
        pool.update(defs, NATIVE_DT, rng, &mut host);
        ticks += 1;
        let p = &pool.slots[slot];
        c.discrete(tick, "active", i64::from(p.active), i64::from(row["active"].as_bool().context("active")?));
        compare_state(&mut c, tick, p, &row["state"])?;
        compare_rays(&mut c, tick, &std::mem::take(&mut host.level_rays), &row["level_rays"])?;
        compare_events(&mut c, tick, &std::mem::take(&mut host.events), &row["events"])?;
    }
    let still_active = pool.slots[slot].active;
    c.discrete(-2, "inactive_after_last_row", i64::from(!still_active), 1);
    for (k, (t, e)) in host.targets.iter().zip(targets_after).enumerate() {
        let d = &t.damageable;
        c.scalar(-2, &format!("target{k}.health"), d.health, f(&e["health_24"])?);
        c.scalar(-2, &format!("target{k}.damage_accum"), d.damage_accum, f(&e["damage_accum_30"])?);
        c.scalar(-2, &format!("target{k}.last_damage"), d.last_damage, f(&e["last_damage_38"])?);
        let flags = e["flags_a8_ab"].as_array().context("flags")?;
        c.discrete(-2, &format!("target{k}.flags_a9"), i64::from(d.flags_a9), i(&flags[1])?);
        // ForcePhysicsScale·m was 0 in every case: bodies must not have moved.
        c.vector(-2, &format!("target{k}.body_velocity"), Vec3::ZERO, v3(&e["body_velocity"])?);
    }
    Ok(json!({"weapon": weapon, "scenario": name, "ticks": ticks, "native_ticks": case["ticks_alive"],
        "lcg_seed_at_spawn": seed_at_spawn, "check": c.summary()}))
}

pub fn run(source: &GameSource, suite_path: &str, report_path: &str) -> Result<()> {
    let suite: Value = serde_json::from_slice(&fs::read(suite_path).with_context(|| format!("reading {suite_path}"))?)?;
    ensure!(suite["control_word"] == "0x7f", "this replay models 24-bit precision (control word 0x7f) only");
    let dt = f(&suite["dt"])?;
    ensure!(dt == NATIVE_DT, "suite dt {dt} differs from float32(1/60)");
    let text = |p: &str| -> Result<String> { Ok(String::from_utf8_lossy(&source.read(p)?).into_owned()) };
    let catalog = Catalog::parse(&text("weapontypes.cfg")?, &text("projectiletypes.cfg")?, &text("explosion.cfg")?, &text("impacttypes.cfg")?);
    let records = &suite["records"];
    let defs = Definitions::build(&catalog, tables(records)?);
    let mut summary = Vec::new();
    let mut total_failures = 0usize;

    let mut def_check = Check::default();
    compare_definitions(&defs, records, &mut def_check)?;
    total_failures += def_check.failures;
    println!("definitions: {} float + {} exact fields, {} failures", def_check.scalars, def_check.exact, def_check.failures);

    let mut timing_results = Vec::new();
    for run in suite["timing"].as_array().context("timing")? {
        let r = timing(&defs, run)?;
        let failures = r["check"]["failures"].as_u64().unwrap_or(0) as usize;
        total_failures += failures;
        println!(
            "timing {:22} {:32} frames {} shots {} failures {} max err {:.3e}",
            r["weapon"].as_str().unwrap_or(""),
            r["pattern"].as_str().unwrap_or(""),
            r["frames"],
            r["shots"],
            failures,
            r["check"]["max_abs_error"].as_f64().unwrap_or(0.0)
        );
        timing_results.push(r);
    }

    let mut pool = Pool::new(&defs);
    let mut rng = Lcg::new(0);
    let mut projectile_results = Vec::new();
    for case in suite["projectiles"].as_array().context("projectiles")? {
        let r = projectile_case(&defs, &mut pool, &mut rng, case, &records["weapons"])?;
        let ch = &r["check"];
        let failures = ch["failures"].as_u64().unwrap_or(0) as usize;
        total_failures += failures;
        println!(
            "case {:22} {:32} ticks {:3}/{:3} fields {:6} failures {:5} first {:>5} max err {:.3e} not-bit-identical {}",
            r["weapon"].as_str().unwrap_or(""),
            r["scenario"].as_str().unwrap_or(""),
            r["ticks"],
            r["native_ticks"],
            ch["float_fields"].as_u64().unwrap_or(0) + ch["exact_fields"].as_u64().unwrap_or(0),
            failures,
            ch["first_failure_tick"].as_i64().map_or("-".into(), |t| t.to_string()),
            ch["max_abs_error"].as_f64().unwrap_or(0.0),
            ch["float_fields_not_bit_identical"]
        );
        summary.push(json!({"case": format!("{}/{}", r["weapon"].as_str().unwrap_or(""), r["scenario"].as_str().unwrap_or("")),
            "failures": failures}));
        projectile_results.push(r);
    }
    let unsupported: BTreeMap<_, _> = pool.diagnostics.unsupported.clone();
    println!(
        "total failures {total_failures}; unsupported-path hits {}; definition issues {}; pool warnings {}",
        pool.diagnostics.unsupported_total(),
        defs.issues.len(),
        pool.diagnostics.warnings.len()
    );
    let report = json!({
        "suite": suite_path,
        "tolerance": "2e-6 abs + 2e-6 rel (floats); exact for integers, flags and counts",
        "precision_model": "f32 (x87 control word 0x7f)",
        "host_fixture": "analytic planes in f64 as the harness; AABB targets (half 0.5) tested before the level and clipping it; explosion candidates in reverse insertion order; closest point = clamp",
        "total_failures": total_failures,
        "definitions": def_check.summary(),
        "definition_issues": defs.issues,
        "timing": timing_results,
        "projectiles": projectile_results,
        "unsupported": unsupported,
        "warnings": pool.diagnostics.warnings,
        "summary": summary,
    });
    fs::write(report_path, serde_json::to_vec_pretty(&report)?)?;
    Ok(())
}
