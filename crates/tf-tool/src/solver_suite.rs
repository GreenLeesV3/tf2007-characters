//! Replays the private native collision suite (research reports native-collision-suite*.json)
//! through tf-core's solver port from each case's recorded initial state. Per step it compares
//! the controller state with the 2e-6 abs + 2e-6 rel tolerance, and as a diagnostic the event
//! trace (first divergence per case). The control word in the report selects the intermediate
//! model: 0x37f/0x27f -> f64 (x87 extended model), 0x7f -> f32 (24-bit precision control).
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Map, Value, json};
use std::fs;
use tf_core::glam::{Vec3, Vec4};
use tf_core::mover::{DEFAULT_MARGIN, Profile};
use tf_core::solver::{self, Character, Ext, Log, Settings, StaticWorld, Trace, Triangle};

fn f(v: &Value) -> Result<f32> {
    let n = v.as_f64().context("Non-numeric value")? as f32;
    ensure!(n.is_finite(), "Nonfinite value");
    Ok(n)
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
struct Case {
    scalars: usize,
    differing_bits: usize,
    max_error: f64,
    failures: Vec<Value>,
    failing_steps: Vec<usize>,
}
impl Case {
    fn fail(&mut self, step: usize, value: Value) {
        if self.failing_steps.last() != Some(&step) {
            self.failing_steps.push(step);
        }
        self.failures.push(value);
    }
    fn scalar(&mut self, step: usize, label: &str, actual: f32, expected: f32) {
        self.scalars += 1;
        self.differing_bits += usize::from(actual.to_bits() != expected.to_bits() && actual != expected);
        let error = (f64::from(actual) - f64::from(expected)).abs();
        self.max_error = self.max_error.max(error);
        if !close(f64::from(actual), f64::from(expected)) {
            self.fail(step, json!({"step":step,"stage":label,"actual":actual,"expected":expected}));
        }
    }
    fn vector(&mut self, step: usize, label: &str, actual: &[f32], expected: &[f32]) {
        for (axis, (a, e)) in actual.iter().zip(expected).enumerate() {
            self.scalar(step, &format!("{label}[{axis}]"), *a, *e);
        }
    }
    fn discrete(&mut self, step: usize, label: &str, actual: i64, expected: i64) {
        if actual != expected {
            self.fail(step, json!({"step":step,"stage":label,"actual":actual,"expected":expected}));
        }
    }
}

fn vec_json(v: Vec3) -> Value {
    json!([v.x, v.y, v.z])
}

/// Rust trace event in the native suite's event schema.
fn trace_json(event: &Trace) -> Value {
    match event {
        Trace::Displacement(d) => json!({"event":"displacement","value":vec_json(*d)}),
        Trace::Iteration { index, mode, remaining, position } => json!({"event":"iteration","index":index,
            "mode":mode,"remaining":vec_json(*remaining),"position":vec_json(*position)}),
        Trace::ExitMinDisplacement => json!({"event":"exit_min_displacement"}),
        Trace::Cast { triangle, capsule, displacement, margin, result } => json!({"event":"cast",
            "triangle":triangle,"segment_top":vec_json(capsule.top),"segment_bottom":vec_json(capsule.bottom),
            "radius":capsule.radius,"displacement":vec_json(*displacement),"margin":margin,"loops":result.loops,
            "outcome":result.outcome.native_name(),"t":result.t,"distance_sq":result.distance_sq,
            "direction":vec_json(result.direction)}),
        Trace::Sweep(s) => json!({"event":"sweep","fraction":s.fraction,"normal":vec_json(s.normal),
            "hit":s.triangle.is_some(),"surface":s.surface.is_some()}),
        Trace::ExitNoHit(p) => json!({"event":"exit_no_hit","position":vec_json(*p)}),
        Trace::Classified { ground, flags } => json!({"event":"classified","ground":ground,"flags":flags}),
        Trace::Projected { remaining, velocity } => json!({"event":"projected","remaining":vec_json(*remaining),
            "velocity":vec_json(*velocity)}),
        Trace::ExitReversed => json!({"event":"exit_reversed"}),
        Trace::ExitGroundFound(p) => json!({"event":"exit_ground_found","position":vec_json(*p)}),
        Trace::StepDownBegin(p) => json!({"event":"step_down_begin","position":vec_json(*p)}),
        Trace::StepDownAfter { position, returned, flags } => json!({"event":"step_down_after",
            "position":vec_json(*position),"returned":u8::from(*returned),"flags":flags}),
        Trace::StepDownRestore => json!({"event":"step_down_restore"}),
        Trace::PairContacts { triangle, stuck, points, cache } => json!({"event":"pair_contacts",
            "caller": if *stuck { "stuck" } else { "depenetration" }, "triangle":triangle,
            "points": points.iter().map(|p| json!({"point":vec_json(p.point),"normal":vec_json(p.normal),
                "depth":p.depth,"index":p.index,
                "owner_a": if p.fallback { "node" } else { "capsule" },
                "owner_b": if p.fallback { "capsule" } else { "node" }})).collect::<Vec<_>>(),
            "cache": cache.to_vec()}),
        Trace::PenetrationContact(c) => json!({"event":"penetration_contact","normal":vec_json(c.normal),
            "depth":c.depth}),
        Trace::Depenetrate { contact, position } => json!({"event":"depenetrate","normal":vec_json(contact.normal),
            "depth":contact.depth,"position":vec_json(*position)}),
    }
}

/// Native vs Rust value: numbers within tolerance (integers exact unless either side is a float),
/// arrays element-wise, objects over the native keys.
fn same_value(n: &Value, r: &Value) -> bool {
    match n {
        Value::Array(a) => r.as_array().is_some_and(|b| {
            a.len() == b.len()
                && a.iter().zip(b).all(|(x, y)| match (x.as_f64(), y.as_f64()) {
                    (Some(x), Some(y)) => close(y, x),
                    _ => same_value(x, y),
                })
        }),
        Value::Object(m) => r.as_object().is_some_and(|o| m.iter().all(|(k, v)| o.get(k).is_some_and(|w| same_value(v, w)))),
        Value::Number(x) => match (x.as_f64(), r.as_f64()) {
            (Some(x), Some(y)) if n.is_f64() || r.is_f64() => close(f64::from(y as f32), f64::from(x as f32)),
            (Some(x), Some(y)) => x == y,
            _ => false,
        },
        n => n == r,
    }
}

/// First field that differs between a native and a Rust event (None = equal within tolerance).
fn event_difference(native: &Map<String, Value>, rust: &Value) -> Option<String> {
    // A no-hit sweep leaves the native result buffer stale (old normal, uninitialised surface).
    let stale = native.get("event").and_then(Value::as_str) == Some("sweep")
        && native.get("hit").and_then(Value::as_bool) == Some(false);
    for (key, n) in native {
        if stale && (key == "normal" || key == "surface") {
            continue;
        }
        let r = &rust[key.as_str()];
        let same = match key.as_str() {
            "surface" => (n.as_u64().unwrap_or(0) != 0) == r.as_bool().unwrap_or(false),
            _ => same_value(n, r),
        };
        if !same {
            return Some(key.clone());
        }
    }
    None
}

/// Discrete signature of an event (kind and branch-relevant fields).
fn signature(e: &Value) -> String {
    let mut s = e["event"].as_str().unwrap_or("?").to_string();
    for key in ["outcome", "triangle", "ground", "hit", "returned", "index", "mode", "caller"] {
        if !e[key].is_null() {
            s.push_str(&format!(" {key}={}", e[key]));
        }
    }
    if let Some(points) = e["points"].as_array() {
        s.push_str(&format!(" points={}", points.len()));
    }
    s
}

struct Outcome {
    case: Case,
    branch_mismatch_steps: usize,
    first_branch: Option<Value>,
    first_numeric: Option<Value>,
    /// Contact events (pair_contacts, penetration_contact, depenetrate) compared / differing, all
    /// steps (only for reports with the contact-list trace).
    contact_events: usize,
    contact_differences: usize,
    first_contact_difference: Option<Value>,
    stats: solver::Stats,
}

fn replay<X: Ext>(case: &Value, dt: f32, check_profile: bool, contact_trace: bool) -> Result<Outcome> {
    let p = &case["profile"];
    let profile = Profile {
        radius: f(&p["radius"])?,
        half_segment: f(&p["half_segment"])?,
        center_offset: f(&p["center_offset_y"])?,
        margin: f(&p["margin"])?,
    };
    if check_profile {
        let ported = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).map_err(anyhow::Error::msg)?;
        ensure!(ported == profile, "Profile::resize differs from the recorded 0x37f profile");
    }
    let mut settings = Settings::new(profile);
    settings.step_down = f(&p["step_down"])?;
    settings.walkable_cos = f(&p["slope_threshold"])?;
    settings.strict_cos = f(&p["steep_threshold_74"])?;
    let surface = case["surface_flags"].as_u64().map(|s| s as u16);
    let triangles = case["triangles"]
        .as_array()
        .context("Missing triangles")?
        .iter()
        .map(|t| -> Result<Triangle> {
            let v = t.as_array().context("Bad triangle")?;
            ensure!(v.len() == 3, "Bad triangle");
            Ok(Triangle { vertices: [v3(&v[0])?, v3(&v[1])?, v3(&v[2])?], surface })
        })
        .collect::<Result<Vec<_>>>()?;
    let mut world = StaticWorld::new(triangles);
    world.static_body = case["static_ground_bit"].as_i64().context("static bit")? != 0;
    // Optional host node words (cases from 2026-11-29): internal-edge bits and owner words.
    if let Some(bits) = case.get("edge_bits").and_then(Value::as_array) {
        world.internal_edges = bits.iter().map(|b| b.as_u64().map(|b| b as u8).context("edge bits")).collect::<Result<_>>()?;
    }
    if let Some(owners) = case.get("owners").and_then(Value::as_array) {
        world.owner_words = owners.iter().map(|o| o.as_u64().map(|o| o as u32).context("owner word")).collect::<Result<_>>()?;
    }
    let launch = case["launch_bit"].as_bool().context("launch bit")?;
    let extra = case["extra_flags"].as_u64().context("extra flags")? as u32;
    let mut c = Character::new(v3(&case["position"])?, v3(&case["velocity"])?, u32::from(launch) | extra);
    let mut out = Outcome {
        case: Case::default(),
        branch_mismatch_steps: 0,
        first_branch: None,
        first_numeric: None,
        contact_events: 0,
        contact_differences: 0,
        first_contact_difference: None,
        stats: solver::Stats::default(),
    };
    let rows = case["rows"].as_array().context("Missing rows")?;
    ensure!(!rows.is_empty(), "Empty native trajectory");
    for row in rows {
        let step = row["step"].as_u64().context("Missing step")? as usize;
        let mut log = Log::tracing();
        let report = solver::step::<X>(&mut c, &settings, &world, dt, Vec3::ZERO, &mut log).map_err(anyhow::Error::msg)?;
        out.stats.approximate_contacts += log.stats.approximate_contacts;
        out.stats.cast_iteration_caps += log.stats.cast_iteration_caps;
        let o = &mut out.case;
        o.scalar(step, "after_outer_y", report.after_outer_y, f(&row["after_outer_y"])?);
        o.scalar(step, "after_wrapper_y", report.after_wrapper_y, f(&row["after_wrapper_y"])?);
        o.vector(step, "position", &c.position.to_array(), &v3(&row["position"])?.to_array());
        o.vector(step, "velocity", &c.velocity.to_array(), &v3(&row["velocity"])?.to_array());
        o.vector(step, "body_velocity", &c.body_velocity.to_array(), &v3(&row["body_velocity"])?.to_array());
        let n = row["contact_normal"].as_array().context("contact normal")?;
        let n = Vec4::new(f(&n[0])?, f(&n[1])?, f(&n[2])?, f(&n[3])?);
        o.vector(step, "contact_normal", &c.ground_normal.to_array(), &n.to_array());
        o.discrete(step, "flags", i64::from(c.flags), row["flags"].as_i64().context("flags")?);
        o.discrete(step, "support_counter", i64::from(c.misses), row["support_counter"].as_i64().context("counter")?);
        o.discrete(step, "stuck_counter", i64::from(c.stuck), row["stuck_counter"].as_i64().context("stuck")?);
        o.discrete(
            step,
            "ground_surface_present",
            i64::from(c.ground_surface.is_some()),
            i64::from(row["ground_surface"].as_u64().unwrap_or(0) != 0),
        );
        if let Some((lo, hi, list)) = &log.query {
            let q = &row["query"];
            o.vector(step, "query_minimum", &lo.to_array(), &v3(&q["minimum"])?.to_array());
            o.vector(step, "query_maximum", &hi.to_array(), &v3(&q["maximum"])?.to_array());
            let mut sorted = list.clone();
            sorted.sort_unstable();
            let native: Vec<usize> = q["triangles"]
                .as_array()
                .context("query triangles")?
                .iter()
                .filter_map(|t| t.as_u64().map(|t| t as usize))
                .collect();
            o.discrete(step, "query_triangles_equal", i64::from(sorted == native), 1);
        }
        // Event trace diagnostics.
        let native = row["events"].as_array().context("Missing events")?;
        // Reports without the contact-list trace (all before 2026-11-29) have no pair_contacts events.
        let rust: Vec<Value> = log
            .trace
            .unwrap_or_default()
            .iter()
            .filter(|e| contact_trace || !matches!(e, Trace::PairContacts { .. }))
            .map(trace_json)
            .collect();
        let ns: Vec<String> = native.iter().map(signature).collect();
        let rs: Vec<String> = rust.iter().map(signature).collect();
        if ns != rs {
            out.branch_mismatch_steps += 1;
            if out.first_branch.is_none() {
                let index = ns.iter().zip(&rs).position(|(a, b)| a != b).unwrap_or(ns.len().min(rs.len()));
                out.first_branch = Some(json!({"step":step,"event_index":index,
                    "native":native.get(index),"rust":rust.get(index)}));
            }
        }
        if contact_trace && ns == rs {
            for (index, (n, r)) in native.iter().zip(&rust).enumerate() {
                let kind = n["event"].as_str().unwrap_or("");
                if !matches!(kind, "pair_contacts" | "penetration_contact" | "depenetrate") {
                    continue;
                }
                out.contact_events += 1;
                if let Some(field) = n.as_object().and_then(|n| event_difference(n, r)) {
                    out.contact_differences += 1;
                    if out.first_contact_difference.is_none() {
                        out.first_contact_difference = Some(json!({"step":step,"event_index":index,"field":field,
                            "native":n,"rust":r}));
                    }
                }
            }
        }
        if out.first_numeric.is_none() {
            for (index, (n, r)) in native.iter().zip(&rust).enumerate() {
                if signature(n) != signature(r) {
                    break;
                }
                if let Some(field) = n.as_object().and_then(|n| event_difference(n, r)) {
                    out.first_numeric = Some(json!({"step":step,"event_index":index,"field":field,
                        "native":n,"rust":r}));
                    break;
                }
            }
        }
    }
    Ok(out)
}

pub fn run(suite: &str, report: &str) -> Result<()> {
    let data: Value = serde_json::from_slice(&fs::read(suite).with_context(|| format!("Reading {suite}"))?)?;
    let word = data["control_word"].as_str().context("Missing control_word")?;
    let (extended, model) = match u32::from_str_radix(word.trim_start_matches("0x"), 16)? & 0x300 {
        0x300 => (true, "f64 (approximates 64-bit x87 extended; last-bit double-rounding differences possible)"),
        0x200 => (true, "f64 (exact model of 53-bit precision control)"),
        0x000 => (false, "f32 (24-bit precision control; extended exponent range not modelled)"),
        other => bail!("Unsupported precision control {other:#x}"),
    };
    let dt = f(&data["dt"])?;
    let contact_trace = data["contact_trace"].as_bool().unwrap_or(false);
    let cases = data["cases"].as_array().context("Missing cases")?;
    let (mut passing, mut total_failures, mut worst, mut skipped) = (0usize, 0usize, 0f64, 0usize);
    let mut branch_identical = 0usize;
    let (mut contact_events, mut contact_differences) = (0usize, 0usize);
    let mut out_cases = Vec::new();
    for case in cases {
        let name = case["name"].as_str().unwrap_or("?");
        if case["status"].as_str() != Some("ok") {
            skipped += 1;
            out_cases.push(json!({"case":name,"status":"native case not ok; skipped"}));
            continue;
        }
        let r = if extended {
            replay::<f64>(case, dt, word == "0x37f", contact_trace)?
        } else {
            replay::<f32>(case, dt, false, contact_trace)?
        };
        // A differing contact event (contact-trace reports only) fails the case as well.
        let failures = r.case.failures.len() + r.contact_differences;
        total_failures += failures;
        contact_events += r.contact_events;
        contact_differences += r.contact_differences;
        worst = worst.max(r.case.max_error);
        passing += usize::from(failures == 0);
        branch_identical += usize::from(r.branch_mismatch_steps == 0);
        let steps = case["rows"].as_array().map_or(0, Vec::len);
        println!(
            "{name}: steps {steps} failing_steps {} failures {failures} max_error {:.3e} branch_mismatch_steps {}{}",
            r.case.failing_steps.len(),
            r.case.max_error,
            r.branch_mismatch_steps,
            if r.stats.approximate_contacts + r.stats.cast_iteration_caps > 0 {
                format!(" approximate_contacts {} iteration_caps {}", r.stats.approximate_contacts, r.stats.cast_iteration_caps)
            } else {
                String::new()
            }
        );
        let mut row = json!({
            "case": name, "pass": failures == 0, "steps": steps, "scalars": r.case.scalars,
            "differing_bits": r.case.differing_bits, "max_error": r.case.max_error,
            "failure_count": failures, "failing_steps": r.case.failing_steps.len(),
            "first_failing_step": r.case.failing_steps.first(),
            "first_failures": r.case.failures.iter().take(12).collect::<Vec<_>>(),
            "branch_mismatch_steps": r.branch_mismatch_steps,
            "first_branch_divergence": r.first_branch, "first_numeric_event_divergence": r.first_numeric,
            "approximate_contacts": r.stats.approximate_contacts, "cast_iteration_caps": r.stats.cast_iteration_caps,
        });
        if contact_trace {
            row["contact_events"] = json!(r.contact_events);
            row["contact_event_differences"] = json!(r.contact_differences);
            row["first_contact_event_difference"] = json!(r.first_contact_difference);
        }
        out_cases.push(row);
    }
    let mut summary = json!({
        "scope": "Native collision suite vs tf-core solver port (StaticWorld lab host, oracle query order)",
        "control_word": word, "intermediates": model,
        "tolerance": "2e-6 abs + 2e-6 rel", "case_count": cases.len(), "skipped": skipped,
        "passing_cases": passing, "branch_identical_cases": branch_identical,
        "failure_count": total_failures, "max_error": worst, "cases": out_cases,
    });
    if contact_trace {
        summary["contact_events"] = json!(contact_events);
        summary["contact_event_differences"] = json!(contact_differences);
    }
    fs::write(report, serde_json::to_vec_pretty(&summary)?)?;
    println!(
        "solver-suite {word}: cases {} passing {passing} branch_identical {branch_identical} skipped {skipped} failures {total_failures} max_error {worst:.3e}{}",
        cases.len(),
        if contact_trace {
            format!(" contact_events {contact_events} differing {contact_differences}")
        } else {
            String::new()
        }
    );
    Ok(())
}
