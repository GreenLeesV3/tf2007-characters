//! Replays the private native flight suite (air frames recorded from the original code under
//! emulation) through tf_core::flight, one frame at a time: each frame starts from the native
//! state at flight-model entry (after the body read-back) and is compared with the native state
//! when the air frame returns (before the physics step, which is a host boundary).
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::fs;
use tf_core::flight::{AirInput, AirState, camera_pitch_units, for_type, render_matrix, step_native};
use tf_core::glam::Vec3;

fn v3(v: &Value) -> Result<Vec3> {
    Ok(Vec3::from_array(numbers(v)?))
}
fn numbers<const N: usize>(v: &Value) -> Result<[f32; N]> {
    let values = v.as_array().context("expected numeric array")?;
    ensure!(values.len() == N, "expected {N} values, got {}", values.len());
    let mut out = [0.0; N];
    for (dst, src) in out.iter_mut().zip(values) {
        *dst = f(src)?;
    }
    Ok(out)
}
fn f(v: &Value) -> Result<f32> {
    let x = v.as_f64().context("number")? as f32;
    ensure!(x.is_finite(), "non-finite flight value");
    Ok(x)
}

fn frames(case: &Value, count: usize) -> Result<&[Value]> {
    ensure!(case["status"] == "ok", "failed native case");
    let rows = case["rows"].as_array().context("rows")?;
    ensure!(count > 0 && rows.len() == count, "expected {count} frames, got {}", rows.len());
    for (index, row) in rows.iter().enumerate() {
        let frame = index + 1;
        ensure!(row["frame"].as_u64() == Some(frame as u64), "expected frame {frame}");
        ensure!(row["inputs"].is_object(), "missing input at frame {frame}");
        for key in ["model_in", "frame_out"] {
            ensure!(row["snaps"][key].is_object(), "missing {key} at frame {frame}, use a flight recording with snapshots");
        }
    }
    Ok(rows)
}

/// Load the flight state the port carries from a native snapshot.
fn load(s: &mut AirState, n: &Value) -> Result<()> {
    s.position = v3(&n["P"])?;
    s.velocity = v3(&n["V"])?;
    s.heading = v3(&n["H"])?;
    s.forward = v3(&n["F"])?;
    s.right = v3(&n["R"])?;
    s.strafe_filter = f(&n["strafe_filter"])?;
    s.yaw_rate = f(&n["yaw_rate_2bc"])?;
    s.top_speed = f(&n["top_speed_25c"])?;
    s.min_speed = f(&n["min_speed_334"])?;
    s.thrust_mult = f(&n["thrust_mult_304"])?;
    s.target_y = f(&n["target_y_164"])?;
    s.ground_y = f(&n["ground_1a0"][1])?;
    s.fuel_used = f(&n["boost"]["used_318"])?;
    s.start_timer = f(&n["boost"]["start_31c"])?;
    s.cooldown = f(&n["boost"]["cooldown_320"])?;
    s.boosting = n["a2d"].as_u64().context("a2d")? & 0x40 != 0;
    s.pitch = f(&n["pitch_294"])?;
    s.bank = f(&n["bank_28c"])?;
    s.idle = f(&n["idle_2c0"])?;
    s.climb_acc = f(&n["climb_acc_2b4"])?;
    Ok(())
}

pub fn run(path: &str, report: &str) -> Result<()> {
    let suite: Value = serde_json::from_slice(&fs::read(path)?)?;
    let dt = f(&suite["dt"])?;
    ensure!(dt > 0.0 && suite["failures"] == 0, "invalid time step or native failures");
    let count = suite["frames"].as_u64().context("missing frame count")? as usize;
    let recordings = suite["cases"].as_array().context("cases")?;
    ensure!(!recordings.is_empty(), "empty flight suite");
    let mut cases = Vec::new();
    let (mut total_fail, mut total_checks, mut total_exact, mut worst) = (0usize, 0usize, 0usize, 0f64);
    for case in recordings {
        let kind = case["ddrivetype"].as_u64().context("type")? as u32;
        let spec = for_type(kind).with_context(|| format!("no air spec for type {kind}"))?;
        let i = &case["initial"];
        let mut s = AirState::from_native(v3(&i["P"])?, v3(&i["V"])?, v3(&i["H"])?, f(&i["min_speed_334"])?, f(&i["target_y_164"])?);
        let (mut failures, mut checks, mut exact) = (std::collections::BTreeMap::<String, usize>::new(), 0usize, 0usize);
        let mut inexact = std::collections::BTreeMap::<String, usize>::new();
        let mut max_err = 0f64;
        let mut render_err = 0f32;
        let mut render_first = None;
        let mut render_by_index = [0f32; 16];
        let mut render_inexact = 0usize;
        let mut first_divergence = None;
        let mut prev_held = false;
        let mut prev_out: Option<Vec3> = None;
        let mut prev_smooth: Option<f32> = None;
        let rows = frames(case, count).with_context(|| format!("{} {}", case["form"], case["scenario"]))?;
        for row in rows {
            let frame = row["frame"].as_u64().context("frame")?;
            let snaps = &row["snaps"];
            let (model_in, out) = (&snaps["model_in"], &snaps["frame_out"]);
            load(&mut s, model_in)?;
            // Visual state the snapshot does not hold: carried from the port's previous frame.
            s.last_velocity = prev_out.unwrap_or(Vec3::ZERO);
            if let Some(v) = prev_smooth {
                s.climb_smooth = v;
            }
            let inp = &row["inputs"];
            let held = inp.get("boost").map(|v| v.as_bool().context("boost")).transpose()?.unwrap_or(false);
            let axis = |key: &str| inp.get(key).map(f).unwrap_or(Ok(0.0));
            let input = AirInput {
                x: axis("x")?,
                yaw2: axis("yaw2")?,
                throttle: axis("thr")?,
                camera_pitch: camera_pitch_units(axis("pitch_deg")?),
                boost_held: held,
                boost_pressed: held && !prev_held,
                player: true,
                lock_target: None,
            };
            prev_held = held;
            step_native(&mut s, &spec, input, Some(0.0), 250.0, dt).map_err(anyhow::Error::msg)?;
            prev_out = Some(v3(&out["V"])?);
            let mut check = |label: &str, actual: f32, expected: f32| {
                checks += 1;
                if actual.to_bits() == expected.to_bits() || actual == expected {
                    exact += 1;
                } else {
                    *inexact.entry(label.to_string()).or_default() += 1;
                }
                let e = (f64::from(actual) - f64::from(expected)).abs();
                max_err = max_err.max(e);
                if !(e <= 2e-6 + 2e-6 * f64::from(expected).abs()) {
                    if first_divergence.is_none() {
                        first_divergence = Some(json!({"frame": frame, "field": label, "actual": actual, "expected": expected}));
                    }
                    *failures.entry(label.to_string()).or_default() += 1;
                }
            };
            for (name, actual) in [("P", s.position), ("V", s.velocity), ("H", s.heading), ("F", s.forward), ("R", s.right)] {
                let expected = v3(&out[name])?;
                for k in 0..3 {
                    check(&format!("{name}[{k}]"), actual[k], expected[k]);
                }
            }
            check("strafe_filter", s.strafe_filter, f(&out["strafe_filter"])?);
            check("yaw_rate", s.yaw_rate, f(&out["yaw_rate_2bc"])?);
            check("top_speed", s.top_speed, f(&out["top_speed_25c"])?);
            check("min_speed", s.min_speed, f(&out["min_speed_334"])?);
            check("thrust_mult", s.thrust_mult, f(&out["thrust_mult_304"])?);
            check("target_y", s.target_y, f(&out["target_y_164"])?);
            check("boost_used", s.fuel_used, f(&out["boost"]["used_318"])?);
            check("boost_start", s.start_timer, f(&out["boost"]["start_31c"])?);
            check("boost_cooldown", s.cooldown, f(&out["boost"]["cooldown_320"])?);
            check("boosting", s.boosting as u8 as f32, (out["a2d"].as_u64().context("output flags")? & 0x40 != 0) as u8 as f32);
            check("idle", s.idle, f(&out["idle_2c0"])?);
            check("climb_acc", s.climb_acc, f(&out["climb_acc_2b4"])?);
            let smooth = f(&row["climb_smooth_2b0"])?;
            check("climb_smooth", s.climb_smooth, smooth);
            prev_smooth = Some(smooth);
            check("pitch", s.pitch, f(&out["pitch_294"])?);
            check("bank", s.bank, f(&out["bank_28c"])?);
            check("barrel_roll", s.barrel_roll, f(&row["barrel_32c"])?);
            // Render matrix (visual): tolerance report only.
            let native = numbers::<16>(&row["render_matrix"]).context("render matrix")?;
            let ours = render_matrix(&s, &spec, input.camera_pitch, dt).to_cols_array();
            // The native jet lean leaves 1.0 in R.w and U.w (ignored by its draw): compare xyz rows.
            for k in [0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, 15] {
                let e = (ours[k] - native[k]).abs();
                render_err = render_err.max(e);
                render_by_index[k] = render_by_index[k].max(e);
                render_inexact += (e > 0.0) as usize;
                if e > 0.0 && render_first.is_none() {
                    render_first = Some(json!({"frame": frame, "index": k, "ours": ours, "native": native,
                        "speed": s.speed, "climb_smooth": s.climb_smooth, "P": s.position.to_array(), "Pprev": s.previous_position.to_array()}));
                }
            }
        }
        let failed: usize = failures.values().sum();
        total_fail += failed;
        total_checks += checks;
        total_exact += exact;
        worst = worst.max(max_err);
        println!(
            "{} {}: frames {} checks {} exact {} failures {} max_error {:.3e} render {:.2e} by_field {:?} inexact {:?} first {}",
            case["form"].as_str().unwrap_or("?"),
            case["scenario"].as_str().unwrap_or("?"),
            case["rows"].as_array().map_or(0, Vec::len),
            checks,
            exact,
            failed,
            max_err,
            render_err,
            failures,
            inexact,
            first_divergence.clone().unwrap_or(Value::Null)
        );
        cases.push(json!({"form": case["form"], "scenario": case["scenario"], "checks": checks, "exact": exact,
            "failures": failed, "by_field": failures, "inexact": inexact, "render_max_abs": render_err, "render_first_divergence": render_first, "render_by_index": render_by_index, "render_inexact": render_inexact, "max_error": max_err, "first_divergence": first_divergence}));
    }
    fs::write(
        report,
        serde_json::to_vec_pretty(&json!({"mode": "per-frame replay from flight-model entry to air-frame return",
            "cases": cases, "checks": total_checks, "exact": total_exact, "failures": total_fail, "max_error": worst}))?,
    )?;
    println!("flight-suite: checks {total_checks} exact {total_exact} failures {total_fail} max_error {worst:.3e}");
    ensure!(total_fail == 0, "{total_fail} flight differences beyond tolerance");
    Ok(())
}

#[test]
fn reject_incomplete_or_disordered_flight_recordings() {
    let row = json!({"frame":1, "inputs":{}, "snaps":{"model_in":{}, "frame_out":{}}});
    let mut case = json!({"status":"ok", "rows":[row]});
    assert!(frames(&case, 1).is_ok());
    assert!(frames(&case, 2).is_err());
    case["rows"] = json!([row, row]);
    assert!(frames(&case, 2).is_err());
    case["rows"][0]["snaps"] = Value::Null;
    assert!(frames(&case, 2).unwrap_err().to_string().contains("model_in"));
    assert!(v3(&json!([0, 0])).is_err());
    assert!(numbers::<16>(&json!([1, 2])).is_err());
    assert!(f(&json!(1e100)).is_err());
}
