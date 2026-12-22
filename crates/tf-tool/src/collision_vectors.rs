//! Replays private native character-solver trajectories through tf-core's mover.
//! Floor cases use the laboratory FlatFloor host; a mismatch there is reported per
//! case rather than hidden, because the native narrowphase is not ported yet.
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::{fs, path::Path};
use tf_core::mover::{CharacterWorld, Controller, EmptyWorld, FlatFloor, Profile, DEFAULT_MARGIN};
use tf_core::glam::Vec3;

fn f(v: &Value) -> Result<f32> {
    let n = v.as_f64().context("Non-numeric value")? as f32;
    ensure!(n.is_finite(), "Nonfinite value");
    Ok(n)
}
fn v3(v: &Value) -> Result<Vec3> {
    let a = v.as_array().context("Missing vector")?;
    ensure!(a.len() == 3, "Wrong vector size");
    Ok(Vec3::new(f(&a[0])?, f(&a[1])?, f(&a[2])?))
}

#[derive(Default)]
struct Case {
    scalars: usize,
    differing_bits: usize,
    max_error: f64,
    failures: Vec<Value>,
}
impl Case {
    fn scalar(&mut self, step: usize, label: &str, actual: f32, expected: f32) {
        self.scalars += 1;
        self.differing_bits += usize::from(actual.to_bits() != expected.to_bits() && actual != expected);
        let error = (f64::from(actual) - f64::from(expected)).abs();
        self.max_error = self.max_error.max(error);
        if error > 2e-6 + 2e-6 * f64::from(expected).abs() {
            self.failures
                .push(json!({"step":step,"stage":label,"actual":actual,"expected":expected}));
        }
    }
    fn vector(&mut self, step: usize, label: &str, actual: Vec3, expected: Vec3) {
        for axis in 0..3 {
            self.scalar(step, &format!("{label}[{axis}]"), actual[axis], expected[axis]);
        }
    }
    fn discrete(&mut self, step: usize, label: &str, actual: i64, expected: i64) {
        if actual != expected {
            self.failures
                .push(json!({"step":step,"stage":label,"actual":actual,"expected":expected}));
        }
    }
}

fn replay(case: &Value, world: &mut impl CharacterWorld, profile: Profile) -> Result<Case> {
    let mut out = Case::default();
    let dt = f(&case["dt"])?;
    let foot = f(&case["initial_foot_y"])?;
    let vy = f(&case["initial_velocity_y"])?;
    let xz = case["initial_velocity_xz"].as_array().map_or(Ok([0.0, 0.0]), |a| -> Result<_> {
        Ok([f(&a[0])?, f(&a[1])?])
    })?;
    let mut c = Controller::new(profile, Vec3::new(0.0, foot, 0.0));
    c.velocity = Vec3::new(xz[0], vy, xz[1]);
    // The fixture seeds controller launch motion exactly when vy > 0.
    c.support.launch_motion = vy > 0.0;
    let steps = case["steps"].as_array().context("Missing steps")?;
    ensure!(!steps.is_empty(), "Empty native trajectory");
    for row in steps {
        let step = row["step"].as_u64().context("Missing step")? as usize;
        let report = c.step(world, dt, Vec3::ZERO).map_err(anyhow::Error::msg)?;
        out.scalar(step, "after_outer_y", report.after_outer_y, f(&row["after_outer_y"])?);
        out.scalar(step, "after_wrapper_y", report.after_wrapper_y, f(&row["after_wrapper_y"])?);
        out.vector(step, "position", c.position, v3(&row["position"])?);
        out.vector(step, "velocity", c.velocity, v3(&row["velocity"])?);
        out.vector(step, "body_velocity", c.body_velocity, v3(&row["body_velocity"])?);
        out.discrete(step, "flags", i64::from(c.flag_bits()), row["flags"].as_i64().context("flags")?);
        out.discrete(
            step,
            "support_counter",
            i64::from(c.support.missed_contacts),
            row["support_counter"].as_i64().context("counter")?,
        );
    }
    Ok(out)
}

pub fn compare(directory: &str, report: &str) -> Result<()> {
    let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).map_err(anyhow::Error::msg)?;
    let mut paths = fs::read_dir(directory)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("native-collision-") && n.ends_with(".json") && !n.contains("suite"))
        })
        .collect::<Vec<_>>();
    paths.sort();
    ensure!(!paths.is_empty(), "No native collision trajectories in {directory}");
    let mut cases = Vec::new();
    let (mut total_failures, mut total_scalars, mut worst) = (0usize, 0usize, 0f64);
    for path in &paths {
        let case: Value = serde_json::from_slice(&fs::read(path)?)?;
        let native = &case["profile"];
        for (key, actual) in [
            ("radius", profile.radius),
            ("half_segment", profile.half_segment),
            ("center_offset_y", profile.center_offset),
        ] {
            ensure!(f(&native[key])?.to_bits() == actual.to_bits(), "Profile {key} differs in {}", path.display());
        }
        let result = match case["mode"].as_str() {
            Some("empty") => replay(&case, &mut EmptyWorld, profile)?,
            Some("floor") => replay(&case, &mut FlatFloor::default(), profile)?,
            other => anyhow::bail!("Unknown mode {other:?} in {}", path.display()),
        };
        total_failures += result.failures.len();
        total_scalars += result.scalars;
        worst = worst.max(result.max_error);
        let name = Path::new(path).file_stem().and_then(|n| n.to_str()).unwrap_or("?");
        println!(
            "{name}: steps {} failures {} max_error {:.3e}",
            case["steps"].as_array().map_or(0, Vec::len),
            result.failures.len(),
            result.max_error
        );
        cases.push(json!({
            "case": name, "mode": case["mode"], "scalars": result.scalars,
            "differing_bits": result.differing_bits, "max_error": result.max_error,
            "failure_count": result.failures.len(),
            "first_failures": result.failures.iter().take(8).collect::<Vec<_>>(),
        }));
    }
    fs::write(
        report,
        serde_json::to_vec_pretty(&json!({
            "scope": "Native character solver trajectories vs tf-core mover; floor cases use the laboratory FlatFloor host, not a narrowphase port",
            "profile_bits_identical": true,
            "case_count": cases.len(), "scalar_count": total_scalars,
            "failure_count": total_failures, "max_error": worst, "cases": cases,
        }))?,
    )?;
    println!("cases {} scalars {total_scalars} failures {total_failures} max_error {worst:.3e}", paths.len());
    Ok(())
}
