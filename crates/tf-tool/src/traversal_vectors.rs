//! Independent private traversal vectors; synthetic world/collision is excluded.
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::fs;
use tf_core::traversal as t;

fn scalar(v: &Value, key: &str) -> Result<f32> {
    let n = v[key]
        .as_f64()
        .with_context(|| format!("Missing scalar {key}"))? as f32;
    ensure!(n.is_finite(), "Nonfinite scalar {key}");
    Ok(n)
}
fn flag(v: &Value, key: &str) -> Result<bool> {
    v[key]
        .as_bool()
        .with_context(|| format!("Missing flag {key}"))
}
fn vector<const N: usize>(v: &Value, key: &str) -> Result<[f32; N]> {
    let values = v[key]
        .as_array()
        .with_context(|| format!("Missing vector {key}"))?;
    ensure!(values.len() == N, "Wrong vector size {key}");
    let mut out = [0.0; N];
    for (dst, value) in out.iter_mut().zip(values) {
        *dst = value.as_f64().context("Non-numeric vector component")? as f32;
        ensure!(dst.is_finite(), "Nonfinite vector component");
    }
    Ok(out)
}
#[derive(Default)]
struct Comparison {
    scalars: usize,
    differing_bits: usize,
    max_error: f64,
    failures: Vec<Value>,
}
impl Comparison {
    fn scalar(&mut self, label: &str, actual: f32, expected: f32) {
        self.scalars += 1;
        self.differing_bits += usize::from(actual.to_bits() != expected.to_bits());
        let error = (f64::from(actual) - f64::from(expected)).abs();
        self.max_error = self.max_error.max(error);
        if !actual.is_finite() || error > 2e-6 + 2e-6 * f64::from(expected).abs() {
            self.failures
                .push(json!({"stage":label,"actual":actual,"expected":expected}));
        }
    }
    fn discrete(&mut self, label: &str, actual: Value, expected: &Value) {
        if &actual != expected {
            self.failures
                .push(json!({"stage":label,"actual":actual,"expected":expected}));
        }
    }
    fn vector(&mut self, label: &str, actual: [f32; 3], expected: [f32; 3]) {
        for axis in 0..3 {
            self.scalar(&format!("{label}[{axis}]"), actual[axis], expected[axis]);
        }
    }
}

pub fn compare(input: &str, output: &str) -> Result<()> {
    let data: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = |name: &str| -> Result<&Vec<Value>> {
        let list = data[name]
            .as_array()
            .with_context(|| format!("Missing suite {name}"))?;
        ensure!(!list.is_empty(), "Empty {name} suite");
        Ok(list)
    };
    let mut c = Comparison::default();
    for (i, v) in cases("vertical")?.iter().enumerate() {
        ensure!(
            scalar(v, "outer_gravity")? == -9.8 && scalar(v, "inner_gravity")? == -19.6,
            "Unsupported nonordinary gravity profile"
        );
        let actual = t::vertical_step(
            scalar(v, "velocity")?,
            scalar(v, "dt")?,
            flag(v, "outer_enabled")?,
            flag(v, "body_active")?,
            flag(v, "body_gravity")?,
            flag(v, "inner_blocked")?,
        )
        .map_err(anyhow::Error::msg)?;
        let expected = &v["expected"];
        for (key, value) in [
            ("after_outer", actual.after_outer),
            ("proposed_displacement", actual.proposed_displacement),
            ("after_wrapper", actual.after_wrapper),
            ("after_inner", actual.after_inner),
        ] {
            c.scalar(
                &format!("vertical/{i}/{key}"),
                value,
                scalar(expected, key)?,
            );
        }
        let label = format!("vertical/{i}/displacement");
        if let Some(value) = actual.displacement {
            c.scalar(&label, value, scalar(expected, "displacement")?);
        } else {
            c.discrete(&label, Value::Null, &expected["displacement"]);
        }
        c.scalar(
            &format!("vertical/{i}/inverse_dt"),
            t::inverse_timestep(scalar(v, "dt")?).map_err(anyhow::Error::msg)?,
            scalar(v, "inverse_dt")?,
        );
    }
    for (i, v) in cases("air_control")?.iter().enumerate() {
        let actual = t::air_step(
            vector::<3>(v, "velocity")?.into(),
            vector::<2>(v, "input")?.into(),
            scalar(v, "input_magnitude")?,
            scalar(v, "scale")?,
            scalar(v, "dt")?,
            u32::try_from(v["substate"].as_u64().context("Missing air substate")?)?,
            flag(v, "movement_enabled")?,
        )
        .map_err(anyhow::Error::msg)?;
        c.vector(
            &format!("air/{i}/velocity"),
            actual.velocity.to_array(),
            vector(v, "expected")?,
        );
        let branch = if actual.skipped {
            "skipped"
        } else if actual.heading_direction.is_some() {
            "accelerated"
        } else {
            "damped"
        };
        c.discrete(&format!("air/{i}/branch"), json!(branch), &v["branch"]);
        c.vector(
            &format!("air/{i}/direction"),
            actual
                .heading_direction
                .map_or([9.0, 8.0, 7.0], |v| v.to_array()),
            vector(v, "expected_direction")?,
        );
    }
    for (i, v) in cases("launch")?.iter().enumerate() {
        let flags = v["actor_flags"].as_u64().context("Missing launch flags")?;
        let actual = t::launch(t::LaunchInput {
            velocity: vector::<3>(v, "velocity")?.into(),
            body_velocity: vector::<3>(v, "body_velocity")?.into(),
            direction: vector::<3>(v, "direction")?.into(),
            power: scalar(v, "power")?,
            airborne: flag(v, "airborne")?,
            already_launching: flags & 0x200000 != 0,
            special_surface: flags & 0x1000000 != 0,
            allow_airborne: flag(v, "allow_airborne")?,
            attached: flag(v, "attached")?,
        })
        .map_err(anyhow::Error::msg)?;
        c.vector(
            &format!("launch/{i}/actor"),
            actual.velocity.to_array(),
            vector(v, "expected")?,
        );
        c.vector(
            &format!("launch/{i}/body"),
            actual.body_velocity.to_array(),
            vector(v, "expected_body_velocity")?,
        );
        c.discrete(
            &format!("launch/{i}/applied"),
            json!(actual.applied),
            &v["applied"],
        );
        c.discrete(
            &format!("launch/{i}/actor_flags"),
            json!(flags | if actual.applied { 0x200000 } else { 0 }),
            &v["expected_actor_flags"],
        );
        c.discrete(
            &format!("launch/{i}/physics_flags"),
            json!(u8::from(actual.applied)),
            &v["expected_physics_flags"],
        );
    }
    for (i, v) in cases("inverse_dt")?.iter().enumerate() {
        c.scalar(
            &format!("inverse_dt/{i}"),
            t::inverse_timestep(scalar(v, "dt")?).map_err(anyhow::Error::msg)?,
            scalar(v, "expected")?,
        );
    }
    let counts = json!({"vertical":cases("vertical")?.len(),"air_control":cases("air_control")?.len(),
        "launch":cases("launch")?.len(),"inverse_dt":cases("inverse_dt")?.len()});
    fs::write(
        output,
        serde_json::to_vec_pretty(&json!({"cases":counts,"scalar_values":c.scalars,
        "different_float_bits":c.differing_bits,"max_absolute_error":c.max_error,
        "absolute_tolerance":2e-6,"relative_tolerance":2e-6,"failure_count":c.failures.len(),
        "failures":c.failures,"scope":"Isolated traversal arithmetic, gates and direction outputs; collision and full actor scheduling excluded"}))?,
    )?;
    println!(
        "Traversal {counts}: {} values, {} failures; maximum error {}",
        c.scalars,
        c.failures.len(),
        c.max_error
    );
    ensure!(c.failures.is_empty(), "Native traversal comparison failed");
    Ok(())
}
