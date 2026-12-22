//! Compare private, independently generated animation vectors with the Rust reader.
//! No executable, native addresses or derived vectors are embedded in this tool.
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::{collections::BTreeMap, fs};
use tf_source::GameSource;

pub fn clock(input: &str, output: &str) -> Result<()> {
    let data: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = data.as_array().context("Expected blend-clock vectors")?;
    ensure!(!cases.is_empty(), "Blend-clock oracle contains no cases");
    let mut failures = Vec::new();
    for (index, case) in cases.iter().enumerate() {
        let value = |key: &str| -> Result<f32> {
            Ok(case[key].as_f64().context("Missing clock scalar")? as f32)
        };
        let (actual, promoted) = tf_core::crossfade::advance_weight(
            value("old_weight")?,
            value("dt")?,
            value("duration")?,
        )
        .map_err(anyhow::Error::msg)?;
        let expected = value("expected_weight")?;
        if actual.to_bits() != expected.to_bits() || case["promoted"].as_bool() != Some(promoted) {
            failures.push(json!({"case":index,"actual":actual,"expected":expected,"promoted":promoted,"expected_promoted":case["promoted"]}));
        }
    }
    fs::write(
        output,
        serde_json::to_vec_pretty(
            &json!({"cases":cases.len(),"failure_count":failures.len(),"failures":failures,"comparison":"Float output bits and promotion decisions exact"}),
        )?,
    )?;
    println!("{} clock cases; {} failures", cases.len(), failures.len());
    ensure!(failures.is_empty(), "Blend-clock oracle mismatch");
    Ok(())
}

pub fn initial(input: &str, output: &str) -> Result<()> {
    let data: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = data
        .as_array()
        .context("Expected initial-context vector array")?;
    ensure!(
        !cases.is_empty(),
        "Initial-context oracle contains no cases"
    );
    let mut failures = Vec::new();
    for (index, case) in cases.iter().enumerate() {
        let source = case["source"].as_array().context("Missing source row")?;
        let expected = case["expected"]
            .as_array()
            .context("Missing expected row")?;
        ensure!(
            source.len() == 9 && expected.len() == 9,
            "Expected nine channels"
        );
        let flags = u8::try_from(case["flags"].as_u64().context("Missing source flags")?)?;
        let mut row = [0.0; 9];
        for (out, v) in row.iter_mut().zip(source) {
            *out = v.as_f64().context("Invalid source scalar")? as f32;
        }
        let actual = tf_core::blend::initialize(&[row], &[flags]).map_err(anyhow::Error::msg)?;
        for (channel, v) in expected.iter().enumerate() {
            let expected = v.as_f64().context("Invalid expected scalar")? as f32;
            if actual[0][channel] != expected {
                failures.push(json!({"case":index,"channel":channel,"expected":expected,"actual":actual[0][channel]}));
            }
        }
        ensure!(
            case["expected_flags"].as_u64() == Some(u64::from(flags)),
            "Initial context flag mismatch"
        );
    }
    fs::write(
        output,
        serde_json::to_vec_pretty(
            &json!({"cases":cases.len(),"values":cases.len()*9,"failure_count":failures.len(),"failures":failures,"tolerance":0}),
        )?,
    )?;
    println!(
        "{} initial-context cases; {} failures",
        cases.len(),
        failures.len()
    );
    ensure!(failures.is_empty(), "Initial-context oracle mismatch");
    Ok(())
}

pub fn blend(input: &str, output: &str) -> Result<()> {
    let data: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = data.as_array().context("Expected blend vector array")?;
    ensure!(!cases.is_empty(), "Blend oracle contains no cases");
    let mut failures = Vec::new();
    let mut max_error = 0.0f64;
    for (index, case) in cases.iter().enumerate() {
        let row = |key: &str| -> Result<[f32; 9]> {
            let values = case[key].as_array().context("Missing blend row")?;
            ensure!(values.len() == 9, "Expected nine blend channels");
            let mut out = [0.0; 9];
            for (out, v) in out.iter_mut().zip(values) {
                *out = v.as_f64().context("Invalid blend scalar")? as f32;
            }
            Ok(out)
        };
        let current = row("current")?;
        let incoming = row("incoming")?;
        let expected = row("expected")?;
        let flag = |key: &str| -> Result<u8> {
            Ok(u8::try_from(
                case[key].as_u64().context("Missing blend flag")?,
            )?)
        };
        let weight = case["weight"].as_f64().context("Missing blend weight")? as f32;
        let (actual, flags) = tf_core::blend::blend(
            &[current],
            &[flag("current_flags")?],
            &[incoming],
            &[flag("incoming_flags")?],
            weight,
        )
        .map_err(anyhow::Error::msg)?;
        let expected_flag = flag("expected_flags")?;
        if flags[0] != expected_flag {
            failures.push(
                json!({"case":index,"stage":"flags","actual":flags[0],"expected":expected_flag}),
            );
        }
        for channel in 0..9 {
            let error = f64::from((actual[0][channel] - expected[channel]).abs());
            max_error = max_error.max(error);
            if error > 0.000002 {
                failures.push(json!({"case":index,"channel":channel,"actual":actual[0][channel],"expected":expected[channel],"error":error}));
            }
        }
    }
    fs::write(
        output,
        serde_json::to_vec_pretty(
            &json!({"cases":cases.len(),"values":cases.len()*9,"failure_count":failures.len(),"failures":failures,"max_absolute_error":max_error,"absolute_tolerance":0.000002}),
        )?,
    )?;
    println!(
        "{} blend cases; {} failures; maximum error {max_error}",
        cases.len(),
        failures.len()
    );
    ensure!(failures.is_empty(), "Blend oracle mismatch");
    Ok(())
}

pub fn facing(input: &str, output: &str) -> Result<()> {
    let data: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = data.as_array().context("Expected facing vector array")?;
    ensure!(!cases.is_empty(), "Facing oracle contains no cases");
    let mut failures = Vec::new();
    for (index, case) in cases.iter().enumerate() {
        let current = u16::try_from(case["current"].as_u64().context("Missing current angle")?)?;
        let target = u16::try_from(case["target"].as_u64().context("Missing target angle")?)?;
        let weight = case["weight"].as_f64().context("Missing facing weight")? as f32;
        let expected = u16::try_from(
            case["expected"]
                .as_u64()
                .context("Missing expected angle")?,
        )?;
        let actual = tf_core::facing::seek(current, target, weight).map_err(anyhow::Error::msg)?;
        if actual != expected {
            failures.push(json!({"case":index,"expected":expected,"actual":actual}));
        }
    }
    fs::write(
        output,
        serde_json::to_vec_pretty(
            &json!({"cases":cases.len(),"failure_count":failures.len(),"failures":failures,"tolerance":0}),
        )?,
    )?;
    println!("{} facing cases; {} failures", cases.len(), failures.len());
    ensure!(failures.is_empty(), "Facing oracle mismatch");
    Ok(())
}

pub fn rotation(input: &str, table_path: &str, output: &str) -> Result<()> {
    let cases: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = cases.as_array().context("Expected rotation vector array")?;
    ensure!(!cases.is_empty(), "Rotation oracle contains no cases");
    let bytes = fs::read(table_path)?;
    ensure!(
        bytes.len() == 32768 * 4,
        "Expected 32768 native float table entries"
    );
    // The game builds its table after Direct3D switches the FPU to 24-bit precision; a table
    // supplied from a 0x7f run selects the single-precision kernel.
    let single = tf_core::rotation::sine_table_single()
        .iter()
        .zip(bytes.chunks_exact(4))
        .all(|(&a, raw)| a.to_bits() == u32::from_le_bytes(raw.try_into().unwrap()));
    let table = if single { tf_core::rotation::sine_table_single() } else { tf_core::rotation::sine_table() };
    let mut table_differences = 0usize;
    let mut max_table_error = 0.0f64;
    for (&actual, raw) in table
        .iter()
        .zip(bytes.chunks_exact(4))
    {
        let expected = f32::from_le_bytes(raw.try_into().unwrap());
        ensure!(expected.is_finite(), "Nonfinite native table entry");
        table_differences += usize::from(actual.to_bits() != expected.to_bits());
        max_table_error = max_table_error.max(f64::from((actual - expected).abs()));
    }
    let tolerance = 0.0000002f64;
    let mut failures = Vec::new();
    let mut max_error = 0.0f64;
    for (index, case) in cases.iter().enumerate() {
        let angles = case["angles"]
            .as_array()
            .context("Missing integer angles")?;
        ensure!(angles.len() == 3, "Expected three angles");
        let mut units = [0; 3];
        for (out, value) in units.iter_mut().zip(angles) {
            *out = i32::try_from(value.as_i64().context("Invalid integer angle")?)?;
        }
        let radians = case["radians"]
            .as_array()
            .context("Missing source radians")?;
        ensure!(radians.len() == 3, "Expected three radian values");
        for (axis, (&expected, value)) in units.iter().zip(radians).enumerate() {
            let radians = value.as_f64().context("Invalid source radian")? as f32;
            let actual = if single {
                tf_core::rotation::angle_units_single(radians)
            } else {
                tf_core::rotation::angle_units(radians)
            }
            .map_err(anyhow::Error::msg)?;
            if actual != expected {
                failures.push(
                    json!({"case":index,"angle_axis":axis,"actual":actual,"expected":expected}),
                );
            }
        }
        let matrix = if single { tf_core::rotation::from_units_single(units) } else { tf_core::rotation::from_units(units) }
            .to_cols_array();
        let expected = case["expected"].as_array().context("Missing matrix")?;
        ensure!(expected.len() == 16, "Expected sixteen matrix values");
        for (element, (&actual, value)) in matrix.iter().zip(expected).enumerate() {
            let expected = value.as_f64().context("Invalid matrix scalar")?;
            let error = (f64::from(actual) - expected).abs();
            max_error = max_error.max(error);
            if error > tolerance {
                failures.push(
                    json!({"case":index,"element":element,"actual":actual,"expected":expected}),
                );
            }
        }
    }
    let report = json!({"cases":cases.len(),"matrix_values":cases.len()*16,"table_values":32768,
        "table_bit_differences":table_differences,"table_max_absolute_error":max_table_error,
        "matrix_max_absolute_error":max_error,"absolute_tolerance":tolerance,
        "failure_count":failures.len(),"failures":failures,
        "evidence":"Original rotation kernel and initializer vectors supplied privately; emulator/hardware distinction remains"});
    fs::write(output, serde_json::to_vec_pretty(&report)?)?;
    println!(
        "{} rotation cases ({}); {table_differences} table bit differences; {} matrix failures; maximum error {max_error}",
        cases.len(),
        if single { "24-bit precision" } else { "extended precision" },
        failures.len()
    );
    ensure!(
        failures.is_empty() && max_table_error <= tolerance,
        "Rotation oracle mismatch"
    );
    Ok(())
}

pub fn compare(source: &GameSource, input: &str, output: &str) -> Result<()> {
    // TF_PRECISION=24 selects the in-game 24-bit rotation kernel (vectors from a 0x7f oracle run).
    tf_core::rotation::set_in_game_precision(std::env::var("TF_PRECISION").is_ok_and(|v| v == "24"));
    let data: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = data
        .as_array()
        .context("Expected an array of animation vectors")?;
    ensure!(!cases.is_empty(), "Animation oracle contains no cases");
    let mut clips = BTreeMap::new();
    let mut failures = Vec::new();
    let mut values = 0usize;
    let mut max_absolute = 0.0f64;
    let mut max_relative = 0.0f64;
    // Float outputs from x87 and Rust can differ by rounding. These thresholds
    // apply to scalar channels only, not pose matrices or controller decisions.
    let absolute_tolerance = 0.00001f64;
    let relative_tolerance = 0.000002f64;
    for (case_index, case) in cases.iter().enumerate() {
        let path = case["path"].as_str().context("Missing vector path")?;
        let time = case["source_frame"]
            .as_f64()
            .context("Missing source frame")? as f32;
        let node = usize::try_from(case["node"].as_u64().context("Missing node")?)?;
        let expected = case["expected"]
            .as_array()
            .context("Missing expected channels")?;
        ensure!(expected.len() == 9, "Expected nine scalar channels");
        if !clips.contains_key(path) {
            let clip = tf_formats::an3::parse(&source.read(path)?)
                .map_err(anyhow::Error::msg)
                .with_context(|| path.to_owned())?;
            clips.insert(path.to_owned(), clip);
        }
        let sampled = clips[path]
            .sample_source_frame(time)
            .map_err(anyhow::Error::msg)?;
        let row = sampled.get(node).context("Vector node outside clip")?;
        for (channel, (&actual, expected)) in row.iter().zip(expected).enumerate() {
            let expected = expected.as_f64().context("Expected finite scalar")?;
            ensure!(expected.is_finite(), "Nonfinite oracle scalar");
            let delta = (f64::from(actual) - expected).abs();
            max_absolute = max_absolute.max(delta);
            max_relative = max_relative.max(delta / expected.abs().max(absolute_tolerance));
            values += 1;
            if delta > absolute_tolerance + relative_tolerance * expected.abs() {
                failures.push(json!({"case":case_index,"path":path,"source_frame":time,
                    "node":node,"channel":channel,"expected":expected,"actual":actual,"absolute_error":delta}));
            }
        }
    }
    let report = json!({"cases":cases.len(),"clips":clips.len(),"scalar_values":values,
        "absolute_tolerance":absolute_tolerance,"relative_tolerance":relative_tolerance,
        "max_absolute_error":max_absolute,"max_relative_error":max_relative,
        "failure_count":failures.len(),"failures":failures,
        "evidence":"Comparison with supplied independent vectors; provenance belongs to their private generator. Not full animation or gameplay parity."});
    fs::write(output, serde_json::to_vec_pretty(&report)?)?;
    println!(
        "{} cases / {} clips / {values} scalars; {} failures; maximum absolute error {max_absolute}",
        cases.len(),
        clips.len(),
        failures.len()
    );
    ensure!(
        failures.is_empty(),
        "Animation scalar oracle mismatch; see {output}"
    );
    Ok(())
}

/// Native ordinary hierarchy 0x577050 vectors (research/notes/native_hierarchy_oracle.py) against
/// tf_core::pose::compose_pose, and the quaternion evaluator 0x5769a0 against compose_pose_quaternion. Native matrices are D3D row-major with the z-mirror conjugation the routine applies to
/// every local before the parent multiply; the port works in column vectors in the lab's mirrored frame, so each native
/// matrix is read as columns and conjugated by diag(1, 1, -1, 1) before the comparison.
pub fn hierarchy(input: &str, output: &str) -> Result<()> {
    let cases: Value = serde_json::from_slice(&fs::read(input)?)?;
    let cases = cases.as_array().context("Expected hierarchy vector array")?;
    ensure!(!cases.is_empty(), "Hierarchy oracle contains no cases");
    let floats = |v: &Value| -> Result<Vec<f32>> {
        v.as_array().context("Expected a float array")?.iter().map(|x| Ok(x.as_f64().context("Expected a float")? as f32)).collect()
    };
    let mirror = tf_core::glam::Mat4::from_scale(tf_core::glam::Vec3::new(1.0, 1.0, -1.0));
    let (mut bones, mut failures, mut max_error, mut max_scale_error, mut quaternion_cases) = (0usize, Vec::new(), 0.0f32, 0.0f32, 0usize);
    for (index, case) in cases.iter().enumerate() {
        let parents: Vec<Option<usize>> = case["parents"].as_array().context("parents")?.iter().map(|p| p.as_u64().map(|p| p as usize)).collect();
        let flags: Vec<u8> = case["flags"].as_array().context("flags")?.iter().map(|f| f.as_u64().unwrap_or(0) as u8).collect();
        let clip_nodes = case["clip_nodes"].as_u64().context("clip_nodes")? as usize;
        let mut records = Vec::new();
        for r in case["records"].as_array().context("records")? {
            records.push(<[f32; 16]>::try_from(floats(r)?).map_err(|_| anyhow::anyhow!("record size"))?);
        }
        let rows: Vec<Vec<f32>> = case["rows"].as_array().context("rows")?.iter().take(clip_nodes).map(floats).collect::<Result<_>>()?;
        // Rows of 10 floats (T, unit quaternion xyzw, S) come from the quaternion evaluator 0x5769a0 (the in-game
        // actor path); rows of 9 (T, R radians, S) from the ordinary path 0x577050.
        let quaternion = rows.first().is_some_and(|r| r.len() == 10);
        quaternion_cases += usize::from(quaternion);
        let pose = if quaternion {
            let padded: Vec<[f32; 12]> = rows.iter().map(|r| [r[0], r[1], r[2], 0.0, r[3], r[4], r[5], r[6], r[7], r[8], r[9], 0.0]).collect();
            tf_core::pose::compose_pose_quaternion(&parents, &flags[..clip_nodes], &padded, false)
        } else {
            let samples: Vec<[f32; 9]> = rows.iter().map(|r| <[f32; 9]>::try_from(r.as_slice()).map_err(|_| "row size".to_string())).collect::<Result<_, _>>().map_err(anyhow::Error::msg)?;
            tf_core::pose::compose_pose(&records, &records, &parents, &flags[..clip_nodes], &samples)
        }
        .map_err(anyhow::Error::msg)?;
        for (bone, expected) in case["expected"].as_array().context("expected")?.iter().enumerate() {
            bones += 1;
            let e = <[f32; 16]>::try_from(floats(expected)?).map_err(|_| anyhow::anyhow!("matrix size"))?;
            let native = mirror * tf_core::glam::Mat4::from_cols_array(&e) * mirror;
            let actual = pose.world[bone];
            let scale = native.to_cols_array().iter().fold(1.0f32, |m, v| m.max(v.abs()));
            let error = native.to_cols_array().iter().zip(actual.to_cols_array()).fold(0.0f32, |m, (a, b)| m.max((a - b).abs())) / scale;
            max_error = max_error.max(error);
            if error > 2e-5 {
                failures.push(json!({"case":index,"bone":bone,"flags":flags.get(bone),"parent":parents[bone],"relative_error":error,"native":native.to_cols_array(),"port":actual.to_cols_array()}));
            }
        }
        for (bone, expected) in case["expected_scale"].as_array().context("expected_scale")?.iter().enumerate().filter(|_| !quaternion) {
            let e = floats(expected)?;
            let a = pose.cumulative_scale[bone];
            let error = (a.x - e[0]).abs().max((a.y - e[1]).abs()).max((a.z - e[2]).abs()) / e.iter().fold(1.0f32, |m, v| m.max(v.abs()));
            max_scale_error = max_scale_error.max(error);
            if error > 2e-6 {
                failures.push(json!({"case":index,"bone":bone,"scale_ledger":true,"native":e,"port":a.to_array()}));
            }
        }
    }
    fs::write(
        output,
        serde_json::to_vec_pretty(&json!({"cases":cases.len(),"quaternion_cases":quaternion_cases,"bones":bones,"max_relative_error":max_error,"max_scale_error":max_scale_error,"failure_count":failures.len(),"failures":failures.iter().take(40).collect::<Vec<_>>(),"comparison":"world matrices within 2e-5 relative to the largest element; scale ledger within 2e-6"}))?,
    )?;
    println!("{} hierarchy cases / {} bones; max relative error {:e}; scale {:e}; {} failures", cases.len(), bones, max_error, max_scale_error, failures.len());
    ensure!(failures.is_empty(), "Hierarchy oracle mismatch");
    Ok(())
}
