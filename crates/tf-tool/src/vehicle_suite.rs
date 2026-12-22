//! Replays the private native ground-vehicle suite (research reports native-vehicle-suite*.json)
//! through tf-core's car port. Every case starts from its recorded state after the settle phase
//! and is driven by the recorded actor mask and analogue steer; each frame is compared (root
//! matrix, body, car scalars, handling fields after the car update and after the slot phase,
//! handling globals, nitro, input block and every wheel) with the 2e-6 abs + 2e-6 rel tolerance.
//! The standalone force-callback samples are replayed from their raw native words.
//! The report's control word selects the intermediate model (0x7f -> F24, 0x37f -> f64;
//! TF_VEHICLE_F32=1 uses plain f32 for 0x7f). The host is the oracle's floor
//! (`car::TriangleGround::oracle_floor`).
//! Settle phase: the parking contact joints keep accumulated impulses (the solver's warm start)
//! that the recording does not hold, so each case is simulated from the car init at the oracle's
//! spawn through the recorded settle phase (empty mask), compared at every recorded settle frame
//! (settle_trace, every tenth frame, and rest_after_settle), then through the rows.
//! TF_VEHICLE_FROM_REST=1 starts from rest_after_settle instead (impulses cold: zero).
//! Parking frames (recorded parked timer > 0: most of the settle phase and frame 181): compared as
//! usual; by default the body is then re-seeded from the recording (a diagnostic left from the
//! parking approximation; counted per case; TF_VEHICLE_NO_RESEED=1 disables it). The
//! "outside parking frames" bit counts exclude those frames.
//! [EMU] 2026-10-17, parking constraint ported (tf_core::car solve_parking), no re-seed:
//! 0x7f/F24 24/24 cases, every compared scalar of the settle and the rows bit-identical (also
//! with TF_VEHICLE_STRICT_ZERO); 0x37f/f64 6/6 within tolerance, 30 last-bit differences of
//! 338,778 (max 1.1e-16: ~1e-15 residual yaw rates while parked, one root z at frame 11), from
//! f64 standing in for the 64-bit x87 significand. TF_VEHICLE_FROM_REST (cold impulses): 0/24.
//! TF_VEHICLE_STRICT_ZERO=1 also counts +0/-0 as differing bits in the frame comparison.
//! TF_VEHICLE_PROBE=<n> prints the wheels of force-callback sample n.
//! The file is parsed case by case to keep memory bounded.
//!
//! Host (2026-11-28): every report replays on `car::LevelGround` (static triangles with internal
//! edge bits, body contacts, wheel rays through the car's cached triangle list as natively):
//! the old reports (bare engine world: -9.8 / 5 iterations / slop 0.01, floor bits 0) and the
//! game-world reports made by research/notes/native_vehicle_contact_suite.py (header
//! `game_world_config`: -14.715 / 4 / 0.05, the per-case `level_triangles` and
//! `triangle_edge_flags`, or the floor with its diagonal bits; the frame starts with the
//! upside-down rule 0x4310b0). Contact cases (`spawn_matrix` present) start at the car init on
//! the recorded spawn matrix (checked against `after_init`), apply the recorded initial velocity,
//! compare every settle row, and also compare per frame the body's contact joints (count, point,
//! normal, depth, mu, impulses), the car material, the upside-down timer, the triangle cache box
//! and count, the parking joints' impulses and the upright resets.
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value, json};
use std::fs;
use tf_core::car::{
    self, Car, CarSim, Controls, Globals, HandlingProfile, InputBlock, LevelGround, M4, Nitro, V3,
};
use tf_core::car::F24;
use tf_core::solver::Ext;

mod ram;
pub use ram::run as run_ram;

fn f(v: &Value) -> Result<f32> {
    let n = v.as_f64().with_context(|| format!("Non-numeric value {v}"))? as f32;
    Ok(n)
}
fn v3(v: &Value) -> Result<V3> {
    let a = v.as_array().context("Missing vector")?;
    ensure!(a.len() >= 3, "Wrong vector size");
    Ok([f(&a[0])?, f(&a[1])?, f(&a[2])?])
}
fn arr<const N: usize>(v: &Value) -> Result<[f32; N]> {
    let a = v.as_array().context("Missing array")?;
    ensure!(a.len() >= N, "Wrong array size");
    let mut out = [0.0; N];
    for (o, x) in out.iter_mut().zip(a) {
        *o = f(x)?;
    }
    Ok(out)
}
fn word(w: &[Value], offset: usize) -> Result<f32> {
    Ok(f32::from_bits(w.get(offset / 4).and_then(Value::as_u64).context("Missing word")? as u32))
}
fn word_u(w: &[Value], offset: usize) -> Result<u32> {
    Ok(w.get(offset / 4).and_then(Value::as_u64).context("Missing word")? as u32)
}
fn word3(w: &[Value], offset: usize) -> Result<V3> {
    Ok([word(w, offset)?, word(w, offset + 4)?, word(w, offset + 8)?])
}
fn close(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() <= 2e-6 + 2e-6 * expected.abs()
}

#[derive(Default)]
struct Compare {
    scalars: usize,
    differing_bits: usize,
    max_error: f64,
    max_error_at: Option<Value>,
    failures: usize,
    first_failures: Vec<Value>,
    failing_frames: Vec<u64>,
    field_failures: std::collections::BTreeMap<String, usize>,
    /// First scalars whose bits differ (diagnostic for bit-exactness).
    first_bits: Vec<Value>,
    /// Frames excluded from the bit diagnostic below (the parking frames, approximated).
    approximated_frames: Vec<u64>,
    /// Differing scalars outside the approximated frames, and the first of them.
    differing_bits_exact_frames: usize,
    first_bits_exact_frames: Vec<Value>,
    strict_zero: bool,
    /// Label prefix (the car of a two-car replay: "a." / "b.").
    prefix: &'static str,
    /// Differing scalars per field (label up to its first '[').
    bit_fields: std::collections::BTreeMap<String, usize>,
}

impl Compare {
    fn fail(&mut self, frame: u64, mut value: Value, field: &str) {
        let field = format!("{}{field}", self.prefix);
        if let Some(o) = value.as_object_mut() {
            o.insert("field".into(), json!(field));
        }
        let field = field.as_str();
        self.failures += 1;
        if self.failing_frames.last() != Some(&frame) {
            self.failing_frames.push(frame);
        }
        *self.field_failures.entry(field.to_owned()).or_default() += 1;
        if self.first_failures.len() < 16 {
            self.first_failures.push(value);
        }
    }
    fn scalar(&mut self, frame: u64, label: &str, actual: f32, expected: f32) {
        self.scalars += 1;
        // +0 and -0 count as equal unless TF_VEHICLE_STRICT_ZERO=1 (sign of zero compared too).
        let differs = actual.to_bits() != expected.to_bits() && (actual != expected || self.strict_zero);
        self.differing_bits += usize::from(differs);
        if differs {
            let key = format!("{}{}", self.prefix, label.split('[').next().unwrap_or(label));
            *self.bit_fields.entry(key).or_default() += 1;
        }
        if differs && self.first_bits.len() < 12 {
            self.first_bits.push(json!({"frame":frame,"field":format!("{}{label}", self.prefix),"actual":actual,"expected":expected}));
        }
        if differs && !self.approximated_frames.contains(&frame) {
            self.differing_bits_exact_frames += 1;
            if self.first_bits_exact_frames.len() < 12 {
                self.first_bits_exact_frames.push(json!({"frame":frame,"field":label,"actual":actual,"expected":expected}));
            }
        }
        let error = (f64::from(actual) - f64::from(expected)).abs();
        if error > self.max_error || (error.is_nan() && !self.max_error.is_nan()) {
            self.max_error = error;
            self.max_error_at = Some(json!({"frame":frame,"field":format!("{}{label}", self.prefix),"actual":actual,"expected":expected}));
        }
        if !close(f64::from(actual), f64::from(expected)) {
            self.fail(frame, json!({"frame":frame,"field":label,"actual":actual,"expected":expected}), label);
        }
    }
    fn vector(&mut self, frame: u64, label: &str, actual: &[f32], expected: &[f32]) {
        for (axis, (a, e)) in actual.iter().zip(expected).enumerate() {
            self.scalar(frame, &format!("{label}[{axis}]"), *a, *e);
        }
    }
    fn discrete(&mut self, frame: u64, label: &str, actual: i64, expected: i64) {
        if actual != expected {
            self.fail(frame, json!({"frame":frame,"field":label,"actual":actual,"expected":expected}), label);
        }
    }
    fn json_vec(&mut self, frame: u64, label: &str, actual: &[f32], expected: &Value) -> Result<()> {
        let e: Vec<f32> = expected.as_array().context("Missing vector")?.iter().map(f).collect::<Result<_>>()?;
        self.vector(frame, label, actual, &e);
        Ok(())
    }
}

fn profile_from(v: &Value) -> Result<HandlingProfile> {
    let g: [f32; 25] = arr(v)?;
    Ok(HandlingProfile {
        drive_force: g[0],
        assist_drive_force: g[1],
        unused_48: g[2],
        brake_force: g[3],
        downforce: g[4],
        steer_rate: g[5],
        steer_low_accelerating: g[6],
        steer_high_accelerating: g[7],
        steer_low_coasting: g[8],
        steer_high_coasting: g[9],
        steer_low_rest: g[10],
        static_grip: g[11],
        sliding_grip: g[12],
        lock_static_grip: g[13],
        lock_sliding_grip: g[14],
        handbrake_memory_rate: g[15],
        handbrake_steer_low: g[16],
        handbrake_steer_high: g[17],
        assist_ramp: g[18],
        assist_torque: g[19],
        assist_start: g[20],
        assist_end: g[21],
        assist_grip_scale: g[22],
        lock_offset: g[23],
        lock_max: g[24],
    })
}

/// Car and globals from a recorded frame state (rest_after_settle).
fn state_from<X: Ext>(case: &Value, s: &Value) -> Result<(CarSim, Globals)> {
    let ty = case["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
    let setup = car::setup(ty).with_context(|| format!("No setup for DDRIVETYPE {ty}"))?;
    let root: M4 = arr(&s["root_matrix"])?;
    let mut c = Car::new::<X>(setup, root);
    let profile = profile_from(&case["handling_profile_6b6040"])?;
    ensure!(profile == car::profile_for_slot(match ty {
        29 | 51 => 0,
        36 => 3,
        39 => 5,
        34 => 20,
        _ => 1,
    }), "Recorded handling profile differs from the port's profile table");
    c.root = root;
    c.body.position = v3(&s["body_com_position"])?;
    c.body.orientation = arr(&s["body_quaternion"])?;
    c.body.velocity = v3(&s["linear_velocity"])?;
    c.body.angular_velocity = v3(&s["angular_velocity"])?;
    let k = &s["car"];
    c.forward_speed = f(&k["vf_14c"])?;
    c.speed = f(&k["speed_144"])?;
    c.abs_forward_speed = f(&k["abs_vf_148"])?;
    c.speed_fraction = f(&k["speed_frac_150"])?;
    c.throttle = f(&k["throttle_140"])?;
    c.steer_lag = f(&k["steer_lag_12c"])?;
    c.steer_filter = f(&k["steer_filter_130"])?;
    c.steer_angle = f(&k["steer_angle_138"])?;
    c.airborne = f(&k["airborne_160"])?;
    c.airborne_raw = f(&k["airborne_raw_164"])?;
    c.skid = f(&k["skid_168"])?;
    c.turn_assist = f(&k["turn_assist_16c"])?;
    c.launch = f(&k["launch_170"])?;
    c.engine_multiplier = f(&k["engine_mult_174"])?;
    c.parked = f(&k["parked_194"])?;
    c.centre_of_mass[1] = f(&k["com_y_b4"])?;
    c.body.centre_of_mass = c.centre_of_mass;
    c.flags = k["flags_3d2"].as_u64().context("flags")? as u8;
    c.callback_enabled = k["flags_3d3"].as_u64().context("flags")? & 2 != 0;
    c.velocity = c.body.velocity;
    let h = &s["handling_after_slot_phase"];
    c.drive_force = f(&h["F0_108"])?;
    c.brake_force = f(&h["brake_10c"])?;
    c.steer_low = f(&h["steer110"])?;
    c.steer_high = f(&h["steer114"])?;
    c.downforce = f(&h["downforce_120"])?;
    c.steer_rate = f(&h["steer_rate_13c"])?;
    let wheels = s["wheels"].as_array().context("Missing wheels")?;
    ensure!(wheels.len() == c.wheels.len(), "Wheel count differs");
    let grips = h["wheel_grip"].as_array().context("Missing grips")?;
    for (i, (w, r)) in c.wheels.iter_mut().zip(wheels).enumerate() {
        w.hub = v3(&r["hub_local"])?;
        w.hit_smooth = f(&r["hit_smooth_e8"])?;
        w.contact_point = v3(&r["contact_point"])?;
        w.contact_normal = v3(&r["contact_normal"])?;
        w.load = f(&r["load_b4"])?;
        w.smoothed_load = f(&r["load_smooth_b8"])?;
        w.spin = f(&r["spin_bc"])?;
        w.speed = f(&r["speed_c0"])?;
        w.steer = f(&r["steer_b0"])?;
        w.slip_residual = v3(&r["slip_residual_80"])?;
        let gr: [f32; 2] = arr(&grips[i])?;
        w.static_grip = gr[0];
        w.sliding_grip = gr[1];
        ensure!(close(f64::from(w.static_grip), f64::from(f(&r["p0c_a8"])?)), "Grip mismatch in state");
    }
    let mut sim = CarSim::new(c, profile);
    let n = &s["nitro"];
    sim.nitro = Nitro {
        cooldown: f(&n["cooldown_d0"])?,
        used: f(&n["used_d4"])?,
        start: f(&n["start_d8"])?,
        sound_on: n["flag_7e1"].as_u64().unwrap_or(0) & 2 != 0,
    };
    let ib = &s["input_block"];
    sim.input = InputBlock {
        flags: ib["flags_44"].as_u64().context("input flags")? as u32,
        steer: f(&ib["steer_40"])?,
        drive_scale: f(&ib["drive_scale_30"])?,
        ai_flags: 0,
        ..InputBlock::default()
    };
    let g = &s["handling_globals"];
    let globals = Globals {
        full_lock: f(&g["H_fulllock_6fb020"])?,
        assist: f(&g["A_assist_6fb018"])?,
        handbrake_memory: f(&g["M_handbrake_6fb01c"])?,
        last_sign_positive: g["last_sign_70f120"].as_u64().unwrap_or(0) != 0,
        nitro_latch: n["latch_6fb024"].as_u64().unwrap_or(0) != 0,
    };
    Ok((sim, globals))
}

fn handling_fields(c: &Car) -> Vec<f32> {
    vec![c.drive_force, c.brake_force, c.steer_low, c.steer_high, c.downforce, c.steer_rate]
}
fn handling_expected(v: &Value) -> Result<Vec<f32>> {
    Ok(vec![
        f(&v["F0_108"])?,
        f(&v["brake_10c"])?,
        f(&v["steer110"])?,
        f(&v["steer114"])?,
        f(&v["downforce_120"])?,
        f(&v["steer_rate_13c"])?,
    ])
}
fn grips(c: &Car) -> Vec<f32> {
    c.wheels.iter().flat_map(|w| [w.static_grip, w.sliding_grip]).collect()
}
fn grips_expected(v: &Value) -> Result<Vec<f32>> {
    let mut out = Vec::new();
    for g in v.as_array().context("Missing grips")? {
        let p: [f32; 2] = arr(g)?;
        out.extend(p);
    }
    Ok(out)
}

struct CaseResult {
    cmp: Compare,
    frames: usize,
    /// Settle frames simulated from the car init and recorded frames among them compared.
    settle_frames: usize,
    settle_compared: usize,
    stats: car::CarStats,
    reseeded: usize,
}

/// Spawn heights of the oracle (native_vehicle_suite.py SPAWN). [EMU] The car init leaves the
/// root at spawn + box half height (every case's frame-1 record: one 1/60 s gravity substep
/// below that).
fn spawn_root(case: &Value, setup: &car::CarSetup) -> Result<M4> {
    let spawn = match case["vehicle"].as_str() {
        Some("BumbleBee") => 1.0f32,
        Some("Optimus") => 1.2,
        Some("Ironhide") => 1.8,
        other => bail!("No spawn height for {other:?}"),
    };
    // `--spawn-offset` cases (VEH-2 airborne starts) record the offset; older reports have none (0).
    let offset = case["spawn_offset"].as_f64().unwrap_or(0.0) as f32;
    let mut root = car::identity();
    root[13] = (spawn + offset) + setup.half_extents[1];
    Ok(root)
}

/// The player activation's shape flag 0x08 (0x444690 -> 0x653250(1)), as the oracle recorded it on the shape
/// (`shape_bytes.flags_4` of the first row; reports without it leave the flag clear).
fn set_shape_flag(sim: &mut CarSim, case: &Value) {
    let first = case["settle_rows"].as_array().and_then(|r| r.first()).or_else(|| case["rows"].as_array().and_then(|r| r.first()));
    if let Some(flags) = first.and_then(|r| r["shape_bytes"]["flags_4"].as_u64()) {
        sim.car.continuous_shape = flags & 0x08 != 0;
    }
}

/// Car and globals as left by the oracle's car init (before the first settle frame): spawn
/// matrix, init state, and the input block produced once with an empty mask.
fn initial_state<X: Ext>(case: &Value) -> Result<(CarSim, Globals)> {
    let ty = case["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
    let setup = car::setup(ty).with_context(|| format!("No setup for DDRIVETYPE {ty}"))?;
    let profile = profile_from(&case["handling_profile_6b6040"])?;
    let mut sim = CarSim::new(Car::new::<X>(setup, spawn_root(case, setup)?), profile);
    set_shape_flag(&mut sim, case);
    sim.produce_input(&Controls::from_mask(0, 0.0));
    Ok((sim, Globals::default()))
}

/// The replay host of a case: the oracle's level and world configuration, and whether the frame
/// runs the upside-down rule 0x4310b0 (game-world reports).
struct Host {
    world: LevelGround,
    upside_down: bool,
}

fn host_for(header: &Value, case: &Value, extended: bool) -> Result<Host> {
    let game = header.get("game_world_config").is_some();
    let mut world = if let Some(list) = case["level_triangles"].as_array() {
        let flags = case["triangle_edge_flags"].as_array().context("Missing triangle_edge_flags")?;
        ensure!(list.len() == flags.len() && list.len() >= 2, "Level triangle / flag counts differ");
        let mut tris = Vec::new();
        for (t, bits) in list.iter().zip(flags) {
            let v = t.as_array().context("triangle")?;
            ensure!(v.len() == 3, "Triangle with {} vertices", v.len());
            tris.push(([v3(&v[0])?, v3(&v[1])?, v3(&v[2])?], bits.as_u64().context("bits")? as u8));
        }
        let floor = LevelGround::oracle(&[], [0, 0]);
        ensure!(tris[0].0 == floor.level.tris[0].v && tris[1].0 == floor.level.tris[1].v, "Level does not start with the oracle floor");
        LevelGround::oracle(&tris[2..], [tris[0].1, tris[1].1])
    } else if game {
        // The game-world re-run of the old cases: the floor with its shared-diagonal bits.
        LevelGround::oracle(&[], [4, 1])
    } else {
        // The old harness left the floor nodes' edge byte zero.
        LevelGround::oracle(&[], [0, 0])
    };
    if game {
        let cfg = &header["game_world_config"];
        world = world.game_world();
        ensure!(f(&cfg["gravity"])? == world.gravity, "Report gravity differs from car::GAME_GRAVITY");
        ensure!(f(&cfg["slop"])? == world.slop, "Report slop differs from car::GAME_SLOP");
        ensure!(cfg["iterations"].as_u64() == Some(u64::from(world.solver_iterations)), "Report iterations differ");
    }
    world.extended = extended;
    // Discriminating diagnostics: TF_VEHICLE_SLOP / TF_VEHICLE_DEFAULT_FRICTION override the
    // contact slop and the world default friction (the recorded cases must then fail).
    if let Some(v) = std::env::var("TF_VEHICLE_SLOP").ok().and_then(|v| v.parse().ok()) {
        world.slop = v;
    }
    if let Some(v) = std::env::var("TF_VEHICLE_DEFAULT_FRICTION").ok().and_then(|v| v.parse().ok()) {
        world.default_friction = v;
    }
    Ok(Host { world, upside_down: game })
}

/// One oracle frame in the recorded phase order, then the comparison against record `r`.
fn frame<X: Ext>(
    sim: &mut CarSim,
    globals: &mut Globals,
    host: &Host,
    cmp: &mut Compare,
    controls: &Controls,
    r: Option<&Value>,
) -> Result<()> {
    let dt = 1.0f32 / 60.0;
    let world = &host.world;
    let resets_before = sim.stats.upright_resets;
    if host.upside_down {
        sim.upside_down::<X>(world, dt);
    }
    sim.nitro::<X>(globals, dt);
    sim.update::<X>(dt);
    let after_update = (handling_fields(&sim.car), grips(&sim.car));
    sim.handling::<X>(globals, controls.accelerate, dt);
    sim.hit_window_tail::<X>(dt);
    let after_slot = (handling_fields(&sim.car), grips(&sim.car));
    sim.produce_input(controls);
    sim.physics::<X>(world, dt);
    if let Some(r) = r {
        compare_frame(sim, globals, cmp, &after_update, &after_slot, r)?;
        if r.get("body_joints").is_some() {
            compare_contacts(sim, cmp, r)?;
        }
        if let Some(flips) = r["flips_0x42e370"].as_array() {
            let frame_no = r["frame"].as_u64().unwrap_or(0);
            cmp.discrete(frame_no, "upright_reset", i64::from(sim.stats.upright_resets - resets_before), flips.len() as i64);
        }
    }
    Ok(())
}

/// The contact-suite extras of a recorded frame.
fn compare_contacts(sim: &CarSim, cmp: &mut Compare, r: &Value) -> Result<()> {
    let frame = r["frame"].as_u64().unwrap_or(0);
    let c = &sim.car;
    let native = r["body_joints"].as_array().context("body_joints")?;
    cmp.discrete(frame, "body_joints.count", c.body_joints.len() as i64, native.len() as i64);
    for (k, (j, n)) in c.body_joints.iter().zip(native).enumerate() {
        let p = |s: &str| format!("body_joint{k}.{s}");
        cmp.json_vec(frame, &p("p"), &j.point, &n["p"])?;
        cmp.json_vec(frame, &p("n"), &j.normal, &n["n"])?;
        cmp.scalar(frame, &p("depth"), j.depth, f(&n["depth"])?);
        cmp.scalar(frame, &p("mu"), j.mu, f(&n["mu"])?);
        cmp.json_vec(frame, &p("lambda"), &j.lambda, &n["lambda"])?;
        cmp.discrete(frame, &p("index"), i64::from(j.index), n["index_40"].as_i64().unwrap_or(-1));
    }
    cmp.scalar(frame, "material_friction_220", c.material_friction, f(&r["material_friction_220"])?);
    cmp.discrete(frame, "upside_timer_f4", i64::from(sim.upside_timer), r["upside_timer_f4"].as_i64().unwrap_or(-1));
    if let Some(cache) = r.get("cache").filter(|v| !v.is_null()) {
        match &c.triangle_cache {
            Some(t) => {
                cmp.json_vec(frame, "cache.lo", &t.lo, &cache["lo"])?;
                cmp.json_vec(frame, "cache.hi", &t.hi, &cache["hi"])?;
                cmp.discrete(frame, "cache.triangles", t.triangles.len() as i64, cache["triangles"].as_i64().unwrap_or(-1));
            }
            None => cmp.discrete(frame, "cache.present", 0, 1),
        }
    } else {
        cmp.discrete(frame, "cache.present", i64::from(c.triangle_cache.is_some()), 0);
    }
    if let Some(pl) = r["parking_lambda"].as_array() {
        for (i, (w, l)) in c.wheels.iter().zip(pl).enumerate() {
            cmp.json_vec(frame, &format!("wheel{i}.parking_lambda"), &w.parking_lambda, l)?;
        }
    }
    if let Some(steps) = r["island_steps_h"].as_array() {
        cmp.discrete(frame, "island_steps", 1, steps.len() as i64);
    }
    if let Some(t) = r["toi_remaining_in"].as_array() {
        cmp.discrete(frame, "toi_calls", 0, t.len() as i64);
    }
    Ok(())
}

/// Body re-seed from a recorded frame (diagnostic, see the module doc).
fn reseed_body(sim: &mut CarSim, r: &Value) -> Result<()> {
    let c = &mut sim.car;
    c.root = arr(&r["root_matrix"])?;
    c.body.position = v3(&r["body_com_position"])?;
    c.body.orientation = arr(&r["body_quaternion"])?;
    c.body.velocity = v3(&r["linear_velocity"])?;
    c.body.angular_velocity = v3(&r["angular_velocity"])?;
    Ok(())
}

/// Contact cases: the car init on the recorded spawn matrix (compared with `after_init`), the
/// recorded initial velocity, then every recorded settle row.
fn contact_start<X: Ext>(case: &Value, host: &Host, cmp: &mut Compare) -> Result<(CarSim, Globals, usize)> {
    let ty = case["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
    let setup = car::setup(ty).with_context(|| format!("No setup for DDRIVETYPE {ty}"))?;
    let profile = profile_from(&case["handling_profile_6b6040"])?;
    let spawn: M4 = arr(&case["spawn_matrix"])?;
    let mut sim = CarSim::new(Car::new::<X>(setup, Car::spawn_matrix::<X>(setup, spawn)), profile);
    set_shape_flag(&mut sim, case);
    let init = &case["after_init"];
    cmp.json_vec(0, "after_init.root_matrix", &sim.car.root, &init["root_matrix"])?;
    cmp.json_vec(0, "after_init.body_com_position", &sim.car.body.position, &init["body_com_position"])?;
    cmp.json_vec(0, "after_init.body_quaternion", &sim.car.body.orientation, &init["body_quaternion"])?;
    if let Some(v) = case["inputs"].get("v0") {
        sim.car.body.velocity = v3(v)?;
    }
    sim.produce_input(&Controls::from_mask(0, 0.0));
    let mut globals = Globals::default();
    let idle = Controls::from_mask(0, 0.0);
    let settle = case["settle_rows"].as_array().context("Missing settle_rows")?;
    for r in settle {
        frame::<X>(&mut sim, &mut globals, host, cmp, &idle, Some(r))?;
    }
    Ok((sim, globals, settle.len()))
}

fn replay<X: Ext>(case: &Value, header: &Value, reseed: bool, extended: bool, from_rest: bool) -> Result<CaseResult> {
    let mut reseeded = 0usize;
    let host = host_for(header, case, extended)?;
    let contact_case = case.get("spawn_matrix").is_some();
    // Contact cases compare every frame exactly (no re-seed).
    let reseed = reseed && !contact_case;
    let rows = case["rows"].as_array().context("Missing rows")?;
    let mut cmp = Compare { strict_zero: std::env::var("TF_VEHICLE_STRICT_ZERO").is_ok(), ..Compare::default() };
    let (mut settle_frames, mut settle_compared) = (0usize, 0usize);
    let (mut sim, mut globals) = if contact_case {
        let (sim, globals, n) = contact_start::<X>(case, &host, &mut cmp)?;
        settle_frames = n;
        settle_compared = n;
        (sim, globals)
    } else if from_rest {
        state_from::<X>(case, &case["rest_after_settle"])?
    } else {
        // The settle phase (empty mask) from the car init, compared at every recorded frame
        // (settle_trace = every tenth frame, rest_after_settle = the last one).
        let (mut sim, mut globals) = initial_state::<X>(case)?;
        let mut recorded: std::collections::BTreeMap<u64, &Value> = std::collections::BTreeMap::new();
        for r in case["settle_trace"].as_array().context("Missing settle_trace")? {
            recorded.insert(r["frame"].as_u64().context("frame")?, r);
        }
        let rest = &case["rest_after_settle"];
        recorded.insert(rest["frame"].as_u64().context("frame")?, rest);
        settle_frames = case["settle_frames"].as_u64().context("Missing settle_frames")? as usize;
        let idle = Controls::from_mask(0, 0.0);
        for k in 1..=settle_frames as u64 {
            let r = recorded.get(&k).copied();
            if let Some(r) = r {
                ensure!(r["input_mask"].as_u64() == Some(0), "Settle frame {k} has a non-empty mask");
                if f(&r["car"]["parked_194"])? > 0.0 {
                    cmp.approximated_frames.push(k);
                }
            }
            frame::<X>(&mut sim, &mut globals, &host, &mut cmp, &idle, r)?;
            if let Some(r) = r {
                settle_compared += 1;
                if reseed && f(&r["car"]["parked_194"])? > 0.0 {
                    reseed_body(&mut sim, r)?;
                    reseeded += 1;
                }
            }
        }
        (sim, globals)
    };
    for r in rows {
        let frame_no = r["frame"].as_u64().unwrap_or(0);
        let controls = Controls::from_mask(r["input_mask"].as_u64().context("mask")? as u32, f(&r["input_steer"])?);
        if f(&r["car"]["parked_194"])? > 0.0 {
            cmp.approximated_frames.push(frame_no);
        }
        frame::<X>(&mut sim, &mut globals, &host, &mut cmp, &controls, Some(r))?;
        // Diagnostic re-seed after every frame whose native physics used the parking contacts.
        if reseed && f(&r["car"]["parked_194"])? > 0.0 {
            reseed_body(&mut sim, r)?;
            reseeded += 1;
        }
    }
    Ok(CaseResult { cmp, frames: rows.len(), settle_frames, settle_compared, stats: sim.stats, reseeded })
}

fn compare_frame(
    sim: &CarSim,
    globals: &Globals,
    cmp: &mut Compare,
    after_update: &(Vec<f32>, Vec<f32>),
    after_slot: &(Vec<f32>, Vec<f32>),
    r: &Value,
) -> Result<()> {
    let frame = r["frame"].as_u64().unwrap_or(0);
    {
        let c = &sim.car;
        cmp.json_vec(frame, "root_matrix", &c.root, &r["root_matrix"])?;
        cmp.json_vec(frame, "body_com_position", &c.body.position, &r["body_com_position"])?;
        cmp.json_vec(frame, "body_quaternion", &c.body.orientation, &r["body_quaternion"])?;
        cmp.json_vec(frame, "linear_velocity", &c.body.velocity, &r["linear_velocity"])?;
        cmp.json_vec(frame, "angular_velocity", &c.body.angular_velocity, &r["angular_velocity"])?;
        let k = &r["car"];
        for (label, actual) in [
            ("vf_14c", c.forward_speed),
            ("speed_144", c.speed),
            ("abs_vf_148", c.abs_forward_speed),
            ("speed_frac_150", c.speed_fraction),
            ("throttle_140", c.throttle),
            ("steer_lag_12c", c.steer_lag),
            ("steer_filter_130", c.steer_filter),
            ("steer_angle_138", c.steer_angle),
            ("airborne_160", c.airborne),
            ("airborne_raw_164", c.airborne_raw),
            ("skid_168", c.skid),
            ("turn_assist_16c", c.turn_assist),
            ("launch_170", c.launch),
            ("engine_mult_174", c.engine_multiplier),
            ("parked_194", c.parked),
            ("com_y_b4", c.centre_of_mass[1]),
        ] {
            cmp.scalar(frame, &format!("car.{label}"), actual, f(&k[label])?);
        }
        cmp.discrete(frame, "car.flags_3d2", i64::from(c.flags), k["flags_3d2"].as_i64().unwrap_or(-1));
        let h = &r["handling_after_car_frame"];
        cmp.vector(frame, "handling_after_car_frame", &after_update.0, &handling_expected(h)?);
        cmp.vector(frame, "handling_after_car_frame.wheel_grip", &after_update.1, &grips_expected(&h["wheel_grip"])?);
        let h = &r["handling_after_slot_phase"];
        cmp.vector(frame, "handling_after_slot_phase", &after_slot.0, &handling_expected(h)?);
        cmp.vector(frame, "handling_after_slot_phase.wheel_grip", &after_slot.1, &grips_expected(&h["wheel_grip"])?);
        let g = &r["handling_globals"];
        cmp.scalar(frame, "globals.H", globals.full_lock, f(&g["H_fulllock_6fb020"])?);
        cmp.scalar(frame, "globals.A", globals.assist, f(&g["A_assist_6fb018"])?);
        cmp.scalar(frame, "globals.M", globals.handbrake_memory, f(&g["M_handbrake_6fb01c"])?);
        cmp.discrete(frame, "globals.last_sign", i64::from(globals.last_sign_positive), g["last_sign_70f120"].as_i64().unwrap_or(-1));
        let n = &r["nitro"];
        cmp.scalar(frame, "nitro.cooldown", sim.nitro.cooldown, f(&n["cooldown_d0"])?);
        cmp.scalar(frame, "nitro.used", sim.nitro.used, f(&n["used_d4"])?);
        cmp.scalar(frame, "nitro.start", sim.nitro.start, f(&n["start_d8"])?);
        cmp.discrete(frame, "nitro.latch", i64::from(globals.nitro_latch), n["latch_6fb024"].as_i64().unwrap_or(-1));
        cmp.discrete(frame, "nitro.sound_7e1", i64::from(sim.nitro.sound_on) * 2, n["flag_7e1"].as_i64().unwrap_or(-1) & 2);
        let ib = &r["input_block"];
        cmp.discrete(frame, "input.flags_44", i64::from(sim.input.flags), ib["flags_44"].as_i64().unwrap_or(-1));
        cmp.scalar(frame, "input.steer_40", sim.input.steer, f(&ib["steer_40"])?);
        cmp.scalar(frame, "input.drive_scale_30", sim.input.drive_scale, f(&ib["drive_scale_30"])?);
        let wheels = r["wheels"].as_array().context("Missing wheels")?;
        for (i, (w, e)) in c.wheels.iter().zip(wheels).enumerate() {
            let p = |s: &str| format!("wheel{i}.{s}");
            cmp.json_vec(frame, &p("hub_local"), &w.hub, &e["hub_local"])?;
            cmp.scalar(frame, &p("hit_smooth_e8"), w.hit_smooth, f(&e["hit_smooth_e8"])?);
            cmp.json_vec(frame, &p("contact_point"), &w.contact_point, &e["contact_point"])?;
            cmp.json_vec(frame, &p("contact_normal"), &w.contact_normal, &e["contact_normal"])?;
            cmp.scalar(frame, &p("load_b4"), w.load, f(&e["load_b4"])?);
            cmp.scalar(frame, &p("load_smooth_b8"), w.smoothed_load, f(&e["load_smooth_b8"])?);
            cmp.scalar(frame, &p("spin_bc"), w.spin, f(&e["spin_bc"])?);
            cmp.scalar(frame, &p("speed_c0"), w.speed, f(&e["speed_c0"])?);
            cmp.scalar(frame, &p("steer_b0"), w.steer, f(&e["steer_b0"])?);
            cmp.json_vec(frame, &p("slip_residual_80"), &w.slip_residual, &e["slip_residual_80"])?;
            cmp.scalar(frame, &p("p0c_a8"), w.static_grip, f(&e["p0c_a8"])?);
            cmp.scalar(frame, &p("p10_ac"), w.sliding_grip, f(&e["p10_ac"])?);
        }
    }
    Ok(())
}

/// CarSim from the raw native words of one force-callback sample.
fn sample_state<X: Ext>(case: &Value, s: &Value) -> Result<CarSim> {
    let ty = case["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
    let setup = car::setup(ty).context("No setup")?;
    let cw: &[Value] = s["car_words"].as_array().context("car_words")?;
    let bw: &[Value] = s["body_words"].as_array().context("body_words")?;
    let iw: &[Value] = s["input_words"].as_array().context("input_words")?;
    let root: M4 = arr(&s["phys_matrix"])?;
    let mut c = Car::new::<X>(setup, root);
    c.root = root;
    c.half_extents = word3(cw, 0x90)?;
    c.setup_centre_of_mass = word3(cw, 0xa0)?;
    c.centre_of_mass = word3(cw, 0xb0)?;
    c.velocity = word3(cw, 0xc0)?;
    c.dt = word(cw, 0xf0)?;
    c.mass = word(cw, 0xf4)?;
    c.inverse_mass = word(cw, 0xf8)?;
    c.drive_force = word(cw, 0x108)?;
    c.brake_force = word(cw, 0x10c)?;
    c.steer_low = word(cw, 0x110)?;
    c.steer_high = word(cw, 0x114)?;
    c.drag = [word(cw, 0x118)?, word(cw, 0x11c)?];
    c.downforce = word(cw, 0x120)?;
    c.launch_scale = word(cw, 0x124)?;
    c.steer_lag = word(cw, 0x12c)?;
    c.steer_filter = word(cw, 0x130)?;
    c.steer_base = word(cw, 0x134)?;
    c.steer_angle = word(cw, 0x138)?;
    c.steer_rate = word(cw, 0x13c)?;
    c.throttle = word(cw, 0x140)?;
    c.speed = word(cw, 0x144)?;
    c.abs_forward_speed = word(cw, 0x148)?;
    c.forward_speed = word(cw, 0x14c)?;
    c.speed_fraction = word(cw, 0x150)?;
    c.air_steer = word(cw, 0x15c)?;
    c.airborne = word(cw, 0x160)?;
    c.airborne_raw = word(cw, 0x164)?;
    c.skid = word(cw, 0x168)?;
    c.turn_assist = word(cw, 0x16c)?;
    c.launch = word(cw, 0x170)?;
    c.engine_multiplier = word(cw, 0x174)?;
    c.parked = word(cw, 0x194)?;
    c.parked_target = word(cw, 0x19c)?;
    let fl = word_u(cw, 0x3d0)?;
    c.flags = (fl >> 16) as u8;
    c.callback_enabled = (fl >> 24) & 2 != 0;
    c.body.position = word3(bw, 0x00)?;
    c.body.orientation = [word(bw, 0x10)?, word(bw, 0x14)?, word(bw, 0x18)?, word(bw, 0x1c)?];
    c.body.velocity = word3(bw, 0x20)?;
    c.body.angular_velocity = word3(bw, 0x30)?;
    c.body.centre_of_mass = word3(bw, 0x40)?;
    c.body.force = word3(bw, 0x50)?;
    c.body.torque = word3(bw, 0x60)?;
    c.body.mass = word(bw, 0x70)?;
    c.body.inverse_mass = word(bw, 0x74)?;
    c.body.inverse_inertia = word3(bw, 0x78)?;
    let wheels = s["wheel_words"].as_array().context("wheel_words")?;
    ensure!(wheels.len() == c.wheels.len(), "Wheel count differs");
    for (w, ww) in c.wheels.iter_mut().zip(wheels) {
        let ww: &[Value] = ww.as_array().context("wheel")?;
        let mut m = [0.0f32; 16];
        for (k, v) in m.iter_mut().enumerate() {
            *v = word(ww, 4 * k)?;
        }
        w.matrix = m;
        w.contact_point = word3(ww, 0x50)?;
        w.contact_normal = word3(ww, 0x60)?;
        w.anchor_world = word3(ww, 0x70)?;
        w.slip_residual = word3(ww, 0x80)?;
        w.hub = word3(ww, 0x90)?;
        w.steer_factor = word(ww, 0xa4)?;
        w.static_grip = word(ww, 0xa8)?;
        w.sliding_grip = word(ww, 0xac)?;
        w.steer = word(ww, 0xb0)?;
        w.load = word(ww, 0xb4)?;
        w.smoothed_load = word(ww, 0xb8)?;
        w.spin = word(ww, 0xbc)?;
        w.speed = word(ww, 0xc0)?;
        w.material = word_u(ww, 0xc4)?;
        w.compression = word(ww, 0xd4)?;
        w.previous_compression = word(ww, 0xd8)?;
        w.hit_smooth = word(ww, 0xe8)?;
        let setup_word = |o: usize| word(ww, o);
        ensure!(setup_word(0xa0)? == w.setup.radius, "Wheel radius differs from the setup table");
        ensure!(setup_word(0xd0)? == w.setup.suspension_length, "Suspension length differs");
        ensure!(setup_word(0xdc)? == w.setup.spring_scale, "Spring scale differs");
        ensure!(word3(ww, 0x40)? == w.setup.anchor, "Anchor differs");
        ensure!((word_u(ww, 0xf0)? & 2 != 0) == w.setup.driven, "Driven flag differs");
    }
    let mut sim = CarSim::new(c, HandlingProfile { ..car::PROFILE_DEFAULT });
    sim.input = InputBlock {
        flags: word_u(iw, 0x44)? & 0xff,
        steer: word(iw, 0x40)?,
        drive_scale: word(iw, 0x30)?,
        ai_flags: word_u(iw, 0x34)?,
        ..InputBlock::default()
    };
    Ok(sim)
}

fn replay_samples<X: Ext>(case: &Value, cmp: &mut Compare, extended: bool) -> Result<usize> {
    let samples = case["force_callback_samples"].as_array().map(Vec::as_slice).unwrap_or(&[]);
    let world = car::TriangleGround { extended, ..car::TriangleGround::oracle_floor() };
    for (index, s) in samples.iter().enumerate() {
        let frame = index as u64;
        let mut sim = sample_state::<X>(case, &s["input"])?;
        sim.car.gravity = car::DEFAULT_GRAVITY;
        let h = f(&s["h"])?;
        sim.car.dt = h;
        sim.force_callback::<X>(&world);
        let out = &s["output"];
        let cw: &[Value] = out["car_words"].as_array().context("car_words")?;
        let c = &sim.car;
        cmp.scalar(frame, "launch_170", c.launch, word(cw, 0x170)?);
        cmp.json_vec(frame, "force_acc", &c.body.force, &s["force_acc_50_after"])?;
        cmp.json_vec(frame, "torque_acc", &c.body.torque, &s["torque_acc_60_after"])?;
        let wheels = out["wheel_words"].as_array().context("wheel_words")?;
        let probe = std::env::var("TF_VEHICLE_PROBE").ok().and_then(|v| v.parse::<usize>().ok());
        for (i, (w, ww)) in c.wheels.iter().zip(wheels).enumerate() {
            let ww: &[Value] = ww.as_array().context("wheel")?;
            if probe == Some(index) {
                eprintln!(
                    "sample {index} wheel {i}: anchor_world {:?} vs {:?}; load {} vs {}; speed {} vs {}; slip {:?} vs {:?}; contact {:?} vs {:?}",
                    w.anchor_world, word3(ww, 0x70)?, w.load, word(ww, 0xb4)?, w.speed, word(ww, 0xc0)?,
                    w.slip_residual, word3(ww, 0x80)?, w.contact_point, word3(ww, 0x50)?
                );
            }
            let p = |s: &str| format!("wheel{i}.{s}");
            let mut m = [0.0f32; 12];
            for (k, v) in m.iter_mut().enumerate() {
                *v = word(ww, 4 * k)?;
            }
            cmp.vector(frame, &p("matrix_rows012"), &w.matrix[..12], &m);
            cmp.vector(frame, &p("contact_point"), &w.contact_point, &word3(ww, 0x50)?);
            cmp.vector(frame, &p("contact_normal"), &w.contact_normal, &word3(ww, 0x60)?);
            cmp.vector(frame, &p("anchor_world"), &w.anchor_world, &word3(ww, 0x70)?);
            cmp.vector(frame, &p("slip_residual"), &w.slip_residual, &word3(ww, 0x80)?);
            cmp.vector(frame, &p("hub"), &w.hub, &word3(ww, 0x90)?);
            cmp.scalar(frame, &p("load"), w.load, word(ww, 0xb4)?);
            cmp.scalar(frame, &p("smoothed_load"), w.smoothed_load, word(ww, 0xb8)?);
            cmp.scalar(frame, &p("spin"), w.spin, word(ww, 0xbc)?);
            cmp.scalar(frame, &p("speed"), w.speed, word(ww, 0xc0)?);
            cmp.scalar(frame, &p("compression"), w.compression, word(ww, 0xd4)?);
            cmp.scalar(frame, &p("hit_smooth"), w.hit_smooth, word(ww, 0xe8)?);
        }
    }
    Ok(samples.len())
}

/// The report's header object (every key before the trailing "cases" array) and the offset of
/// the first case.
fn header(bytes: &[u8]) -> Result<(Value, usize)> {
    let key = b",\"cases\":[";
    let at = bytes.windows(key.len()).position(|w| w == key).context("No cases array")?;
    let mut head = bytes[..at].to_vec();
    head.push(b'}');
    Ok((serde_json::from_slice(&head)?, at + key.len()))
}

/// Next case object of the cases array (parsed alone to keep memory bounded).
fn next_case(bytes: &[u8], pos: &mut usize) -> Result<Option<Value>> {
    while *pos < bytes.len() && (bytes[*pos].is_ascii_whitespace() || bytes[*pos] == b',') {
        *pos += 1;
    }
    ensure!(*pos < bytes.len(), "Unterminated cases array");
    if bytes[*pos] == b']' {
        return Ok(None);
    }
    let mut stream = serde_json::Deserializer::from_slice(&bytes[*pos..]).into_iter::<Value>();
    let case = stream.next().context("Missing case")??;
    *pos += stream.byte_offset();
    Ok(Some(case))
}

pub fn run(suite: &str, report: &str) -> Result<()> {
    let bytes = fs::read(suite).with_context(|| format!("Reading {suite}"))?;
    let (header, mut pos) = header(&bytes)?;
    let word = header["control_word"].as_str().context("Missing control_word")?.to_owned();
    let extended = match u32::from_str_radix(word.trim_start_matches("0x"), 16)? & 0x300 {
        0x000 => false,
        0x200 | 0x300 => true,
        other => bail!("Unsupported precision control {other:#x}"),
    };
    // TF_VEHICLE_F32=1 selects plain f32 for the 24-bit runs (exponent range not extended).
    let single = !extended && std::env::var("TF_VEHICLE_F32").is_ok();
    let model = if extended {
        "f64 (approximates the x87 extended registers; store points as read)"
    } else if single {
        "f32 (24-bit precision control; extended exponent range not modelled)"
    } else {
        "F24 (24-bit significand per operation, extended exponent range in registers, f32 stores)"
    };
    let (mut passing, mut total_failures, mut worst) = (0usize, 0usize, 0f64);
    let mut out_cases = Vec::new();
    let mut sample_cmp = Compare::default();
    let mut sample_count = 0usize;
    while let Some(case) = next_case(&bytes, &mut pos)? {
        let name = match case["case"].as_str() {
            Some(n) => format!("{}/{n}", case["vehicle"].as_str().unwrap_or("?")),
            None => format!("{}/{}", case["vehicle"].as_str().unwrap_or("?"), case["scenario"].as_str().unwrap_or("?")),
        };
        if case["status"].as_str() != Some("ok") {
            out_cases.push(json!({"case":name,"status":"native case not ok; skipped"}));
            continue;
        }
        sample_count += if extended {
            replay_samples::<f64>(&case, &mut sample_cmp, true)?
        } else if single {
            replay_samples::<f32>(&case, &mut sample_cmp, false)?
        } else {
            replay_samples::<F24>(&case, &mut sample_cmp, false)?
        };
        let reseed = std::env::var("TF_VEHICLE_NO_RESEED").is_err();
        let from_rest = std::env::var("TF_VEHICLE_FROM_REST").is_ok();
        let r = if extended {
            replay::<f64>(&case, &header, reseed, true, from_rest)?
        } else if single {
            replay::<f32>(&case, &header, reseed, false, from_rest)?
        } else {
            replay::<F24>(&case, &header, reseed, false, from_rest)?
        };
        let failures = r.cmp.failures;
        total_failures += failures;
        worst = worst.max(r.cmp.max_error);
        passing += usize::from(failures == 0);
        println!(
            "{name}: settle {} ({} compared) frames {} failing_frames {} (first {:?}) failures {failures} max_error {:.3e} differing_bits {}/{} (outside parking frames {}) parking_solves {} reseeded {} body_contacts {} body_contact_substeps {} body_rows {} cache_queries {} upright_resets {} narrow_open {}",
            r.settle_frames,
            r.settle_compared,
            r.frames,
            r.cmp.failing_frames.len(),
            r.cmp.failing_frames.first(),
            r.cmp.max_error,
            r.cmp.differing_bits,
            r.cmp.scalars,
            r.cmp.differing_bits_exact_frames,
            r.stats.parking_locks,
            r.reseeded,
            r.stats.unsupported_body_contacts,
            r.stats.body_contact_substeps,
            r.stats.body_rows,
            r.stats.triangle_cache_queries,
            r.stats.upright_resets,
            r.stats.narrow_open_paths,
        );
        out_cases.push(json!({
            "case": name, "pass": failures == 0, "frames": r.frames, "scalars": r.cmp.scalars,
            "settle_frames_simulated": r.settle_frames, "settle_frames_compared": r.settle_compared,
            "differing_bits": r.cmp.differing_bits, "max_error": r.cmp.max_error,
            "max_error_at": r.cmp.max_error_at, "failure_count": failures,
            "reseeded_after_parking_frames": r.reseeded,
            "failing_frames": r.cmp.failing_frames.len(),
            "first_failing_frame": r.cmp.failing_frames.first(),
            "field_failures": r.cmp.field_failures,
            "first_failures": r.cmp.first_failures,
            "first_differing_bits": r.cmp.first_bits,
            "parking_frames": r.cmp.approximated_frames,
            "differing_bits_outside_parking_frames": r.cmp.differing_bits_exact_frames,
            "first_differing_bits_outside_parking_frames": r.cmp.first_bits_exact_frames,
            "stats": {
                "substeps": r.stats.substeps, "parking_locks": r.stats.parking_locks,
                "parking_rows": r.stats.parking_rows,
                "unsupported_body_contacts": r.stats.unsupported_body_contacts,
                "body_contact_builds": r.stats.body_contact_builds,
                "body_contact_substeps": r.stats.body_contact_substeps, "body_rows": r.stats.body_rows,
                "body_contact_points": r.stats.body_contact_points,
                "triangle_cache_queries": r.stats.triangle_cache_queries,
                "upright_resets": r.stats.upright_resets, "narrow_open_paths": r.stats.narrow_open_paths,
                "air_attitude_corrections": r.stats.air_attitude_corrections,
                "drift_assist_angles": r.stats.drift_assist_angles, "ai_frames": r.stats.ai_frames,
            },
        }));
    }
    println!(
        "force-callback samples: {sample_count} failures {} max_error {:.3e} differing_bits {}/{}",
        sample_cmp.failures, sample_cmp.max_error, sample_cmp.differing_bits, sample_cmp.scalars
    );
    fs::write(
        report,
        serde_json::to_vec_pretty(&json!({
            "scope": "Native ground-vehicle suite vs tf-core car port (flat-ground host, oracle frame order)",
            "start": if std::env::var("TF_VEHICLE_FROM_REST").is_ok() { "rest_after_settle (parking impulses cold)" } else { "car init at the oracle spawn, settle phase simulated" },
            "reseed_after_parking_frames": std::env::var("TF_VEHICLE_NO_RESEED").is_err(),
            "control_word": word, "intermediates": model,
            "tolerance": "2e-6 abs + 2e-6 rel", "case_count": out_cases.len(),
            "passing_cases": passing, "failure_count": total_failures, "max_error": worst,
            "force_callback_samples": {
                "count": sample_count, "failures": sample_cmp.failures, "max_error": sample_cmp.max_error,
                "max_error_at": sample_cmp.max_error_at, "differing_bits": sample_cmp.differing_bits,
                "scalars": sample_cmp.scalars, "field_failures": sample_cmp.field_failures,
                "first_failures": sample_cmp.first_failures,
                "first_differing_bits": sample_cmp.first_bits,
            },
            "cases": out_cases,
        }))?,
    )?;
    println!("cases {}/{} passing, failures {total_failures}, max_error {worst:.3e}", passing, out_cases.len());
    Ok(())
}

/// The scene step of the vehicle replays: World::step_scene (every island in the native island list order, the
/// default) or, with TF_VEHICLE_SPLIT_STEP=1, the older World::step_vehicles + World::step (vehicle islands first).
fn scene_order() -> bool {
    std::env::var("TF_VEHICLE_SPLIT_STEP").is_err()
}

/// One car-vs-prop frame (VEH-1): the car frame phases, then the car's island through the rigid-body
/// world (World::step_vehicle with a CarIsland) and the world's other islands.
#[allow(clippy::too_many_arguments)]
fn prop_frame<X: Ext>(
    sim: &mut CarSim,
    globals: &mut Globals,
    host: &Host,
    phys: &mut tf_core::physics::World,
    car_id: tf_core::physics::BodyId,
    cmp: &mut Compare,
    controls: &Controls,
    r: &Value,
    pre: &mut dyn FnMut(&mut CarSim, &mut tf_core::physics::World) -> Result<()>,
) -> Result<()> {
    let dt = 1.0f32 / 60.0;
    let world = &host.world;
    sim.upside_down::<X>(world, dt);
    // The ram pass 0x430b30 runs here (vehicle-ram-suite).
    pre(sim, phys)?;
    sim.nitro::<X>(globals, dt);
    sim.update::<X>(dt);
    let after_update = (handling_fields(&sim.car), grips(&sim.car));
    sim.handling::<X>(globals, controls.accelerate, dt);
    sim.hit_window_tail::<X>(dt);
    let after_slot = (handling_fields(&sim.car), grips(&sim.car));
    sim.produce_input(controls);
    sim.sweep_entity();
    let soup = &world.level;
    let mut rules = tf_core::physics::host::GameRules;
    let mut toi_calls = -1i64;
    let island_steps = if scene_order() {
        // One scene step in the native island order (World::step_scene): the log holds every island step.
        phys.step_scene(dt, soup, &mut rules, &mut [(car_id, &mut car::CarIsland::<X, _>::new(sim, world) as &mut dyn tf_core::physics::vehicle::VehicleHooks)]);
        phys.log.island_steps.len() as i64
    } else {
        let (s0, t0) = (phys.log.island_steps.len(), phys.log.toi_calls.len());
        phys.step_vehicle(car_id, dt, soup, &mut rules, &mut car::CarIsland::<X, _>::new(sim, world));
        // A solo vehicle step is not logged; a shared one logs each island step (two with flag 4) and its TOI passes.
        let vehicle_steps = (phys.log.island_steps.len() - s0).max(1) as i64;
        let vehicle_tois = (phys.log.toi_calls.len() - t0) as i64;
        // World::step starts a new log: what it holds afterwards are the other islands' steps.
        phys.step(dt, soup, &mut rules);
        toi_calls = vehicle_tois + phys.log.toi_calls.len() as i64;
        vehicle_steps + phys.log.island_steps.len() as i64
    };
    compare_frame(sim, globals, cmp, &after_update, &after_slot, r)?;
    // The car-only check of compare_contacts expects one island step and no TOI pass; here every island counts.
    let mut car_only = r.clone();
    car_only.as_object_mut().context("row")?.remove("island_steps_h");
    car_only.as_object_mut().context("row")?.remove("toi_remaining_in");
    if toi_calls >= 0 {
        cmp.discrete(r["frame"].as_u64().unwrap_or(0), "toi_calls", toi_calls, r["toi_remaining_in"].as_array().map_or(-1, |a| a.len() as i64));
    }
    compare_contacts(sim, cmp, &car_only)?;
    let frame = r["frame"].as_u64().unwrap_or(0);
    cmp.discrete(frame, "island_steps", island_steps, r["island_steps_h"].as_array().map_or(-1, |a| a.len() as i64));
    let prop = tf_core::physics::BodyId(car_id.0 + 1);
    if std::env::var("TF_DEBUG_BP").is_ok_and(|v| v.split('-').map(|x| x.parse::<u64>().unwrap_or(0)).collect::<Vec<_>>().windows(2).any(|w| (w[0]..=w[1]).contains(&r["frame"].as_u64().unwrap_or(0)))) {
        let (c, p) = (phys.body(car_id), phys.body(prop));
        println!("frame {} car bp {:?} prop bp {:?} gap z {:e}", r["frame"], c.broadphase, p.broadphase, p.broadphase.0[2] - c.broadphase.1[2]);
    }
    let b = phys.body(prop);
    let n = &r["prop"];
    cmp.json_vec(frame, "prop.com", &b.com, &n["com"])?;
    cmp.json_vec(frame, "prop.quat", &b.quat, &n["quat"])?;
    cmp.json_vec(frame, "prop.v", &b.v, &n["v"])?;
    cmp.json_vec(frame, "prop.w", &b.w, &n["w"])?;
    let shared = phys.body(car_id).island == b.island;
    cmp.discrete(frame, "shared_island", i64::from(shared), i64::from(r["shared_island"].as_bool().unwrap_or(false)));
    let native_pair = r["car_island_pairs"]
        .as_array()
        .context("car_island_pairs")?
        .iter()
        .find(|p| p["shapes"].as_array().is_some_and(|s| s.iter().any(|x| x == "car") && s.iter().any(|x| x == "prop")));
    let port_pair = phys.dynamic_pairs().find(|(a, bb, _)| (*a == car_id && *bb == prop) || (*a == prop && *bb == car_id));
    cmp.discrete(frame, "car_prop_pair", i64::from(port_pair.is_some()), i64::from(native_pair.is_some()));
    if let (Some((a, _, joints)), Some(np)) = (port_pair, native_pair) {
        cmp.discrete(frame, "car_prop_pair.car_is_a", i64::from(a == car_id), i64::from(np["shapes"][0] == "car"));
        let nj = np["joints"].as_array().context("joints")?;
        cmp.discrete(frame, "car_prop_joints", joints.len() as i64, nj.len() as i64);
        for (k, (j, e)) in joints.iter().zip(nj).enumerate() {
            cmp.json_vec(frame, &format!("car_prop_joint{k}.p"), &j.point, &e["p"])?;
            cmp.json_vec(frame, &format!("car_prop_joint{k}.n"), &j.normal, &e["n"])?;
            cmp.scalar(frame, &format!("car_prop_joint{k}.depth"), j.depth, f(&e["depth"])?);
            cmp.json_vec(frame, &format!("car_prop_joint{k}.lambda"), &j.lambda, &e["lambda"])?;
        }
    }
    Ok(())
}

/// Validate the entire recording before replay so a skipped or truncated case cannot pass.
fn prop_cases(all: &Value) -> Result<&[Value]> {
    let cases = all["cases"].as_array().context("cases")?;
    ensure!(!cases.is_empty(), "Empty vehicle-prop suite");
    for case in cases {
        let name = case["case"].as_str().context("Missing case name")?;
        ensure!(case["status"] == "ok", "{name}: native status {}", case["status"]);
        let settle = case["settle_rows"].as_array().context("settle_rows")?;
        let rows = case["rows"].as_array().context("rows")?;
        ensure!(case["settle_frames"].as_u64() == Some(settle.len() as u64), "{name}: incomplete settle recording");
        ensure!(!rows.is_empty() && case["frames"].as_u64() == Some(rows.len() as u64), "{name}: incomplete driving recording");
        for (i, row) in settle.iter().chain(rows).enumerate() {
            ensure!(row["frame"].as_u64() == Some(i as u64 + 1), "{name}: expected frame {}", i + 1);
        }
    }
    Ok(cases)
}

#[test]
fn prop_replays_require_complete_consecutive_recordings() {
    let input = json!({"cases": [{"case": "test", "status": "ok", "settle_frames": 1,
        "frames": 1, "settle_rows": [{"frame": 1}], "rows": [{"frame": 2}]}]});
    assert_eq!(prop_cases(&input).unwrap().len(), 1);
    assert!(prop_cases(&json!({"cases": []})).is_err());
    for (key, value) in [
        ("status", json!("failed")), ("frames", json!(2)), ("settle_rows", json!([])),
        ("rows", json!([{"frame": 1}])), ("rows", json!([])),
    ] {
        let mut broken = input.clone();
        broken["cases"][0][key] = value;
        assert!(prop_cases(&broken).is_err(), "{broken}");
    }
}

/// `vehicle-prop-suite <report> <out>`: replays research/notes/native_vehicle_prop_suite.py cases (the car
/// and one prop box in the game world) through the car port hosted in tf_core::physics::World (VEH-1).
pub fn run_props(suite: &str, report: &str) -> Result<()> {
    use tf_core::physics::vehicle::VehicleHooks;
    let all: Value = serde_json::from_slice(&fs::read(suite).with_context(|| format!("Reading {suite}"))?)?;
    let mut out_cases = Vec::new();
    let mut total_failures = 0usize;
    for case in prop_cases(&all)? {
        let name = case["case"].as_str().context("Missing case name")?.to_owned();
        let cfg = &case["world_config"];
        let header = json!({"game_world_config": {"gravity": cfg["gravity_190"], "slop": cfg["slop_6f349c"], "iterations": cfg["iterations_180"]}});
        let host = host_for(&header, case, false)?;
        let mut cmp = Compare::default();
        let ty = case["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
        let setup = car::setup(ty).with_context(|| format!("No setup for DDRIVETYPE {ty}"))?;
        let profile = profile_from(&case["handling_profile_6b6040"])?;
        let spawn: M4 = arr(&case["spawn_matrix"])?;
        let mut sim = CarSim::new(Car::new::<F24>(setup, Car::spawn_matrix::<F24>(setup, spawn)), profile);
        set_shape_flag(&mut sim, case);
        let init = &case["after_init"];
        cmp.json_vec(0, "after_init.root_matrix", &sim.car.root, &init["root_matrix"])?;
        sim.produce_input(&Controls::from_mask(0, 0.0));
        let mut globals = Globals::default();
        let mut phys = tf_core::physics::World::new(tf_core::physics::WorldConfig::default());
        let state = car::CarIsland::<F24, _>::new(&mut sim, &host.world).state();
        let car_id = phys.add_vehicle(&state);
        let ps = &case["prop_setup"];
        let at: V3 = v3(&ps["position"])?;
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        // A level compound prop (VEH-1 2026-12-06: capsule / sphere / box children) is built as the rigid suite builds
        // it, which also checks its mass state and children against the native set-up.
        let prop = if ps.get("compound").is_some() {
            crate::rigid_suite::make_compound(&mut phys, &name, ps, at, None)?
        } else {
            let size: V3 = v3(&ps["size"])?;
            phys.add_box(&tf_core::physics::BoxDesc::prop(size, f(&ps["mass"])?).at(identity, at))
        };
        ensure!(prop.0 == car_id.0 + 1, "Prop body index");
        if ps.get("compound").is_some() {
            // Oracle order, not game behaviour: the compound case runs the level loader 0x622730 after the car init,
            // and its template add (0x622340) and removal (0x622530) re-add the car island's parking rows at the
            // list head, reversing them [EMU: with the reversal both compound cases replay bit-exact; without it
            // every frame from the first solve differs by mirrored signs]. In the game the level bodies load before
            // any car exists.
            phys.reverse_island_constraints(car_id);
        }
        if ps.get("compound").is_none() {
            cmp.json_vec(0, "prop.inv_inertia", &phys.body(prop).inv_inertia, &ps["inv_inertia_78"])?;
        }
        let idle = Controls::from_mask(0, 0.0);
        let settle = case["settle_rows"].as_array().context("settle_rows")?;
        for r in settle {
            prop_frame::<F24>(&mut sim, &mut globals, &host, &mut phys, car_id, &mut cmp, &idle, r, &mut |_, _| Ok(()))?;
        }
        if let Some(v) = ps.get("throw_v") {
            // VEH-1 thrown prop (oracle throw(): wake 0x622f50, shape 0x28 / island 4 / entity thrown, velocity).
            phys.wake(prop);
            phys.set_thrown(prop);
            phys.set_velocity(prop, v3(v)?, [0.0; 3]);
        }
        let rows = case["rows"].as_array().context("rows")?;
        for r in rows {
            let controls = Controls::from_mask(r["input_mask"].as_u64().context("mask")? as u32, f(&r["input_steer"])?);
            prop_frame::<F24>(&mut sim, &mut globals, &host, &mut phys, car_id, &mut cmp, &controls, r, &mut |_, _| Ok(()))?;
        }
        let vs = phys.vehicle_stats();
        println!(
            "{name}: frames {} failures {} failing_frames {} (first {:?}) max_error {:.3e} at {} | solo {} shared {} toi_skipped {} | car shared substeps {}",
            settle.len() + rows.len(),
            cmp.failures,
            cmp.failing_frames.len(),
            cmp.failing_frames.first(),
            cmp.max_error,
            cmp.max_error_at.as_ref().map_or("-".to_string(), |v| v.to_string()),
            vs.solo_steps,
            vs.shared_steps,
            vs.toi_skipped,
            sim.stats.shared_island_substeps,
        );
        total_failures += cmp.failures;
        out_cases.push(json!({"case": name, "pass": cmp.failures == 0, "failures": cmp.failures, "max_error": cmp.max_error,
            "max_error_at": cmp.max_error_at, "failing_frames": cmp.failing_frames.len(), "first_failing_frame": cmp.failing_frames.first(),
            "field_failures": cmp.field_failures, "first_failures": cmp.first_failures,
            "vehicle_stats": {"solo_steps": vs.solo_steps, "shared_steps": vs.shared_steps, "toi_skipped": vs.toi_skipped, "other_vehicles": vs.other_vehicles, "vehicle_pairs": vs.vehicle_pairs}}));
    }
    fs::write(report, serde_json::to_string_pretty(&json!({"suite": suite, "total_failures": total_failures, "cases": out_cases}))?)?;
    println!("total failures {total_failures}; wrote {report}");
    ensure!(total_failures == 0, "{total_failures} vehicle-prop mismatches, see {report}");
    Ok(())
}

/// One car of a two-car case (research/notes/native_vehicle_car_suite.py): its own CarSim and per-player globals (the
/// oracle swaps a copy of the player globals in around each car's phases) and its mirror body.
struct SuiteCar {
    key: &'static str,
    prefix: &'static str,
    sim: CarSim,
    globals: Globals,
    id: tf_core::physics::BodyId,
}

/// The car init of one car of a two-car case at its recorded spawn matrix (compared with `after_init`).
fn suite_car(c: &Value, cmp: &mut Compare) -> Result<CarSim> {
    let ty = c["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
    let setup = car::setup(ty).with_context(|| format!("No setup for DDRIVETYPE {ty}"))?;
    let profile = profile_from(&c["handling_profile_6b6040"])?;
    let spawn: M4 = arr(&c["spawn_matrix"])?;
    let mut sim = CarSim::new(Car::new::<F24>(setup, Car::spawn_matrix::<F24>(setup, spawn)), profile);
    let init = &c["after_init"];
    cmp.json_vec(0, "after_init.root_matrix", &sim.car.root, &init["root_matrix"])?;
    cmp.json_vec(0, "after_init.body_com_position", &sim.car.body.position, &init["body_com_position"])?;
    cmp.json_vec(0, "after_init.body_quaternion", &sim.car.body.orientation, &init["body_quaternion"])?;
    ensure!(c["n_wheels"].as_u64() == Some(sim.car.wheels.len() as u64), "Wheel count differs from the recording");
    ensure!(c["children"].as_array().map_or(0, Vec::len) == if sim.car.extra_boxes.is_empty() { 0 } else { sim.car.extra_boxes.len() + 1 }, "Shape list differs from the recording");
    sim.produce_input(&Controls::from_mask(0, 0.0));
    Ok(sim)
}

impl Compare {
    /// A discrete comparison of two descriptions (orders, names).
    fn text(&mut self, frame: u64, label: &str, actual: &str, expected: &str) {
        if actual != expected {
            self.fail(frame, json!({"frame":frame,"field":label,"actual":actual,"expected":expected}), label);
        }
    }
}

/// The world-side records of a two-car frame: the island list (world list order: flags, bodies, pairs, constraint
/// list), the shared-island bit and the car-car pair with its joints.
fn compare_car_world(phys: &tf_core::physics::World, cars: &[SuiteCar; 2], cmp: &mut Compare, r: &Value) -> Result<()> {
    use tf_core::physics::island::PairRef;
    use tf_core::physics::{BodyId, Owner};
    let frame = r["frame"].as_u64().unwrap_or(0);
    let ids = [cars[0].id.0 as usize, cars[1].id.0 as usize];
    let name = |k: usize| if k == ids[0] { "a".to_string() } else if k == ids[1] { "b".to_string() } else { format!("body{k}") };
    let owner = |o: Owner| match o {
        Owner::Shape(BodyId(k)) => name(k as usize),
        Owner::Child(BodyId(k), n) => format!("{}.child{n}", name(k as usize)),
        Owner::Triangle(_) | Owner::Node(_) => "static".to_string(),
    };
    let pair_names = |p: PairRef| -> (String, String) {
        match p {
            PairRef::Static(b) => ("static_world".into(), name(b)),
            PairRef::Dyn(s) => {
                let pr = phys.dyn_pair(s).expect("live pair");
                (name(pr.a), name(pr.b))
            }
        }
    };
    let native = r["islands"].as_array().context("islands")?;
    let port = phys.island_list();
    cmp.discrete(frame, "islands.count", port.len() as i64, native.len() as i64);
    for (k, (pi, ni)) in port.iter().zip(native).enumerate() {
        let label = |s: &str| format!("island{k}.{s}");
        let flags = i64::from(pi.flags & 5) | if pi.split_pending { 2 } else { 0 };
        cmp.discrete(frame, &label("flags"), flags, ni["flags_14"].as_i64().unwrap_or(-1) & 7);
        let bodies: Vec<String> = pi.bodies.iter().map(|&b| name(b)).collect();
        let nb: Vec<&str> = ni["bodies"].as_array().context("bodies")?.iter().filter_map(Value::as_str).collect();
        cmp.text(frame, &label("bodies"), &bodies.join(","), &nb.join(","));
        let pairs: Vec<String> = pi.pairs.iter().map(|&p| { let (a, b) = pair_names(p); format!("{a}-{b}") }).collect();
        let np: Vec<String> = ni["pairs"]
            .as_array()
            .context("pairs")?
            .iter()
            .map(|p| format!("{}-{}", p["shapes"][0].as_str().unwrap_or("?"), p["shapes"][1].as_str().unwrap_or("?")))
            .collect();
        cmp.text(frame, &label("pairs"), &pairs.join(","), &np.join(","));
        let cons: Vec<String> = pi.constraints.iter().map(|&(b, w)| format!("{}.w{w}", name(b))).collect();
        let nc: Vec<&str> = ni["constraints"].as_array().context("constraints")?.iter().filter_map(Value::as_str).collect();
        cmp.text(frame, &label("constraints"), &cons.join(","), &nc.join(","));
    }
    let shared = phys.body(cars[0].id).island == phys.body(cars[1].id).island;
    cmp.discrete(frame, "shared_island", i64::from(shared), i64::from(r["shared_island"].as_bool().unwrap_or(false)));
    let port_pair = phys
        .dynamic_pairs()
        .find(|(a, b, _)| (*a == cars[0].id && *b == cars[1].id) || (*a == cars[1].id && *b == cars[0].id));
    let native_pair = r["car_car_pair"].as_object();
    cmp.discrete(frame, "car_car_pair", i64::from(port_pair.is_some()), i64::from(native_pair.is_some()));
    if let (Some((a, b, joints)), Some(np)) = (port_pair, native_pair) {
        let shapes = format!("{}-{}", name(a.0 as usize), name(b.0 as usize));
        let ns = format!("{}-{}", np["shapes"][0].as_str().unwrap_or("?"), np["shapes"][1].as_str().unwrap_or("?"));
        cmp.text(frame, "car_car_pair.shapes", &shapes, &ns);
        let nj = np["joints"].as_array().context("joints")?;
        cmp.discrete(frame, "car_car_joints", joints.len() as i64, nj.len() as i64);
        for (k, (j, e)) in joints.iter().zip(nj).enumerate() {
            let l = |s: &str| format!("car_car_joint{k}.{s}");
            cmp.json_vec(frame, &l("p"), &j.point, &e["p"])?;
            cmp.json_vec(frame, &l("n"), &j.normal, &e["n"])?;
            cmp.scalar(frame, &l("depth"), j.depth, f(&e["depth"])?);
            cmp.scalar(frame, &l("mu"), j.mu, f(&e["mu"])?);
            cmp.json_vec(frame, &l("lambda"), &j.lambda, &e["lambda"])?;
            cmp.discrete(frame, &l("index"), i64::from(j.index), e["index_40"].as_i64().unwrap_or(-1));
            cmp.text(frame, &l("owner_a"), &owner(j.owner_a), e["owner_a"].as_str().unwrap_or("?"));
            cmp.text(frame, &l("owner_b"), &owner(j.owner_b), e["owner_b"].as_str().unwrap_or("?"));
        }
    }
    Ok(())
}

/// One two-car frame in the oracle's phase order: per car (a, b) the upside-down rule, nitro and the car frame; per
/// car the slot phase; per car the input producer (and the body sweep); one scene step of both cars' islands
/// (World::step_vehicles with both CarIslands) and the world's other islands; then both car records and the world.
/// The ram suite's hook, run in each car's vehicle update between the upside-down rule and nitro (index into `cars`).
type CarPre<'a> = &'a mut dyn FnMut(usize, &mut [SuiteCar; 2], &mut tf_core::physics::World) -> Result<()>;

fn car_pair_frame(cars: &mut [SuiteCar; 2], host: &Host, phys: &mut tf_core::physics::World, cmp: &mut Compare, r: &Value) -> Result<()> {
    car_pair_frame_ordered(cars, [0, 1], host, phys, cmp, r, &mut |_, _, _| Ok(()))
}

/// [`car_pair_frame`] with the vehicle list order (indices into `cars`) and the ram hook.
fn car_pair_frame_ordered(cars: &mut [SuiteCar; 2], order: [usize; 2], host: &Host, phys: &mut tf_core::physics::World, cmp: &mut Compare, r: &Value, pre: CarPre) -> Result<()> {
    use tf_core::physics::vehicle::VehicleHooks;
    let dt = 1.0f32 / 60.0;
    let world = &host.world;
    let mut controls = Vec::new();
    for c in cars.iter() {
        let rec = &r[c.key];
        controls.push(Controls::from_mask(rec["input_mask"].as_u64().context("mask")? as u32, f(&rec["input_steer"])?));
    }
    let resets_before: Vec<u32> = cars.iter().map(|c| c.sim.stats.upright_resets).collect();
    let mut after_update = vec![(Vec::new(), Vec::new()); 2];
    for &i in &order {
        cars[i].sim.upside_down::<F24>(world, dt);
        pre(i, cars, phys)?;
        let c = &mut cars[i];
        c.sim.nitro::<F24>(&mut c.globals, dt);
        c.sim.update::<F24>(dt);
        after_update[i] = (handling_fields(&c.sim.car), grips(&c.sim.car));
    }
    let mut after_slot = vec![(Vec::new(), Vec::new()); 2];
    for &i in &order {
        let c = &mut cars[i];
        c.sim.handling::<F24>(&mut c.globals, controls[i].accelerate, dt);
        c.sim.hit_window_tail::<F24>(dt);
        after_slot[i] = (handling_fields(&c.sim.car), grips(&c.sim.car));
    }
    for &i in &order {
        let c = &mut cars[i];
        c.sim.produce_input(&controls[i]);
        c.sim.sweep_entity();
    }
    let soup = &world.level;
    let mut rules = tf_core::physics::host::GameRules;
    let before = phys.vehicle_stats();
    {
        let [ca, cb] = cars;
        let (ida, idb) = (ca.id, cb.id);
        let mut ha = car::CarIsland::<F24, _>::new(&mut ca.sim, world);
        let mut hb = car::CarIsland::<F24, _>::new(&mut cb.sim, world);
        let mut list = [(ida, &mut ha as &mut dyn VehicleHooks), (idb, &mut hb as &mut dyn VehicleHooks)];
        if order[0] == 1 {
            list.swap(0, 1);
        }
        if scene_order() {
            phys.step_scene(dt, soup, &mut rules, &mut list);
        } else {
            phys.step_vehicles(dt, soup, &mut rules, &mut list);
        }
    }
    let after = phys.vehicle_stats();
    let island_steps = if scene_order() {
        phys.log.island_steps.len() as i64
    } else {
        // World::step starts a new log: what it holds afterwards are the other islands' steps.
        phys.step(dt, soup, &mut rules);
        (after.solo_steps + after.shared_steps - before.solo_steps - before.shared_steps) as i64 + phys.log.island_steps.len() as i64
    };
    let frame = r["frame"].as_u64().unwrap_or(0);
    for (i, c) in cars.iter().enumerate() {
        let rec = &r[c.key];
        cmp.prefix = c.prefix;
        compare_frame(&c.sim, &c.globals, cmp, &after_update[i], &after_slot[i], rec)?;
        // island_steps_h is world-wide (compared below).
        let mut own = rec.clone();
        own.as_object_mut().context("car record")?.remove("island_steps_h");
        compare_contacts(&c.sim, cmp, &own)?;
        if let Some(flips) = rec["flips_0x42e370"].as_array() {
            cmp.discrete(frame, "upright_reset", i64::from(c.sim.stats.upright_resets - resets_before[i]), flips.len() as i64);
        }
        let bp = phys.body(c.id).broadphase;
        cmp.json_vec(frame, "broadphase.lo", &bp.0, &rec["broadphase"]["lo"])?;
        cmp.json_vec(frame, "broadphase.hi", &bp.1, &rec["broadphase"]["hi"])?;
    }
    cmp.prefix = "";
    cmp.discrete(frame, "island_steps", island_steps, r[cars[0].key]["island_steps_h"].as_array().map_or(-1, |a| a.len() as i64));
    compare_car_world(phys, cars, cmp, r)
}

/// `vehicle-car-suite <report> <out>`: replays research/notes/native_vehicle_car_suite.py (two cars in one game
/// world: rear-end, head-on, T-bone, Optimus into BumbleBee) through two CarSims whose mirror bodies share one
/// tf_core::physics::World (VEH-1 car vs car). Every frame compares both cars' full records (as the one-car contact
/// replay), each car's broadphase box, the island list (flags, bodies, pairs, constraint list), the shared-island bit
/// and the car-car pair with its joints.
pub fn run_cars(suite: &str, report: &str) -> Result<()> {
    let all: Value = serde_json::from_slice(&fs::read(suite).with_context(|| format!("Reading {suite}"))?)?;
    let order: Vec<&str> = all["cases"][0]["list_order"].as_array().context("list_order")?.iter().filter_map(Value::as_str).collect();
    ensure!(order == ["a", "b"], "Unexpected vehicle list order {order:?}");
    let mut out_cases = Vec::new();
    let mut total_failures = 0usize;
    for case in all["cases"].as_array().context("cases")? {
        let name = case["case"].as_str().unwrap_or("?").to_owned();
        if case["status"].as_str() != Some("ok") {
            out_cases.push(json!({"case": name, "status": "native case not ok; skipped"}));
            continue;
        }
        let cfg = &case["world_config"];
        let header = json!({"game_world_config": {"gravity": cfg["gravity_190"], "slop": cfg["slop_6f349c"], "iterations": cfg["iterations_180"]}});
        let host = host_for(&header, case, false)?;
        let mut cmp = Compare::default();
        let mut config = tf_core::physics::WorldConfig::default();
        let filter = cfg["filter_68"].as_array().context("filter_68")?;
        for (k, w) in filter.iter().enumerate().take(16) {
            config.filter[k] = w.as_u64().context("filter word")? as u16;
        }
        let mut phys = tf_core::physics::World::new(config);
        // Car A is created first (sim, then its body and parking joints), then car B.
        let make = |key: &'static str, prefix: &'static str, cmp: &mut Compare, phys: &mut tf_core::physics::World| -> Result<SuiteCar> {
            use tf_core::physics::vehicle::VehicleHooks;
            cmp.prefix = prefix;
            let mut sim = suite_car(&case["cars"][&key[4..]], cmp)?;
            cmp.prefix = "";
            let state = car::CarIsland::<F24, _>::new(&mut sim, &host.world).state();
            let id = phys.add_vehicle(&state);
            Ok(SuiteCar { key, prefix, sim, globals: Globals::default(), id })
        };
        let a = make("car_a", "a.", &mut cmp, &mut phys)?;
        let b = make("car_b", "b.", &mut cmp, &mut phys)?;
        let mut cars = [a, b];
        let settle = case["settle_rows"].as_array().context("settle_rows")?;
        let rows = case["rows"].as_array().context("rows")?;
        for r in settle.iter().chain(rows) {
            car_pair_frame(&mut cars, &host, &mut phys, &mut cmp, r)?;
        }
        let vs = phys.vehicle_stats();
        println!(
            "{name}: frames {} failures {} failing_frames {} (first {:?}) max_error {:.3e} at {} | solo {} shared {} two-car {} car pairs {} other_vehicles {} toi_skipped {}",
            settle.len() + rows.len(),
            cmp.failures,
            cmp.failing_frames.len(),
            cmp.failing_frames.first(),
            cmp.max_error,
            cmp.max_error_at.as_ref().map_or("-".to_string(), |v| v.to_string()),
            vs.solo_steps,
            vs.shared_steps,
            vs.multi_vehicle_steps,
            vs.vehicle_pairs,
            vs.other_vehicles,
            vs.toi_skipped,
        );
        if cmp.failures > 0 {
            for f in cmp.first_failures.iter().take(6) {
                println!("  {f}");
            }
        }
        total_failures += cmp.failures;
        out_cases.push(json!({"case": name, "pass": cmp.failures == 0, "failures": cmp.failures, "scalars": cmp.scalars,
            "differing_bits": cmp.differing_bits, "first_differing_bits": cmp.first_bits, "max_error": cmp.max_error,
            "max_error_at": cmp.max_error_at, "failing_frames": cmp.failing_frames.len(), "first_failing_frame": cmp.failing_frames.first(),
            "field_failures": cmp.field_failures, "first_failures": cmp.first_failures,
            "vehicle_stats": {"solo_steps": vs.solo_steps, "shared_steps": vs.shared_steps, "multi_vehicle_steps": vs.multi_vehicle_steps,
                "vehicle_pairs": vs.vehicle_pairs, "other_vehicles": vs.other_vehicles, "toi_skipped": vs.toi_skipped}}));
    }
    fs::write(report, serde_json::to_string_pretty(&json!({"suite": suite, "total_failures": total_failures, "cases": out_cases}))?)?;
    println!("total failures {total_failures}; wrote {report}");
    Ok(())
}
