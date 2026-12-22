//! Replays the private native rigid-body suite (research/reports/native-rigid-suite.json, made by
//! research/notes/native_rigid_suite.py: the game's DynoScene code under the emulator) through
//! tf_core::physics and compares every recorded frame.
//!
//! Set-up per case, as the harness builds it: the game world configuration, the oracle floor
//! (two triangles +-4000 at y = 0, internal bit on the shared diagonal) plus the optional wall
//! (z = const facing -z), the prop from its PhysObjType size / mass (prop spawn order), the
//! thrown flags (shape 0x28, island 4, entity thrown) and the initial velocities. Rotations are
//! recomputed from the harness angles (the JSON keeps 7 significant digits) and checked against
//! the recorded rows. The listener applies only the thrown-flag rule, like the harness stub.
//!
//! Per case: max abs error of position (com), orientation (quaternion), v and w over all frames,
//! the first frame where any of them exceeds 1e-4, the asleep frame, and joint / callback-point /
//! island-step / TOI-call counts against the native rows. The stack case also compares the base
//! box. Time-of-impact cases (2026-11-28): the harness's level triangles and short-decimal
//! rotation angles are read from the case; every conservative-advancement cast (0x641c50) is
//! compared in call order (pair kind, hit, GJK calls, and t / n / mu at the 7 digits), as are the
//! island-step and TOI remaining times. Compound cases (2026-11-29): the level-body template from
//! the case's primitives through `CompoundDesc::level_prop` (mass state checked against the
//! native set-up), joints compared with their owning child. Capsule / sphere children
//! (2026-11-29): child radius / core length checked, joint owners A and B and clip indices, and
//! the box-list pair joints compared. A report with `pair_vectors`
//! (research/notes/native_capsule_pairs.py) is replayed function by function instead, bit for
//! bit. Optional second argument: a JSON report path.
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value, json};
use std::fs;
use tf_core::physics::math::V3;
use tf_core::physics::{
    BodyId, BoxDesc, ChildShape, CompoundDesc, GameRules, Material, Owner, Primitive, PrimitiveKind, Tri, TriangleSoup, World,
    WorldConfig,
};

const TOLERANCE: f64 = 1e-4;

fn f(v: &Value) -> Result<f32> {
    Ok(v.as_f64().with_context(|| format!("Non-numeric value {v}"))? as f32)
}
fn vec<const N: usize>(v: &Value) -> Result<[f32; N]> {
    let a = v.as_array().context("Missing vector")?;
    ensure!(a.len() >= N, "Wrong vector size");
    let mut out = [0.0; N];
    for (o, x) in out.iter_mut().zip(a) {
        *o = f(x)?;
    }
    Ok(out)
}

/// The harness rotation R = Rz(roll) Rx(pitch) Ry(yaw) (row vectors), in f64, stored as f32.
fn rot_rows(yaw: f64, pitch: f64, roll: f64) -> [V3; 3] {
    // The harness's Python math.sin / math.cos are correctly rounded at pi; this toolchain's sin(pi)
    // is not (1.2246063538e-16, the x87 value), so the exact multiples use the correctly rounded
    // values the harness saw.
    let sc = |x: f64| -> (f64, f64) {
        if x == std::f64::consts::PI {
            (-1.0, 1.2246467991473532e-16)
        } else if x == -std::f64::consts::PI {
            (-1.0, -1.2246467991473532e-16)
        } else {
            (x.cos(), x.sin())
        }
    };
    let ((cy, sy), (cp, sp), (cr, sr)) = (sc(yaw), sc(pitch), sc(roll));
    let ry = [[cy, 0.0, -sy], [0.0, 1.0, 0.0], [sy, 0.0, cy]];
    let rx = [[1.0, 0.0, 0.0], [0.0, cp, sp], [0.0, -sp, cp]];
    let rz = [[cr, sr, 0.0], [-sr, cr, 0.0], [0.0, 0.0, 1.0]];
    let mul = |a: [[f64; 3]; 3], b: [[f64; 3]; 3]| {
        let mut m = [[0.0f64; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
            }
        }
        m
    };
    let m = mul(mul(rz, rx), ry);
    m.map(|r| r.map(|x| x as f32))
}

/// Harness angles per case (native_rigid_suite.case_table).
fn harness_rows(case: &str) -> Option<[V3; 3]> {
    match case {
        "drop_tilted_3m" => Some(rot_rows(0.3, 0.35, 0.25)),
        "throw_x_30_spin_from_1.5m" => Some(rot_rows(0.4, 0.0, 0.0)),
        "pole_wall_74.9" => Some(rot_rows(0.0, -std::f64::consts::FRAC_PI_2, 0.0)),
        "compound_slide_thrown" | "capsule_roll_thrown" | "capsule_hits_box" => {
            Some(rot_rows(0.0, -std::f64::consts::FRAC_PI_2, 0.0))
        }
        "compound_wall_thrown" | "compound_wall_75_no_sweep" | "capsule_wall_thrown" => {
            Some(rot_rows(std::f64::consts::PI, -std::f64::consts::FRAC_PI_2, 0.0))
        }
        "sphere_hits_box" | "mesh_tree_hits_box" => Some(rot_rows(0.0, 0.0, -std::f64::consts::FRAC_PI_2)),
        _ => None,
    }
}

fn level(wall_z: Option<f32>, flags: &[u8]) -> TriangleSoup {
    let e = 4000.0;
    let (a, b, c, d) = ([-e, 0.0, -e], [-e, 0.0, e], [e, 0.0, e], [e, 0.0, -e]);
    let mut tris = vec![[a, b, c], [a, c, d]];
    if let Some(z) = wall_z {
        let (a, b, c, d) = ([-60.0, -2.0, z], [60.0, -2.0, z], [60.0, 30.0, z], [-60.0, 30.0, z]);
        tris.push([a, c, b]);
        tris.push([a, d, c]);
    }
    TriangleSoup {
        tris: tris.into_iter().enumerate().map(|(i, v)| Tri::new(v, flags.get(i).copied().unwrap_or(0))).collect(),
        ..Default::default()
    }
}

#[derive(Default)]
struct Err {
    pos: f64,
    quat: f64,
    v: f64,
    w: f64,
    first_over: Option<u64>,
}

impl Err {
    fn add(&mut self, frame: u64, pos: f64, quat: f64, v: f64, w: f64) {
        self.pos = self.pos.max(pos);
        self.quat = self.quat.max(quat);
        self.v = self.v.max(v);
        self.w = self.w.max(w);
        if self.first_over.is_none() && pos.max(quat).max(v).max(w) > TOLERANCE {
            self.first_over = Some(frame);
        }
    }
}

/// The port's f32 rounded the way the harness wrote the native value: round(x, 6) where it did
/// (joint points and impulses), then 7 significant digits (Python `.7g`; Rust `{:.6e}` rounds the
/// same correctly-rounded way).
fn same_rounded(port: f32, native: f64, six_decimals: bool) -> bool {
    let mut x = f64::from(port);
    if six_decimals {
        x = format!("{x:.6}").parse().unwrap_or(f64::NAN);
    }
    let r: f64 = format!("{x:.6e}").parse().unwrap_or(f64::NAN);
    // serde_json's default float parser can land one f64 ulp away from the correctly rounded
    // value (seen on 3.402823e+38 = FLT_MAX at 7 digits); a 7-digit difference is 1e-7 relative.
    r == native || (r == 0.0 && native == 0.0) || (r - native).abs() <= native.abs() * 1e-14
}

fn max_diff(a: &[f32], b: &[f32]) -> f64 {
    a.iter().zip(b).map(|(x, y)| (f64::from(*x) - f64::from(*y)).abs()).fold(0.0, f64::max)
}

struct Counts {
    joint_frames_differing: usize,
    native_max_joints: usize,
    port_max_joints: usize,
    native_points: usize,
    port_points: usize,
    callback_frames_differing: usize,
    step_frames_differing: usize,
    toi_frames_differing: usize,
    native_casts: usize,
    port_casts: usize,
    native_cast_hits: usize,
    port_cast_hits: usize,
    cast_frames_differing: usize,
}

pub fn run(suite: &str, report: Option<&str>) -> Result<()> {
    let text = fs::read_to_string(suite).with_context(|| format!("Reading {suite}"))?;
    let doc: Value = serde_json::from_str(&text)?;
    if doc.get("pair_vectors").is_some() {
        return run_pairs(suite, &doc, report);
    }
    let cfg = &doc["game_world_config"];
    let config = WorldConfig::default();
    ensure!(f(&cfg["gravity"])? == config.gravity, "gravity differs from the port default");
    ensure!(f(&cfg["slop"])? == config.slop, "slop differs from the port default");
    ensure!(cfg["iterations"].as_u64() == Some(u64::from(config.iterations)), "iterations differ");
    let dt = f(&doc["dt"])?;
    let cases = doc["cases"].as_array().context("Missing cases")?;
    println!(
        "{:<26} {:>9} {:>9} {:>9} {:>9} {:>6} {:>11} {:>11} {:>9} {:>9} {:>7} {:>9} {:>7} {:>6} {:>5} {:>14}",
        "case",
        "pos",
        "quat",
        "v",
        "w",
        ">1e-4@",
        "asleep n/p",
        "joints n/p",
        "pts n/p",
        "jnt!=",
        "steps!=",
        "casts n/p",
        "hits",
        "cast!=",
        "unres",
        "7g differ/all"
    );
    let mut out = Vec::new();
    let mut within = 0;
    for case in cases {
        let name = case["case"].as_str().unwrap_or("?").to_owned();
        if case["status"].as_str() != Some("ok") {
            println!("{name:<26} native case not ok; skipped");
            out.push(json!({"case": name, "status": "skipped"}));
            continue;
        }
        let inputs = &case["inputs"];
        let setup = &case["setup"];
        let rows = case["rows"].as_array().context("Missing rows")?;
        let edge_flags: Vec<u8> = case["triangle_edge_flags"]
            .as_array()
            .context("Missing edge flags")?
            .iter()
            .map(|v| v.as_u64().unwrap_or(0) as u8)
            .collect();
        let wall_z = inputs.get("wall_z").map(f).transpose()?;
        // The harness's own triangle list when recorded (every vertex is a small integer or half
        // integer, exact through the JSON rounding), else the floor and optional wall.
        let host = match case["level_triangles"].as_array() {
            Some(list) => TriangleSoup {
                tris: list
                    .iter()
                    .enumerate()
                    .map(|(i, t)| {
                        let v = t.as_array().context("triangle")?;
                        ensure!(v.len() == 3, "triangle with {} vertices", v.len());
                        Ok(Tri::new([vec(&v[0])?, vec(&v[1])?, vec(&v[2])?], edge_flags.get(i).copied().unwrap_or(0)))
                    })
                    .collect::<Result<Vec<_>>>()?,
                ..Default::default()
            },
            None => level(wall_z, &edge_flags),
        };
        let mut world = World::new(config.clone());
        let thrown = inputs["thrown"].as_bool().unwrap_or(false);
        let make = |world: &mut World, s: &Value, position: V3, rows: Option<[V3; 3]>, friction: Option<f32>| -> Result<BodyId> {
            if s.get("compound").is_some() {
                return make_compound(world, &name, s, position, rows);
            }
            let size: V3 = vec(&s["size"])?;
            let mut desc = BoxDesc::prop(size, f(&s["mass"])?);
            if let Some(r) = rows {
                desc.rows = r;
            }
            desc.position = position;
            // The prop shares a material with the default values (the prop manager material).
            let mut m = Material::default();
            if let Some(mu) = friction {
                m.friction = mu;
            }
            let id = world.add_material(m);
            desc.material = Some(id);
            let body = world.add_box(&desc);
            let b = world.body(body);
            let half: V3 = vec(&s["half_extents_body"])?;
            ensure!(max_diff(&b.shape.half, &half) < 1e-6, "{name}: half extents {:?} vs {half:?}", b.shape.half);
            let inv: V3 = vec(&s["inv_inertia_78"])?;
            ensure!(max_diff(&b.inv_inertia, &inv) < 1e-8, "{name}: inverse inertia {:?} vs {inv:?}", b.inv_inertia);
            Ok(body)
        };
        let rows0 = match inputs.get("angles").and_then(Value::as_array) {
            // Full-precision angles (pi multiples) the JSON rounding would change: by case name.
            _ if harness_rows(&name).is_some() => harness_rows(&name),
            // Short decimal angles (exact through the JSON rounding), as the harness passes them.
            Some(a) if a.len() == 3 => Some(rot_rows(
                a[0].as_f64().unwrap_or(0.0),
                a[1].as_f64().unwrap_or(0.0),
                a[2].as_f64().unwrap_or(0.0),
            )),
            _ => harness_rows(&name),
        };
        if let Some(r) = rows0 {
            let rec: Vec<f32> = rows[0]["rows"]
                .as_array()
                .context("rows")?
                .iter()
                .flat_map(|x| x.as_array().cloned().unwrap_or_default())
                .map(|x| x.as_f64().unwrap_or(0.0) as f32)
                .collect();
            let ours: Vec<f32> = r.iter().flatten().copied().collect();
            ensure!(max_diff(&ours, &rec) < 1e-6, "{name}: harness rotation does not match the recorded rows");
        } else if inputs.get("rows").is_some() || inputs.get("angles").is_some() {
            bail!("{name}: case has rows but no harness angles");
        }
        let friction = inputs.get("friction").map(f).transpose()?;
        let id = make(&mut world, setup, vec(&inputs["position"])?, rows0, friction)?;
        if thrown {
            world.set_thrown(id);
        }
        let zero = json!([0.0, 0.0, 0.0]);
        let v0 = inputs.get("v").unwrap_or(&zero);
        let w0 = inputs.get("w").unwrap_or(&zero);
        world.set_velocity(id, vec(v0)?, vec(w0)?);
        let mut others = Vec::new();
        if let Some(extra) = inputs["extra_bodies"].as_array() {
            for (k, e) in extra.iter().enumerate() {
                let s = &setup["extra_bodies"][k];
                others.push(make(&mut world, s, vec(&e["position"])?, None, None)?);
            }
        }
        let mut err = Err::default();
        let mut base = Err::default();
        let mut counts = Counts {
            joint_frames_differing: 0,
            native_max_joints: 0,
            port_max_joints: 0,
            native_points: 0,
            port_points: 0,
            callback_frames_differing: 0,
            step_frames_differing: 0,
            toi_frames_differing: 0,
            native_casts: 0,
            port_casts: 0,
            native_cast_hits: 0,
            port_cast_hits: 0,
            cast_frames_differing: 0,
        };
        let (mut native_asleep, mut port_asleep) = (None, None);
        let mut first_detail = None;
        // (scalars compared at the JSON rounding, scalars that read differently)
        let mut digits = (0usize, 0usize);
        // The first scalars that read differently at the JSON rounding (diagnostics).
        let diffs = std::cell::RefCell::new(Vec::<Value>::new());
        for row in rows {
            let frame = row["frame"].as_u64().context("frame")?;
            if frame > 0 {
                world.step(dt, &host, &mut GameRules);
            }
            let b = world.body(id);
            let (com, quat, v, w): (V3, [f32; 4], V3, V3) =
                (vec(&row["com"])?, vec(&row["quat"])?, vec(&row["v"])?, vec(&row["w"])?);
            let e = (max_diff(&b.com, &com), max_diff(&b.quat, &quat), max_diff(&b.v, &v), max_diff(&b.w, &w));
            let before = err.first_over;
            err.add(frame, e.0, e.1, e.2, e.3);
            if before.is_none() && err.first_over.is_some() {
                first_detail = Some(json!({"frame": frame, "native": {"com": com, "quat": quat, "v": v, "w": w},
                    "port": {"com": b.com, "quat": b.quat, "v": b.v, "w": b.w}}));
            }
            let flags = row["phys_flags_2a"].as_u64().unwrap_or(0);
            if native_asleep.is_none() && flags & 2 != 0 {
                native_asleep = Some(frame);
            }
            if port_asleep.is_none() && b.is_asleep() {
                port_asleep = Some(frame);
            }
            for (k, o) in others.iter().enumerate() {
                let nb = &row["others"][k];
                let ob = world.body(*o);
                let (com, v, w): (V3, V3, V3) = (vec(&nb["com"])?, vec(&nb["v"])?, vec(&nb["w"])?);
                base.add(frame, max_diff(&ob.com, &com), 0.0, max_diff(&ob.v, &v), max_diff(&ob.w, &w));
            }
            // Rounded to the JSON's 7 significant digits, every scalar should read the same.
            let tally = std::cell::Cell::new(digits);
            let cmp = |port: &[f32], native: &Value, six_decimals: bool| {
                if let Some(a) = native.as_array() {
                    for (p, n) in port.iter().zip(a) {
                        let (all, bad) = tally.get();
                        let differs = !same_rounded(*p, n.as_f64().unwrap_or(f64::NAN), six_decimals);
                        tally.set((all + 1, bad + usize::from(differs)));
                        if differs && diffs.borrow().len() < 12 {
                            diffs.borrow_mut().push(json!({"frame": frame, "port": p, "native": n}));
                        }
                    }
                }
            };
            cmp(&b.com, &row["com"], false);
            cmp(&b.quat, &row["quat"], false);
            cmp(&b.v, &row["v"], false);
            cmp(&b.w, &row["w"], false);
            for (j, nj) in world.static_joints(id).iter().zip(row["joints"].as_array().into_iter().flatten()) {
                cmp(&j.lambda, &nj["lambda"], true);
                cmp(&j.point, &nj["p"], true);
                cmp(&[j.depth, j.mu], &json!([nj["depth"], nj["mu"]]), false);
                // Compound bodies: the child that owns the joint (joint +0x1c; capsule clip
                // points also +0x18, the capsule child, with the triangle node as owner B).
                let child = |o: Owner| match o {
                    Owner::Child(_, c) => i64::from(c),
                    _ => -1,
                };
                for (key, ours) in [("owner_b_child", child(j.owner_b)), ("owner_a_child", child(j.owner_a))] {
                    if let Some(k) = nj.get(key).and_then(Value::as_i64) {
                        let (all, bad) = tally.get();
                        tally.set((all + 1, bad + usize::from(ours != k)));
                    }
                }
                if let Some(k) = nj.get("index_40").and_then(Value::as_u64).filter(|_| nj.get("owner_a_child").is_some()) {
                    let (all, bad) = tally.get();
                    tally.set((all + 1, bad + usize::from(u64::from(j.index) != k)));
                }
            }
            // Dynamic-pair joints (island pairs of types [4, 4] box-box and, 2026-11-29, [4, 8]
            // box-list): count, point, depth, impulses, and for the list pairs the owners / index.
            let native_bb: Vec<&Value> = row["island_pairs"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|p| p["types"] == json!([4, 4]) || p["types"] == json!([4, 8]))
                .flat_map(|p| p["joints"].as_array().into_iter().flatten())
                .collect();
            let port_bb: Vec<_> = world.dynamic_pairs().flat_map(|(_, _, j)| j.iter().copied()).collect();
            if !native_bb.is_empty() || !port_bb.is_empty() {
                let (all, bad) = tally.get();
                tally.set((all + 1, bad + usize::from(native_bb.len() != port_bb.len())));
                for (j, nj) in port_bb.iter().zip(&native_bb) {
                    cmp(&j.lambda, &nj["lambda"], false);
                    cmp(&j.point, &nj["p"], false);
                    cmp(&j.normal, &nj["n"], false);
                    if nj.get("owner_a_child").is_some() {
                        cmp(&[j.depth, j.mu], &json!([nj["depth"], nj["mu"]]), false);
                        let child = |o: Owner| match o {
                            Owner::Child(_, c) => i64::from(c),
                            _ => -1,
                        };
                        let (all, bad) = tally.get();
                        // A kd-mesh triangle's owner word (joint +0x18 = the stack triangle's +0x18: quad index,
                        // | 0x20000 for the second half) is compared when recorded.
                        let raw_a = match (nj.get("owner_a_raw").and_then(Value::as_u64), j.owner_a) {
                            (Some(r), Owner::Triangle(t)) => r == u64::from(t),
                            (Some(_), Owner::Shape(_)) | (None, _) => true,
                            (Some(_), _) => false,
                        };
                        let same = nj["owner_a_child"].as_i64() == Some(child(j.owner_a))
                            && nj["owner_b_child"].as_i64() == Some(child(j.owner_b))
                            && nj["index_40"].as_u64() == Some(u64::from(j.index))
                            && raw_a;
                        tally.set((all + 1, bad + usize::from(!same)));
                    }
                }
            }
            for (k, o) in others.iter().enumerate() {
                let ob = world.body(*o);
                cmp(&ob.com, &row["others"][k]["com"], false);
                cmp(&ob.v, &row["others"][k]["v"], false);
                cmp(&ob.w, &row["others"][k]["w"], false);
            }
            if frame > 0 {
                // Island step lengths and TOI remaining times (a TOI hit leaves (1 - t) h).
                cmp(&world.log.island_steps, &row["island_steps_h"], false);
                cmp(&world.log.toi_calls, &row["toi_remaining_in"], false);
                // Conservative-advancement casts in call order: kind, hit, t, n, mu, GJK calls.
                let native_casts: Vec<&Value> = row["casts"].as_array().into_iter().flatten().collect();
                let port_casts = &world.log.casts;
                counts.native_casts += native_casts.len();
                counts.port_casts += port_casts.len();
                counts.native_cast_hits += native_casts.iter().filter(|c| c["hit"].as_u64() == Some(1)).count();
                counts.port_cast_hits += port_casts.iter().filter(|c| c.cast.hit()).count();
                let mut differs = native_casts.len() != port_casts.len();
                for (p, n) in port_casts.iter().zip(&native_casts) {
                    let kind = n["caller"].as_str().unwrap_or("");
                    differs |= p.static_pair != kind.starts_with("static_pair")
                        || u64::from(p.cast.hit()) != n["hit"].as_u64().unwrap_or(2)
                        || u64::from(p.cast.gjk_calls) != n["gjk_calls"].as_u64().unwrap_or(0);
                    cmp(&[p.cast.t, p.cast.mu], &json!([n["t"], n["mu"]]), false);
                    cmp(&p.cast.n, &n["n"], false);
                }
                counts.cast_frames_differing += usize::from(differs);
            }
            digits = tally.get();
            let nj = row["joints"].as_array().map_or(0, Vec::len);
            let pj = world.static_joints(id).len();
            counts.native_max_joints = counts.native_max_joints.max(nj);
            counts.port_max_joints = counts.port_max_joints.max(pj);
            counts.joint_frames_differing += usize::from(nj != pj);
            if frame > 0 {
                let np: usize = row["callback_contacts"]
                    .as_array()
                    .map_or(0, |c| c.iter().map(|x| x["points"].as_array().map_or(0, Vec::len)).sum());
                let pp: usize = world.log.callbacks.iter().map(|(_, p)| p.len()).sum();
                counts.native_points += np;
                counts.port_points += pp;
                counts.callback_frames_differing += usize::from(np != pp);
                let ns = row["island_steps_h"].as_array().map_or(0, Vec::len);
                counts.step_frames_differing += usize::from(ns != world.log.island_steps.len());
                let nt = row["toi_remaining_in"].as_array().map_or(0, Vec::len);
                counts.toi_frames_differing += usize::from(nt != world.log.toi_calls.len());
            }
        }
        let ok = err.pos <= 1e-3 && base.pos <= 1e-3;
        within += usize::from(ok);
        let opt = |o: Option<u64>| o.map_or("-".to_owned(), |x| x.to_string());
        println!(
            "{:<26} {:>9.2e} {:>9.2e} {:>9.2e} {:>9.2e} {:>6} {:>11} {:>11} {:>9} {:>9} {:>7} {:>9} {:>7} {:>6} {:>5} {:>14}",
            name,
            err.pos,
            err.quat,
            err.v,
            err.w,
            opt(err.first_over),
            format!("{}/{}", opt(native_asleep), opt(port_asleep)),
            format!("{}/{}", counts.native_max_joints, counts.port_max_joints),
            format!("{}/{}", counts.native_points, counts.port_points),
            counts.joint_frames_differing,
            counts.step_frames_differing + counts.toi_frames_differing,
            format!("{}/{}", counts.native_casts, counts.port_casts),
            format!("{}/{}", counts.native_cast_hits, counts.port_cast_hits),
            counts.cast_frames_differing,
            world.stats.toi_unresolved_sweeps,
            format!("{}/{}", digits.1, digits.0),
        );
        if !others.is_empty() {
            println!(
                "{:<26} {:>9.2e} {:>9} {:>9.2e} {:>9.2e} {:>6}",
                "  (base box)",
                base.pos,
                "-",
                base.v,
                base.w,
                opt(base.first_over)
            );
        }
        out.push(json!({
            "case": name, "within_1e-3_positions": ok,
            "max_abs": {"pos": err.pos, "quat": err.quat, "v": err.v, "w": err.w},
            "first_frame_over_1e-4": err.first_over, "first_over_detail": first_detail,
            "base_max_abs": if others.is_empty() { Value::Null } else {
                json!({"pos": base.pos, "v": base.v, "w": base.w, "first_over": base.first_over}) },
            "asleep_frame": {"native": native_asleep, "port": port_asleep},
            "max_joints": {"native": counts.native_max_joints, "port": counts.port_max_joints},
            "callback_points_total": {"native": counts.native_points, "port": counts.port_points},
            "frames_with_differing": {"joints": counts.joint_frames_differing,
                "callback_points": counts.callback_frames_differing,
                "island_steps": counts.step_frames_differing, "toi_calls": counts.toi_frames_differing,
                "casts": counts.cast_frames_differing},
            "casts": {"native": counts.native_casts, "port": counts.port_casts,
                "hits_native": counts.native_cast_hits, "hits_port": counts.port_cast_hits},
            "toi_unresolved_sweeps": world.stats.toi_unresolved_sweeps,
            "scalars_differing_at_json_rounding": digits.1, "scalars_compared": digits.0,
            "first_differing_scalars": diffs.into_inner(),
            "stats": format!("{:?}", world.stats),
        }));
    }
    println!("{within}/{} cases within 1e-3 on positions throughout", out.len());
    if let Some(path) = report {
        fs::write(path, serde_json::to_string_pretty(&json!({"suite": suite, "cases": out}))?)?;
        println!("report: {path}");
    }
    Ok(())
}

/// Pair-function vectors (research/notes/native_capsule_pairs.py): every native contact point
/// of the capsule / sphere pair functions compared bit for bit (point, normal, depth, index,
/// owner and material tags), plus the triangle-capsule edge cache and the shape volumes.
fn run_pairs(suite: &str, doc: &Value, report: Option<&str>) -> Result<()> {
    use std::collections::BTreeMap;
    use tf_core::physics::narrow::{self, NarrowCtx, NarrowStats, ShapeRef};
    use tf_core::physics::shape::BoxShape;
    use tf_core::physics::{CapsuleShape, MaterialId, SphereShape};
    let bits = |v: &Value| -> Result<f32> { Ok(f32::from_bits(v.as_u64().context("bits")? as u32)) };
    let tag_mat = |m: Option<MaterialId>| match m {
        None => "null",
        Some(MaterialId(1)) => "mat_a",
        Some(MaterialId(2)) => "mat_b",
        Some(MaterialId(3)) => "mat_tri",
        Some(_) => "?",
    };
    let m4 = |v: &Value| -> Result<[f32; 16]> { vec::<16>(v) };
    #[derive(Default)]
    struct K {
        vectors: usize,
        native_points: usize,
        port_points: usize,
        vectors_differing: usize,
        scalars: usize,
        scalars_differing: usize,
        cache_differing: usize,
        first: Vec<Value>,
    }
    let mut kinds: BTreeMap<String, K> = BTreeMap::new();
    for v in doc["pair_vectors"].as_array().context("pair_vectors")? {
        let kind = v["kind"].as_str().unwrap_or("?").to_owned();
        let k = kinds.entry(kind.clone()).or_default();
        k.vectors += 1;
        let (a, b) = (&v["a"], &v["b"]);
        let mut cache = [0u8; 32];
        if let Some(c) = v["cache_before"].as_array() {
            for (i, x) in c.iter().enumerate().take(32) {
                cache[i] = x.as_u64().unwrap_or(0) as u8;
            }
        }
        // Shape builders as the harness made them (exact f32 inputs).
        let capsule = |s: &Value, mat: u32| -> Result<CapsuleShape> {
            let mut c = CapsuleShape::new(f(&s["radius"])?, f(&s["half_length"])?);
            c.flags = s["flags"].as_u64().unwrap_or(7) as u8;
            c.material = Some(MaterialId(mat));
            c.set_matrix(&m4(&s["matrix"])?);
            Ok(c)
        };
        let sphere = |s: &Value, mat: u32| -> Result<SphereShape> {
            let mut c = SphereShape::new(f(&s["radius"])?);
            c.material = Some(MaterialId(mat));
            c.set_matrix(&m4(&s["matrix"])?);
            Ok(c)
        };
        let boxs = |s: &Value, mat: u32| -> Result<BoxShape> {
            let mut b = BoxShape::new(vec(&s["half"])?, s["flags"].as_u64().unwrap_or(7) as u8, 0, Some(MaterialId(mat)));
            b.set_matrix(&m4(&s["matrix"])?);
            Ok(b)
        };
        const NODE: u32 = 0x5eed;
        let tri = if a["type"] == "triangle" {
            let t = a["v"].as_array().context("v")?;
            let mut tri = Tri::new([vec(&t[0])?, vec(&t[1])?, vec(&t[2])?], a["edge_bits"].as_u64().unwrap_or(0) as u8);
            tri.owner = a["owner"].as_u64().unwrap_or(0) as u32;
            tri.material = Some(MaterialId(3));
            Some(tri)
        } else {
            None
        };
        let (oa, ob) = (Owner::Shape(BodyId(0)), Owner::Shape(BodyId(1)));
        let tag_owner = |o: Owner| -> String {
            match o {
                Owner::Node(NODE) => "tri_node".into(),
                Owner::Triangle(w) if Some(w) == tri.as_ref().map(|t| t.owner) => "tri_word".into(),
                o if o == oa => "a".into(),
                o if o == ob => "b".into(),
                o => format!("{o:?}"),
            }
        };
        let (cap_a, cap_b, sph_a, sph_b, box_a, box_b);
        let sa = match a["type"].as_str() {
            Some("triangle") => ShapeRef::Tri { tri: tri.as_ref().expect("tri"), node: NODE },
            Some("capsule") => {
                cap_a = capsule(a, 1)?;
                ShapeRef::Capsule(&cap_a, oa)
            }
            Some("sphere") => {
                sph_a = sphere(a, 1)?;
                ShapeRef::Sphere(&sph_a, oa)
            }
            Some("box") => {
                box_a = boxs(a, 1)?;
                ShapeRef::Box(&box_a, oa)
            }
            t => bail!("shape {t:?}"),
        };
        let sb = match b["type"].as_str() {
            Some("capsule") => {
                cap_b = capsule(b, 2)?;
                ShapeRef::Capsule(&cap_b, ob)
            }
            Some("sphere") => {
                sph_b = sphere(b, 2)?;
                ShapeRef::Sphere(&sph_b, ob)
            }
            // Triangle-box with the box's own flags (0x0f: the car pre-test 0x63a530, native-car-pretest-pairs.json).
            Some("box") => {
                box_b = boxs(b, 2)?;
                ShapeRef::Box(&box_b, ob)
            }
            t => bail!("shape {t:?}"),
        };
        let mut stats = NarrowStats::default();
        let mut list = Vec::new();
        narrow::generic(sa, sb, &mut list, &mut NarrowCtx { stats: &mut stats, edge_cache: &mut cache, meshes: &[], query_mask: 0 });
        let native: &Vec<Value> = v["native"]["points"].as_array().context("points")?;
        k.native_points += native.len();
        k.port_points += list.len();
        let mut differs = native.len() != list.len();
        for (p, n) in list.iter().zip(native) {
            let ours = [p.point.to_vec(), p.normal.to_vec(), vec![p.depth]].concat();
            let theirs: Vec<f32> = [&n["point"], &n["normal"]]
                .iter()
                .flat_map(|x| x.as_array().cloned().unwrap_or_default())
                .chain(std::iter::once(n["depth"].clone()))
                .map(|x| bits(&x))
                .collect::<Result<_>>()?;
            for (x, y) in ours.iter().zip(&theirs) {
                k.scalars += 1;
                if x.to_bits() != y.to_bits() {
                    k.scalars_differing += 1;
                    differs = true;
                }
            }
            let tags_ok = n["index"].as_u64() == Some(u64::from(p.index))
                && n["owner_a"].as_str() == Some(tag_owner(p.owner_a).as_str())
                && n["owner_b"].as_str() == Some(tag_owner(p.owner_b).as_str())
                && n["mat_a"].as_str() == Some(tag_mat(p.material_a))
                && n["mat_b"].as_str() == Some(tag_mat(p.material_b));
            differs |= !tags_ok;
        }
        if let Some(after) = v["native"]["cache_after"].as_array() {
            let same = after.iter().zip(cache.iter()).all(|(x, y)| x.as_u64() == Some(u64::from(*y)));
            k.cache_differing += usize::from(!same);
            differs |= !same;
        }
        if differs {
            k.vectors_differing += 1;
            if k.first.len() < 6 {
                k.first.push(json!({"id": v["id"], "native": native, "port": list.iter().map(|p| json!({
                    "point": p.point, "normal": p.normal, "depth": p.depth, "index": p.index,
                    "owner_a": tag_owner(p.owner_a), "owner_b": tag_owner(p.owner_b),
                    "mat_a": tag_mat(p.material_a), "mat_b": tag_mat(p.material_b)})).collect::<Vec<_>>(),
                    "port_bits": list.iter().map(|p| [p.point.to_vec(), p.normal.to_vec(), vec![p.depth]].concat()
                        .iter().map(|x| x.to_bits()).collect::<Vec<_>>()).collect::<Vec<_>>()}));
            }
        }
    }
    let mut vol_differing = 0;
    let vols = doc["volumes"].as_array().map_or(&[][..], Vec::as_slice);
    for v in vols {
        let c = CapsuleShape::new(f(&v["radius"])?, f(&v["half_length"])?);
        let s = SphereShape::new(f(&v["radius"])?);
        vol_differing += usize::from(c.volume().to_bits() as u64 != v["capsule_volume"].as_u64().unwrap_or(0));
        vol_differing += usize::from(s.volume().to_bits() as u64 != v["sphere_volume"].as_u64().unwrap_or(0));
    }
    println!(
        "{:<16} {:>8} {:>15} {:>10} {:>16} {:>7}",
        "pair", "vectors", "points n/p", "vec diff", "scalars diff/all", "cache!="
    );
    let mut out = Vec::new();
    let mut all_ok = vol_differing == 0;
    for (name, k) in &kinds {
        println!(
            "{name:<16} {:>8} {:>15} {:>10} {:>16} {:>7}",
            k.vectors,
            format!("{}/{}", k.native_points, k.port_points),
            k.vectors_differing,
            format!("{}/{}", k.scalars_differing, k.scalars),
            k.cache_differing
        );
        all_ok &= k.vectors_differing == 0;
        out.push(json!({"pair": name, "vectors": k.vectors, "native_points": k.native_points, "port_points": k.port_points,
            "vectors_differing": k.vectors_differing, "scalars": k.scalars, "scalars_differing": k.scalars_differing,
            "cache_differing": k.cache_differing, "first_differing": k.first}));
    }
    println!("volumes: {} vectors, {vol_differing} values differing", vols.len());
    println!("{}", if all_ok { "all pair vectors bit-identical" } else { "PAIR VECTORS DIFFER" });
    if let Some(path) = report {
        fs::write(path, serde_json::to_string_pretty(&json!({"suite": suite, "pairs": out,
            "volumes": {"vectors": vols.len(), "differing": vol_differing}}))?)?;
        println!("report: {path}");
    }
    Ok(())
}

/// The oracle's kd mesh (`mesh_bits`: KdTerrain tables with floats as f32 bits).
fn terrain_from_bits(m: &Value) -> Result<tf_formats::nu20::kd_terrain::KdTerrain> {
    use tf_formats::nu20::kd_terrain::{KdLeaf, KdNode, KdTerrain, Quad, Surface};
    let rows = |key: &str| -> Result<Vec<Vec<u64>>> {
        m[key]
            .as_array()
            .with_context(|| format!("mesh {key}"))?
            .iter()
            .map(|r| match r.as_array() {
                Some(a) => Ok(a.iter().map(|x| x.as_u64().unwrap_or(0)).collect()),
                None => Ok(vec![r.as_u64().unwrap_or(0)]),
            })
            .collect()
    };
    let fb = |x: u64| f32::from_bits(x as u32);
    Ok(KdTerrain {
        version: m["version"].as_u64().unwrap_or(4) as u8,
        vertices: rows("vertices")?.iter().map(|r| [fb(r[0]), fb(r[1]), fb(r[2])]).collect(),
        quads: rows("quads")?.iter().map(|r| Quad { v: [r[0] as u16, r[1] as u16, r[2] as u16, r[3] as u16], bounds: r[4] as u16 }).collect(),
        nodes: rows("nodes")?.iter().map(|r| KdNode { far_max: fb(r[0]), near_min: fb(r[1]), child: r[2] as u16, axis: r[3] as u8 }).collect(),
        leaves: rows("leaves")?
            .iter()
            .map(|r| KdLeaf { min: [fb(r[0]), fb(r[1]), fb(r[2])], max: [fb(r[3]), fb(r[4]), fb(r[5])], first: r[6] as u32, count: r[7] as u32 })
            .collect(),
        surfaces: rows("surfaces")?.iter().map(|r| Surface { class: r[0] as u8, mask: r[1] as u16 }).collect(),
        quad_surface: rows("quad_surface")?.iter().map(|r| r[0] as u8).collect(),
        edges: rows("edges")?.iter().map(|r| r[0] as u16).collect(),
    })
}

/// A compound case: the level body template from the case's primitives (record order, box half
/// extents, translation-only local matrices), record mass and PhysObjType Mass through
/// [`CompoundDesc::level_prop`]; the recorded mass state and child sizes must match.
pub(crate) fn make_compound(world: &mut World, name: &str, s: &Value, position: V3, rows: Option<[V3; 3]>) -> Result<BodyId> {
    let mut prims = Vec::new();
    let bits = |v: &Value| -> Option<Vec<f32>> {
        v.as_array().map(|a| a.iter().map(|x| f32::from_bits(x.as_u64().unwrap_or(0) as u32)).collect())
    };
    for p in s["primitives"].as_array().context("primitives")? {
        let kind = p["kind"].as_u64().context("kind")? as u8;
        // Exact bits when recorded (2026-12-19), else the rounded params / translation.
        let params: V3 = match bits(&p["params_bits"]) {
            Some(b) => b.try_into().map_err(|_| anyhow::anyhow!("params bits"))?,
            None => vec(&p["params"])?,
        };
        let local: tf_core::physics::math::M4 = match bits(&p["local_bits"]) {
            Some(b) => b.try_into().map_err(|_| anyhow::anyhow!("local bits"))?,
            None => {
                let t: V3 = vec(&p["translation"])?;
                let mut local = tf_core::physics::math::IDENTITY;
                local[12..15].copy_from_slice(&t);
                local
            }
        };
        let kind = PrimitiveKind::from_record(kind, params).context("primitive kind")?;
        prims.push(Primitive { kind, local: Some(local), mesh: p["mesh"].as_u64().map(|k| k as u16) });
    }
    let table: Vec<std::sync::Arc<tf_formats::nu20::kd_terrain::KdTerrain>> = match s.get("mesh_bits") {
        Some(m) => vec![std::sync::Arc::new(terrain_from_bits(m)?)],
        None => Vec::new(),
    };
    let mut d = CompoundDesc::level_prop_with_meshes(&prims, f(&s["record_mass"])?, f(&s["mass"])?, &table)
        .map_err(|e| anyhow::anyhow!("{name}: {e:?}"))?;
    if let Some(r) = rows {
        d.rows = r;
    }
    d.position = position;
    let inv: Vec<f32> = s["inv_inertia_78"].as_array().context("inv inertia")?.iter().take(3).map(f).collect::<Result<_>>()?;
    ensure!(max_diff(&d.inv_inertia, &inv) < 1e-8, "{name}: inverse inertia {:?} vs {inv:?}", d.inv_inertia);
    let com: V3 = vec(&s["com_offset_40"])?;
    ensure!(max_diff(&d.com_offset, &com) < 1e-7, "{name}: centre of mass {:?} vs {com:?}", d.com_offset);
    ensure!(d.mass == f(&s["rigid_mass_70"])? && u64::from(d.rigid_flags) == s["flags90"].as_u64().unwrap_or(99), "{name}: mass / flags");
    for (c, n) in d.children.iter().zip(s["children"].as_array().context("children")?) {
        let ty = n["type_5"].as_u64().unwrap_or(0);
        match &c.shape {
            ChildShape::Box(b) => {
                let half: V3 = vec(&n["half_20"])?;
                ensure!(ty == 4 && max_diff(&b.half, &half) < 1e-7, "{name}: child half extents {:?} vs {half:?}", b.half);
            }
            ChildShape::Capsule(cap) => {
                let (r, l) = (f(&n["radius_2c"])?, f(&n["half_length_3c"])?);
                ensure!(
                    ty == 7 && (cap.radius - r).abs() < 1e-6 && (cap.half_length - l).abs() < 1e-6,
                    "{name}: capsule {cap:?} vs r {r} len {l}"
                );
            }
            ChildShape::Sphere(sph) => {
                let r = f(&n["radius_2c"])?;
                ensure!(ty == 6 && (sph.radius - r).abs() < 1e-6, "{name}: sphere {sph:?} vs r {r}");
            }
            ChildShape::Mesh(k) => {
                // +0x20 / +0x30: the local box from the kd leaves (inflate is a no-op for type 1).
                let (lo, hi): (V3, V3) = (vec(&n["half_20"])?, vec(&n["bounds_hi_30"])?);
                ensure!(
                    ty == 1 && max_diff(&k.lo, &lo) < 1e-6 && max_diff(&k.hi, &hi) < 1e-6 && n["flags_4"].as_u64() == Some(6),
                    "{name}: kd mesh child {k:?} vs {lo:?} {hi:?}"
                );
                continue;
            }
        }
        ensure!(n["flags_4"].as_u64() == Some(7), "{name}: child flags");
    }
    Ok(world.add_compound(&d))
}
