//! `vehicle-ram-suite <report> <out>`: replays research/notes/native_vehicle_ram_suite.py (VEH-1 / VEH-4: the vehicle
//! ram / unfreeze pass 0x430b30 and its push 0x41dd30) through tf_core::physics::ram, hosted as the prop suite (one car
//! and one PhysObjType prop) and the car suite (two cars, in the case's vehicle list order) are. In each vehicle update
//! the pass runs between the upside-down rule and nitro. Per frame and vehicle it compares the pass's gate inputs,
//! path, both sphere queries (centre, radius², listed bodies in island-list order), every closest-point call, the
//! unpins, the ram box tests and every push (all intermediates), the body and record snapshot before the pass and
//! after it, and after the world step; plus everything the prop / car suite compares per frame.
//! [HOST] Snapshot fourth lanes (rigid +0x2c / +0x3c) are not compared: a capped v writes a stale stack word there
//! (physics-contacts.md ram oracle §3.9). Records follow the oracle harness, which does not run the per-step reset
//! 0x4f3450.
use super::*;
use tf_core::physics::ram::{PushExit, RamLog, RamVehicle, RamWords, Site, record_flags};
use tf_core::physics::{BodyId, World};

fn hx(v: &Value) -> Result<f32> {
    let s = v.as_str().with_context(|| format!("Not a hex float: {v}"))?;
    Ok(f32::from_bits(u32::from_str_radix(s, 16)?))
}
fn hx3(v: &Value) -> Result<V3> {
    let a = v.as_array().context("Missing hex vector")?;
    ensure!(a.len() >= 3, "Short hex vector");
    Ok([hx(&a[0])?, hx(&a[1])?, hx(&a[2])?])
}

/// A body of the case by its oracle name, with its car simulation when it is a vehicle.
struct Named<'a> {
    name: &'static str,
    id: BodyId,
    sim: Option<&'a CarSim>,
}

fn name_of(names: &[(&'static str, BodyId)], id: BodyId) -> String {
    names.iter().find(|n| n.1 == id).map_or_else(|| format!("body{}", id.0), |n| n.0.to_string())
}

/// One body snapshot (com, quaternion, v, w, matrix position, phys+0x2a, record) against the oracle's.
fn compare_snapshot(cmp: &mut Compare, frame: u64, label: &str, phys: &World, bodies: &[Named], names: &[(&'static str, BodyId)], exp: &Value) -> Result<()> {
    for b in bodies {
        let Some(e) = exp.get(b.name) else { continue };
        let l = |s: &str| format!("{label}.{}.{s}", b.name);
        let body = phys.body(b.id);
        let (com, quat, v, w, pos) = match b.sim {
            Some(sim) => {
                let c = &sim.car;
                (c.body.position, c.body.orientation, c.body.velocity, c.body.angular_velocity, [c.root[12], c.root[13], c.root[14]])
            }
            None => (body.com, body.quat, body.v, body.w, [body.matrix[12], body.matrix[13], body.matrix[14]]),
        };
        cmp.vector(frame, &l("com"), &com, &hx3(&e["com"])?);
        let eq = e["quat"].as_array().context("quat")?;
        let eq: Vec<f32> = eq.iter().map(hx).collect::<Result<_>>()?;
        cmp.vector(frame, &l("quat"), &quat, &eq);
        cmp.vector(frame, &l("v"), &v, &hx3(&e["v4"])?);
        cmp.vector(frame, &l("w"), &w, &hx3(&e["w4"])?);
        cmp.vector(frame, &l("pos"), &pos, &hx3(&e["pos"])?);
        cmp.discrete(frame, &l("phys_flags_2a"), i64::from(body.flags), e["phys_flags_2a"].as_i64().unwrap_or(-1));
        let r = phys.record(b.id);
        let en = &e["entity"];
        cmp.discrete(frame, &l("type_44"), i64::from(r.kind), en["type_44"].as_i64().unwrap_or(-1));
        cmp.scalar(frame, &l("e3c"), r.speed_sum, hx(&en["e3c"])?);
        cmp.scalar(frame, &l("e40"), r.speed_max, hx(&en["e40"])?);
        let hitter = r.last_hitter.map_or_else(|| "0".to_string(), |h| name_of(names, h));
        let eh = match &en["e60"] {
            Value::String(s) => s.clone(),
            other => other.to_string(),
        };
        cmp.text(frame, &l("e60"), &hitter, &eh);
        cmp.discrete(frame, &l("e8a"), i64::from(r.pin_timer), en["e8a"].as_i64().unwrap_or(-1));
        cmp.discrete(frame, &l("ea8"), i64::from(r.flags_a8), en["ea8"].as_i64().unwrap_or(-1));
        cmp.discrete(frame, &l("ea9"), i64::from(r.flags_a9), en["ea9"].as_i64().unwrap_or(-1));
    }
    Ok(())
}

/// The snapshot after the pass: `before` with the recorded changes applied.
fn after_pass(entry: &Value) -> Result<Value> {
    let mut snap = entry["before"].clone();
    if let Some(changed) = entry["changed"].as_object() {
        for (body, fields) in changed {
            for (k, ba) in fields.as_object().context("changed fields")? {
                snap[body.as_str()][k.as_str()] = ba["after"].clone();
            }
        }
    }
    Ok(snap)
}

/// The pass's own trace against one `ram` entry.
fn compare_log(cmp: &mut Compare, frame: u64, e: &Value, log: &RamLog, car: &RamVehicle, phys: &World, names: &[(&'static str, BodyId)]) -> Result<()> {
    let nm = |id: BodyId| name_of(names, id);
    let g = &e["gate"];
    cmp.discrete(frame, "ram.gate.player_7e0", i64::from(car.player), (g["v7e0"].as_i64().unwrap_or(-1) >> 3) & 1);
    cmp.discrete(frame, "ram.gate.ram_7e1", i64::from(car.ram_enabled), (g["v7e1"].as_i64().unwrap_or(-1) >> 6) & 1);
    cmp.discrete(frame, "ram.gate.nitro_7e1", i64::from(car.nitro_active), (g["v7e1"].as_i64().unwrap_or(-1) >> 1) & 1);
    cmp.discrete(frame, "ram.gate.674_bit5", i64::from(car.gate_674), (g["v674"].as_i64().unwrap_or(-1) >> 5) & 1);
    cmp.discrete(frame, "ram.gate.7d0_bit3", i64::from(car.gate_7d0), (g["v7d0"].as_i64().unwrap_or(-1) >> 3) & 1);
    cmp.discrete(frame, "ram.gate.input_574", i64::from(car.input_flags), g["input_flags_574"].as_i64().unwrap_or(-1));
    cmp.scalar(frame, "ram.gate.speed_294", car.speed, hx(&g["speed_294"])?);
    cmp.discrete(frame, "ram.gate.share_f6", i64::from(car.words.share), g["share_f6"].as_i64().unwrap_or(-1));
    cmp.discrete(frame, "ram.gate.scale_f8", i64::from(car.words.scale), g["scale_f8"].as_i64().unwrap_or(-1));
    let mut path = Vec::new();
    if log.gates_passed {
        path.push("gates_passed");
        path.push("unfreeze_done");
    }
    if log.ram_ran {
        path.push("ram_enabled");
    }
    let np: Vec<&str> = e["path"].as_array().context("path")?.iter().filter_map(Value::as_str).collect();
    cmp.text(frame, "ram.path", &path.join(","), &np.join(","));
    let nq = e["queries"].as_array().context("queries")?;
    cmp.discrete(frame, "ram.queries", log.queries.len() as i64, nq.len() as i64);
    for (k, (q, n)) in log.queries.iter().zip(nq).enumerate() {
        cmp.vector(frame, &format!("ram.query{k}.centre"), &q.centre, &hx3(&n["centre"])?);
        cmp.scalar(frame, &format!("ram.query{k}.r2"), q.r2, hx(&n["r2"])?);
        cmp.discrete(frame, &format!("ram.query{k}.max"), q.max as i64, n["max"].as_i64().unwrap_or(-1));
        let bodies: Vec<String> = q.bodies.iter().map(|&b| nm(b)).collect();
        let nb: Vec<&str> = n["bodies"].as_array().context("bodies")?.iter().filter_map(Value::as_str).collect();
        cmp.text(frame, &format!("ram.query{k}.bodies"), &bodies.join(","), &nb.join(","));
    }
    let nc = e["closest_point_calls"].as_array().context("closest_point_calls")?;
    cmp.discrete(frame, "ram.closest_calls", log.closest.len() as i64, nc.len() as i64);
    for (k, (c, n)) in log.closest.iter().zip(nc).enumerate() {
        let site = match c.site {
            Site::Unfreeze => "unfreeze",
            Site::Ram => "ram",
        };
        cmp.text(frame, &format!("ram.closest{k}.site"), site, n["site"].as_str().unwrap_or("?"));
        let ty = if phys.body(c.body).is_compound() { 8 } else { 4 };
        cmp.discrete(frame, &format!("ram.closest{k}.shape_type"), ty, n["shape_type"].as_i64().unwrap_or(-1));
        cmp.vector(frame, &format!("ram.closest{k}.point"), &c.point, &hx3(&n["point"])?);
        cmp.vector(frame, &format!("ram.closest{k}.closest"), &c.closest, &hx3(&n["closest"])?);
    }
    let nu = e["unfreezes"].as_array().context("unfreezes")?;
    cmp.discrete(frame, "ram.unpins", log.unpins.len() as i64, nu.len() as i64);
    for (k, (u, n)) in log.unpins.iter().zip(nu).enumerate() {
        cmp.text(frame, &format!("ram.unpin{k}.body"), &nm(u.body), n["body"].as_str().unwrap_or("?"));
        cmp.discrete(frame, &format!("ram.unpin{k}.flags_before"), i64::from(u.flags_before), n["phys_flags_2a_before"].as_i64().unwrap_or(-1));
        cmp.discrete(frame, &format!("ram.unpin{k}.e8a_before"), i64::from(u.timer_before), n["e_8a_before"].as_i64().unwrap_or(-1));
    }
    let nt = e["box_tests"].as_array().context("box_tests")?;
    cmp.discrete(frame, "ram.box_tests", log.box_tests.len() as i64, nt.len() as i64);
    for (k, (t, n)) in log.box_tests.iter().zip(nt).enumerate() {
        let l = |s: &str| format!("ram.box{k}.{s}");
        cmp.text(frame, &l("body"), &nm(t.body), n["body"].as_str().unwrap_or("?"));
        cmp.vector(frame, &l("d"), &t.d, &hx3(&n["d"])?);
        cmp.scalar(frame, &l("abs_right"), t.abs_right, hx(&n["abs_right"])?);
        cmp.scalar(frame, &l("abs_up"), t.abs_up, hx(&n["abs_up"])?);
        cmp.scalar(frame, &l("fwd_pos"), t.forward, hx(&n["fwd_pos"])?);
        cmp.discrete(frame, &l("passed"), i64::from(t.passed), i64::from(n["passed"].as_bool().unwrap_or(false)));
    }
    let npush = e["pushes"].as_array().context("pushes")?;
    cmp.discrete(frame, "ram.pushes", log.pushes.len() as i64, npush.len() as i64);
    for (k, (p, n)) in log.pushes.iter().zip(npush).enumerate() {
        let l = |s: &str| format!("ram.push{k}.{s}");
        cmp.text(frame, &l("B"), &nm(car.body), n["B"].as_str().unwrap_or("?"));
        cmp.text(frame, &l("O"), &nm(p.target), n["O"].as_str().unwrap_or("?"));
        cmp.scalar(frame, &l("share"), car.words.share(), hx(&n["share"])?);
        cmp.scalar(frame, &l("scale"), car.words.scale(), hx(&n["scale"])?);
        cmp.discrete(frame, &l("strong"), i64::from(p.strong), n["strong"].as_i64().unwrap_or(-1));
        cmp.scalar(frame, &l("abs_v"), p.abs_v, hx(&n["abs_v"])?);
        let exit = match p.exit {
            PushExit::SlowCar => "abs_v_le_1",
            PushExit::NotClosing => "t_le_0",
            PushExit::Pushed => "pushed",
        };
        cmp.text(frame, &l("exit"), exit, n["exit"].as_str().unwrap_or("?"));
        for (key, actual) in [("n", p.n), ("side", p.side), ("c_side", p.c_side), ("P", p.p), ("lift", p.lift)] {
            if n.get(key).is_some() {
                cmp.vector(frame, &l(key), &actual, &hx3(&n[key])?);
            }
        }
        for (key, actual) in [("m", p.m), ("s", p.s), ("t", p.t), ("tm", p.tm)] {
            if n.get(key).is_some() {
                cmp.scalar(frame, &l(key), actual, hx(&n[key])?);
            }
        }
    }
    Ok(())
}

impl Compare {
    /// Adds another comparison's counts (failing frames re-sorted).
    fn merge(&mut self, o: Compare) {
        self.scalars += o.scalars;
        self.differing_bits += o.differing_bits;
        self.differing_bits_exact_frames += o.differing_bits_exact_frames;
        if o.max_error > self.max_error || (o.max_error.is_nan() && !self.max_error.is_nan()) {
            self.max_error = o.max_error;
            self.max_error_at = o.max_error_at;
        }
        self.failures += o.failures;
        for f in o.first_failures {
            if self.first_failures.len() < 16 {
                self.first_failures.push(f);
            }
        }
        self.failing_frames.extend(o.failing_frames);
        self.failing_frames.sort_unstable();
        self.failing_frames.dedup();
        for (k, v) in o.field_failures {
            *self.field_failures.entry(k).or_default() += v;
        }
        for b in o.first_bits {
            if self.first_bits.len() < 12 {
                self.first_bits.push(b);
            }
        }
        for (k, v) in o.bit_fields {
            *self.bit_fields.entry(k).or_default() += v;
        }
    }
}

#[derive(Default)]
struct Totals {
    passes: u64,
    gates: u64,
    unpins: u64,
    pushes: u64,
    pushed: u64,
    knocks: u64,
    inferred_closest: u64,
}

impl Totals {
    fn add(&mut self, log: &RamLog) {
        self.passes += 1;
        self.gates += u64::from(log.gates_passed);
        self.unpins += log.unpins.len() as u64;
        self.pushes += log.pushes.len() as u64;
        self.pushed += log.pushes.iter().filter(|p| p.exit == PushExit::Pushed).count() as u64;
        self.knocks += log.knocks.len() as u64;
        self.inferred_closest += u64::from(log.inferred_closest);
    }
    fn json(&self) -> Value {
        json!({"passes": self.passes, "gates_passed": self.gates, "unpins": self.unpins, "push_calls": self.pushes, "pushed": self.pushed,
            "creature_knocks": self.knocks, "inferred_closest_points": self.inferred_closest})
    }
}

fn words_for(header: &Value, vehicle: &str) -> Result<RamWords> {
    let w = header["ram_words"][vehicle].as_array().with_context(|| format!("No ram words for {vehicle}"))?;
    let words = RamWords { share: w[0].as_i64().context("share")? as i16, scale: w[1].as_i64().context("scale")? as i16 };
    ensure!(words == RamWords::for_character(vehicle), "RamWords::for_character({vehicle}) differs from the oracle header");
    Ok(words)
}

/// A car-vs-prop case (the prop suite host plus the pass).
fn prop_case(case: &Value, header: &Value, cmp: &mut Compare, rc: &mut Compare, totals: &mut Totals) -> Result<usize> {
    let cfg = &case["world_config"];
    let wc = json!({"game_world_config": {"gravity": cfg["gravity_190"], "slop": cfg["slop_6f349c"], "iterations": cfg["iterations_180"]}});
    let host = host_for(&wc, case, false)?;
    let ty = case["ddrivetype"].as_u64().context("Missing ddrivetype")? as u32;
    let setup = car::setup(ty).with_context(|| format!("No setup for DDRIVETYPE {ty}"))?;
    let profile = profile_from(&case["handling_profile_6b6040"])?;
    let spawn: M4 = arr(&case["spawn_matrix"])?;
    let mut sim = CarSim::new(Car::new::<F24>(setup, Car::spawn_matrix::<F24>(setup, spawn)), profile);
    cmp.json_vec(0, "after_init.root_matrix", &sim.car.root, &case["after_init"]["root_matrix"])?;
    sim.produce_input(&Controls::from_mask(0, 0.0));
    let mut globals = Globals::default();
    // The oracle harness stubs the game callback 0x50aa20, so no contact notify unpins.
    let mut phys = World::new(tf_core::physics::WorldConfig { contact_unpin: false, ..Default::default() });
    let car_id = phys.add_vehicle(&sim.vehicle_state());
    let ps = &case["prop_setup"];
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let prop = phys.add_box(&tf_core::physics::BoxDesc::prop(v3(&ps["size"])?, f(&ps["mass"])?).at(identity, v3(&ps["position"])?));
    ensure!(prop.0 == car_id.0 + 1, "Prop body index");
    let spec = &case["spec"];
    let vehicle = case["vehicle"].as_str().context("vehicle")?;
    // Records as the vehicle init and the prop spawn 0x4fbbd0 leave them; the pin 0x4f3850 from physobjtypes.
    phys.record_mut(car_id).kind = tf_core::physics::ram::KIND_VEHICLE;
    let pc = &header["prop_cfg"][spec["prop"].as_str().context("prop")?];
    {
        let r = phys.record_mut(prop);
        r.kind = tf_core::physics::ram::KIND_PROP;
        // Template +0x128 bit 4 (the oracle's prop templates have it) and BlockAutoUnpin.
        r.flags_a9 = record_flags::TEMPLATE_BIT4 | if pc["BlockAutoUnpin"].as_i64().unwrap_or(0) != 0 { record_flags::BLOCK_AUTO_UNPIN } else { 0 };
    }
    if spec["pinned"].as_bool().unwrap_or(false) {
        let timer = phys.pin(prop, f(&pc["PinRelease"])?, f(&pc["Energy"])?);
        cmp.discrete(0, "pin_timer", i64::from(timer), f(&case["pin_timer"])? as i64);
    }
    let names = [("car", car_id), ("prop", prop)];
    {
        let named = [Named { name: "car", id: car_id, sim: Some(&sim) }, Named { name: "prop", id: prop, sim: None }];
        compare_snapshot(cmp, 0, "after_init", &phys, &named, &names, &case["entities_after_init"])?;
    }
    let words = words_for(header, vehicle)?;
    let ram_enabled = spec["ram"].as_bool().unwrap_or(false);
    let run_pass = spec["run_pass"].as_bool().unwrap_or(true);
    let idle = Controls::from_mask(0, 0.0);
    let settle = case["settle_rows"].as_array().context("settle_rows")?;
    let rows = case["rows"].as_array().context("rows")?;
    for (k, r) in settle.iter().chain(rows).enumerate() {
        let controls = if k < settle.len() { idle } else { Controls::from_mask(r["input_mask"].as_u64().context("mask")? as u32, f(&r["input_steer"])?) };
        let frame = r["frame"].as_u64().unwrap_or(0);
        let entries = r["ram"].as_array().context("ram")?;
        cmp.discrete(frame, "ram.entries", i64::from(run_pass), entries.len() as i64);
        let pass_cmp = &mut *rc;
        let mut pre = |sim: &mut CarSim, phys: &mut World| -> Result<()> {
            if !run_pass {
                return Ok(());
            }
            let e = entries.first().context("No ram entry")?;
            {
                let named = [Named { name: "car", id: car_id, sim: Some(sim) }, Named { name: "prop", id: prop, sim: None }];
                compare_snapshot(pass_cmp, frame, "before", phys, &named, &names, &e["before"])?;
            }
            phys.refresh_vehicle(car_id, &sim.vehicle_state());
            let car = sim.ram_vehicle(car_id, words, ram_enabled);
            let log = phys.ram_pass(&car);
            totals.add(&log);
            let (v, w) = phys.velocity(car_id);
            sim.take_ram_push(v, w, None);
            compare_log(pass_cmp, frame, e, &log, &car, phys, &names)?;
            let named = [Named { name: "car", id: car_id, sim: Some(sim) }, Named { name: "prop", id: prop, sim: None }];
            compare_snapshot(pass_cmp, frame, "after_pass", phys, &named, &names, &after_pass(e)?)?;
            Ok(())
        };
        prop_frame::<F24>(&mut sim, &mut globals, &host, &mut phys, car_id, cmp, &controls, r, &mut pre)?;
        let named = [Named { name: "car", id: car_id, sim: Some(&sim) }, Named { name: "prop", id: prop, sim: None }];
        compare_snapshot(cmp, frame, "after_step", &phys, &named, &names, &r["after_step"])?;
    }
    Ok(settle.len() + rows.len())
}

/// A two-car case (the car suite host plus the pass, in the case's vehicle list order).
fn car_case(case: &Value, header: &Value, cmp: &mut Compare, rc: &mut Compare, totals: &mut Totals) -> Result<usize> {
    let cfg = &case["world_config"];
    let wc = json!({"game_world_config": {"gravity": cfg["gravity_190"], "slop": cfg["slop_6f349c"], "iterations": cfg["iterations_180"]}});
    let host = host_for(&wc, case, false)?;
    let mut config = tf_core::physics::WorldConfig { contact_unpin: false, ..Default::default() };
    for (k, w) in cfg["filter_68"].as_array().context("filter_68")?.iter().enumerate().take(16) {
        config.filter[k] = w.as_u64().context("filter word")? as u16;
    }
    let mut phys = World::new(config);
    let spec = &case["spec"];
    let mut make = |key: &'static str, prefix: &'static str, cmp: &mut Compare| -> Result<SuiteCar> {
        cmp.prefix = prefix;
        let sim = suite_car(&case["cars"][&key[4..]], cmp)?;
        cmp.prefix = "";
        let id = phys.add_vehicle(&sim.vehicle_state());
        phys.record_mut(id).kind = tf_core::physics::ram::KIND_VEHICLE;
        Ok(SuiteCar { key, prefix, sim, globals: Globals::default(), id })
    };
    let a = make("car_a", "a.", cmp)?;
    let b = make("car_b", "b.", cmp)?;
    let mut cars = [a, b];
    let order_names: Vec<&str> = case["list_order"].as_array().context("list_order")?.iter().filter_map(Value::as_str).collect();
    let order = match order_names.as_slice() {
        ["a", "b"] => [0, 1],
        ["b", "a"] => [1, 0],
        other => bail!("Unexpected vehicle list order {other:?}"),
    };
    let names = [("a", cars[0].id), ("b", cars[1].id)];
    let words = [words_for(header, case["cars"]["a"]["vehicle"].as_str().context("vehicle")?)?, words_for(header, case["cars"]["b"]["vehicle"].as_str().context("vehicle")?)?];
    let enabled = [spec["ram_a"].as_bool().unwrap_or(false), spec["ram_b"].as_bool().unwrap_or(false)];
    {
        let named = [Named { name: "a", id: cars[0].id, sim: Some(&cars[0].sim) }, Named { name: "b", id: cars[1].id, sim: Some(&cars[1].sim) }];
        compare_snapshot(cmp, 0, "after_init", &phys, &named, &names, &case["entities_after_init"])?;
    }
    let settle = case["settle_rows"].as_array().context("settle_rows")?;
    let rows = case["rows"].as_array().context("rows")?;
    for r in settle.iter().chain(rows) {
        let frame = r["frame"].as_u64().unwrap_or(0);
        let entries = r["ram"].as_array().context("ram")?;
        cmp.discrete(frame, "ram.entries", 2, entries.len() as i64);
        let pass_cmp = &mut *rc;
        let mut pre = |i: usize, cars: &mut [SuiteCar; 2], phys: &mut World| -> Result<()> {
            let tag = names[i].0;
            let e = entries.iter().find(|e| e["vehicle"] == tag).with_context(|| format!("No ram entry for {tag}"))?;
            {
                let named = [Named { name: "a", id: cars[0].id, sim: Some(&cars[0].sim) }, Named { name: "b", id: cars[1].id, sim: Some(&cars[1].sim) }];
                compare_snapshot(pass_cmp, frame, &format!("before_{tag}"), phys, &named, &names, &e["before"])?;
            }
            for c in cars.iter() {
                phys.refresh_vehicle(c.id, &c.sim.vehicle_state());
            }
            let car = cars[i].sim.ram_vehicle(cars[i].id, words[i], enabled[i]);
            let log = phys.ram_pass(&car);
            totals.add(&log);
            for (j, c) in cars.iter_mut().enumerate() {
                let (v, w) = phys.velocity(c.id);
                let speed = log.pushes.iter().filter(|p| p.target == c.id && p.exit == PushExit::Pushed).last().map(|p| p.s);
                if j == i || speed.is_some() {
                    c.sim.take_ram_push(v, w, speed);
                }
            }
            compare_log(pass_cmp, frame, e, &log, &car, phys, &names)?;
            let named = [Named { name: "a", id: cars[0].id, sim: Some(&cars[0].sim) }, Named { name: "b", id: cars[1].id, sim: Some(&cars[1].sim) }];
            compare_snapshot(pass_cmp, frame, &format!("after_pass_{tag}"), phys, &named, &names, &after_pass(e)?)?;
            Ok(())
        };
        car_pair_frame_ordered(&mut cars, order, &host, &mut phys, cmp, r, &mut pre)?;
        let named = [Named { name: "a", id: cars[0].id, sim: Some(&cars[0].sim) }, Named { name: "b", id: cars[1].id, sim: Some(&cars[1].sim) }];
        compare_snapshot(cmp, frame, "after_step", &phys, &named, &names, &r["after_step"])?;
    }
    Ok(settle.len() + rows.len())
}

pub fn run(suite: &str, report: &str) -> Result<()> {
    let all: Value = serde_json::from_slice(&fs::read(suite).with_context(|| format!("Reading {suite}"))?)?;
    ensure!(all["control_word"].as_str() == Some("0x7f"), "Expected the 24-bit control word 0x7f");
    let mut out_cases = Vec::new();
    let (mut total_failures, mut total_bits, mut total_scalars) = (0usize, 0usize, 0usize);
    for case in all["cases"].as_array().context("cases")? {
        let name = case["case"].as_str().unwrap_or("?").to_owned();
        if case["status"].as_str() != Some("ok") {
            out_cases.push(json!({"case": name, "status": "native case not ok; skipped"}));
            continue;
        }
        let mut cmp = Compare::default();
        // The pass's own comparisons (run inside the frame), merged afterwards.
        let mut rc = Compare::default();
        let mut totals = Totals::default();
        let frames = match case["kind"].as_str() {
            Some("prop") => prop_case(case, &all, &mut cmp, &mut rc, &mut totals)?,
            Some("cars") => car_case(case, &all, &mut cmp, &mut rc, &mut totals)?,
            other => bail!("Unknown case kind {other:?}"),
        };
        for b in rc.first_bits.iter().take(6) {
            println!("  pass bits {b}");
        }
        cmp.merge(rc);
        println!(
            "{name}: frames {frames} scalars {} differing_bits {} failures {} failing_frames {} (first {:?}) max_error {:.3e} | {}",
            cmp.scalars,
            cmp.differing_bits,
            cmp.failures,
            cmp.failing_frames.len(),
            cmp.failing_frames.first(),
            cmp.max_error,
            totals.json(),
        );
        for f in cmp.first_failures.iter().take(6) {
            println!("  {f}");
        }
        for b in cmp.first_bits.iter().take(4) {
            println!("  bits {b}");
        }
        total_failures += cmp.failures;
        total_bits += cmp.differing_bits;
        total_scalars += cmp.scalars;
        out_cases.push(json!({"case": name, "pass": cmp.failures == 0 && cmp.differing_bits == 0, "frames": frames, "scalars": cmp.scalars,
            "differing_bits": cmp.differing_bits, "bit_fields": cmp.bit_fields, "first_differing_bits": cmp.first_bits,
            "failures": cmp.failures, "max_error": cmp.max_error, "max_error_at": cmp.max_error_at,
            "failing_frames": cmp.failing_frames.len(), "first_failing_frame": cmp.failing_frames.first(),
            "field_failures": cmp.field_failures, "first_failures": cmp.first_failures, "ram": totals.json()}));
    }
    fs::write(report, serde_json::to_string_pretty(&json!({"suite": suite, "total_failures": total_failures,
        "differing_bits": total_bits, "scalars": total_scalars, "cases": out_cases}))?)?;
    println!("total failures {total_failures}, differing bits {total_bits}/{total_scalars}; wrote {report}");
    Ok(())
}
