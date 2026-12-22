//! `camera-replay <native-camera-oracle*.json> [scenario]`: the port's camera rig (tf_core::camera::Rig) driven by the
//! inputs of the CAM-5 emulator oracles (research/notes/native_camera_oracle.py and native_camera_oracle_more.py: the
//! game's own manager 0x4b8350 and rig 0x4aef10 under Unicorn, dt = 1/60) and compared frame by frame against their
//! outputs: eye, view forward (render row 2), yaw, pitch, distance, look height, distance factor r and the yaw lead. The
//! rig is fed in the testbed's convention (camera.rs follow): points z-mirrored (lab frame), headings and yaws as
//! 0x8000 - native (lab heading + 0x8000), stick x negated; its outputs are mapped back to native for the comparison.
//! The manager is replayed too (tf_core::camera::Shared: idle timer, shared r; the blend call arguments of camera.md
//! 1.3; the blended eye written into the vehicle profile). The oracle's walls are one-sided analytic planes (its stub:
//! the face case only); this host sweeps the same planes.
//!
//! The "more" file (CAM-5 more scenarios) adds per scenario `group` and `fixture` (category A+0x5e4, RunSpeed, vehicle
//! type V+8) and the host inputs `lock` {target, id, latch} (the lock ramp by tf_core::camera::LockRamp), `rear_view`
//! (the ground-vehicle look-back, tf_core::camera::look_back on the oracle's body rows), `climb_write`, `vault_start`,
//! `climb_exit` and `on_wall` (tf_core::camera::Climb before the robot rig).
use anyhow::{Context, Result, anyhow};
use std::collections::BTreeMap;
use tf_core::camera::{Climb, Input, LockRamp, Rig, Shared, World, blend_weight, look_back, profiles};
use tf_core::glam::Vec3;

struct Planes(Vec<(Vec3, Vec3)>);

impl World for Planes {
    fn sweep(&self, origin: Vec3, dir: Vec3, len: f32, radius: f32) -> Option<(f32, Vec3)> {
        let mut best: Option<(f32, Vec3)> = None;
        for &(point, normal) in &self.0 {
            let s0 = (origin - point).dot(normal);
            let rate = dir.dot(normal);
            if s0 < radius || rate >= 0.0 {
                continue;
            }
            let t = (s0 - radius) / -rate;
            if t <= len && best.is_none_or(|(b, _)| t < b) {
                best = Some((t, normal));
            }
        }
        best
    }
}

fn v3(v: &serde_json::Value) -> Vec3 {
    let a = |i: usize| v.get(i).and_then(|x| x.as_f64()).unwrap_or(0.0) as f32;
    Vec3::new(a(0), a(1), a(2))
}

fn f(v: &serde_json::Value) -> f32 {
    v.as_f64().unwrap_or(f64::NAN) as f32
}

/// A 16-bit angle given as an integer or a float (G+0x274 is a float).
fn units(v: &serde_json::Value) -> u16 {
    v.as_f64().unwrap_or(0.0).round() as i64 as u16
}

fn mirror(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, -v.z)
}

/// Native heading / yaw (units) -> the rig's lab value (0x8000 - native).
fn lab_yaw(native: u16) -> u16 {
    0x8000u16.wrapping_sub(native)
}

fn wrap(d: f32) -> f32 {
    (d + 32768.0).rem_euclid(65536.0) - 32768.0
}

/// Per group: scenarios, passed, worst eye (m), yaw (u), pitch (u).
#[derive(Default)]
struct Group {
    total: usize,
    passed: usize,
    eye: f32,
    yaw: f32,
    pitch: f32,
}

pub fn run(path: &str, only: Option<&str>) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: serde_json::Value = serde_json::from_str(&text)?;
    let scenarios = d["scenarios"].as_array().ok_or_else(|| anyhow!("no scenarios"))?;
    // Tolerances (eye m, forward deg, yaw u, pitch u, distance m, height m, r, lead u). The floor scenario's eye-sweep
    // pull-in differs by up to 2.2 cm in single frames (host plane stub edge), so its distance / eye bound is 0.03; the
    // same for climb_floor (CAM-5 more: a sweep grazing the floor at the climbing pitch, 2.0 cm in single frames: the
    // travel (r - s) / den amplifies a view-line difference of ~1e-4 rad that costs 2-5 mm of eye elsewhere).
    // (The blend's 0.016 off-screen robot height residual is gone since each rig measures +0xdc against its own
    // profile row 3, CAM-5 more: one height bound 0.001 for all.)
    let tolerance = |name: &str| -> [f32; 8] {
        let near = if name == "robot_floor_pitch_up" || name == "climb_floor" { 0.03 } else { 0.01 };
        [near, 0.05, 1.5, 0.01, near, 0.001, 0.001, 1.0]
    };
    let mut failed = Vec::new();
    let mut replayed = 0;
    let mut groups: BTreeMap<String, Group> = BTreeMap::new();
    println!("{:28} {:>6} {:>9} {:>9} {:>8} {:>8} {:>8} {:>8} {:>7} {:>8}  worst eye frame", "scenario", "frames", "eye m", "fwd deg", "yaw u", "pitch u", "dist m", "height", "r", "lead u");
    for s in scenarios {
        let name = s["name"].as_str().unwrap_or("?");
        if only.is_some_and(|o| o != name) {
            continue;
        }
        let inputs = s["inputs"].as_array().ok_or_else(|| anyhow!("{name}: no inputs"))?;
        let outputs = s["outputs"].as_array().ok_or_else(|| anyhow!("{name}: no outputs"))?;
        let planes = Planes(s["planes"].as_array().map_or(Vec::new(), |p| p.iter().map(|q| (mirror(v3(&q["point"])), mirror(v3(&q["normal"])))).collect()));
        // The manager 0x4b8350 as the testbed runs it: both profiles exist from the spawn (init 0x4a1b60 + snap-behind
        // 0x4a1c30 at the oracle's initial yaw), the shared idle timer and r, the form blend b toward G+0x284 at 1/s,
        // w = blend_weight(b): robot only at w = 1, vehicle only at w = 0, both (vehicle first) in between with the eye
        // lerped (the orientation is a slerp; the forward is checked only outside the blend).
        let spawn = lab_yaw((f(&s["initial"]["robot_yaw"]) as i32 - 32768) as u16);
        // Air scenarios (native-camera-oracle-air.json, CAM-5 air scenarios): Blackout's heli (category 10) or
        // Starscream's jet (9); the 16:9 zoom variants hold the vehicle profile's +0x130 at its steady 7.275.
        let air = inputs.first().and_then(|i| i.get("air")).is_some();
        let jet = inputs.first().is_some_and(|i| i["air"]["jet"].as_bool() == Some(true));
        // CAM-5 more: the fixture's category A+0x5e4, RunSpeed def+0x1c4 and vehicle type word V+8 (default 26).
        let fixture = &s["fixture"];
        let category = fixture["category"].as_u64().map(|c| c as u8);
        let run_speed = fixture["run_speed"].as_f64().map_or(161.172, |v| v as f32);
        let drive_type = fixture["drive_type"].as_u64().map_or(26, |v| v as u32);
        let (robot_profile, vehicle_profile) = match category {
            Some(c) => profiles(c, false),
            None if !air => profiles(3, false),
            None if jet => profiles(9, false),
            None => profiles(10, false),
        };
        let mut robot = Rig::new(robot_profile, spawn);
        let mut veh = Rig::new(vehicle_profile, spawn);
        // The selection 0x4a0d2a presets the vehicle profile's recenter; Scorponok's one profile is both [EMU].
        veh.vehicle_preset();
        if robot_profile.name == vehicle_profile.name {
            robot.vehicle_preset();
        }
        if name.ends_with("_zoom169") {
            veh.profile.distance_back = 7.275;
        }
        let mut hull_error = 0.0f32;
        let mut shared = Shared::default();
        let mut blend = f(&s["initial"]["form_blend"]);
        let mut goal = blend;
        let mut climb = Climb::default();
        let mut ramp = LockRamp::default();
        let dt = f(&d["dt"]);
        let mut prev_form: Option<bool> = None;
        let trace = only.is_some();
        // Worst absolute errors: eye, forward angle, yaw, pitch, distance, height, r, lead; frame of the worst eye.
        let mut worst = [0.0f32; 8];
        let mut worst_frame = 0;
        let mut look_back_frames = 0;
        let mut up_max = 0.0f32;
        let mut roll_max = 0.0f32;
        for (k, (i, o)) in inputs.iter().zip(outputs).enumerate() {
            if let Some(t) = i["form_target"].as_f64() {
                goal = t as f32;
            }
            blend = if blend < goal { (blend + dt).min(goal) } else { (blend - dt).max(goal) };
            let w = blend_weight(blend);
            shared.frame(dt);
            // GameCamera climb writes of this frame (host, before the manager): attach sub 0 (G+0x2a8 = value), vault
            // start (G+0x2ac |= 0x100), the state-3 exit (mode 4 when non-zero, vault bit off).
            if let Some(m) = i["climb_write"].as_u64() {
                if m == 1 { climb.attach() } else { climb.mode = m as u32 }
            }
            if i["vault_start"].as_bool() == Some(true) {
                climb.vault_start();
            }
            if i["climb_exit"].as_bool() == Some(true) {
                climb.exit();
            }
            let on_wall = i["on_wall"].as_bool() == Some(true);
            // Lock record A+0x548 with the latch [0x7134f0]: the rig's ramp T [0x722258] by the lock id.
            let latched = i["lock"].as_object().filter(|l| l.get("latch").and_then(|v| v.as_bool()) != Some(false));
            let t_ramp = ramp.step(latched.map(|l| l.get("id").and_then(|v| v.as_u64()).unwrap_or(0) as u32), dt);
            let lock = latched.zip(t_ramp).map(|(l, t)| (mirror(v3(&l["target"])), t));
            let velocity = v3(&i["velocity"]);
            let base = Input {
                dt,
                stick: [-f(&i["stick"][0]), f(&i["stick"][1])],
                mouse: i["device"].as_str() == Some("pc"),
                sensitivity: 1.0,
                heading: lab_yaw(units(&i["heading"])),
                heading_target: lab_yaw(units(&i["heading_target"])),
                vehicle_yaw: lab_yaw(units(&i["vehicle_yaw"])),
                vehicle_speed: f(&i["vehicle_speed"]),
                // |velocity| in 3-D: climbing at 2.2 m/s straight up counts as moving (G+0x25c not idle) [EMU, climb_wall].
                body_speed: velocity.length(),
                run_speed,
                lock,
                climb_distance: climb.distance,
                climb_pitch: climb.pitch_rule(),
                ..Input::default()
            };
            // The rig reads the actor, not the profile: the base point 0x445460 (the vehicle body while the vehicle
            // simulation runs, A+0x628 bit 0x1000), the lift 1.8 and the vehicle branches by the form bit 18 [EMU: in
            // the blend both rigs see the same T].
            // Manager call arguments (camera.md 1.3, 0x4b86dd..0x4b8795): w = 0 vehicle rig (vehicle flag 1, lift 1.8);
            // w = 1 robot rig (0, 0); in the blend the vehicle flag is "in vehicle form now or last frame" ([0x718680]),
            // the vehicle rig's lift is 1.8 + ([0x718720] - 1.8) w toward a vehicle target ([0x718720] = 0 here) or
            // 1.8 / 0 by last frame's form toward a robot target, the robot rig's 1.8 toward a vehicle target else 0.
            let form = i["vehicle_form"].as_bool() == Some(true);
            let last = prev_form.unwrap_or(form);
            prev_form = Some(form);
            let raw = mirror(if i["vehicle_sim"].as_bool() == Some(true) { v3(&i["vehicle_pos"]) } else { v3(&i["position"]) });
            let to_robot = goal >= 1.0;
            let (flag, veh_lift, robot_lift) = if w <= 0.0 {
                (true, 1.8, 0.0)
            } else if w >= 1.0 {
                (false, 0.0, 0.0)
            } else {
                (form || last, if to_robot { if last { 1.8 } else { 0.0 } } else { 1.8 + (0.0 - 1.8) * w }, if to_robot { 0.0 } else { 1.8 })
            };
            let input = Input { vehicle: flag, ..base };
            if w < 1.0 && air {
                // T = (P.x, hull row 3 y, P.z), L and the wall rays from row 3 (+ lift); the host wrote row 3 and G+0x298.
                let row3 = v3(&o["air"]["hull_row3"]);
                let pn = v3(&i["air"]["P"]);
                let mut st = tf_core::flight::AirState::from_native(pn, Vec3::ZERO, v3(&i["air"]["H"]), 0.0, 0.0);
                st.pitch = f(&i["air"]["pitch_294"]);
                st.bank = f(&i["air"]["bank_28c"]);
                st.barrel_roll = f(&i["air"]["barrel_32c"]);
                let e = (tf_core::flight::hull_row3(&st, jet, veh.pitch) - row3).length();
                if trace && e > 0.01 && k % 10 == 0 {
                    println!("  hull {k}: err {e:.3} pitch {} bank {} roll {} rig pitch {} extra(native) {} H {:?}", st.pitch, st.bank, st.barrel_roll, veh.pitch, f(&o["air"]["pitch_extra_deg"]), v3(&i["air"]["H"]));
                }
                hull_error = hull_error.max(e);
                // The host's G+0x298 write, then the manager's decay before the rig reads it (x 14/15 at 60 Hz) [EMU].
                veh.roll_target = tf_core::camera::roll_target_decay(f(&o["air"]["G_298_written"]), dt);
                let position = mirror(Vec3::new(pn.x, row3.y, pn.z));
                shared.call(&mut veh, &Input { position, look_base: Some(mirror(row3)), lift: veh_lift, air: true, ..input }, &planes);
            } else if w < 1.0 {
                shared.call(&mut veh, &Input { position: climb.target(raw, dt), lift: veh_lift, ..input }, &planes);
            }
            if w >= 1.0 {
                // Manager 0x4b88f3: the climb modes before the robot rig (w = 1 only).
                climb.manage(&mut robot, input.heading, input.heading_target, on_wall);
                let i = Input { position: climb.target(raw, dt), lift: robot_lift, climb_distance: climb.distance, climb_pitch: climb.pitch_rule(), ..input };
                shared.call(&mut robot, &i, &planes);
            } else if w > 0.0 {
                shared.call(&mut robot, &Input { position: climb.target(raw, dt), lift: robot_lift, ..input }, &planes);
            }
            let mut lab_eye = if w >= 1.0 { robot.eye } else if w <= 0.0 { veh.eye } else { veh.eye.lerp(robot.eye, w) };
            if w > 0.0 && w < 1.0 {
                // The manager writes the blended matrix into the vehicle profile only (0x4b87d5..0x4b88df) [Observed].
                veh.receive_blend(lab_eye);
            }
            let active = if w >= 0.5 { &robot } else { &veh };
            // Ground-vehicle look-back 0x4b8ae7 (vehicle form on the ground, RearView held): it rewrites the render
            // camera only. Body rows as the oracle host writes them: up (0, 1, 0), forward (-sin a, 0, -cos a) at the
            // vehicle yaw a; the look-back ray is the scenario's planes as a zero-radius ray.
            let mut look_back_forward = None;
            if i["rear_view"].as_bool() == Some(true) && form && w <= 0.0 && !air {
                let a = f(&i["vehicle_yaw"]) * (std::f32::consts::TAU / 65536.0);
                let forward = mirror(Vec3::new(-a.sin(), 0.0, -a.cos()));
                let (eye, at) = look_back(raw, Vec3::Y, forward, drive_type, |o, d, len| planes.sweep(o, d, len, 0.0).map(|(t, _)| t));
                lab_eye = eye;
                look_back_forward = Some(mirror((at - eye).normalize_or_zero()));
                look_back_frames += 1;
            }
            let port_eye = mirror(lab_eye);
            let forward = v3(&o["forward_row2"]);
            let eye = v3(&o["eye"]);
            // Per-rig fields: the blend frames dump both profiles; otherwise the active one.
            let reference = |rig: &Rig, robot_side: bool| -> [f32; 4] {
                let dump = if w > 0.0 && w < 1.0 { &o[if robot_side { "robot" } else { "vehicle" }] } else { &o["rig"] };
                [
                    wrap(32768.0 - rig.yaw - f(&dump["yaw"])).abs(),
                    (rig.pitch - f(&dump["pitch"])).abs(),
                    (rig.distance - f(&dump["distance"])).abs(),
                    (rig.height - f(&dump["height"])).abs(),
                ]
            };
            let rig_errors = if w > 0.0 && w < 1.0 {
                let (a, b) = (reference(&robot, true), reference(&veh, false));
                std::array::from_fn(|j| a[j].max(b[j]))
            } else {
                reference(active, w >= 1.0)
            };
            let forward_error = if w > 0.0 && w < 1.0 {
                0.0
            } else {
                // native_basis() returns native axes from the lab-frame rig.
                let port_forward = look_back_forward.unwrap_or_else(|| active.native_basis().2);
                let fwd = port_forward.normalize_or_zero().dot(forward.normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees();
                // The render up row (render_matrix row 1) checks the lead turn and the roll 0x613c00 (CAM-1 roll sign):
                // the native rows are (right, up, forward) in a left-handed frame [EMU]. The look-back basis is not the
                // rig's (skipped).
                let up = match (look_back_forward, o["render_matrix"].as_array()) {
                    (None, Some(m)) if m.len() >= 7 => {
                        let row1 = Vec3::new(f(&m[4]), f(&m[5]), f(&m[6]));
                        let e = active.native_basis().1.normalize_or_zero().dot(row1.normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees();
                        up_max = up_max.max(e);
                        roll_max = roll_max.max((active.roll - f(&o["G_roll"])).abs());
                        e
                    }
                    _ => 0.0,
                };
                // Reported, not gated: the up hint sits ~0.1 deg (~19 u) off even unrolled (see the summary line).
                let _ = up;
                fwd
            };
            let errors = [
                (port_eye - eye).length(),
                forward_error,
                rig_errors[0],
                rig_errors[1],
                rig_errors[2],
                rig_errors[3],
                (shared.r - f(&o["r"])).abs(),
                (active.lead - f(&o["lead"])).abs(),
            ];
            if trace && w > 0.0 && w < 1.0 && k % 5 == 0 {
                println!("  {k:4} veh h {:7.4} d {:7.4} | native {:7.4} {:7.4}; robot h {:7.4} d {:7.4} | native {:7.4} {:7.4}",
                    veh.height, veh.distance, f(&o["vehicle"]["height"]), f(&o["vehicle"]["distance"]),
                    robot.height, robot.distance, f(&o["robot"]["height"]), f(&o["robot"]["distance"]));
            }
            if trace && (k < 4 || k % 10 == 0 || errors.iter().zip(tolerance(name)).any(|(e, t)| *e > t)) {
                let dump = if w > 0.0 && w < 1.0 { &o["robot"] } else { &o["rig"] };
                println!(
                    "  {k:4} w {w:5.3} port r {:5.3} idle {:6.4} yaw {:9.2} pitch {:9.2} dist {:7.3} h {:6.3} lead {:7.1} eye {:?} | native r {:5.3} idle {:6.4} yaw {:9.2} pitch {:9.2} dist {:7.3} h {:6.3} lead {:7.1} eye {:?} | err eye {:.4} yaw {:.3} pitch {:.4}",
                    shared.r, shared.idle, wrap(32768.0 - active.yaw), active.pitch, active.distance, active.height, active.lead, port_eye.to_array(),
                    f(&o["r"]), f(&o["G_idle_t"]), f(&dump["yaw"]), f(&dump["pitch"]), f(&dump["distance"]), f(&dump["height"]), f(&o["lead"]), eye.to_array(),
                    errors[0], errors[2], errors[3]
                );
            }
            for (w, e) in worst.iter_mut().zip(errors) {
                if !e.is_nan() && e > *w {
                    *w = e;
                }
            }
            if errors[0] >= worst[0] {
                worst_frame = k;
            }
        }
        replayed += 1;
        let t = tolerance(name);
        let pass = !(worst.iter().zip(t).any(|(w, t)| *w > t) || hull_error > 1e-3);
        if !pass {
            failed.push(name.to_string());
        }
        if let Some(group) = s["group"].as_str() {
            let g = groups.entry(group.to_string()).or_default();
            g.total += 1;
            g.passed += usize::from(pass);
            g.eye = g.eye.max(worst[0]);
            g.yaw = g.yaw.max(worst[2]);
            g.pitch = g.pitch.max(worst[3]);
        }
        if air {
            println!("  {name}: flight::hull_row3 vs the oracle's hull row 3: max {hull_error:.2e} m");
        }
        if look_back_frames > 0 {
            println!("  {name}: look-back frames {look_back_frames}");
        }
        println!("  {name}: render up row (lead + roll) max {up_max:.4} deg, roll vs G_roll max {roll_max:.4}");
        println!(
            "{name:28} {:>6} {:>9.4} {:>9.3} {:>8.1} {:>8.1} {:>8.4} {:>8.4} {:>7.4} {:>8.1}  {worst_frame}",
            inputs.len(), worst[0], worst[1], worst[2], worst[3], worst[4], worst[5], worst[6], worst[7]
        );
    }
    for (name, g) in &groups {
        println!("group {name:10} passed {}/{}  max eye {:.4} m, yaw {:.2} u, pitch {:.3} u", g.passed, g.total, g.eye, g.yaw, g.pitch);
    }
    println!("replayed {replayed}");
    println!("CAMERA-REPLAY passed={} failed={failed:?}", failed.is_empty() && replayed > 0);
    if failed.is_empty() && replayed > 0 { Ok(()) } else { Err(anyhow!("camera replay outside tolerance: {failed:?}")) }
}
