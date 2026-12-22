//! Vehicle-form particle effects (research vehicle-effects.md): ground cars (exhaust smoke below
//! 15 mph, nitro Carboost1, tyre smoke / dust by surface, launch burnout, airborne wheel puffs) and air
//! forms (keyed exhaust / haze locators, ground dust, the player's boost afterburner). Positions are
//! computed in native space from the simulation and handed to the particle host in lab space.
use super::actor::{Control, Fx};
use bevy::prelude::*;
use tf_core::shield::{Frame, rot_x};

/// Ground exhaust points by vehicle type (setup switch 0x442b29 -> adder 0x41db30, at most 2).
fn exhaust_points(name: &str) -> &'static [[f32; 3]] {
    let n = name.to_ascii_lowercase();
    if n.contains("bumblebee07") {
        &[[-0.5, -0.55, -2.5], [0.5, -0.55, -2.5]]
    } else if n.contains("bumblebee") {
        &[[-0.4, -0.6, -2.4], [0.4, -0.6, -2.4]]
    } else if n.contains("barricade") {
        &[[-0.1, -0.7, -2.5], [0.1, -0.7, -2.5]]
    } else if n.contains("g1optimus") || n.contains("optimusprime01") {
        &[[-1.2, 3.0, 1.0], [1.2, 3.0, 1.0]]
    } else if n.contains("optimus") {
        &[[-1.1, 2.8, 1.15], [1.1, 2.8, 1.15]]
    } else if n.contains("jazz") {
        &[[-0.6, -0.6, -1.75], [0.6, -0.6, -1.75]]
    } else if n.contains("ironhide") {
        &[[-0.7, 1.5, -1.0], [0.7, 1.5, -1.0]]
    } else if n.contains("bonecrusher") {
        &[[-1.15, 0.35, 1.3], [1.15, 0.35, 1.3]]
    } else if n.contains("brawl") || n.contains("dronedefault") {
        &[[-0.4, -0.75, -2.5], [0.4, -0.75, -2.5]]
    } else if n.contains("droneforklift") {
        &[[-0.9, -0.75, 0.1], [0.9, -0.75, 0.1]]
    } else if n.contains("dronecement") {
        &[[1.0, 1.0, 1.1]]
    } else if n.contains("dronearmoured") {
        &[[-1.0, -1.5, -4.5], [1.0, -1.5, -4.5]]
    } else if n.contains("dronepickup") {
        &[[-0.6, -1.1, -3.8], [0.6, -1.1, -3.8]]
    } else if n.contains("dronetowtruck") {
        &[[-0.7, -1.25, -4.2], [0.7, -1.25, -4.2]]
    } else {
        &[]
    }
}

/// Air locators by type (builder records A+0x370, all keyed): (particle, local xyz).
fn air_locators(name: &str) -> &'static [(&'static str, [f32; 3])] {
    let n = name.to_ascii_lowercase();
    if n.contains("starscream") {
        &[
            ("jetexhaust1", [-0.9, -0.1, -5.9]),
            ("jetexhaust1", [0.9, -0.1, -5.9]),
            ("HeliHaze", [-1.0, -0.1, -5.9]),
            ("HeliHaze", [1.0, -0.1, -5.9]),
            ("HeliHaze", [-1.0, 0.85, 3.6]),
            ("HeliHaze", [1.0, 0.85, 3.6]),
        ]
    } else if n.contains("megatron") {
        &[
            ("jetexhaust1", [-0.4, 0.5, -4.0]),
            ("jetexhaust1", [0.4, 0.5, -4.0]),
            ("HeliHaze", [-0.5, 0.5, -4.0]),
            ("HeliHaze", [0.5, 0.5, -4.0]),
        ]
    } else if n.contains("blackout") {
        &[("HeliExhaust", [-1.5, 1.25, -0.5]), ("HeliExhaust", [1.5, 1.5, -0.5])]
    } else if n.contains("dronemig") {
        &[("jetexhaust1", [-0.3, -0.4, -3.0]), ("jetexhaust1", [0.3, -0.4, -3.0])]
    } else {
        &[]
    }
}

/// Air damage smoke point A+0x120 by type (setup 0x43f550 + per-type tail; A+0x80 identity for these):
/// (0, -1, 2) for Starscream (38), Megatron (40 / 52), DroneMig (42); (0, -2, 2) otherwise (Blackout 33).
fn air_smoke_point(name: &str) -> [f32; 3] {
    let n = name.to_ascii_lowercase();
    if n.contains("starscream") || n.contains("megatron") || n.contains("dronemig") {
        [0.0, -1.0, 2.0]
    } else {
        [0.0, -2.0, 2.0]
    }
}

fn lab(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, -p.z)
}

fn apply(f: &Frame, p: [f32; 3]) -> Vec3 {
    f.rows[0] * p[0] + f.rows[1] * p[1] + f.rows[2] * p[2] + f.t
}

/// RotX(-0x4000) . Body (0x652de0 then 0x4011c0), translation zeroed: the type's +Y to the tail.
fn tail_frame(body: &Frame) -> [Vec3; 3] {
    let mut f = Frame { t: Vec3::ZERO, ..*body };
    rot_x(&mut f, 0xc000);
    f.rows
}

#[derive(Resource, Default)]
pub struct VehicleFxStats {
    pub exhaust_frames: u32,
    pub nitro_frames: u32,
    pub tyre_frames: u32,
    pub air_frames: u32,
    pub afterburner_frames: u32,
    /// Air damage smoke / fire frames (0x4423b0).
    pub air_smoke_frames: u32,
    pub air_fire_frames: u32,
    /// Ground vehicle death burn (0x444820): burns started, burning frames, blasts, final explosions, and
    /// the steps not hosted (the wreck removal 0x444690).
    pub burns: u32,
    pub burn_frames: u32,
    pub burn_blasts: u32,
    pub burn_explosions: u32,
    pub burn_unhosted: u32,
    /// Mode-2 switches by trigger B (team-1 explosion on a burning car under 5 s) and mode-2 instant explosions.
    pub burn_mode2: u32,
    pub burn_instant: u32,
    /// Stage-2 car hops (0x4313f9).
    pub burn_hops: u32,
    /// Frames the visibility test 0x50d0f0 failed for the vehicle form (effects skipped).
    pub offscreen_frames: u32,
}

/// Vehicle death blast sound 0x431490: by DDRIVETYPE (table 0x4314e0), SFX_EXPLOSION_VEHICLE_LARGE (7)
/// for Optimus (29, 51), Bonecrusher (37), Ironhide (39), Brawl (41); SFX_EXPLOSION_VEHICLE_MED (6) for
/// BumbleBee (26, 27), Barricade (28), Jazz (36) [drone types not mapped: 6, the out-of-range default].
fn blast_sound(name: &str) -> u8 {
    let n = name.to_ascii_lowercase();
    if ["optimus", "bonecrusher", "ironhide", "brawl"].iter().any(|k| n.contains(k)) { 7 } else { 6 }
}

pub fn update(
    time: Res<Time>,
    mut control: ResMut<Control>,
    mut stats: ResMut<VehicleFxStats>,
    cameras: Query<(&Transform, &Projection), With<super::LabCamera>>,
) {
    if !control.enabled {
        return;
    }
    let dt = time.delta_secs();
    let scale = control.scale_factor().max(1e-6);
    let camera = cameras.single().ok().map(|(t, _)| t.translation / scale);
    // The render camera for the visibility test 0x50d0f0 (lab frame, unscaled like `lab()`); a
    // non-perspective camera has no view volume and every test passes.
    let view = cameras.single().ok().and_then(|(t, p)| match p {
        Projection::Perspective(p) => Some(tf_core::visibility::View::perspective(
            t.translation / scale, t.forward().as_vec3(), t.right().as_vec3(), t.up().as_vec3(), p.fov, p.aspect_ratio)),
        _ => None,
    });
    let visible = |p: Vec3, r: f32, (near, far): (f32, f32)| view.as_ref().is_none_or(|v| tf_core::visibility::on_screen(v, p, r, near, far));
    let name = control.character_name.clone();
    let key_base = (control.actor_index as u64) << 16;
    let mut out: Vec<Fx> = Vec::new();
    let mut burnout = control.burnout_timer;
    let car_body = control.car.as_ref().map(|sim| {
        let r = sim.car.root;
        Frame { rows: [Vec3::new(r[0], r[1], r[2]), Vec3::new(r[4], r[5], r[6]), Vec3::new(r[8], r[9], r[10])], t: Vec3::new(r[12], r[13], r[14]) }
    });
    if let Some(sim) = control.car.as_ref() {
        let car = &sim.car;
        let r = car.root;
        let body = Frame { rows: [Vec3::new(r[0], r[1], r[2]), Vec3::new(r[4], r[5], r[6]), Vec3::new(r[8], r[9], r[10])], t: Vec3::new(r[12], r[13], r[14]) };
        // Gate 0x431520: on screen (0x50d0f0 with radius vehicle+0x5a0 = |half extents|, near -5, far 250)
        // and the camera within 200 m.
        let on = visible(lab(body.t), tf_core::visibility::ground_radius(car.half_extents), tf_core::visibility::GROUND_NEAR_FAR);
        stats.offscreen_frames += u32::from(!on);
        let near = on && camera.is_none_or(|c| (c - lab(body.t)).length_squared() < 40000.0);
        if near {
            let points = exhaust_points(&name);
            let tail = tail_frame(&body);
            // Exhaust 0x42e5d0: vf <= 6.70417 (15 mph); rate = trunc(30 (1 - clamp01((vf - 4.46944) 0.447483))).
            let vf = car.forward_speed;
            if vf <= 6.70417 {
                let t = ((vf - 4.46944) * 0.447483).clamp(0.0, 1.0);
                let rate = (30.0 * (1.0 - t)).trunc();
                if rate > 0.0 {
                    for p in points {
                        let mut fx = Fx::rate("CarExhaust1", lab(apply(&body, *p)), rate);
                        fx.frame = Some(tail);
                        out.push(fx);
                    }
                    stats.exhaust_frames += 1;
                }
            }
            // Nitro 0x4309e0: 0 < used < 5, no cooldown, boosting or the start timer; keyed per pipe.
            let n = &sim.nitro;
            if n.used > 0.0 && n.used < 5.0 && n.cooldown <= 0.0 && (n.sound_on || n.start > 0.0) {
                for (k, p) in points.iter().enumerate() {
                    out.push(Fx::keyed("Carboost1", lab(apply(&body, *p)), tail, key_base | 0x100 | k as u64));
                }
                stats.nitro_frames += 1;
            }
            // Wheel points: tyre bottom = wheel centre - radius x contact normal; rear = local z < 0.
            let wheels: Vec<(Vec3, bool, u32)> = car
                .wheels
                .iter()
                .map(|w| {
                    let c = Vec3::new(w.matrix[12], w.matrix[13], w.matrix[14]);
                    let nrm = Vec3::from_array(w.contact_normal);
                    (c - nrm * w.setup.radius, w.setup.anchor[2] < 0.0, w.material)
                })
                .collect();
            // Surface effects 0x42e840: 0.5 <= |v| <= 200 and airborne < 0.4.
            if car.speed >= 0.5 && car.speed <= 200.0 && car.airborne < 0.4 {
                let p = car.skid_peak;
                let mut sand: Option<Vec3> = None;
                let rot = [body.rows[0], body.rows[1], body.rows[2]];
                for &(bottom, rear, class) in &wheels {
                    match class {
                        1 if p >= 0.001 => {
                            let mut fx = Fx::rate("CarTyre1", lab(bottom), 30.0);
                            fx.frame = Some(rot);
                            out.push(fx);
                            stats.tyre_frames += 1;
                        }
                        2 if p >= 0.001 => out.push(Fx::rate("dustgrass", lab(bottom), 60.0)),
                        4 if p >= 0.001 => out.push(Fx::rate("dustmud", lab(bottom), 60.0)),
                        3 if rear => sand = Some(sand.map_or(bottom, |a| (a + bottom) * 0.5)),
                        _ => {}
                    }
                }
                if let Some(mut a) = sand {
                    a.y += 1.0;
                    let mut fx = Fx::rate("dustsand", lab(a), 60.0);
                    fx.frame = Some(rot);
                    out.push(fx);
                }
            }
            // Launch burnout 0x42e780 (1/256 s timer).
            if car.airborne > 0.5 {
                burnout = 0;
            } else {
                if car.launch > 0.9 {
                    burnout = 256;
                }
                if burnout > 0 {
                    burnout -= (dt * 256.0).trunc() as i16;
                    for &(bottom, rear, _) in &wheels {
                        if rear {
                            out.push(Fx::rate("CarTyre1", lab(bottom), 30.0));
                        }
                    }
                }
            }
            // Airborne wheel puffs 0x42e710: airborne >= 0.2 and up.y > 0.1.
            if car.airborne >= 0.2 && body.rows[1].y > 0.1 {
                for &(bottom, _, _) in &wheels {
                    out.push(Fx::rate("CarExhaust1", lab(bottom), 60.0));
                }
            }
        }
    } else if let Some((_, air)) = control.flight.as_ref() {
        // Air forms 0x442670: on screen (0x50d0f0, radius A+0x980, near -5, far 1000) and the camera within 250 m.
        let fwd = air.forward.normalize_or(Vec3::Z);
        let right = air.right.normalize_or(Vec3::X);
        let up = fwd.cross(right).normalize_or(Vec3::Y);
        let up = if up.y < 0.0 { -up } else { up };
        let body = Frame { rows: [right, up, fwd], t: air.position };
        let on = visible(lab(body.t), tf_core::visibility::AIR_RADIUS, tf_core::visibility::AIR_NEAR_FAR);
        stats.offscreen_frames += u32::from(!on);
        let near = on && camera.is_none_or(|c| (c - lab(body.t)).length_squared() < 62500.0);
        if near {
            let tail = tail_frame(&body);
            for (k, (ty, p)) in air_locators(&name).iter().enumerate() {
                out.push(Fx::keyed(ty, lab(apply(&body, *p)), tail, key_base | 0x200 | k as u64));
            }
            // Ground dust 0x42dc10: the probed ground point + 0.5 m at 60 / s (type CutOff 125 m).
            let dust = Vec3::new(air.position.x, air.ground_y + 0.5, air.position.z);
            if camera.is_none_or(|c| (c - lab(dust)).length() < 125.0) {
                out.push(Fx::rate("Helicopter", lab(dust), 60.0));
            }
            // Player afterburner 0x42d0c0 on locators 0 and 1.
            if !control.ai && air.fuel_used > 0.0 && air.fuel_used < 5.0 && air.cooldown <= 0.0 && (air.boosting || air.start_timer > 0.0) {
                for (k, (_, p)) in air_locators(&name).iter().take(2).enumerate() {
                    out.push(Fx::keyed("Afterburner", lab(apply(&body, *p)), tail, key_base | 0x300 | k as u64));
                }
                stats.afterburner_frames += 1;
            }
            stats.air_frames += 1;
        }
        // Damage smoke / fire 0x4423b0 (flight update, on screen only (A+0xa2c bit 3), no distance gate): the
        // flight sub-object's health and max are the actor's, copied in at the transform (0x469b94 / the
        // reverse at 0x469bb0). h < 0.75 max -> AircraftSmoke 60/s; h < 0.3 max -> AircraftFire 120/s at
        // A+0x120 in the body frame.
        if let Some((h, max)) = control.victim.as_ref().filter(|_| on).map(|v| (v.health, v.max_health)) {
            if h < 0.75 * max {
                let at = lab(apply(&body, air_smoke_point(&name)));
                let rows = [body.rows[0], body.rows[1], body.rows[2]];
                let mut fx = Fx::rate("AircraftSmoke", at, 60.0);
                fx.frame = Some(rows);
                out.push(fx);
                stats.air_smoke_frames += 1;
                if h < 0.3 * max {
                    let mut fx = Fx::rate("AircraftFire", at, 120.0);
                    fx.frame = Some(rows);
                    out.push(fx);
                    stats.air_fire_frames += 1;
                }
            }
        }
    }
    control.burnout_timer = burnout;
    // Death burn 0x444820 (the vehicle update, not gated by the camera). Mode 1 starts at health <= 0, or for a
    // player-driven car at 0 < health <= 1.0: 6.0 s, stage 1. Mode 2 (VEH-15 V15.1) [Observed]: trigger B in the
    // burning branch (0x4449c4): H+0xa9 bit 0x2 (a team-1 area request this step) without the held bit and the
    // timer < 5.0 -> mode 2, and that tick's effects still run; the next update's mode-2 branch (0x4448cf, health
    // <= 0) fires EFX_GENERIC_CAR at the body and a one-shot CarTyres with no CarBlast1 / hop / smoke, timer 0.01,
    // removed the update after. Trigger A (thrown car, 0x45fdb9) has no lab thrower.
    let team1_hit = std::mem::take(&mut control.car_team1_hit);
    if let Some(body) = car_body {
        let health = control.victim.as_ref().map(|v| v.health);
        if control.car_burn.is_none() && !control.car_burn_done {
            if let Some(h) = health {
                if h <= 0.0 || (!control.ai && h > 0.0 && h <= 1.0) {
                    control.car_burn = Some((6.0, 1));
                    stats.burns += 1;
                }
            }
        }
        if let Some((mut t, mut stage)) = control.car_burn {
            t -= dt;
            if t <= 0.0 {
                // Owner callback + 0x444690(0, 0) (V15.2): the vehicle is switched off, no wreck model. The vehicle
                // update stops here (the burning gate); the body leaving the collision world is not hosted.
                control.car_burn = None;
                control.car_burn_done = true;
                stats.burn_unhosted += 1;
            } else if control.car_burn_mode2 {
                // Mode-2 branch 0x4448cf: needs health <= 0 (a player car at 0 < health <= 1 just waits out its timer
                // with no effects). Team = H+0xa8 bits 2-3 [field INFERRED]; 0x4fac30 joint removal not hosted.
                if health.is_some_and(|h| h <= 0.0) {
                    let at = lab(body.t);
                    control.explosion_requests.push(("EFX_GENERIC_CAR".into(), at));
                    control.par_requests.push(("CarTyres".into(), at));
                    stats.burn_instant += 1;
                    control.car_instant_explosions += 1;
                    t = 0.01;
                }
                control.car_burn = Some((t, stage));
            } else {
                if team1_hit && t < 5.0 {
                    control.car_burn_mode2 = true;
                    stats.burn_mode2 += 1;
                }
                let at = lab(body.t);
                let rows = body.rows;
                let mut fx = Fx::rate("CarSmoke1", at, 30.0);
                fx.frame = Some(rows);
                out.push(fx);
                if t < 4.0 {
                    for (ty, rate) in [("CarFire1", 60.0), ("CarFire1a", 30.0), ("CarFire1b", 30.0)] {
                        let mut fx = Fx::rate(ty, at, rate);
                        fx.frame = Some(rows);
                        out.push(fx);
                    }
                    // SFX_ONFIRE every frame (0x420c10, volume 1.0); 0x4a6ab0 burn call OPEN.
                    control.sfx_index_requests.push((0x61, at, 1.0));
                }
                if t < 2.0 && stage == 1 {
                    // 0x431310: one-shot CarBlast1 + the area pass 0x507460 (mask 9) on props; the blast
                    // sound by type at volume 0.5.
                    out.push(Fx::burst("CarBlast1", at));
                    control.sfx_index_requests.push((blast_sound(&name), at, 0.5));
                    // Request (ctor 0x4f2d20 defaults, 0x431310): +0x20 force 10000, +0x24 radius 3.0,
                    // +0x28 physics scale 1.0, no impact type (no damage), the car body excluded
                    // [field roles INFERRED from the ctor and the explosion record layout].
                    control.blasts.push(super::shooting::Blast { probe: at, radius: 3.0, force: 10000.0, physics_scale: 1.0 });
                    // The blast also wakes the car and hops it (0x4313f9..0x431481, VEH-15) [Observed]: v += (2(U - 1/2),
                    // 5U + 10, 2(U - 1/2)), angular velocity += 5(U - 1/2) per axis, U = the global LCG 0x618540 [its
                    // runtime seed is LAB: a fixed seed here].
                    let mut rng = control.burn_rng.take().unwrap_or_default();
                    if let Some(sim) = control.car.as_mut() {
                        let b = &mut sim.car.body;
                        b.velocity[0] += 2.0 * (rng.unit() - 0.5);
                        b.velocity[1] += 5.0 * rng.unit() + 10.0;
                        b.velocity[2] += 2.0 * (rng.unit() - 0.5);
                        for k in 0..3 {
                            b.angular_velocity[k] += 5.0 * (rng.unit() - 0.5);
                        }
                        stats.burn_hops += 1;
                    }
                    control.burn_rng = Some(rng);
                    stats.burn_blasts += 1;
                    control.car_burn_blasts += 1;
                    stage = 2;
                }
                if t < 1.35 && stage == 2 {
                    // Explosion record 0x2a EFX_GENERIC_CAR at the body and a one-shot CarTyres.
                    control.explosion_requests.push(("EFX_GENERIC_CAR".into(), at));
                    control.par_requests.push(("CarTyres".into(), at));
                    stats.burn_explosions += 1;
                    t = 0.01;
                    stage = 3;
                }
                control.car_burn = Some((t, stage));
                stats.burn_frames += 1;
            }
        }
    }
    control.particle_starts.extend(out);
}
