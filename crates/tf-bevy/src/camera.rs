//! Native player camera in the testbed: tf_core::camera rigs (robot + vehicle profile by category),
//! the 1 s form crossfade, FOV, against the lab course geometry. Arrow keys stand in for the right
//! stick with the keyboard+mouse rule (no dead zone, linear); stick / mouse signs live-matched (CAM-3, 2026-12-02:
//! right turns the view right, up looks up);
//! R recenters. TF_LAB_CAMERA=1 keeps the old fixed-offset lab camera.
//!
//! The eye sweep and wall rays use the static-world sphere sweep (tf_core::sweep, CAM-2; APPROXIMATE until EMU
//! vectors). The ground-vehicle look-back (RearView: R / pad d-pad down, mask 0x6b51dc = 0x4000) overrides the
//! rig output (tf_core::camera::look_back). The carried-object lift goal A+0x4fc is always 0 natively (its only
//! writers 0x4e031d / 0x4e129e / 0x4e12aa belong to another class) [INFERRED], so carried_height stays 0.
//! LAB: speeds come from the frame-to-frame displacement. The yaw lead and the aircraft roll run in tf_core::camera (3.8). The climb sub-modes run natively (tf_core::camera::Climb) from the climb state's
//! attach / vault writes and the state-3 exit (falling edge of the climb phase).
use super::actor::Control;
use super::LabCamera;
use bevy::prelude::*;
use std::collections::BTreeMap;
use tf_core::camera::{self, Input, Rig};

/// Whether the native rig owns the camera: interactive play and the `camera` scenario; the other
/// autotests keep the fixed-offset lab camera their inputs were written for (TF_NATIVE_CAMERA=1
/// forces the rig, TF_LAB_CAMERA=1 the lab camera).
#[derive(Resource, Clone, Copy)]
pub struct Native(pub bool);

impl Native {
    pub fn choose(scenario: Option<&str>) -> Self {
        let env = |k: &str| std::env::var(k).is_ok_and(|v| v == "1");
        Self(!env("TF_LAB_CAMERA") && (env("TF_NATIVE_CAMERA") || scenario.is_none_or(|s| s == "camera" || s == "pad" || s == "keys" || s == "lock" || s == "loco" || s == "combo" || s == "cardrive" || s == "carturn" || s == "carbrake" || s == "carsteer" || s == "carhb" || s == "airheli" || s == "levelwall" || s == "dodgelive" || s == "firelive" || s == "fight" || s == "defend" || s == "energon" || s == "rehit" || s == "aifight" || s == "aiwave" || s == "aiyard" || s == "session")))
    }
}

#[derive(Resource, Default)]
pub struct CameraRig {
    pub robot: Option<Rig>,
    pub vehicle: Option<Rig>,
    /// GameCamera state every rig call shares (idle timer G+0x25c, r [0x718324], the render eye) and last tick's
    /// vehicle-form bit [0x718680] (camera.md 1.3; CAM-5 oracle).
    pub shared: camera::Shared,
    prev_form: Option<bool>,
    /// `G+0x288` blend toward `G+0x284` (1 robot, 0 vehicle) at 1/s.
    pub blend: f32,
    pub category: Option<u8>,
    last: Option<Vec3>,
    pub lab: BTreeMap<&'static str, u32>,
    pub disabled: bool,
    pub climb: camera::Climb,
    was_climbing: bool,
    pub climb_modes: std::collections::BTreeSet<u32>,
    /// Camera shake block G+0x98 (camera-shake.md), its RNG and the last applied (pitch, roll) units.
    pub shake: tf_core::camera_shake::CameraShake,
    shake_rng: tf_core::particles::Lcg,
    pub shake_out: (i32, i32),
    pub shake_peak: (i32, i32),
    /// Field-of-view zoom 0x463f40 (render FOV and the vehicle profile's near distance).
    pub zoom: tf_core::camera::Zoom,
    /// Last tick's vehicle base point and yaw (the vehicle camera's sub-frames step between them).
    pub prev_vehicle: Option<(Vec3, u16)>,
    /// Frames the ground-vehicle look-back owned the camera.
    pub look_back_frames: u32,
}

impl CameraRig {
    pub fn dump(&self) -> serde_json::Value {
        let rig = |r: &Option<Rig>| {
            r.as_ref().map(|r| serde_json::json!({"profile": r.profile.name, "yaw": r.yaw, "pitch": r.pitch, "height": r.height, "distance": r.distance, "desired": r.desired, "eye_distance": r.eye_distance, "r": r.r, "eye": r.eye.to_array(), "look": r.look.to_array()}))
        };
        serde_json::json!({"robot": rig(&self.robot), "vehicle": rig(&self.vehicle), "blend": self.blend, "category": self.category, "lab": self.lab, "disabled": self.disabled, "look_back_frames": self.look_back_frames,
            "climb": {"mode": self.climb.mode, "vault": self.climb.vault, "distance": self.climb.distance, "modes_seen": self.climb_modes},
            "shake": {"added": self.shake.added, "out": [self.shake_out.0, self.shake_out.1], "peak": [self.shake_peak.0, self.shake_peak.1], "roll_sign": self.shake.roll_sign}})
    }
}

struct Course(super::host::SharedWorld);

impl camera::World for Course {
    /// The static-world sphere sweep 0x635f80 (CAM-2): one-sided swept sphere, the centre's travel to first
    /// contact (may be 0 or slightly negative), static level only, resting surface mask 0xff7f. The z-mirrored
    /// level host swapped v1 / v2, so the native vertex-A slip vertex is index 2 there. Request mode 2 (bit 8
    /// clear). Native frame bit-exact [EMU, static-sweep-replay]; the mirrored lab frame can still break exact ties
    /// differently [LAB].
    fn sweep(&self, origin: Vec3, dir: Vec3, len: f32, radius: f32) -> Option<(f32, Vec3)> {
        let slip = if self.0.mirror_z { 2 } else { 1 };
        tf_core::sweep::static_world(&self.0, origin, dir, len, radius, 2, 0xff7f, slip).map(|(t, _, n)| (t, n))
    }
}

/// The static-world sphere sweep (lab frame) for other hosts, e.g. the AI air avoidance 0x42bd10.
pub fn course_sphere_sweep(origin: Vec3, dir: Vec3, len: f32, radius: f32) -> Option<(f32, Vec3)> {
    camera::World::sweep(&Course(course()), origin, dir, len, radius)
}

fn course() -> super::host::SharedWorld {
    if let Some(w) = super::level::lab_world() {
        return w;
    }
    static COURSE: std::sync::OnceLock<super::host::SharedWorld> = std::sync::OnceLock::new();
    // Level geometry only: the neutral lab target sphere is a lab prop, not world collision [LAB].
    COURSE.get_or_init(|| super::course::world().into()).clone()
}

fn units(dir: Vec3) -> u16 {
    ((dir.x.atan2(dir.z) * (65536.0 / std::f32::consts::TAU)).round() as i32) as u16
}

/// After `actor::place`: run the rig(s) and place the lab camera.
/// Camera shake 0x4ac420 after the rig, its collision and the aim ray (camera-shake.md 3): the
/// player's and the AI actors' requests, then pitch about the view's right axis and roll about its
/// forward axis on the rendered view only (native camera; the lab camera only advances the channels).
pub fn shake(
    time: Res<Time>,
    mut state: ResMut<Control>,
    mut rig: ResMut<CameraRig>,
    native: Res<Native>,
    mut cameras: Query<&mut Transform, With<LabCamera>>,
) {
    let requests = std::mem::take(&mut state.shake_requests);
    let player_at = state.position;
    let vehicle = state.car.is_some() || state.flight.is_some();
    let CameraRig { shake, shake_rng, .. } = &mut *rig;
    let mut rng = || shake_rng.next();
    for r in &requests {
        shake.request(r, player_at, vehicle, &mut rng);
    }
    let (pitch, roll) = shake.update(time.delta_secs().min(0.05));
    rig.shake_out = (pitch, roll);
    rig.shake_peak = (rig.shake_peak.0.max(pitch.abs()), rig.shake_peak.1.max(roll.abs()));
    state.unshaken_camera = None;
    if !native.0 || !state.enabled || state.ai {
        return;
    }
    let Ok(mut transform) = cameras.single_mut() else { return };
    // Aim rays read the view before the shake (CAM-8).
    state.unshaken_camera = Some(*transform);
    // Native positive pitch tips the view forward toward -up (nose down) and positive roll turns the right row toward
    // up: the render rows are (right, up, forward) in a left-handed frame, row 0 = screen right [EMU, CAM-5 air
    // render_matrix; camera-shake.md 6.2]. Bevy views along -Z with local X = screen right, so nose down is a negative
    // rotation about local X and the roll a positive one about local Z (the same screen-space rotations).
    let unit = std::f32::consts::TAU / 65536.0;
    transform.rotation = transform.rotation * Quat::from_rotation_x(-(pitch as f32) * unit) * Quat::from_rotation_z(roll as f32 * unit);
}

/// The vehicle camera at the car's frame rate (user decision 2026-11-28, car-live.md): the profile's
/// follow terms are per frame without dt (vehicle auto-follow, eye distance smoothing, pitch return, roll;
/// camera.md 3.3.7 / 3.7 / 3.3.9 / 3.8), so the camera runs the same CAR_FRAMES frames of dt / N per tick
/// as the car (AIR_FRAMES in air form), with the vehicle's base point and yaw stepped from last tick's to
/// this tick's.
/// `lift` / `flag`: the manager's call arguments (1.8 and 1 when the vehicle rig runs alone; camera.md 1.3 in the
/// blend). Each sub-frame measures its eye displacement against the rig's own last eye (the profile's matrix row 3;
/// in the blend the first sub-frame's reference is last tick's blended eye) [LAB: sub-frames].
#[allow(clippy::too_many_arguments)]
fn vehicle_frames(veh: &mut Rig, rig: &mut CameraRig, input: &Input, raw: Vec3, dt: f32, world: &Course, lift: f32, flag: bool, roll_write: Option<f32>) {
    let n = if input.air { super::actor::air_frames() } else { super::actor::car_frames() };
    let (p0, y0) = rig.prev_vehicle.unwrap_or((raw, input.vehicle_yaw));
    let dy = i32::from(input.vehicle_yaw.wrapping_sub(y0) as i16);
    let sub = dt / n as f32;
    // The vehicle yaw G+0x274 (0x45dee0) reaches the rig one frame late while the base point is current
    // [INFERRED from live, air-live.md: the heli camera lags 1.75 frames in a 119 deg/s turn = the follow
    // model's 0.75 + 1 frame, with no position lag at 72 m/s], so frame k follows the yaw of frame k - 1.
    for k in 1..=n {
        let f = k as f32 / n as f32;
        let base = p0.lerp(raw, f);
        let fy = (k - 1) as f32 / n as f32;
        let yaw = (i32::from(y0) + (dy as f32 * fy).round() as i32) as u16;
        let position = rig.climb.target(base, sub);
        // Roll target G+0x298: the aircraft update's write (each frame in the air), then the manager's decay before the
        // rig reads it (camera::roll_target_decay) [EMU].
        if let Some(w) = roll_write {
            veh.roll_target = w;
        }
        veh.roll_target = tf_core::camera::roll_target_decay(veh.roll_target, sub);
        rig.shared.call(veh, &Input { vehicle: flag, lift, position, vehicle_yaw: yaw, dt: sub, ..*input }, world);
    }
}

pub fn follow(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    mut state: ResMut<Control>,
    mut rig: ResMut<CameraRig>,
    native: Res<Native>,
    pad: Option<Res<super::pad::Pad>>,
    lock: Option<Res<super::lock::Lock>>,
    (combat, npc, ai, host): (Res<super::combat::Combat>, Res<super::npc::Npc>, Res<super::actors::AiActors>, Res<super::host::Host>),
    windows: Query<&Window>,
    mut cameras: Query<(&mut Transform, &mut Projection), With<LabCamera>>,
) {
    rig.disabled = !native.0;
    // GameCamera climb writes from this frame's actor tick (attach -> mode 1, vault bit) and the
    // state-3 exit.
    let events = std::mem::take(&mut state.camera_climb);
    state.air_camera_pitch = None;
    state.robot_camera_pitch = None;
    if rig.disabled || !state.enabled || state.ai {
        return;
    }
    let climbing = state.phase == "climb";
    if events & 1 != 0 {
        rig.climb.attach();
    }
    if events & 2 != 0 {
        rig.climb.vault_start();
    }
    if events & 4 != 0 {
        rig.climb.offwall_land();
    }
    if rig.was_climbing && !climbing {
        rig.climb.exit();
    }
    rig.was_climbing = climbing;
    let Ok((mut transform, mut projection)) = cameras.single_mut() else { return };
    let dt = time.delta_secs().min(0.05);
    let category = state.victim.as_ref().map_or(0, |v| v.category);
    let vehicle = state.car.is_some() || state.flight.is_some() || matches!(state.phase.as_str(), "vehicle" | "vehicle_land");
    // The actor faces (sin h, 0, cos h) = -(sin psi, cos psi): native heading psi = h + 0x8000.
    let heading = state.heading_units.wrapping_add(0x8000);
    if rig.category != Some(category) || rig.robot.is_none() {
        let (r, v) = camera::profiles(category, super::level::level_qatar());
        let (mut robot, mut veh) = (Rig::new(r, heading), Rig::new(v, heading));
        // The selection presets the vehicle profile's recenter; Scorponok's one profile is both (CAM-5 more) [EMU].
        veh.vehicle_preset();
        if r.name == v.name {
            robot.vehicle_preset();
        }
        rig.robot = Some(robot);
        rig.vehicle = Some(veh);
        rig.blend = if vehicle { 0.0 } else { 1.0 };
        rig.shared = camera::Shared::default();
        rig.prev_form = None;
        rig.category = Some(category);
        rig.last = None;
    }
    // Form blend: 1.0 per second toward 1 (robot) / 0 (vehicle).
    let goal = if vehicle { 0.0 } else { 1.0 };
    rig.blend = if rig.blend < goal { (rig.blend + dt).min(goal) } else { (rig.blend - dt).max(goal) };
    let w = camera::blend_weight(rig.blend);
    let speed = rig.last.map_or(0.0, |l| if dt > 0.0 { (state.position - l).with_y(0.0).length() / dt } else { 0.0 });
    // The robot follow's speed fraction reads |velocity| in 3-D: climbing straight up counts as moving [EMU, CAM-5 more
    // climb_wall]. LAB: from the displacement.
    let body_speed = rig.last.map_or(0.0, |l| if dt > 0.0 { (state.position - l).length() / dt } else { 0.0 });
    rig.last = Some(state.position);
    let axis = |p: KeyCode, n: KeyCode| keys.pressed(p) as u8 as f32 - keys.pressed(n) as u8 as f32;
    let vehicle_dir = state.car_rotation.map_or(Quat::from_rotation_y(state.heading) * Vec3::Z, |q| q * Vec3::Z);
    // A gamepad's right stick uses the pad rule (dead zone 0.2, cubic); the arrows the keyboard+mouse
    // rule. Stick right turns the view right (yaw down in this z-mirrored frame; natively the rig yaw +0x5c rises)
    // [Observed live CAM-3: mouse right -> RX + -> view right; mouse up -> RY + -> pitch up].
    // RearView (control mask 0x6b51dc, default pad 0x4000 = d-pad down; keyboard R) held.
    let rear_view = keys.pressed(KeyCode::KeyR) || pad.as_deref().is_some_and(|p| p.present && p.held & super::pad::bit::LDOWN != 0);
    let pad = pad.as_deref().filter(|p| p.present && p.right != Vec2::ZERO);
    let (stick, mouse) = match pad {
        Some(p) => ([-p.right.x, p.right.y], p.kbm),
        None => ([axis(KeyCode::ArrowLeft, KeyCode::ArrowRight), axis(KeyCode::ArrowUp, KeyCode::ArrowDown)], true),
    };
    let r3 = pad.is_some_and(|p| p.press & super::pad::bit::R3 != 0);
    let input = Input {
        dt,
        stick,
        mouse,
        sensitivity: 1.0,
        invert: false,
        recenter: (keys.just_pressed(KeyCode::KeyR) && !vehicle) || r3,
        // Base point 0x445460: A+0x920, the body centre, on foot (live 2026-10-19); in a ground vehicle the
        // body position (row 3 of the rigid body; camera.md 3.1, T.y = body y); in air form the air position P
        // (live heli, air-live.md: not the tilting hull row 3, not the drawn root with VehicleOffset).
        position: if let (Some(body), Some((spec, air))) = (state.air_body.filter(|_| state.flight.is_some()), state.flight.as_ref()) {
            // Air form: T = (P.x, hull row 3 y, P.z) (CAM-5 air scenarios) [EMU].
            let row3 = super::driving::mirror(tf_core::flight::hull_row3(air, spec.jet, rig.vehicle.as_ref().map_or(0.0, |v| v.pitch)));
            Vec3::new(body.x, row3.y, body.z)
        } else if vehicle {
            state.car.as_ref().map_or(state.position, |sim| super::driving::mirror(Vec3::new(sim.car.root[12], sim.car.root[13], sim.car.root[14])))
        } else {
            state.body_centre()
        },
        lift: 0.0,
        heading,
        heading_target: state.target_heading_units.wrapping_add(0x8000),
        vehicle_yaw: units(vehicle_dir).wrapping_add(0x8000),
        vehicle: false,
        air: state.flight.is_some(),
        vehicle_speed: speed,
        body_speed,
        run_speed: state.run,
        holding: false,
        carried_height: 0.0,
        dead: state.phase == "death",
        transforming: matches!(state.phase.as_str(), "to_vehicle" | "to_robot"),
        no_follow: false,
        recenter_to: None,
        climb_distance: rig.climb.distance,
        climb_pitch: rig.climb.pitch_rule(),
        // Filled per call by Shared::call.
        idle_timer: 0.0,
        // Air form: L and the wall rays from the hull's row 3 (the heli's pivot lifts it at speed: VEH-8) [EMU].
        look_base: state.flight.as_ref().filter(|_| state.air_body.is_some()).map(|(spec, air)| {
            super::driving::mirror(tf_core::flight::hull_row3(air, spec.jet, rig.vehicle.as_ref().map_or(0.0, |v| v.pitch)))
        }),
        // Lock turn target: the locked body (lab ids: 1 neutral target, 2 NPC, 10+ AI actors).
        lock: lock.as_deref().and_then(|l| l.camera_target()).and_then(|(entity, ramp)| {
            let pos = match entity {
                1 => Some(combat.target.center),
                2 => Some(npc.centre()),
                e if e >= super::host::TARGET_BASE => host.body(e).map(|t| t.position),
                e => ai.actors.get((e as usize).wrapping_sub(10)).map(|a| a.control.mover.map_or(a.control.position, |m| m.position)),
            };
            pos.map(|p| (p, ramp))
        }),
    };
    let world = Course(course());
    let (mut robot, mut veh) = (rig.robot.take().expect("robot rig"), rig.vehicle.take().expect("vehicle rig"));
    // Field-of-view zoom 0x463f40: target by form (vehicle mode A+0x628 bit 18; air vehicle; boost = the ground
    // nitro's on flag vehicle+0x7e1 bit 1, or for an air form its +0xa8d bit 6 through the slot record = the air
    // object's A+0xa2d bit 6, the boost pass's boosting bit [Observed, CAM-7]), then the vehicle profile's near
    // distance follows it.
    let targets = windows.single().map_or(camera::zoom_targets(16.0, 9.0, true), |w| {
        camera::zoom_targets(w.width(), w.height(), w.width() / w.height() > 4.0 / 3.0 + 1e-3)
    });
    let vehicle_mode = matches!(state.phase.as_str(), "vehicle" | "to_vehicle" | "vehicle_land") || state.flight.is_some();
    let zoom_target = if !vehicle_mode {
        targets[0]
    } else if state.car.as_ref().is_some_and(|c| c.nitro.sound_on) || state.flight.as_ref().is_some_and(|(_, a)| a.boosting) {
        targets[3]
    } else if state.flight.is_some() {
        targets[2]
    } else {
        targets[1]
    };
    rig.zoom.step(targets[0], zoom_target, dt);
    veh.profile.distance_back = rig.zoom.near_distance(&veh.profile, targets[0]);
    // Roll target G+0x298 (camera.md 3.8): the player aircraft's bank A+0x28c x 0.5, x 0.75 for the jet model (+0xa2d bit
    // 0x20, 0x46a3be) [EMU, CAM-5 air scenarios], written in the air only (vehicle_frames, then the manager's decay); a
    // ground vehicle leaves it decaying; robot form clears it (0x40fa61). The robot rig never rolls [LAB: natively
    // G+0x2a0 is shared by both rigs].
    let roll_write = state.flight.as_ref().map(|(spec, a)| a.bank * if spec.jet { 0.75 } else { 0.5 });
    if !vehicle {
        veh.roll_target = 0.0;
    }
    robot.roll_target = 0.0;
    let pose = |r: &Rig| (r.eye, r.rotation());
    // Each rig call runs the target smoother on its base point; transforms run the vehicle rig first.
    let raw = input.position;
    // Manager 0x4b8350 (camera.md 1.3): the idle timer drops at the frame head; in the blend the vehicle flag is "in
    // vehicle form now or last frame", the vehicle rig's lift 1.8 + ([0x718720] - 1.8) w toward a vehicle target
    // ([0x718720] has no writer in the image: 0 [Observed absence]) or 1.8 / 0 by last frame's form toward a robot target, the robot
    // rig's 1.8 toward a vehicle target else 0 [EMU: CAM-5 oracle blend scenarios].
    rig.shared.frame(dt);
    let last_form = rig.prev_form.unwrap_or(vehicle);
    rig.prev_form = Some(vehicle);
    let (eye, rotation) = if w >= 1.0 {
        let (h, ht, on_wall) = (input.heading, input.heading_target, state.wall.on_wall);
        rig.climb.manage(&mut robot, h, ht, on_wall);
        let i = Input { position: rig.climb.target(raw, dt), climb_distance: rig.climb.distance, climb_pitch: rig.climb.pitch_rule(), ..input };
        rig.shared.call(&mut robot, &i, &world);
        pose(&robot)
    } else if w <= 0.0 {
        vehicle_frames(&mut veh, &mut rig, &input, raw, dt, &world, 1.8, true, roll_write);
        pose(&veh)
    } else {
        let flag = vehicle || last_form;
        let veh_lift = if vehicle { 1.8 + (0.0 - 1.8) * w } else if last_form { 1.8 } else { 0.0 };
        vehicle_frames(&mut veh, &mut rig, &input, raw, dt, &world, veh_lift, flag, roll_write);
        let position = rig.climb.target(raw, dt);
        rig.shared.call(&mut robot, &Input { position, vehicle: flag, lift: if vehicle { 1.8 } else { 0.0 }, ..input }, &world);
        let (a, b) = (pose(&veh), pose(&robot));
        let eye = a.0.lerp(b.0, w);
        // The manager writes the blended matrix into the vehicle profile only [Observed 0x4b87d5-0x4b88df].
        veh.receive_blend(eye);
        (eye, a.1.slerp(b.1, w))
    };
    rig.prev_vehicle = Some((raw, input.vehicle_yaw));
    let mode = rig.climb.mode;
    rig.climb_modes.insert(mode);
    // The aim update 0x447380 reads the active profile's pitch while the player holds an object.
    state.robot_camera_pitch = Some(robot.pitch);
    rig.robot = Some(robot);
    // The flight model reads the active air profile's pitch next tick (vehicle-physics.md 8.2).
    if state.flight.is_some() {
        state.air_camera_pitch = Some(veh.pitch);
    }
    rig.vehicle = Some(veh);
    // Ground-vehicle look-back 0x4b8ae7 [Observed]: vehicle form (A+0x628 bit 18), on the ground (0x42ae10 == 0),
    // RearView held ([0x770620]+0x70 & [0x6b51dc] = 0x4000). The G+0x2ac 0x200 flag it sets and the [0x7222c4]
    // trigger have no lab reader [LAB].
    let (eye, rotation) = match state.car.as_ref() {
        Some(sim) if rear_view && state.flight.is_none() && state.phase == "vehicle" => {
            let row = |i: usize| super::driving::mirror(Vec3::new(sim.car.root[4 * i], sim.car.root[4 * i + 1], sim.car.root[4 * i + 2]));
            let (eye, at) = camera::look_back(raw, row(1), row(2), camera::vehicle_slot(state.car_type), super::actors::course_ray_distance);
            rig.look_back_frames += 1;
            (eye, Transform::from_translation(eye).looking_at(at, Vec3::Y).rotation)
        }
        _ => (eye, rotation),
    };
    // The look-back rewrites the render camera only: the rigs' +0xdc references stay their own profile rows
    // (Rig::eye) [Observed 0x4b1623-0x4b167d; EMU, CAM-5 more look-back: +0xdc 0 parked / 0.25 at 15 m/s while held].
    let scale = state.scale_factor();
    transform.translation = eye * scale;
    transform.rotation = rotation;
    if let Projection::Perspective(p) = projection.as_mut() {
        // The render FOV is the zoom (live: render camera +0x40 = [0x6fb500]).
        p.fov = rig.zoom.value;
        p.near = 0.3 * scale;
        p.far = 6000.0 * scale;
    }
}
