//! Player target lock in the testbed (research/notes/targeting.md): tf_core::targeting over the lab's
//! targetable bodies (the neutral target, the lab NPC and the AI actors registered as kind-6 proxies,
//! team bit 2, size 4.0, within the 180-unit registration radius), line of sight on the course
//! geometry, the camera projection into the reticle's 640 x 480 space (CENTRE window transform), the
//! reticle aim ray (camera.md 8.2 / targeting.md 3.3), the latch (pad LB or the middle mouse button on
//! foot, RT / RB in a car, LB in the air) and the consumers: the player's aim point, the camera lock
//! turn ramp and the HUD reticle. Runs where the native camera owns the view (play, `camera` / `pad`
//! scenarios); the other autotests keep the lab aim.
use super::actor::Control;
use super::LabCamera;
use bevy::prelude::*;
use tf_core::targeting::{Args, Host, Proxy, Sound, Targeting};

#[derive(Resource)]
pub struct Lock {
    pub t: Targeting,
    /// Reticle aim-ray hit 0x721f40 (previous frame's, as the native targeting reads it).
    pub aim_hit: Option<Vec3>,
    pub active: bool,
    /// Camera lock turn ramp [0x722258] and its target id [0x72225c] (kept across a release: tf_core::camera::LockRamp).
    pub ramp: tf_core::camera::LockRamp,
    /// RT press edge in a vehicle (`A+0x630` bit 25), cleared by a successful lock.
    force_drop: bool,
    /// The vehicle weapon controller's own lock slot (controller `+0x2c` = slot `W+0x40` ground, profile 3, 0x45f0f0; `+0x10` = `W+0x60` air,
    /// profile 15, 0x45f660), and its body-centred aim for the vehicle guns (0x45f28f).
    pub weapon: Option<tf_core::targeting::Record>,
    /// 0x42db20 firings (air lock suppression).
    pub air_suppressions: u32,
    pub sounds: u32,
}

impl Default for Lock {
    fn default() -> Self {
        Self { t: Targeting::new(), aim_hit: None, active: false, ramp: Default::default(), force_drop: false, weapon: None, air_suppressions: 0, sounds: 0 }
    }
}

impl Lock {
    pub fn dump(&self) -> serde_json::Value {
        let r = &self.t.reticle;
        serde_json::json!({
            "active": self.active, "latch": self.t.latch, "lock": self.t.lock.map(|l| serde_json::json!({"entity": l.entity, "kind": l.kind, "locked": l.locked, "height": l.height})),
            "weapon_lock": self.weapon.map(|l| serde_json::json!({"entity": l.entity, "kind": l.kind, "locked": l.locked})), "air_suppressions": self.air_suppressions,
            "reticle": {"c": r.c.to_array(), "d": r.d.to_array(), "scale": r.scale, "rotation": r.rotation, "red": r.red, "hard": r.hard, "locked_mode": r.locked_mode},
            "ramp": self.ramp.t, "ramp_id": self.ramp.id, "stats": self.t.stats, "sounds": self.sounds,
        })
    }

    /// Camera lock turn input (targeting.md 3.1): the locked body, latched, on foot.
    pub fn camera_target(&self) -> Option<(u32, f32)> {
        self.t.lock.filter(|_| self.active && self.t.latch).map(|l| (l.entity, self.ramp.t))
    }
}

struct View {
    camera: Camera,
    transform: GlobalTransform,
    scale: f32,
    size: Vec2,
    wide: bool,
}

impl View {
    /// World (native units) -> reticle space: viewport pixels through the inverse CENTRE transform.
    fn project(&self, world: Vec3) -> Vec2 {
        let Ok(px) = self.camera.world_to_viewport(&self.transform, world * self.scale) else { return Vec2::new(320.0, 240.0) };
        let x = if self.wide { (px.x / self.size.x - 0.125) * 640.0 / 0.75 } else { px.x / self.size.x * 640.0 };
        Vec2::new(x, px.y / self.size.y * 480.0)
    }

    fn to_pixels(&self, v: Vec2) -> Vec2 {
        let x = if self.wide { (0.125 + v.x * 0.75 / 640.0) * self.size.x } else { v.x / 640.0 * self.size.x };
        Vec2::new(x, v.y / 480.0 * self.size.y)
    }
}

struct LabHost<'a> {
    view: &'a View,
    proxies: Vec<Proxy>,
    player: Vec3,
}

impl Host for LabHost<'_> {
    fn query(&self, centre: Vec3, radius: f32) -> Vec<Proxy> {
        self.proxies.iter().copied().filter(|p| (p.position - centre).length() <= radius + 4.0).collect()
    }
    fn segment_clear(&self, from: Vec3, to: Vec3) -> bool {
        let d = to - from;
        let len = d.length();
        len <= 1e-4 || super::actors::course_ray_distance(from, d / len, len).is_none()
    }
    fn project(&self, world: Vec3) -> Vec2 {
        self.view.project(world)
    }
    fn camera(&self) -> (Vec3, Vec3) {
        (self.view.transform.translation() / self.view.scale, self.view.transform.forward().as_vec3())
    }
    fn player_position(&self) -> Vec3 {
        self.player
    }
    fn entity_id(&self, entity: u32) -> Option<u32> {
        self.proxies.iter().find(|p| p.entity == entity).map(|p| p.id)
    }
    fn entity_position(&self, entity: u32) -> Option<Vec3> {
        self.proxies.iter().find(|p| p.entity == entity).map(|p| p.position)
    }
}

fn body_height(c: &Control) -> f32 {
    c.mover.map_or(4.0, |m| 2.0 * (m.profile.radius + m.profile.half_segment))
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    time: Res<Time>,
    native: Res<super::camera::Native>,
    mut control: ResMut<Control>,
    combat: Res<super::combat::Combat>,
    npc: Res<super::npc::Npc>,
    (ai, host_game): (Res<super::actors::AiActors>, Res<super::host::Host>),
    (pad, mouse, hud): (Option<Res<super::pad::Pad>>, Res<ButtonInput<MouseButton>>, Res<super::hud::Hud>),
    windows: Query<&Window>,
    cameras: Query<(&Camera, &Transform), With<LabCamera>>,
    mut lock: ResMut<Lock>,
) {
    let dt = time.delta_secs();
    lock.active = native.0 && control.enabled && !control.ai;
    if !lock.active && !control.ai {
        control.lock_target = None;
        control.lock_latched = false;
        control.lock_record = None;
        control.vehicle_lock = None;
        lock.weapon = None;
    }
    let (Ok((camera, transform)), Ok(window)) = (cameras.single(), windows.single()) else { return };
    let size = Vec2::new(window.width(), window.height());
    let view = View { camera: camera.clone(), transform: GlobalTransform::from(*transform), scale: control.scale_factor().max(1e-6), size, wide: size.x / size.y > 4.0 / 3.0 + 1e-3 };
    let vehicle = control.car.is_some() || control.flight.is_some();
    let air = control.flight.is_some();
    // HUD visibility pass 0x4840e0 -> reticle show / hide 0x481890 every pass, before this frame's
    // targeting update (live: the inner fader follows R+0x70 one frame late). The HUD flag 0x400000 is
    // on in ordinary play; the native clears it only through the HUD update's hide branch (0x492d20 writes
    // S+0x80 = 0x400c0 while the HUD-off counter or the game flag is up and the fade timer is 0,
    // targeting-live.md). F8 (the lab HUD off) stands for that branch.
    lock.t.reticle.show(hud.visible);
    if lock.active {
        // A+0x920 = the body centre (0x445460).
        let player = if control.car.is_some() || control.flight.is_some() { control.position } else { control.body_centre() };
        let mut proxies = Vec::new();
        if crate::lab() {
            proxies.push(Proxy { position: combat.target.center, kind: 6, team: 2, entity: 1, id: 1, owner_robot: None });
        }
        for (i, t) in host_game.targets.iter().enumerate().filter(|(_, t)| t.lockable) {
            let id = super::host::TARGET_BASE + i as u32;
            proxies.push(Proxy { position: t.position, kind: 6, team: 2, entity: id, id, owner_robot: Some((t.position, 2.0 * t.half_height)) });
        }
        // A carried creature is not registered in the lock category (proxy 0x445b40: "unless picked up",
        // targeting-live.md), so a held victim never becomes the throw's lock target.
        if npc.victim.as_ref().is_some_and(|v| !v.dead) && npc.mover.is_some() && npc.state != super::npc::NpcState::PickedUp {
            let h = npc.mover.map_or(4.0, |m| 2.0 * (m.profile.radius + m.profile.half_segment));
            proxies.push(Proxy { position: npc.centre(), kind: 6, team: 2, entity: 2, id: 2, owner_robot: Some((npc.centre(), h)) });
        }
        for (i, a) in ai.actors.iter().enumerate() {
            if a.control.enabled && !a.control.friend && a.control.phase != "picked_up" && a.control.victim.as_ref().is_none_or(|v| !v.dead) {
                let centre = a.control.mover.map_or(a.control.position, |m| m.position);
                proxies.push(Proxy { position: centre, kind: 6, team: 2, entity: 10 + i as u32, id: 10 + i as u32, owner_robot: Some((a.control.body_centre(), body_height(&a.control))) });
            }
        }
        // Registration radius 180 for actor proxies (0x4f78e0).
        proxies.retain(|p| (p.position - player).length() <= 180.0);
        let host = LabHost { view: &view, proxies, player };
        // Latch: LB / middle mouse on foot (0.07), RT / RB in a car (0.065), LB in the air (0.065).
        let held = pad.as_deref().map_or(0, |p| p.held);
        let press = pad.as_deref().map_or(0, |p| p.press);
        use super::pad::bit;
        let focus = host_game.focus;
        if focus.on && !vehicle {
            lock.t.latch = false;
        } else if !vehicle && (held & bit::L1 != 0 || mouse.pressed(MouseButton::Middle)) {
            lock.t.latch(0.07);
        } else if vehicle && !air && held & (bit::R2 | bit::R1) != 0 {
            lock.t.latch(0.065);
        } else if air && held & bit::L1 != 0 {
            lock.t.latch(0.065);
        }
        if vehicle && !air && press & bit::R2 != 0 {
            lock.force_drop = true;
        }
        // Vehicle weapon controller (vehicles phase, before the camera rig) [Observed 0x45f1aa / 0x45f6fd]:
        // eye = body translation, dir = body forward row (3-D), profile 3 into W+0x40 (controller S+0x14, +0x2c) on the ground,
        // profile 15 into W+0x60 (controller S+0x50, +0x10) in the air; isPlayer, inVehicle, holding 0, forceDrop 0, teams 2 / 0.
        // The air body is the flight position P [LAB: the native reads the hull matrix, up to 1.25 m off].
        control.vehicle_lock = None;
        if vehicle {
            let body = if air {
                control.flight.as_ref().map(|(_, a)| (super::driving::mirror(a.position), super::driving::mirror(a.forward)))
            } else {
                let q = control.car_rotation.unwrap_or(Quat::from_rotation_y(control.heading));
                Some((control.position, q * Vec3::Z))
            };
            if let Some((body, forward)) = body {
                let args = Args {
                    eye: body,
                    dir: forward.normalize_or_zero(),
                    profile: if air { 15 } else { 3 },
                    in_vehicle: true,
                    ground_vehicle: !air,
                    holding: false,
                    force_drop: false,
                    team_req: 2,
                    team_excl: 0,
                    decepticon: control.side_decepticon,
                    hud_on: hud.visible,
                    camera_suppress: false,
                };
                let mut slot = lock.weapon.take();
                lock.t.update_slot(&host, &args, &mut slot);
                lock.weapon = slot;
                // 0x42db20 (player aircraft, LB held): the air slot target below the aircraft or above the screen
                // pauses targeting 2 s (targeting.md 2.4; the slot is the weapon lock, run log 223) [Observed].
                if air && held & bit::L1 != 0 {
                    if let Some(p) = lock.weapon.and_then(|r| host.entity_position(r.entity)) {
                        if lock.t.air_lock_suppress(host.project(p)) {
                            lock.air_suppressions += 1;
                        }
                    }
                }
                // 0x45f28f: any record in the slot aims the guns at its body (bit 0 not re-tested).
                control.vehicle_lock = lock.weapon.and_then(|r| host.entity_position(r.entity)).map(|p| (p, body));
            }
        } else {
            lock.weapon = None;
        }
        let (eye, dir) = if vehicle {
            // Branch 2: A+0x920 + (0, 2, 0) along the vehicle heading.
            let f = control.car_rotation.map_or(Quat::from_rotation_y(control.heading) * Vec3::Z, |q| q * Vec3::Z);
            (player + Vec3::Y * 2.0, f.with_y(0.0).normalize_or_zero())
        } else {
            let eye = player + Vec3::Y * (0.8 * body_height(&control));
            let cam = transform.translation / view.scale;
            let dir = lock.aim_hit.map_or(transform.forward().as_vec3(), |hit| (hit - cam).normalize_or_zero());
            (eye, dir)
        };
        let args = Args {
            eye,
            dir,
            profile: 0,
            in_vehicle: vehicle,
            ground_vehicle: vehicle && !air,
            holding: control.holding,
            force_drop: lock.force_drop,
            team_req: 2,
            team_excl: 0,
            decepticon: control.side_decepticon,
            hud_on: hud.visible,
            camera_suppress: false,
        };
        // The camera rig calls 0x446450 only with arg14 = 0 (the robot rig) and A+0x62c bit 3 clear
        // [Observed 0x4afe20..0x4afe61]: the vehicle rig (arg14 = 1, ground and air) never runs it, so in vehicle form
        // A+0x548 keeps its last robot-form record and the reticle follows the weapon slot alone [Observed live,
        // batch 14: A+0x548 unchanged for 32 s in the car while W+0x40 locked a drone and drove the reticle].
        let locked = !vehicle && !focus.on && lock.t.update(&host, &args);
        if locked {
            lock.force_drop = false;
        }
        // Weapon aim 0x422780: the lock target, else the reticle ray hit.
        if host_game.aim.is_some() && !vehicle {
            lock.aim_hit = host_game.aim;
        }
        let ray_hit = lock.aim_hit.unwrap_or(player + Vec3::Y * 2.0);
        control.aim_point = Some(lock.t.aim_point(&host, ray_hit));
        control.lock_target = lock.t.lock.filter(|r| r.locked).and_then(|r| host.entity_position(r.entity));
        control.lock_latched = lock.t.latch;
        control.lock_record = lock.t.lock.and_then(|r| host.entity_position(r.entity).map(|p| (r.entity, p)));
        // Melee homing lock path: the latched lock target's position.
        control.melee_lock = lock.t.lock.filter(|_| lock.t.latch && !vehicle).and_then(|r| host.entity_position(r.entity));
        if focus.on && !vehicle {
            control.aim_point = Some(focus.lock.unwrap_or(ray_hit));
            control.lock_target = focus.lock;
            control.lock_latched = focus.lock.is_some();
            control.lock_record = None;
            control.melee_lock = focus.strike.or(focus.lock);
        }
        // Camera lock turn ramp: restarts on a new id, grows by dt while < 1; a release keeps the id, so a same-id
        // re-lock turns at once [EMU, CAM-5 more lock_target_side frame 270].
        let id = lock.t.lock.filter(|_| lock.t.latch && !vehicle).map(|rec| rec.id);
        lock.ramp.step(id, dt);
        // Reticle aim ray (targeting.md 3.3): through (320, 133) on foot / (320, 238.6) in a vehicle,
        // starting |camera - (actor + 0.8 H)| + 7.5 out, about 200 units long.
        let screen = view.to_pixels(Vec2::new(320.0, if vehicle { 238.6 } else { 133.0 }));
        if let Ok(ray) = camera.viewport_to_world(&view.transform, screen) {
            let origin = ray.origin / view.scale;
            let d = ray.direction.as_vec3();
            let start = (origin - (player + Vec3::Y * (0.8 * body_height(&control)))).length() + 7.5;
            let from = origin + d * start;
            let hit = super::actors::course_ray_distance(from, d, 200.0).map_or(from + d * 200.0, |t| from + d * t);
            lock.aim_hit = Some(host_game.aim.filter(|_| !vehicle).unwrap_or(hit));
        }
    }
    // Targeting tick 0x487d60 and the reticle process / glide every frame.
    lock.t.tick(dt);
    let mut sounds = std::mem::take(&mut lock.t.sounds);
    lock.t.reticle.process(dt, vehicle, air, &mut sounds);
    let reticle = &mut lock.t.reticle;
    if reticle.visible {
        reticle.glide(|w| view.project(w));
    }
    for s in sounds {
        lock.sounds += 1;
        let id = match s {
            Sound::LockOn => 0xd6,
            Sound::Settled => 0xd7,
        };
        let at = control.position;
        control.sfx_index_requests.push((id, at, 1.0));
    }
}
