//! Ground vehicle forms driven by the native car port (tf_core::car) on a LABORATORY host.
//! The car runs in the native (D3D, row-vector) frame; the lab mirrors Z, so positions and
//! directions cross the boundary through `mirror`. The host world is the lab course: its
//! triangles mirrored into the native frame (winding swapped to keep the one-sided wheel ray
//! facing up), queried per wheel ray. The vehicle model is placed by the native draw
//! composition RotY180 * scale * T(VehicleOffset) * Root (vehicle-dress.md 0). Wheels stay at
//! their rest placement on the body; while driving, animate_wheels draws the car sim's own wheel records (hub +0x90,
//! the render steer from car+0x12c, spin +0xbc).
use bevy::prelude::*;
use tf_core::car::{CarSim, CarWorld, M4, TriangleGround, V3, WheelHit};
use tf_core::solver::{StaticWorld, Triangle};

pub fn mirror(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, -v.z)
}

/// The lab course in the native frame.
pub struct LabCarWorld {
    world: StaticWorld,
    soup: std::sync::Arc<tf_core::physics::host::TriangleSoup>,
}

impl LabCarWorld {
    pub fn course() -> Self {
        let triangles = super::course::world()
            .triangles
            .into_iter()
            .map(|t| Triangle {
                vertices: [mirror(t.vertices[0]), mirror(t.vertices[2]), mirror(t.vertices[1])],
                surface: t.surface,
            })
            .collect();
        let mut world = StaticWorld::new(triangles);
        if super::level::active().is_some_and(|l| l.host) {
            world = world.with_grid(8.0);
        }
        Self { world, soup: super::course::physics_soup() }
    }
}

impl CarWorld for LabCarWorld {
    fn wheel_ray(&self, origin: V3, direction: V3, length: f32) -> Option<WheelHit> {
        let (o, d) = (Vec3::from_array(origin), Vec3::from_array(direction));
        let end = o + d * length;
        let ids = self.world.query(o.min(end) - Vec3::splat(0.01), o.max(end) + Vec3::splat(0.01));
        let ground = TriangleGround {
            // The collection order: query order reversed by TriangleGround (list head first).
            triangles: ids.iter().rev().map(|&i| self.world.triangles[i].vertices.map(|v| v.to_array())).collect(),
            extended: false,
        };
        ground.ray::<tf_core::car::F24>(origin, direction, length)
    }
    /// The game's own physics world (0x50ac56 / 0x50ac86): gravity -14.715 and 4 solver iterations
    /// (the oracle suite's bare world uses the engine defaults -9.8 / 5).
    fn gravity(&self) -> f32 {
        tf_core::car::GAME_GRAVITY
    }
    fn solver_iterations(&self) -> u32 {
        tf_core::car::GAME_SOLVER_ITERATIONS
    }
    fn box_penetrates(&self, _corners: &[V3; 8]) -> bool {
        // Only asked without static geometry; the lab supplies its course below.
        false
    }
    /// The lab course for the car body's contacts and its cached wheel rays (physics-contacts.md 8):
    /// the same native-frame triangles the props collide with.
    fn static_geometry(&self) -> Option<&dyn tf_core::physics::host::StaticGeometry> {
        Some(&*self.soup)
    }
    /// The game's world callback runs the contact pass (the car's contact speed sum feeds the 0x42ac20
    /// hit window).
    fn contact_pass(&self) -> bool {
        true
    }
    /// The game's world (0x50ab60): contact slop 0.05.
    fn contact_slop(&self) -> f32 {
        tf_core::car::GAME_SLOP
    }
}

/// Native root matrix for a car placed at a lab position facing a lab heading.
pub fn spawn_root(position: Vec3, heading: f32, lift: f32) -> M4 {
    let forward = Vec3::new(heading.sin(), 0.0, -heading.cos());
    let up = Vec3::Y;
    let right = up.cross(forward);
    let p = mirror(position) + Vec3::Y * lift;
    [
        right.x, right.y, right.z, 0.0, up.x, up.y, up.z, 0.0, forward.x, forward.y, forward.z, 0.0, p.x, p.y, p.z, 1.0,
    ]
}

fn row(m: &M4, i: usize) -> Vec3 {
    Vec3::new(m[i * 4], m[i * 4 + 1], m[i * 4 + 2])
}

/// Lab placement of the vehicle model: (rotation, model origin) from the physics root and
/// the family's VehicleOffset, by RotY180 * scale * T(offset) * Root mirrored into the lab.
pub fn model_placement(sim: &CarSim, offset: Vec3) -> (Quat, Vec3, f32) {
    placement(&sim.car.root, offset)
}

/// Body = S(-s, s, -s) * T(VehicleOffset) * Root for any native root (car root, or the air
/// form's hull matrix = render matrix A+0x00, vehicle-dress.md 0), mirrored into the lab.
pub fn placement(m: &M4, offset: Vec3) -> (Quat, Vec3, f32) {
    let (r0, r1, r2, t) = (row(m, 0), row(m, 1), row(m, 2), row(m, 3));
    let origin = t + r0 * offset.x + r1 * offset.y + r2 * offset.z;
    // Columns of the model rotation in the native frame: rows of RotY180 * Root.
    let native = Mat3::from_cols(-r0, r1, -r2);
    let flip = Mat3::from_diagonal(Vec3::new(1.0, 1.0, -1.0));
    let lab = flip * native * flip;
    let forward = mirror(r2);
    (Quat::from_mat3(&lab).normalize(), mirror(origin), forward.x.atan2(forward.z))
}

/// LAB keys: W accelerate, S brake/reverse, A/D steer, Space handbrake, Shift nitro. A gamepad's
/// buttons arrive as those keys (pad.rs); steering is the native 0x453ee5 rule: D-pad left / right
/// give -1 / +1, replaced by the left stick X when |LX| > 0.05.
pub fn controls(keys: &ButtonInput<KeyCode>, pad: Option<&super::pad::Pad>) -> tf_core::car::Controls {
    let axis = |p: KeyCode, n: KeyCode| keys.pressed(p) as u8 as f32 - keys.pressed(n) as u8 as f32;
    let mut steer = axis(KeyCode::KeyD, KeyCode::KeyA);
    if let Some(p) = pad.filter(|p| p.present) {
        use super::pad::bit;
        let dpad = (p.held & bit::LRIGHT != 0) as u8 as f32 - (p.held & bit::LLEFT != 0) as u8 as f32;
        if dpad != 0.0 {
            steer = dpad;
        }
        if p.left.x.abs() > 0.05 {
            steer = p.left.x;
        }
    }
    tf_core::car::Controls {
        accelerate: keys.pressed(KeyCode::KeyW),
        brake: keys.pressed(KeyCode::KeyS),
        boost: keys.pressed(KeyCode::ShiftLeft),
        handbrake: keys.pressed(KeyCode::Space),
        steer,
    }
}

/// Brake/reverse lights follow the native rules; back and head lights show for the player car.
pub fn light_visibility(
    control: Res<super::actor::Control>,
    mut lights: Query<(&super::dress::DressLight, &mut Visibility)>,
) {
    let (brake, forward) = control.car.as_ref().map_or((false, 0.0), |sim| (sim.input.flags & 4 != 0, sim.car.forward_speed));
    for (light, mut visibility) in &mut lights {
        let on = match light.0 {
            tf_core::vehicle_dress::POLICE_BLUE | tf_core::vehicle_dress::POLICE_RED => {
                control.car.is_some() && control.police_light == Some(light.0)
            }
            // The lab car is player-driven, so the health half of the gate never hides its lights.
            kind => tf_core::vehicle_dress::light_visible(kind, brake, forward, true, 1.0, 1.0),
        };
        *visibility = if on { Visibility::Inherited } else { Visibility::Hidden };
    }
}

/// Wheels follow the car: physics hub height, steer and roll (tf_core::vehicle_dress::driving_wheel).
pub fn animate_wheels(
    control: Res<super::actor::Control>,
    lib: Res<super::Library>,
    mut wheels: Query<(&super::dress::DressWheel, &mut Transform)>,
) {
    let Some(sim) = control.car.as_ref() else { return };
    let record = super::selected(&lib);
    let Some(dress) = tf_core::vehicle_dress::for_vehicle(&record.name) else { return };
    let model_scale = record
        .tuning
        .get("SCALE")
        .and_then(|v| v.first())
        .and_then(|v| tf_core::anim_config::number(v).ok())
        .unwrap_or(1.0);
    for (index, mut transform) in &mut wheels {
        let Some(anchor) = dress.wheels.get(index.0) else { continue };
        // Physics wheel nearest to this dress anchor in the root's x/z plane.
        let Some(w) = sim.car.wheels.iter().min_by(|a, b| {
            let d = |w: &tf_core::car::Wheel| {
                (w.setup.anchor[0] - anchor.position[0]).powi(2) + (w.setup.anchor[2] - anchor.position[2]).powi(2)
            };
            d(a).total_cmp(&d(b))
        }) else {
            continue;
        };
        let Some(pose) = tf_core::vehicle_dress::driving_wheel(
            &dress,
            index.0,
            control.vehicle_offset.to_array(),
            model_scale,
            w.hub[1],
            // Render 0x6559f0 step 1: psi = clamp(steer factor +0xa4 x the lagged steering angle car+0x12c, +-45) degrees,
            // not the wheel's +0xb0 (vehicle-dress.md 2) [Observed].
            (w.steer_factor * sim.car.steer_lag).clamp(-45.0, 45.0),
            w.spin,
        ) else {
            continue;
        };
        let p = pose.placement;
        transform.translation = Vec3::new(p.translation[0], p.translation[1], -p.translation[2]);
        // Native yaw reverses in the Z-mirrored lab frame.
        transform.rotation = Quat::from_rotation_y(-pose.steer.to_radians())
            * Quat::from_rotation_x(pose.roll)
            * if p.turned { Quat::from_rotation_y(std::f32::consts::PI) } else { Quat::IDENTITY };
        transform.scale = Vec3::splat(p.scale);
    }
}
