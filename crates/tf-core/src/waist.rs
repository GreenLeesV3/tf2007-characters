//! Waist aim twist: while strafing the legs face the travel direction and the `waist` joint turns the upper body
//! toward the aim point.
//!
//! Evidence [Observed static decode + live session suburbs1]:
//! - The mover 0x44a040 seeks A+0x5f4 (yaw, 0x406f40) and A+0x5f8 (pitch, 0x4070d0) every frame with the 8.889
//!   exponent, after the heading seek. Yaw target: the heading that faces the aim point, minus the heading A+0x5fe.
//!   Pitch target: the elevation angle to the aim point, clamped to +-0x1555 (30 degrees), times 1.5.
//! - The per-bone callback 0x407290 turns the joint in its own axes, by actor category, only while the aim flag
//!   A+0x62c & 0x800 is set. The strafe move 0x451000 sets the flag each frame outside its dodges.
//! - The strafe exit 0x450f80 hands the yaw to the body: heading += A+0x5f4, and the heading target follows.
//!
//! Angles here keep the native sign. The lab heading runs the other way (lab = -native).
use glam::Mat4;

/// Seek exponent of both angles (SEEK table entry 7, [0x7183d0]).
pub const SEEK: f32 = 8.888_889;
/// Elevation clamp before the 1.5 gain.
pub const PITCH_CLAMP: i32 = 0x1555;
pub const PITCH_GAIN: f32 = 1.5;
const UNITS: f32 = 65536.0 / std::f32::consts::TAU;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Twist {
    /// A+0x5f4, native sign.
    pub yaw: i16,
    /// A+0x5f8, positive = up.
    pub pitch: i16,
}

/// Pitch target for an aim point `up` above the actor position at planar distance `distance`.
pub fn pitch_target(up: f32, distance: f32) -> i16 {
    let elevation = (up.atan2(distance) * UNITS) as i32;
    (elevation.clamp(-PITCH_CLAMP, PITCH_CLAMP) as f32 * PITCH_GAIN) as i16
}

impl Twist {
    /// One mover tick. `heading` and `aim_heading` are lab units.
    pub fn seek(&mut self, heading: u16, aim_heading: u16, pitch: i16, dt: f32) -> Result<(), &'static str> {
        let target = heading.wrapping_sub(aim_heading);
        self.yaw = crate::facing::with_exponent(self.yaw as u16, target, dt, SEEK)? as i16;
        self.pitch = crate::facing::with_exponent(self.pitch as u16, pitch as u16, dt, SEEK)? as i16;
        Ok(())
    }

    /// Strafe exit 0x450f80: the lab heading after the body takes over the waist's yaw.
    pub fn exit_heading(&self, heading: u16) -> u16 {
        heading.wrapping_sub(self.yaw as u16)
    }

    /// The joint-local rotation of 0x407290 (`bone * rotation` in column-vector order), or None for the categories
    /// that register no callback in aim mode (byte table 0x46e480: 6, 12, 13, 17). The game evaluates animation in a
    /// z-mirrored space, which is the lab's, and the callback mirrors the joint back before it turns it: here X and
    /// Y turns change sign, Z turns do not. Checked on every family's skeleton: the chest turns toward the aim.
    pub fn rotation(&self, category: u8, g1_megatron: bool) -> Option<Mat4> {
        let category = if category == 8 && g1_megatron { 1 } else { category };
        let y = f32::from(self.yaw) / UNITS;
        let p = f32::from(self.pitch) / UNITS;
        let native = match category {
            6 | 12 | 13 | 17 => return None,
            3 | 4 | 22 | 23 => Mat4::from_rotation_x(y) * Mat4::from_rotation_y(p),
            7 => Mat4::from_rotation_z(-y) * Mat4::from_rotation_x(-p),
            8 => Mat4::from_rotation_z(y),
            10 => Mat4::from_rotation_x(y) * Mat4::from_rotation_z(-p),
            11 | 14 | 15 | 16 => Mat4::from_rotation_y(y),
            _ => Mat4::from_rotation_x(y),
        };
        let mirror = Mat4::from_scale(glam::Vec3::new(1.0, 1.0, -1.0));
        Some(mirror * native * mirror)
    }
}

/// Turn joint `waist` of a composed pose by `rotation` in its own axes; every joint below it follows.
pub fn apply(world: &mut [Mat4], parents: &[Option<usize>], waist: usize, rotation: Mat4) {
    let Some(&joint) = world.get(waist) else { return };
    if joint.determinant().abs() < 1e-12 {
        return;
    }
    let turn = joint * rotation * joint.inverse();
    let mut below = vec![false; world.len()];
    for i in waist..world.len() {
        // Parents precede their children (checked by the pose composer).
        below[i] = i == waist || parents.get(i).copied().flatten().is_some_and(|p| below[p]);
        if below[i] {
            world[i] = turn * world[i];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn yaw_closes_on_the_aim_and_the_exit_hands_it_to_the_body() {
        let mut t = Twist::default();
        let (heading, aim) = (0x1000u16, 0x4000u16);
        for _ in 0..90 {
            t.seek(heading, aim, 0, 1.0 / 30.0).unwrap();
        }
        assert!((i32::from(t.yaw) + 0x3000).abs() <= 8, "{t:?}");
        assert!((i32::from(t.exit_heading(heading)) - i32::from(aim)).abs() <= 8);
    }

    #[test]
    fn seek_does_not_depend_on_the_tick_rate() {
        let run = |hz: usize| {
            let mut t = Twist::default();
            for _ in 0..hz / 2 {
                t.seek(0, 0x5000, 0, 1.0 / hz as f32).unwrap();
            }
            i32::from(t.yaw)
        };
        assert!((run(30) - run(120)).abs() < 80, "{} {}", run(30), run(120));
    }

    #[test]
    fn pitch_is_clamped_then_scaled() {
        assert_eq!(pitch_target(0.0, 10.0), 0);
        assert_eq!(pitch_target(100.0, 1.0), (0x1555 as f32 * 1.5) as i16);
        assert_eq!(pitch_target(-100.0, 1.0), (-0x1555 as f32 * 1.5) as i16);
    }

    #[test]
    fn categories_without_a_callback_do_not_turn() {
        let t = Twist { yaw: 0x1000, pitch: 0 };
        for c in 1..=30 {
            assert_eq!(t.rotation(c, false).is_none(), matches!(c, 6 | 12 | 13 | 17), "{c}");
        }
        assert_eq!(t.rotation(8, true), t.rotation(1, false));
    }

    #[test]
    fn x_and_y_turns_are_mirrored_and_z_turns_are_not() {
        // Yaw 0x1000 = 22.5 degrees: the lab-space sense that turns every shipped skeleton's chest toward the aim.
        let a = 22.5f32.to_radians();
        let turn = |c: u8, yaw, pitch| Twist { yaw, pitch }.rotation(c, false).unwrap();
        let same = |m: Mat4, n: Mat4| assert!(m.abs_diff_eq(n, 1e-6), "{m} {n}");
        same(turn(1, 0x1000, 0), Mat4::from_rotation_x(-a));
        same(turn(11, 0x1000, 0), Mat4::from_rotation_y(-a));
        same(turn(8, 0x1000, 0), Mat4::from_rotation_z(a));
        same(turn(7, 0x1000, 0), Mat4::from_rotation_z(-a));
        same(turn(3, 0, 0x1000), Mat4::from_rotation_y(-a));
        same(turn(7, 0, 0x1000), Mat4::from_rotation_x(a));
        same(turn(10, 0, 0x1000), Mat4::from_rotation_z(-a));
    }

    #[test]
    fn only_the_waist_and_its_children_move() {
        let mut world: Vec<Mat4> = (0..4).map(|i| Mat4::from_translation(Vec3::X * i as f32)).collect();
        // 0 root, 1 waist, 2 leg (child of the root), 3 chest (child of the waist).
        let parents = [None, Some(0), Some(0), Some(1)];
        apply(&mut world, &parents, 1, Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2));
        assert_eq!(world[0].w_axis.truncate(), Vec3::ZERO);
        assert!((world[1].w_axis.truncate() - Vec3::X).length() < 1e-5);
        assert_eq!(world[2].w_axis.truncate(), Vec3::X * 2.0);
        assert!((world[3].w_axis.truncate() - Vec3::new(1.0, 0.0, -2.0)).length() < 1e-5);
    }
}
