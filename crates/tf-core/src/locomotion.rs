//! Measured ordinary grounded target-velocity branch, before host collision resolution.
//! Airborne modes, turning, root tracking and controller state selection are separate work.
use glam::Vec3;
#[derive(Debug, Clone, Default)]
pub struct GroundMotion {
    pub velocity: Vec3,
}
impl GroundMotion {
    pub fn step(
        &mut self,
        direction: Vec3,
        configured_speed: f32,
        actor_scale: f32,
        dt: f32,
    ) -> Result<Vec3, String> {
        if !direction.is_finite()
            || !self.velocity.is_finite()
            || !configured_speed.is_finite()
            || !actor_scale.is_finite()
            || !dt.is_finite()
            || configured_speed < 0.0
            || actor_scale <= 0.0
            || dt < 0.0
        {
            return Err("Invalid grounded motion input".into());
        }
        let target = direction * (configured_speed * actor_scale * 0.1);
        let alpha = 1.0 - 2.0_f32.powf(-10.0 * dt);
        self.velocity += (target - self.velocity) * alpha;
        let displacement = self.velocity * dt;
        if !displacement.is_finite() {
            return Err("Grounded motion overflow".into());
        }
        Ok(displacement)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_half_response_conversion_and_deceleration() {
        let mut m = GroundMotion::default();
        let delta = m.step(Vec3::Z, 56.26, 1.0, 0.1).unwrap();
        assert!((m.velocity.z - 2.813).abs() < 1e-6);
        assert!((delta.z - 0.2813).abs() < 1e-6);
        m.step(Vec3::ZERO, 56.26, 1.0, 0.1).unwrap();
        assert!((m.velocity.z - 1.4065).abs() < 1e-6);
    }
    #[test]
    fn velocity_response_agrees_across_substeps_and_rejects_nan() {
        let mut whole = GroundMotion::default();
        let mut halves = GroundMotion::default();
        whole.step(Vec3::X, 161.172, 2.0, 0.1).unwrap();
        halves.step(Vec3::X, 161.172, 2.0, 0.05).unwrap();
        halves.step(Vec3::X, 161.172, 2.0, 0.05).unwrap();
        assert!((whole.velocity - halves.velocity).length() < 2e-6);
        assert!(whole.step(Vec3::X, 1.0, 1.0, f32::NAN).is_err());
    }
}
