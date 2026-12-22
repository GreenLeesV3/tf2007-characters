//! Planar authored displacement from raw sampled root channels. This is separate
//! from the pose callback that can remove root translation before rendering.
use glam::{Mat3, Vec3};

#[derive(Clone, Copy, Debug)]
pub struct RootSample {
    pub animation_id: i32,
    pub frame: f32,
    pub translation: Vec3,
    pub track_root: bool,
}

#[derive(Clone, Debug)]
pub struct RootMotion {
    current_position: Vec3,
    incoming_position: Vec3,
    current_frame: f32,
    incoming_frame: f32,
    current_id: i32,
    incoming_id: i32,
}
impl Default for RootMotion {
    fn default() -> Self {
        Self {
            current_position: Vec3::ZERO,
            incoming_position: Vec3::ZERO,
            current_frame: 0.0,
            incoming_frame: 0.0,
            current_id: -1,
            incoming_id: -1,
        }
    }
}
impl RootMotion {
    /// The basis is the native controller's linear matrix, not a host display
    /// normalization. The caller samples each active clip independently.
    pub fn step(
        &mut self,
        current: Option<RootSample>,
        incoming: Option<RootSample>,
        incoming_weight: f32,
        basis: Mat3,
    ) -> Result<Vec3, &'static str> {
        if !basis.is_finite()
            || !incoming_weight.is_finite()
            || !(0.0..=1.0).contains(&incoming_weight)
            || [current, incoming]
                .into_iter()
                .flatten()
                .any(|s| s.animation_id < 0 || !s.frame.is_finite() || !s.translation.is_finite())
        {
            return Err("Invalid root motion input");
        }
        let mut next = self.clone();
        if let Some(sample) = incoming {
            if sample.animation_id != next.incoming_id {
                next.incoming_position = sample.translation;
            }
        }
        let mut current_delta = Vec3::ZERO;
        if let Some(sample) = current.filter(|s| s.track_root) {
            if next.current_frame > sample.frame || next.current_id != sample.animation_id {
                next.current_position = sample.translation;
                next.current_id = sample.animation_id;
            }
            // Keep the native handoff condition in its original order.
            if sample.animation_id == next.incoming_id && sample.animation_id != next.current_id {
                next.current_position = next.incoming_position;
            }
            current_delta = next.current_position - sample.translation;
            next.current_position = sample.translation;
            next.current_frame = sample.frame;
        } else {
            next.current_frame = f32::MAX;
        }
        let mut incoming_delta = Vec3::ZERO;
        if let Some(sample) = incoming.filter(|s| s.track_root) {
            if next.incoming_frame > sample.frame || next.incoming_id != sample.animation_id {
                next.incoming_position = sample.translation;
            }
            incoming_delta = next.incoming_position - sample.translation;
            next.incoming_position = sample.translation;
            next.incoming_frame = sample.frame;
        } else {
            next.incoming_position = next.current_position;
            next.incoming_frame = f32::MAX;
        }
        next.incoming_id = incoming.map_or(-1, |s| s.animation_id);
        let a = (basis * current_delta).with_y(0.0);
        let b = (basis * incoming_delta).with_y(0.0);
        let delta = a * (1.0 - incoming_weight) + b * incoming_weight;
        if !delta.is_finite() {
            return Err("Root motion overflow");
        }
        *self = next;
        Ok(delta)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample(id: i32, frame: f32, x: f32) -> Option<RootSample> {
        Some(RootSample {
            animation_id: id,
            frame,
            translation: Vec3::new(x, 0.0, 0.0),
            track_root: true,
        })
    }
    #[test]
    fn first_sample_loop_and_changed_id_reset_without_endpoint_motion() {
        let mut motion = RootMotion::default();
        assert_eq!(
            motion.step(sample(1, 0.0, 10.0), None, 0.0, Mat3::IDENTITY),
            Ok(Vec3::ZERO)
        );
        assert_eq!(
            motion.step(sample(1, 1.0, 12.0), None, 0.0, Mat3::IDENTITY),
            Ok(Vec3::new(-2.0, 0.0, 0.0))
        );
        assert_eq!(
            motion.step(sample(1, 0.5, 5.0), None, 0.0, Mat3::IDENTITY),
            Ok(Vec3::ZERO)
        );
        assert_eq!(
            motion.step(sample(2, 1.0, 20.0), None, 0.0, Mat3::IDENTITY),
            Ok(Vec3::ZERO)
        );
        motion.step(None, None, 0.0, Mat3::IDENTITY).unwrap();
        assert_eq!(
            motion.step(sample(2, 2.0, 40.0), None, 0.0, Mat3::IDENTITY),
            Ok(Vec3::ZERO)
        );
    }
    #[test]
    fn blends_independent_histories_after_basis_and_suppresses_world_y() {
        let mut motion = RootMotion::default();
        let basis = Mat3::from_cols(Vec3::new(2.0, 3.0, 4.0), Vec3::Y, Vec3::Z);
        motion
            .step(sample(1, 0.0, 0.0), sample(2, 0.0, 0.0), 0.25, basis)
            .unwrap();
        let delta = motion
            .step(sample(1, 1.0, 2.0), sample(2, 1.0, -2.0), 0.25, basis)
            .unwrap();
        assert_eq!(delta, Vec3::new(-2.0, 0.0, -4.0));
        assert!(
            motion
                .step(sample(1, 2.0, 3.0), None, f32::NAN, basis)
                .is_err()
        );
        assert_eq!(
            motion.step(sample(1, 2.0, 3.0), None, 0.0, basis),
            Ok(Vec3::new(-2.0, 0.0, -4.0))
        );
    }
}
