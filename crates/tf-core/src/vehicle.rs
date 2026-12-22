//! Static-derived active, ordinary steering filter. This does not simulate propulsion,
//! chassis yaw, wheel contact, or the separate inactive/alternate control branches.

/// Caller-selected tuning; there is deliberately no universal vehicle profile.
#[derive(Debug, Clone, Copy)]
pub struct SteeringParameters {
    /// Gain applied after the sign-preserving cubic input curve.
    pub shape_gain: f32,
    /// Dead zone of the shaped input, in [0, 1).
    pub dead_zone: f32,
    /// Multiplier converting linear speed magnitude to the [0, 1] steering fraction.
    /// This is not a vehicle speed limit.
    pub speed_to_fraction: f32,
    /// Lower bound for the steering fraction, in [0, 1].
    pub min_speed_fraction: f32,
    pub low_speed_angle_degrees: f32,
    pub high_speed_angle_degrees: f32,
    /// Normalized steering interpolation weight per second, before clamping.
    pub response_rate: f32,
}

impl SteeringParameters {
    fn valid(&self) -> bool {
        [
            self.shape_gain,
            self.dead_zone,
            self.speed_to_fraction,
            self.min_speed_fraction,
            self.low_speed_angle_degrees,
            self.high_speed_angle_degrees,
            self.response_rate,
        ]
        .iter()
        .all(|x| x.is_finite() && *x >= 0.0)
            && self.dead_zone < 1.0
            && self.min_speed_fraction <= 1.0
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SteeringState {
    pub normalized: f32,
}

impl SteeringState {
    /// Advance the active ordinary branch and return the current angle in degrees.
    /// Supply fresh raw input in [-1, 1], not a previously shaped value. Speed is a
    /// nonnegative magnitude in the caller's native units; dt is nonnegative seconds.
    /// Invalid input or overflowing intermediate arithmetic leaves state unchanged.
    /// This models the measured mathematics, not native floating-point bit parity.
    pub fn step(
        &mut self,
        raw_steer: f32,
        speed_magnitude: f32,
        dt: f32,
        parameters: &SteeringParameters,
    ) -> Result<f32, String> {
        if !parameters.valid()
            || !self.normalized.is_finite()
            || !(-1.0..=1.0).contains(&self.normalized)
            || !raw_steer.is_finite()
            || !(-1.0..=1.0).contains(&raw_steer)
            || !speed_magnitude.is_finite()
            || speed_magnitude < 0.0
            || !dt.is_finite()
            || dt < 0.0
        {
            return Err("Invalid ordinary steering input or tuning".into());
        }

        // Preserve the native stage order: curve, gain/clamp, speed-dependent
        // angle range, dead zone, normalized response, final angle.
        let magnitude = raw_steer.abs();
        let shaped =
            (raw_steer.signum() * magnitude * magnitude * magnitude * parameters.shape_gain)
                .clamp(-1.0, 1.0);
        let speed_fraction = speed_magnitude * parameters.speed_to_fraction;
        let response = dt * parameters.response_rate;
        if !speed_fraction.is_finite() || !response.is_finite() {
            return Err("Ordinary steering arithmetic overflow".into());
        }
        let fraction = speed_fraction
            .clamp(0.0, 1.0)
            .max(parameters.min_speed_fraction);
        let maximum_angle = parameters.low_speed_angle_degrees
            + (parameters.high_speed_angle_degrees - parameters.low_speed_angle_degrees) * fraction;
        let target = shaped.signum()
            * ((shaped.abs() - parameters.dead_zone) / (1.0 - parameters.dead_zone))
                .clamp(0.0, 1.0);
        let next = (self.normalized + (target - self.normalized) * response.clamp(0.0, 1.0))
            .clamp(-1.0, 1.0);
        let angle = next * maximum_angle;
        if !next.is_finite() || !angle.is_finite() {
            return Err("Ordinary steering arithmetic overflow".into());
        }
        self.normalized = next;
        Ok(angle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Synthetic caller tuning, deliberately distinct from a source vehicle profile.
    fn tuning() -> SteeringParameters {
        SteeringParameters {
            shape_gain: 1.0,
            dead_zone: 0.0,
            speed_to_fraction: 0.1,
            min_speed_fraction: 0.25,
            low_speed_angle_degrees: 10.0,
            high_speed_angle_degrees: 2.0,
            response_rate: 2.0,
        }
    }

    fn close(actual: f32, expected: f32) {
        assert!((actual - expected).abs() < 1e-6, "{actual} != {expected}");
    }

    #[test]
    fn cubic_precedes_gain_clamp_and_dead_zone() {
        let mut p = tuning();
        p.dead_zone = 0.125;
        for raw in [-0.5, -0.25, 0.0, 0.25, 0.5] {
            let mut state = SteeringState::default();
            close(state.step(raw, 0.0, 1.0, &p).unwrap(), 0.0);
            close(state.normalized, 0.0);
        }
        p.shape_gain = 2.0;
        let mut positive = SteeringState::default();
        close(positive.step(0.5, 0.0, 1.0, &p).unwrap(), 8.0 / 7.0);
        close(positive.normalized, 1.0 / 7.0);
        let mut negative = SteeringState::default();
        close(negative.step(-0.5, 0.0, 1.0, &p).unwrap(), -8.0 / 7.0);
        close(positive.step(1.0, 0.0, 1.0, &p).unwrap(), 8.0);
        close(positive.normalized, 1.0);
    }

    #[test]
    fn response_uses_previous_normalized_state_and_caps_dt_weight() {
        let p = tuning();
        let mut state = SteeringState::default();
        close(state.step(0.5, 0.0, 0.25, &p).unwrap(), 0.5);
        close(state.normalized, 0.0625);
        close(state.step(0.5, 0.0, 0.25, &p).unwrap(), 0.75);
        close(state.normalized, 0.09375);
        close(state.step(-1.0, 0.0, 0.0, &p).unwrap(), 0.75);
        close(state.step(-1.0, 0.0, 100.0, &p).unwrap(), -8.0);
        close(state.normalized, -1.0);
    }

    #[test]
    fn speed_floor_and_saturation_select_angle_in_degrees() {
        let p = tuning();
        let mut state = SteeringState::default();
        for (speed, angle) in [
            (0.0, 8.0),
            (1.0, 8.0),
            (5.0, 6.0),
            (10.0, 2.0),
            (100.0, 2.0),
        ] {
            close(state.step(1.0, speed, 1.0, &p).unwrap(), angle);
        }
        // Changing speed still changes the angle when dt leaves normalized state fixed.
        close(state.step(0.0, 0.0, 0.0, &p).unwrap(), 8.0);
        close(state.normalized, 1.0);
    }

    #[test]
    fn invalid_inputs_tuning_and_overflow_do_not_mutate_state() {
        let p = tuning();
        let original = SteeringState { normalized: 0.25 };
        let mut state = original;
        for (raw, speed, dt) in [
            (f32::NAN, 0.0, 1.0),
            (1.01, 0.0, 1.0),
            (-1.01, 0.0, 1.0),
            (1.0, -1.0, 1.0),
            (1.0, f32::INFINITY, 1.0),
            (1.0, 0.0, -1.0),
            (1.0, 0.0, f32::MAX),
        ] {
            assert!(state.step(raw, speed, dt, &p).is_err());
            assert_eq!(state, original);
        }
        for bad in [
            SteeringParameters {
                dead_zone: 1.0,
                ..p
            },
            SteeringParameters {
                min_speed_fraction: 1.1,
                ..p
            },
            SteeringParameters {
                shape_gain: -1.0,
                ..p
            },
            SteeringParameters {
                response_rate: f32::NAN,
                ..p
            },
            SteeringParameters {
                high_speed_angle_degrees: -1.0,
                ..p
            },
        ] {
            assert!(state.step(1.0, 0.0, 1.0, &bad).is_err());
            assert_eq!(state, original);
        }
        let overflow = SteeringParameters {
            speed_to_fraction: f32::MAX,
            ..p
        };
        assert!(state.step(1.0, 2.0, 1.0, &overflow).is_err());
        assert_eq!(state, original);
        let mut invalid_state = SteeringState { normalized: 2.0 };
        assert!(invalid_state.step(0.0, 0.0, 0.0, &p).is_err());
        assert_eq!(invalid_state.normalized, 2.0);
    }
}
