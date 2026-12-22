//! Measured ordinary jump primitives, before collision and controller scheduling.
//! The caller supplies source-resolved impulse, input and separate gravity gates.
use glam::{Vec2, Vec3};

/// Contact bookkeeping after the native movement query. A host supplies the
/// resolved floor contact; the flag retained here is consumed on a later update.
/// In particular a launch impulse does not immediately clear support.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Support {
    pub supported: bool,
    pub current_contact: bool,
    pub previous_contact: bool,
    pub missed_contacts: i16,
    pub launch_motion: bool,
}

impl Support {
    pub fn launch(&mut self) {
        self.launch_motion = true;
    }

    /// Returns whether this contact requires vertical velocity to be zeroed.
    /// No-contact motion retains support for two misses and clears it on the
    /// third; it does not clamp the actor position or invent collision geometry.
    pub fn resolve(&mut self, contact: bool) -> bool {
        self.previous_contact = self.current_contact;
        self.current_contact = contact;
        if contact {
            self.supported = true;
            self.launch_motion = false;
            self.missed_contacts = 0;
        } else if self.missed_contacts >= 2 {
            self.supported = false;
        } else {
            self.missed_contacts += 1;
        }
        contact
    }
}

/// The ordinary actor launch flag has its own lifetime, independent of the
/// collision controller's launch-motion flag. Update with the refreshed marker
/// after controller dispatch, before the ensuing movement query.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LaunchGrace {
    pub active: bool,
    pub previous_active: bool,
    pub elapsed: f32,
}

impl LaunchGrace {
    pub fn launch(&mut self) {
        self.active = true;
        self.elapsed = 0.0;
    }

    /// Returns the native grounded-clear action, including when the actor launch
    /// flag was already clear. The caller also clears physics launch_motion.
    /// The incoming timer is compared before incrementing, including on ground.
    pub fn update(&mut self, airborne: bool, dt: f32) -> Result<bool, &'static str> {
        if !dt.is_finite() || dt < 0.0 || !self.elapsed.is_finite() || self.elapsed < 0.0 {
            return Err("Invalid launch grace timer");
        }
        let mut next = *self;
        next.previous_active = next.active;
        let mut cleared = false;
        if next.elapsed < 0.25 {
            next.elapsed += dt;
            if !next.elapsed.is_finite() {
                return Err("Launch grace timer overflow");
            }
        } else if !airborne {
            next.active = false;
            cleared = true;
        }
        *self = next;
        Ok(cleared)
    }
}

/// Ordinary landing exit predicate. `group_active` includes a matching blend
/// target only once its weight is positive. `primary_progress` belongs to the
/// primary animation even when the matching landing group is the blend target.
/// Source ability flags supply bypass; this is not held-clip completion.
pub fn landing_released(
    group_active: bool,
    primary_progress: f32,
    bypass: bool,
    configured_threshold: f32,
) -> Result<bool, &'static str> {
    if !primary_progress.is_finite() || !configured_threshold.is_finite() {
        return Err("Invalid landing progress or threshold");
    }
    Ok(group_active && (bypass || primary_progress > configured_threshold))
}

pub const FALL_DELAY: f32 = 0.15;

/// Update the ordinary Fall eligibility timer after refreshing the airborne
/// marker from prior solver support. Ground/special-surface reset precedes the
/// global freeze gate. The timer saturates at the source's eligibility threshold.
pub fn fall_timer(
    elapsed: f32,
    airborne: bool,
    special_surface: bool,
    frozen: bool,
    dt: f32,
) -> Result<f32, &'static str> {
    if !elapsed.is_finite() || elapsed < 0.0 || !dt.is_finite() || dt < 0.0 {
        return Err("Invalid fall eligibility timer");
    }
    if !airborne || special_surface {
        return Ok(0.0);
    }
    if frozen {
        return Ok(elapsed);
    }
    Ok((f64::from(elapsed) + f64::from(dt)).min(f64::from(FALL_DELAY)) as f32)
}

/// Dispatch uses permission captured before the Jump update enables falling at
/// nonpositive Y. A caller must not feed newly enabled permission into the same
/// update's dispatch. Other higher-priority transitions remain caller-owned.
pub fn fall_eligible(permission: bool, ability: bool, airborne: bool, elapsed: f32) -> bool {
    permission && ability && airborne && elapsed >= FALL_DELAY
}

pub fn add_launch(velocity: Vec3, resolved_power: f32) -> Result<Vec3, &'static str> {
    let result = velocity + Vec3::Y * resolved_power;
    if !velocity.is_finite() || !resolved_power.is_finite() || !result.is_finite() {
        return Err("Invalid jump launch");
    }
    Ok(result)
}

/// Native normalization stores the squared sum before sqrt but keeps the sqrt
/// and reciprocal at extended precision until each output component is stored.
fn normalize_direction(direction: Vec3) -> Vec3 {
    let sum = direction
        .to_array()
        .into_iter()
        .map(|v| f64::from(v) * f64::from(v))
        .sum::<f64>() as f32;
    if sum <= 0.0 {
        return Vec3::ZERO;
    }
    let reciprocal = 1.0 / f64::from(sum).sqrt();
    Vec3::from_array(
        direction
            .to_array()
            .map(|v| (f64::from(v) * reciprocal) as f32),
    )
}

#[derive(Clone, Copy, Debug)]
pub struct LaunchInput {
    pub velocity: Vec3,
    pub body_velocity: Vec3,
    pub direction: Vec3,
    pub power: f32,
    pub airborne: bool,
    pub already_launching: bool,
    pub special_surface: bool,
    /// The native final boolean is not unconditional permission to launch in air.
    pub allow_airborne: bool,
    pub attached: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct LaunchStep {
    pub velocity: Vec3,
    pub body_velocity: Vec3,
    /// Accepted zero-direction/power launches still set flags and reset timers.
    pub applied: bool,
}

pub fn launch(input: LaunchInput) -> Result<LaunchStep, &'static str> {
    if !input.velocity.is_finite()
        || !input.body_velocity.is_finite()
        || !input.direction.is_finite()
        || !input.power.is_finite()
    {
        return Err("Invalid launch inputs");
    }
    let rejected = !input.special_surface
        && ((input.airborne && (!input.allow_airborne || !input.already_launching))
            || (!input.allow_airborne && input.already_launching));
    let impulse = if rejected {
        Vec3::ZERO
    } else {
        let power = f64::from(input.power) * if input.attached { 0.5 } else { 1.0 };
        Vec3::from_array(
            normalize_direction(input.direction)
                .to_array()
                .map(|v| (f64::from(v) * power) as f32),
        )
    };
    let result = LaunchStep {
        velocity: input.velocity + impulse,
        body_velocity: input.body_velocity + impulse,
        applied: !rejected,
    };
    if !result.velocity.is_finite() || !result.body_velocity.is_finite() {
        return Err("Launch velocity overflow");
    }
    Ok(result)
}

#[derive(Clone, Copy, Debug)]
pub struct AirStep {
    pub velocity: Vec3,
    pub heading_direction: Option<Vec3>,
    pub skipped: bool,
}

/// Input is the desired planar vector after the actor input-magnitude multiplier.
/// The scale is the source JumpMovementScale; damping is per update, not per second.
pub fn air_control(velocity: Vec3, input: Vec2, scale: f32, dt: f32) -> Result<Vec3, &'static str> {
    air_step(velocity, input, 1.0, scale, dt, 2, true).map(|s| s.velocity)
}

pub fn air_step(
    velocity: Vec3,
    input: Vec2,
    magnitude: f32,
    scale: f32,
    dt: f32,
    substate: u32,
    movement_enabled: bool,
) -> Result<AirStep, &'static str> {
    if !velocity.is_finite()
        || !input.is_finite()
        || !magnitude.is_finite()
        || !scale.is_finite()
        || !dt.is_finite()
        || dt < 0.0
    {
        return Err("Invalid airborne control input");
    }
    if matches!(substate, 3 | 4 | 5) || !movement_enabled {
        return Ok(AirStep {
            velocity,
            heading_direction: None,
            skipped: true,
        });
    }
    let desired = (input * magnitude) * scale;
    if !desired.is_finite() {
        return Err("Airborne input overflow");
    }
    let mut result = velocity;
    let mut heading_direction = None;
    // The original compares an unstored x87 sum. Rounding the squared length
    // to f32 first changes the branch for e.g. f32(0.3), f32(0.4).
    let length_squared =
        f64::from(desired.x) * f64::from(desired.x) + f64::from(desired.y) * f64::from(desired.y);
    if length_squared > 0.25 {
        let acceleration = (desired * 30.0) * dt;
        result.x += acceleration.x;
        result.z += acceleration.y;
        heading_direction = Some(normalize_direction(Vec3::new(
            acceleration.x,
            0.0,
            acceleration.y,
        )));
    } else {
        result.x *= 0.9;
        result.z *= 0.9;
    }
    if !result.is_finite() {
        return Err("Airborne velocity overflow");
    }
    Ok(AirStep {
        velocity: result,
        heading_direction,
        skipped: false,
    })
}

#[derive(Clone, Copy, Debug)]
pub struct VerticalStep {
    pub after_outer: f32,
    pub proposed_displacement: f32,
    pub after_wrapper: f32,
    pub after_inner: f32,
    pub displacement: Option<f32>,
}

pub fn inverse_timestep(dt: f32) -> Result<f32, &'static str> {
    if !dt.is_finite() || dt < 0.0 {
        return Err("Invalid inverse timestep");
    }
    let inverse = if dt == 0.0 { 1.0 } else { 1.0 / dt };
    if !inverse.is_finite() {
        return Err("Inverse timestep overflow");
    }
    Ok(inverse)
}

/// Zero-correction free-air vertical branch. Preserve the source's intermediate
/// float fields and displacement/inverse-dt conversion. This is NOT a collision
/// solver or a complete jump trajectory oracle. Contact can change the final Y.
pub fn free_air_vertical(
    velocity: f32,
    dt: f32,
    outer_gravity: bool,
    inner_gravity: bool,
) -> Result<VerticalStep, &'static str> {
    vertical_step(velocity, dt, outer_gravity, true, inner_gravity, false)
}

pub fn vertical_step(
    velocity: f32,
    dt: f32,
    outer_gravity: bool,
    body_active: bool,
    body_gravity: bool,
    inner_blocked: bool,
) -> Result<VerticalStep, &'static str> {
    if !velocity.is_finite() || !dt.is_finite() || dt <= 0.0 {
        return Err("Invalid free-air timestep or velocity");
    }
    let after_outer = if outer_gravity {
        (f64::from(velocity) + f64::from(dt) * f64::from(-9.8f32)) as f32
    } else {
        velocity
    };
    let proposed_displacement = after_outer * dt;
    let inverse_dt = inverse_timestep(dt)?;
    let after_wrapper = proposed_displacement * inverse_dt;
    let after_inner = if body_active && body_gravity && !inner_blocked {
        (f64::from(after_wrapper) + f64::from(dt) * f64::from(-19.6f32)) as f32
    } else {
        after_wrapper
    };
    let displacement = body_active.then_some(after_inner * dt);
    if ![
        after_outer,
        proposed_displacement,
        after_wrapper,
        after_inner,
    ]
    .iter()
    .all(|v| v.is_finite())
        || displacement.is_some_and(|v| !v.is_finite())
    {
        return Err("Free-air vertical overflow");
    }
    Ok(VerticalStep {
        after_outer,
        proposed_displacement,
        after_wrapper,
        after_inner,
        displacement,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn launch_gates_preserve_independent_velocities_and_zero_impulse_side_effects() {
        let mut input = LaunchInput {
            velocity: Vec3::X,
            body_velocity: Vec3::Z,
            direction: Vec3::Y * 2.0,
            power: 10.0,
            airborne: false,
            already_launching: false,
            special_surface: false,
            allow_airborne: false,
            attached: true,
        };
        let step = launch(input).unwrap();
        assert!(step.applied);
        assert_eq!(step.velocity, Vec3::new(1.0, 5.0, 0.0));
        assert_eq!(step.body_velocity, Vec3::new(0.0, 5.0, 1.0));
        input.airborne = true;
        assert!(!launch(input).unwrap().applied);
        input.allow_airborne = true;
        assert!(!launch(input).unwrap().applied);
        input.already_launching = true;
        assert!(launch(input).unwrap().applied);
        input.allow_airborne = false;
        input.special_surface = true;
        input.direction = Vec3::ZERO;
        let step = launch(input).unwrap();
        assert!(step.applied);
        assert_eq!(step.velocity, input.velocity);
        assert_eq!(step.body_velocity, input.body_velocity);
    }

    #[test]
    fn air_threshold_keeps_extended_sum_and_disabled_movement_does_not_damp() {
        let old = Vec3::new(1.0, 2.0, 3.0);
        let diagonal = air_step(old, Vec2::new(0.3, 0.4), 1.0, 1.0, 0.1, 2, true).unwrap();
        assert!(diagonal.heading_direction.is_some());
        assert!(diagonal.velocity.x > old.x && diagonal.velocity.z > old.z);
        let skipped = air_step(old, Vec2::ZERO, 1.0, 1.0, 0.1, 2, false).unwrap();
        assert!(skipped.skipped);
        assert_eq!(skipped.velocity, old);
        assert!(
            air_step(old, Vec2::X, 1.0, 1.0, 0.1, 3, true)
                .unwrap()
                .skipped
        );
        let zero_time = air_step(old, Vec2::X, 1.0, 1.0, 0.0, 2, true).unwrap();
        assert_eq!(zero_time.heading_direction, Some(Vec3::ZERO));
        assert_eq!(zero_time.velocity, old);
    }
    #[test]
    fn fall_timer_saturates_freezes_and_ground_reset_wins() {
        assert_eq!(fall_timer(0.1, true, false, false, 0.1), Ok(FALL_DELAY));
        assert_eq!(fall_timer(0.1, true, false, true, 0.1), Ok(0.1));
        assert_eq!(fall_timer(0.1, false, false, true, 0.1), Ok(0.0));
        assert_eq!(fall_timer(0.1, true, true, true, 0.1), Ok(0.0));
        assert!(!fall_eligible(false, true, true, FALL_DELAY));
        assert!(!fall_eligible(true, true, false, FALL_DELAY));
        assert!(!fall_eligible(
            true,
            true,
            true,
            f32::from_bits(FALL_DELAY.to_bits() - 1)
        ));
        assert!(fall_eligible(true, true, true, FALL_DELAY));
        assert!(fall_timer(0.0, true, false, false, -1.0).is_err());
    }
    #[test]
    fn landing_requires_active_group_and_strict_source_threshold() {
        assert_eq!(landing_released(false, 1.0, true, 0.0), Ok(false));
        assert_eq!(landing_released(true, 0.0, true, 0.5), Ok(true));
        assert_eq!(landing_released(true, 0.5, false, 0.5), Ok(false));
        assert_eq!(landing_released(true, 0.5001, false, 0.5), Ok(true));
        assert_eq!(landing_released(true, 0.0, false, 0.0), Ok(false));
        assert_eq!(landing_released(true, 0.01, false, 0.0), Ok(true));
        assert!(landing_released(true, f32::NAN, true, 0.0).is_err());
    }
    #[test]
    fn support_retains_two_misses_and_launch_does_not_clear_it() {
        let mut support = Support::default();
        assert!(support.resolve(true));
        support.launch();
        assert!(support.supported && support.launch_motion);
        for misses in 1..=2 {
            assert!(!support.resolve(false));
            assert!(support.supported);
            assert_eq!(support.missed_contacts, misses);
        }
        assert!(!support.resolve(false));
        assert!(!support.supported);
        assert_eq!(support.missed_contacts, 2);
        assert!(support.resolve(true));
        assert!(support.supported && !support.launch_motion);
        assert_eq!(support.missed_contacts, 0);
        assert!(!support.previous_contact);
        support.resolve(true);
        assert!(support.previous_contact);
    }

    #[test]
    fn launch_grace_checks_prior_time_and_waits_for_refreshed_ground_marker() {
        let mut grace = LaunchGrace::default();
        grace.launch();
        assert_eq!(grace.update(false, 0.25), Ok(false));
        assert!(grace.active && grace.previous_active);
        assert_eq!(grace.elapsed, 0.25);
        assert_eq!(grace.update(true, 1.0), Ok(false));
        assert_eq!(grace.elapsed, 0.25);
        assert_eq!(grace.update(false, 0.0), Ok(true));
        assert!(!grace.active && grace.previous_active);
        assert_eq!(grace.update(false, 0.0), Ok(true));
        assert!(!grace.previous_active);
        let mut inactive = LaunchGrace::default();
        assert_eq!(inactive.update(false, 0.125), Ok(false));
        assert_eq!(inactive.elapsed, 0.125);
        grace.launch();
        let original = grace;
        assert!(grace.update(false, f32::NAN).is_err());
        assert_eq!(grace, original);
    }
    #[test]
    fn launch_preserves_momentum_and_air_control_has_strict_deadzone() {
        assert_eq!(
            add_launch(Vec3::new(2.0, -3.0, 4.0), 17.0),
            Ok(Vec3::new(2.0, 14.0, 4.0))
        );
        let old = Vec3::new(10.0, 17.0, 20.0);
        assert_eq!(
            air_control(old, Vec2::new(0.5, 0.0), 1.0, 0.1),
            Ok(Vec3::new(9.0, 17.0, 18.0))
        );
        assert_eq!(
            air_control(old, Vec2::X, 1.0, 0.1),
            Ok(Vec3::new(13.0, 17.0, 20.0))
        );
        assert_eq!(
            air_control(old, Vec2::ZERO, 1.0, 0.2),
            air_control(old, Vec2::ZERO, 1.0, 0.1)
        );
    }
    #[test]
    fn gravity_stages_are_separately_gated_and_exposed() {
        let both = free_air_vertical(17.0, 0.125, true, true).unwrap();
        let outer = free_air_vertical(17.0, 0.125, true, false).unwrap();
        let inner = free_air_vertical(17.0, 0.125, false, true).unwrap();
        assert_eq!(both.after_outer, outer.after_inner);
        assert!((both.after_inner - 13.325).abs() < 2e-6);
        assert!((inner.after_inner - 14.55).abs() < 2e-6);
        assert_eq!(both.displacement, Some(both.after_inner * 0.125));
        assert!(free_air_vertical(17.0, 0.0, true, true).is_err());
        let inactive = vertical_step(17.0, 0.125, true, false, true, false).unwrap();
        assert_eq!(inactive.displacement, None);
        assert_eq!(inactive.after_inner, inactive.after_wrapper);
        assert_eq!(inverse_timestep(0.0), Ok(1.0));
    }
}
