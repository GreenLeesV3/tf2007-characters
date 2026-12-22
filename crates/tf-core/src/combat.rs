//! Bounded neutral-physical-target melee subset, expressed in caller units.
//!
//! The measured contact gate is strict sphere overlap and targets remember four
//! accepted u16 hit serials. Damage here is the supplied impact damage multiplied
//! by supplied susceptibility. The caller owns health initialization and any death,
//! destruction, team/owner, precise-shape, recoil or impulse behavior. This module
//! is not the original creature combat state machine or a runtime parity oracle.

use glam::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HitHistory {
    ids: [u16; 4],
    len: usize,
}

impl HitHistory {
    /// Empty is a host initialization choice, not an assertion about native target
    /// construction. The caller may seed an explicitly known newest-first history.
    pub fn from_recent(newest_first: &[u16]) -> Result<Self, String> {
        if newest_first.len() > 4 {
            return Err("Neutral target hit history exceeds four entries".into());
        }
        let mut history = Self::default();
        history.ids[..newest_first.len()].copy_from_slice(newest_first);
        history.len = newest_first.len();
        Ok(history)
    }

    pub fn recent(&self) -> &[u16] {
        &self.ids[..self.len]
    }

    pub fn contains(&self, serial: u16) -> bool {
        self.recent().contains(&serial)
    }

    /// Record an accepted hit. Repeated IDs do not refresh their FIFO position.
    pub fn record_accepted(&mut self, serial: u16) -> bool {
        if self.contains(serial) {
            return false;
        }
        self.ids.copy_within(0..3, 1);
        self.ids[0] = serial;
        self.len = (self.len + 1).min(4);
        true
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SphereAttack {
    pub center: Vec3,
    pub radius: f32,
    pub damage: f32,
    /// The original activation identity is u16; generating it belongs to the
    /// activation controller, so this function never generates IDs per frame.
    pub serial: u16,
}

#[derive(Debug, Clone, PartialEq)]
pub struct NeutralTarget {
    pub center: Vec3,
    pub radius: f32,
    /// Caller-owned training-target health. No native starting HP is assumed.
    pub health: f32,
    pub susceptibility: f32,
    pub recent_hits: HitHistory,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HitOutcome {
    Outside,
    RepeatedSerial,
    /// Zero damage or zero susceptibility; no accepted-hit ID is recorded.
    NoDamage,
    Applied {
        damage: f32,
        health_before: f32,
        health_after: f32,
    },
}

fn sphere_valid(center: Vec3, radius: f32) -> Result<(), String> {
    if !center.is_finite() || !radius.is_finite() || radius < 0.0 {
        return Err("Sphere center/radius must be finite and radius nonnegative".into());
    }
    Ok(())
}

/// Exact tangency is outside. This is the measured narrow distance gate; the
/// original candidate query's minimum broadphase radius is not punch reach.
pub fn strict_sphere_overlap(
    a: Vec3,
    a_radius: f32,
    b: Vec3,
    b_radius: f32,
) -> Result<bool, String> {
    sphere_valid(a, a_radius)?;
    sphere_valid(b, b_radius)?;
    let distance_squared = (a - b).length_squared();
    let radius_sum = a_radius + b_radius;
    let threshold_squared = radius_sum * radius_sum;
    if !distance_squared.is_finite() || !threshold_squared.is_finite() {
        return Err("Sphere overlap arithmetic overflowed".into());
    }
    Ok(distance_squared < threshold_squared)
}

/// Apply only the ordinary positive neutral-target damage slice. No mutation is
/// committed on invalid inputs, misses, repeated serials or zero damage. Negative
/// susceptibility is an unimplemented native branch, not healing in this API.
pub fn hit_neutral_target(
    attack: &SphereAttack,
    target: &mut NeutralTarget,
) -> Result<HitOutcome, String> {
    if !attack.damage.is_finite() || attack.damage < 0.0 {
        return Err("Impact damage must be finite and nonnegative".into());
    }
    if !target.health.is_finite() {
        return Err("Caller target health must be finite".into());
    }
    if !target.susceptibility.is_finite() || target.susceptibility < 0.0 {
        return Err(
            "Negative/nonfinite susceptibility is outside the measured positive branch".into(),
        );
    }
    let damage = attack.damage * target.susceptibility;
    if !damage.is_finite() {
        return Err("Neutral target damage multiplication overflowed".into());
    }
    if !strict_sphere_overlap(attack.center, attack.radius, target.center, target.radius)? {
        return Ok(HitOutcome::Outside);
    }
    if target.recent_hits.contains(attack.serial) {
        return Ok(HitOutcome::RepeatedSerial);
    }
    if damage == 0.0 {
        return Ok(HitOutcome::NoDamage);
    }
    let health_before = target.health;
    let health_after = health_before - damage;
    if !health_after.is_finite() {
        return Err("Caller target health subtraction overflowed".into());
    }
    // The host may choose a health floor/destruction rule separately; silently
    // clamping here would invent behavior absent from this bounded specification.
    target.health = health_after;
    let inserted = target.recent_hits.record_accepted(attack.serial);
    debug_assert!(inserted);
    Ok(HitOutcome::Applied {
        damage,
        health_before,
        health_after,
    })
}

/// GENERAL SLAM slot (general-events.md 2, consumer 0x46cd0e..0x46cf7b): activated by the clip event,
/// fired once on the first grounded tick with the carrying bone at most 1.0 above the actor origin,
/// dropped after 60 ticks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlamSlot {
    pub severity: u8,
    pub fresh: bool,
    pub wait: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlamStep {
    Wait,
    Fire,
    Expired,
}

impl SlamSlot {
    /// The event number: 1 -> severity 1, 2 -> 2, anything else 0 (the shipped 4/5/6 are all MIN).
    pub fn new(number: f32) -> Self {
        let severity = match number as i32 {
            1 => 1,
            2 => 2,
            _ => 0,
        };
        Self { severity, fresh: true, wait: 0 }
    }

    /// One consumer tick: `bone_height` = the carrying bone's model-space height above the origin.
    pub fn tick(&mut self, airborne: bool, bone_height: f32) -> SlamStep {
        let old = self.wait;
        self.wait += 1;
        if old >= 60 {
            return SlamStep::Expired;
        }
        if self.fresh || airborne || bone_height > 1.0 {
            self.fresh = false;
            return SlamStep::Wait;
        }
        SlamStep::Fire
    }

    /// Area radius: 18, doubled at severity 2, times the actor scale.
    pub fn radius(&self, actor_scale: f32) -> f32 {
        18.0 * if self.severity == 2 { 2.0 } else { 1.0 } * actor_scale
    }

    pub fn impact(&self) -> &'static str {
        ["IMPACT_MELEESLAM_MIN", "IMPACT_MELEESLAM_MED", "IMPACT_MELEESLAM_MAX"][usize::from(self.severity.min(2))]
    }
}

/// Area-pass reach (0x507460): `d` = distance from the centre to the body's closest point, `body`
/// its bounding radius, `r` the pass radius. Some(falloff) when hit (falloff scales the push only).
pub fn area_reach(d: f32, body: f32, r: f32) -> Option<f32> {
    (d > 0.01 && d < body + r).then(|| 1.0 - d / (body + r))
}

#[cfg(test)]
mod tests {
    #[test]
    fn slam_waits_for_ground_and_bone_height_then_fires_once() {
        let mut s = super::SlamSlot::new(4.0);
        assert_eq!(s.severity, 0);
        assert_eq!(s.impact(), "IMPACT_MELEESLAM_MIN");
        assert_eq!(s.tick(false, 0.0), super::SlamStep::Wait); // fresh
        assert_eq!(s.tick(true, 0.0), super::SlamStep::Wait); // airborne
        assert_eq!(s.tick(false, 1.5), super::SlamStep::Wait); // bone too high
        assert_eq!(s.tick(false, 0.8), super::SlamStep::Fire);
        let mut late = super::SlamSlot::new(2.0);
        assert_eq!(late.radius(1.0), 36.0);
        for _ in 0..60 {
            assert_eq!(late.tick(true, 0.0), super::SlamStep::Wait);
        }
        assert_eq!(late.tick(false, 0.0), super::SlamStep::Expired);
        assert!(super::area_reach(5.0, 2.0, 18.0).is_some());
        assert!(super::area_reach(21.0, 2.0, 18.0).is_none());
        assert!(super::area_reach(0.0, 2.0, 18.0).is_none());
    }

    use super::*;

    fn target() -> NeutralTarget {
        NeutralTarget {
            center: Vec3::ZERO,
            radius: 1.0,
            health: 200.0,
            susceptibility: 1.0,
            recent_hits: HitHistory::default(),
        }
    }

    fn attack(serial: u16) -> SphereAttack {
        SphereAttack {
            center: Vec3::ZERO,
            radius: 2.5,
            damage: 50.0,
            serial,
        }
    }

    #[test]
    fn sphere_distance_gate_rejects_exact_boundary_and_zero_extent() {
        assert!(!strict_sphere_overlap(Vec3::ZERO, 2.5, Vec3::new(3.5, 0.0, 0.0), 1.0).unwrap());
        assert!(strict_sphere_overlap(Vec3::ZERO, 2.5, Vec3::new(3.499, 0.0, 0.0), 1.0).unwrap());
        assert!(!strict_sphere_overlap(Vec3::ZERO, 2.5, Vec3::new(3.501, 0.0, 0.0), 1.0).unwrap());
        assert!(!strict_sphere_overlap(Vec3::ZERO, 0.0, Vec3::ZERO, 0.0).unwrap());
    }

    #[test]
    fn same_activation_damages_once_and_misses_do_not_consume_identity() {
        let mut t = target();
        let a = attack(9);
        t.center = Vec3::splat(100.0);
        assert_eq!(hit_neutral_target(&a, &mut t).unwrap(), HitOutcome::Outside);
        assert!(t.recent_hits.recent().is_empty());
        t.center = Vec3::ZERO;
        assert_eq!(
            hit_neutral_target(&a, &mut t).unwrap(),
            HitOutcome::Applied {
                damage: 50.0,
                health_before: 200.0,
                health_after: 150.0
            }
        );
        assert_eq!(
            hit_neutral_target(&a, &mut t).unwrap(),
            HitOutcome::RepeatedSerial
        );
        assert_eq!(t.health, 150.0);
        assert_eq!(t.recent_hits.recent(), &[9]);
    }

    #[test]
    fn fifo_evicts_after_four_other_accepted_ids_without_refreshing_duplicates() {
        let mut t = target();
        for serial in [65535, 0, 1, 2] {
            assert!(matches!(
                hit_neutral_target(&attack(serial), &mut t).unwrap(),
                HitOutcome::Applied { .. }
            ));
        }
        assert_eq!(t.recent_hits.recent(), &[2, 1, 0, 65535]);
        assert_eq!(
            hit_neutral_target(&attack(65535), &mut t).unwrap(),
            HitOutcome::RepeatedSerial
        );
        assert_eq!(t.recent_hits.recent(), &[2, 1, 0, 65535]);
        hit_neutral_target(&attack(3), &mut t).unwrap();
        assert_eq!(t.recent_hits.recent(), &[3, 2, 1, 0]);
        assert!(matches!(
            hit_neutral_target(&attack(65535), &mut t).unwrap(),
            HitOutcome::Applied { .. }
        ));
    }

    #[test]
    fn caller_values_scale_damage_without_inventing_a_health_floor() {
        let mut t = target();
        t.health = 10.0;
        t.susceptibility = 0.5;
        assert_eq!(
            hit_neutral_target(&attack(1), &mut t).unwrap(),
            HitOutcome::Applied {
                damage: 25.0,
                health_before: 10.0,
                health_after: -15.0
            }
        );
        assert_eq!(t.health, -15.0);
    }

    #[test]
    fn zero_damage_is_explicit_and_does_not_enter_accepted_fifo() {
        let mut t = target();
        t.susceptibility = 0.0;
        assert_eq!(
            hit_neutral_target(&attack(4), &mut t).unwrap(),
            HitOutcome::NoDamage
        );
        assert_eq!(t.health, 200.0);
        assert!(t.recent_hits.recent().is_empty());
        t.susceptibility = 1.0;
        assert!(matches!(
            hit_neutral_target(&attack(4), &mut t).unwrap(),
            HitOutcome::Applied { .. }
        ));
    }

    #[test]
    fn invalid_inputs_fail_without_partial_damage_or_history_changes() {
        for (radius, damage) in [
            (-1.0, 50.0),
            (f32::INFINITY, 50.0),
            (2.5, f32::NAN),
            (2.5, -1.0),
        ] {
            let mut t = target();
            let before = t.clone();
            let mut a = attack(1);
            a.radius = radius;
            a.damage = damage;
            assert!(hit_neutral_target(&a, &mut t).is_err());
            assert_eq!(t, before);
        }
        let mut t = target();
        t.susceptibility = -1.0;
        let before = t.clone();
        assert!(hit_neutral_target(&attack(1), &mut t).is_err());
        assert_eq!(t, before);
        assert!(strict_sphere_overlap(Vec3::splat(f32::MAX), 1.0, Vec3::ZERO, 1.0).is_err());
        assert!(strict_sphere_overlap(Vec3::ZERO, f32::MAX, Vec3::ZERO, f32::MAX).is_err());
        assert!(HitHistory::from_recent(&[1, 2, 3, 4, 5]).is_err());
        assert_eq!(HitHistory::from_recent(&[8, 7]).unwrap().recent(), &[8, 7]);
    }
}
