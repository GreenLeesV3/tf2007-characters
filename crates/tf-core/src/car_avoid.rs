//! AI car avoidance 0x429bc0 (forward sweep 0x4190f0, side probe 0x418fd0), run by the driver frame 0x45e3d0 after the
//! CarDrive template copy and before stop-for-lights (research/notes/ai-vehicles.md 2.2 step 5 and 2.4) [Observed
//! listing unless tagged]. Engine-free: the host answers the two sweeps (the entity manager `[0x77061c]`, collision
//! category 1 = mask 2, own body excluded). All vectors are in the car's (native) space.

use glam::Vec3;

/// Forward sweep length and the gather radius around the car (0x4190f0).
pub const SWEEP_LENGTH: f32 = 20.0;
/// Clamp of the smoothed steer angle used to aim the sweep (degrees).
pub const SWEEP_MAX_ANGLE: f32 = 35.0;
/// Face-on hit: stop this far short of the hit point; full speed from 30 m (0x653180((d - 10) * 0.05, 0, 1)).
pub const BRAKE_SHORT: f32 = 10.0;
pub const BRAKE_RAMP: f32 = 0.05;
/// `dir . normal` below this is a face-on hit.
pub const FACE_ON: f32 = -0.9;
/// Relative forward velocity below this is separating.
pub const SEPARATING: f32 = -0.1;
/// Glancing hit: side target = +-(hit radius + this).
pub const SIDE_CLEARANCE: f32 = 4.0;
/// Offset filter rates (per second): growing toward a larger target, shrinking otherwise; the separating decay
/// is a fixed fraction per frame.
pub const GROW_RATE: f32 = 10.0;
pub const SHRINK_RATE: f32 = 0.3;
pub const SEPARATING_DECAY: f32 = 0.01;
/// Side probe 0x418fd0: only when |v| >= this; the steer must exceed +-2 degrees; 2 m long; a hit pushes -5 * side.
pub const SIDE_PROBE_MIN_SPEED: f32 = 0.05;
pub const SIDE_PROBE_STEER: f32 = 2.0;
pub const SIDE_PROBE_LENGTH: f32 = 2.0;
pub const SIDE_PROBE_PUSH: f32 = 5.0;

/// Driver state D+0x50 / +0x54 / +0x58.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AvoidState {
    /// D+0x54: lateral offset of the aim point along the car's right axis (m).
    pub offset: f32,
    /// D+0x58: smoothed AI steer angle (degrees).
    pub steer: f32,
    /// D+0x50: cleared every frame.
    pub d50: f32,
}

/// One forward-sweep hit (record `[0x77061c]+0x90`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepHit {
    pub point: Vec3,
    pub normal: Vec3,
    pub distance: f32,
    /// Hit object radius (+0x24).
    pub radius: f32,
    /// The hit object's body velocity when its type byte +0x22 is 4 (a physics body), else None (0x418f80).
    pub velocity: Option<Vec3>,
}

/// The car as the avoidance reads it: frame F (re-orthonormalised car matrix), body velocity C+0xc0, the AI steer
/// C+0x130 and the reverse-escape mode C+0x3d2 & 0x10.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarView {
    pub position: Vec3,
    pub right: Vec3,
    pub forward: Vec3,
    pub velocity: Vec3,
    pub steer: f32,
    pub reversing: bool,
}

/// The input-block fields the avoidance may write (goal +0x00, arrival +0x10, max speed +0x20, drive gain +0x24,
/// AI flags +0x34).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aim {
    pub goal: Vec3,
    pub arrival: Vec3,
    pub max_speed: f32,
    pub drive_gain: f32,
    pub ai_flags: u32,
}

/// What the frame did (for counters and tests).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outcome {
    /// No forward hit: the offset relaxes toward 0.
    Clear,
    /// Separating from the hit object: offset decays 1 % (reverse mode: nothing else this frame).
    Separating,
    /// Face-on: aim at the hit point and brake to stop 10 m short; no lateral shift.
    Brake,
    /// Glancing: steer around it by +-(r + 4).
    Glancing,
}

fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// The sweep direction: F.forward turned toward F.right by the clamped smoothed steer (positive = right, the
/// sign convention of the steering law 2.3) [INFERRED rotation sense].
pub fn sweep_direction(car: &CarView, steer: f32) -> Vec3 {
    let a = steer.clamp(-SWEEP_MAX_ANGLE, SWEEP_MAX_ANGLE).to_radians();
    (car.forward * a.cos() + car.right * a.sin()).normalize_or(car.forward)
}

/// One driver frame of avoidance. `sweep(origin, dir, length)` is the forward sweep (nearest hit), `probe(origin,
/// dir, length)` the side probe (any hit).
pub fn avoid(
    state: &mut AvoidState,
    aim: &mut Aim,
    car: &CarView,
    dt: f32,
    mut sweep: impl FnMut(Vec3, Vec3, f32) -> Option<SweepHit>,
    mut probe: impl FnMut(Vec3, Vec3, f32) -> bool,
) -> Outcome {
    state.d50 = 0.0;
    state.steer += (car.steer - state.steer) * dt.clamp(0.0, 1.0);
    let dir = sweep_direction(car, state.steer);
    let mut target = 0.0;
    let mut outcome = Outcome::Clear;
    let mut filter = true;
    if let Some(hit) = sweep(car.position, dir, SWEEP_LENGTH) {
        let relative = car.velocity - hit.velocity.unwrap_or(Vec3::ZERO);
        if relative.dot(car.forward) < SEPARATING {
            if car.reversing {
                return Outcome::Separating;
            }
            state.offset = lerp(state.offset, 0.0, SEPARATING_DECAY);
            outcome = Outcome::Separating;
            filter = false;
        } else if dir.dot(hit.normal) < FACE_ON {
            aim.goal = hit.point;
            aim.arrival = hit.point;
            aim.drive_gain = 1.0;
            aim.ai_flags |= 8;
            aim.max_speed *= ((hit.distance - BRAKE_SHORT) * BRAKE_RAMP).clamp(0.0, 1.0);
            return Outcome::Brake;
        } else {
            aim.drive_gain = 1.0;
            let side = hit.radius + SIDE_CLEARANCE;
            target = if hit.normal.dot(car.right) > 0.0 { side } else { -side };
            outcome = Outcome::Glancing;
        }
    }
    if filter {
        let rate = if target.abs() > state.offset.abs() { GROW_RATE } else { SHRINK_RATE };
        state.offset = lerp(state.offset, target, rate * dt);
    }
    if car.velocity.length() >= SIDE_PROBE_MIN_SPEED {
        let side = if car.steer > SIDE_PROBE_STEER {
            1.0
        } else if car.steer < -SIDE_PROBE_STEER {
            -1.0
        } else {
            0.0
        };
        // Observed `min` (asymmetric for side = -1, likely a game bug, kept).
        if side != 0.0 && probe(car.position, car.right * side, SIDE_PROBE_LENGTH) {
            state.offset = state.offset.min(-SIDE_PROBE_PUSH * side);
        }
    }
    aim.goal += car.right * state.offset;
    aim.arrival += car.right * state.offset;
    outcome
}

/// Host helper: the nearest hit of a ray against category-1 sphere proxies `(centre, radius, body velocity)`, in the
/// horizontal plane [LAB: 0x4f7e70's exact proxy test is not decoded; the horizontal disc test keeps the hit
/// independent of the proxy centre height].
pub fn sweep_spheres(origin: Vec3, dir: Vec3, length: f32, proxies: &[(Vec3, f32, Option<Vec3>)]) -> Option<SweepHit> {
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    let d = flat(dir).normalize_or_zero();
    if d == Vec3::ZERO {
        return None;
    }
    let o = flat(origin);
    let mut best: Option<SweepHit> = None;
    for &(centre, radius, velocity) in proxies {
        let c = flat(centre);
        let m = o - c;
        let b = m.dot(d);
        let cc = m.length_squared() - radius * radius;
        let t = if cc <= 0.0 {
            0.0
        } else {
            let disc = b * b - cc;
            if b > 0.0 || disc < 0.0 {
                continue;
            }
            -b - disc.sqrt()
        };
        if t > length || best.is_some_and(|h| h.distance <= t) {
            continue;
        }
        let point = o + d * t;
        let normal = (point - c).normalize_or(-d);
        best = Some(SweepHit { point: Vec3::new(point.x, origin.y, point.z), normal, distance: t, radius, velocity });
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(steer: f32, v: f32) -> CarView {
        CarView { position: Vec3::ZERO, right: Vec3::X, forward: Vec3::Z, velocity: Vec3::Z * v, steer, reversing: false }
    }

    fn aim() -> Aim {
        Aim { goal: Vec3::new(0.0, 0.0, 100.0), arrival: Vec3::new(0.0, 0.0, 101.0), max_speed: 40.0, drive_gain: 0.2, ai_flags: 1 }
    }

    #[test]
    fn face_on_hit_brakes_ten_metres_short() {
        let mut s = AvoidState::default();
        let mut a = aim();
        let proxies = [(Vec3::new(0.0, 0.0, 21.0), 1.0, None)];
        let out = avoid(&mut s, &mut a, &car(0.0, 10.0), 1.0 / 60.0, |o, d, l| sweep_spheres(o, d, l, &proxies), |_, _, _| false);
        assert_eq!(out, Outcome::Brake);
        assert!((a.goal - Vec3::new(0.0, 0.0, 20.0)).length() < 1e-4);
        assert_eq!(a.arrival, a.goal);
        assert_eq!(a.drive_gain, 1.0);
        assert_eq!(a.ai_flags, 9);
        // (20 - 10) * 0.05 = 0.5 of the speed.
        assert!((a.max_speed - 20.0).abs() < 1e-3);
        assert_eq!(s.offset, 0.0);
    }

    #[test]
    fn glancing_hit_grows_offset_away_from_the_normal_side() {
        let mut s = AvoidState::default();
        let mut a = aim();
        // Proxy left of the path: the ray grazes its right side, normal toward +right.
        let proxies = [(Vec3::new(-1.5, 0.0, 15.0), 2.0, None)];
        let out = avoid(&mut s, &mut a, &car(0.0, 10.0), 1.0 / 60.0, |o, d, l| sweep_spheres(o, d, l, &proxies), |_, _, _| false);
        assert_eq!(out, Outcome::Glancing);
        let want = lerp(0.0, 6.0, GROW_RATE / 60.0);
        assert!((s.offset - want).abs() < 1e-5, "{}", s.offset);
        assert!((a.goal.x - want).abs() < 1e-5);
        assert_eq!(a.drive_gain, 1.0);
    }

    #[test]
    fn separating_decays_and_reverse_returns() {
        let mut s = AvoidState { offset: 4.0, ..Default::default() };
        let mut a = aim();
        let proxies = [(Vec3::new(-1.5, 0.0, 15.0), 2.0, Some(Vec3::Z * 20.0))];
        let out = avoid(&mut s, &mut a, &car(0.0, 10.0), 1.0 / 60.0, |o, d, l| sweep_spheres(o, d, l, &proxies), |_, _, _| false);
        assert_eq!(out, Outcome::Separating);
        assert!((s.offset - 3.96).abs() < 1e-5);
        let mut r = car(0.0, 10.0);
        r.reversing = true;
        let before = aim();
        let mut a = aim();
        assert_eq!(avoid(&mut s, &mut a, &r, 1.0 / 60.0, |o, d, l| sweep_spheres(o, d, l, &proxies), |_, _, _| false), Outcome::Separating);
        assert_eq!(a, before);
    }

    #[test]
    fn clear_relaxes_and_side_probe_uses_min() {
        let mut s = AvoidState { offset: 2.0, ..Default::default() };
        let mut a = aim();
        let out = avoid(&mut s, &mut a, &car(10.0, 10.0), 1.0 / 60.0, |_, _, _| None, |_, d, _| d.x > 0.0);
        assert_eq!(out, Outcome::Clear);
        // Shrink 0.3 / s, then the right probe hits: min(offset, -5).
        assert_eq!(s.offset, -5.0);
        let mut s = AvoidState { offset: 2.0, ..Default::default() };
        avoid(&mut s, &mut a, &car(-10.0, 10.0), 1.0 / 60.0, |_, _, _| None, |_, d, _| d.x < 0.0);
        // Left probe: min(offset, +5) keeps the smaller current offset (the asymmetry).
        assert!((s.offset - lerp(2.0, 0.0, SHRINK_RATE / 60.0)).abs() < 1e-6);
    }

    #[test]
    fn sweep_aims_with_the_smoothed_clamped_steer() {
        let mut s = AvoidState { steer: 50.0, ..Default::default() };
        let mut a = aim();
        let mut seen = Vec3::ZERO;
        avoid(&mut s, &mut a, &car(50.0, 0.0), 1.0 / 60.0, |_, d, _| { seen = d; None }, |_, _, _| false);
        assert!((seen.x - 35f32.to_radians().sin()).abs() < 1e-5);
        assert_eq!(s.steer, 50.0);
    }
}
