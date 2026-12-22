//! Native character-controller movement step: capsule profile from TERRINFO, the two
//! gravity stages, displacement/inverse-dt conversion, host collision and support.
//! Geometry resolution is a host boundary. The native narrowphase is not ported yet;
//! `FlatFloor` reproduces measured flat-floor outcomes only and is a laboratory host.
use crate::traversal::{Support, inverse_timestep};
use glam::Vec3;

pub const DEFAULT_MARGIN: f32 = 0.2;
/// The physics epsilon global [0x6f349c] the resize subtracts: 0.01 in the executable image (the value
/// the native collision oracle ran with) and **0.05 in the running game**, written by the physics world
/// setup (0x50ac21 push 0x3d4ccccd -> 0x626360) before any character exists. Read live 2026-10-19:
/// BumbleBee's capsule is radius 1.65 / half-segment 0.45375, not 1.69 / 0.46475.
pub const IMAGE_EPSILON: f32 = f32::from_bits(0x3c23_d70a);
pub const GAME_EPSILON: f32 = f32::from_bits(0x3d4c_cccd);
/// Broadphase minimum-Y extension (controller+0x6c default).
pub const STEP_DOWN: f32 = -0.4;
/// Walkable-slope cosine stored by the native constructor (controller+0x70).
pub const SLOPE_THRESHOLD: f32 = 0.707_106_77;
pub const OUTER_GRAVITY: f32 = -9.8;
pub const INNER_GRAVITY: f32 = -19.6;
/// Native response loop 0x624390: the remaining displacement is swept only if its
/// squared length (x87 sum) is strictly greater than float32(1e-4); this is re-tested
/// at the start of every iteration. Velocity still integrates when nothing moves.
pub const MINIMUM_DISPLACEMENT_SQUARED: f32 = 1e-4;

/// Capsule profile written by the native resize from TERRINFO radius*SCALE and ratio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    pub radius: f32,
    pub half_segment: f32,
    /// Body centre height above the "foot"; includes the margin skin gap.
    pub center_offset: f32,
    pub margin: f32,
}

impl Profile {
    /// Every intermediate follows the native store points; the remaining arithmetic
    /// is exact in f64, so one rounding per store reproduces the x87 results.
    /// Resize 0x416b80 with the image's epsilon (the oracle environment).
    pub fn resize(scaled_radius: f32, ratio: f32, margin: f32) -> Result<Self, &'static str> {
        Self::resize_with(scaled_radius, ratio, margin, IMAGE_EPSILON)
    }

    /// Resize 0x416b80 as the running game does (epsilon 0.05).
    pub fn resize_in_game(scaled_radius: f32, ratio: f32, margin: f32) -> Result<Self, &'static str> {
        Self::resize_with(scaled_radius, ratio, margin, GAME_EPSILON)
    }

    /// r = R - (epsilon + margin + 0.1) (fld [0x6f349c], fadd margin, fadd 0.1, fsubr R).
    pub fn resize_with(scaled_radius: f32, ratio: f32, margin: f32, epsilon: f32) -> Result<Self, &'static str> {
        if !scaled_radius.is_finite() || !ratio.is_finite() || !margin.is_finite() {
            return Err("Invalid TERRINFO profile");
        }
        let reduction = f64::from(epsilon) + f64::from(margin) + f64::from(0.1f32);
        let radius = (f64::from(scaled_radius) - reduction) as f32;
        let height = ((f64::from(ratio) + 2.0) * f64::from(radius) * 0.75) as f32;
        let segment = (f64::from(height) - 2.0 * f64::from(radius)).max(0.0);
        let half_segment = (segment * 0.5) as f32;
        let center_offset = (f64::from((f64::from(height) * 0.5) as f32) + f64::from(margin)) as f32;
        let profile = Self {
            radius,
            half_segment,
            center_offset,
            margin,
        };
        if radius <= 0.0 || !center_offset.is_finite() {
            return Err("Degenerate TERRINFO capsule");
        }
        Ok(profile)
    }

    pub fn foot(&self, position: Vec3) -> f32 {
        position.y - self.center_offset
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resolution {
    pub position: Vec3,
    pub contact: bool,
}

/// Host collision boundary: resolve one proposed body-centre displacement.
/// `rising` is the controller launch-motion flag at query time.
pub trait CharacterWorld {
    fn resolve(
        &mut self,
        profile: &Profile,
        position: Vec3,
        displacement: Vec3,
        rising: bool,
    ) -> Result<Resolution, String>;
}

pub fn displacement_applies(displacement: Vec3) -> bool {
    let [x, y, z] = displacement.to_array().map(f64::from);
    (x * x + y * y) + z * z > f64::from(MINIMUM_DISPLACEMENT_SQUARED)
}

/// No geometry: the measured free-air path (minimum displacement still applies).
#[derive(Clone, Copy, Debug, Default)]
pub struct EmptyWorld;

impl CharacterWorld for EmptyWorld {
    fn resolve(&mut self, _: &Profile, position: Vec3, d: Vec3, _: bool) -> Result<Resolution, String> {
        Ok(Resolution {
            position: if displacement_applies(d) { position + d } else { position },
            contact: false,
        })
    }
}

/// LABORATORY host: an infinite horizontal plane reproducing the native solver's
/// measured flat-floor outcomes (collision-oracle.md): no contact while moving up;
/// landing clamps the foot to the plane; without launch motion the 0.4 step-down
/// band snaps to it even for sub-threshold moves; a capsule already inside its 0.2 skin
/// is not lifted (native depenetration restores only the bare radius); after floor
/// contact the planar slide remainder obeys the minimum-move rule on its own. Native
/// GJK edge residuals (~1e-3 just above the threshold, character-solver.md section 7),
/// slopes, walls, edges and the narrowphase are NOT represented.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlatFloor {
    pub height: f32,
}

impl CharacterWorld for FlatFloor {
    fn resolve(
        &mut self,
        profile: &Profile,
        position: Vec3,
        d: Vec3,
        rising: bool,
    ) -> Result<Resolution, String> {
        let free = if displacement_applies(d) { position + d } else { position };
        if d.y > 0.0 {
            return Ok(Resolution {
                position: free,
                contact: false,
            });
        }
        let rest = self.height + profile.center_offset;
        let before = position.y - rest;
        let after = free.y - rest;
        let inside = before < 0.0;
        let lands = !inside && after <= 0.0;
        let snaps = !inside && !rising && after <= -STEP_DOWN;
        if !(inside || lands || snaps) {
            return Ok(Resolution {
                position: free,
                contact: false,
            });
        }
        // The floor removes the vertical part; the planar remainder slides separately.
        let planar = Vec3::new(d.x, 0.0, d.z);
        let mut result = if displacement_applies(planar) { position + planar } else { position };
        result.y = if inside { position.y } else { rest };
        Ok(Resolution {
            position: result,
            contact: true,
        })
    }
}

/// Native flag bits at controller+0x7c, for traces and oracle comparison.
pub mod flags {
    pub const LAUNCH_MOTION: u32 = 0x1;
    pub const CONTACT: u32 = 0x4;
    pub const SUPPORT: u32 = 0x8;
    pub const PREVIOUS_CONTACT: u32 = 0x10;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Controller {
    pub profile: Profile,
    /// Body centre (controller+0x50).
    pub position: Vec3,
    /// Actor velocity (actor+0x810 == controller+0x10).
    pub velocity: Vec3,
    /// Physics body velocity, written from the solver result.
    pub body_velocity: Vec3,
    pub support: Support,
    /// Body gravity enable (body+0x2a bit 0x4); cleared by a nonzero correction.
    pub body_gravity: bool,
    /// Actor gravity `A+0x4ec` used by the outer stage (0x406a08); -9.8 from the actor setup
    /// (0x4708db), scaled by the jump slam.
    pub gravity: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepReport {
    pub after_outer_y: f32,
    pub after_wrapper_y: f32,
    pub displacement: Vec3,
    pub contact: bool,
}

impl Controller {
    pub fn new(profile: Profile, foot: Vec3) -> Self {
        Self {
            profile,
            position: Vec3::new(foot.x, (f64::from(foot.y) + f64::from(profile.center_offset)) as f32, foot.z),
            velocity: Vec3::ZERO,
            body_velocity: Vec3::ZERO,
            support: Support::default(),
            body_gravity: true,
            gravity: OUTER_GRAVITY,
        }
    }

    pub fn foot(&self) -> Vec3 {
        Vec3::new(self.position.x, self.profile.foot(self.position), self.position.z)
    }

    pub fn flag_bits(&self) -> u32 {
        let s = &self.support;
        (s.launch_motion as u32) * flags::LAUNCH_MOTION
            | (s.current_contact as u32) * flags::CONTACT
            | (s.supported as u32) * flags::SUPPORT
            | (s.previous_contact as u32) * flags::PREVIOUS_CONTACT
    }

    /// One ordinary movement update. The caller has already written planar actor
    /// velocity (ground seek or air control) and supplies extra displacement such as
    /// root motion. Order: outer gravity, velocity*dt (+extra), inverse-dt wrapper,
    /// inner gravity unless current contact, displacement, host resolution, support,
    /// then actor X/Z velocity restored while the solver's Y is kept.
    pub fn step(
        &mut self,
        world: &mut impl CharacterWorld,
        dt: f32,
        extra_displacement: Vec3,
    ) -> Result<StepReport, String> {
        if !dt.is_finite() || dt <= 0.0 || !self.velocity.is_finite() || !extra_displacement.is_finite() {
            return Err("Invalid controller step".into());
        }
        let saved = self.velocity;
        let mut actor = self.velocity;
        if self.body_gravity {
            actor.y = (f64::from(actor.y) + f64::from(dt) * f64::from(self.gravity)) as f32;
        }
        let after_outer_y = actor.y;
        let proposed = actor * dt + extra_displacement;
        let inverse = inverse_timestep(dt)?;
        let mut velocity = proposed * inverse;
        let after_wrapper_y = velocity.y;
        if self.body_gravity && !self.support.current_contact {
            velocity.y = (f64::from(velocity.y) + f64::from(dt) * f64::from(INNER_GRAVITY)) as f32;
        }
        let displacement = velocity * dt;
        let resolution = world.resolve(&self.profile, self.position, displacement, self.support.launch_motion)?;
        if !resolution.position.is_finite() {
            return Err("Host returned a non-finite position".into());
        }
        self.position = resolution.position;
        if self.support.resolve(resolution.contact) {
            velocity.y = 0.0;
        }
        if !velocity.is_finite() {
            return Err("Controller velocity overflow".into());
        }
        self.body_velocity = velocity;
        self.velocity = Vec3::new(saved.x, velocity.y, saved.z);
        Ok(StepReport {
            after_outer_y,
            after_wrapper_y,
            displacement,
            contact: resolution.contact,
        })
    }
}

/// Contact friction scale of the actor mover (0x6810b8).
pub const CONTACT_FRICTION_SCALE: f32 = 0.2;
/// Smallest tangential speed the friction acts on (0x67c384).
pub const CONTACT_FRICTION_MIN_SPEED: f32 = 0.01;
/// Per-actor friction `A+0x50c` (init 0x470993): 0.2 for every actor except Starscream.
pub const ACTOR_FRICTION: f32 = 0.2;
/// Starscream's `A+0x50c` (0x470f0f).
pub const STARSCREAM_FRICTION: f32 = 3.0;

/// The ground-contact friction the actor mover rate 0x4069c0 applies after its velocity seek on every frame with
/// ground support (`A+0x87c & 8`) [Observed, 0x406b3d..0x406c41]: n = the support normal `A+0xa70`, d = v.n; only
/// while moving into the ground (d < 0) the tangential part t = v - n d (length L > 0.01) loses
/// min(L, |d| x friction x 0.2). Per frame, not scaled by dt (the port applies it once per 60 Hz tick). This is
/// what slows a runner going uphill (live: 15.5 m/s while circling up a gentle rise vs 15.8 on the flat).
pub fn contact_friction(velocity: Vec3, normal: Vec3, friction: f32) -> Vec3 {
    let d = velocity.dot(normal);
    if d >= 0.0 {
        return velocity;
    }
    let t = velocity - normal * d;
    let l = t.length();
    if l <= CONTACT_FRICTION_MIN_SPEED {
        return velocity;
    }
    velocity - t / l * l.min(-d * friction * CONTACT_FRICTION_SCALE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_friction_only_into_the_ground() {
        // Flat ground and moving away from a slope: untouched.
        let v = Vec3::new(0.0, 0.0, 16.0);
        assert_eq!(contact_friction(v, Vec3::Y, ACTOR_FRICTION), v);
        let down = Vec3::new(0.0, 0.966, 0.259); // a 15 deg slope falling away along +z
        assert_eq!(contact_friction(v, down, ACTOR_FRICTION), v);
        // Uphill (normal leaning back against the motion): d = -16 sin 15 = -4.14, loss 4.14 x 0.2 x 0.2 = 0.166
        // along the tangent t = v - n d.
        let up = Vec3::new(0.0, 0.966, -0.259);
        let out = contact_friction(v, up, ACTOR_FRICTION);
        let d = v.dot(up);
        let t = v - up * d;
        let expect = v - t.normalize() * (-d * 0.04);
        assert!((out - expect).length() < 1e-5, "{out} vs {expect}");
        assert!((v.length() - out.length() - 0.166).abs() < 0.01, "{}", out.length());
        // Starscream (3.0) loses 15 x as much, capped at the whole tangential speed.
        let s = contact_friction(v, up, STARSCREAM_FRICTION);
        assert!((v - s).length() > 2.4);
        let steep = Vec3::new(0.0, 0.2, -0.98);
        let stop = contact_friction(v, steep, 1e3);
        assert!((stop - steep * v.dot(steep)).length() < 1e-4);
    }

    #[test]
    fn in_game_capsule_matches_live() {
        // Live BumbleBee (TERRINFO 2.0 1.4, margin 0.2): shape radius 1.65, half-segment 0.45375,
        // centre 2.30375 above the model root.
        let p = Profile::resize_in_game(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        assert!((p.radius - 1.65).abs() < 1e-6 && (p.half_segment - 0.45375).abs() < 1e-6, "{p:?}");
        assert!((p.center_offset - 2.30375).abs() < 1e-5, "{p:?}");
    }

    fn bumblebee() -> Profile {
        Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap()
    }

    #[test]
    fn resize_matches_native_profile_bits() {
        let p = bumblebee();
        assert_eq!(p.radius.to_bits(), 1.689_999_9_f32.to_bits());
        assert_eq!(p.half_segment, 0.464_749_93);
        assert_eq!(p.center_offset, 2.354_749_9);
        assert!(Profile::resize(0.3, 1.0, DEFAULT_MARGIN).is_err());
    }

    #[test]
    fn free_air_applies_both_gravities_and_keeps_planar_velocity() {
        let mut c = Controller::new(bumblebee(), Vec3::ZERO);
        c.velocity = Vec3::new(5.0, 17.0, -3.0);
        c.support.launch();
        let r = c.step(&mut EmptyWorld, 1.0 / 60.0, Vec3::ZERO).unwrap();
        assert!((r.after_outer_y - 16.836_67).abs() < 1e-5);
        assert!((c.velocity.y - 16.51).abs() < 1e-5);
        assert_eq!((c.velocity.x, c.velocity.z), (5.0, -3.0));
        assert!(!r.contact && c.support.launch_motion);
    }

    #[test]
    fn sub_threshold_moves_are_dropped_but_snap_still_lands() {
        let mut c = Controller::new(bumblebee(), Vec3::new(0.0, 3.0, 0.0));
        let start = c.position;
        c.step(&mut FlatFloor::default(), 1.0 / 60.0, Vec3::ZERO).unwrap();
        assert_eq!(c.position, start);
        assert!(c.velocity.y < 0.0);
        let mut hover = Controller::new(bumblebee(), Vec3::new(0.0, 0.3, 0.0));
        hover.step(&mut FlatFloor::default(), 1.0 / 60.0, Vec3::ZERO).unwrap();
        assert_eq!(hover.foot().y, 0.0);
        assert_eq!(hover.flag_bits(), flags::CONTACT | flags::SUPPORT);
        hover.step(&mut FlatFloor::default(), 1.0 / 60.0, Vec3::ZERO).unwrap();
        assert_eq!(
            hover.flag_bits(),
            flags::CONTACT | flags::SUPPORT | flags::PREVIOUS_CONTACT
        );
        assert_eq!(hover.velocity, Vec3::ZERO);
    }

    #[test]
    fn rising_capsule_never_takes_floor_contact() {
        let mut c = Controller::new(bumblebee(), Vec3::ZERO);
        c.velocity.y = 17.0;
        c.support.launch();
        c.step(&mut FlatFloor::default(), 1.0 / 60.0, Vec3::ZERO).unwrap();
        assert!(!c.support.current_contact && c.foot().y > 0.0);
    }
}
