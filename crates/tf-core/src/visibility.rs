//! Sphere visibility test 0x50d0f0(position, radius, near, far) of the render camera (vehicle-effects.md 1.1 /
//! 2.1; REA decompile 2026-12-01). The result gates the vehicle visual passes: ground vehicles 0x444d70 write it
//! to vehicle+0x7e0 bit 4 (radius vehicle+0x5a0, near -5, far 250), air forms 0x442670 to A+0xa2c bit 3 (radius
//! A+0x980, near -5, far 1000).
//!
//! Two tests, either one passes [Observed]:
//! - A (frustum): the point in view space (matrix 0x6c1498; z = depth along the view) has
//!   `z - near + r >= 0` and `far - z + r >= 0`, and each of the four side-plane distances (plane set 0x6c1718
//!   through 0x55fc20) is `>= -r`.
//! - B (horizontal wedge): with the camera eye 0x2b675e0, forward 0x2b675d0 and right 0x2b675b0,
//!   `d = forward . (p - eye)` lies in `[near - r, far]` and `d * k >= |right . (p - eye)| - r`, k = the render
//!   camera's +0x254 (camera.md: tan(fov) / aspect x 0.5) [INFERRED here as the tangent of the horizontal
//!   half-angle, the value that makes B the horizontal slice of A].
//!
//! The four plane normals are taken as unit normals of the symmetric perspective frustum [INFERRED: 0x6c1718's
//! builder is unread].
use glam::Vec3;

/// The render camera as the test reads it (host-built, any consistent world frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    pub eye: Vec3,
    pub forward: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    /// Tangents of the vertical and horizontal half-angles.
    pub tan_half_v: f32,
    pub tan_half_h: f32,
}

impl View {
    /// From a symmetric perspective camera: vertical field of view (radians) and aspect (width / height).
    pub fn perspective(eye: Vec3, forward: Vec3, right: Vec3, up: Vec3, fov_v: f32, aspect: f32) -> Self {
        let tan_half_v = (fov_v * 0.5).tan();
        Self { eye, forward, right, up, tan_half_v, tan_half_h: tan_half_v * aspect }
    }
}

/// Ground vehicle radius vehicle+0x5a0 [Observed live 2026-12-01: BumbleBee's car 2.83188 = the length of its
/// physics half extents (0.9375, 0.5, 2.625)].
pub fn ground_radius(half_extents: [f32; 3]) -> f32 {
    let [x, y, z] = half_extents;
    (x * x + y * y + z * z).sqrt()
}

/// Air form radius A+0x980 [Observed live 2026-12-01: 10.392304 = |(6, 6, 6)| for both Blackout's helicopter and
/// Starscream's jet].
pub const AIR_RADIUS: f32 = 10.392_304;

/// Near / far distances passed by the ground (0x444dc5) and air (0x44269c) visual passes.
pub const GROUND_NEAR_FAR: (f32, f32) = (-5.0, 250.0);
pub const AIR_NEAR_FAR: (f32, f32) = (-5.0, 1000.0);

/// 0x50d0f0: true when the sphere (p, r) passes test A or test B.
pub fn on_screen(v: &View, p: Vec3, r: f32, near: f32, far: f32) -> bool {
    let rel = p - v.eye;
    let z = v.forward.dot(rel);
    let x = v.right.dot(rel);
    let y = v.up.dot(rel);
    // A: depth slab, then the four side planes (unit normals pointing inward).
    if z - near + r >= 0.0 && far - z + r >= 0.0 {
        let (ch, sh) = unit(v.tan_half_h);
        let (cv, sv) = unit(v.tan_half_v);
        let planes = [x * ch + z * sh, -x * ch + z * sh, y * cv + z * sv, -y * cv + z * sv];
        if planes.iter().all(|&d| d >= -r) {
            return true;
        }
    }
    // B: the horizontal wedge.
    let lo = near - r;
    lo <= z && z <= far && z * v.tan_half_h >= x.abs() - r
}

/// Result of the box test 0x5684c0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoxVisibility {
    Outside,
    Inside,
    Intersecting,
}

/// 0x5684c0(position, half extents, CutOff) [Observed, REND-6]: the render camera's six frustum planes (global plane
/// matrices 0x2b20fe0 / 0x2b21060, absolute normals 0x2b210b0 for the extents); for the call the far plane's
/// distance is replaced by `cut_off` (w - [0x2b675fc] + CutOff, restored after). Outside when any plane has
/// n . p + w < -(|n| . e); inside when every plane has n . p + w >= |n| . e; otherwise intersecting (the second pair
/// of plane sets 0x2b21020 / 0x2b210f0 decides that edge case; taken here as the same planes [INFERRED]). The
/// particle emitters pass extents (1, 1, 1). Plane normals are the unit normals of the symmetric perspective
/// frustum and `near` the camera's near distance [INFERRED: the plane builder is unread].
pub fn box_frustum(v: &View, p: Vec3, half: Vec3, near: f32, cut_off: f32) -> BoxVisibility {
    let rel = p - v.eye;
    let (ch, sh) = unit(v.tan_half_h);
    let (cv, sv) = unit(v.tan_half_v);
    // (normal, distance of the eye-relative point) per plane.
    let planes = [
        (v.right * ch + v.forward * sh, 0.0),
        (-v.right * ch + v.forward * sh, 0.0),
        (v.up * cv + v.forward * sv, 0.0),
        (-v.up * cv + v.forward * sv, 0.0),
        (v.forward, -near),
        (-v.forward, cut_off),
    ];
    let mut inside = true;
    for (n, w) in planes {
        let d = n.dot(rel) + w;
        let e = n.x.abs() * half.x + n.y.abs() * half.y + n.z.abs() * half.z;
        if d < -e {
            return BoxVisibility::Outside;
        }
        if d < e {
            inside = false;
        }
    }
    if inside { BoxVisibility::Inside } else { BoxVisibility::Intersecting }
}

/// Model-box cull 0x582d10(box min, box max, model matrix, far 0) [Observed, REND-7]: the eight corners of the box go
/// through the model x view matrix; each corner gets an outcode: depth below `near` (0x2b675f8) 0x20, beyond `far`
/// (0x2b67614 when set, else the camera far 0x2b675fc) 0x10, x beyond +-depth x the horizontal slope (0x2b59e40) 1 / 2,
/// y beyond +-depth x the vertical slope (0x2b67004) 8 / 4. Outside when one bit is common to all eight corners,
/// Inside when no corner has a bit, else Intersecting. `corners` are in the frame of `v`. [INFERRED: the two slopes
/// are the half-angle tangents.]
pub fn corners_frustum(v: &View, corners: &[Vec3; 8], near: f32, far: f32) -> BoxVisibility {
    let (mut all, mut any) = (0x3fu8, 0u8);
    for c in corners {
        let d = *c - v.eye;
        let (x, y, z) = (d.dot(v.right), d.dot(v.up), d.dot(v.forward));
        let mut code = 0u8;
        if z < near {
            code |= 0x20;
        }
        if far < z {
            code |= 0x10;
        }
        if x < -(z * v.tan_half_h) {
            code |= 1;
        }
        if z * v.tan_half_h < x {
            code |= 2;
        }
        if y < -(z * v.tan_half_v) {
            code |= 8;
        }
        if z * v.tan_half_v < y {
            code |= 4;
        }
        all &= code;
        any |= code;
    }
    if all != 0 {
        BoxVisibility::Outside
    } else if any == 0 {
        BoxVisibility::Inside
    } else {
        BoxVisibility::Intersecting
    }
}

/// (cos a, sin a) of the half-angle a whose tangent is t.
fn unit(t: f32) -> (f32, f32) {
    let n = (1.0 + t * t).sqrt();
    (1.0 / n, t / n)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view() -> View {
        View::perspective(Vec3::ZERO, Vec3::Z, Vec3::X, Vec3::Y, 60f32.to_radians(), 16.0 / 9.0)
    }

    #[test]
    fn model_box_cull() {
        let v = view();
        let box_at = |c: Vec3, h: f32| {
            let mut out = [Vec3::ZERO; 8];
            for (i, o) in out.iter_mut().enumerate() {
                let s = |b: usize| if i & b != 0 { h } else { -h };
                *o = c + Vec3::new(s(1), s(2), s(4));
            }
            out
        };
        assert_eq!(corners_frustum(&v, &box_at(Vec3::new(0.0, 0.0, 20.0), 1.0), 0.5, 100.0), BoxVisibility::Inside);
        assert_eq!(corners_frustum(&v, &box_at(Vec3::new(0.0, 0.0, 100.0), 1.0), 0.5, 100.0), BoxVisibility::Intersecting);
        assert_eq!(corners_frustum(&v, &box_at(Vec3::new(0.0, 0.0, -5.0), 1.0), 0.5, 100.0), BoxVisibility::Outside);
        // Off to the right: every corner past the right slope.
        assert_eq!(corners_frustum(&v, &box_at(Vec3::new(80.0, 0.0, 20.0), 1.0), 0.5, 100.0), BoxVisibility::Outside);
        // Straddling the left plane and behind the near plane on different corners, no common bit: drawn.
        assert_eq!(corners_frustum(&v, &box_at(Vec3::new(0.0, 0.0, 0.5), 2.0), 0.5, 100.0), BoxVisibility::Intersecting);
    }

    #[test]
    fn particle_box_gate() {
        let v = view();
        let one = Vec3::ONE;
        assert_eq!(box_frustum(&v, Vec3::new(0.0, 0.0, 20.0), one, 0.5, 100.0), BoxVisibility::Inside);
        assert_eq!(box_frustum(&v, Vec3::new(0.0, 0.0, 100.5), one, 0.5, 100.0), BoxVisibility::Intersecting);
        assert_eq!(box_frustum(&v, Vec3::new(0.0, 0.0, 102.0), one, 0.5, 100.0), BoxVisibility::Outside);
        assert_eq!(box_frustum(&v, Vec3::new(0.0, 0.0, -5.0), one, 0.5, 100.0), BoxVisibility::Outside);
        // Above the view: outside (the box test, unlike the vehicle wedge, has top and bottom planes).
        assert_eq!(box_frustum(&v, Vec3::new(0.0, 80.0, 20.0), one, 0.5, 100.0), BoxVisibility::Outside);
    }

    #[test]
    fn ground_radius_matches_the_live_bumblebee_value() {
        assert!((ground_radius([0.9375, 0.5, 2.625]) - 2.831_877_7).abs() < 1e-5);
    }

    #[test]
    fn in_front_behind_and_beside() {
        let v = view();
        let (n, f) = GROUND_NEAR_FAR;
        assert!(on_screen(&v, Vec3::new(0.0, 0.0, 20.0), 2.8, n, f));
        assert!(!on_screen(&v, Vec3::new(0.0, 0.0, -20.0), 2.8, n, f));
        // Just behind the eye the sphere still reaches into the frustum (side planes >= -r); 6 m back it does not.
        assert!(on_screen(&v, Vec3::new(0.0, 0.0, -1.0), 2.8, n, f));
        assert!(!on_screen(&v, Vec3::new(0.0, 0.0, -6.0), 2.8, n, f));
        // Far: 250 + r passes A only inside the planes.
        assert!(on_screen(&v, Vec3::new(0.0, 0.0, 252.0), 2.8, n, f));
        assert!(!on_screen(&v, Vec3::new(0.0, 0.0, 253.0), 2.8, n, f));
        // Well outside the horizontal half-angle.
        assert!(!on_screen(&v, Vec3::new(60.0, 0.0, 20.0), 2.8, n, f));
        // Above the view but inside the horizontal wedge: B passes (B ignores height).
        assert!(on_screen(&v, Vec3::new(0.0, 80.0, 20.0), 2.8, n, f));
    }
}
