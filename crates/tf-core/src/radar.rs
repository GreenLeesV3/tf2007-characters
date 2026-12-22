//! Radar blips (private hud-radar-nitro.md 2): zoom and range 0x480b50, the world -> radar mapping
//! 0x4a76c0 (camera-heading-up), the rim clamp and fade of AddBlip 0x4b5490, the icon scale and the
//! item placement shared by the four HUD item passes (94-pixel box inside the 110 x 110 windows).
use glam::{Vec2, Vec3};

/// Item box (0x6854fc): the range R maps to 47 virtual pixels from the window centre.
pub const BOX: f32 = 94.0;
/// Rim radius of a pinned (clampable) blip beyond R: 1.22 + 0.1 min(extra, 1) (0x68b094, 0x6810b4).
pub const RIM: f32 = 1.22;
/// Fade start for non-clampable blips (0x6838fc).
pub const FADE: f32 = 0.85;
/// Blips expire when not re-added for this long (0x6867e8).
pub const EXPIRE: f32 = 0.25;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Radar {
    /// [0x6b9598], initial 1.2.
    pub zoom: f32,
}

impl Default for Radar {
    fn default() -> Self {
        Self { zoom: 1.2 }
    }
}

impl Radar {
    /// 0x480b50: target 1.2 on foot, clamp(1.2 - 0.25 speed / 50, 0.95, 1.2) in vehicle form; zoom
    /// eases with k(3.333) (0.3 s half-life). Returns the range.
    pub fn tick(&mut self, vehicle: bool, speed: f32, dt: f32) -> f32 {
        let target = if vehicle { (1.2 - 0.25 * speed / 50.0).clamp(0.95, 1.2) } else { 1.2 };
        self.zoom += (target - self.zoom) * (1.0 - (-3.333 * dt).exp2());
        self.range()
    }

    /// R = (1.2 - zoom + 1) x 240: 240 on foot, up to 300 at 50+ u/s.
    pub fn range(&self) -> f32 {
        (2.2 - self.zoom) * 240.0
    }
}

/// Base icon scale (0x4b54b6): R / 240 up to 240, 1 - (R - 240) / 240 beyond (0.75 at R = 300).
pub fn icon_scale(range: f32) -> f32 {
    if range <= 240.0 { range / 240.0 } else { 1.0 - (range - 240.0) / 240.0 }
}

/// A placed blip: normalised position (x right, z up on the radar), alpha, pinned to the rim.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placed {
    pub n: Vec2,
    pub alpha: f32,
    pub clamped: bool,
}

/// 0x4a76c0 + AddBlip: `d` = target - player (world), `right` / `forward` = the render camera's
/// horizontal axes (camera-heading-up radar). Clampable blips beyond R are pinned at the rim (their
/// icon swaps to the `_clamped` form); non-clampable ones fade from 0.85 R and vanish at R.
pub fn place(d: Vec3, right: Vec3, forward: Vec3, range: f32, clampable: bool, extra: f32) -> Option<Placed> {
    let n = Vec2::new(d.dot(right), d.dot(forward)) / range;
    let len = Vec3::new(d.x, 0.0, d.z).length();
    if len >= range {
        if !clampable {
            return None;
        }
        let rim = RIM + 0.1 * extra.min(1.0);
        return Some(Placed { n: n.normalize_or_zero() * rim, alpha: 1.0, clamped: true });
    }
    let alpha = if clampable || len <= FADE * range { 1.0 } else { 1.0 - (len - FADE * range) / (range - FADE * range) };
    Some(Placed { n, alpha, clamped: false })
}

/// Item top-left inside its window (virtual pixels): x = (n.x + 1) 47 + (W - 94) / 2 - w pivot.x,
/// y = (1 - n.z) 47 + (H - 94) / 2 - h pivot.y.
pub fn pixel(n: Vec2, window: Vec2, size: Vec2, pivot: Vec2) -> Vec2 {
    Vec2::new((n.x + 1.0) * 0.5 * BOX + (window.x - BOX) / 2.0 - size.x * pivot.x, (1.0 - n.y) * 0.5 * BOX + (window.y - BOX) / 2.0 - size.y * pivot.y)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worked_numbers() {
        let (right, forward) = (Vec3::X, Vec3::NEG_Z);
        let mut r = Radar::default();
        assert_eq!(r.tick(false, 0.0, 1.0 / 60.0), 240.0);
        // An enemy 120 ahead: half the range, 23.5 px above the centre of a 110 window.
        let p = place(Vec3::new(0.0, 0.0, -120.0), right, forward, 240.0, true, 1.0).unwrap();
        let centre = pixel(p.n, Vec2::splat(110.0), Vec2::ZERO, Vec2::splat(0.5));
        assert!((centre - Vec2::new(55.0, 55.0 - 23.5)).length() < 1e-4, "{centre:?}");
        // 400 ahead: pinned at 1.22 + 0.1 (extra 1.0) = 1.32 -> 62.04 px from the centre.
        let p = place(Vec3::new(0.0, 0.0, -400.0), right, forward, 240.0, true, 1.0).unwrap();
        assert!(p.clamped && (p.n.y - 1.32).abs() < 1e-5);
        let c = pixel(p.n, Vec2::splat(110.0), Vec2::ZERO, Vec2::splat(0.5));
        assert!((55.0 - c.y - 62.04).abs() < 1e-3, "{c:?}");
        // Non-clampable: fades from 0.85 R, gone at R.
        assert_eq!(place(Vec3::new(0.0, 0.0, -240.0), right, forward, 240.0, false, 0.0), None);
        let f = place(Vec3::new(0.0, 0.0, -222.0), right, forward, 240.0, false, 0.0).unwrap();
        assert!((f.alpha - 0.5).abs() < 1e-4, "{}", f.alpha);
        // Zoomed out at 60 u/s: range 300, icons x 0.75.
        let mut r = Radar::default();
        for _ in 0..600 {
            r.tick(true, 60.0, 1.0 / 60.0);
        }
        assert!((r.range() - 300.0).abs() < 0.01 && (icon_scale(r.range()) - 0.75).abs() < 1e-4);
        // Right of the camera is right on the radar.
        let p = place(Vec3::new(60.0, 0.0, 0.0), right, forward, 240.0, true, 1.0).unwrap();
        assert!(p.n.x > 0.0 && p.n.y.abs() < 1e-6);
    }
}
