//! Building-damage requests (COMB-29): the character side of the native scenery damage.
//!
//! Natively every request is a 0x4f9bf0 explosion record handed to 0x50a3b0, which walks the active building
//! list and calls the geometric blast test 0x5098c0 per building (level side, LEVEL-1). The character only builds
//! the record; this module builds it exactly as each call site does, so a host with buildings can apply it.
//!
//! Record fields that 0x50a3b0 / 0x5098c0 read (by native offset):
//! centre +0x00, radius min +0x40 / max +0x44, damage start +0x48 / end +0x4c, word +0x60 (MaxBuildingDamage,
//! default 0xffff), word +0x62 (default 0xffff), serial +0x68, player flag +0x78 (== 1). 0x50a3b0 returns at once
//! when +0x84 == 4 or radius min >= radius max.

use glam::Vec3;

/// One request, by role, with the native field it fills.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BuildingDamage {
    /// +0x00: the blast centre (the caller's frame).
    pub centre: Vec3,
    /// +0x40.
    pub radius_min: f32,
    /// +0x44.
    pub radius_max: f32,
    /// +0x48: damage at radius min.
    pub damage_start: f32,
    /// +0x4c: damage at radius max.
    pub damage_end: f32,
    /// +0x60 word: MaxBuildingDamage (0xffff = no cap).
    pub max_damage: u16,
    /// +0x62 word: the melee building level (1 for rows 0..4, row - 4 for rows 5..8), else 0xffff.
    pub level: u16,
    /// +0x68: the request serial (melee: the hit serial byte; explosions and impacts: the global counter
    /// [0x770748] post-incremented; blade tip: 0).
    pub serial: u32,
    /// +0x78 == 1: the request comes from the player (melee: A+0x62c bit 14; explosions: team class 1).
    pub player: bool,
    /// Which call site made it.
    pub source: Source,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Source {
    /// Melee request with building row +0xa8 != -1 (0x446a85..0x446ce0), one per centre.
    Melee,
    /// Explosion apply 0x505810 (0x505b9a..0x505bc5).
    Explosion,
    /// Helicopter blade tip while the strike timer runs (0x42b77f..0x42b79d).
    BladeTip,
    /// Entity impact 0x50a620 -> 0x50a560 (closing speed >= 10).
    Impact,
}

impl Source {
    pub fn name(self) -> &'static str {
        match self {
            Source::Melee => "melee",
            Source::Explosion => "explosion",
            Source::BladeTip => "blade_tip",
            Source::Impact => "impact",
        }
    }
}

/// Melee building rows (f:0x6b4598, stride 16): (unused arg2, radius max, damage start, damage end) [Observed].
pub const MELEE_ROWS: [[f32; 4]; 9] = [
    [0.25, 3.0, 0.7, 0.25],
    [0.25, 3.0, 0.75, 0.3],
    [0.25, 3.0, 0.8, 0.35],
    [0.25, 3.0, 0.85, 0.4],
    [0.5, 5.0, 0.9, 0.45],
    [0.5, 7.0, 0.95, 0.5],
    [0.25, 3.0, 1.0, 0.55],
    [0.25, 7.0, 1.0, 0.25],
    [0.25, 8.0, 1.0, 5.0],
];

/// The building row of the floor slam (0x46cf73.. request +0xa8 = 6).
pub const SLAM_ROW: i32 = 6;

/// Melee requests 0x4466e0 step 9 [Observed]: with building row `row` (request +0xa8; -1 = none, rows outside
/// 0..8 make nothing), one request per centre through 0x50a840(centre, col0, Rmax, start, end, serial byte, -1,
/// level, player). The radius is the row's, not the hit sphere's (no actor scale).
pub fn melee(row: i32, centres: impl IntoIterator<Item = Vec3>, serial: u16, player: bool) -> Vec<BuildingDamage> {
    if !(0..9).contains(&row) {
        return Vec::new();
    }
    let level = if row < 5 { 1 } else { row - 4 } as u16;
    let r = MELEE_ROWS[row as usize];
    centres
        .into_iter()
        .map(|centre| BuildingDamage {
            centre,
            radius_min: 0.0,
            radius_max: r[1],
            damage_start: r[2],
            damage_end: r[3],
            max_damage: 0xffff,
            level,
            serial: u32::from(serial & 0xff),
            player,
            source: Source::Melee,
        })
        .collect()
}

/// The explosion.cfg building numbers of one EFX record, as the request fill 0x4f9e30 reads them.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ExplosionNumbers {
    /// Record +0x148 Radius.
    pub radius: f32,
    /// +0x14c / +0x150 BuildingRadiusMinScale / MaxScale.
    pub min_scale: f32,
    pub max_scale: f32,
    /// +0x154 BuildingRadiusMinMax.
    pub min_max: f32,
    /// +0x158 / +0x15c BuildingRadiusMin / Max.
    pub radius_min: f32,
    pub radius_max: f32,
    /// +0x160 / +0x164.
    pub damage_start: f32,
    pub damage_end: f32,
    /// +0x17c MaxBuildingDamage (low word).
    pub max_damage: i32,
}

impl ExplosionNumbers {
    /// Getter 0x50c3b0: scale > 0 -> Radius x MaxScale, else BuildingRadiusMax.
    pub fn request_radius_max(&self) -> f32 {
        if self.max_scale > 0.0 { self.radius * self.max_scale } else { self.radius_max }
    }
    /// Getter 0x50c360: scale > 0 -> min(Radius x MinScale, MinMax), else BuildingRadiusMin. (0x505810 overwrites
    /// the request's min with 0 before 0x50a3b0, so this only matters to other readers.)
    pub fn request_radius_min(&self) -> f32 {
        if self.min_scale > 0.0 {
            let v = self.radius * self.min_scale;
            if v > self.min_max { self.min_max } else { v }
        } else {
            self.radius_min
        }
    }
}

/// Explosion apply 0x505810 [Observed]: only when Force > 0 (0x505a63 gate around the decal, area pass and this)
/// and radius max > 0 (0x505b9a); radius min forced to 0; serial from the global counter. `None` when it does not
/// run. Requests without an EFX block keep the 0x4f9bf0 defaults (max 5.0, start 1.0, end 0.25, word 0xffff).
pub fn explosion(centre: Vec3, force: f32, numbers: Option<&ExplosionNumbers>, team: u32, serial: &mut u32) -> Option<BuildingDamage> {
    let (radius_max, damage_start, damage_end, max_damage) = match numbers {
        Some(n) => (n.request_radius_max(), n.damage_start, n.damage_end, n.max_damage as u16),
        None => (5.0, 1.0, 0.25, 0xffff),
    };
    if !(force > 0.0) || !(radius_max > 0.0) {
        return None;
    }
    let s = *serial;
    *serial = serial.wrapping_add(1);
    Some(BuildingDamage {
        centre,
        radius_min: 0.0,
        radius_max,
        damage_start,
        damage_end,
        max_damage,
        level: 0xffff,
        serial: s,
        player: team == 1,
        source: Source::Explosion,
    })
}

/// Helicopter blade tip (0x42b540, vehicle-physics.md V18.3) [Observed]: (0, 2.75, 12.5) turned by
/// RotY(fmod(clock x 400 + 900, 360)) . RotX(5 degrees), then the hull frame; 0x50a840(tip, 0, 5.0, 1.0, 0.25, 0,
/// -1, -1, 0) every frame the strike timer runs. `hull` maps a hull-local vector to the caller's frame.
pub fn blade_tip(clock: f32, origin: Vec3, hull: impl Fn(Vec3) -> Vec3) -> BuildingDamage {
    let a = (clock * 400.0 + 900.0).rem_euclid(360.0).to_radians();
    let spin = glam::Quat::from_rotation_y(a) * glam::Quat::from_rotation_x(5f32.to_radians());
    BuildingDamage {
        centre: origin + hull(spin * Vec3::new(0.0, 2.75, 12.5)),
        radius_min: 0.0,
        radius_max: 5.0,
        damage_start: 1.0,
        damage_end: 0.25,
        max_damage: 0xffff,
        level: 0xffff,
        serial: 0,
        player: false,
        source: Source::BladeTip,
    }
}

/// Entity impact 0x50a560(E, point) [Observed], run by 0x50a620 for a contact with closing speed >= 10 before any
/// creature filter: radius max = 0.5 x E+0x20 (bounding radius), start 0.2, end 0, word +0x60 = 2 unless E is
/// thrown (E+0xa9 bit 3), serial from the global counter. Natively skipped unless E+0x5c is set (not 0 / -1) or
/// E+0x60 != 0 [INFERRED: a recorded scenery contact], so the host decides whether the contact was with a
/// building before applying it.
pub fn impact(point: Vec3, bounding_radius: f32, thrown: bool, serial: &mut u32) -> BuildingDamage {
    let s = *serial;
    *serial = serial.wrapping_add(1);
    BuildingDamage {
        centre: point,
        radius_min: 0.0,
        radius_max: bounding_radius * 0.5,
        damage_start: f32::from_bits(0x3e4c_cccd),
        damage_end: 0.0,
        max_damage: if thrown { 0xffff } else { 2 },
        level: 0xffff,
        serial: s,
        player: false,
        source: Source::Impact,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn melee_rows_and_levels() {
        assert!(melee(-1, [Vec3::ZERO], 7, true).is_empty());
        assert!(melee(9, [Vec3::ZERO], 7, true).is_empty());
        let r = melee(2, [Vec3::ZERO, Vec3::X], 0x1ff, true);
        assert_eq!(r.len(), 2);
        assert_eq!((r[0].radius_max, r[0].damage_start, r[0].damage_end, r[0].level, r[0].serial), (3.0, 0.8, 0.35, 1, 0xff));
        let slam = melee(SLAM_ROW, [Vec3::ZERO], 0, false);
        assert_eq!((slam[0].radius_max, slam[0].damage_start, slam[0].damage_end, slam[0].level), (3.0, 1.0, 0.55, 2));
        assert_eq!(melee(8, [Vec3::ZERO], 0, false)[0].level, 4);
    }

    #[test]
    fn explosion_gates_and_serial() {
        let mut serial = 41;
        assert!(explosion(Vec3::ZERO, 0.0, None, 1, &mut serial).is_none());
        assert_eq!(serial, 41);
        let d = explosion(Vec3::ZERO, 100000.0, None, 1, &mut serial).unwrap();
        assert_eq!((d.radius_max, d.damage_start, d.damage_end, d.serial, d.player), (5.0, 1.0, 0.25, 41, true));
        assert_eq!(serial, 42);
        let n = ExplosionNumbers { radius: 10.0, max_scale: 0.5, radius_max: 99.0, ..Default::default() };
        assert_eq!(explosion(Vec3::ZERO, 1.0, Some(&n), 2, &mut serial).unwrap().radius_max, 5.0);
        let none = ExplosionNumbers::default();
        assert!(explosion(Vec3::ZERO, 1.0, Some(&none), 2, &mut serial).is_none());
    }

    #[test]
    fn blade_tip_phase() {
        // Clock 0: phase 900 mod 360 = 180 degrees, so the tip sits behind the hull origin at about -12.5 z.
        let d = blade_tip(0.0, Vec3::ZERO, |v| v);
        assert!((d.centre.z + 12.5 * 5f32.to_radians().cos() + 2.75 * 5f32.to_radians().sin()).abs() < 1e-3, "{:?}", d.centre);
        assert_eq!((d.radius_max, d.damage_start, d.damage_end), (5.0, 1.0, 0.25));
    }
}
