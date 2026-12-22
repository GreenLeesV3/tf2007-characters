//! The per-actor light rig built from the level's `.rtl` records (private material-shading.md, "Light rig: the
//! .rtl"). Native frame throughout.
//!
//! - Search 0x5a7e50 (called by 0x5a88d0 from the actor's draw setup 0x405af0 with the capsule centre A+0x920):
//!   every usable record (group byte +0x7a = 0xff, flag bit 0 clear) within its outer radius gets a weight
//!   w = 1 - clamp((d - inner) / (outer - inner)) (1 when outer <= inner), times the animation table entry when
//!   +0x79 = +0x7a = 0xff (taken as 1: every shipped record, live weights 1.0). Ambient records (kind 1) go to an
//!   ambient list, point (2 / 3 / 6 / 8) and directional (4) records with a non-black colour to the light list,
//!   kind 5 with weight 2, kind 7 to the shadow-zone list (up to 3).
//! - Insertion 0x5a7820: each list keeps the 3 largest weights (a later equal weight does not displace an
//!   earlier one; a fourth candidate only sets an overflow flag).
//! - Composition 0x5a7af0: f = weight x intensity x (1 - the largest matching shadow-zone weight) (0x5a78e0);
//!   light colour = f x colour (+0x18), direction = the record's (kind 4) or toward the light from the position
//!   (point kinds); ambient = sum of f x colour over the ambient list, each channel clamped to 1.
//! - Upload 0x5a7a10 -> 0x645b80 / 0x555d60 / 0x555d00: colours and ambient x 0.5 (0x6c13d8), directions into
//!   view space (the port's shader works in world space instead).
//!
//! Observed live (research/captures/live/rtl_spawn.json, rtl_level2.json): the player's rig at A+0xdd0 equals
//! this composition on The Suburbs (demoTranquility, tranquility_360.rtl) and Qatar; the Suburbs ambient record
//! holds colour 2 in both colour slots in memory (the file's colour 1 differs): the per-light update 0x5a8b80
//! copies colour 2 into the working colour every frame for the shipped kinds (working_colour, REND-1). The Frida capture (frida_lights.js) is this rig x 0.5 rotated by the view.
use tf_formats::rtl::Light;

/// The shader-constant scale applied at upload (0x6c13d8 = 0.5).
pub const UPLOAD_SCALE: f32 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Rig {
    /// Record indices and weights of the (up to) three lights, strongest first.
    pub lights: [Option<(usize, f32)>; 3],
    pub ambients: [Option<(usize, f32)>; 3],
    /// Light colours (f x colour) and unit directions toward the light, native frame. Empty slots are black.
    pub colours: [[f32; 3]; 3],
    pub directions: [[f32; 3]; 3],
    /// Sum of the ambient lights, each channel clamped to 1.
    pub ambient: [f32; 3],
    /// A fourth candidate was dropped (0x2b81fac).
    pub overflow: bool,
    /// Lights whose kind the port cannot place (kind 5 needs the camera matrix); counted, drawn black.
    pub unsupported: u32,
}

impl Rig {
    /// The constants the shader receives: (scene ambient, light colours), both x 0.5.
    pub fn uploaded(&self) -> ([f32; 3], [[f32; 3]; 3]) {
        let s = |c: [f32; 3]| c.map(|x| x * UPLOAD_SCALE);
        (s(self.ambient), self.colours.map(s))
    }
}

fn weight(l: &Light, d2: f32) -> Option<f32> {
    if d2 >= l.outer * l.outer {
        return None;
    }
    let mut w = 1.0;
    if l.outer > l.inner {
        let t = (d2.sqrt() - l.inner) / (l.outer - l.inner);
        w = 1.0 - t.clamp(0.0, 1.0);
    }
    // +0x79 = +0x7a = 0xff: x the animation table entry +0x7b [taken as 1].
    Some(w)
}

fn insert(list: &mut [Option<(usize, f32)>; 3], index: usize, w: f32, overflow: &mut bool) {
    for i in 0..3 {
        if list[i].map_or(0.0, |(_, lw)| lw) < w {
            for k in (i + 1..3).rev() {
                list[k] = list[k - 1];
            }
            list[i] = Some((index, w));
            return;
        }
    }
    *overflow = true;
}

fn third(list: &[Option<(usize, f32)>; 3]) -> f32 {
    list[2].map_or(0.0, |(_, w)| w)
}

/// Gathers and composes the rig for a point (an actor's capsule centre), native frame.
pub fn gather(lights: &[Light], at: [f32; 3]) -> Rig {
    let mut rig = Rig::default();
    let mut zones: Vec<(usize, f32)> = Vec::new();
    for (i, l) in lights.iter().enumerate() {
        if l.group[2] != 0xff || l.flags & 1 != 0 {
            continue;
        }
        let d2 = (0..3).map(|k| (at[k] - l.position[k]).powi(2)).sum::<f32>();
        match l.kind {
            1 => {
                if let Some(w) = weight(l, d2).filter(|&w| w != 0.0 && w >= third(&rig.ambients)) {
                    insert(&mut rig.ambients, i, w, &mut rig.overflow);
                }
            }
            2 | 3 | 4 | 6 | 8 => {
                if let Some(w) = weight(l, d2).filter(|&w| w != 0.0 && w >= third(&rig.lights) && working_colour(l) != [0.0; 3]) {
                    insert(&mut rig.lights, i, w, &mut rig.overflow);
                }
            }
            5 => insert(&mut rig.lights, i, 2.0, &mut rig.overflow),
            7 => {
                if let Some(w) = weight(l, d2).filter(|&w| w != 0.0 && zones.len() < 3) {
                    zones.push((i, w));
                }
            }
            _ => {}
        }
    }
    // 0x5a78e0: (1 - the largest weight of a shadow zone whose mask is 0 or shares a bit with the light's).
    let shade = |l: &Light| {
        let m = zones
            .iter()
            .filter(|(z, _)| lights[*z].masks[0] == 0 || lights[*z].masks[0] & l.masks[0] != 0)
            .map(|(_, w)| *w)
            .fold(0.0f32, f32::max);
        1.0 - m
    };
    for slot in 0..3 {
        let Some((i, w)) = rig.lights[slot] else { continue };
        let l = &lights[i];
        let dir = match l.kind {
            4 => Some(l.direction),
            2 | 3 | 6 | 8 => {
                let v = [l.position[0] - at[0], l.position[1] - at[1], l.position[2] - at[2]];
                let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                Some(if n > 0.0 { v.map(|x| x / n) } else { [0.0, 1.0, 0.0] })
            }
            _ => None,
        };
        let Some(dir) = dir else {
            rig.unsupported += 1;
            continue;
        };
        let f = w * l.intensity * shade(l);
        rig.colours[slot] = working_colour(l).map(|c| f * c);
        rig.directions[slot] = dir;
    }
    for slot in 0..3 {
        let Some((i, w)) = rig.ambients[slot] else { continue };
        let l = &lights[i];
        let f = w * l.intensity * shade(l);
        for k in 0..3 {
            rig.ambient[k] = (rig.ambient[k] + f * working_colour(l)[k]).min(1.0);
        }
    }
    rig
}

/// The working colour +0x18 the gather reads. The per-light update 0x5a8b80 (switch on the kind +0x58, table
/// 0x5a8f08) overwrites it every frame: kinds 1, 2, 4, 5 and 7 (default case 0x5a8eda) copy colour 2 (+0x24); kind
/// 3 alternates colours 2 / 3 on random timers, kind 6 copies colour 2 while +0x64 is 0 (else a fade) and kind 8
/// has its own case [Observed listing, REND-1]. No shipped record uses kinds 3 / 6 / 8, and only ambient records
/// carry a colour 1 that differs from colour 2, so colour 2 is the shipped working colour; the file's colour 1 is
/// kept for the unshipped kinds.
pub fn working_colour(l: &Light) -> [f32; 3] {
    match l.kind {
        3 | 6 | 8 => l.colour,
        _ => l.colour2,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn light(kind: u8, position: [f32; 3], direction: [f32; 3], colour: [f32; 3], intensity: f32, radii: (f32, f32)) -> Light {
        Light {
            position,
            direction,
            colour,
            colour2: colour,
            colour3: [0.5; 3],
            inner: radii.0,
            outer: radii.1,
            kind,
            flags: 0,
            angles: [0, 0],
            masks: [0, 0],
            id: 0,
            intensity,
            group: [0, 0xff, 0xff, 0],
        }
    }

    /// The live Suburbs set (tranquility_360.rtl, rtl_spawn.json): three directional lights kept in file order,
    /// the fourth dropped, colours x intensity, ambient from colour 2; uploaded x 0.5 = the Frida capture.
    #[test]
    fn suburbs_rig_matches_live() {
        let r = (1856.0, 1890.0);
        let mut amb = light(1, [-348.3, 21.2, 575.0], [0.92, -0.38, 0.05], [0.1942, 0.1895, 0.253], 1.0, r);
        amb.colour2 = [0.2908, 0.3162, 0.4117];
        let lights = vec![
            light(4, [230.8, 1.9, 82.8], [0.3775, 0.6535, 0.6561], [1.0, 0.9603, 0.658], 1.5, (1853.5, 1886.5)),
            amb,
            light(4, [224.3, 2.3, 92.8], [0.8807, 0.302, -0.3648], [0.9877, 0.8345, 0.5398], 2.1406, r),
            light(4, [241.0, 0.2, 94.3], [-0.5068, 0.2335, -0.8299], [0.9977, 0.9394, 0.728], 1.0, r),
            light(4, [239.8, 0.2, 85.3], [-0.9443, 0.2075, 0.2553], [0.9398, 0.9816, 0.9977], 1.0, r),
        ];
        let rig = gather(&lights, [245.9, 19.8, 238.8]);
        assert_eq!(rig.lights.map(|s| s.map(|x| x.0)), [Some(0), Some(2), Some(3)]);
        assert!(rig.overflow);
        assert_eq!(rig.ambients[0].map(|x| x.0), Some(1));
        let (ambient, colours) = rig.uploaded();
        let close = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 2e-4);
        assert!(close(ambient, [0.1454, 0.1581, 0.2058]), "{ambient:?}");
        assert!(close(colours[0], [0.75, 0.7202, 0.4935]), "{colours:?}");
        assert!(close(colours[1], [1.0571, 0.8931, 0.5777]), "{colours:?}");
        assert!(close(colours[2], [0.4988, 0.4697, 0.364]), "{colours:?}");
        assert_eq!(rig.directions[1], [0.8807, 0.302, -0.3648]);
    }

    #[test]
    fn radius_fade_and_point_direction() {
        let l = light(2, [10.0, 0.0, 0.0], [0.0; 3], [1.0, 1.0, 1.0], 1.0, (2.0, 6.0));
        // d = 4: halfway through the fade; the direction points at the light.
        let rig = gather(std::slice::from_ref(&l), [6.0, 0.0, 0.0]);
        assert!((rig.colours[0][0] - 0.5).abs() < 1e-6);
        assert_eq!(rig.directions[0], [1.0, 0.0, 0.0]);
        // Outside the outer radius: nothing.
        assert_eq!(gather(std::slice::from_ref(&l), [0.0, 0.0, 0.0]).lights[0], None);
    }

    #[test]
    fn shadow_zone_darkens_and_ambient_clamps() {
        let mut zone = light(7, [0.0; 3], [0.0; 3], [0.0; 3], 1.0, (5.0, 5.0));
        zone.masks[0] = 0;
        let sun = light(4, [0.0; 3], [0.0, 1.0, 0.0], [1.0, 1.0, 1.0], 1.0, (100.0, 100.0));
        let sky = light(1, [0.0; 3], [0.0; 3], [0.8, 0.8, 0.8], 2.0, (100.0, 100.0));
        let rig = gather(&[sun, zone, sky], [0.0, 0.0, 0.0]);
        // Inside a full-weight zone: the light and the ambient are shaded to 0.
        assert_eq!(rig.colours[0], [0.0; 3]);
        assert_eq!(rig.ambient, [0.0; 3]);
        let rig = gather(&[light(1, [0.0; 3], [0.0; 3], [0.8, 0.8, 0.8], 2.0, (100.0, 100.0))], [0.0; 3]);
        assert_eq!(rig.ambient, [1.0; 3]);
    }

    #[test]
    fn disabled_and_ungrouped_records_are_skipped() {
        let mut off = light(4, [0.0; 3], [0.0, 1.0, 0.0], [1.0; 3], 1.0, (100.0, 100.0));
        off.flags = 1;
        let mut child = off.clone();
        child.flags = 0;
        child.group[2] = 3;
        assert_eq!(gather(&[off, child], [0.0; 3]).lights, [None; 3]);
    }
}
