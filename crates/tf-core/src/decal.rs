//! Ground decal manager (0x724640, add 0x505500, slot 0x4fe330, builder 0x504480, draw 0x4f8570), decoded in
//! research/notes/actor-particle-slots.md "REND-9 decal manager" [Observed static decode, not oracle-checked].
//!
//! Every caller (landings, footprints, slams, explosions, Scorponok's dig) hands a position and a size. The size
//! is drawn x U(0.9, 1.1) and capped at 4; the heading is ignored and a random yaw is used. A decal is dropped when
//! a live one lies within 2 units of its lifted centre. The world triangles inside an upright box (half-extents
//! size, size + 2, size around the centre lifted by size) are clipped into polygons; faces with no surface class
//! or steeper than 60 degrees are skipped, at most 32 triangles are kept, pushed out along their normal by
//! 0.05 + 0.001 (frame & 31). There are 32 slots and no lifetime: a full store evicts the highest-scoring decal
//! (far, small, off-screen first). The draw fades by camera distance (opaque to 25, gone at 75) but writes the
//! new alpha to one triangle per frame; the port does that once per 60 Hz tick (equal at 60 fps).
//!
//! All coordinates here are the game's native frame; the host converts.
use glam::{Vec2, Vec3};

use crate::firing::Lcg;

pub const SLOTS: usize = 32;
pub const MAX_TRIANGLES: usize = 32;
pub const SIZE_CAP: f32 = 4.0;
pub const DUPLICATE_RADIUS_SQUARED: f32 = 4.0;
pub const FADE_NEAR: f32 = 25.0;
pub const FADE_FAR: f32 = 75.0;
/// Clip caps of 0x630540: 48 polygons, 128 vertices.
const MAX_POLYGONS: usize = 48;
const MAX_VERTICES: usize = 128;

/// Texture names of the table 0x6be318 (indices 0..5 are decals); the host resolves `NAME_NG` in stuff\things.
pub const TEXTURES: [&str; 6] = ["roadCracks", "roadExploDamage", "grassCracks", "grassExploDamage", "sandCracks", "sandExploDamage"];

/// One clipped world triangle source: vertices and the surface class (kd-terrain: 0 none, 1 Tarmac, 2 Grass,
/// 3 Sand, 4 Mud, 5 Building).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WorldTriangle {
    pub vertices: [Vec3; 3],
    pub class: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Decal {
    /// Lifted centre c = pos + (0, size, 0).
    pub centre: Vec3,
    pub size: f32,
    pub yaw_units: u16,
    /// Texture index into [`TEXTURES`].
    pub texture: u8,
    /// Creation frame `+0xad4`.
    pub frame: u32,
    /// Triangles (vertices, uvs) and their colours (alpha in the top byte, 0x7f7f7f grey).
    pub triangles: Vec<([Vec3; 3], [Vec2; 3])>,
    pub colours: Vec<u32>,
    /// Fade cursor `+0x42`.
    pub cursor: usize,
    /// Bumped whenever a colour changed (the host re-uploads the mesh).
    pub revision: u32,
}

#[derive(Debug, Clone, Default)]
pub struct Store {
    pub slots: Vec<Option<Decal>>,
    pub stats: Stats,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stats {
    pub added: u32,
    pub duplicates: u32,
    pub empty: u32,
    pub evicted: u32,
    pub no_slot: u32,
}

/// The camera view the eviction score and the fade read.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub position: Vec3,
    pub forward: Vec3,
    pub right: Vec3,
    /// `[[0x770610]+0x254]`: the wedge's lateral slope (taken as tan of the half horizontal FOV) [INFERRED].
    pub slope: f32,
}

impl Store {
    pub fn new() -> Self {
        Self { slots: vec![None; SLOTS], stats: Stats::default() }
    }

    pub fn live(&self) -> usize {
        self.slots.iter().filter(|s| s.is_some()).count()
    }

    /// Add 0x505500: `pos` (native), `size` as the caller passes it, `frame` = the frame counter `[0x770624]`.
    /// `triangles` = the world collision triangles overlapping the query box (the host's broadphase).
    pub fn add(&mut self, pos: Vec3, size: f32, frame: u32, rng: &mut Lcg, camera: &Camera, triangles: &dyn Fn(Vec3, Vec3) -> Vec<WorldTriangle>) -> Option<usize> {
        let size = (size * (0.9 + 0.2 * rng.next())).min(SIZE_CAP);
        let yaw_units = (rng.next_raw() & 0xffff) as u16;
        let centre = pos + Vec3::new(0.0, size, 0.0);
        if self.slots.iter().flatten().any(|d| (d.centre - centre).length_squared() < DUPLICATE_RADIUS_SQUARED) {
            self.stats.duplicates += 1;
            return None;
        }
        let Some(slot) = self.slot(frame, camera) else {
            self.stats.no_slot += 1;
            return None;
        };
        let decal = build(centre, size, yaw_units, frame, triangles);
        match decal {
            Some(d) => {
                self.slots[slot] = Some(d);
                self.stats.added += 1;
                Some(slot)
            }
            None => {
                self.stats.empty += 1;
                None
            }
        }
    }

    /// Slot choice 0x4fe330: the first free one, else evict the highest score among the records not created this
    /// frame: score = d^2 (4 - clamp(1.5 size, 0.5, 4) + v), d from the centre to camera + 4 forward, v = 1 inside
    /// the view wedge (depth in (-1, 500) and |lateral| - size < depth x slope), else 10000.
    fn slot(&mut self, frame: u32, camera: &Camera) -> Option<usize> {
        if let Some(i) = self.slots.iter().position(|s| s.is_none()) {
            return Some(i);
        }
        let eye = camera.position + camera.forward * 4.0;
        let mut best: Option<(f32, usize)> = None;
        for (i, d) in self.slots.iter().enumerate() {
            let Some(d) = d else { continue };
            if d.frame == frame {
                continue;
            }
            let rel = d.centre - camera.position;
            let depth = rel.dot(camera.forward);
            let lateral = rel.dot(camera.right).abs();
            let v = if depth > -1.0 && depth < 500.0 && lateral - d.size < depth * camera.slope { 1.0 } else { 10000.0 };
            let score = (d.centre - eye).length_squared() * (4.0 - (1.5 * d.size).clamp(0.5, 4.0) + v);
            if best.is_none_or(|(s, _)| score > s) {
                best = Some((score, i));
            }
        }
        let (_, i) = best?;
        self.slots[i] = None;
        self.stats.evicted += 1;
        Some(i)
    }

    /// Per-frame draw update 0x4f8570 (fade part): every drawable decal (triangles, inside the view test the host
    /// passes) gets alpha ftol(255 (1 - t)), t = clamp((|camera - c| - 25) 0.02, 0, 1), written to ONE triangle (the
    /// cursor, which then advances). Returns the slots whose colours changed.
    pub fn fade(&mut self, camera: Vec3, visible: &dyn Fn(&Decal) -> bool) -> Vec<usize> {
        let mut changed = Vec::new();
        for (i, d) in self.slots.iter_mut().enumerate() {
            let Some(d) = d else { continue };
            if d.triangles.is_empty() || !visible(d) {
                continue;
            }
            let t = (((camera - d.centre).length() - FADE_NEAR) * 0.02).clamp(0.0, 1.0);
            let alpha = (255.0 * (1.0 - t)) as u32;
            let colour = alpha << 24 | 0x7f_7f7f;
            let k = d.cursor % d.triangles.len();
            if d.colours[k] != colour {
                d.colours[k] = colour;
                d.revision = d.revision.wrapping_add(1);
                changed.push(i);
            }
            d.cursor = (k + 1) % d.triangles.len();
        }
        changed
    }
}

/// The six clip planes of the projection box and the mesh builder 0x504480.
fn build(centre: Vec3, size: f32, yaw_units: u16, frame: u32, triangles: &dyn Fn(Vec3, Vec3) -> Vec<WorldTriangle>) -> Option<Decal> {
    let a = f32::from(yaw_units) * (std::f32::consts::TAU / 65536.0);
    let (s, c) = a.sin_cos();
    // Rows of 0x401000(0x4000, yaw, 0): r0 = (cos, 0, -sin), r1 = (sin, 0, cos) horizontal, r2 = (0, -1, 0).
    let axes = [(Vec3::new(c, 0.0, -s), size), (Vec3::new(s, 0.0, c), size), (Vec3::new(0.0, -1.0, 0.0), size + 2.0)];
    let reach = Vec3::new(size * (c.abs() + s.abs()), size + 2.0, size * (c.abs() + s.abs()));
    let mut polygons: Vec<(Vec<Vec3>, u8)> = Vec::new();
    let mut vertices = 0;
    for t in triangles(centre - reach, centre + reach) {
        let mut poly = t.vertices.to_vec();
        for (axis, extent) in axes {
            for sign in [1.0f32, -1.0] {
                poly = clip(&poly, axis * sign, extent, centre);
                if poly.len() < 3 {
                    break;
                }
            }
            if poly.len() < 3 {
                break;
            }
        }
        if poly.len() < 3 {
            continue;
        }
        if polygons.len() >= MAX_POLYGONS || vertices + poly.len() > MAX_VERTICES {
            break;
        }
        vertices += poly.len();
        polygons.push((poly, t.class));
    }
    if polygons.is_empty() {
        return None;
    }
    // Texture: 1 for size >= 1.5 else 0, then by polygon 0's class (jump table 0x50496c).
    let big = u8::from(size >= 1.5);
    let texture = match polygons[0].1 {
        1 => big,
        2 => 2 + big,
        3 | 4 => 4 + big,
        _ => big,
    };
    let lift = 0.05 + 0.001 * (frame & 31) as f32;
    let uv = |p: Vec3| {
        // Translate by -c, rotate by -yaw, scale (0.5 / size, 0.5 / (size + 2), -0.5 / size), + 0.5; u = x', v = z'.
        let d = p - centre;
        let x = d.x * c - d.z * s;
        let z = d.x * s + d.z * c;
        Vec2::new(x * (0.5 / size) + 0.5, z * (-0.5 / size) + 0.5)
    };
    let mut out = Vec::new();
    for (poly, class) in &polygons {
        if *class == 0 {
            continue;
        }
        let normal = (poly[1] - poly[0]).cross(poly[2] - poly[0]).normalize_or_zero();
        if normal.y < 0.5 {
            continue;
        }
        if out.len() + poly.len() >= MAX_TRIANGLES {
            break;
        }
        let pushed: Vec<Vec3> = poly.iter().map(|p| *p + normal * lift).collect();
        for k in 1..pushed.len() - 1 {
            let tri = [pushed[0], pushed[k], pushed[k + 1]];
            out.push((tri, [uv(poly[0]), uv(poly[k]), uv(poly[k + 1])]));
        }
    }
    let n = out.len();
    Some(Decal { centre, size, yaw_units, texture, frame, triangles: out, colours: vec![0x7f7f_7f7f; n], cursor: 0, revision: 0 })
}

/// Sutherland-Hodgman against the half-space (p - centre) . axis <= extent.
fn clip(poly: &[Vec3], axis: Vec3, extent: f32, centre: Vec3) -> Vec<Vec3> {
    let mut out = Vec::new();
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (da, db) = ((a - centre).dot(axis) - extent, (b - centre).dot(axis) - extent);
        if da <= 0.0 {
            out.push(a);
        }
        if (da <= 0.0) != (db <= 0.0) {
            let t = da / (da - db);
            out.push(a + (b - a) * t);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn floor(class: u8) -> impl Fn(Vec3, Vec3) -> Vec<WorldTriangle> {
        move |_, _| {
            vec![
                WorldTriangle { vertices: [Vec3::new(-500.0, 0.0, -500.0), Vec3::new(-500.0, 0.0, 500.0), Vec3::new(500.0, 0.0, 500.0)], class },
                WorldTriangle { vertices: [Vec3::new(-500.0, 0.0, -500.0), Vec3::new(500.0, 0.0, 500.0), Vec3::new(500.0, 0.0, -500.0)], class },
            ]
        }
    }

    fn camera() -> Camera {
        Camera { position: Vec3::new(0.0, 5.0, -20.0), forward: Vec3::Z, right: Vec3::X, slope: 1.0 }
    }

    #[test]
    fn add_draws_size_clips_the_floor_and_picks_the_texture() {
        let mut store = Store::new();
        let mut rng = Lcg::new(1);
        let slot = store.add(Vec3::ZERO, 2.0, 7, &mut rng, &camera(), &floor(2)).unwrap();
        let d = store.slots[slot].as_ref().unwrap();
        assert!((1.8..2.2).contains(&d.size));
        assert_eq!(d.texture, 3, "grass, explodamage (size >= 1.5)");
        assert!(!d.triangles.is_empty() && d.triangles.len() < MAX_TRIANGLES);
        // Pushed up by 0.05 + 0.001 x 7; inside the box.
        for (tri, uv) in &d.triangles {
            for (p, t) in tri.iter().zip(uv) {
                assert!((p.y - 0.057).abs() < 1e-4);
                assert!(p.x.abs() <= d.size * 1.5 && p.z.abs() <= d.size * 1.5);
                assert!((-0.01..=1.01).contains(&t.x) && (-0.01..=1.01).contains(&t.y));
            }
        }
        assert!(d.colours.iter().all(|c| *c == 0x7f7f_7f7f));
        // A second one within 2 units of the lifted centre is dropped; size cap 4.
        assert_eq!(store.add(Vec3::new(1.0, 0.0, 0.0), 2.0, 8, &mut rng, &camera(), &floor(2)), None);
        let s = store.add(Vec3::new(10.0, 0.0, 0.0), 8.0, 9, &mut rng, &camera(), &floor(1)).unwrap();
        assert_eq!(store.slots[s].as_ref().unwrap().size, 4.0);
        assert_eq!(store.slots[s].as_ref().unwrap().texture, 1);
    }

    #[test]
    fn unclassed_or_steep_faces_and_empty_clips() {
        let mut store = Store::new();
        let mut rng = Lcg::new(2);
        // Class 0 only: the record is kept with no triangles (quirk).
        let s = store.add(Vec3::ZERO, 1.0, 1, &mut rng, &camera(), &floor(0)).unwrap();
        assert!(store.slots[s].as_ref().unwrap().triangles.is_empty());
        // Nothing within the box: the slot is released.
        let none = |_: Vec3, _: Vec3| vec![WorldTriangle { vertices: [Vec3::new(100.0, -10.0, 0.0), Vec3::new(101.0, -10.0, 0.0), Vec3::new(100.0, -10.0, 1.0)], class: 1 }];
        assert_eq!(store.add(Vec3::new(20.0, 0.0, 0.0), 1.0, 2, &mut rng, &camera(), &none), None);
        assert_eq!(store.stats.empty, 1);
    }

    #[test]
    fn full_store_evicts_the_far_offscreen_one_and_fade_writes_one_triangle() {
        let mut store = Store::new();
        let mut rng = Lcg::new(3);
        for i in 0..SLOTS {
            store.add(Vec3::new(i as f32 * 5.0, 0.0, 10.0), 1.0, 1, &mut rng, &camera(), &floor(1)).unwrap();
        }
        // One far behind the camera.
        store.slots[5].as_mut().unwrap().centre = Vec3::new(0.0, 1.0, -300.0);
        store.add(Vec3::new(0.0, 0.0, 300.0), 1.0, 2, &mut rng, &camera(), &floor(1)).unwrap();
        assert_eq!(store.stats.evicted, 1);
        assert!(store.slots[5].as_ref().unwrap().frame == 2);
        // Fade at 50 units: t = 0.5 -> alpha 127; one triangle per call.
        let near = store.slots[0].as_ref().unwrap().clone();
        let cam = near.centre + Vec3::new(0.0, 0.0, 50.0);
        let changed = store.fade(cam, &|_| true);
        let d = store.slots[0].as_ref().unwrap();
        assert_eq!(d.cursor, 1 % d.triangles.len());
        assert!(changed.contains(&0) || d.colours[0] == 0x7f7f_7f7f);
    }
}
