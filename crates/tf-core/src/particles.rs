//! Native particle system subset used by projectile trails (private particles.md): grid-locked
//! emission on a global particle clock, emitter types 0 and 6, one global LCG, analytic motion,
//! a 64-entry look-up table per type built from its envelopes, and camera-facing quads.
//! Positions are in the native (row-vector, D3D) frame; the host maps them for display.
use crate::rotation::sine_table_single;
use glam::{Vec2, Vec3};

/// Trail name table 0x6be0f8 (index = the projectile definition's Trail field; 0x2c = none).
pub const TRAIL_TABLE: [&str; 44] = [
    "lasertrail1", "missilesmoke1", "lasertrail2", "missilesmoke2", "BARRICADE1", "BARRICADE2", "BLACKOUT1",
    "BLACKOUT2", "BONECRUSHER1", "BONECRUSHER2", "BRAWL1", "BRAWL2", "BUMBLEBEE1", "BUMBLEBEE2", "IRONHIDE1",
    "IRONHIDE2", "JAZZ1", "JAZZ2", "MEGATRON1", "MEGATRON2", "OPTIMUS1", "OPTIMUS2", "SCORPONOK1", "SCORPONOK2",
    "STARSCREAM1", "STARSCREAM2", "FORKLIFT1", "FORKLIFT2", "DEFAULT1", "DEFAULT2", "TOWTRUCK1", "TOWTRUCK2",
    "PICKUPTRUCK1", "PICKUPTRUCK2", "ARMOREDCAR1", "ARMOREDCAR2", "CEMENTMIXER1", "CEMENTMIXER2", "MIGJET1",
    "MIGJET2", "ENERGON1", "ENERGON2", "S7JEEP", "BitFire2",
];

/// Envelope of 8 keys {time, value}.
pub type Envelope = [(f32, f32); 8];

/// The fields of a `.ptl` type the trail path reads (offsets are the runtime struct's).
#[derive(Debug, Clone, PartialEq)]
pub struct TypeDef {
    pub name: String,
    /// +0x2c spawner type (0 or 6 for every shipped trail), +0x2e blend.
    pub emitter: u8,
    pub blend: u8,
    /// +0x2f4 Maximum Thinning.
    pub thinning: f32,
    /// +0x38 CutOff, +0x3c DrawCutOff, +0x44 CameraCutOff.
    pub cut_off: f32,
    pub draw_cut_off: f32,
    pub camera_cut_off: f32,
    /// +0x48 emitter velocity, +0x4c/+0x50/+0x54 variation, +0x58/+0x5c/+0x60 start box (type 0) /
    /// radius and angles (type 6).
    pub emitter_vel: f32,
    pub variation: [f32; 3],
    pub start: [f32; 3],
    /// +0xa0 gravity, +0xa4 life.
    pub gravity: f32,
    pub life: f32,
    /// +0xb0/+0xb4 jibber X frequency/amplitude, +0xb8/+0xbc Y.
    pub jibber: [f32; 4],
    pub colour: [(f32, [u8; 4]); 8],
    pub alpha: Envelope,
    pub width: Envelope,
    pub height: Envelope,
    pub rotation: Envelope,
    /// +0x298..+0x2a4 UV rectangle source values.
    pub uv: [f32; 4],
    pub ghosts: i32,
    pub ghost_separation: f32,
    /// +0x16 particles per second and +0x1c / +0x20 OnTime / RandOn (continuous emitters).
    pub pps: f32,
    pub on_time: f32,
    pub rand_on: f32,
    /// +0x14 ring capacity of a continuous emitter (particles), +0x18 window phase, +0x24 / +0x28
    /// OffTime / RandOff.
    pub capacity: i16,
    pub phase: f32,
    pub off_time: f32,
    pub rand_off: f32,
    /// +0x34 CutOn radius, +0x2f3 "ignore the CutOn / CutOff gate", +0x2f1 draw flag (4 = Panel).
    pub cut_on: f32,
    pub ignore_cut: bool,
    pub draw_flag: u8,
    /// +0x64..+0x6c drift: the type-0 spawner adds `drift (t - window start)` (not rotated) to the
    /// spawn point; 0 for trails, whose window start is the spawn time.
    pub drift: [f32; 3],
}

const IDENTITY: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

/// A continuous emitter: chunk 0x5d7010 (+ 0x5dcba0 for point and VFX starts), per-frame update
/// 0x5d7d40 (particles.md 6, particles-live.md). Its particles live in the emitter's own ring (type
/// +0x14 capacity, the oldest overwritten) in the emitter's local frame and are drawn through its
/// current draw frame (+0x40 rows, +0x150 translation), so the particles of an emitter that moves (a
/// keyed emitter refreshed every frame) ride with it.
#[derive(Debug, Clone, PartialEq)]
pub struct Emitter {
    pub ty: usize,
    /// +0x150 draw translation and +0x40 draw rows (native frame).
    pub position: Vec3,
    pub rows: [Vec3; 3],
    /// +0x80 spawn rotation (jitter and velocity).
    pub spawn_rows: [Vec3; 3],
    /// +0x144 on, +0x2b4 enabled.
    pub on: bool,
    pub enabled: bool,
    /// +0x194: N > 0 = N windows, then freed; -N = N windows, then switched off; 0 = endless.
    pub cycles: i32,
    /// +0x1a0 / +0x1a4: the on-window start and end (start > end inside an off gap).
    pub window: (f64, f64),
    /// +0x2e4: the last spawn grid time.
    pub last_spawn: f64,
    /// Keyed emitter of the effect manager 0x6fe578 (effect-table.md 2): refreshed (moved and
    /// re-oriented) by each call with the same key, freed when `ttl` drops below 0 (1-2 frames after the
    /// calls stop). None = a point or VFX emitter.
    pub key: Option<u64>,
    pub ttl: i16,
    /// False once freed (0x5d6400): no more spawning; the particles live out their life.
    pub alive: bool,
    /// Ring capacity (+0x146 once pages are allocated; 0 = not allocated yet).
    pub capacity: usize,
    pub particles: Vec<Particle>,
    write: usize,
}

/// Ring capacity 0x5d6340: trunc(+0x14 / min(thinning, 1)), at most 32 pages (1024, glass 384).
fn ring_capacity(def: &TypeDef) -> usize {
    let q = if def.thinning < 1.0 { def.thinning } else { 1.0 };
    let c = if q > 0.0 { (f32::from(def.capacity) / q) as i32 } else { 0 };
    c.clamp(0, if def.blend == 7 { 384 } else { 1024 }) as usize
}

/// The particle LCG (seed global 0x6ebc24, initial 0x005c0999, never reseeded).
#[derive(Debug, Clone, Copy)]
pub struct Lcg(pub u32);

impl Default for Lcg {
    fn default() -> Self {
        Self(0x005c_0999)
    }
}

impl Lcg {
    pub fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(0x19_660d).wrapping_add(0x3c6e_f35f);
        f32::from_bits((self.0 & 0x7f_ffff) | 0x3f80_0000) - 1.0
    }
    /// `(2 r - 1) * a`, uniform in [-a, a).
    fn spread(&mut self, a: f32) -> f32 {
        (2.0 * self.next() - 1.0) * a
    }
}

fn sin_units(a: i32) -> f32 {
    sine_table_single()[((a >> 1) & 0x7fff) as usize]
}

/// Envelope rule of the LUT builder 0x557b20: first segment with t_i <= x <= t_{i+1}; an exact hit
/// on t_i returns v_i; no segment -> 0.
pub fn envelope(keys: &Envelope, x: f32) -> f32 {
    for i in 0..7 {
        let ((t0, v0), (t1, v1)) = (keys[i], keys[i + 1]);
        if t0 <= x && t1 >= x {
            if x - t0 == 0.0 {
                return v0;
            }
            return v0 + (x - t0) / (t1 - t0) * (v1 - v0);
        }
    }
    0.0
}

fn colour_at(keys: &[(f32, [u8; 4]); 8], x: f32) -> [f32; 3] {
    for i in 0..7 {
        let ((t0, c0), (t1, c1)) = (keys[i], keys[i + 1]);
        if t0 <= x && t1 >= x {
            if x - t0 == 0.0 {
                return [0, 1, 2].map(|k| f32::from(c0[k]));
            }
            let f = (x - t0) / (t1 - t0);
            return [0, 1, 2].map(|k| f32::from(c0[k]) + (f32::from(c1[k]) - f32::from(c0[k])) * f);
        }
    }
    [0.0; 3]
}

/// One LUT entry: three local corners (billboard units) and the D3DCOLOR.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Entry {
    pub corners: [Vec2; 3],
    pub argb: u32,
}

/// The 64-entry table (0x557b20) and the UV rectangle.
#[derive(Debug, Clone, PartialEq)]
pub struct Lut {
    pub entries: Vec<Entry>,
    /// (u0, v0, u1, v1) = (trunc(field) & 0x1ff) / 255.
    pub uv: [f32; 4],
}

impl Lut {
    pub fn build(t: &TypeDef) -> Self {
        let entries = (0..64)
            .map(|k| {
                let x = k as f32 / 64.0;
                let w = envelope(&t.width, x);
                let h = envelope(&t.height, x);
                let rot = envelope(&t.rotation, x);
                let jx = sin_units((x * t.jibber[0] * 65536.0) as i32) * t.jibber[1];
                let jy = sin_units((x * t.jibber[2] * 65536.0) as i32) * t.jibber[3];
                let (s, c) = (sin_units(rot as i32), sin_units((rot + 16384.0) as i32));
                let (w4, h4, k2) = (w * 0.25, h * 0.25, 1.0 / 2048.0);
                let p0 = Vec2::new((jx - w4 * c - h4 * s) * k2, (w4 * s - h4 * c + jy) * k2);
                let p1 = Vec2::new((w4 * c - h4 * s + jx) * k2, (jy - h4 * c - w4 * s) * k2);
                let p2 = Vec2::new((w4 * c + h4 * s + jx) * k2, (jy + h4 * c - w4 * s) * k2);
                let rgb = colour_at(&t.colour, x).map(|v| (2.0 * v).min(255.0) as u32);
                let a = (envelope(&t.alpha, x) as i32 as u32) & 0xff;
                Entry { corners: [p0, p1, p2], argb: (a << 24) | (rgb[0] << 16) | (rgb[1] << 8) | rgb[2] }
            })
            .collect();
        let uv = t.uv.map(|v| ((v as i32) & 0x1ff) as f32 / 255.0);
        Self { entries, uv }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub birth: f64,
    pub velocity: Vec3,
    /// 64 / life.
    pub inv_life64: f32,
}

/// A quad ready to draw: centre (native frame), 4 billboard corners (P3 = P0 + P2 - P1), colour.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quad {
    pub centre: Vec3,
    pub corners: [Vec2; 4],
    pub argb: u32,
    pub uv: [f32; 4],
    pub blend: u8,
}

/// Particles of one type (the native chunks of a type, merged; ring capacity 8 x 1024).
#[derive(Debug, Clone)]
pub struct Pool {
    pub def: TypeDef,
    pub lut: Lut,
    pub particles: Vec<Particle>,
    write: usize,
    /// Scale variant: type `+0x420` (1.0 for a loaded type) and its base type `+0x424`.
    pub scale: f32,
    pub base: Option<usize>,
}

/// The scaled copy 0x5c37d0 makes of a type: width / height key values, emitter velocity (+0x48),
/// gravity (+0xa0), the start box and variation by spawner type (0 / 8 / 9 / 10: all three; 6 / 7 /
/// 11 / 12: the first, i.e. the radius), and both jibber amplitudes (+0xb4, +0xbc). Life, rate and
/// colours are kept. (+0x148 / +0x14c, editor-only sizes, are not carried by TypeDef.)
pub fn scaled_def(def: &TypeDef, s: f32) -> TypeDef {
    let mut d = def.clone();
    for k in d.width.iter_mut().chain(d.height.iter_mut()) {
        k.1 *= s;
    }
    d.emitter_vel *= s;
    d.gravity *= s;
    match d.emitter {
        0 | 8 | 9 | 10 => {
            for v in d.start.iter_mut().chain(d.variation.iter_mut()) {
                *v *= s;
            }
        }
        6 | 7 | 11 | 12 => {
            d.start[0] *= s;
            d.variation[0] *= s;
        }
        _ => {}
    }
    d.jibber[1] *= s;
    d.jibber[3] *= s;
    d
}

const CAPACITY: usize = 8 * 1024;

/// The particle system: one clock, one LCG, a pool per type.
#[derive(Debug, Clone, Default)]
pub struct System {
    /// Particle clock T (0x2bd1850), seconds; advanced once per frame by the game dt.
    pub clock: f64,
    pub rng: Lcg,
    pub pools: Vec<Pool>,
    pub emitted: u64,
    pub emitters: Vec<Emitter>,
    /// Camera position for the emitters' CutOn / CutOff gate ([0x2bd1874] = 0x2b675e0); None = 0 m.
    pub camera: Option<Vec3>,
}

impl System {
    pub fn new(types: Vec<TypeDef>) -> Self {
        let pools = types
            .into_iter()
            .map(|def| Pool { lut: Lut::build(&def), def, particles: Vec::new(), write: 0, scale: 1.0, base: None })
            .collect();
        Self { clock: 0.0, rng: Lcg::default(), pools, emitted: 0, emitters: Vec::new(), camera: None }
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.pools.iter().position(|p| p.base.is_none() && p.def.name.eq_ignore_ascii_case(name))
    }

    /// Scale variant 0x5d6b50 (the 0x5dce80 start path): a variant asked for resolves to its base;
    /// the scale is clamped to >= 0.01; 1.0 is the base itself; otherwise the base or an existing
    /// variant whose |s / scale - 1| is smallest is reused when that is < 0.1, else a new scaled copy
    /// (0x5c37d0) is made.
    pub fn scaled(&mut self, ty: usize, scale: f32) -> usize {
        let Some(pool) = self.pools.get(ty) else { return ty };
        let base = pool.base.unwrap_or(ty);
        let s = if scale < 0.01 { 0.01 } else { scale };
        if s == 1.0 {
            return base;
        }
        let diff = |r: f32| if r <= 1.0 { 1.0 - r } else { r - 1.0 };
        let mut best = (base, diff(s / self.pools[base].scale));
        for (i, p) in self.pools.iter().enumerate() {
            if p.base == Some(base) {
                let d = diff(s / p.scale);
                if d < best.1 {
                    best = (i, d);
                }
            }
        }
        if best.1 < 0.1 {
            return best.0;
        }
        let def = scaled_def(&self.pools[base].def, s);
        self.pools.push(Pool { lut: Lut::build(&def), def, particles: Vec::new(), write: 0, scale: s, base: Some(base) });
        self.pools.len() - 1
    }

    /// Trail emit 0x5c2640 -> 0x5c1b40: one particle per grid time `(n+1) step + k step` in
    /// (T, T + dt] (at most 99), all at `position`, with the emitter rotation rows `rot`
    /// (row-vector basis, translation zeroed). `visible` is the host's frustum/CutOff test.
    pub fn emit(&mut self, ty: usize, position: Vec3, rate: f32, dt: f32, rot: [Vec3; 3], visible: bool) -> usize {
        let Some(pool) = self.pools.get(ty) else { return 0 };
        if !(rate > 0.0) || !visible {
            return 0;
        }
        let q = if pool.def.thinning < 1.0 { pool.def.thinning } else { 1.0 };
        if q == 0.0 {
            return 0;
        }
        let step = f64::from(q) / f64::from(rate);
        let n = (self.clock / step).trunc();
        let mut t = (n + 1.0) * step;
        let end = self.clock + f64::from(dt);
        let mut count = 0;
        while t <= end && count < 99 {
            self.spawn(ty, position, t, rot);
            t += step;
            count += 1;
        }
        self.emitted += count as u64;
        count
    }

    /// Initial state of one particle relative to the emitter point, in the spawn frame `rot`
    /// (0x5bf6c0 type 0, 0x5bf990 type 6; RNG draws in the native order). `since_window` = t - the
    /// chunk's +0x1a0 (0 for trails).
    fn initial(def: &TypeDef, rng: &mut Lcg, rot: [Vec3; 3], since_window: f32) -> (Vec3, Vec3) {
        let row = |v: Vec3| rot[0] * v.x + rot[1] * v.y + rot[2] * v.z;
        match def.emitter {
            6 => {
                // 0x5bf990: angles in units, radius on a shell, speed along the rotated X axis.
                let ry = (def.start[1] + rng.spread(def.variation[1])) as i32;
                let rz = (def.start[2] + rng.spread(def.variation[2])) as i32;
                let speed = def.emitter_vel + rng.spread(def.variation[0]);
                let turn = |v: Vec3| {
                    let (sz, cz) = (sin_units(rz), sin_units(rz.wrapping_add(0x4000)));
                    let v = Vec3::new(v.x * cz - v.y * sz, v.x * sz + v.y * cz, v.z);
                    let (sy, cy) = (sin_units(ry), sin_units(ry.wrapping_add(0x4000)));
                    Vec3::new(v.x * cy + v.z * sy, v.y, v.z * cy - v.x * sy)
                };
                (row(turn(Vec3::new(def.start[0], 0.0, 0.0))), row(turn(Vec3::new(speed, 0.0, 0.0))))
            }
            _ => {
                // 0x5bf6c0: drift (t - window start), start box, then velocity variation (6 draws).
                let drift = Vec3::from(def.drift) * since_window;
                let jitter = Vec3::new(rng.spread(def.start[0]), rng.spread(def.start[1]), rng.spread(def.start[2]));
                let v = Vec3::new(
                    rng.spread(def.variation[0]),
                    rng.spread(def.variation[1]) + def.emitter_vel,
                    rng.spread(def.variation[2]),
                );
                (drift + row(jitter), row(v))
            }
        }
    }

    /// The record and its ghosts (+0x410 copies, birth + k GhostSeparation).
    fn records(def: &TypeDef, base: Particle) -> impl Iterator<Item = Particle> {
        let sep = def.ghost_separation;
        std::iter::once(base).chain((1..=def.ghosts.max(0)).map(move |k| Particle { birth: base.birth + f64::from(k as f32 * sep), ..base }))
    }

    fn spawn(&mut self, ty: usize, position: Vec3, t: f64, rot: [Vec3; 3]) {
        let pool = &mut self.pools[ty];
        let (offset, velocity) = Self::initial(&pool.def, &mut self.rng, rot, 0.0);
        let base = Particle { position: position + offset, birth: t, velocity, inv_life64: 64.0 / pool.def.life };
        for p in Self::records(&pool.def, base) {
            if pool.particles.len() < CAPACITY {
                pool.particles.push(p);
            } else {
                pool.particles[pool.write] = p;
                pool.write = (pool.write + 1) % CAPACITY;
            }
        }
    }

    /// The first on-window of a new chunk (0x5c16b0): with RandOn and RandOff both 0 the window is
    /// phase-locked to the global grid `k (OnTime + OffTime) + phase` (the last start <= T), else it
    /// starts now; end = start + OnTime + r RandOn (one LCG draw either way).
    fn first_window(&mut self, ty: usize) -> (f64, f64) {
        let d = &self.pools[ty].def;
        let (on, rand_on, off, rand_off, phase) = (d.on_time, d.rand_on, d.off_time, d.rand_off, d.phase);
        let t = self.clock;
        let start = if rand_on != 0.0 || rand_off != 0.0 {
            t
        } else {
            let p = f64::from(on + off);
            if p > 0.0 {
                let mut w = ((t / p).trunc() + 1.0) * p + f64::from(phase);
                if t < w {
                    loop {
                        w -= p;
                        if w <= t {
                            break;
                        }
                    }
                }
                w
            } else {
                f64::from(phase)
            }
        };
        (start, start + f64::from(self.rng.next() * rand_on + on))
    }

    fn new_emitter(ty: usize, position: Vec3, rows: [Vec3; 3], spawn_rows: [Vec3; 3], window: (f64, f64), last_spawn: f64) -> Emitter {
        Emitter {
            ty,
            position,
            rows,
            spawn_rows,
            on: true,
            enabled: true,
            cycles: 1,
            window,
            last_spawn,
            key: None,
            ttl: 0,
            alive: true,
            capacity: 0,
            particles: Vec::new(),
            write: 0,
        }
    }

    /// Start a continuous emitter at a point (0x5dcba0): `cycles` 1 for the point effects of
    /// 0x5dce50 (freed when the next window would start), -1 for a VFX `Particle` key 0x590b80
    /// (switched off then). The first window (0x5c16b0) is rebased to start now; on at once; `rows` is
    /// the spawn rotation (+0x80), the draw frame is the identity at `position`.
    pub fn start_emitter(&mut self, ty: usize, position: Vec3, rows: [Vec3; 3], cycles: i32) {
        if ty >= self.pools.len() {
            return;
        }
        let (w0, w1) = self.first_window(ty);
        let now = self.clock;
        let mut e = Self::new_emitter(ty, position, IDENTITY, rows, (now, w1 - (w0 - now)), now);
        e.cycles = cycles;
        self.emitters.push(e);
    }

    /// Keyed call 0x41f7f0: refresh the live emitter with this key and type (draw position and frame,
    /// ttl 1), or create one (0x5d7010: endless windows from 0x5c16b0 without the rebase, off until the
    /// end of its first update, last spawn = min(T, window end), spawn rotation the identity, the given
    /// frame as the draw frame).
    pub fn keyed(&mut self, ty: usize, position: Vec3, rows: [Vec3; 3], key: u64) {
        if let Some(e) = self.emitters.iter_mut().find(|e| e.alive && e.key == Some(key) && e.ty == ty) {
            e.position = position;
            e.rows = rows;
            e.ttl = 1;
            return;
        }
        if ty >= self.pools.len() || self.emitters.iter().filter(|e| e.alive && e.key.is_some()).count() >= 64 {
            return;
        }
        let (w0, w1) = self.first_window(ty);
        let last = if self.clock <= w1 { self.clock } else { w1 };
        let mut e = Self::new_emitter(ty, position, rows, IDENTITY, (w0, w1), last);
        e.on = false;
        e.cycles = 0;
        e.key = Some(key);
        e.ttl = 1;
        self.emitters.push(e);
    }

    /// Per-frame update 0x5d7d40 of every live continuous emitter, before the clock advance: the
    /// camera-distance gate (CutOn / CutOff unless +0x2f3 or draw flag 4), the ring allocation, then
    /// spawn times `last + min(thinning, 1) / pps` while `t < T + dt` (at most 99), with the window state
    /// machine: past the window end an off gap `OffTime + r RandOff` is scheduled and t jumps over it
    /// (no spawn); past the gap the next window `OnTime + r RandOn` opens and the cycle count runs.
    /// Off emitters still step their windows. An off emitter within range is switched on at the end.
    fn run_emitters(&mut self, dt: f32) {
        let end = self.clock + f64::from(dt);
        let camera = self.camera;
        let mut emitters = std::mem::take(&mut self.emitters);
        let mut spawned = 0u64;
        for e in emitters.iter_mut().filter(|e| e.alive) {
            let pool = &self.pools[e.ty];
            let def = &pool.def;
            let rng = &mut self.rng;
            let dist = camera.map_or(0.0, |c| (e.position - c).length());
            let gated = !def.ignore_cut && def.draw_flag != 4;
            if e.on && gated && (dist < def.cut_on || (def.cut_off > 0.0 && dist > def.cut_off)) {
                e.on = false;
            }
            if !e.enabled {
                e.on = false;
            }
            if e.on && e.capacity == 0 {
                e.capacity = ring_capacity(def);
            }
            let q = if def.thinning < 1.0 { def.thinning } else { 1.0 };
            // pps <= 0 would re-spawn at one time up to 99 times a frame natively [no shipped
            // continuous use]; such an emitter does not spawn here.
            let step = if def.pps > 0.0 && q > 0.0 { f64::from(1.0 / (def.pps / q)) } else { 0.0 };
            let mut t = e.last_spawn + step;
            let mut n = 0;
            while step > 0.0 && t < end {
                n += 1;
                if n > 99 {
                    break;
                }
                let mut gap = 0.0f64;
                if e.window.1 < t {
                    let mut c = 0;
                    loop {
                        if t <= e.window.0 {
                            break;
                        }
                        c += 1;
                        if c > 99 {
                            break;
                        }
                        gap = 0.0;
                        if e.window.0 < e.window.1 {
                            gap = f64::from(rng.next() * def.rand_off + def.off_time);
                            e.window.0 = gap + e.window.1;
                        } else {
                            e.window.1 = f64::from(rng.next() * def.rand_on + def.on_time) + e.window.0;
                            if e.cycles > 0 {
                                e.cycles -= 1;
                                if e.cycles == 0 {
                                    e.alive = false;
                                    t += 99999.0;
                                }
                            }
                            if e.cycles < 0 {
                                e.cycles += 1;
                                if e.cycles == 0 {
                                    // Switched off; its VFX instance frees it shortly after (live: ~0.04 s
                                    // for SmokeCloud4) [the window edges until then are not stepped].
                                    e.enabled = false;
                                    e.on = false;
                                    e.alive = false;
                                }
                            }
                        }
                        if !(e.window.1 < t) {
                            break;
                        }
                    }
                }
                if gap <= 0.0 {
                    if e.on && e.capacity > 0 {
                        let (offset, velocity) = Self::initial(def, rng, e.spawn_rows, (t - e.window.0) as f32);
                        let base = Particle { position: offset, birth: t, velocity, inv_life64: 64.0 / def.life };
                        for p in Self::records(def, base) {
                            if e.write >= e.capacity {
                                e.write = 0;
                            }
                            if e.particles.len() <= e.write {
                                e.particles.push(p);
                            } else {
                                e.particles[e.write] = p;
                            }
                            e.write += 1;
                        }
                        spawned += 1;
                    }
                } else {
                    t += gap;
                }
                e.last_spawn = t;
                t += step;
            }
            if e.alive && !e.on && e.enabled && dist >= def.cut_on && (def.cut_off == 0.0 || dist <= def.cut_off) {
                e.on = true;
            }
        }
        self.emitted += spawned;
        // Keyed emitters age once per frame (0x41f920) and are freed when the calls stop.
        for e in emitters.iter_mut().filter(|e| e.alive && e.key.is_some()) {
            e.ttl -= 1;
            if e.ttl < 0 {
                e.alive = false;
            }
        }
        self.emitters = emitters;
    }

    /// Advance the clock by the frame dt (0x5dcfb0) and drop particles past their life (a freed
    /// emitter goes once its last particle has died: page expiry 0x5c0d10).
    pub fn advance(&mut self, dt: f32) {
        self.run_emitters(dt);
        self.clock += f64::from(dt);
        let clock = self.clock;
        let live = |p: &Particle| ((clock - p.birth) as f32) * p.inv_life64 < 63.0;
        for pool in &mut self.pools {
            pool.particles.retain(live);
            pool.write = 0;
        }
        self.emitters.retain(|e| e.alive || e.particles.iter().any(live));
    }

    /// Quads to draw this frame (renderer 0x55e5a0): age from the clock, analytic position, LUT
    /// interpolation between entries idx and idx+1 (colour from idx), camera cut-off plane.
    pub fn quads(&self, camera_position: Vec3, camera_forward: Vec3) -> Vec<Quad> {
        self.quads_at(self.clock, camera_position, camera_forward)
    }

    fn quad(def: &TypeDef, lut: &Lut, p: &Particle, clock: f64, frame: Option<(&[Vec3; 3], Vec3)>, camera: (Vec3, Vec3)) -> Option<Quad> {
        let age = (clock - p.birth) as f32;
        let u = age * p.inv_life64;
        if !(u >= 0.0) {
            return None;
        }
        let idx = u as i32;
        if !(0..63).contains(&idx) {
            return None;
        }
        let f = u - idx as f32;
        let (e0, e1) = (&lut.entries[idx as usize], &lut.entries[idx as usize + 1]);
        let c = [0, 1, 2].map(|k| e0.corners[k] * (1.0 - f) + e1.corners[k] * f);
        let local = p.position + p.velocity * age + Vec3::Y * (0.945 * def.gravity * age * age);
        let centre = match frame {
            Some((rows, t)) => rows[0] * local.x + rows[1] * local.y + rows[2] * local.z + t,
            None => local,
        };
        if (centre - camera.0).dot(camera.1) < def.camera_cut_off {
            return None;
        }
        Some(Quad { centre, corners: [c[0], c[1], c[2], c[0] + c[2] - c[1]], argb: e0.argb, uv: lut.uv, blend: def.blend })
    }

    /// Quads at another clock value (a host drawing between two simulation steps: the analytic motion
    /// and the LUT are evaluated at `clock`; particles not yet born then are skipped). Emitter particles
    /// go through the emitter's current draw frame.
    pub fn quads_at(&self, clock: f64, camera_position: Vec3, camera_forward: Vec3) -> Vec<Quad> {
        let camera = (camera_position, camera_forward);
        let mut out = Vec::new();
        for pool in &self.pools {
            out.extend(pool.particles.iter().filter_map(|p| Self::quad(&pool.def, &pool.lut, p, clock, None, camera)));
        }
        for e in &self.emitters {
            let pool = &self.pools[e.ty];
            out.extend(e.particles.iter().filter_map(|p| Self::quad(&pool.def, &pool.lut, p, clock, Some((&e.rows, e.position)), camera)));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_variants() {
        let mut d = def();
        d.name = "FootImpact".into();
        d.width = [(0.0, 2.0); 8];
        d.emitter_vel = 4.0;
        d.emitter = 6;
        d.start = [1.0, 2.0, 3.0];
        let mut sys = System::new(vec![d]);
        assert_eq!(sys.scaled(0, 1.0), 0);
        assert_eq!(sys.scaled(0, 0.95), 0); // within 10 % of the base
        let half = sys.scaled(0, 0.5);
        assert_eq!(half, 1);
        assert_eq!(sys.pools[1].def.width[0].1, 1.0);
        assert_eq!(sys.pools[1].def.emitter_vel, 2.0);
        assert_eq!(sys.pools[1].def.start, [0.5, 2.0, 3.0]);
        assert_eq!(sys.scaled(0, 0.52), 1); // reuses the 0.5 copy
        assert_eq!(sys.scaled(1, 0.75), 2); // a variant resolves to its base first
        assert_eq!(sys.find("FootImpact"), Some(0));
    }

    fn def() -> TypeDef {
        let mut e: Envelope = [(0.0, 0.0); 8];
        e[0] = (0.0, 4096.0);
        e[1] = (1.0, 4096.0);
        TypeDef {
            name: "test".into(),
            emitter: 0,
            blend: 0,
            thinning: 4.0,
            cut_off: 200.0,
            draw_cut_off: 0.0,
            camera_cut_off: 0.0,
            emitter_vel: 0.0,
            variation: [0.0; 3],
            start: [0.0; 3],
            gravity: 0.0,
            life: 1.0,
            jibber: [0.0; 4],
            colour: [(0.0, [64, 64, 64, 255]), (1.0, [64, 64, 64, 255]), (0.0, [0; 4]), (0.0, [0; 4]), (0.0, [0; 4]), (0.0, [0; 4]), (0.0, [0; 4]), (0.0, [0; 4])],
            alpha: e,
            width: e,
            height: e,
            rotation: [(0.0, 0.0); 8],
            uv: [524288.0, 524288.0, 524288.0 + 63.0, 524288.0 + 63.0],
            ghosts: 0,
            ghost_separation: 0.0,
            pps: 30.0,
            on_time: 0.5,
            rand_on: 0.0,
            capacity: 32,
            phase: 0.0,
            off_time: 0.0,
            rand_off: 0.0,
            cut_on: 0.0,
            ignore_cut: false,
            draw_flag: 0,
            drift: [0.0; 3],
        }
    }

    #[test]
    fn grid_emission_lut_and_lifetime() {
        let mut s = System::new(vec![def()]);
        let rot = [Vec3::X, Vec3::Y, Vec3::Z];
        // 60/s on the global grid: one per 1/60 s frame (0 or 2 near the grid edges).
        let mut total = 0;
        for _ in 0..60 {
            total += s.emit(0, Vec3::ZERO, 60.0, 1.0 / 60.0, rot, true);
            s.advance(1.0 / 60.0);
        }
        assert!((59..=61).contains(&total), "{total}");
        let lut = &s.pools[0].lut;
        // Width 4096 -> 1 unit wide; colour doubled to 128.
        let e = lut.entries[10];
        assert!(((e.corners[1].x - e.corners[0].x) - 1.0).abs() < 1e-4);
        assert_eq!(e.argb & 0xff, 128);
        assert_eq!(e.argb >> 24, 255 & (4096u32));
        assert!((lut.uv[2] - 63.0 / 255.0).abs() < 1e-6);
        let quads = s.quads(Vec3::new(0.0, 0.0, -10.0), Vec3::Z);
        assert!(!quads.is_empty());
        // Everything has expired a second later.
        for _ in 0..70 {
            s.advance(1.0 / 60.0);
        }
        assert!(s.quads(Vec3::new(0.0, 0.0, -10.0), Vec3::Z).is_empty());
    }

    fn windowed(on: f32, off: f32, cap: i16) -> TypeDef {
        let mut d = def();
        d.pps = 60.0;
        d.on_time = on;
        d.off_time = off;
        d.capacity = cap;
        d.life = 0.5;
        d
    }

    #[test]
    fn keyed_emitter_windows_ring_and_riding() {
        // Grid windows [k 0.07, k 0.07 + 0.05] (RandOn = RandOff = 0, phase 0), ring of 6.
        let mut s = System::new(vec![windowed(0.05, 0.02, 6)]);
        let dt = 1.0 / 60.0;
        s.keyed(0, Vec3::ZERO, IDENTITY, 7);
        s.advance(dt);
        assert!(s.emitters[0].particles.is_empty(), "off until the end of its first update");
        for f in 1..90 {
            s.keyed(0, Vec3::new(f as f32, 0.0, 0.0), IDENTITY, 7);
            s.advance(dt);
        }
        let e = &s.emitters[0];
        assert_eq!(e.capacity, 6);
        assert_eq!(e.particles.len(), 6, "ring full, oldest overwritten");
        for p in &e.particles {
            let phase = p.birth % 0.07;
            assert!(phase <= 0.05 + 1e-6, "birth {} inside an off gap", p.birth);
        }
        // The first grid time past a window end jumps over the gap without a spawn (live CarBoost1:
        // births .272 .289 .306, then .360): 2-3 spawns per 0.07 s period here.
        assert!((38..=48).contains(&s.emitted), "{}", s.emitted);
        // Particles ride the emitter: every quad is near its current position (x = 89).
        let quads = s.quads(Vec3::new(89.0, 0.0, -10.0), Vec3::Z);
        assert!(!quads.is_empty());
        assert!(quads.iter().all(|q| (q.centre.x - 89.0).abs() < 1.0), "{:?}", quads[0].centre);
        // Calls stop: freed after the ttl runs out, removed once its particles have died.
        s.advance(dt);
        s.advance(dt);
        assert!(!s.emitters[0].alive);
        for _ in 0..40 {
            s.advance(dt);
        }
        assert!(s.emitters.is_empty());
    }

    #[test]
    fn point_emitter_runs_one_window_then_frees() {
        let mut s = System::new(vec![windowed(0.05, 1.0, 32)]);
        let dt = 1.0 / 60.0;
        for _ in 0..18 {
            s.advance(dt);
        }
        let start = s.clock;
        s.start_emitter(0, Vec3::new(1.0, 2.0, 3.0), IDENTITY, 1);
        let mut freed_at = None;
        for f in 0..120 {
            s.advance(dt);
            if freed_at.is_none() && s.emitters.first().is_none_or(|e| !e.alive) {
                freed_at = Some(f);
            }
        }
        let e = s.emitters.len();
        // Freed when the next window would open (start + 0.05 + 1.0), the rest drawn out meanwhile.
        let f = freed_at.expect("freed");
        assert!((60..=66).contains(&f), "{f}");
        assert!(s.emitted >= 2 && s.emitted <= 4, "{}", s.emitted);
        let _ = (e, start);
    }

    #[test]
    fn vfx_drift_moves_the_spawn_point_along_the_window() {
        let mut d = windowed(0.1, 1.0, 32);
        d.drift = [5.0, 0.0, 0.0];
        let mut s = System::new(vec![d]);
        s.start_emitter(0, Vec3::ZERO, IDENTITY, -1);
        for _ in 0..8 {
            s.advance(1.0 / 60.0);
        }
        let e = &s.emitters[0];
        for p in &e.particles {
            assert!((p.position.x - 5.0 * p.birth as f32).abs() < 1e-4, "{:?}", p);
        }
        assert!(e.particles.len() >= 5);
    }
}
