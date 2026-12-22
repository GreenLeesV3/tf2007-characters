//! VFX timelines (vfx.cfg blocks, private particles.md 7): keys fire on the frame whose time span
//! crosses them; `Special` keys animate a vfx_pc.gsc scene object (duration, fades, from->to
//! scale / rotation / move, curve, camera-facing Flags 4); `Particle` keys start an emitter of a
//! particle type at the key matrix. `PART` keys spawn `.par` effects (crate::par) when the player has an effects
//! table (R7.2); SFX keys are reported, not played.
//! Matrices are native row-vector 4x4 (rows = basis, row 3 = translation).
use glam::{Mat4, Vec3};
#[cfg(test)]
use glam::Vec4;

#[derive(Debug, Clone, PartialEq)]
pub enum KeyKind {
    /// Object name and the 24 numbers + curve (see `Special::parse`).
    Special(Special),
    /// Particle type name and the sort priority (low 16 bits of the trailing integer P).
    Particle { kind: String, priority: i32 },
    /// `PART "name" n` (parser 0x587d50): a `.par` type; n is never read (R7.2). `record` = the name resolved against
    /// the effects table at load (key+0x44; None = -1, a miss).
    Part { name: String, record: Option<usize> },
    /// Unported key forms (PART "name" n, SFX ...), kept for reporting.
    Other(String),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Key {
    /// Time from the block start (the last WaitUntil).
    pub time: f32,
    /// The last `Matrix` line (row-vector) and `Flags` value.
    pub matrix: Mat4,
    pub flags: u32,
    pub kind: KeyKind,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Special {
    pub object: String,
    pub duration: f32,
    pub fade_in: f32,
    pub fade_out: f32,
    pub opacity: f32,
    pub scale: [f32; 2],
    /// Rotation X/Y/Z from->to in degrees.
    pub rotation: [[f32; 2]; 3],
    pub movement: [[f32; 2]; 3],
    pub axis_scale: [[f32; 2]; 3],
    pub curve: i32,
}

impl Special {
    /// Parser 0x58bda0 defaults: duration 0 -> 1, fades <= 1e-4 -> 1e-4, opacity 0 -> 1, scales 0 -> 1.
    fn parse(object: &str, v: &[f32], curve: i32) -> Self {
        let one = |x: f32| if x == 0.0 { 1.0 } else { x };
        let pair = |i: usize| [v[i], v[i + 1]];
        Self {
            object: object.to_string(),
            duration: one(v[0]),
            fade_in: v[1].max(1e-4),
            fade_out: v[2].max(1e-4),
            opacity: one(v[3]),
            scale: [one(v[4]), one(v[5])],
            rotation: [pair(6), pair(8), pair(10)],
            movement: [pair(12), pair(14), pair(16)],
            axis_scale: [[one(v[18]), one(v[19])], [one(v[20]), one(v[21])], [one(v[22]), one(v[23])]],
            curve,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    pub name: String,
    pub keys: Vec<Key>,
}

/// Parse vfx.cfg (BEGIN name ... END).
pub fn parse(text: &str) -> Result<Vec<Block>, String> {
    let mut blocks = Vec::new();
    let mut current: Option<Block> = None;
    let (mut time, mut matrix, mut flags) = (0.0f32, Mat4::IDENTITY, 0u32);
    for (n, raw) in text.lines().enumerate() {
        let line = raw.split(';').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let mut words = tokens(line);
        let key = words.remove(0);
        let number = |w: &str| w.parse::<f32>().map_err(|_| format!("vfx.cfg line {}: bad number {w}", n + 1));
        match key.to_ascii_uppercase().as_str() {
            "BEGIN" => {
                current = Some(Block { name: words.first().cloned().unwrap_or_default(), keys: Vec::new() });
                (time, matrix, flags) = (0.0, Mat4::IDENTITY, 0);
            }
            "END" => blocks.extend(current.take()),
            "WAITUNTIL" => time = number(words.first().map(String::as_str).unwrap_or("0"))?,
            "MATRIX" => {
                let v: Vec<f32> = words.iter().map(|w| number(w)).collect::<Result<_, _>>()?;
                if v.len() != 16 {
                    return Err(format!("vfx.cfg line {}: Matrix needs 16 numbers", n + 1));
                }
                matrix = Mat4::from_cols_array(&v.try_into().unwrap());
            }
            "FLAGS" => flags = words.first().and_then(|w| w.parse().ok()).unwrap_or(0),
            "SPECIAL" => {
                let object = words.first().cloned().unwrap_or_default();
                let v: Vec<f32> = words[1..].iter().map(|w| number(w)).collect::<Result<_, _>>()?;
                if v.len() < 25 {
                    return Err(format!("vfx.cfg line {}: Special needs 24 numbers and a curve", n + 1));
                }
                let kind = KeyKind::Special(Special::parse(&object, &v[..24], v[24] as i32));
                if let Some(b) = current.as_mut() {
                    b.keys.push(Key { time, matrix, flags, kind });
                }
            }
            "PART" => {
                let name = words.first().cloned().unwrap_or_default();
                if let Some(b) = current.as_mut() {
                    b.keys.push(Key { time, matrix, flags, kind: KeyKind::Part { name, record: None } });
                }
            }
            "PARTICLE" => {
                let kind = words.first().cloned().unwrap_or_default();
                // `Particle "type" N P` (parser 0x587bf0, REND-7 R7.5) [Observed]: N (+0x48, min 1.0) has no reader;
                // the sort priority is the low 16 bits of P (+0x4c; P <= 0 takes the type's draw-list default from
                // 0x5c18b0, not ported: kept 0). Shipped P = 0x3F800000 (float bits) gives 0.
                let raw: i64 = words.get(2).and_then(|w| w.parse().ok()).unwrap_or(0);
                let priority = if raw > 0 { (raw as u32 & 0xffff) as i32 } else { 0 };
                if let Some(b) = current.as_mut() {
                    b.keys.push(Key { time, matrix, flags, kind: KeyKind::Particle { kind, priority } });
                }
            }
            _ => {
                if let Some(b) = current.as_mut() {
                    b.keys.push(Key { time, matrix, flags, kind: KeyKind::Other(line.to_string()) });
                }
            }
        }
    }
    Ok(blocks)
}

fn tokens(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut chars = line.chars().peekable();
    while let Some(&c) = chars.peek() {
        if c.is_whitespace() {
            chars.next();
        } else if c == '"' {
            chars.next();
            out.push(chars.by_ref().take_while(|&c| c != '"').collect());
        } else {
            let mut w = String::new();
            while let Some(&c) = chars.peek() {
                if c.is_whitespace() {
                    break;
                }
                w.push(c);
                chars.next();
            }
            out.push(w);
        }
    }
    out
}

/// vfxremap.cfg: `VFXRemap VFX_NAME block` ("EffectNeeded" = none).
pub fn parse_remap(text: &str) -> Vec<(String, Option<String>)> {
    text.lines()
        .filter_map(|l| {
            let w = tokens(l.split(';').next().unwrap_or(""));
            (w.len() >= 3 && w[0].eq_ignore_ascii_case("VFXRemap"))
                .then(|| (w[1].clone(), (!w[2].eq_ignore_ascii_case("EffectNeeded")).then(|| w[2].clone())))
        })
        .collect()
}

/// A Special to draw this frame: object, world matrix (row-vector, native), alpha.
#[derive(Debug, Clone, PartialEq)]
pub struct Draw {
    pub instance: u64,
    pub key: usize,
    pub object: String,
    pub matrix: Mat4,
    pub alpha: f32,
}

/// An emitter request from a Particle key: type, position and rotation rows.
#[derive(Debug, Clone, PartialEq)]
pub struct Emit {
    pub instance: u64,
    pub key: usize,
    pub kind: String,
    pub position: Vec3,
    pub rows: [Vec3; 3],
}

#[derive(Debug, Clone)]
pub struct Instance {
    pub id: u64,
    pub block: usize,
    pub matrix: Mat4,
    pub time: f32,
    /// Keys fired, with their fire time.
    fired: Vec<(usize, f32)>,
    /// PART handles (+0xec, 16 slots) with their key (+0x12c), and the moved flag (bit 4: set-matrix / set-position).
    pub parts: Vec<(usize, crate::par::Handle)>,
    pub moved: bool,
}

fn row(m: &Mat4, i: usize) -> Vec3 {
    let c = m.to_cols_array();
    Vec3::new(c[i * 4], c[i * 4 + 1], c[i * 4 + 2])
}

/// Row-vector product A * B (v * A * B). Matrices are stored with the native rows as glam
/// columns (G = A^T), so G_(AB) = (AB)^T = B^T A^T = G_B * G_A.
fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
    *b * *a
}

fn rot_x(a: f32) -> Mat4 {
    let (s, c) = a.sin_cos();
    Mat4::from_cols_array(&[1., 0., 0., 0., 0., c, s, 0., 0., -s, c, 0., 0., 0., 0., 1.])
}
fn rot_y(a: f32) -> Mat4 {
    let (s, c) = a.sin_cos();
    Mat4::from_cols_array(&[c, 0., -s, 0., 0., 1., 0., 0., s, 0., c, 0., 0., 0., 0., 1.])
}
fn rot_z(a: f32) -> Mat4 {
    let (s, c) = a.sin_cos();
    Mat4::from_cols_array(&[c, s, 0., 0., -s, c, 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.])
}

/// The VFX player: blocks, live instances, and per-frame outputs.
#[derive(Debug, Clone, Default)]
pub struct Player {
    pub blocks: Vec<Block>,
    pub instances: Vec<Instance>,
    next_id: u64,
    pub unported: std::collections::BTreeSet<String>,
    /// The `.par` Effects Manager (ticked after the player, 0x4f1b40); None = PART keys reported only.
    pub effects: Option<crate::par::Effects>,
    /// PART keys fired: spawned, and not spawned (name miss, record 0, pool full, all 16 handle slots busy).
    pub parts_fired: u32,
    pub parts_missed: u32,
    /// PART handles freed by the retire rule whose `.par` instance had already freed itself (stale handle).
    pub parts_stale: u32,
}

impl Player {
    pub fn new(blocks: Vec<Block>) -> Self {
        Self { blocks, ..Default::default() }
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.blocks.iter().position(|b| b.name.eq_ignore_ascii_case(name))
    }

    /// Install the effects table and resolve every PART key's name (0x64db80, first match; load order: General.PAR
    /// is loaded before VFX.cfg is parsed).
    pub fn set_effects(&mut self, effects: crate::par::Effects) {
        for b in &mut self.blocks {
            for k in &mut b.keys {
                if let KeyKind::Part { name, record } = &mut k.kind {
                    *record = effects.find(name);
                }
            }
        }
        self.effects = Some(effects);
    }

    /// The Effects-Manager part tick 0x651a50 after `update` (see crate::par::Effects::tick).
    pub fn tick_effects(&mut self, dt: f32, camera: Vec3, ray: &dyn Fn(Vec3, Vec3, f32) -> Option<(f32, Vec3, Vec3)>) -> Vec<crate::par::Event> {
        self.effects.as_mut().map_or_else(Vec::new, |e| e.tick(dt, camera, ray))
    }

    /// Start a block at a world matrix (0x588cc0); the native pool holds 40 instances.
    pub fn start(&mut self, block: usize, matrix: Mat4) -> Option<u64> {
        if self.instances.len() >= 40 {
            return None;
        }
        self.next_id += 1;
        self.instances.push(Instance { id: self.next_id, block, matrix, time: 0.0, fired: Vec::new(), parts: Vec::new(), moved: false });
        Some(self.next_id)
    }

    /// One frame (0x590b80): fire keys with time <= key.t < time + dt in key order, advance time,
    /// then evaluate the live Specials. Returns the Specials to draw and the new emitters.
    /// `camera` is the camera position (native) for Flags 4.
    pub fn update(&mut self, dt: f32, camera: Vec3) -> (Vec<Draw>, Vec<Emit>) {
        let (mut draws, mut emits) = (Vec::new(), Vec::new());
        let blocks = &self.blocks;
        for inst in &mut self.instances {
            let block = &blocks[inst.block];
            for (k, key) in block.keys.iter().enumerate() {
                if inst.time <= key.time && key.time < inst.time + dt {
                    inst.fired.push((k, key.time));
                    let m = mul(&key.matrix, &inst.matrix);
                    match &key.kind {
                        KeyKind::Particle { kind, .. } => {
                            let rows = [row(&m, 0), row(&m, 1), row(&m, 2)].map(|r| r.normalize_or_zero());
                            emits.push(Emit { instance: inst.id, key: k, kind: kind.clone(), position: row(&m, 3), rows });
                        }
                        KeyKind::Other(text) => {
                            self.unported.insert(text.split_whitespace().next().unwrap_or("").to_string());
                        }
                        KeyKind::Part { record, .. } => match self.effects.as_mut() {
                            None => {
                                self.unported.insert("PART".to_string());
                            }
                            Some(effects) => {
                                // Case 1 (0x590e23): skip on a miss or with all 16 slots busy; pos = M row 3, scale = |M row 1|.
                                let spawned = record.filter(|_| inst.parts.len() < 16).and_then(|r| effects.spawn_part_key(r, row(&m, 3), row(&m, 1).length()));
                                match spawned {
                                    Some(h) => {
                                        inst.parts.push((k, h));
                                        self.parts_fired += 1;
                                    }
                                    None => self.parts_missed += 1,
                                }
                            }
                        },
                        KeyKind::Special(_) => {}
                    }
                }
            }
            inst.time += dt;
            for &(k, fired_at) in &inst.fired {
                let key = &block.keys[k];
                let KeyKind::Special(sp) = &key.kind else { continue };
                let t = inst.time - fired_at;
                if !(0.0..sp.duration).contains(&t) {
                    continue;
                }
                let p = t / sp.duration;
                let p = match sp.curve {
                    1 => 1.0 - (std::f32::consts::FRAC_PI_2 * p).cos(),
                    2 => (std::f32::consts::FRAC_PI_2 * p).sin(),
                    _ => p,
                };
                let lerp = |v: [f32; 2]| v[0] + (v[1] - v[0]) * p;
                let alpha = (t / sp.fade_in).min((sp.duration - t) / sp.fade_out).min(1.0).max(0.0) * sp.opacity;
                let s = lerp(sp.scale);
                let scale = Vec3::new(lerp(sp.axis_scale[0]) * s, lerp(sp.axis_scale[1]) * s, lerp(sp.axis_scale[2]) * s);
                // Degrees -> truncated 16-bit units -> radians.
                let angle = |deg: f32| (deg * 182.04445).trunc() * std::f32::consts::TAU / 65536.0;
                let (rx, ry, rz) = (angle(lerp(sp.rotation[0])), angle(lerp(sp.rotation[1])), angle(lerp(sp.rotation[2])));
                let mut m = mul(&key.matrix, &inst.matrix);
                if rx != 0.0 || ry != 0.0 || rz != 0.0 || scale != Vec3::ONE {
                    let local = mul(&mul(&mul(&Mat4::from_scale(scale), &rot_x(rx)), &rot_y(ry)), &rot_z(rz));
                    let t3 = row(&m, 3);
                    let mut rot = m;
                    let mut c = rot.to_cols_array();
                    c[12] = 0.0;
                    c[13] = 0.0;
                    c[14] = 0.0;
                    rot = Mat4::from_cols_array(&c);
                    m = mul(&local, &rot);
                    let mut c = m.to_cols_array();
                    c[12] = t3.x;
                    c[13] = t3.y;
                    c[14] = t3.z;
                    m = Mat4::from_cols_array(&c);
                }
                let mv = Vec3::new(lerp(sp.movement[0]), lerp(sp.movement[1]), lerp(sp.movement[2]));
                if mv != Vec3::ZERO {
                    let offset = if key.flags & (0x10 | 0x40) != 0 {
                        row(&m, 0).normalize_or_zero() * mv.x + row(&m, 1).normalize_or_zero() * mv.y + row(&m, 2).normalize_or_zero() * mv.z
                    } else {
                        mv
                    };
                    let mut c = m.to_cols_array();
                    c[12] += offset.x;
                    c[13] += offset.y;
                    c[14] += offset.z;
                    m = Mat4::from_cols_array(&c);
                }
                if key.flags & 4 != 0 {
                    // 0x58cb40: Z axis toward the camera, up = world up, row lengths kept.
                    let at = row(&m, 3);
                    let z = (camera - at).normalize_or_zero();
                    let x = Vec3::Y.cross(z).normalize_or_zero();
                    let y = z.cross(x);
                    let (lx, ly, lz) = (row(&m, 0).length(), row(&m, 1).length(), row(&m, 2).length());
                    let (x, y, z) = (x * lx, y * ly, z * lz);
                    m = Mat4::from_cols_array(&[x.x, x.y, x.z, 0., y.x, y.y, y.z, 0., z.x, z.y, z.z, 0., at.x, at.y, at.z, 1.]);
                }
                draws.push(Draw { instance: inst.id, key: k, object: sp.object.clone(), matrix: m, alpha });
            }
        }
        // PART loop of the retire 0x58d550..0x58d751: a plain effect (Off + RandOff = 0) is freed now; a timed one
        // once key time + On + RandOn (the maximum, 0x64dca0) is below the instance time; until then it keeps the
        // instance running and, when the instance was moved, follows M row 3 (0x64de50).
        if let Some(effects) = self.effects.as_mut() {
            let blocks = &self.blocks;
            for inst in &mut self.instances {
                let block = &blocks[inst.block];
                let moved = std::mem::take(&mut inst.moved);
                let matrix = inst.matrix;
                let time = inst.time;
                let mut stale = 0;
                inst.parts.retain(|&(k, h)| {
                    let key = &block.keys[k];
                    let KeyKind::Part { record: Some(r), .. } = &key.kind else { return false };
                    let d = &effects.types[*r].def;
                    let done = d.off + d.off_random == 0.0 || key.time + d.on + d.on_random < time;
                    if done {
                        if !effects.free(h) {
                            stale += 1;
                        }
                        return false;
                    }
                    if moved {
                        effects.set_position(h, row(&mul(&key.matrix, &matrix), 3));
                    }
                    true
                });
                self.parts_stale += stale;
            }
        }
        // Retire (0x58d030): finished once every key has fired, its Special has run out and no PART is alive.
        let blocks = &self.blocks;
        self.instances.retain(|inst| {
            let block = &blocks[inst.block];
            let end = block
                .keys
                .iter()
                .map(|k| match &k.kind {
                    KeyKind::Special(sp) => k.time + sp.duration,
                    _ => k.time,
                })
                .fold(0.0f32, f32::max);
            inst.time < end + 1e-4 || !inst.parts.is_empty()
        });
        (draws, emits)
    }

    /// Whether an instance is still running (0x588f50).
    pub fn alive(&self, id: u64) -> bool {
        self.instances.iter().any(|i| i.id == id)
    }

    /// Replace a live instance's world matrix (0x513000 -> 0x588e40: the on-foot muzzle glue). False when gone.
    pub fn set_matrix(&mut self, id: u64, matrix: Mat4) -> bool {
        self.instances.iter_mut().find(|i| i.id == id).map(|i| {
            i.matrix = matrix;
            i.moved = true;
        }).is_some()
    }

    /// Replace a live instance's position only (0x513020 -> 0x588ec0: the vehicle weapon point glue).
    pub fn set_position(&mut self, id: u64, position: Vec3) -> bool {
        self.instances.iter_mut().find(|i| i.id == id).map(|i| {
            i.matrix.w_axis = position.extend(1.0);
            i.moved = true;
        }).is_some()
    }

    /// Stop an instance (0x58cf60): its PART handles are freed (0x589040..0x589072).
    pub fn stop(&mut self, id: u64) {
        if let (Some(effects), Some(inst)) = (self.effects.as_mut(), self.instances.iter().find(|i| i.id == id)) {
            for &(_, h) in &inst.parts {
                effects.free(h);
            }
        }
        self.instances.retain(|i| i.id != id);
    }
}

/// The spawn matrix of a muzzle effect (0x4154f0 -> 0x615d40): at `from`, z along `direction`, x = up x z with up
/// = +y, y = z x x (each normalised), native row-vector form (rows as this module's glam columns).
pub fn look_at(from: Vec3, direction: Vec3) -> Mat4 {
    let f = direction.normalize_or_zero();
    let r = Vec3::Y.cross(f).normalize_or_zero();
    let u = f.cross(r).normalize_or_zero();
    Mat4::from_cols(r.extend(0.0), u.extend(0.0), f.extend(0.0), from.extend(1.0))
}

/// Where a muzzle effect is kept each frame (0x43ba90).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Glue {
    /// On foot: the action slot's full world matrix (code 0 -> slot 11 MISSILEPOS; code 1 -> slot 12 when it is
    /// active, else 11; code 2 -> slot 1).
    Matrix(Mat4),
    /// Vehicle form: the vehicle weapon point's position only (the spawn orientation stays).
    Position(Vec3),
}

/// A weapon's live muzzle-effect handles (weapon record +0x50: 8 handles, +0x60: 8 age bytes).
#[derive(Debug, Clone, Default)]
pub struct MuzzleHandles {
    /// (instance id, slot code 0..7, vehicle flag) per handle slot.
    pub slots: [Option<(u64, u8, bool)>; 8],
    pub ages: [u8; 8],
    /// Handles taken over because all 8 were busy (0x4154f0's full-table path; never reached live).
    pub evicted: u32,
}

impl MuzzleHandles {
    /// Record a started effect (0x4154f0): the first free slot; with all 8 busy the slot the routine picks
    /// (it compares the running index with the age bytes, as read: index = (age[1] != 0), then for k = 2..7
    /// index = k when index < age[k]) loses its effect.
    pub fn insert(&mut self, player: &mut Player, id: u64, code: u8, vehicle: bool) {
        let k = match self.slots.iter().position(Option::is_none) {
            Some(k) => k,
            None => {
                let mut k = usize::from(self.ages[1] != 0);
                for j in 2..8 {
                    if (k as u8) < self.ages[j] {
                        k = j;
                    }
                }
                if let Some((old, _, _)) = self.slots[k] {
                    player.stop(old);
                }
                self.evicted += 1;
                k
            }
        };
        self.slots[k] = Some((id, code, vehicle));
        self.ages[k] = 0;
    }

    /// One frame (0x43ba90): free finished effects; age and glue the live ones. `frame(code, vehicle)` gives the
    /// glue target (None leaves the effect where it is).
    pub fn glue(&mut self, player: &mut Player, frame: impl Fn(u8, bool) -> Option<Glue>) {
        for k in 0..8 {
            let Some((id, code, vehicle)) = self.slots[k] else { continue };
            if !player.alive(id) {
                self.slots[k] = None;
                self.ages[k] = 0;
                continue;
            }
            self.ages[k] = self.ages[k].wrapping_add(1);
            match frame(code, vehicle) {
                Some(Glue::Matrix(m)) => {
                    player.set_matrix(id, m);
                }
                Some(Glue::Position(p)) => {
                    player.set_position(id, p);
                }
                None => {}
            }
        }
    }
}

#[cfg(test)]
mod muzzle_tests {
    use super::*;

    fn block() -> Block {
        parse("BEGIN\tMUZ_test\n\tWaitUntil\t0.00\n\tMatrix\t\t1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1\n\tSpecial\t\"Obj\"\t0.50 0.00 0.20 1.00 1 1 0 0 0 0 0 0 0 0 0 0 0 0 1 1 1 1 1 1 0\nEND\n").unwrap().remove(0)
    }

    #[test]
    fn look_at_is_level_and_points_along_the_shot() {
        let m = look_at(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.0, -2.0));
        assert_eq!(m.z_axis.truncate(), Vec3::new(0.0, 0.0, -1.0));
        assert_eq!(m.x_axis.y, 0.0);
        assert!((m.x_axis.truncate().cross(m.y_axis.truncate()) - m.z_axis.truncate()).length() < 1e-6);
        assert_eq!(m.w_axis, Vec4::new(1.0, 2.0, 3.0, 1.0));
    }

    #[test]
    fn handles_glue_age_and_free() {
        let mut player = Player::new(vec![block()]);
        let mut h = MuzzleHandles::default();
        let a = player.start(0, look_at(Vec3::ZERO, Vec3::Z)).unwrap();
        h.insert(&mut player, a, 0, false);
        let b = player.start(0, look_at(Vec3::ZERO, Vec3::Z)).unwrap();
        h.insert(&mut player, b, 1, false);
        let slot11 = Mat4::from_translation(Vec3::new(5.0, 0.0, 0.0));
        let slot12 = Mat4::from_translation(Vec3::new(6.0, 0.0, 0.0));
        h.glue(&mut player, |code, _| Some(Glue::Matrix(if code == 1 { slot12 } else { slot11 })));
        assert_eq!(player.instances[0].matrix, slot11);
        assert_eq!(player.instances[1].matrix, slot12);
        assert_eq!(h.ages[..2], [1, 1]);
        // Vehicle glue moves the position only.
        let c = player.start(0, look_at(Vec3::ZERO, Vec3::X)).unwrap();
        h.insert(&mut player, c, 0, true);
        h.glue(&mut player, |code, vehicle| Some(if vehicle { Glue::Position(Vec3::new(0.0, 9.0, 0.0)) } else { Glue::Matrix(if code == 1 { slot12 } else { slot11 }) }));
        assert_eq!(player.instances[2].matrix.z_axis.truncate(), Vec3::X);
        assert_eq!(player.instances[2].matrix.w_axis.truncate(), Vec3::new(0.0, 9.0, 0.0));
        // Finished effects free their slot; the next effect takes the first free one.
        player.stop(a);
        h.glue(&mut player, |_, _| None);
        assert!(h.slots[0].is_none());
        let d = player.start(0, Mat4::IDENTITY).unwrap();
        h.insert(&mut player, d, 0, false);
        assert_eq!(h.slots[0].map(|s| s.0), Some(d));
    }

    #[test]
    fn full_table_takes_the_slot_the_routine_picks() {
        let mut player = Player::new(vec![block()]);
        let mut h = MuzzleHandles::default();
        for _ in 0..8 {
            let id = player.start(0, Mat4::IDENTITY).unwrap();
            h.insert(&mut player, id, 0, false);
        }
        h.ages = [9, 8, 7, 6, 5, 4, 3, 2];
        let id = player.start(0, Mat4::IDENTITY).unwrap();
        h.insert(&mut player, id, 0, false);
        // index 1 (age[1] != 0); 1 < 7 -> 2; 2 < 6 -> 3; 3 < 5 -> 4; 4 < 4, 3, 2 fail -> slot 4.
        assert_eq!(h.slots[4].map(|s| s.0), Some(id));
        assert_eq!(h.evicted, 1);
        assert_eq!(player.instances.len(), 8);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "BEGIN\tMUZ_optimus1\n\tWaitUntil\t0.00\n\tMatrix\t\t1.00 0.00 0.00 0.00 0.00 1.00 0.00 0.00 0.00 0.00 1.00 0.00 0.00 0.00 0.00 1.00 \n\tSpecial\t\"MUZZ_OptimusFlash1\"\t0.20 0.00 0.20 1.00 3.09 0.01 0 0 180 180 0 0 0 0 0 0 0 0 1 1 1 1 1 1 0\n\tPART\t\"Shells2\"\t1\nEND\n";

    #[test]
    fn muzzle_flash_fades_and_shrinks() {
        let blocks = parse(SAMPLE).unwrap();
        assert_eq!(blocks.len(), 1);
        let mut p = Player::new(blocks);
        p.start(0, Mat4::IDENTITY).unwrap();
        let (d, _) = p.update(0.05, Vec3::new(0.0, 0.0, 10.0));
        assert_eq!(d.len(), 1);
        // t = 0.05: alpha (0.2 - 0.05) / 0.2 = 0.75, scale 3.09 -> 0.01 lerped at 0.25.
        assert!((d[0].alpha - 0.75).abs() < 1e-4, "{}", d[0].alpha);
        let x_len = row(&d[0].matrix, 0).length();
        assert!((x_len - (3.09 + (0.01 - 3.09) * 0.25)).abs() < 1e-3, "{x_len}");
        assert!(p.unported.contains("PART"));
        for _ in 0..4 {
            p.update(0.05, Vec3::Z);
        }
        assert!(p.instances.is_empty(), "retired after 0.2 s");
        // Row-vector composition: key translation (1,0,0) under an instance turned 90 degrees about
        // Y (row X of RotY = (c,0,-s) = (0,0,-1)) and moved to (5,0,0) lands at (5,0,-1).
        let key = Mat4::from_cols_array(&[1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 1., 0., 0., 1.]);
        let place = Mat4::from_cols_array(&[1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 5., 0., 0., 1.]);
        let inst = mul(&rot_y(std::f32::consts::FRAC_PI_2), &place);
        let t = row(&mul(&key, &inst), 3);
        assert!((t - Vec3::new(5.0, 0.0, -1.0)).length() < 1e-5, "{t:?}");
        assert_eq!(parse_remap("VFXRemap VFX_A IMP_X\nVFXRemap VFX_B EffectNeeded")[1].1, None);
    }
}
