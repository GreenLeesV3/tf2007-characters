//! The `.par` effect system (Effects Manager [0x723f8c], tick 0x651a50, draw 0x6524e0; particles.md ".par effect
//! system" P.3-P.6) [Observed static decode; nothing run against the game: APPROXIMATE until LIVE / EMU].
//!
//! A *type* is a `.par` record (64-slot table: the general list first, then the level list; name lookups take the
//! first match). An *instance* (40-slot pool) is an emitter at a position whose On / Off windows run on the effects
//! clock; while a window is on it emits one *part* every 1 / Emits-per-Second. A part (64-slot ring) is a mesh piece
//! with gravity, bounce and spin that carries `.ptl` debris: two trail rates, an impact burst, a die burst and an
//! optional Impact Part (a new one-shot effect where it hits).
//!
//! Host hooks: `ray` = the part collision sweep 0x64e530 along the velocity [its internals are OPEN: the host's world
//! ray stands in, INFERRED]; the events (trails, bursts) go to the `.ptl` particle host. Not modelled: sounds (no
//! shipped type has any), placed instances and their trigger table (none ship), the character flags, Collectible
//! and Real Time Lighting (no reader on this path), the shrink-then-die status bit (no setter).
use glam::{Quat, Vec3};

pub use crate::particles::Lcg;

/// Pool sizes and constants.
pub const TYPES: usize = 64;
pub const INSTANCES: usize = 40;
pub const PARTS: usize = 64;
/// Clone match threshold 0x683914 (|scale / s - 1| below it reuses a record).
pub const CLONE_MATCH: f32 = 1.1;

pub mod flag {
    pub const DIE_WHEN_STOPPED: u32 = 0x1;
    pub const NO_OFFSCREEN_DEATH: u32 = 0x10;
    pub const ROTATE_RANDOMLY: u32 = 0x80;
    pub const NO_BOUNCE: u32 = 0x100;
    pub const PROTECTED: u32 = 0x200;
    pub const IGNORE_TERRAIN: u32 = 0x400;
    pub const FACE_MOVEMENT: u32 = 0x800;
    pub const DISABLE_DRAW: u32 = 0x1000;
    pub const EMITTER_DEBRIS: u32 = 0x20000;
    pub const TRAIL: u32 = 0x40000;
    pub const ORDERED_ROTATE: u32 = 0x100000;
    pub const DEBRIS_STOPS: u32 = 0x200000;
    pub const CUTOFF_TRIGGER: u32 = 0x400000;
}

/// A type slot: the file record plus the runtime words.
#[derive(Debug, Clone)]
pub struct Type {
    pub def: tf_formats::par::PartType,
    /// +0xb0 usable meshes (named, not empty), +0x90 slot 0 = "NULL instance" (0x270f: no model, flag 0x10 forced).
    pub meshes: Vec<String>,
    pub null_mesh: bool,
    /// +0x90 word == -1 (mesh 0 empty): every spawn is refused.
    pub no_mesh_word: bool,
    /// +0x16c last emission clock, +0x170 scale, +0x174 base of a scaled clone.
    pub last_emit: f32,
    pub scale: f32,
    pub base: Option<usize>,
    /// +0xb3 list kind: general (false) or level (true).
    pub level: bool,
}

/// A live instance (0x6c bytes).
#[derive(Debug, Clone, Copy)]
pub struct Instance {
    pub position: Vec3,
    pub record: usize,
    pub last: f32,
    pub start: f32,
    pub end: f32,
    /// +0x33 sequential mesh counter, +0x34 windows left (0 = forever), +0x3d window on.
    pub sequence: u8,
    pub left: u32,
    pub on: bool,
    /// +0x40 camera distance; whether the camera was inside CutOff last tick (flag 0x400000).
    pub distance: f32,
    pub inside: bool,
}

/// A handle to an instance slot: index and the slot's generation (a freed and reused slot does not match).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Handle {
    pub slot: usize,
    pub generation: u32,
}

/// One physical part (0x220 bytes).
#[derive(Debug, Clone)]
pub struct Part {
    pub alive: bool,
    pub record: usize,
    pub position: Vec3,
    pub previous: Vec3,
    pub velocity: Vec3,
    pub rotation: Quat,
    /// Spin axes and rates (rad/s) for Rotate Randomly / Ordered Rotate Randomly.
    pub spin: [(Vec3, f32); 3],
    pub age: f32,
    pub life: f32,
    /// A life that starts <= 0 never runs out.
    pub mortal: bool,
    pub gravity: f32,
    pub bounce: f32,
    pub flags: u32,
    pub stopped: bool,
    /// +0xe0 collision radius, ramping to 0.1 over 0.5 s.
    pub radius: f32,
    pub mesh: Option<String>,
    pub instance_scale: f32,
    pub debris_scale: f32,
    pub tint: [f32; 3],
}

impl Default for Part {
    fn default() -> Self {
        Self {
            alive: false,
            record: 0,
            position: Vec3::ZERO,
            previous: Vec3::ZERO,
            velocity: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            spin: [(Vec3::ZERO, 0.0); 3],
            age: 0.0,
            life: 0.0,
            mortal: true,
            gravity: 0.0,
            bounce: 0.0,
            flags: 0,
            stopped: false,
            radius: 0.0,
            mesh: None,
            instance_scale: 1.0,
            debris_scale: 1.0,
            tint: [1.0; 3],
        }
    }
}

/// What a tick asks the `.ptl` particle host to do.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// Per-frame rate emission 0x5d6f80 (type, position, particles per second, debris scale).
    Trail { kind: String, position: Vec3, rate: f32, scale: f32 },
    /// One-cycle burst 0x5dce80 (impact: oriented to the normal; die: at the part).
    Burst { kind: String, position: Vec3, normal: Option<Vec3>, scale: f32 },
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub spawned_instances: u32,
    pub refused_instances: u32,
    pub parts_emitted: u32,
    pub parts_refused: u32,
    pub parts_stolen: u32,
    pub impacts: u32,
    pub deaths: u32,
    /// Deaths from the draw pass (0x6524e0 -> 0x64d950): model not drawn (culled or missing) without flag 0x10.
    pub draw_deaths: u32,
    pub clones: u32,
    pub clones_freed: u32,
    /// PART keys that resolved to record 0 (the timed path rejects it: 0x64df70 quirk).
    pub record_zero: u32,
    /// Plain (looping, Off = 0) PART spawns: never in shipped data; window alignment 0x64da00 approximated.
    pub plain_spawns: u32,
}

#[derive(Debug, Clone)]
pub struct Effects {
    pub types: Vec<Type>,
    pub instances: [Option<Instance>; INSTANCES],
    generations: [u32; INSTANCES],
    pub parts: Vec<Part>,
    cursor: usize,
    pub clock: f32,
    pub rng: Lcg,
    ticks: u32,
    pub stats: Stats,
}

impl Default for Effects {
    fn default() -> Self {
        Self {
            types: Vec::new(),
            instances: [None; INSTANCES],
            generations: [0; INSTANCES],
            parts: vec![Part::default(); PARTS],
            cursor: 0,
            clock: 0.0,
            // RNG 0x618510 on the seed word 0x6f3620 (initial 0x005c0999).
            rng: Lcg(0x005c_0999),
            ticks: 0,
            stats: Stats::default(),
        }
    }
}

fn units(a: i32) -> f32 {
    a as f32 * std::f32::consts::TAU / 65536.0
}

impl Effects {
    /// Load a list (general first, then the level's): records past 64 in total are dropped (0x64f3f7).
    pub fn load(&mut self, records: Vec<tf_formats::par::PartType>, level: bool) -> usize {
        let mut added = 0;
        for def in records {
            if self.types.len() >= TYPES {
                break;
            }
            let meshes: Vec<String> = def.meshes.iter().filter(|m| !m.is_empty()).cloned().collect();
            let null_mesh = def.meshes[0].eq_ignore_ascii_case("NULL instance");
            let no_mesh_word = def.meshes[0].is_empty();
            let mut def = def;
            if null_mesh {
                def.flags |= flag::NO_OFFSCREEN_DEATH;
            }
            self.types.push(Type { def, meshes, null_mesh, no_mesh_word, last_emit: 0.0, scale: 1.0, base: None, level });
            added += 1;
        }
        added
    }

    /// Name lookup 0x64db80: the first match (16-character compare).
    pub fn find(&self, name: &str) -> Option<usize> {
        let key: String = name.chars().take(16).collect();
        self.types.iter().position(|t| t.base.is_none() && t.def.name.chars().take(16).collect::<String>().eq_ignore_ascii_case(&key))
    }

    pub fn live_instances(&self) -> usize {
        self.instances.iter().flatten().count()
    }

    pub fn live_parts(&self) -> usize {
        self.parts.iter().filter(|p| p.alive).count()
    }

    /// Part death 0x64d950 called from the draw pass 0x6524e0 [Observed]: a live part whose model reports "not drawn"
    /// (culled by 0x582d10, or no model) dies unless its type has flag 0x10 (status 0x100 overrides 0x10; its setter
    /// is unknown, never set here). Same death as the tick's: slot cleared, Die Debris bursts once at the part.
    pub fn kill(&mut self, i: usize) -> Option<Event> {
        let p = self.parts.get(i).filter(|p| p.alive)?.clone();
        self.parts[i].alive = false;
        self.stats.deaths += 1;
        self.stats.draw_deaths += 1;
        let def = &self.types[p.record].def;
        (!def.die_debris.is_empty())
            .then(|| Event::Burst { kind: def.die_debris.clone(), position: p.position, normal: None, scale: p.debris_scale })
    }

    pub fn instance(&self, h: Handle) -> Option<&Instance> {
        (self.generations[h.slot] == h.generation).then(|| self.instances[h.slot].as_ref()).flatten()
    }

    /// 0x64de50: move a live instance.
    pub fn set_position(&mut self, h: Handle, position: Vec3) -> bool {
        if self.generations[h.slot] != h.generation {
            return false;
        }
        self.instances[h.slot].as_mut().map(|i| i.position = position).is_some()
    }

    /// 0x64de20: mark the instance free (its parts keep their own lives). False for a stale handle.
    pub fn free(&mut self, h: Handle) -> bool {
        if self.generations[h.slot] != h.generation || self.instances[h.slot].is_none() {
            return false;
        }
        self.release(h.slot);
        true
    }

    fn release(&mut self, slot: usize) {
        self.instances[slot] = None;
        self.generations[slot] = self.generations[slot].wrapping_add(1);
    }

    /// 0x64dd00: a free instance at `position` with angles 0, refused at 40 or when the mesh word is -1.
    fn take_instance(&mut self, record: usize, position: Vec3) -> Option<Handle> {
        if self.types[record].no_mesh_word {
            self.stats.refused_instances += 1;
            return None;
        }
        let Some(slot) = self.instances.iter().position(Option::is_none) else {
            self.stats.refused_instances += 1;
            return None;
        };
        self.instances[slot] = Some(Instance { position, record, last: self.clock, start: self.clock, end: self.clock, sequence: 0, left: 0, on: true, distance: 9999.9, inside: false });
        self.stats.spawned_instances += 1;
        Some(Handle { slot, generation: self.generations[slot] })
    }

    /// One-shot spawn 0x64ded0(rec, pos, n): start = clock, end = clock + On + U RandOn, last = clock - 1 / eps (the
    /// first part on the next tick), n windows.
    pub fn spawn(&mut self, record: usize, position: Vec3, windows: u32) -> Option<Handle> {
        let h = self.take_instance(record, position)?;
        let d = &self.types[record].def;
        let (on, on_random, eps) = (d.on, d.on_random, d.emits_per_second);
        let u = self.rng.next();
        let clock = self.clock;
        let i = self.instances[h.slot].as_mut().expect("taken");
        i.start = clock;
        i.end = clock + on + u * on_random;
        i.last = clock - 1.0 / eps;
        i.left = windows;
        i.on = true;
        Some(h)
    }

    /// The scale lookup 0x64df70: 1.0 is the base record; below 0.01 clamps; the record (base or clone of it) with
    /// |scale / s - 1| smallest and below 1.1 is reused; otherwise a scaled clone (0x648140) takes a free slot.
    /// Rejects record 0 (`cmp esi, 1 / jl` quirk). None = no spawn.
    pub fn scaled(&mut self, record: usize, scale: f32) -> Option<usize> {
        if record < 1 || record > TYPES {
            self.stats.record_zero += 1;
            return None;
        }
        if scale == 1.0 {
            return Some(record);
        }
        let scale = scale.max(0.01);
        let mut best = (record, (scale - 1.0).abs());
        for (k, t) in self.types.iter().enumerate() {
            if t.base == Some(record) {
                let m = (scale / t.scale - 1.0).abs();
                if m < best.1 {
                    best = (k, m);
                }
            }
        }
        if best.1 < CLONE_MATCH {
            return Some(best.0);
        }
        if self.types.len() >= TYPES {
            return Some(record);
        }
        let mut t = self.types[record].clone();
        let d = &mut t.def;
        // 0x648140: +0xb4, +0xb8, +0xc4, +0xc8, +0xd4..+0xe8 and +0x15c [particles.md P.3 offset list].
        d.instance_scale *= scale;
        d.debris_scale *= scale;
        d.emit_velocity *= scale;
        d.gravity *= scale;
        for v in d.start.iter_mut().chain(d.emit.iter_mut()) {
            *v *= scale;
        }
        d.cutoff *= scale;
        d.name = format!("{}{:03}", d.name, self.types.len());
        t.last_emit = self.clock;
        t.scale = scale;
        t.base = Some(record);
        self.types.push(t);
        self.stats.clones += 1;
        Some(self.types.len() - 1)
    }

    /// A VFX `PART` key (R7.2): the timed path 0x64e400 when Off + RandOff > 0 (every shipped type), else the plain
    /// looping instance (0x64df70 then 0x64dd00).
    pub fn spawn_part_key(&mut self, record: usize, position: Vec3, scale: f32) -> Option<Handle> {
        let d = &self.types[record].def;
        if d.off + d.off_random > 0.0 {
            let r = self.scaled(record, scale)?;
            self.spawn(r, position, 1)
        } else {
            self.stats.plain_spawns += 1;
            let r = self.scaled(record, scale).unwrap_or(record);
            let h = self.take_instance(r, position)?;
            let d = &self.types[r].def;
            let (on, eps) = (d.on, d.emits_per_second);
            let clock = self.clock;
            let i = self.instances[h.slot].as_mut().expect("taken");
            i.end = clock + on;
            i.last = clock - 1.0 / eps;
            Some(h)
        }
    }

    /// The Effects-Manager tick 0x651a50(dt) after the VFX player: clock, clone sweep, instances, parts.
    /// `camera` is the camera position; `ray(origin, dir, len)` returns (distance, point, normal) of the first world
    /// hit along a unit direction.
    pub fn tick(&mut self, dt: f32, camera: Vec3, ray: &dyn Fn(Vec3, Vec3, f32) -> Option<(f32, Vec3, Vec3)>) -> Vec<Event> {
        let mut events = Vec::new();
        self.ticks = self.ticks.wrapping_add(1);
        // Clone sweep 0x650980: one record every 6th tick; a clone 5 s past its last emission goes, with its
        // instances.
        if self.ticks % 6 == 0 && !self.types.is_empty() {
            let k = (self.ticks / 6) as usize % self.types.len();
            if self.types[k].base.is_some() && self.types[k].last_emit + 5.0 < self.clock {
                for slot in 0..INSTANCES {
                    if self.instances[slot].is_some_and(|i| i.record == k) {
                        self.release(slot);
                    }
                }
                // Keep indices stable: the slot stays as a dead clone (never matched again).
                self.types[k].base = Some(usize::MAX);
                self.stats.clones_freed += 1;
            }
        }
        for slot in 0..INSTANCES {
            self.tick_instance(slot, dt, camera);
        }
        self.clock += dt;
        for i in 0..PARTS {
            if self.parts[i].alive {
                self.tick_part(i, dt, ray, &mut events);
            }
        }
        // Rebase 0x64d5f0: past 900 s every stored time moves by -800.
        if self.clock > 900.0 {
            self.clock -= 800.0;
            for i in self.instances.iter_mut().flatten() {
                i.last -= 800.0;
                i.start -= 800.0;
                i.end -= 800.0;
            }
            for t in &mut self.types {
                t.last_emit -= 800.0;
            }
        }
        events
    }

    /// Instance tick 0x650a40 (P.4) for spawned instances (no trigger table).
    fn tick_instance(&mut self, slot: usize, dt: f32, camera: Vec3) {
        let Some(mut inst) = self.instances[slot] else { return };
        let def = self.types[inst.record].def.clone();
        inst.distance = (camera - inst.position).length();
        let inside = def.cutoff == 0.0 || inst.distance < def.cutoff;
        if def.flags & flag::CUTOFF_TRIGGER != 0 {
            if inside && !inst.inside {
                // Crossing into CutOff Rad starts a fresh window now.
                inst.start = self.clock;
                let u = self.rng.next();
                inst.end = self.clock + def.on + u * def.on_random;
                inst.on = true;
            } else if !inside && !inst.on {
                // Outside during an off window: the off timer is frozen.
                inst.start += dt;
                inst.end += dt;
                inst.last += dt;
            }
        }
        inst.inside = inside;
        let step = 1.0 / def.emits_per_second;
        let mut freed = false;
        for _ in 0..100 {
            let mut next = inst.last + step;
            if !(next < self.clock + dt) {
                break;
            }
            if next >= inst.end && next > inst.start {
                if inst.on {
                    // on -> off: the next window starts after Off + U RandOff; nothing is emitted in the gap.
                    let u = self.rng.next();
                    inst.start = inst.end + def.off + u * def.off_random;
                    next = inst.start + 0.001;
                    inst.on = false;
                } else {
                    // off -> on: a new window; a counted instance frees itself when its windows run out.
                    let u = self.rng.next();
                    inst.end = inst.start + def.on + u * def.on_random;
                    inst.on = true;
                    if inst.left > 0 {
                        inst.left -= 1;
                        if inst.left == 0 {
                            freed = true;
                            break;
                        }
                    }
                }
            } else if inst.on && inside {
                self.emit(&mut inst, slot);
                self.types[inst.record].last_emit = next;
            }
            inst.last = next;
        }
        if freed {
            self.release(slot);
        } else {
            self.instances[slot] = Some(inst);
        }
    }

    /// Emit one part (P.5, 0x650ec6..0x6513f8 -> 0x650290).
    fn emit(&mut self, inst: &mut Instance, _slot: usize) {
        let t = &self.types[inst.record];
        let d = t.def.clone();
        let meshes = t.meshes.clone();
        let null_mesh = t.null_mesh;
        let r = &mut self.rng;
        let spread = |r: &mut Lcg, a: f32| (2.0 * r.next() - 1.0) * a;
        // Angles of a spawned instance are 0: the box and the velocity stay world-aligned.
        let start = inst.position + Vec3::new(spread(r, d.start[0]), spread(r, d.start[1]), spread(r, d.start[2]));
        let velocity = Vec3::new(0.0, d.emit_velocity, 0.0) + Vec3::new(spread(r, d.emit[0]), spread(r, d.emit[1]), spread(r, d.emit[2]));
        let angle = |r: &mut Lcg, k: usize| units(d.rotation[k]) + spread(r, units(d.rotation_variation[k]));
        let (ax, ay, az) = (angle(r, 0), angle(r, 1), angle(r, 2));
        let rotation = Quat::from_rotation_x(ax) * Quat::from_rotation_y(ay) * Quat::from_rotation_z(az);
        let mesh = if null_mesh || meshes.is_empty() {
            None
        } else if d.sequential == 1 {
            let m = meshes[inst.sequence as usize % meshes.len()].clone();
            inst.sequence = inst.sequence.wrapping_add(1);
            Some(m)
        } else {
            Some(meshes[((r.next() * meshes.len() as f32) as usize).min(meshes.len() - 1)].clone())
        };
        let life = d.life + r.next() * d.life_random;
        let mut flags = d.flags;
        if !d.trails[0].is_empty() || !d.trails[1].is_empty() {
            flags |= flag::TRAIL;
        }
        if !d.emitter_debris.is_empty() {
            flags |= flag::EMITTER_DEBRIS;
        }
        let mut spin = [(Vec3::ZERO, 0.0); 3];
        if flags & flag::ROTATE_RANDOMLY != 0 {
            spin = random_spin(r);
        } else if flags & flag::ORDERED_ROTATE != 0 {
            for (k, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                spin[k] = (axis, units(d.rotation[k]) + spread(r, units(d.rotation_variation[k])));
            }
        }
        // Allocation 0x650290: from the ring cursor, skip live protected parts (all protected: nothing); a live part
        // in the chosen slot dies first (with its die debris), then the cursor advances.
        let mut k = self.cursor;
        let mut tried = 0;
        while self.parts[k].alive && self.parts[k].flags & flag::PROTECTED != 0 {
            if tried >= PARTS {
                self.stats.parts_refused += 1;
                return;
            }
            k = (k + 1) % PARTS;
            tried += 1;
        }
        if tried >= PARTS {
            self.stats.parts_refused += 1;
            return;
        }
        if self.parts[k].alive {
            self.stats.parts_stolen += 1;
            self.parts[k].alive = false;
        }
        self.parts[k] = Part {
            alive: true,
            record: inst.record,
            position: start,
            previous: start,
            velocity,
            rotation,
            spin,
            age: 0.0,
            life,
            mortal: life > 0.0,
            gravity: d.gravity,
            bounce: d.bounce,
            flags,
            stopped: false,
            radius: 0.0,
            mesh,
            instance_scale: d.instance_scale,
            debris_scale: d.debris_scale,
            tint: d.tint,
        };
        self.cursor = (k + 1) % PARTS;
        self.stats.parts_emitted += 1;
    }

    /// Part tick (P.6).
    fn tick_part(&mut self, i: usize, dt: f32, ray: &dyn Fn(Vec3, Vec3, f32) -> Option<(f32, Vec3, Vec3)>, events: &mut Vec<Event>) {
        let def = self.types[self.parts[i].record].def.clone();
        let mut impact_part: Option<Vec3> = None;
        {
            let rng = &mut self.rng;
            let p = &mut self.parts[i];
            p.previous = p.position;
            p.age += dt;
            p.radius = (p.age / 0.5).min(1.0) * 0.1;
            let mut s = dt;
            if p.flags & flag::IGNORE_TERRAIN == 0 && !p.stopped {
                // 0x64e530 [Observed 2026-12-06]: the tick's ballistic displacement d = v t + 0.5 g t^2 (y only); when
                // the part is rising and d.y <= 0 the apex -vy / g lies inside the tick and the sweep stops there (t =
                // the apex time), so the rest of the tick is not swept. The native cast carries a radius (+0xe0 / the
                // 0x20 path's growing one); the host ray here has none [LAB].
                let (travel, swept) = sweep_displacement(p.velocity, p.gravity, dt);
                let len = travel.length();
                if len > 0.0 {
                    if let Some((t, point, n)) = ray(p.position, travel / len, len) {
                        let f = (t / len).clamp(0.0, 1.0);
                        p.position = point;
                        let mut v = p.velocity - 2.0 * p.velocity.dot(n) * n;
                        v.x *= p.bounce;
                        v.z *= p.bounce;
                        if n.y > 0.5 {
                            v.y *= p.bounce;
                        }
                        p.velocity = v;
                        if p.flags & flag::ROTATE_RANDOMLY != 0 {
                            p.spin = random_spin(rng);
                        }
                        if v.length_squared() < 0.1 || p.flags & flag::NO_BOUNCE != 0 {
                            p.stopped = true;
                        }
                        self.stats.impacts += 1;
                        if !def.impact_debris.is_empty() {
                            events.push(Event::Burst { kind: def.impact_debris.clone(), position: point, normal: Some(n), scale: p.debris_scale });
                        }
                        if !def.impact_part.is_empty() {
                            impact_part = Some(point);
                        }
                        s = (dt - swept * f).max(0.0);
                    }
                }
            }
            if !p.stopped {
                // Explicit Euler, position first: x, y, then vy, then z.
                p.position.x += p.velocity.x * s;
                p.position.y += p.velocity.y * s;
                p.velocity.y += p.gravity * s;
                p.position.z += p.velocity.z * s;
            }
            for (axis, rate) in p.spin {
                if rate != 0.0 {
                    p.rotation = Quat::from_axis_angle(axis, rate * dt) * p.rotation;
                }
            }
            if p.flags & flag::FACE_MOVEMENT != 0 && p.velocity.length_squared() > 0.0 {
                p.rotation = Quat::from_rotation_arc(Vec3::Z, (-p.velocity).normalize());
            }
        }
        let dies = {
            let p = &mut self.parts[i];
            if p.mortal {
                p.life -= dt;
            }
            (p.mortal && p.life <= 0.0) || (p.stopped && p.flags & flag::DIE_WHEN_STOPPED != 0)
        };
        if let Some(point) = impact_part {
            if let Some(r) = self.find(&def.impact_part) {
                let _ = self.spawn(r, point, 1);
            }
        }
        let p = &self.parts[i];
        if dies {
            self.stats.deaths += 1;
            if !def.die_debris.is_empty() {
                events.push(Event::Burst { kind: def.die_debris.clone(), position: p.position, normal: None, scale: p.debris_scale });
            }
            self.parts[i].alive = false;
            return;
        }
        let muted = p.flags & flag::DISABLE_DRAW != 0 || (p.stopped && p.flags & flag::DEBRIS_STOPS != 0);
        if p.flags & flag::TRAIL != 0 && !muted {
            for (kind, rate) in def.trails.iter().zip(def.trail_rates) {
                if !kind.is_empty() && rate > 0.0 {
                    events.push(Event::Trail { kind: kind.clone(), position: p.position, rate, scale: p.debris_scale });
                }
            }
        }
    }
}

/// Rotate Randomly 0x64d4e0: two different random axes, each at (2U - 1) x 65536 units/s.
fn random_spin(r: &mut Lcg) -> [(Vec3, f32); 3] {
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let a = ((r.next() * 3.0) as usize).min(2);
    let mut b = ((r.next() * 3.0) as usize).min(2);
    if b == a {
        b = (a + 1) % 3;
    }
    let rate = |r: &mut Lcg| (2.0 * r.next() - 1.0) * std::f32::consts::TAU;
    [(axes[a], rate(r)), (axes[b], rate(r)), (Vec3::ZERO, 0.0)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use tf_formats::par::PartType;

    fn car_tyres() -> PartType {
        PartType {
            name: "CarTyres".into(),
            meshes: ["VehicleDebris_01".into(), "VehicleDebris_02".into(), "".into(), "".into(), "".into(), "".into(), "".into(), "".into()],
            life: 2.54,
            life_random: 4.02,
            emit_velocity: 6.48,
            gravity: -9.36,
            emits_per_second: 430.0,
            bounce: 0.573,
            start: [1.45, 0.4, 2.81],
            emit: [5.0, 5.0, 5.0],
            on: 0.01,
            off: 0.009,
            flags: 0x2081,
            trails: ["BitFire1".into(), "BitSmoke1".into()],
            trail_rates: [60.0, 15.0],
            cutoff: 100.0,
            instance_scale: 1.0,
            debris_scale: 1.0,
            tint: [1.0; 3],
            ..Default::default()
        }
    }

    fn null_carrier(name: &str) -> PartType {
        PartType { name: name.into(), meshes: ["NULL instance".into(), "".into(), "".into(), "".into(), "".into(), "".into(), "".into(), "".into()], life: 2.0, emit_velocity: 27.7, gravity: -18.2, emits_per_second: 60.0, on: 0.1, off: 1.91, flags: 0x490, trails: ["BlackoutTrail".into(), "BlackoutSmoke".into()], trail_rates: [30.0, 15.0], instance_scale: 1.0, debris_scale: 1.0, tint: [1.0; 3], ..Default::default() }
    }

    #[test]
    fn car_tyres_emits_five_and_frees_itself() {
        let mut fx = Effects::default();
        fx.load(vec![null_carrier("Debris_SMALL1"), car_tyres()], false);
        let r = fx.find("CarTyres").unwrap();
        let h = fx.spawn(r, Vec3::ZERO, 1).unwrap();
        let no_hit = |_: Vec3, _: Vec3, _: f32| None;
        fx.tick(1.0 / 60.0, Vec3::new(0.0, 0.0, 10.0), &no_hit);
        assert_eq!(fx.stats.parts_emitted, 5);
        fx.tick(1.0 / 60.0, Vec3::new(0.0, 0.0, 10.0), &no_hit);
        assert!(fx.instance(h).is_none(), "one window, then freed at the next window start");
        assert_eq!(fx.stats.parts_emitted, 5);
        // Beyond CutOff (100): nothing.
        let mut far = Effects::default();
        far.load(vec![car_tyres()], false);
        far.spawn(0, Vec3::ZERO, 1).unwrap();
        far.tick(1.0 / 60.0, Vec3::new(0.0, 0.0, 200.0), &no_hit);
        assert_eq!(far.stats.parts_emitted, 0);
    }

    #[test]
    fn null_carrier_trails_and_falls() {
        let mut fx = Effects::default();
        fx.load(vec![null_carrier("Debris_SMALL1"), null_carrier("BlackoutExp")], false);
        let r = fx.find("BlackoutExp").unwrap();
        assert!(fx.types[r].def.flags & flag::NO_OFFSCREEN_DEATH != 0);
        fx.spawn_part_key(r, Vec3::ZERO, 1.0).unwrap();
        let no_hit = |_: Vec3, _: Vec3, _: f32| None;
        let mut trails = 0;
        for _ in 0..30 {
            trails += fx.tick(1.0 / 60.0, Vec3::ZERO, &no_hit).iter().filter(|e| matches!(e, Event::Trail { .. })).count();
        }
        // On 0.1 s at 60 / s: 6 parts, each with two trails per tick.
        assert_eq!(fx.stats.parts_emitted, 6);
        assert!(trails > 0);
        let p = fx.parts.iter().find(|p| p.alive).unwrap();
        assert!(p.velocity.y < 27.7 && p.mesh.is_none());
        // Record 0 is rejected on the timed path.
        assert!(fx.spawn_part_key(0, Vec3::ZERO, 1.0).is_none());
        assert_eq!(fx.stats.record_zero, 1);
    }

    #[test]
    fn bounce_on_floor_and_stop() {
        let mut fx = Effects::default();
        let mut t = car_tyres();
        t.start = [0.0; 3];
        t.emit = [0.0; 3];
        t.emit_velocity = -5.0;
        t.cutoff = 0.0;
        fx.load(vec![null_carrier("x"), t], false);
        fx.spawn(1, Vec3::new(0.0, 1.0, 0.0), 1).unwrap();
        let floor = |o: Vec3, d: Vec3, len: f32| {
            if d.y < 0.0 && o.y > 0.0 && o.y + d.y * len <= 0.0 {
                let t = o.y / -d.y;
                Some((t, Vec3::new(o.x + d.x * t, 0.0, o.z + d.z * t), Vec3::Y))
            } else {
                None
            }
        };
        // Each bounce keeps 0.573 of the speed: from 5 m/s the pieces stop (|v|^2 < 0.1) after ~6 bounces (< 4 s).
        for _ in 0..240 {
            fx.tick(1.0 / 60.0, Vec3::ZERO, &floor);
        }
        assert!(fx.stats.impacts >= 5);
        // Die when stopped (flag 1): every part ends dead before its life runs out.
        assert!(fx.stats.deaths >= 1);
        assert!(fx.parts.iter().filter(|p| p.alive).all(|p| p.position.y >= -1e-3));
    }

    #[test]
    fn ring_steals_unprotected() {
        let mut fx = Effects::default();
        let mut t = null_carrier("Many");
        t.emits_per_second = 6000.0;
        t.on = 1.0;
        fx.load(vec![null_carrier("x"), t], false);
        fx.spawn(1, Vec3::ZERO, 1).unwrap();
        let no_hit = |_: Vec3, _: Vec3, _: f32| None;
        fx.tick(1.0 / 60.0, Vec3::ZERO, &no_hit);
        // 100 emissions in one tick into 64 slots.
        assert_eq!(fx.stats.parts_emitted, 100);
        assert_eq!(fx.stats.parts_stolen, 36);
    }
}

/// The part sweep's displacement and swept time for one tick (0x64e530 [Observed 2026-12-06]): d = (vx t, vy t +
/// 0.5 g t^2, vz t) for t = dt; when vy > 0 and that d.y <= 0, t is the apex time -vy / g and d is recomputed for it.
pub fn sweep_displacement(velocity: Vec3, gravity: f32, dt: f32) -> (Vec3, f32) {
    let at = |t: f32| Vec3::new(velocity.x * t, t * t * gravity * 0.5 + t * velocity.y, velocity.z * t);
    let d = at(dt);
    if velocity.y > 0.0 && d.y <= 0.0 && gravity != 0.0 {
        let apex = -velocity.y / gravity;
        (at(apex), apex)
    } else {
        (d, dt)
    }
}

#[cfg(test)]
mod sweep_tests {
    use super::*;

    #[test]
    fn sweep_stops_at_the_apex_inside_the_tick() {
        // Rising at 0.05 m/s under -9.8 ends the 1/60 s tick below its start (d.y < 0): swept only to the apex.
        let (d, t) = sweep_displacement(Vec3::new(3.0, 0.05, 0.0), -9.8, 1.0 / 60.0);
        assert!((t - 0.05 / 9.8).abs() < 1e-6, "{t}");
        assert!((d.x - 3.0 * t).abs() < 1e-6 && (d.y - 0.05 * 0.05 / (2.0 * 9.8)).abs() < 1e-7, "{d}");
        // Rising at 0.1 m/s: the apex is inside the tick but the end is still above the start, so the native test
        // (d.y <= 0) keeps the whole tick.
        let (_, t1) = sweep_displacement(Vec3::new(0.0, 0.1, 0.0), -9.8, 1.0 / 60.0);
        assert_eq!(t1, 1.0 / 60.0);
        // Rising fast (apex beyond the tick) or falling: the whole tick.
        let (d2, t2) = sweep_displacement(Vec3::new(0.0, 5.0, 0.0), -9.8, 1.0 / 60.0);
        assert_eq!(t2, 1.0 / 60.0);
        assert!((d2.y - (5.0 / 60.0 - 4.9 / 3600.0)).abs() < 1e-6);
        let (_, t3) = sweep_displacement(Vec3::new(0.0, -1.0, 0.0), -9.8, 1.0 / 60.0);
        assert_eq!(t3, 1.0 / 60.0);
    }
}
