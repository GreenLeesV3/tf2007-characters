//! The vehicle ram / unfreeze pass 0x430b30 (with the push 0x41dd30), VEH-1 / VEH-4: physics-contacts.md "VEH-4 ram
//! pass port details" and "VEH-1 / VEH-4 ram pass oracle (2026-12-02)" §4 (the rules), replayed bit for bit by
//! tf-tool `vehicle-ram-suite` against research/reports/native-vehicle-ram-suite.json [EMU].
//!
//! Once per vehicle update (after the upside-down rule 0x4310b0, before nitro 0x430660 and the car frame), for every
//! vehicle in the vehicle list order:
//! - gates: A = player-driven (V+0x7e0 bit 3) or V+0x674 bit 5 or V+0x7d0 bit 3; B = accelerate and handbrake input
//!   bits both set (V+0x574 & 3 == 3) or the previous car update's speed V+0x294 above 8.938889 (strict). Either
//!   failing: nothing at all;
//! - unfreeze ahead (0x4f25b0): every body of the world's island list within 15 m of Q = car position + forward
//!   (h.z + 2.5) whose shape's closest point to Q is nearer than 1.5 m (squared distance < 2.25) loses its pin (the
//!   frozen bit phys+0x2a bit 3 and the record's pin timer E+0x8a), unless its record blocks auto-unpin (E+0xa9 bit
//!   4). Nothing is woken and no velocity is written;
//! - ram (only with V+0x7e1 bit 6): every other body within 5 m of the front-face centre C = position + forward h.z
//!   whose closest point to C lies in the ram box (|right| < h.x + 0.5, |up| < h.y + 0.25, forward < h.z + 2.5) is
//!   pushed by [`push`] in list order, each push re-reading both velocities.
//!
//! Positions are the bodies' matrix positions (phys+0x70), never the centre of mass. Every operation is single
//! precision in the native order (the x87 runs with the 24-bit precision control): dot products sum z first
//! ((a.z b.z + a.y b.y) + a.x b.x), squared lengths x first, products are stored before the adds that use them.
//! A pushed sleeping body is not woken: its island keeps the new velocities unintegrated until something else wakes
//! it (§3.1). The vehicles are ordinary bodies of the world here: the host refreshes their mirrors from the car
//! simulations before the pass ([`World::refresh_vehicle`]) and copies a pushed vehicle's velocities back after it.
//! [OPEN] (counted, never silent): the creature knock 0x404c80 (step 6) is returned to the host as an event, not
//! applied; the shape-list, capsule and sphere closest points are [INFERRED] (the oracle only queries boxes).

use super::body::phys_flags;
use super::compound::ChildShape;
use super::math::*;
use super::shape::BoxShape;
use super::vehicle::VehicleState;
use super::world::{BodyId, World};

/// The host entity record fields the pass reads and writes (entity +0x3c .. +0xa9), one per body of the world.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EntityRecord {
    /// +0x44 entity type (0x10 / 0x35 vehicle, 0x20 prop, 4 creature; 0 = no host entity).
    pub kind: u32,
    /// +0x3c / +0x40: the contact speed sum and maximum (the ram overwrites both with its closing speed).
    pub speed_sum: f32,
    pub speed_max: f32,
    /// +0x60: the last body that hit it.
    pub last_hitter: Option<BodyId>,
    /// +0x8a: the pin timer, ftol(PinRelease x Energy) at the pin (0x4f3850), zeroed by an unpin.
    pub pin_timer: i16,
    /// +0xa8 / +0xa9 flag bytes ([`record_flags`]).
    pub flags_a8: u8,
    pub flags_a9: u8,
    /// The creature knock condition of step 6: an actor whose +0x62c bit 14 is set and +0x628 bit 18 clear
    /// (the player's robot on foot [INFERRED]). Host-set; only read when `kind` is 4.
    pub knockable_actor: bool,
}

/// Entity flag bits.
pub mod record_flags {
    /// +0xa9 bit 0: rammed (set by the push; consumers not traced).
    pub const RAMMED: u8 = 0x01;
    /// +0xa9 bit 4: BlockAutoUnpin (physobjtypes key 44 -> template +0x128 bit 1, 0x4fbd98 / 0x4f3850).
    pub const BLOCK_AUTO_UNPIN: u8 = 0x10;
    /// +0xa9 bit 7: the template's +0x128 bit 4 (copied by the prop spawn 0x4fbbd0).
    pub const TEMPLATE_BIT4: u8 = 0x80;
}

/// Entity types (+0x44).
pub const KIND_CREATURE: u32 = 4;
pub const KIND_VEHICLE: u32 = 0x10;
pub const KIND_PROP: u32 = 0x20;

/// Gate B speed 0x682d64-style constant: 20 mph in the game's units (bits 0x410f0457).
pub const GATE_SPEED: f32 = f32::from_bits(0x410f_0457);
/// Unfreeze query radius² (max(1.5, 15)²), its count cap, and the unpin distance² (1.5²).
pub const UNFREEZE_R2: f32 = 225.0;
pub const UNFREEZE_MAX: usize = 1024;
pub const UNPIN_D2: f32 = 2.25;
/// Ram query radius² (5²) and count cap.
pub const RAM_R2: f32 = 25.0;
pub const RAM_MAX: usize = 64;
/// Speed cap of a strong ram (nitro, or a ram car that is not player-driven).
pub const STRONG_CAP: f32 = 30.0;
/// Closing-speed factor: ((s x 2.2374146 - 2.5) x 0.036363635) x scale (0x682958 / 0x682954 / 0x682950).
const MPH: f32 = f32::from_bits(0x400f_31cd);
const MPH_OFFSET: f32 = 2.5;
const MPH_RANGE: f32 = f32::from_bits(0x3d14_f209);
/// 0.2: the lateral deflection (0x6810b8) and the angular kick -0.2 (0x68294c); 0.3 the lift (0x68e434).
const SIDE_GAIN: f32 = 0.2;
const KICK_GAIN: f32 = -0.2;
const LIFT_GAIN: f32 = 0.3;
const LIFT_MAX: f32 = 5.0;
const SPIN_MAX: f32 = 10.0;
const KNOCK_MAX: f32 = 10.0;

/// The ram words V+0xf6 (share) / V+0xf8 (scale), int16 / 256 (vehicle init 0x442880, DDRIVETYPE switch 0x442b29)
/// [Observed, V4.1; EMU: the oracle header `ram_words`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RamWords {
    pub share: i16,
    pub scale: i16,
}

impl RamWords {
    /// By the character whose car it is.
    pub fn for_character(name: &str) -> Self {
        let n = name.to_ascii_lowercase();
        let (share, scale) = if n.contains("ironhide") || n.contains("brawl") {
            (243, 384)
        } else if n.contains("optimus") || n.contains("jazz") || n.contains("bonecrusher") {
            (243, 256)
        } else if n.contains("barricade") {
            (204, 256)
        } else {
            (192, 256)
        };
        Self { share, scale }
    }
    pub fn share(&self) -> f32 {
        f32::from(self.share) * (1.0 / 256.0)
    }
    pub fn scale(&self) -> f32 {
        f32::from(self.scale) * (1.0 / 256.0)
    }
}

/// The vehicle running the pass: its body in the world and the vehicle words the pass reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RamVehicle {
    pub body: BodyId,
    /// Car half extents (car+0x90).
    pub half_extents: V3,
    /// V+0x7e0 bit 3: player-driven (gate A; a non-player ram is always strong).
    pub player: bool,
    /// V+0x674 bit 5 and V+0x7d0 bit 3 (the other gate A bits): no direct writer sets either on a vehicle
    /// (physics-contacts.md V4 gate A writer scan, run log 370), so both stay false in practice.
    pub gate_674: bool,
    pub gate_7d0: bool,
    /// Input block flags V+0x574 (gate B: bits 0 and 1).
    pub input_flags: u32,
    /// V+0x294: |v| of the previous car update (gate B).
    pub speed: f32,
    /// V+0x7e1 bit 6: the ram is enabled (the activation 0x44479e sets it for a player-driven car).
    pub ram_enabled: bool,
    /// V+0x7e1 bit 1: nitro active (strong), as left by the previous frame's nitro update.
    pub nitro_active: bool,
    pub words: RamWords,
    /// Host switch: creature bodies (record kind 4) are ram targets, as natively (true). A host whose creature side is
    /// not hosted (the knock 0x404c80 and an AI creature's proxy push: the car would lose its share against a body
    /// that never moves) can turn it off; every skipped creature is counted ([`RamLog::creature_skips`]).
    pub creatures: bool,
}

/// Where a closest-point query came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Site {
    Unfreeze,
    Ram,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Query {
    pub centre: V3,
    pub r2: f32,
    pub max: usize,
    pub bodies: Vec<BodyId>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosestCall {
    pub site: Site,
    pub body: BodyId,
    pub point: V3,
    pub closest: V3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unpin {
    pub body: BodyId,
    pub flags_before: u16,
    pub timer_before: i16,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxTest {
    pub body: BodyId,
    /// Closest point - car position, |d.right|, |d.up|, max(d.forward, 0).
    pub d: V3,
    pub abs_right: f32,
    pub abs_up: f32,
    pub forward: f32,
    pub passed: bool,
}

/// How a push call ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PushExit {
    /// |v(car)| <= 1: nothing.
    SlowCar,
    /// t <= 0 (closing speed under 1.1174 m/s x scale): nothing written.
    NotClosing,
    Pushed,
}

/// One call of the push 0x41dd30 (fields past the exit point are zero).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    pub target: BodyId,
    pub strong: bool,
    pub abs_v: f32,
    pub n: V3,
    pub m: f32,
    pub s: f32,
    pub t: f32,
    pub side: V3,
    pub c_side: V3,
    pub p: V3,
    pub tm: f32,
    pub lift: V3,
    pub exit: PushExit,
}

impl Push {
    fn new(target: BodyId, strong: bool) -> Self {
        Self { target, strong, abs_v: 0.0, n: [0.0; 3], m: 0.0, s: 0.0, t: 0.0, side: [0.0; 3], c_side: [0.0; 3], p: [0.0; 3], tm: 0.0, lift: [0.0; 3], exit: PushExit::SlowCar }
    }
}

/// Everything one pass did, in call order (the host and the vector replay read it).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RamLog {
    /// Both gates passed (0x430b85), and the ram part ran (V+0x7e1 bit 6).
    pub gates_passed: bool,
    pub ram_ran: bool,
    pub queries: Vec<Query>,
    pub closest: Vec<ClosestCall>,
    pub unpins: Vec<Unpin>,
    pub box_tests: Vec<BoxTest>,
    pub pushes: Vec<Push>,
    /// Step 6, the creature knock K = P share capped at 10 for the host's actor (A+0x404c80(K, 0, 1.0): the actor's
    /// proxy and own velocity += K, A+0x434 = 1, A+0x438 = 0.5 s push hold) [Observed code; OPEN: not hosted].
    pub knocks: Vec<(BodyId, V3)>,
    /// Closest points of shape lists / capsules / spheres ([INFERRED] rule, see [`World::closest_point`]).
    pub inferred_closest: u32,
    /// Creature bodies left out of the ram loop by the host switch [`RamVehicle::creatures`] (not native).
    pub creature_skips: u32,
}

/// dot with the z term first: ((a.z b.z + a.y b.y) + a.x b.x).
#[inline]
fn dot_z(a: V3, b: V3) -> f32 {
    (a[2] * b[2] + a[1] * b[1]) + a[0] * b[0]
}
/// Squared length with the x term first.
#[inline]
fn len2_x(v: V3) -> f32 {
    (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]
}

/// The box's closest point to `p` (shape vtable +0x18, type 4: 0x62de60) [Observed code; EMU: every box query of the
/// oracle]: d = p - position; the local coordinates by 0x6120d0 (l_0 = (r0.z d.z + r0.y d.y) + d.x r0.x, l_1 = (r1.x d.x
/// + r1.z d.z) + r1.y d.y, l_2 likewise with row 2); then e = d, and per axis k in order: when l_k <= -h_k,
/// e = h_k row_k + e; otherwise e = e - row_k min(l_k, h_k) (h_k when not below); the result is p - e. So a point
/// inside the box comes back as itself up to rounding (exactly for an axis-aligned box, §3.10).
pub fn box_closest_point(s: &BoxShape, p: V3) -> V3 {
    let m = &s.matrix;
    let d = [p[0] - m[12], p[1] - m[13], p[2] - m[14]];
    let r = s.rows();
    let local = [
        (r[0][2] * d[2] + r[0][1] * d[1]) + d[0] * r[0][0],
        (r[1][0] * d[0] + r[1][2] * d[2]) + r[1][1] * d[1],
        (r[2][0] * d[0] + r[2][2] * d[2]) + r[2][1] * d[1],
    ];
    let mut e = d;
    for k in 0..3 {
        let h = s.half[k];
        if -h >= local[k] {
            for i in 0..3 {
                e[i] = h * r[k][i] + e[i];
            }
        } else {
            let c = if local[k] < h { local[k] } else { h };
            for i in 0..3 {
                e[i] = e[i] - c * r[k][i];
            }
        }
    }
    [p[0] - e[0], p[1] - e[1], p[2] - e[2]]
}

/// Capsule (radius around the core segment) and sphere closest points. Capsule +0x18 = 0x628c50 [Observed]: core =
/// the segment point (0x63f7b0), e = p - core, l2 = (e.z^2 + e.y^2) + e.x^2; l2 < r^2 (strict) -> p itself, else
/// core + e x (r / sqrt(l2)). The sphere (type 6) is taken to follow the same rule [INFERRED].
fn round_closest_point(core: V3, radius: f32, p: V3) -> V3 {
    let e = sub(p, core);
    let l2 = len2_x(e);
    if l2 < radius * radius {
        return p;
    }
    let k = radius / l2.sqrt();
    [e[0] * k + core[0], e[1] * k + core[1], e[2] * k + core[2]]
}

impl World {
    /// The host record of a body.
    pub fn record(&self, id: BodyId) -> &EntityRecord {
        &self.records[id.0 as usize]
    }
    pub fn record_mut(&mut self, id: BodyId) -> &mut EntityRecord {
        &mut self.records[id.0 as usize]
    }

    /// The pin 0x4f3850 of a spawned prop: E+0x8a = ftol(PinRelease x Energy) and, when that is not zero, the frozen
    /// bit phys+0x2a bit 3 (skipped by the integrators until an unpin). Returns the timer.
    pub fn pin(&mut self, id: BodyId, pin_release: f32, energy: f32) -> i16 {
        let timer = (pin_release * energy) as i16;
        self.records[id.0 as usize].pin_timer = timer;
        if timer != 0 {
            self.bodies[id.0 as usize].flags |= phys_flags::FROZEN;
        }
        timer
    }

    /// The unpin 0x622c00(0) with the record's timer cleared (the unfreeze-ahead's release).
    pub fn unpin(&mut self, id: BodyId) {
        self.bodies[id.0 as usize].flags &= !phys_flags::FROZEN;
        self.records[id.0 as usize].pin_timer = 0;
    }

    /// The world sphere query 0x620110: the world's island list (newest first, sleeping islands included), each
    /// island's bodies in list order; a body is listed when the squared distance of its matrix position to `centre`
    /// ((dz dz + dy dy) + dx dx, components rounded first) is at most `r2`; at most `max` bodies.
    pub fn sphere_query(&self, centre: V3, r2: f32, max: usize) -> Vec<BodyId> {
        let mut out = Vec::new();
        for isl in self.islands.iter().rev().filter(|i| i.alive) {
            for &b in &isl.bodies {
                if out.len() >= max {
                    return out;
                }
                let m = &self.bodies[b].matrix;
                let d = [m[12] - centre[0], m[13] - centre[1], m[14] - centre[2]];
                if (d[2] * d[2] + d[1] * d[1]) + d[0] * d[0] <= r2 {
                    out.push(BodyId(b as u32));
                }
            }
        }
        out
    }

    /// The closest point of a body's shape to `p` (vtable +0x18): a box exactly ([`box_closest_point`]); a shape
    /// list, capsule or sphere by the [INFERRED] rule (each child's nearest point, the nearest of them; the point
    /// itself when inside any child). Returns the point and whether the inferred rule was used.
    pub fn closest_point(&self, id: BodyId, p: V3) -> (V3, bool) {
        let b = &self.bodies[id.0 as usize];
        let Some(list) = &b.list else { return (box_closest_point(&b.shape, p), false) };
        let mut best: Option<(f32, V3)> = None;
        for c in &list.children {
            let q = match &c.shape {
                ChildShape::Box(s) => box_closest_point(s, p),
                ChildShape::Capsule(s) => round_closest_point(super::narrow::sphere::closest_point_on_segment(p, s.p1, s.p0), s.radius, p),
                ChildShape::Sphere(s) => round_closest_point(s.centre, s.radius, p),
                // A kd-mesh child's own closest point (vtable +0x18 = 0x62b170, a triangle walk) is not ported; the
                // inferred list rule leaves it out [INFERRED].
                ChildShape::Mesh(_) => continue,
            };
            if q == p {
                return (p, true);
            }
            let d = len2_x(sub(q, p));
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, q));
            }
        }
        (best.map_or(p, |(_, q)| q), true)
    }

    /// The vehicle's mirror takes the car's live state before a ram pass (position, orientation, velocities,
    /// matrix and shape matrix); no proxy move, flags untouched. Equal to the mirror after a step unless the car
    /// changed its body since (upright reset, pushes).
    pub fn refresh_vehicle(&mut self, id: BodyId, s: &VehicleState) {
        let b = &mut self.bodies[id.0 as usize];
        b.com = s.com;
        b.quat = s.quat;
        b.v = s.v;
        b.w = s.w;
        b.matrix = s.matrix;
        b.set_shape_matrix(&s.matrix);
    }

    /// The pass 0x430b30 for one vehicle (module doc). Velocities are written into the world bodies; the host copies
    /// a vehicle body's back into its car simulation.
    pub fn ram_pass(&mut self, car: &RamVehicle) -> RamLog {
        let mut log = RamLog::default();
        let gate_a = car.player || car.gate_674 || car.gate_7d0;
        let gate_b = car.input_flags & 3 == 3 || car.speed > GATE_SPEED;
        if !(gate_a && gate_b) {
            return log;
        }
        log.gates_passed = true;
        let m = self.bodies[car.body.0 as usize].matrix;
        let pos = row(&m, 3);
        let (right, up, fwd) = (row(&m, 0), row(&m, 1), row(&m, 2));
        let h = car.half_extents;
        // Unfreeze ahead 0x4f25b0(Q, 1.5).
        let k = h[2] + 2.5;
        let q = [0, 1, 2].map(|i| fwd[i] * k + pos[i]);
        let listed = self.sphere_query(q, UNFREEZE_R2, UNFREEZE_MAX);
        log.queries.push(Query { centre: q, r2: UNFREEZE_R2, max: UNFREEZE_MAX, bodies: listed.clone() });
        for o in listed {
            if self.records[o.0 as usize].flags_a9 & record_flags::BLOCK_AUTO_UNPIN != 0 {
                continue;
            }
            let (p, inferred) = self.closest_point(o, q);
            log.inferred_closest += u32::from(inferred);
            log.closest.push(ClosestCall { site: Site::Unfreeze, body: o, point: q, closest: p });
            let e = sub(p, q);
            if (e[2] * e[2] + e[1] * e[1]) + e[0] * e[0] < UNPIN_D2 {
                log.unpins.push(Unpin { body: o, flags_before: self.bodies[o.0 as usize].flags, timer_before: self.records[o.0 as usize].pin_timer });
                self.unpin(o);
            }
        }
        if !car.ram_enabled {
            return log;
        }
        log.ram_ran = true;
        let (share, scale) = (car.words.share(), car.words.scale());
        let c = [0, 1, 2].map(|i| pos[i] + fwd[i] * h[2]);
        let listed = self.sphere_query(c, RAM_R2, RAM_MAX);
        log.queries.push(Query { centre: c, r2: RAM_R2, max: RAM_MAX, bodies: listed.clone() });
        for o in listed {
            if o == car.body {
                continue;
            }
            if !car.creatures && self.records[o.0 as usize].kind == KIND_CREATURE {
                log.creature_skips += 1;
                continue;
            }
            let (p, inferred) = self.closest_point(o, c);
            log.inferred_closest += u32::from(inferred);
            log.closest.push(ClosestCall { site: Site::Ram, body: o, point: c, closest: p });
            let d = sub(p, pos);
            let abs_right = dot_z(d, right).abs();
            let abs_up = dot_z(d, up).abs();
            let f = dot_z(d, fwd);
            let forward = if f > 0.0 { f } else { 0.0 };
            let passed = h[0] + 0.5 > abs_right && h[1] + 0.25 > abs_up && h[2] + 2.5 > forward;
            log.box_tests.push(BoxTest { body: o, d, abs_right, abs_up, forward, passed });
            if passed {
                let strong = car.nitro_active || !car.player;
                let push = self.push(car.body, o, share, scale, strong, &right, &mut log);
                log.pushes.push(push);
            }
        }
        log
    }

    /// The push 0x41dd30(B = the car, O, share, scale, strong), §4 steps 1-9.
    #[allow(clippy::too_many_arguments)]
    fn push(&mut self, car: BodyId, o: BodyId, share: f32, scale: f32, strong: bool, right: &V3, log: &mut RamLog) -> Push {
        let (bi, oi) = (car.0 as usize, o.0 as usize);
        let mut out = Push::new(o, strong);
        // 1. The car's travel direction and the cap.
        let w = self.bodies[bi].v;
        let abs_v = sqrt0((w[2] * w[2] + w[1] * w[1]) + w[0] * w[0]);
        out.abs_v = abs_v;
        if !(abs_v > 1.0) {
            return out;
        }
        let inv = 1.0 / abs_v;
        let n = w.map(|x| x * inv);
        let m = if strong { STRONG_CAP } else { abs_v };
        out.n = n;
        out.m = m;
        // 2. Closing speed along the travel and the push fraction.
        let rel = sub(w, self.bodies[oi].v);
        let s = dot_z(rel, n);
        out.s = s;
        let mut t = ((s * MPH - MPH_OFFSET) * MPH_RANGE) * scale;
        if !(t > 0.0) {
            out.exit = PushExit::NotClosing;
            out.t = t;
            return out;
        }
        if t > 1.0 {
            t = 1.0;
        }
        out.t = t;
        // 3. Sideways deflection: side = unit((0, 1, 0) x D), c = clamp(0.2 D.right, -1, 1).
        let po = row(&self.bodies[oi].matrix, 3);
        let pb = row(&self.bodies[bi].matrix, 3);
        let dd = sub(pb, po);
        let side = normalize(cross([0.0, 1.0, 0.0], dd)).0;
        let mut cc = SIDE_GAIN * dot_z(dd, *right);
        cc = if cc < -1.0 { -1.0 } else if cc > 1.0 { 1.0 } else { cc };
        out.side = side;
        // 4. P = (side c + n) t m; the lift (0, 0.3 m t, 0) clamped to length 5.
        let cs = side.map(|x| x * cc);
        let tm = t * m;
        let p = [0, 1, 2].map(|i| (cs[i] + n[i]) * tm);
        out.c_side = cs;
        out.tm = tm;
        out.p = p;
        let mut lift = [0.0, (LIFT_GAIN * m) * t, 0.0];
        let ll = sqrt0(len2_x(lift));
        if ll >= LIFT_MAX {
            let k = LIFT_MAX / ll;
            lift = lift.map(|x| x * k);
        }
        out.lift = lift;
        // 5. Velocities (mass independent).
        let back = -(1.0 - share);
        {
            let vo = &mut self.bodies[oi].v;
            for i in 0..3 {
                vo[i] = vo[i] + p[i] * share;
            }
        }
        {
            let vb = &mut self.bodies[bi].v;
            for i in 0..3 {
                vb[i] = vb[i] + p[i] * back;
            }
        }
        {
            let vo = &mut self.bodies[oi].v;
            for i in 0..3 {
                vo[i] = vo[i] + lift[i] * share;
            }
        }
        // 6. The creature knock (host event).
        let rec = self.records[oi];
        if rec.kind == KIND_CREATURE && rec.knockable_actor {
            let mut kv = p.map(|x| x * share);
            let kl = sqrt0(len2_x(kv));
            if kl >= KNOCK_MAX {
                let k = KNOCK_MAX / kl;
                kv = kv.map(|x| x * k);
            }
            log.knocks.push((o, kv));
        }
        // 7. Speed caps, target then car.
        cap(&mut self.bodies[oi].v, m);
        cap(&mut self.bodies[bi].v, m);
        // 8. The target's record.
        {
            let r = &mut self.records[oi];
            r.speed_sum = s;
            r.speed_max = s;
            r.last_hitter = Some(car);
            r.flags_a9 |= record_flags::RAMMED;
        }
        // 9. The angular kick A = side (t m -0.2).
        let k = tm * KICK_GAIN;
        let a = side.map(|x| x * k);
        if rec.kind != KIND_CREATURE {
            let wo = &mut self.bodies[oi].w;
            for i in 0..3 {
                wo[i] = wo[i] + a[i] * share;
            }
            cap(wo, SPIN_MAX);
        }
        if self.records[bi].kind != KIND_CREATURE {
            let wb = &mut self.bodies[bi].w;
            for i in 0..3 {
                wb[i] = wb[i] + a[i] * back;
            }
            cap(wb, SPIN_MAX);
        }
        out.exit = PushExit::Pushed;
        out
    }
}

/// The caps 0x4f2480 / 0x4f2380: |v| > max (strict) -> v_i = (max v_i) (1 / |v|).
fn cap(v: &mut V3, max: f32) {
    let l = sqrt0(len2_x(*v));
    if l > max {
        let inv = 1.0 / l;
        for x in v.iter_mut() {
            *x = (max * *x) * inv;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::world::{BoxDesc, WorldConfig};

    const I3: [V3; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    /// A car-sized box at the origin facing +z moving at `speed`, and a pinned 300 kg barrier `ahead` metres on.
    fn scene(speed: f32, ahead: f32) -> (World, RamVehicle, BodyId) {
        let mut w = World::new(WorldConfig::default());
        let car = w.add_box(&BoxDesc::prop([1.875, 1.0, 5.25], 1500.0).at(I3, [0.0, 1.0, 0.0]));
        let prop = w.add_box(&BoxDesc::prop([1.1, 1.3, 2.7], 300.0).at(I3, [0.0, 0.65, ahead]));
        w.record_mut(car).kind = KIND_VEHICLE;
        w.record_mut(prop).kind = KIND_PROP;
        assert_eq!(w.pin(prop, 0.75, 300.0), 225);
        w.set_velocity(car, [0.0, 0.0, speed], [0.0; 3]);
        let v = RamVehicle {
            body: car,
            half_extents: [0.9375, 0.5, 2.625],
            player: true,
            gate_674: false,
            gate_7d0: false,
            input_flags: 3,
            speed,
            ram_enabled: true,
            nitro_active: false,
            words: RamWords::for_character("BumbleBee"),
            creatures: true,
        };
        (w, v, prop)
    }

    #[test]
    fn gates_closed_do_nothing() {
        let (mut w, mut car, prop) = scene(20.0, 4.0);
        car.input_flags = 1;
        car.speed = GATE_SPEED;
        let log = w.ram_pass(&car);
        assert!(!log.gates_passed && log.queries.is_empty());
        assert!(w.body(prop).is_frozen());
        car.player = false;
        car.input_flags = 3;
        assert!(!w.ram_pass(&car).gates_passed);
    }

    #[test]
    fn unfreeze_ahead_unpins_without_waking_or_pushing() {
        // Q = 5.125 m ahead of the car centre; the barrier's near face at 10 - 1.35 = 8.65 is 3.5 m from Q: kept.
        let (mut w, mut car, prop) = scene(20.0, 10.0);
        car.ram_enabled = false;
        assert!(w.ram_pass(&car).unpins.is_empty());
        // Face at 6.35: 1.2 m from Q, unpinned; no velocity written.
        let (mut w, mut car, prop2) = scene(20.0, 7.7);
        car.ram_enabled = false;
        let log = w.ram_pass(&car);
        assert_eq!(log.unpins.len(), 1);
        assert!(!w.body(prop2).is_frozen());
        assert_eq!(w.record(prop2).pin_timer, 0);
        assert_eq!(w.body(prop2).v, [0.0; 3]);
        let _ = prop;
    }

    #[test]
    fn block_auto_unpin_is_respected() {
        let (mut w, mut car, prop) = scene(20.0, 6.0);
        car.ram_enabled = false;
        w.record_mut(prop).flags_a9 |= record_flags::BLOCK_AUTO_UNPIN;
        let log = w.ram_pass(&car);
        assert!(log.unpins.is_empty() && w.body(prop).is_frozen());
    }

    #[test]
    fn full_ram_at_20_ms() {
        // The worked example of V4.4: t = 1, m = 20, P = 20 n: prop +15 forward, lift min(6, 5) x 0.75 = 3.75 up,
        // car -5; spin kick about the right axis; record written; the prop is not woken.
        let (mut w, car, prop) = scene(20.0, 5.0);
        w.sleep(prop);
        let log = w.ram_pass(&car);
        assert_eq!(log.pushes.len(), 1);
        let p = log.pushes[0];
        assert_eq!(p.exit, PushExit::Pushed);
        assert_eq!((p.t, p.m), (1.0, 20.0));
        assert_eq!(w.body(prop).v, [0.0, 3.75, 15.0]);
        assert_eq!(w.body(car.body).v, [0.0, 0.0, 15.0]);
        assert!(w.body(prop).w[0] > 0.0 && w.body(car.body).w[0] < 0.0);
        let r = w.record(prop);
        assert_eq!((r.speed_sum, r.speed_max, r.last_hitter), (20.0, 20.0, Some(car.body)));
        assert_eq!(r.flags_a9 & record_flags::RAMMED, record_flags::RAMMED);
        assert!(w.is_asleep(prop));
        // The car's own body is listed but never pushed.
        assert!(log.queries[1].bodies.contains(&car.body));
    }

    #[test]
    fn slow_closing_speed_writes_nothing() {
        let (mut w, car, prop) = scene(1.1, 5.0);
        let log = w.ram_pass(&car);
        assert_eq!(log.pushes[0].exit, PushExit::NotClosing);
        assert_eq!(w.body(prop).v, [0.0; 3]);
        assert_eq!(w.record(prop).last_hitter, None);
    }

    #[test]
    fn box_closest_point_inside_and_outside() {
        let s = {
            let mut s = BoxShape::new([0.55, 0.65, 1.35], 7, 3, None);
            s.set_matrix(&matrix_from(I3, [0.0, 0.65, 14.0]));
            s
        };
        assert_eq!(box_closest_point(&s, [0.1, 0.7, 13.5]), [0.1, 0.7, 13.5]);
        let q = box_closest_point(&s, [0.0, 1.0, 5.0]);
        assert_eq!((q[0], q[1]), (0.0, 1.0));
        assert!((q[2] - 12.65).abs() < 1e-6);
    }
}
