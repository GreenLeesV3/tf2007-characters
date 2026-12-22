//! Islands: merge on new pairs (0x634fa0), split after removals (0x621f60), the island step
//! 0x634c30 (integrate, contact build, PGS, position, sleep, repeat after a time of impact) and
//! the time-of-impact pass 0x634480 (physics-contacts.md §5).

use super::body::Body;
use super::contact::build_joints;
use super::host::{ContactListener, PairView, StaticGeometry, Tri};
use super::math::*;
use super::narrow::advance::{BoxSupport, Cast, CastOutcome, Convex, TriSupport, conservative_advance};
use super::compound::ChildShape;
use super::narrow::reduce::reduce;
use super::narrow::{ContactPoint, NarrowCtx, Owner, ShapeRef, generic};
use super::shape::flags as shape_flags;
use super::solver::{Row, joint_rows, solve};
use super::world::{BodyId, CastLog, DynPair, World};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairRef {
    /// The body's pair with the static world (static world = shape A, the body = B).
    Static(usize),
    /// A dynamic pair slot.
    Dyn(usize),
}

#[derive(Clone, Debug)]
pub struct Island {
    /// Bodies and pairs in list order (row order follows the pairs).
    pub bodies: Vec<usize>,
    pub pairs: Vec<PairRef>,
    /// 0x1 awake, 0x2 split pending (kept separately here), 0x4 half steps + TOI pass.
    pub flags: u8,
    pub alive: bool,
    pub split_pending: bool,
    /// The island constraint list (island +0xc): the vehicles' parking joints as (body, wheel), the PGS row order
    /// before the pairs' joints. 0x621960 inserts at the head; a merge appends B's list to A's.
    pub constraints: Vec<(usize, usize)>,
}

impl Island {
    pub const AWAKE: u8 = 0x1;
    pub const HALF_STEPS: u8 = 0x4;
}

/// `Body::island` of a body in no island (phys +0x2c = 0): only inside an add or a split rebuild.
pub const NO_ISLAND: usize = usize::MAX;

/// Relative speed above which the time-of-impact sweep runs.
const TOI_SPEED: f32 = 40.0;
const TOI_STATIC_SHRINK: f32 = f32::from_bits(0x3c34_3958); // 0.011
const TOI_BOX_SHRINK: f32 = f32::from_bits(0x3d4c_cccd); // 0.05

impl World {
    pub(super) fn pair_continuous(&self, p: PairRef) -> bool {
        let c = |i: usize| self.bodies[i].shape.flags & shape_flags::CONTINUOUS != 0;
        match p {
            PairRef::Static(b) => c(b),
            PairRef::Dyn(s) => {
                let p = self.pairs[s].as_ref().expect("live pair");
                c(p.a) || c(p.b)
            }
        }
    }

    /// New pair 0x6339a0 (shape A = `a`), linked by 0x621db0 ([`World::link_pair`]).
    pub(crate) fn create_pair(&mut self, a: usize, b: usize) {
        let slot = self.pairs.len();
        self.pairs.push(Some(DynPair { a, b, joints: Vec::new() }));
        self.link_pair(PairRef::Dyn(slot));
    }

    fn island_of(&self, body: Option<usize>) -> Option<usize> {
        body.map(|k| self.bodies[k].island).filter(|&i| i != NO_ISLAND)
    }

    /// Pair link 0x621db0 (physics-contacts.md "VEH-1 optimus_barrier frame 259" §3). A body counts only with a
    /// rigid record (the static world has none). Neither body in an island: a new island (world list head, here
    /// the end of `islands`: stepped first), the pair linked (0x61fc50), then body A, then body B inserted at the
    /// head of its body list (0x61fc10: [B, A]). One side in an island: the other body inserted at that island's
    /// body head, then the pair at its pair head. Two islands: merge 0x634fa0 (B's bodies and pairs appended to
    /// A's), then the pair at the head. Same island: the pair at the head. A continuous pair sets the half-step
    /// flag (0x61fc50); an inserted awake body makes the island awake [INFERRED, as the merge].
    pub(crate) fn link_pair(&mut self, p: PairRef) {
        let (a, b) = match p {
            PairRef::Static(b) => (None, b),
            PairRef::Dyn(s) => {
                let pr = self.pairs[s].as_ref().expect("live pair");
                (Some(pr.a), pr.b)
            }
        };
        let (ia, ib) = (self.island_of(a), self.island_of(Some(b)));
        let isl = match (ia, ib) {
            (None, None) => {
                let index = self.islands.len();
                self.islands.push(Island { bodies: vec![], pairs: vec![p], flags: 0, alive: true, split_pending: false, constraints: vec![] });
                for k in a.into_iter().chain([b]) {
                    self.insert_island_body(index, k);
                }
                index
            }
            (Some(i), None) => {
                self.insert_island_body(i, b);
                self.islands[i].pairs.insert(0, p);
                i
            }
            (None, Some(i)) => {
                if let Some(a) = a {
                    self.insert_island_body(i, a);
                }
                self.islands[i].pairs.insert(0, p);
                i
            }
            (Some(i), Some(j)) => {
                if i != j {
                    self.merge_islands(i, j);
                }
                self.islands[i].pairs.insert(0, p);
                i
            }
        };
        if self.pair_continuous(p) {
            self.islands[isl].flags |= Island::HALF_STEPS;
        }
    }

    /// 0x61fc10: the body at the head of the island's body list.
    fn insert_island_body(&mut self, isl: usize, k: usize) {
        self.bodies[k].island = isl;
        self.islands[isl].bodies.insert(0, k);
        if !self.bodies[k].is_asleep() {
            self.islands[isl].flags |= Island::AWAKE;
        }
    }

    /// Merge 0x634fa0: island `j` into island `i` (bodies and pairs appended in list order).
    fn merge_islands(&mut self, i: usize, j: usize) {
        let other = std::mem::replace(
            &mut self.islands[j],
            Island { bodies: vec![], pairs: vec![], flags: 0, alive: false, split_pending: false, constraints: vec![] },
        );
        for &k in &other.bodies {
            self.bodies[k].island = i;
        }
        let isl = &mut self.islands[i];
        isl.bodies.extend(other.bodies);
        isl.pairs.extend(other.pairs);
        isl.constraints.extend(other.constraints);
        // [INFERRED] the merged island is awake when either was.
        isl.flags |= other.flags & (Island::HALF_STEPS | Island::AWAKE);
        isl.split_pending |= other.split_pending;
    }

    /// Island split 0x621f60 (physics-contacts.md "VEH-1 optimus_barrier frame 259" §3): every island with the
    /// split flag is unlinked and rebuilt: its bodies leave it (phys +0x2c = 0), its pairs are linked again in old
    /// list order with 0x621db0 ([`World::link_pair`]: new islands, head insertion, so a rebuilt island that stays
    /// connected has its pair list reversed and its body order rebuilt from the pairs), its constraints are re-added
    /// at the head of their body's new island in old list order (0x621960: one island's whole constraint list is
    /// reversed, both cars' parking rows of a shared island together), and every body still without an island
    /// gets its own. The new islands clear the old flags (& 0xf8), are awake when a body is awake and get the
    /// half-step flag only when one of their pairs is continuous.
    pub(crate) fn split_islands(&mut self) {
        for i in 0..self.islands.len() {
            if !self.islands[i].alive || !self.islands[i].split_pending {
                continue;
            }
            // An island a vehicle already stepped in this scene step splits at the next one.
            if self.vehicle_islands.contains(&i) {
                continue;
            }
            let old = std::mem::replace(
                &mut self.islands[i],
                Island { bodies: vec![], pairs: vec![], flags: 0, alive: false, split_pending: false, constraints: vec![] },
            );
            for &b in &old.bodies {
                self.bodies[b].island = NO_ISLAND;
            }
            let first = self.islands.len();
            for &p in &old.pairs {
                self.link_pair(p);
            }
            // 3: the constraints in old list order, each re-added at the head of its body's island (0x621960).
            let mut homeless = Vec::new();
            for &c in &old.constraints {
                match self.bodies[c.0].island {
                    NO_ISLAND => homeless.push(c),
                    j => self.islands[j].constraints.insert(0, c),
                }
            }
            for &b in &old.bodies {
                if self.bodies[b].island == NO_ISLAND {
                    let index = self.islands.len();
                    self.islands.push(Island { bodies: vec![b], pairs: vec![], flags: 0, alive: true, split_pending: false, constraints: vec![] });
                    self.bodies[b].island = index;
                }
            }
            // [INFERRED] A constraint whose body had no island yet (a body without pairs: never a vehicle, which
            // always has its static pair) joins the body's own island, head first.
            for c in homeless {
                let j = self.bodies[c.0].island;
                self.islands[j].constraints.insert(0, c);
            }
            for j in first..self.islands.len() {
                if !self.islands[j].alive {
                    continue;
                }
                let mut flags = old.flags & 0xf8;
                if self.islands[j].bodies.iter().any(|&b| !self.bodies[b].is_asleep()) {
                    flags |= Island::AWAKE;
                }
                if self.islands[j].pairs.iter().any(|&p| self.pair_continuous(p)) {
                    flags |= Island::HALF_STEPS;
                }
                self.islands[j].flags = flags;
            }
        }
    }

    /// Island step 0x634c30, repeated while the island is awake, time remains (> 0.0001) after a
    /// time-of-impact pass and fewer than 3 passes ran.
    pub(crate) fn island_step(
        &mut self,
        isl: usize,
        mut h: f32,
        host: &impl StaticGeometry,
        listener: &mut impl ContactListener,
    ) {
        self.log.island_steps.push(h);
        let mut passes = 0;
        loop {
            let inv_h = 1.0 / h;
            passes += 1;
            self.islands[isl].flags &= !Island::AWAKE;
            let bodies = self.islands[isl].bodies.clone();
            let g = self.config.gravity;
            for &b in &bodies {
                let body = &mut self.bodies[b];
                if body.is_frozen() {
                    continue;
                }
                let iw = body.world_inverse_inertia();
                body.iw = Some(iw);
                body.apply_gravity(g);
                body.integrate_velocity(h, &iw);
            }
            let pairs = self.islands[isl].pairs.clone();
            for &p in &pairs {
                self.contact_build(p, host, listener);
            }
            // Rows: island constraint list (none in the port), then each pair's joints.
            let mut rows: Vec<Row> = Vec::new();
            for &p in &pairs {
                match p {
                    PairRef::Static(b) => {
                        for j in &self.static_joints[b] {
                            joint_rows(j, None, Some(b), &self.bodies, &mut rows);
                        }
                    }
                    PairRef::Dyn(s) => {
                        let pr = self.pairs[s].as_ref().expect("live pair");
                        for j in &pr.joints {
                            joint_rows(j, Some(pr.a), Some(pr.b), &self.bodies, &mut rows);
                        }
                    }
                }
            }
            solve(&mut rows, &mut self.bodies, h, self.config.iterations);
            // Impulses back into the joints (0x6336f0), in row order.
            let mut at = 0;
            for &p in &pairs {
                let joints = match p {
                    PairRef::Static(b) => &mut self.static_joints[b],
                    PairRef::Dyn(s) => &mut self.pairs[s].as_mut().expect("live pair").joints,
                };
                for j in joints.iter_mut() {
                    j.lambda = [rows[at].lambda, rows[at + 1].lambda, rows[at + 2].lambda];
                    at += 3;
                }
            }
            // Body loop in island body order: each body's proxy moves at once (0x6230e0 -> 0x622e00 -> 0x635200),
            // so the second body's move sees the first one's new box.
            let mut awake = false;
            for &b in &bodies {
                let body = &mut self.bodies[b];
                body.iw = None;
                if body.is_frozen() {
                    continue;
                }
                body.apply_solver_delta();
                body.integrate_position(h);
                body.sync_matrix();
                body.update_broadphase();
                self.move_proxy(b);
                let body = &mut self.bodies[b];
                body.sleep_test(inv_h);
                awake |= !body.is_asleep();
            }
            if awake {
                self.islands[isl].flags |= Island::AWAKE;
            }
            let flags = self.islands[isl].flags;
            if flags & Island::HALF_STEPS != 0 && passes < 3 {
                self.toi(isl, &mut h, host);
            } else {
                h = 0.0;
            }
            if self.islands[isl].flags & Island::AWAKE == 0 {
                // A sleeping island releases its triangle lists (0x638890).
                for &p in &pairs {
                    if let PairRef::Static(b) = p {
                        self.refresh_static_nodes(b, 0);
                    }
                }
                break;
            }
            if !(h > 0.0001 && passes < 3) {
                break;
            }
        }
    }

    fn pair_view(&self, p: PairRef) -> PairView {
        match p {
            PairRef::Static(b) => {
                let body = &self.bodies[b];
                PairView {
                    a: None,
                    b: BodyId(b as u32),
                    thrown: [false, body.entity_thrown],
                    shape_flags: [0, body.shape.flags],
                }
            }
            PairRef::Dyn(s) => {
                let pr = self.pairs[s].as_ref().expect("live pair");
                let (a, b) = (&self.bodies[pr.a], &self.bodies[pr.b]);
                PairView {
                    a: Some(BodyId(pr.a as u32)),
                    b: BodyId(pr.b as u32),
                    thrown: [a.entity_thrown, b.entity_thrown],
                    shape_flags: [a.shape.flags, b.shape.flags],
                }
            }
        }
    }

    /// Contact build 0x633e80 for one pair. Skipped (joints kept) when neither shape is awake;
    /// the static world counts as awake [EMU: an asleep prop's static pair builds inside an awake
    /// island].
    pub(crate) fn contact_build(&mut self, p: PairRef, host: &impl StaticGeometry, listener: &mut impl ContactListener) {
        let mut list = Vec::new();
        match p {
            PairRef::Static(b) => {
                let body = &self.bodies[b];
                if self.config.collides(self.config.static_group, body.shape.group) {
                    let (lo, hi) = body.shape_aabb();
                    let mut tris: Vec<Tri> = Vec::new();
                    host.triangles_in_aabb(lo, hi, &mut tris);
                    self.stats.triangle_queries += 1;
                    // The host lists in visit order (head first = last emitted): node of visit j = emission k-1-j.
                    self.refresh_static_nodes(b, tris.len());
                    let body = &self.bodies[b];
                    let mut ctx = NarrowCtx { stats: &mut self.stats.narrow, edge_cache: &mut self.edge_cache, meshes: &self.meshes, query_mask: self.query_mask };
                    for (t, &node) in tris.iter().zip(self.static_nodes[b].iter().rev()) {
                        if t.material.is_some() && body.list.is_none() {
                            self.stats.triangle_materials_ignored += 1;
                        }
                        body_vs_triangle(t, node, b, body, &mut list, &mut ctx);
                    }
                }
            }
            PairRef::Dyn(s) => {
                let pr = self.pairs[s].as_ref().expect("live pair");
                let (a, b) = (&self.bodies[pr.a], &self.bodies[pr.b]);
                if a.is_asleep() && b.is_asleep() {
                    return;
                }
                if self.config.collides(a.shape.group, b.shape.group) {
                    let mut ctx = NarrowCtx { stats: &mut self.stats.narrow, edge_cache: &mut self.edge_cache, meshes: &self.meshes, query_mask: self.query_mask };
                    pair_points(pr.a, a, pr.b, b, &mut list, &mut ctx);
                }
            }
        }
        reduce(&mut list);
        let slop = self.config.slop;
        let joints = match p {
            PairRef::Static(b) => &mut self.static_joints[b],
            PairRef::Dyn(s) => &mut self.pairs[s].as_mut().expect("live pair").joints,
        };
        build_joints(joints, &mut list, slop, &self.materials);
        if !list.is_empty() {
            let view = self.pair_view(p);
            // Every contact build that produced points, with both velocities as the callback 0x50aa20 sees them
            // (after the velocity integration, before the solve), for the host's per-entity contact list (0x4fa960:
            // run-over COLL-12, the contact effects 0x4f3140). Bounded: the host drains it every tick.
            if self.contact_log.len() < 4096 {
                let (a, b) = match p {
                    PairRef::Static(b) => (None, b),
                    PairRef::Dyn(s) => {
                        let pr = self.pairs[s].as_ref().expect("live pair");
                        (Some(pr.a), pr.b)
                    }
                };
                self.contact_log.push(super::world::ContactBuild {
                    a: a.map(|i| super::BodyId(i as u32)),
                    b: super::BodyId(b as u32),
                    points: list.iter().map(|q| (q.point, q.normal)).collect(),
                    velocity: [a.map_or([0.0; 3], |i| self.bodies[i].v), self.bodies[b].v],
                });
            }
            let action = listener.on_contacts(&view, &list);
            let clear = |body: &mut Body| body.shape.flags &= !shape_flags::THROWN;
            if action.clear_continuous[0] {
                if let Some(a) = view.a {
                    clear(&mut self.bodies[a.0 as usize]);
                }
            }
            if action.clear_continuous[1] {
                clear(&mut self.bodies[view.b.0 as usize]);
            }
            if let (true, PairRef::Dyn(s)) = (self.config.contact_unpin, p) {
                // 0x505d80 on each entity whose partner moves faster than 1 m/s: it returns at once unless the record
                // holds a pin timer; otherwise the unpin 0x622c00(0) and E+0x8a = 0 (its effect 0x505d10 is host
                // side, not hosted). [INFERRED: the exact place in the island step; the callback runs here, after the
                // velocity integration and before the solve, so the released body is solved and integrated in this
                // step.]
                let pr = self.pairs[s].as_ref().expect("live pair");
                let (pa, pb) = (pr.a, pr.b);
                for (me, other) in [(pa, pb), (pb, pa)] {
                    let v = self.bodies[other].v;
                    if (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2] > 1.0 && self.records[me].pin_timer > 0 {
                        self.unpin(super::BodyId(me as u32));
                        self.stats.contact_unpins += 1;
                    }
                }
            }
            self.log.callbacks.push((view, list));
        }
    }

    /// Time-of-impact pass 0x634480. Every body of a continuous pair is moved back by v h and, when
    /// the relative speed exceeds 40 m/s, the pair is swept; each body then moves forward to the
    /// smallest fraction of its pairs and its rigid state is rebuilt from the matrix (which can
    /// change the quaternion's last bits even without a hit). The remaining time becomes
    /// (1 - t) h with t the largest fraction (the native sort is descending).
    pub(super) fn toi(&mut self, isl: usize, h: &mut f32, host: &impl StaticGeometry) {
        self.log.toi_calls.push(*h);
        let pairs: Vec<PairRef> =
            self.islands[isl].pairs.iter().copied().filter(|&p| self.pair_continuous(p)).collect();
        let sides = |w: &World, p: PairRef| -> (Option<usize>, usize) {
            match p {
                PairRef::Static(b) => (None, b),
                PairRef::Dyn(s) => {
                    let pr = w.pairs[s].as_ref().expect("live pair");
                    (Some(pr.a), pr.b)
                }
            }
        };
        let mut entries: Vec<(PairRef, f32)> = Vec::with_capacity(pairs.len());
        for &p in &pairs {
            entries.push((p, 1.0));
            let (a, b) = sides(self, p);
            if let Some(a) = a {
                self.bodies[a].toi_s = -1.0;
            }
            self.bodies[b].toi_s = -1.0;
        }
        let hh = *h;
        for e in entries.iter_mut() {
            let (a, b) = sides(self, e.0);
            let va = a.map(|i| self.bodies[i].v).unwrap_or([0.0; 3]);
            let vb = self.bodies[b].v;
            let rel = sub(va, vb);
            let da = scale(va, hh);
            let db = scale(vb, hh);
            for (x, d) in [(a, da), (Some(b), db)] {
                if let Some(x) = x {
                    let body = &mut self.bodies[x];
                    if body.toi_s < 0.0 {
                        body.toi_s = 1.0;
                        for k in 0..3 {
                            body.matrix[12 + k] = body.matrix[12 + k] - d[k];
                        }
                        let m = body.matrix;
                        body.set_shape_matrix(&m);
                    }
                }
            }
            let speed = sqrt0((rel[0] * rel[0] + rel[2] * rel[2]) + rel[1] * rel[1]);
            if speed > TOI_SPEED {
                let mut t = 1.0f32;
                // (The static world has no rigid body: va and so da are the zero vector.)
                if self.sweep(e.0, host, da, db, &mut t) && !(t < 0.0) {
                    e.1 = t;
                }
            }
        }
        // Descending in t (the native comparator returns a < b).
        entries.sort_by(|x, y| y.1.partial_cmp(&x.1).unwrap_or(std::cmp::Ordering::Equal));
        for &(p, t) in &entries {
            let (a, b) = sides(self, p);
            let sa = a.map(|i| self.bodies[i].toi_s).unwrap_or(1.0);
            let sb = self.bodies[b].toi_s;
            let m = if sa < sb { sa } else { sb };
            if !(m < t) {
                if let Some(a) = a {
                    let s = &mut self.bodies[a].toi_s;
                    *s = if t < *s { t } else { *s };
                }
                let s = &mut self.bodies[b].toi_s;
                *s = if t < *s { t } else { *s };
            }
        }
        for &(p, _) in &entries {
            let (a, b) = sides(self, p);
            for x in [a, Some(b)].into_iter().flatten() {
                let body = &mut self.bodies[x];
                if body.toi_s > 0.0 {
                    let d = scale(body.v, hh);
                    if body.toi_s > 1.0 {
                        body.toi_s = 1.0;
                    }
                    for k in 0..3 {
                        body.matrix[12 + k] = d[k] * body.toi_s + body.matrix[12 + k];
                    }
                    body.matrix[3] = 0.0;
                    body.matrix[7] = 0.0;
                    body.matrix[11] = 0.0;
                    body.matrix[15] = 1.0;
                    body.sync_from_matrix();
                    body.update_broadphase();
                    body.toi_s = 0.0;
                    self.move_proxy(x);
                }
            }
        }
        *h = match entries.first() {
            None => 0.0,
            Some(&(_, t)) => (1.0 - t) * *h,
        };
    }

    /// One conservative advancement 0x641c50, counted and logged.
    fn cast(&mut self, static_pair: bool, a: &impl Convex, b: &impl Convex, da: V3, db: V3) -> Cast {
        let c = conservative_advance(a, b, da, db);
        self.stats.toi_casts += 1;
        self.stats.toi_cast_hits += u64::from(c.hit());
        if c.outcome == CastOutcome::IterationCap {
            self.stats.toi_unresolved_sweeps += 1;
        }
        self.log.casts.push(CastLog { static_pair, cast: c });
        c
    }

    /// Pair sweep (vtable +0x10) over the displacements of shape A and shape B (physics-contacts.md
    /// §5.3a).
    ///
    /// Static pair 0x638be0: needs shape flags 0x20 and 0x1; the triangle list is refreshed at the
    /// rewound box (its unshrunk AABB), the box shrinks by slop + 0.011 (half = -e + half, restored
    /// as e + half, which can drift by an ulp), and every listed triangle is cast as shape A moving
    /// by 0 - db against the box. A triangle's fraction is kept when the cast hits and it is
    /// strictly inside (0, current t); the sweep reports a hit when any triangle was kept.
    ///
    /// Box-box 0x643af0: both boxes shrink by slop / 2 + 0.05, one cast of A by da - db against B
    /// writes t directly (also on a miss) and its hit flag is the result.
    fn sweep(&mut self, p: PairRef, host: &impl StaticGeometry, da: V3, db: V3, t: &mut f32) -> bool {
        let slop = self.config.slop;
        match p {
            PairRef::Static(b) => {
                let need = shape_flags::CONTINUOUS_STATIC | shape_flags::ENABLED;
                if self.bodies[b].shape.flags & need != need {
                    return false;
                }
                let (lo, hi) = self.bodies[b].shape_aabb();
                let mut tris = Vec::new();
                host.triangles_in_aabb(lo, hi, &mut tris);
                self.stats.triangle_queries += 1;
                // The sweep refreshes the same list (0x638930): the nodes are reissued too.
                self.refresh_static_nodes(b, tris.len());
                let e = slop + TOI_STATIC_SHRINK;
                let half = &mut self.bodies[b].shape.half;
                *half = half.map(|v| -e + v);
                let (half, matrix) = (self.bodies[b].shape.half, self.bodies[b].shape.matrix);
                let shape = BoxSupport { half, m: &matrix };
                let mut found = false;
                for tri in &tris {
                    let c = self.cast(true, &TriSupport { v: &tri.v }, &shape, da, db);
                    if c.hit() && c.t < *t && c.t > 0.0 {
                        *t = c.t;
                        found = true;
                    }
                }
                let half = &mut self.bodies[b].shape.half;
                *half = half.map(|v| e + v);
                found
            }
            PairRef::Dyn(s) => {
                let (a, b) = {
                    let pr = self.pairs[s].as_ref().expect("live pair");
                    (pr.a, pr.b)
                };
                if self.bodies[a].is_compound() || self.bodies[b].is_compound() {
                    // A list pair has the generic pair sweep 0x633940, which needs shape bit 0x1
                    // on both shapes; a shape list never has it (flags 0x06): no sweep.
                    return false;
                }
                let e = slop * 0.5 + TOI_BOX_SHRINK;
                for x in [a, b] {
                    let half = &mut self.bodies[x].shape.half;
                    *half = half.map(|v| -e + v);
                }
                let (sa, sb) = (self.bodies[a].shape, self.bodies[b].shape);
                let c = self.cast(
                    false,
                    &BoxSupport { half: sa.half, m: &sa.matrix },
                    &BoxSupport { half: sb.half, m: &sb.matrix },
                    da,
                    db,
                );
                *t = c.t;
                for x in [a, b] {
                    let half = &mut self.bodies[x].shape.half;
                    *half = half.map(|v| e + v);
                }
                c.hit()
            }
        }
    }
}

/// The shapes a body offers to a pair function: its box, or each child of its list (list order).
fn pair_shapes(index: usize, body: &Body) -> Vec<ShapeRef<'_>> {
    let id = BodyId(index as u32);
    match &body.list {
        None => vec![ShapeRef::Box(&body.shape, Owner::Shape(id))],
        Some(l) => l
            .children
            .iter()
            .enumerate()
            .map(|(k, c)| {
                let o = Owner::Child(id, k as u16);
                match &c.shape {
                    ChildShape::Box(s) => ShapeRef::Box(s, o),
                    ChildShape::Capsule(s) => ShapeRef::Capsule(s, o),
                    ChildShape::Sphere(s) => ShapeRef::Sphere(s, o),
                    ChildShape::Mesh(s) => ShapeRef::Mesh(s, o),
                }
            })
            .collect(),
    }
}

/// Points of one static triangle against a body: the (2, type) pair function (box 0x63a980,
/// capsule 0x639d60, sphere 0x63a3b0), or for a shape list 0x639200: every child in child order
/// through the generic pair 0x626570 (the child is the point owner).
fn body_vs_triangle(t: &Tri, node: u32, index: usize, body: &Body, list: &mut Vec<ContactPoint>, ctx: &mut NarrowCtx) {
    for s in pair_shapes(index, body) {
        generic(ShapeRef::Tri { tri: t, node }, s, list, ctx);
    }
}

/// Dynamic pair contact functions: (4, 4) box-box 0x63e4c0; (4, 8) 0x639200: box A against each
/// child of list B; (8, 8) 0x639240: for each child of A, each child of B; all through the
/// generic pair 0x626570 (lower type first, normals negated when it swapped; box-capsule
/// 0x63db70, box-sphere 0x63c4d0, capsule-capsule 0x63bd90, sphere-sphere 0x63c2f0,
/// sphere-capsule 0x63c0e0). A pair with one list always has the box as shape A (0x6339d0
/// orders by type).
fn pair_points(ai: usize, a: &Body, bi: usize, b: &Body, list: &mut Vec<ContactPoint>, ctx: &mut NarrowCtx) {
    for sa in pair_shapes(ai, a) {
        for sb in pair_shapes(bi, b) {
            generic(sa, sb, list, ctx);
        }
    }
}
