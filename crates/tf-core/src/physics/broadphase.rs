//! The incremental sweep-and-prune broadphase and its overlap events (physics-contacts.md "VEH-1 optimus_barrier
//! frame 259"; the executable reference is research/notes/veh1_sap_check.py `move()`).
//!
//! Every body owns one proxy whose box is the broadphase box *at its last proxy move*. A proxy move 0x635200
//! (from the island step's body loop 0x6230e0 -> 0x622e00, the host placements, the vehicle mirror) updates the
//! axes in the order x, z, y; per axis the min endpoint moves first unless the new min lies above the old max
//! (then the max first). An endpoint passing an endpoint of the other type of another proxy (insertion sort
//! 0x642240; at equal values a min sits before a max) fires 0x6421a0: min up past a max or max down past a min =
//! END, min down past a max or max up past a min = BEGIN, queued only when the two proxies overlap (inclusive) on
//! the two other axes *with the values stored at that moment* (0x641e30 / 0x641dc0). Events are (moving, passed)
//! when the endpoint moves up and (passed, moving) when it moves down. The overlap pass 0x6221e0 consumes them in
//! queue order: END destroys the pair (joints and warm start lost) and flags its island for a split, BEGIN makes
//! a fresh pair linked at the head of the pair list (0x6339a0 / 0x621db0). Nothing cancels an END by a later
//! BEGIN for the same two proxies, so two bodies moving the same way can lose and re-make their pair in one
//! step (the optimus_barrier frame-259 transient).
//!
//! The native endpoint arrays are O(swaps) per move; the port compares the old and new endpoint against every
//! other proxy's stored box (O(n) per move) with the same result. Events of one endpoint move are queued in
//! passing order (ascending values moving up, descending moving down); passed endpoints at equal values keep the
//! body index order [INFERRED: the native array order of equal endpoints depends on their insertion history].

use super::island::PairRef;
use super::world::World;

/// One queued overlap event (0x632750: {proxy A, proxy B, flag 0 begin / 1 end}).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OverlapEvent {
    pub begin: bool,
    pub a: usize,
    pub b: usize,
}

/// Axis order of a proxy move (axis objects +0xc, +0x24, +0x18).
const AXES: [usize; 3] = [0, 2, 1];

impl World {
    /// The two proxies overlap (inclusive, 0x641dc0) on every axis but `skip`, with the stored boxes.
    fn proxies_overlap_except(&self, p: usize, q: usize, skip: usize) -> bool {
        let (a, b) = (&self.proxies[p], &self.proxies[q]);
        (0..3).filter(|&k| k != skip).all(|k| !(b.1[k] < a.0[k] || b.0[k] > a.1[k]))
    }

    /// Proxy move 0x635200 of body `p` to its current broadphase box: queues the BEGIN / END events of the
    /// endpoint moves (see the module doc).
    pub(crate) fn move_proxy(&mut self, p: usize) {
        let new = self.bodies[p].broadphase;
        if self.proxies[p] == new {
            return;
        }
        let n = self.proxies.len();
        let mut passed: Vec<(f32, usize)> = Vec::new();
        for k in AXES {
            let max_first = new.0[k] > self.proxies[p].1[k];
            for step in 0..2 {
                let is_min = (step == 0) != max_first;
                let from = if is_min { self.proxies[p].0[k] } else { self.proxies[p].1[k] };
                let to = if is_min { new.0[k] } else { new.1[k] };
                passed.clear();
                if to != from {
                    let up = to > from;
                    for q in (0..n).filter(|&q| q != p) {
                        // The other type's endpoint: a max for a moving min, a min for a moving max.
                        let v = if is_min { self.proxies[q].1[k] } else { self.proxies[q].0[k] };
                        let hit = match (is_min, up) {
                            (true, true) => from <= v && v < to,
                            (true, false) => to <= v && v < from,
                            (false, true) => from < v && v <= to,
                            (false, false) => to < v && v <= from,
                        };
                        if hit {
                            passed.push((v, q));
                        }
                    }
                    if up {
                        passed.sort_by(|x, y| x.0.total_cmp(&y.0));
                    } else {
                        passed.sort_by(|x, y| y.0.total_cmp(&x.0));
                    }
                    for &(_, q) in &passed {
                        if !self.proxies_overlap_except(p, q, k) {
                            continue;
                        }
                        // min up / max down = END, min down / max up = BEGIN; (moving, passed) upward.
                        let begin = is_min != up;
                        let (a, b) = if up { (p, q) } else { (q, p) };
                        self.events.push(OverlapEvent { begin, a, b });
                    }
                }
                if is_min {
                    self.proxies[p].0[k] = to;
                } else {
                    self.proxies[p].1[k] = to;
                }
            }
        }
    }

    /// Proxy insertion 0x632b10 for body `p` (its box already stored): a BEGIN (other, new) for every proxy that
    /// overlaps the new box on all three axes. Candidate order (0x6329a0 on axis x): the proxies whose x interval
    /// holds the new min (0x6328a0 walks back from the new min: descending stored min), then the proxies whose
    /// min lies inside the new interval in ascending order [Observed order; tie handling INFERRED].
    pub(crate) fn insert_proxy(&mut self, p: usize) {
        let new = self.proxies[p];
        let mut stab: Vec<(f32, usize)> = Vec::new();
        let mut inside: Vec<(f32, usize)> = Vec::new();
        for q in (0..self.proxies.len()).filter(|&q| q != p) {
            let (lo, hi) = (self.proxies[q].0[0], self.proxies[q].1[0]);
            if lo < new.0[0] && hi >= new.0[0] {
                stab.push((lo, q));
            } else if new.0[0] <= lo && lo <= new.1[0] {
                inside.push((lo, q));
            }
        }
        stab.sort_by(|x, y| y.0.total_cmp(&x.0));
        inside.sort_by(|x, y| x.0.total_cmp(&y.0));
        for (_, q) in stab.into_iter().chain(inside) {
            if self.proxies_overlap_except(p, q, 0) {
                self.events.push(OverlapEvent { begin: true, a: q, b: p });
            }
        }
    }

    /// Bodies whose broadphase box was changed outside the world API move their proxy now (body index order).
    fn catch_up_proxies(&mut self) {
        for k in 0..self.bodies.len() {
            if self.bodies[k].broadphase != self.proxies[k] {
                self.stats.proxy_catch_ups += 1;
                self.move_proxy(k);
            }
        }
    }

    /// Overlap pass 0x6221e0: the queued events in order (the queue is empty afterwards).
    pub(crate) fn overlap_pass(&mut self) {
        self.catch_up_proxies();
        let events = std::mem::take(&mut self.events);
        for e in events {
            if e.begin {
                self.begin_pair(e.a, e.b);
            } else {
                self.end_pair(e.a, e.b);
            }
        }
    }

    fn find_pair(&self, a: usize, b: usize) -> Option<usize> {
        self.pairs
            .iter()
            .position(|p| p.as_ref().is_some_and(|p| (p.a == a && p.b == b) || (p.a == b && p.b == a)))
    }

    /// END: the pair (found in either body's island, 0x61fab0) is unlinked and destroyed; its island gets the
    /// split flag (island +0x14 |= 2). No pair (a filtered couple): nothing.
    fn end_pair(&mut self, a: usize, b: usize) {
        let Some(slot) = self.find_pair(a, b) else { return };
        let pa = self.pairs[slot].as_ref().expect("live pair").a;
        let isl = self.bodies[pa].island;
        self.islands[isl].pairs.retain(|r| *r != PairRef::Dyn(slot));
        self.islands[isl].split_pending = true;
        self.pairs[slot] = None;
    }

    /// BEGIN: collision filter, the no-collide set world+0x20 (0x621480), then a new pair 0x6339a0 (shape A =
    /// the lower shape type, 0x6339d0: box 4 before list 8; same types keep the event order) linked by 0x621db0.
    fn begin_pair(&mut self, a: usize, b: usize) {
        let (ga, gb) = (self.bodies[a].shape.group, self.bodies[b].shape.group);
        if !self.config.collides(ga, gb) || self.no_collide.contains(&(a.min(b), a.max(b))) {
            return;
        }
        if self.find_pair(a, b).is_some() {
            self.stats.begin_existing_pair += 1;
            return;
        }
        let (a, b) = if self.bodies[a].is_compound() && !self.bodies[b].is_compound() { (b, a) } else { (a, b) };
        // Two cars make an ordinary pair ("VEH-1 car vs car oracle" §3: filter word 2 has bit 2, shape byte +7 is 0).
        if self.is_vehicle(a) && self.is_vehicle(b) {
            self.vstats.vehicle_pairs += 1;
        }
        self.create_pair(a, b);
    }
}
