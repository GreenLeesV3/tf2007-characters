//! Ribbon trails (private ribbons-speedometer.md 1): the manager behind the STREAK1-4 / POLESTREAK
//! clip events (constructor 0x4188a0, add 0x417950, update 0x4181f0, draw 0x4182f0). 8 trails and 64
//! nodes shared by every user; each call appends a node with both edge points and a life; the edges
//! between nodes are cubic Bezier segments subdivided by a twist / bend count; the draw is one
//! triangle strip per trail (or one per cross strip) of at most 200 vertices.
use glam::Vec3;
use std::collections::BTreeMap;

pub const NODES: usize = 64;
pub const TRAILS: usize = 8;
/// Vertex budget per trail strip (scratch buffer 0x3840 bytes / 36, half for the cross copies).
pub const BUDGET: usize = 200;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Node {
    p: [Vec3; 2],
    t: [Vec3; 2],
    samples: [[Vec3; 7]; 2],
    older: Option<usize>,
    newer: Option<usize>,
    /// Subdivision count of the segment between this node and the next newer one (1..8).
    n: u8,
    life: f32,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Trail {
    head: Option<usize>,
    owner: Option<u64>,
    colour: u32,
    /// +0x14 = 2 sqrt(L): the alpha scale.
    alpha_scale: f32,
    touched: bool,
    mirror: bool,
    cross: u8,
    /// Caller args 5 / 6 (material choice; STREAK passes 0 / 0).
    a5: u8,
    a6: bool,
}

/// One drawn vertex: position (caller space), ARGB, tu across, tv along.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vertex {
    pub pos: Vec3,
    pub argb: u32,
    pub tu: f32,
    pub tv: f32,
}

/// One triangle strip and the material it uses (0 = 0x4d70, 1 = 0x4d74, 2 = 0x4d78, 3 = 0x4d7c).
#[derive(Debug, Clone, PartialEq)]
pub struct Strip {
    pub verts: Vec<Vertex>,
    pub material: u8,
}

#[derive(Debug, Clone, Default, PartialEq, serde::Serialize)]
pub struct Stats {
    pub calls: u32,
    pub trails_started: u32,
    pub trail_pool_empty: u32,
    pub node_pool_empty: u32,
    pub budget_stops: u32,
    pub detached: u32,
    /// Keyed adds refused because the 8-entry key -> trail table R+0x4d20 was full (0x417900 returned 0).
    pub key_table_full: u32,
}

/// Entries of the key -> trail table R+0x4d20 (0x417900).
pub const KEYS: usize = 8;

#[derive(Debug, Clone)]
pub struct Manager {
    nodes: Vec<Node>,
    node_free: Vec<usize>,
    trails: Vec<Trail>,
    trail_free: Vec<usize>,
    /// Active trails, most recently acquired first.
    active: Vec<usize>,
    owners: BTreeMap<u64, usize>,
    /// Keys holding an entry of the key table R+0x4d20 (add_keyed).
    keyed: std::collections::BTreeSet<u64>,
    pub stats: Stats,
}

impl Default for Manager {
    fn default() -> Self {
        Self {
            nodes: vec![Node::default(); NODES],
            node_free: (0..NODES).rev().collect(),
            trails: vec![Trail::default(); TRAILS],
            trail_free: (0..TRAILS).rev().collect(),
            active: Vec::new(),
            owners: BTreeMap::new(),
            keyed: std::collections::BTreeSet::new(),
            stats: Stats::default(),
        }
    }
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 { v / l } else { Vec3::ZERO }
}

/// Bezier evaluator 0x4175e0: s^3 A + 3 s^2 t (A + TA) + 3 s t^2 (B - TB) + t^3 B.
fn bezier(a: Vec3, ta: Vec3, b: Vec3, tb: Vec3, t: f32) -> Vec3 {
    let s = 1.0 - t;
    a * (s * s * s) + (a + ta) * (3.0 * s * s * t) + (b - tb) * (3.0 * s * t * t) + b * (t * t * t)
}

impl Manager {
    pub fn active_trails(&self) -> usize {
        self.active.len()
    }

    pub fn live_nodes(&self) -> usize {
        NODES - self.node_free.len()
    }

    fn release_trail(&mut self, t: usize) {
        self.active.retain(|&a| a != t);
        if let Some(o) = self.trails[t].owner.take() {
            if self.owners.get(&o) == Some(&t) {
                self.owners.remove(&o);
            }
        }
        self.trails[t] = Trail::default();
        self.trail_free.push(t);
    }

    /// Fill `older`'s samples for the segment newer -> older (i = 1..n-1, t = i / n).
    fn fill(&mut self, newer: usize, older: usize) {
        let (a, b) = (self.nodes[newer], self.nodes[older]);
        let n = b.n.max(1);
        let mut samples = b.samples;
        for e in 0..2 {
            for i in 1..n {
                let t = f32::from(i) / f32::from(n);
                samples[e][usize::from(i - 1)] = bezier(a.p[e], a.t[e], b.p[e], b.t[e], t);
            }
        }
        self.nodes[older].samples = samples;
    }

    /// Keyed add: 0x417900 finds the key in the 8-entry table R+0x4d20 or takes the first free entry (key 0), else
    /// returns 0 and the caller adds nothing; then 0x417950 with the entry's trail handle [Observed 0x417900..
    /// 0x41793e]. An entry frees when its trail detaches (ageing 0x418239: not touched since the last update), which
    /// is when the owner leaves `owners` here.
    pub fn add_keyed(&mut self, key: u64, pts: [Vec3; 2], life: f32, argb: u32, a5: u8, a6: bool) {
        let owners = &self.owners;
        self.keyed.retain(|k| owners.contains_key(k));
        if !self.keyed.contains(&key) {
            if self.keyed.len() >= KEYS {
                self.stats.key_table_full += 1;
                return;
            }
            self.keyed.insert(key);
        }
        self.add(key, pts, life, argb, a5, a6);
    }

    /// Add 0x417950: append a node to the owner's trail (acquired on first use), life `life`, ARGB.
    pub fn add(&mut self, owner: u64, pts: [Vec3; 2], life: f32, argb: u32, a5: u8, a6: bool) {
        self.stats.calls += 1;
        let t = match self.owners.get(&owner) {
            Some(&t) => t,
            None => {
                let Some(t) = self.trail_free.pop() else {
                    self.stats.trail_pool_empty += 1;
                    return;
                };
                self.active.insert(0, t);
                let cross = ((pts[0] - pts[1]).length() * 4.0).trunc().clamp(1.0, 5.0) as u8;
                self.trails[t] = Trail { head: None, owner: Some(owner), colour: argb, alpha_scale: if life > 0.0 { 2.0 * life.sqrt() } else { 0.0 }, touched: false, mirror: false, cross, a5, a6 };
                self.owners.insert(owner, t);
                self.stats.trails_started += 1;
                t
            }
        };
        self.trails[t].touched = true;
        let Some(n0) = self.node_free.pop() else {
            self.stats.node_pool_empty += 1;
            if self.trails[t].head.is_none() {
                self.release_trail(t);
            } else {
                // The orphaned trail keeps fading; the owner starts over.
                self.trails[t].owner = None;
                self.owners.remove(&owner);
            }
            return;
        };
        let n1 = self.trails[t].head;
        self.nodes[n0] = Node { p: pts, life, older: n1, n: 1, ..Node::default() };
        self.trails[t].head = Some(n0);
        let Some(n1) = n1 else { return };
        self.nodes[n1].newer = Some(n0);
        for e in 0..2 {
            self.nodes[n0].t[e] = (self.nodes[n1].p[e] - self.nodes[n0].p[e]) / 3.0;
        }
        match self.nodes[n1].older {
            Some(n2) => {
                let mut c_max = self.nodes[n2].n;
                for e in 0..2 {
                    let d1 = self.nodes[n1].p[e] - self.nodes[n0].p[e];
                    let d2 = self.nodes[n2].p[e] - self.nodes[n1].p[e];
                    self.nodes[n1].t[e] = d1 + 0.5 * d2;
                    let c = ((1.0 - unit(d1).dot(unit(d2))) * 24.0).trunc().clamp(1.0, 8.0) as u8;
                    c_max = c_max.max(c);
                }
                self.nodes[n2].n = c_max;
                for e in 0..2 {
                    self.nodes[n1].t[e] /= 3.0;
                }
                self.fill(n1, n2);
            }
            None => {
                for e in 0..2 {
                    self.nodes[n1].t[e] = (self.nodes[n1].p[e] - self.nodes[n0].p[e]) / 3.0;
                }
            }
        }
        // Twist count of the head segment (overwrites), then its samples.
        let u0 = self.nodes[n0].p[1] - self.nodes[n0].p[0];
        let u1 = self.nodes[n1].p[1] - self.nodes[n1].p[0];
        self.nodes[n1].n = ((1.0 - unit(u0).dot(unit(u1))) * 16.0).trunc().clamp(1.0, 8.0) as u8;
        self.fill(n0, n1);
    }

    /// Update 0x4181f0 (skipped when dt == 0): detach trails not called since the last update, age
    /// every node, free the oldest when expired (one per trail per frame), release empty trails.
    pub fn update(&mut self, dt: f32) {
        if dt == 0.0 {
            return;
        }
        for t in self.active.clone() {
            if !self.trails[t].touched {
                if let Some(o) = self.trails[t].owner.take() {
                    if self.owners.get(&o) == Some(&t) {
                        self.owners.remove(&o);
                        self.stats.detached += 1;
                    }
                }
            }
            self.trails[t].touched = false;
            let mut tail = None;
            let mut cur = self.trails[t].head;
            while let Some(i) = cur {
                self.nodes[i].life -= dt;
                tail = Some(i);
                cur = self.nodes[i].older;
            }
            if let Some(i) = tail.filter(|&i| self.nodes[i].life <= 0.0) {
                match self.nodes[i].newer {
                    Some(nw) => self.nodes[nw].older = None,
                    None => self.trails[t].head = None,
                }
                self.nodes[i] = Node::default();
                self.node_free.push(i);
            }
            if self.trails[t].head.is_none() {
                self.release_trail(t);
            }
        }
    }

    /// Draw 0x4182f0: the strips of every active trail (most recent first).
    pub fn strips(&mut self) -> Vec<Strip> {
        let mut out = Vec::new();
        for &t in self.active.iter().take(TRAILS) {
            let trail = self.trails[t];
            let a = (trail.colour >> 24) as f32;
            let mut verts: Vec<Vertex> = Vec::new();
            let mut cur = trail.head;
            while let Some(i) = cur {
                let node = self.nodes[i];
                let older = node.older.map(|o| self.nodes[o]);
                let n_older = older.map_or(0, |o| usize::from(o.n));
                if verts.len() + 2 * n_older + 2 >= BUDGET {
                    self.stats.budget_stops += 1;
                    break;
                }
                let alpha = if node.life <= 0.0 { 0 } else { ((node.life.sqrt() * a * trail.alpha_scale) as i64).clamp(0, 255) as u32 };
                let argb = (alpha << 24) | (trail.colour & 0x00ff_ffff);
                verts.push(Vertex { pos: node.p[0], argb, tu: 0.01, tv: 0.0 });
                verts.push(Vertex { pos: node.p[1], argb, tu: 0.99, tv: 0.0 });
                if let Some(o) = older {
                    for m in 0..n_older.saturating_sub(1) {
                        verts.push(Vertex { pos: o.samples[0][m], argb, tu: 0.01, tv: 0.0 });
                        verts.push(Vertex { pos: o.samples[1][m], argb, tu: 1.01, tv: 0.0 });
                    }
                }
                cur = node.older;
            }
            let v = verts.len();
            if v <= 2 {
                continue;
            }
            for k in (0..v).step_by(2) {
                let tv = k as f32 / v as f32 * 0.99;
                verts[k].tv = tv;
                if k + 1 < v {
                    verts[k + 1].tv = tv;
                }
            }
            let material = match (trail.a5 != 0, trail.a6) {
                (false, false) => 0,
                (true, false) => 1,
                (false, true) => 2,
                (true, true) => 3,
            };
            let s = trail.cross;
            if s < 2 {
                out.push(Strip { verts, material });
                continue;
            }
            for j in 0..s {
                let mut f0 = f32::from(j) / f32::from(s);
                let mut f1 = f32::from(j + 1) / f32::from(s);
                if trail.mirror {
                    f0 = 2.0 * f0.min(1.0 - f0);
                    f1 = 2.0 * f1.min(1.0 - f1);
                }
                let mut sub = Vec::with_capacity(v);
                for k in (0..v - 1).step_by(2) {
                    let (e0, e1) = (verts[k], verts[k + 1]);
                    for f in [f0, f1] {
                        sub.push(Vertex { pos: e0.pos.lerp(e1.pos, f), argb: e0.argb, tu: e0.tu + (e1.tu - e0.tu) * f, tv: e0.tv });
                    }
                }
                out.push(Strip { verts: sub, material });
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn node_alpha_and_cross_strips() {
        // R1: life 0.3 -> 76, 0.15 -> 54, 0.01 -> 14 (A = 128, W = 2 sqrt(0.3)).
        let w = 2.0 * 0.3f32.sqrt();
        let alpha = |life: f32| (life.sqrt() * 128.0 * w) as i64;
        assert_eq!([alpha(0.3), alpha(0.15), alpha(0.033333), alpha(0.01)], [76, 54, 25, 14]);
        // R2: cross strips from the first call's edge length.
        let mut m = Manager::default();
        for (len, want) in [(0.2f32, 1u8), (0.6, 2), (1.3, 5), (2.0, 5)] {
            m.add(len.to_bits() as u64, [Vec3::ZERO, Vec3::X * len], 0.3, 0x8080_8080, 0, false);
            let t = m.owners[&(len.to_bits() as u64)];
            assert_eq!(m.trails[t].cross, want, "len {len}");
        }
    }

    #[test]
    fn bend_samples_bow_outward() {
        // R4: edge path N2 (0,0,0) -> N1 (1,0,0) -> N0 (1,1,0); both edges equal (twist 1).
        let mut m = Manager::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0)] {
            m.add(7, [p, p], 0.3, 0x8080_8080, 0, false);
        }
        let t = m.owners[&7];
        let n0 = m.trails[t].head.unwrap();
        let n1 = m.nodes[n0].older.unwrap();
        let n2 = m.nodes[n1].older.unwrap();
        assert_eq!(m.nodes[n2].n, 8);
        let want = [(0.922852, -0.095703), (0.820312, -0.140625), (0.698242, -0.146484), (0.5625, -0.125), (0.418945, -0.087891), (0.273438, -0.046875), (0.131836, -0.013672)];
        for (i, (x, y)) in want.iter().enumerate() {
            let s = m.nodes[n2].samples[0][i];
            assert!((s.x - x).abs() < 1e-5 && (s.y - y).abs() < 1e-5, "{i}: {s:?}");
        }
        // R6-like: N0 pair + N1 pair + 7 samples + N2 pair = 20 vertices, tv per pair.
        let strips = m.strips();
        assert_eq!(strips.len(), 1);
        assert_eq!(strips[0].verts.len(), 2 + 2 * (m.nodes[n1].n as usize - 1) + 2 + 14 + 2);
        assert_eq!(strips[0].verts[0].tv, 0.0);
    }

    #[test]
    fn lifecycle_detach_and_fade() {
        let mut m = Manager::default();
        let dt = 1.0 / 30.0;
        for i in 0..5 {
            m.update(dt);
            m.add(1, [Vec3::new(i as f32, 0.0, 0.0), Vec3::new(i as f32, 1.0, 0.0)], 0.3, 0x8080_8080, 0, false);
        }
        assert_eq!(m.live_nodes(), 5);
        // No call for one whole update: detached; the next call starts a new trail.
        m.update(dt);
        m.update(dt);
        assert_eq!(m.stats.detached, 1);
        m.add(1, [Vec3::ZERO, Vec3::Y], 0.3, 0x8080_8080, 0, false);
        assert_eq!(m.active_trails(), 2);
        // Everything fades out and returns to the pools.
        for _ in 0..40 {
            m.update(dt);
        }
        assert_eq!((m.active_trails(), m.live_nodes()), (0, 0));
    }
}
