//! AI path-network queries over `tf_formats::ai2` networks (ai-navigation.md 3): the route cost along
//! the precomputed next-hop table (0x541000) and the incremental nearest-link search used to snap a
//! point onto the network (0x541fb0, step 3). Engine-free; a host level supplies the networks.
//!
//! Also here: link containment 0x54a9f0 ([`containment`]), per-tick relocation 0x54b730
//! ([`relocate`]; the first end node tried is INFERRED) and the jink point ([`jink_point`]).
//!
//! The mode-1 follower 0x545410 (end choice, route walk, string-pull, turn gates 0x5440e0) and the exact
//! corridor test 0x541860 with the node y bands work in the network's native frame ([`follow`],
//! [`corridor`], [`relocate_native`]). Not here: modes 3/4/6, zones (none shipped).
use glam::Vec3;
use tf_formats::ai2::Network;

/// A located position on a network: the link found so far, the node scan cursor and the best
/// squared distance (the 0x18-byte nav block's search part).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Block {
    pub link: Option<u16>,
    pub cursor: usize,
    pub best_d2: f32,
}

impl Default for Block {
    fn default() -> Self {
        Self { link: None, cursor: 0, best_d2: f32::MAX }
    }
}

fn node_pos(net: &Network, i: usize) -> Vec3 {
    Vec3::from_array(net.nodes[i].position)
}

/// Route cost 0x541000: sum of the stored link costs along the next-hop chain from `from` to `to`;
/// 0 for the same node, FLT_MAX when the table says unreachable or a link's type mask intersects
/// `type_mask`.
pub fn route_cost(net: &Network, from: usize, to: usize, type_mask: u16) -> f32 {
    let n = net.nodes.len();
    if from >= n || to >= n || net.route.len() != n * n {
        return f32::MAX;
    }
    let (mut at, mut cost) = (from, 0.0f32);
    for _ in 0..n {
        if at == to {
            return cost;
        }
        let hop = net.hop(at, to);
        let Some(&li) = (hop != 0xff).then(|| net.nodes[at].links.get(usize::from(hop))).flatten() else { return f32::MAX };
        let link = net.links[usize::from(li)];
        if link.types & type_mask != 0 {
            return f32::MAX;
        }
        cost += link.cost;
        at = if usize::from(link.a) == at { usize::from(link.b) } else { usize::from(link.a) };
    }
    f32::MAX
}

/// Squared distance from `p` to the segment a-b (0x61d300).
pub fn segment_d2(p: Vec3, a: Vec3, b: Vec3) -> f32 {
    let ab = b - a;
    let t = if ab.length_squared() > 0.0 { ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
    (p - (a + ab * t)).length_squared()
}

/// One incremental nearest-link step of 0x541fb0 (step 3): scan `min(budget, nodes)` nodes from the
/// block cursor (wrapping), test every link of each, keep a link only when strictly closer than the
/// best so far. Repeated calls with a small budget converge on the nearest link.
pub fn locate(net: &Network, point: Vec3, block: &mut Block, budget: usize) {
    let n = net.nodes.len();
    if n == 0 {
        return;
    }
    for _ in 0..budget.min(n) {
        let i = block.cursor % n;
        for &li in &net.nodes[i].links {
            let l = net.links[usize::from(li)];
            let d2 = segment_d2(point, node_pos(net, usize::from(l.a)), node_pos(net, usize::from(l.b)));
            if d2 < block.best_d2 {
                block.best_d2 = d2;
                block.link = Some(li);
            }
        }
        block.cursor = (i + 1) % n;
    }
}

/// Link containment 0x54a9f0 (REA decompile, fight-live.md): the corridor of a link is the convex
/// hull of two discs at its end nodes, radius = node radius - own radius when the node radius exceeds
/// own radius + 0.05 (0x6c0b78), else the node radius; the hull equals the union of discs along the link
/// with linearly interpolated radii, so every link through a junction includes the junction's disc.
/// Returns (inside, outside distance). [LAB: no y band test (flat lab floor); XZ only]
pub fn containment(net: &Network, link: u16, point: Vec3, own_radius: f32) -> (bool, f32) {
    let l = net.links[usize::from(link)];
    let (a, b) = (usize::from(l.a), usize::from(l.b));
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    let radius = |i: usize| {
        let w = net.nodes[i].radius;
        if w > own_radius + 0.05 { w - own_radius } else { w }
    };
    let (pa, pb, p) = (flat(node_pos(net, a)), flat(node_pos(net, b)), flat(point));
    let (ra, rb) = (radius(a), radius(b));
    // min over s of |p - c(s)| - r(s): convex in s, golden-section search on [0, 1].
    let g = |s: f32| (p - (pa + (pb - pa) * s)).length() - (ra + (rb - ra) * s);
    let (mut lo, mut hi) = (0.0f32, 1.0f32);
    for _ in 0..40 {
        let m1 = lo + (hi - lo) * 0.382;
        let m2 = lo + (hi - lo) * 0.618;
        if g(m1) <= g(m2) { hi = m2 } else { lo = m1 }
    }
    let d = g(0.5 * (lo + hi)).min(g(0.0)).min(g(1.0));
    (d <= 0.0, d.max(0.0))
}

pub fn contains(net: &Network, link: u16, point: Vec3, own_radius: f32) -> bool {
    containment(net, link, point, own_radius).0
}

/// Per-tick relocation 0x54b730 (ai-navigation.md 3.1): the current link, then every link of its two
/// end nodes, then `budget` nodes round robin from `cursor`; the first link that contains the point
/// becomes current. None found: the current link is kept (off path) [INFERRED].
pub fn relocate(net: &Network, current: Option<u16>, cursor: &mut usize, point: Vec3, own_radius: f32, budget: usize) -> (Option<u16>, bool) {
    if let Some(c) = current {
        if contains(net, c, point, own_radius) {
            return (Some(c), true);
        }
        let l = net.links[usize::from(c)];
        // The end node on the actor's current side first (0x54b730 `E+0x158`) [INFERRED: the nearer end].
        let near_a = (point - node_pos(net, usize::from(l.a))).length_squared() <= (point - node_pos(net, usize::from(l.b))).length_squared();
        let ends = if near_a { [l.a, l.b] } else { [l.b, l.a] };
        for end in ends {
            for &li in &net.nodes[usize::from(end)].links {
                if li != c && contains(net, li, point, own_radius) {
                    return (Some(li), true);
                }
            }
        }
    }
    let n = net.nodes.len();
    for _ in 0..budget.min(n) {
        let i = *cursor % n;
        *cursor = (i + 1) % n;
        for &li in &net.nodes[i].links {
            if contains(net, li, point, own_radius) {
                return (Some(li), true);
            }
        }
    }
    (current, false)
}

/// Jink point 0x547470(E, P, dir, dist, lat, flags) on the actor's current link `link`
/// (ai-movement.md 3.3, decoded in full 2026-12-06 [Observed]):
/// 1. 0x5473e0 orients the link along `dir` in XZ: (a, b) = (node +0x10, node +0x11) when
///    (b - a) . dir >= 0, else swapped; u = (b - a)_xz x (1 / stored length).
/// 2. t = (p - a) . u + dist (x length with flags & 2).
/// 3. t > len or t < 0: at the end node (a when t < 0, else b), every other link in its list is oriented
///    along `dir` the same way; it qualifies when its direction word for that orientation (`+0` unswapped,
///    `+4` swapped) has bits 0xc0000000 clear, and the best is the largest u' . dir (first wins ties).
///    A step re-bases t (t - len, or t + len' when t < 0) and continues on the chosen link, oriented.
///    Quirk: with no qualifying neighbour the x87 stack keeps u' of the last neighbour examined (flagged ones
///    included), so the point is a + u'_last s with the current link's a, b and length.
/// 4. f = clamp(t / len, 0, 1), s = f len, w = (1 - f) r_a + f r_b, lat x w with flags & 1, clamped to
///    [-w, w]; out = a + u s + n lat with n = (u.z, 0, -u.x) in the native frame (not normalised: u is the
///    XZ difference over the stored length), y = lerp(a.y, b.y, f).
/// The lab mirrors z (actors.rs loads the network as (x, y, -z)), so n is (-u.z, 0, u.x) here.
pub fn jink_point(net: &Network, link: u16, p: Vec3, dir: Vec3, dist: f32, lat: f32, flags: u32) -> Vec3 {
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    let d = flat(dir);
    // 0x5473e0: (a, b, swapped).
    let orient = |li: usize| {
        let l = net.links[li];
        let (a, b) = (usize::from(l.a), usize::from(l.b));
        if flat(node_pos(net, b) - node_pos(net, a)).dot(d) >= 0.0 { (a, b, false) } else { (b, a, true) }
    };
    let unit = |li: usize, a: usize, b: usize| flat(node_pos(net, b) - node_pos(net, a)) * (1.0 / net.links[li].length);
    let li = usize::from(link);
    let (mut a, mut b, _) = orient(li);
    let mut len = net.links[li].length;
    let mut u = unit(li, a, b);
    let mut t = flat(p - node_pos(net, a)).dot(u) + if flags & 2 != 0 { dist * len } else { dist };
    if t > len || t < 0.0 {
        let at = if t < 0.0 { a } else { b };
        let mut best: Option<(f32, usize)> = None;
        for &cand in &net.nodes[at].links {
            let c = usize::from(cand);
            if c == li {
                continue;
            }
            let (ca, cb, swapped) = orient(c);
            u = unit(c, ca, cb);
            if (net.links[c].dir[usize::from(swapped)] as u32) & 0xc000_0000 != 0 {
                continue;
            }
            let score = u.dot(d);
            if best.is_none_or(|(s, _)| score > s) {
                best = Some((score, c));
            }
        }
        if let Some((_, c)) = best {
            t = if t >= 0.0 { t - len } else { t + net.links[c].length };
            (a, b, _) = orient(c);
            len = net.links[c].length;
            u = unit(c, a, b);
        }
    }
    let (pa, pb) = (node_pos(net, a), node_pos(net, b));
    let f = (t / len).clamp(0.0, 1.0);
    let s = f * len;
    let w = (1.0 - f) * net.nodes[a].radius + f * net.nodes[b].radius;
    let lat = if flags & 1 != 0 { lat * w } else { lat };
    let v = if lat <= -w { -w } else { lat };
    let lat = if v >= w { w } else if lat > -w { lat } else { -w };
    let n = Vec3::new(-u.z, 0.0, u.x);
    Vec3::new(s * u.x + n.x * lat + pa.x, f * pb.y + (1.0 - f) * pa.y, pa.z + s * u.z + n.z * lat)
}

// ------------------------------------------------------------------------------------------------
// AI-4: the mode-1 path follower 0x545410 in the network's own (native) frame (ai-navigation.md 3.4, 3.6,
// REA decompiles of 0x545410 / 0x5440e0 / 0x543e00 / 0x543b30 / 0x541e30 and the Capstone listing of
// 0x541860, 2026-12-19). Points and node positions here are native-handed (yaw word = atan2(dx, dz)
// in 16-bit units); a mirrored host converts at the boundary. No zones (none shipped): the zone index
// `E+0x134` is 0xff, so every zone-gated branch and 0x541d90 are skipped.

/// 0x612230 with the sine table 0x2c2b220: rotate (x, z) about Y by the 16-bit angle `a`.
fn rot(x: f32, z: f32, a: i32) -> (f32, f32) {
    let t = crate::firing::sine_table();
    let s = t[((a >> 1) & 0x7fff) as usize];
    let c = t[((a.wrapping_add(0x4000) >> 1) & 0x7fff) as usize];
    (c * x + s * z, c * z - s * x)
}

fn cos16(a: i32) -> f32 {
    crate::firing::sine_table()[((a.wrapping_add(0x4000) >> 1) & 0x7fff) as usize]
}

/// 0x61e000 / 0x61e020: a 16-bit angle wrapped to [-0x8000, 0x7fff].
fn wrap16(v: i32) -> i32 {
    let u = v & 0xffff;
    if u > 0x7fff { u - 0x10000 } else { u }
}

fn asin16(x: f32) -> i32 {
    i32::from(crate::rotation::asin_units(x))
}

fn yaw16(net: &Network, link: u16) -> i32 {
    i32::from(net.links[usize::from(link)].yaw as i16)
}

/// Half-width of a node for an actor of radius `own` (0x6c0b78 = 0.05).
fn half_width(r: f32, own: f32) -> f32 {
    if own + 0.05 < r { r - own } else { r }
}

/// How the corridor test treats the node y bands (`+0x18..+0x20`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bands {
    /// The native test: the point's y must lie in the (interpolated) band.
    Native,
    /// LAB: no band test (a flat lab floor that is not at the level's height). Counted by the host.
    Ignore,
}

/// Point-in-corridor test 0x541860 (ai-navigation.md 3.6) without zones, block or visit stamp:
/// `Some((t, lateral))` when `p` is inside link `link`'s corridor (the exact convex hull of the two end
/// discs, rotated into the link frame by the stored yaw word, the tangent angle from asin), with t =
/// along / length from node a and the signed lateral offset.
pub fn corridor(net: &Network, link: u16, p: Vec3, own: f32, bands: Bands) -> Option<(f32, f32)> {
    let l = net.links[usize::from(link)];
    let (na, nb) = (&net.nodes[usize::from(l.a)], &net.nodes[usize::from(l.b)]);
    let (wa, wb) = (half_width(na.radius, own), half_width(nb.radius, own));
    let (x, z) = rot(p.x - na.position[0], p.z - na.position[2], -yaw16(net, link));
    let len = l.length;
    let band = |lo: f32, hi: f32| bands == Bands::Ignore || (lo <= p.y && p.y <= hi);
    let d2 = |n: &tf_formats::ai2::Node| {
        let (dx, dz) = (p.x - n.position[0], p.z - n.position[2]);
        dx * dx + dz * dz
    };
    let inside = if len < (wb - wa).abs() {
        // One disc contains the other: the larger alone.
        let (w, n) = if wb > wa { (wb, nb) } else { (wa, na) };
        band(n.y_min, n.y_max) && d2(n) <= w * w
    } else {
        let ax = x.abs();
        if !(ax <= wa || ax <= wb) || z < -wa || len + wb < z {
            return None;
        }
        let th = asin16((wb - wa) / len);
        let (x2, z2) = rot(ax, z, -th);
        if z2 < 0.0 {
            band(na.y_min, na.y_max) && d2(na) <= wa * wa
        } else if !(cos16(th) * len >= z2) {
            band(nb.y_min, nb.y_max) && d2(nb) <= wb * wb
        } else {
            let (lo, hi) = if !(z >= wa) {
                (na.y_min, na.y_max)
            } else if !(len - wb >= z) {
                (nb.y_min, nb.y_max)
            } else {
                let f = (z - wa) / (len - (wb + wa));
                let g = 1.0 - f;
                (g * na.y_min + f * nb.y_min, g * na.y_max + f * nb.y_max)
            };
            band(lo, hi) && x2 < wa
        }
    };
    inside.then_some((z / len, x))
}

/// A link's direction word for travel side `side` passes the actor's allowed flags (0x54a9f0 head):
/// zero, or allowed and free of 0x98000000. `side` None tests both words or'ed (the round-robin scan).
fn usable(net: &Network, link: u16, side: Option<u8>, allowed: u32) -> bool {
    let d = net.links[usize::from(link)].dir;
    let w = match side {
        Some(s) => d[usize::from(s)] as u32,
        None => d[0] as u32 | d[1] as u32,
    };
    w == 0 || (allowed & w != 0 && w & 0x9800_0000 == 0)
}

/// Per-actor follower state (the nav block `E = A+0xbd0` fields the follower uses).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavState {
    /// Current link `+0x154`, travel side `+0x158` (the index of the node the actor came from: side 0
    /// heads from a to b), t `+0x160` and lateral `+0x164` from node a.
    pub link: Option<u16>,
    pub side: u8,
    pub t: f32,
    pub lateral: f32,
    /// `+0x15e` bit 0 (inside the current link this tick) and bit 2 (link settled this tick).
    pub on_link: bool,
    pub settled: bool,
    /// Round-robin node cursor `+0x15c`.
    pub cursor: usize,
    /// Route target node `+0x174`.
    pub target: Option<u8>,
    /// Gate cache `+0x188/+0x18c`, gate points `+0x190` / `+0x19c` and their valid bits (`+0x1dc` 0x20 / 0x40).
    pub gate_pair: Option<(u16, u16)>,
    pub gates: [Option<Vec3>; 2],
    /// `+0x1dc` bits of this tick (0x400000 PathBlocked, 0x200000 not allowed, 0x80000 steering at a node or
    /// gate) and the direction word that blocked (`+0x1ec`).
    pub flags: u32,
    pub blocked_word: u32,
    /// Allowed direction flags `+0x1e8` (creatures: 0x4000000) and `+0x1e0` bit 0 (following a flagged link).
    pub allowed: u32,
    pub flagged: bool,
    /// The network of the block `+0x150` (an index into a [`NetSet`]; the single-network functions ignore it),
    /// the multi-network round-robin cursor `+0x159` (0xff: start at the own network), the nearest-goal-node
    /// cursor `+0x13a` and best node `+0x13b` (0x544fa0), and the option bits `+0x1e0` (bit 1: relocate across
    /// networks; bit 2: portal goals and the network hop; 0x4703e0 sets 6 on every actor).
    pub net: Option<usize>,
    pub net_cursor: u8,
    pub near_cursor: u8,
    pub near_best: u8,
    pub options: u32,
    /// The network of the cached gate pair (the game caches link pointers, so a pair from another network
    /// misses).
    pub gate_net: Option<usize>,
}

impl Default for NavState {
    fn default() -> Self {
        Self { link: None, side: 0, t: 0.0, lateral: 0.0, on_link: false, settled: false, cursor: 0, target: None, gate_pair: None, gates: [None; 2], flags: 0, blocked_word: 0, allowed: 0x400_0000, flagged: false, net: None, net_cursor: 0, near_cursor: 0, near_best: 0, options: 0, gate_net: None }
    }
}

pub const PATH_BLOCKED: u32 = 0x40_0000;
pub const NOT_ALLOWED: u32 = 0x20_0000;
pub const STEER_POINT: u32 = 0x8_0000;

/// 0x541e30: make `link` (travel side `side`) current when its direction word allows it; t and the lateral
/// offset are re-measured from node a when the link or side changes; an on-link actor settles.
pub fn set_link(net: &Network, st: &mut NavState, p: Vec3, link: u16, side: u8) {
    let changed = st.link != Some(link) || st.side != side;
    if !(changed || (st.on_link && !st.settled)) {
        return;
    }
    let w = net.links[usize::from(link)].dir[usize::from(side)] as u32;
    if w != 0 && (w & 0x9800_0000 != 0 || st.allowed & w == 0) {
        return;
    }
    if changed {
        st.side = side;
        st.link = Some(link);
        let a = net.links[usize::from(link)].a;
        let (x, z) = rot(p.x - net.nodes[usize::from(a)].position[0], p.z - net.nodes[usize::from(a)].position[2], -yaw16(net, link));
        st.settled = false;
        st.lateral = x;
        st.t = z / net.links[usize::from(link)].length;
    }
    if st.on_link && !st.settled {
        st.settled = true;
    }
}

/// Result of the relocation containment test 0x54a9f0 on one link.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Contain {
    /// Inside the corridor: (t, lateral).
    Inside(f32, f32),
    /// Outside, but nearer than the best so far (the link still becomes current, off the link): (t, lateral).
    Nearer(f32, f32),
    No,
}

/// 0x54a9f0 without zones, block or snapped position (ai-navigation.md 3.1): the tangent-hull test of 0x541860
/// without its early rejects, and for a point outside a score (how far outside: the disc or band distance, or
/// the height outside the node band when that is larger) that makes the link current when it beats `best`.
/// Distances are XZ (0x61cad0); a disc contains its rim (d <= w), the band strictly (x'' < wa).
fn contain(net: &Network, link: u16, p: Vec3, own: f32, best: &mut f32, bands: Bands) -> Contain {
    let ignore = bands == Bands::Ignore;
    let l = net.links[usize::from(link)];
    let (na, nb) = (&net.nodes[usize::from(l.a)], &net.nodes[usize::from(l.b)]);
    let m = f32::from_bits(0x3d4c_cccd) + own;
    let w = |r: f32| if r <= m { r } else { r - own };
    let (wa, wb) = (w(na.radius), w(nb.radius));
    let (x, z) = rot(p.x - na.position[0], p.z - na.position[2], -yaw16(net, link));
    let len = l.length;
    let hit = (z / len, x);
    let mut nearer = |score: f32| {
        if score < *best {
            *best = score;
            Contain::Nearer(hit.0, hit.1)
        } else {
            Contain::No
        }
    };
    // One end disc: inside, or the score max(d - w, |dy|) when above or below its band, else d - w.
    let mut disc = |n: &tf_formats::ai2::Node, w: f32| {
        let dy = (n.position[1] - p.y).abs();
        let (dx, dz) = (p.x - n.position[0], p.z - n.position[2]);
        let d = (dx * dx + dz * dz).sqrt();
        if !ignore && (p.y < n.y_min || n.y_max < p.y) {
            let s = d - w;
            nearer(if s < dy { dy } else { s })
        } else if d <= w {
            Contain::Inside(hit.0, hit.1)
        } else {
            nearer(d - w)
        }
    };
    if !((wb - wa).abs() <= len) {
        return if wa < wb { disc(nb, wb) } else { disc(na, wa) };
    }
    let th = asin16((wb - wa) / len);
    let (x2, z2) = rot(x.abs(), z, -th);
    let c = cos16(th) * len;
    if z2 < 0.0 {
        return disc(na, wa);
    }
    if c < z2 {
        return disc(nb, wb);
    }
    let (ay, by) = (na.position[1], nb.position[1]);
    let (yb, lo, hi) = if wa <= z {
        if z <= len - wb {
            let num = z - wa;
            let den = len - (wb + wa);
            let f = if num == 0.0 || den == 0.0 { 0.0 } else { num / den };
            let g = 1.0 - f;
            (f * by + g * ay, f * nb.y_min + g * na.y_min, f * nb.y_max + g * na.y_max)
        } else {
            (by, nb.y_min, nb.y_max)
        }
    } else {
        let (mut lo, mut hi) = (na.y_min, na.y_max);
        if len - wb < z {
            if nb.y_min < lo {
                lo = nb.y_min;
            }
            if hi < nb.y_max {
                hi = nb.y_max;
            }
        }
        (ay, lo, hi)
    };
    let dy = (yb - p.y).abs();
    let score = if ignore || dy <= 0.0 || (lo <= p.y && p.y <= hi) {
        if x2 < wa {
            return Contain::Inside(hit.0, hit.1);
        }
        x2 - wa
    } else {
        let s = x2 - wa;
        if s < dy { dy } else { s }
    };
    nearer(score)
}

/// Per-tick relocation 0x54b730 with containment 0x54a9f0 (ai-navigation.md 3.1): clear the on-link bits,
/// start a stamp sweep (each link tested at most once), test the current link on its side, then every other
/// link of the node the actor came from (node[side]) and of the node ahead (node[1 - side]) with the side
/// leaving that node, then `budget` nodes round robin from the cursor (side 0, both words gating; a hit keeps
/// the cursor). A containing link becomes current (0x541e30) with the actor on it; a link the actor is outside
/// of becomes current, off the link, whenever its score beats the best so far (the nearest link). Bit-exact
/// against the game (tf-tool nav-tick-replay). [INFERRED: the neighbour-scan gate at 0x54b80f (Rec+0x4c sign,
/// E+0x17c, E+0x131, the caller's flag) is taken as open, as the per-tick call leaves it.]
pub fn relocate_native(net: &Network, st: &mut NavState, p: Vec3, own: f32, budget: usize, bands: Bands) -> bool {
    // +0x15e &= 0xfff4 (bit 1 = the old bit 0): the settled bit 2 survives until the link changes.
    st.on_link = false;
    let mut best = f32::MAX;
    let mut tested = vec![false; net.links.len()];
    match neighbours(net, st, &mut tested, &mut best, p, own, bands, true) {
        Some(found) => found,
        None => round_robin(net, st, &mut tested, &mut best, p, own, budget, bands),
    }
}

/// One link of 0x54b730 through 0x54a9f0: skipped when already stamped this sweep or its direction word (`side`,
/// None = both or'ed) is not allowed; inside -> current and on it (true); nearer than `best` -> current, off it.
#[allow(clippy::too_many_arguments)]
fn try_link(net: &Network, st: &mut NavState, tested: &mut [bool], best: &mut f32, link: u16, side: Option<u8>, p: Vec3, own: f32, bands: Bands) -> bool {
    let k = usize::from(link);
    if tested[k] {
        return false;
    }
    tested[k] = true;
    if !usable(net, link, side, st.allowed) {
        return false;
    }
    let (inside, t, lateral) = match contain(net, link, p, own, best, bands) {
        Contain::Inside(t, l) => (true, t, l),
        Contain::Nearer(t, l) => (false, t, l),
        Contain::No => return false,
    };
    if inside {
        st.on_link = true;
    }
    set_link(net, st, p, link, side.unwrap_or(0));
    st.t = t;
    st.lateral = lateral;
    inside
}

/// 0x54b730 phase 1: the current link on its side, then (when `scan`, the gate at 0x54b80f) the other links of
/// node[side] and of the node ahead. Some(found) ends the relocation; None goes on to the round robin.
#[allow(clippy::too_many_arguments)]
fn neighbours(net: &Network, st: &mut NavState, tested: &mut [bool], best: &mut f32, p: Vec3, own: f32, bands: Bands, scan: bool) -> Option<bool> {
    let c = st.link?;
    if try_link(net, st, tested, best, c, Some(st.side), p, own, bands) {
        return Some(true);
    }
    if !scan {
        return Some(false);
    }
    let l = net.links[usize::from(c)];
    let ends = [l.a, l.b];
    for end in [ends[usize::from(st.side)], ends[usize::from(st.side == 0)]] {
        for &li in &net.nodes[usize::from(end)].links {
            if li != c && try_link(net, st, tested, best, li, Some(u8::from(net.links[usize::from(li)].a != end)), p, own, bands) {
                return Some(true);
            }
        }
    }
    None
}

/// 0x54b730 single-network round robin: `budget` nodes from the cursor, side 0 with both words gating; a hit
/// keeps the cursor.
#[allow(clippy::too_many_arguments)]
fn round_robin(net: &Network, st: &mut NavState, tested: &mut [bool], best: &mut f32, p: Vec3, own: f32, budget: usize, bands: Bands) -> bool {
    let n = net.nodes.len();
    for _ in 0..budget.min(n) {
        let i = st.cursor % n;
        for &li in &net.nodes[i].links {
            if try_link(net, st, tested, best, li, None, p, own, bands) {
                return true;
            }
        }
        st.cursor = (i + 1) % n;
    }
    false
}

/// 0x543b30 without zones: the next link from the exit node of the current link (node[1 - side]) toward the
/// route target, with the side leaving the exit node.
fn next_link(net: &Network, st: &NavState) -> Option<(u16, u8)> {
    let (link, target) = (st.link?, st.target?);
    let exit = [net.links[usize::from(link)].a, net.links[usize::from(link)].b][usize::from(st.side == 0)];
    let hop = net.hop(usize::from(exit), usize::from(target));
    let li = *net.nodes[usize::from(exit)].links.get(usize::from(hop))?;
    Some((li, u8::from(net.links[usize::from(li)].a != exit)))
}

/// 0x61cb30 (closest points of two lines p1 + s d1, p2 + u d2) in its x87 operation order; the game runs the FPU
/// at 24-bit precision (control word 0x7f), so every step rounds like f32: n = d1 x d2, k = 1 / |n|^2 with the sum
/// (nz nz + ny ny) + nx nx, s = ((A wx - B wy) + D wz) k with A, B, D the minors of (d2, n), u likewise with d1.
/// None when |n| is zero.
fn line_params(p1: Vec3, d1: Vec3, p2: Vec3, d2: Vec3) -> Option<(f32, f32)> {
    let nx = d2.z * d1.y - d2.y * d1.z;
    let ny = d2.x * d1.z - d1.x * d2.z;
    let nz = d1.x * d2.y - d2.x * d1.y;
    let sum = (nz * nz + ny * ny) + nx * nx;
    let len = if sum < 0.0 { 0.0 } else { sum.sqrt() };
    if len == 0.0 {
        return None;
    }
    let inv = 1.0 / len;
    let k = inv * inv;
    let (wx, wy, wz) = (p2.x - p1.x, p2.y - p1.y, p2.z - p1.z);
    let solve = |d: Vec3| {
        let a = nz * d.y - ny * d.z;
        let b = nz * d.x - nx * d.z;
        let dd = ny * d.x - nx * d.y;
        ((a * wx - b * wy) + dd * wz) * k
    };
    Some((solve(d2), solve(d1)))
}

/// 0x543e00: the inner corner of a turn at the shared node `s` between `link1` (far node `o1`, heading
/// `ang1` toward `s`) and `link2` (far node `o2`, heading `ang2` toward `s`): link1's corridor edge on the
/// +lateral side meets link2's edge on the -lateral side, both with node radii less own + 0.05.
pub fn gate_corner(net: &Network, own: f32, link1: u16, link2: u16, o1: u8, s: u8, o2: u8, ang1: i32, ang2: i32) -> Option<Vec3> {
    let m = 0.05 + own;
    let r = |i: u8| (net.nodes[usize::from(i)].radius - m).max(0.0);
    let pos = |i: u8| node_pos(net, usize::from(i));
    let (w1, ws, w2) = (r(o1), r(s), r(o2));
    let (len1, len2) = (net.links[usize::from(link1)].length, net.links[usize::from(link2)].length);
    let a1 = wrap16(ang1 + asin16((ws - w1) / len1));
    let at = |x: f32, z: f32, a: i32, base: Vec3| {
        let (rx, rz) = rot(x, z, a);
        Vec3::new(rx + base.x, base.y, rz + base.z)
    };
    let (p1, q1) = (at(w1, 0.0, a1, pos(o1)), at(w1, len1, a1, pos(o1)));
    let a2 = wrap16(ang2 - asin16((ws - w2) / len2));
    let (p2, q2) = (at(-w2, 0.0, a2, pos(o2)), at(-w2, len2, a2, pos(o2)));
    let d1 = q1 - p1;
    let (sp, up) = line_params(p1, d1, p2, q2 - p2)?;
    if !(0.0 <= sp && sp <= 1.0 && 0.0 <= up && up <= 1.0) {
        return None;
    }
    let y = sp * pos(s).y + (1.0 - sp) * pos(o1).y;
    let d = d1 * sp;
    Some(Vec3::new(p1.x + d.x, y + d.y, p1.z + d.z))
}

/// 0x5440e0: the two turn gates between the current link and the next one (cached per pair). The early
/// "next link's far node is inside the current corridor" exit tests with the visit stamp (arg 11 = 1) and
/// the per-tick relocation has already stamped the current link this tick (0x54e5f0 runs before the
/// dispatch 0x54c180 [Observed order]), so it never fires; it is not modelled [INFERRED from the order].
fn gates(net: &Network, st: &mut NavState, own: f32, cur: u16, next: u16) -> bool {
    if st.gate_pair == Some((cur, next)) {
        return st.gates.iter().any(Option::is_some);
    }
    st.gate_pair = Some((cur, next));
    st.gates = [None; 2];
    let (lc, ln) = (net.links[usize::from(cur)], net.links[usize::from(next)]);
    let flip = |y: i32| wrap16(y + 0x8000);
    // (shared, cur's far node, next's far node, cur heading into shared, next heading into shared)
    let (s, o1, o2, ac, an) = if lc.a == ln.a {
        (lc.a, lc.b, ln.b, flip(yaw16(net, cur)), flip(yaw16(net, next)))
    } else if lc.a == ln.b {
        (lc.a, lc.b, ln.a, flip(yaw16(net, cur)), yaw16(net, next))
    } else if lc.b == ln.a {
        (lc.b, lc.a, ln.b, yaw16(net, cur), flip(yaw16(net, next)))
    } else if lc.b == ln.b {
        (lc.b, lc.a, ln.a, yaw16(net, cur), yaw16(net, next))
    } else {
        return false;
    };
    st.gates[0] = gate_corner(net, own, cur, next, o1, s, o2, ac, an);
    st.gates[1] = gate_corner(net, own, next, cur, o2, s, o1, an, ac);
    st.gates.iter().any(Option::is_some)
}

/// The goal block of a mode-1 request (`E+0x1ac..`): position, stop radius r1, ring r2, and where the goal
/// lies on the network (link and t along it from node a), as the locate 0x541fb0 left it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavGoal {
    pub pos: Vec3,
    /// The goal block's network `+0x1c0` (multi-network follower only).
    pub net: Option<usize>,
    pub r1: f32,
    pub r2: f32,
    pub link: Option<u16>,
    pub t: f32,
}

/// Mode-1 follower 0x545410 -> (steer point, stop radius). `actor` is the actor's position, `own` its
/// radius (A+0x10). Not modelled: the goal re-pick option (`E+0x1e0` bit 2, 0x545250), the nearest-node goal
/// fallback for a goal without a link (0x5453b0 -> 0x544fa0 / 0x545180: here the actor stands), the hook
/// [0x778e24] (no writer) and the dynamic-node refresh 0x541570 (node object flag +0x2a). The ring short cut
/// at the top takes A+0x66 as -1 [INFERRED].
pub fn follow(net: &Network, st: &mut NavState, goal: &NavGoal, actor: Vec3, own: f32, bands: Bands) -> (Vec3, f32) {
    // The locomotion tick clears these before the dispatch (0x54e866 / 0x54e921: +0x1dc 0xfff7fbf7 and
    // 0x3f0fffff, +0x1ec = 0, +0x1e0 bit 0).
    st.flags = 0;
    st.blocked_word = 0;
    st.flagged = false;
    // The dispatch 0x54c180 calls no mode without a current link: modes 1, 6 and 7 head straight for the goal.
    if st.link.is_none() {
        return (goal.pos, goal.r1);
    }
    let (Some(goal_link), Some(_)) = (goal.link, st.link) else { return (actor, 0.0) };
    let (diff, d2) = goal_diff(goal, actor);
    // Already inside the ring (vertical slack 0.5, 0x6c0b7c / 0x6c0b80): stand.
    if in_ring(goal, diff, d2) {
        return (actor, 0.0);
    }
    match leg(net, st, goal, goal_link, actor, own, bands, diff, d2) {
        Leg::Steer(p, stop) => (p, stop),
        Leg::InsideRing => (actor, 0.0),
    }
}

/// Goal minus actor and its squared length in the game's order (0x6127f0).
fn goal_diff(goal: &NavGoal, actor: Vec3) -> (Vec3, f32) {
    let diff = goal.pos - actor;
    (diff, (diff.x * diff.x + diff.y * diff.y) + diff.z * diff.z)
}

/// The ring short cut test at the top of 0x545410: a ring, the goal within 0.5 in height, and inside it.
fn in_ring(goal: &NavGoal, diff: Vec3, d2: f32) -> bool {
    goal.r2 != 0.0 && diff.y < 0.5 && -0.5 < diff.y && d2 < goal.r2 * goal.r2
}

/// The final-leg ring point (0x545fa3): r2 short of the goal along the old actor-to-goal line, at the goal's
/// height; stop r1 when r2 <= r1.
fn ring(goal: &NavGoal, diff: Vec3, d2: f32) -> (Vec3, f32) {
    let k = goal.r2 / d2.max(0.0).sqrt();
    let s = Vec3::new(goal.pos.x - diff.x * k, goal.pos.y, goal.pos.z - diff.z * k);
    (s, if goal.r2 <= goal.r1 { goal.r1 } else { 0.0 })
}

enum Leg {
    Steer(Vec3, f32),
    /// On the goal link, on it, with a ring, and inside the ring: the caller decides (0x545ee2).
    InsideRing,
}

/// 0x545680 onward: the route from the current link to the goal link (both on `net`).
#[allow(clippy::too_many_arguments)]
fn leg(net: &Network, st: &mut NavState, goal: &NavGoal, goal_link: u16, actor: Vec3, own: f32, bands: Bands, diff: Vec3, d2: f32) -> Leg {
    let steer = |p: Vec3, s: f32| Leg::Steer(p, s);
    if st.link != Some(goal_link) {
        if corridor(net, goal_link, actor, own, bands).is_some() {
            let cur = net.links[usize::from(st.link.unwrap())];
            let ga = net.links[usize::from(goal_link)].a;
            set_link(net, st, actor, goal_link, u8::from(!(ga == cur.a || ga == cur.b)));
        }
        if st.link != Some(goal_link) {
            choose_end(net, st, goal, goal_link, actor);
            walk(net, st, goal_link, actor, own, bands);
        }
    }
    let cur = st.link.unwrap();
    let lc = net.links[usize::from(cur)];
    let w = lc.dir[usize::from(st.side)] as u32;
    if w & 0xd800_0000 != 0 {
        st.flags |= PATH_BLOCKED;
        st.blocked_word = w;
        return steer(node_pos(net, usize::from([lc.a, lc.b][usize::from(st.side)])), 0.0);
    }
    if cur == goal_link {
        // Final leg (ai-movement 2.2): ring r2 around the goal, stop r1 when r2 <= r1.
        if !st.on_link || goal.r2 == 0.0 {
            return steer(goal.pos, goal.r1);
        }
        if d2 < goal.r2 * goal.r2 {
            return Leg::InsideRing;
        }
        let (s, stop) = ring(goal, diff, d2);
        return steer(s, stop);
    }
    // The next link: the goal link when it shares a node with the current one, else the route's.
    let gl = net.links[usize::from(goal_link)];
    let adjacent = if lc.a == gl.a {
        Some(0)
    } else if lc.a == gl.b {
        Some(1)
    } else if lc.b == gl.a {
        Some(0)
    } else if lc.b == gl.b {
        Some(1)
    } else {
        None
    };
    let next = match adjacent {
        Some(u) => Some((goal_link, u)),
        None => next_link(net, st),
    };
    let exit_node = |st: &mut NavState| {
        st.flags |= PATH_BLOCKED;
        let e = node_pos(net, usize::from([lc.a, lc.b][usize::from(st.side == 0)]));
        if (e - actor).length_squared() < 1.0 { actor } else { e }
    };
    let Some((nl, u)) = next else { return steer(exit_node(st), 0.0) };
    let ln = net.links[usize::from(nl)];
    let w = ln.dir[usize::from(u)] as u32;
    if w & 0xdfff_ffff != 0 {
        if w & 0xd800_0000 != 0 {
            st.flags |= PATH_BLOCKED;
            st.blocked_word = w;
            return steer(actor, 0.0);
        }
        if st.allowed & w == 0 {
            st.flags |= PATH_BLOCKED | NOT_ALLOWED;
            st.blocked_word = w;
            return steer(exit_node(st), 0.0);
        }
        st.flagged = true;
    }
    let junction = node_pos(net, usize::from([ln.a, ln.b][usize::from(u)]));
    let p = if nl == goal_link { goal.pos } else { junction };
    if nl != goal_link {
        st.flags |= STEER_POINT;
    }
    // String-pull: the junction (or the goal) is in sight when it lies inside the current corridor.
    if corridor(net, cur, p, own, bands).is_some() {
        return steer(p, 0.0);
    }
    if !gates(net, st, own, cur, nl) {
        return steer(junction, 0.0);
    }
    let ang = |v: Vec3| crate::firing::angle_units(v.x - actor.x, v.z - actor.z);
    if let Some(g2) = st.gates[1] {
        if wrap16(ang(p) - ang(g2)) < 0 {
            st.flags |= STEER_POINT;
            return steer(g2, 0.0);
        }
    }
    if let Some(g1) = st.gates[0] {
        if wrap16(ang(p) - ang(g1)) > 0 {
            st.flags |= STEER_POINT;
            return steer(g1, 0.0);
        }
    }
    steer(p, 0.0)
}

/// 0x545410 step 3: the cheapest of the four (exit end x goal end) combinations; a one-way word
/// (0x40000000) for the travel side forbids that exit. Ties keep the first (`<`).
fn choose_end(net: &Network, st: &mut NavState, goal: &NavGoal, goal_link: u16, actor: Vec3) {
    let cur = st.link.unwrap();
    let lc = net.links[usize::from(cur)];
    let gl = net.links[usize::from(goal_link)];
    let t = st.t.clamp(0.0, 1.0);
    // Both terms use the links' stored costs (+0x18), not their lengths.
    let to_end = [(t * lc.cost).abs(), ((1.0 - t) * lc.cost).abs()];
    let to_goal = [(goal.t * gl.cost).abs(), ((1.0 - goal.t) * gl.cost).abs()];
    let ends = [lc.a, lc.b];
    let s = st.side;
    let (mut best, mut side, mut target) = (f32::MAX, s, gl.a);
    // (exit index, side kept / flipped)
    for (gate_side, exit, new_side) in [(s, usize::from(s == 0), s), (u8::from(s == 0), usize::from(s), u8::from(s == 0))] {
        if lc.dir[usize::from(gate_side)] as u32 & 0x4000_0000 != 0 {
            continue;
        }
        for (gi, gnode) in [(0usize, gl.a), (1, gl.b)] {
            let c = if to_goal[gi] == f32::MAX || to_end[exit] == f32::MAX {
                f32::MAX
            } else {
                let rc = route_cost(net, usize::from(ends[exit]), usize::from(gnode), 0);
                if rc == f32::MAX { f32::MAX } else { (to_goal[gi] + to_end[exit]) + rc }
            };
            if c < best {
                best = c;
                side = new_side;
                target = gnode;
            }
        }
    }
    st.target = Some(target);
    set_link(net, st, actor, cur, side);
}

/// 0x545410 step 4: advance the current link along the route while the actor is already inside the next
/// links (0x541860 at the actor), or onto the goal link when the route ends.
fn walk(net: &Network, st: &mut NavState, goal_link: u16, actor: Vec3, own: f32, bands: Bands) {
    let Some(mut next) = next_link(net, st) else {
        let d = net.links[usize::from(goal_link)].dir;
        let w = d[0] as u32 | d[1] as u32;
        let rest = w & 0xdfff_ffff;
        if w & 0xd800_0000 == 0 && (rest == 0 || st.allowed & rest != 0) && corridor(net, goal_link, actor, own, bands).is_some() {
            set_link(net, st, actor, goal_link, 0);
        }
        return;
    };
    let mut prev = None;
    let mut local = st.link.unwrap();
    loop {
        let (l, u) = next;
        if Some(l) == prev || corridor(net, l, actor, own, bands).is_none() || local == goal_link {
            return;
        }
        local = l;
        set_link(net, st, actor, l, u);
        if st.link != Some(l) || st.side != u {
            return;
        }
        prev = Some(l);
        match next_link(net, st) {
            Some(n) => next = n,
            None => return,
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Several networks (ai-navigation.md 3.8): the level's network set, relocation across networks, the activation
// locate, goal nodes on another network and the network hop through a portal group.

/// A level's path networks as the game holds them (ctx+0x10): the networks in file order (each network's index
/// byte +0x15 is its position), the portal groups (network indices), the bounding box per network (0x53f260)
/// and the byte read one slot past each portal table by 0x544fa0.
#[derive(Debug, Clone)]
pub struct NetSet {
    pub nets: Vec<Network>,
    pub groups: Vec<Vec<u8>>,
    pub aabb: Vec<(Vec3, Vec3)>,
    pub past_portal: Vec<u8>,
}

impl NetSet {
    /// The past-table byte follows the loader's layout (0x53f430: 16-byte aligned bump allocation in file order,
    /// each network's record with its name first, the group array after the last network): zero padding when
    /// the portal count is not a multiple of 4, else the next network's first name byte, or the member count of
    /// group 0 after the last network [Observed layout; INFERRED that nothing else is allocated between].
    pub fn new(nets: Vec<Network>, groups: Vec<Vec<u8>>) -> Self {
        let aabb = nets.iter().map(net_aabb).collect();
        let past_portal = (0..nets.len())
            .map(|k| {
                if nets[k].extra.len() % 4 != 0 {
                    0
                } else if let Some(next) = nets.get(k + 1) {
                    next.name.as_bytes().first().copied().unwrap_or(0)
                } else {
                    groups.first().map_or(0, |g| g.len() as u8)
                }
            })
            .collect();
        Self { nets, groups, aabb, past_portal }
    }

    /// 0x53f3c0: inside the network's box (bounds included; NaN passes).
    pub fn in_box(&self, net: usize, p: Vec3) -> bool {
        let (lo, hi) = self.aabb[net];
        !(p.x < lo.x || p.y < lo.y || p.z < lo.z || p.x > hi.x || p.y > hi.y || p.z > hi.z)
    }
}

/// 0x53f260: min (x - r, y_min, z - r) and max (r + x, y_max, r + z) over the nodes (strict compares), each side
/// pushed out by a tenth of the extent.
fn net_aabb(net: &Network) -> (Vec3, Vec3) {
    let (mut lo, mut hi) = ([f32::MAX; 3], [-f32::MAX; 3]);
    for n in &net.nodes {
        let [x, _, z] = n.position;
        let r = n.radius;
        for (k, v) in [x - r, n.y_min, z - r].into_iter().enumerate() {
            if v < lo[k] {
                lo[k] = v;
            }
        }
        for (k, v) in [r + x, n.y_max, r + z].into_iter().enumerate() {
            if v > hi[k] {
                hi[k] = v;
            }
        }
    }
    let ext = [(hi[0] - lo[0]) * 0.1, (hi[1] - lo[1]) * 0.1, (hi[2] - lo[2]) * 0.1];
    (Vec3::new(lo[0] - ext[0], lo[1] - ext[1], lo[2] - ext[2]), Vec3::new(hi[0] + ext[0], hi[1] + ext[1], hi[2] + ext[2]))
}

/// 0x6127f0: squared 3-D distance, (dx dx + dy dy) + dz dz.
fn d2_3(a: Vec3, b: Vec3) -> f32 {
    let d = a - b;
    (d.x * d.x + d.y * d.y) + d.z * d.z
}

/// 0x61d300: squared distance from `p` to the segment a-b in the game's order: the unit direction from
/// 1 / sqrt((dz dz + dy dy) + dx dx), the projection ((pz - az) uz + (py - ay) uy) + (px - ax) ux, clamped to
/// the ends (at or before a: a; at or past the length: b).
pub fn seg_d2(a: Vec3, b: Vec3, p: Vec3) -> f32 {
    let d = b - a;
    let len = ((d.z * d.z + d.y * d.y) + d.x * d.x).sqrt();
    let inv = 1.0 / len;
    let u = Vec3::new(d.x * inv, d.y * inv, d.z * inv);
    let proj = ((p.z - a.z) * u.z + (p.y - a.y) * u.y) + (p.x - a.x) * u.x;
    let c = if proj <= 0.0 {
        a
    } else if proj < len {
        Vec3::new(a.x + u.x * proj, a.y + u.y * proj, a.z + u.z * proj)
    } else {
        b
    };
    d2_3(c, p)
}

/// 0x540f30: move the block to another network (no-op for the same one): block cleared, round-robin cursor
/// 0xff, route target cleared.
pub fn set_network(st: &mut NavState, net: usize) {
    if st.net == Some(net) {
        return;
    }
    st.link = None;
    st.side = 0;
    st.cursor = 0;
    st.on_link = false;
    st.settled = false;
    st.t = 0.0;
    st.lateral = 0.0;
    st.net = Some(net);
    st.net_cursor = 0xff;
    st.target = None;
}

/// Per-tick relocation 0x54b730 over a network set. Without a network the block takes network 0 (options bit 1;
/// the single-network default `set+8` has no writer and is taken as network 0 too [INFERRED]). Phase 1 on the
/// block's network as [`relocate_native`] (`scan`: the gate at 0x54b80f, open for the player (Rec+0x4c sign) and
/// for the per-tick call; closed it ends the relocation after the current link). Then without option bit 1 the
/// single-network round robin; with it the round robin over the networks: from the network cursor (+0x159, 0xff
/// = the own network) and the node cursor, a network whose box does not hold the actor is skipped in one step,
/// otherwise one node per step, a new stamp sweep per network; a containing link ends it on that network,
/// otherwise the old network, link and side come back after `budget` steps (t, lateral and the settled bit as
/// the scan left them).
#[allow(clippy::too_many_arguments)]
pub fn relocate_set(set: &NetSet, st: &mut NavState, p: Vec3, own: f32, budget: usize, scan: bool, bands: Bands) -> bool {
    st.on_link = false;
    if st.net.is_none() {
        set_network(st, 0);
        st.link = None;
        st.cursor = 0;
        st.net_cursor = 0;
    }
    let ni = st.net.unwrap_or(0);
    let mut best = f32::MAX;
    let mut tested = vec![false; set.nets[ni].links.len()];
    if let Some(found) = neighbours(&set.nets[ni], st, &mut tested, &mut best, p, own, bands, scan) {
        return found;
    }
    if st.options & 2 == 0 {
        return round_robin(&set.nets[ni], st, &mut tested, &mut best, p, own, budget, bands);
    }
    let saved = (st.net, st.link, st.side);
    let count = set.nets.len() as u8;
    if st.net_cursor == 0xff {
        st.net_cursor = ni as u8;
    }
    if st.net_cursor >= count {
        st.net_cursor = 0;
    }
    let mut k = usize::from(st.net_cursor);
    st.net = Some(k);
    if st.cursor >= set.nets[k].nodes.len() {
        st.cursor = 0;
    }
    let mut tested = vec![false; set.nets[k].links.len()];
    let mut inbox = false;
    for _ in 0..budget {
        if !inbox {
            inbox = set.in_box(k, p);
        }
        if inbox {
            let net = &set.nets[k];
            for &li in &net.nodes[st.cursor].links {
                if try_link(net, st, &mut tested, &mut best, li, None, p, own, bands) {
                    return true;
                }
            }
        }
        st.cursor += 1;
        if st.cursor >= set.nets[k].nodes.len() || !inbox {
            st.net_cursor = st.net_cursor.wrapping_add(1);
            if st.net_cursor >= count {
                st.net_cursor = 0;
            }
            st.cursor = 0;
            k = usize::from(st.net_cursor);
            st.net = Some(k);
            st.link = None;
            tested = vec![false; set.nets[k].links.len()];
            inbox = false;
        }
    }
    (st.net, st.link, st.side) = saved;
    false
}

/// The locate 0x541fb0 in its multi-network mode (arg 6 = 1: the activation 0x445ed4 when the relocation left no
/// link, and the move actions' goal blocks with budgets 0xff, 0x40, 0x20, 15, 4, 2). With a link, phase 1 first:
/// the link, then the other links of node[side] and of the other end, each once per sweep, with the inside test
/// below (no nearest update). Then from the network cursor and node cursor, until both come back or `budget` steps: a network whose box does not hold
/// `p` is skipped; each link of the node not yet stamped this sweep is tested with the corridor of 0x541860 at
/// radius 0 (no direction words): inside -> current, side 0, on it, t and lateral, done; every link also feeds
/// the nearest segment (0x61d300) below `*dist`. Otherwise the nearest link becomes current on its network
/// (side kept, off it; the old network and link when none). Returns true when a corridor contained `p`.
pub fn locate_set(set: &NetSet, st: &mut NavState, p: Vec3, budget: u32, mut dist: Option<&mut f32>, bands: Bands) -> bool {
    st.on_link = false;
    if st.net.is_none() {
        st.net = Some(0);
        st.link = None;
        st.cursor = 0;
    }
    let ni = st.net.unwrap_or(0);
    if let Some(c) = st.link {
        let net = &set.nets[ni];
        let mut tested = vec![false; net.links.len()];
        let l = net.links[usize::from(c)];
        let ends = [l.a, l.b];
        let others = [ends[usize::from(st.side)], ends[usize::from(st.side == 0)]].into_iter().flat_map(|e| net.nodes[usize::from(e)].links.iter().copied().filter(move |&li| li != c));
        for li in std::iter::once(c).chain(others) {
            if std::mem::replace(&mut tested[usize::from(li)], true) {
                continue;
            }
            if let Some((t, lateral)) = corridor(net, li, p, 0.0, bands) {
                st.link = Some(li);
                st.side = 0;
                st.on_link = true;
                st.t = t;
                st.lateral = lateral;
                return true;
            }
        }
    }
    let mut nearest = (st.net, st.link);
    let side = st.side;
    let count = set.nets.len() as u8;
    if st.net_cursor == 0xff {
        st.net_cursor = ni as u8;
    }
    if st.net_cursor >= count {
        st.net_cursor = 0;
    }
    let mut k = usize::from(st.net_cursor);
    st.net = Some(k);
    if st.cursor >= set.nets[k].nodes.len() {
        st.cursor = 0;
    }
    let start = (st.net_cursor, st.cursor);
    let mut tested = vec![false; set.nets[k].links.len()];
    let mut inbox = false;
    let mut left = budget;
    while left != 0 {
        if !inbox {
            inbox = set.in_box(k, p);
        }
        if inbox {
            let net = &set.nets[k];
            for &li in &net.nodes[st.cursor].links {
                let l = usize::from(li);
                if !tested[l] {
                    tested[l] = true;
                    if let Some((t, lateral)) = corridor(net, li, p, 0.0, bands) {
                        st.link = Some(li);
                        st.side = 0;
                        st.on_link = true;
                        st.t = t;
                        st.lateral = lateral;
                        return true;
                    }
                }
                // A null distance pointer (Engage, Retreat) skips the nearest bookkeeping (0x5439be).
                if let Some(dist) = dist.as_deref_mut() {
                    let lk = net.links[l];
                    let d = seg_d2(node_pos(net, usize::from(lk.a)), node_pos(net, usize::from(lk.b)), p);
                    if d < *dist {
                        *dist = d;
                        nearest = (Some(k), Some(li));
                    }
                }
            }
        }
        st.cursor += 1;
        if st.cursor >= set.nets[k].nodes.len() || !inbox {
            st.net_cursor = st.net_cursor.wrapping_add(1);
            if st.net_cursor >= count {
                st.net_cursor = 0;
            }
            st.cursor = 0;
            k = usize::from(st.net_cursor);
            st.net = Some(k);
            st.link = None;
            tested = vec![false; set.nets[k].links.len()];
            inbox = false;
        }
        left -= 1;
        if (st.net_cursor, st.cursor) == start {
            break;
        }
    }
    (st.net, st.link) = nearest;
    st.side = side;
    false
}

/// What the goal resolution read past the end of a table it could not model (counted by callers).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NavOob {
    /// 0x544fa0 took a portal slot whose node byte is beyond the network (shipped: EastRoad of tranquility).
    pub portal: u32,
    /// The follower kept a goal link on another network after a failed hop (0x545680 then walks foreign links).
    pub foreign_goal: u32,
}

/// 0x544fa0: four steps of the incremental nearest-node search for `goal` (+0x13a cursor, +0x13b best, strict
/// `<`). With portals and option bit 2 it walks the portal table (one slot past the end included: that slot's
/// node byte is [`NetSet::past_portal`]), skipping the slot whose index equals the best node index (the game
/// compares the two); otherwise all nodes, where index n (one past the array) reads the arena after the node
/// array: zero padding or pointers, taken as the origin [INFERRED from the layout].
fn nearest_node(set: &NetSet, st: &mut NavState, ni: usize, goal: Vec3, oob: &mut NavOob) {
    let net = &set.nets[ni];
    let n = net.nodes.len();
    let count = net.extra.len();
    let at = |i: usize| if i < n { node_pos(net, i) } else { Vec3::ZERO };
    if count != 0 && st.options & 4 != 0 {
        if usize::from(st.near_best) >= n {
            st.near_best = 0xff;
        }
        if usize::from(st.near_cursor) >= count {
            st.near_cursor = 0;
        }
        let mut bestd = if usize::from(st.near_best) < n { d2_3(at(usize::from(st.near_best)), goal) } else { f32::MAX };
        let start = st.near_cursor;
        let mut budget = 4;
        loop {
            if st.near_best != st.near_cursor {
                let c = usize::from(st.near_cursor);
                let node = if c < count { net.extra[c].0 } else { set.past_portal[ni] };
                if usize::from(node) < n {
                    let d = d2_3(at(usize::from(node)), goal);
                    if d < bestd {
                        bestd = d;
                        st.near_best = node;
                    }
                } else {
                    oob.portal += 1;
                }
            }
            st.near_cursor = st.near_cursor.wrapping_add(1);
            if usize::from(st.near_cursor) > count {
                st.near_cursor = 0;
            }
            budget -= 1;
            if budget <= 0 || st.near_cursor == start {
                return;
            }
        }
    }
    if usize::from(st.near_best) >= n {
        st.near_best = 0xff;
    }
    if usize::from(st.near_cursor) >= n {
        st.near_cursor = 0;
    }
    let mut bestd = if usize::from(st.near_best) < n { d2_3(at(usize::from(st.near_best)), goal) } else { f32::MAX };
    for _ in 0..4 {
        let d = d2_3(at(usize::from(st.near_cursor)), goal);
        if d < bestd {
            bestd = d;
            st.near_best = st.near_cursor;
        }
        st.near_cursor = st.near_cursor.wrapping_add(1);
        if usize::from(st.near_cursor) > n {
            st.near_cursor = 0;
        }
    }
}

/// 0x5453b0: 0 when the goal block is on the block's network with a link; otherwise the nearest-node step and,
/// with a best node, that node becomes the goal (0x545180: its position, r1 0, r2 = radius - 1 but at least 1,
/// its first link with t 0 at node a, else 1) and 1; -1 without one.
fn resolve_goal(set: &NetSet, st: &mut NavState, goal: &mut NavGoal, oob: &mut NavOob) -> i32 {
    let Some(ni) = st.net else { return -1 };
    if goal.net == Some(ni) && goal.link.is_some() {
        return 0;
    }
    nearest_node(set, st, ni, goal.pos, oob);
    let net = &set.nets[ni];
    let b = usize::from(st.near_best);
    if b >= net.nodes.len() {
        return -1;
    }
    let node = &net.nodes[b];
    goal.pos = node_pos(net, b);
    goal.r1 = 0.0;
    let r2 = node.radius - 1.0;
    goal.r2 = if r2 <= 1.0 { 1.0 } else { r2 };
    goal.net = Some(ni);
    goal.link = node.links.first().copied();
    goal.t = match goal.link {
        Some(l) if usize::from(net.links[usize::from(l)].a) == b => 0.0,
        _ => 1.0,
    };
    1
}

/// 0x544f10: the portal node of `net` nearest `goal` (strict `<`) and its squared distance.
fn nearest_portal(net: &Network, goal: Vec3) -> Option<f32> {
    let mut best: Option<f32> = None;
    let mut bd = f32::MAX;
    for &(node, _) in &net.extra {
        let d = d2_3(node_pos(net, usize::from(node)), goal);
        if d < bd {
            bd = d;
            best = Some(d);
        }
    }
    best
}

/// 0x545250: the network hop. The end of the current link nearer the actor (squared distance less the end's
/// r^2; ties go to b); when that node is a portal, its group decides: the goal's network if it is a member, else
/// the member whose nearest portal node is nearest the goal (a member without portals compares the distance left
/// from before, starting with the a-end value, as the game does). True when the block moved to a network.
fn hop(set: &NetSet, st: &mut NavState, goal: &NavGoal, actor: Vec3) -> bool {
    let (Some(ni), Some(link)) = (st.net, st.link) else { return false };
    let net = &set.nets[ni];
    let l = net.links[usize::from(link)];
    let (na, nb) = (&net.nodes[usize::from(l.a)], &net.nodes[usize::from(l.b)]);
    let da = d2_3(actor, node_pos(net, usize::from(l.a))) - na.radius * na.radius;
    let db = d2_3(actor, node_pos(net, usize::from(l.b))) - nb.radius * nb.radius;
    let node = if db <= da { nb } else { na };
    let pi = usize::from(node.byte_30);
    if pi >= net.extra.len() {
        return false;
    }
    let Some(group) = usize::try_from(net.extra[pi].1 as i16).ok().and_then(|g| set.groups.get(g)) else { return false };
    if let Some(&m) = group.iter().find(|&&m| Some(usize::from(m)) == goal.net) {
        set_network(st, usize::from(m));
        return true;
    }
    let (mut best, mut d, mut chosen) = (f32::MAX, da, None);
    for &m in group {
        if let Some(dd) = nearest_portal(&set.nets[usize::from(m)], goal.pos) {
            d = dd;
        }
        if d < best {
            best = d;
            chosen = Some(usize::from(m));
        }
    }
    match chosen {
        Some(m) => {
            set_network(st, m);
            true
        }
        None => false,
    }
}

/// Mode-1 follower 0x545410 over a network set (option bits as `st.options`). The goal block may be on another
/// network: it resolves to the nearest portal node (or node) of the block's network, rewriting `goal` as the
/// game rewrites E+0x1ac..; inside that goal's ring with option bit 2 the request's goal comes back and the
/// block hops through the portal's group, then resolves again (at the top, and on the final leg, where the ring
/// point then uses the old actor-to-goal line). A goal left on another network after a failed hop is counted in
/// `oob` and the actor stands [LAB: the game walks the foreign link record against its own nodes].
pub fn follow_set(set: &NetSet, st: &mut NavState, goal: &mut NavGoal, actor: Vec3, own: f32, bands: Bands, oob: &mut NavOob) -> (Vec3, f32) {
    st.flags = 0;
    st.blocked_word = 0;
    st.flagged = false;
    // The dispatch 0x54c180 calls no mode without a network and a current link: modes 1, 6 and 7 head straight
    // for the goal (stop r1), the goal block untouched.
    if st.net.is_none() || st.link.is_none() {
        return (goal.pos, goal.r1);
    }
    let saved = *goal;
    let resolved = resolve_goal(set, st, goal, oob);
    if resolved < 0 {
        return (actor, 0.0);
    }
    let (diff, d2) = goal_diff(goal, actor);
    if in_ring(goal, diff, d2) {
        if resolved == 0 {
            return (actor, 0.0);
        }
        if st.options & 4 != 0 {
            *goal = saved;
            hop(set, st, goal, actor);
            resolve_goal(set, st, goal, oob);
        }
    }
    let (Some(ni), Some(_), Some(goal_link)) = (st.net, st.link, goal.link) else { return (actor, 0.0) };
    if goal.net != Some(ni) {
        oob.foreign_goal += 1;
        return (actor, 0.0);
    }
    if st.gate_net != Some(ni) {
        st.gate_pair = None;
        st.gate_net = Some(ni);
    }
    match leg(&set.nets[ni], st, goal, goal_link, actor, own, bands, diff, d2) {
        Leg::Steer(p, stop) => (p, stop),
        Leg::InsideRing => {
            if resolved == 0 {
                return (actor, 0.0);
            }
            if st.options & 4 != 0 {
                *goal = saved;
                hop(set, st, goal, actor);
                resolve_goal(set, st, goal, oob);
            }
            ring(goal, diff, d2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tf_formats::ai2::{Link, Node};

    fn node(x: f32, z: f32, links: Vec<u16>) -> Node {
        Node {
            name: None,
            position: [x, 0.0, z],
            radius: 2.0,
            y_min: -1.0,
            y_max: 1.0,
            link_count: links.len() as u8,
            bytes: [0; 3],
            word: 0,
            byte_30: 0xff,
            object: None,
            links,
            mask: 0,
            mask_clear: 0,
        }
    }

    fn link(a: u8, b: u8, cost: f32, types: u16) -> Link {
        Link { a, b, dir: [0, 0], yaw: 0, types, cost, length: cost }
    }

    /// T junction: 0 - 1 - 2 along x, 1 - 3 along z; node 4 isolated.
    fn t_net() -> Network {
        let links = vec![link(0, 1, 10.0, 0), link(1, 2, 10.0, 0), link(1, 3, 12.0, 2)];
        let nodes = vec![node(0.0, 0.0, vec![0]), node(10.0, 0.0, vec![0, 1, 2]), node(20.0, 0.0, vec![0]), node(10.0, 12.0, vec![0]), node(50.0, 50.0, vec![])];
        // Fix the single-link node lists to their real link indices.
        let mut nodes = nodes;
        nodes[2].links = vec![1];
        nodes[3].links = vec![2];
        let x = 0xff;
        #[rustfmt::skip]
        let route = vec![
            x, 0, 0, 0, x,
            0, x, 1, 2, x,
            0, 0, x, 0, x,
            0, 0, 0, x, x,
            x, x, x, x, x,
        ];
        Network { name: "t".into(), byte_11: 0, links, nodes, route, zones: 0, extra: vec![] }
    }

    #[test]
    fn route_costs() {
        let n = t_net();
        n.validate().unwrap();
        assert_eq!(route_cost(&n, 0, 0, 0), 0.0);
        assert_eq!(route_cost(&n, 0, 2, 0), 20.0);
        assert_eq!(route_cost(&n, 2, 3, 0), 22.0);
        assert_eq!(route_cost(&n, 0, 4, 0), f32::MAX);
        // Type mask 2 excludes the 1-3 link.
        assert_eq!(route_cost(&n, 0, 3, 2), f32::MAX);
        assert_eq!(route_cost(&n, 0, 2, 2), 20.0);
    }

    #[test]
    fn locate_converges_incrementally() {
        let n = t_net();
        let p = Vec3::new(11.0, 0.0, 8.0);
        let mut full = Block::default();
        locate(&n, p, &mut full, 0xff);
        assert_eq!(full.link, Some(2));
        assert!((full.best_d2 - 1.0).abs() < 1e-5);
        let mut b = Block::default();
        locate(&n, p, &mut b, 1);
        assert_eq!(b.link, Some(0)); // node 0 only knows link 0
        locate(&n, p, &mut b, 1);
        assert_eq!(b.link, Some(2)); // node 1 lists link 2
        let before = b;
        locate(&n, p, &mut b, 3);
        assert_eq!((b.link, b.best_d2), (before.link, before.best_d2));
        assert_eq!(b.cursor, 0);
    }

    #[test]
    fn junction_disc_belongs_to_every_link() {
        // T junction, node 1 wide (radius 8), the side street node 3 narrow (radius 1).
        let mut n = t_net();
        n.nodes[1].radius = 8.0;
        n.nodes[3].radius = 1.0;
        // Just past node 1 along the main road, 5 to the side: inside the main links' junction disc,
        // and also the side street's (its disc at node 1 is the same).
        let p = Vec3::new(10.5, 0.0, 5.0);
        assert!(contains(&n, 0, p, 0.0) && contains(&n, 2, p, 0.0));
        // Halfway up the side street, 6 to the side: outside every disc of the hull (the hull bulges
        // toward the wide end: 4.6 to the side is still inside, 4.75 from the s = 0.4 disc of 5.2).
        assert!(!contains(&n, 2, Vec3::new(16.0, 0.0, 6.0), 0.0));
        assert!(contains(&n, 2, Vec3::new(14.6, 0.0, 6.0), 0.0));
        assert!(contains(&n, 2, Vec3::new(13.0, 0.0, 6.0), 0.0));
        // Own radius shrinks a node's disc (radius - own when larger than own + 0.05).
        assert!(!contains(&n, 0, Vec3::new(10.0, 0.0, 7.5), 1.0));
        // The current link keeps the actor through the junction (tested first).
        let mut cursor = 0;
        assert_eq!(relocate(&n, Some(0), &mut cursor, p, 0.0, 1), (Some(0), true));
    }

    #[test]
    fn jink_runs_past_the_opponent_along_the_corridor() {
        let mut n = t_net();
        for node in &mut n.nodes {
            node.radius = 4.0;
        }
        // Opponent at x 2 on link 0 (0 -> 1), actor side +x: 12 past -> beyond node 1, one step onto
        // link 1 (1 -> 2, the best match for +x, not the side street), t = 4 on it.
        let out = jink_point(&n, 0, Vec3::new(2.0, 0.0, 0.0), Vec3::X, 12.0, 0.5, 1);
        assert!((out.x - 14.0).abs() < 1e-4, "{out:?}");
        // lat 0.5 x the half-width 4 = 2 to the side.
        assert!((out.z.abs() - 2.0).abs() < 1e-4, "{out:?}");
    }

    /// Straight road A(-10) - B(0) - C(10) along x: link 0 = B -> C, link 1 = A -> B.
    fn road(word: [i32; 2]) -> Network {
        let mut l1 = link(0, 1, 10.0, 0);
        l1.dir = word;
        let nodes = vec![node(-10.0, 0.0, vec![1]), node(0.0, 0.0, vec![0, 1]), node(10.0, 0.0, vec![0])];
        Network { name: "r".into(), byte_11: 0, links: vec![link(1, 2, 10.0, 0), l1], nodes, route: vec![0xff; 9], zones: 0, extra: vec![] }
    }

    #[test]
    fn jink_neighbour_word_follows_the_orientation_along_dir() {
        // Behind the start (t = 1 - 5 = -4): the neighbour A -> B runs along +x unswapped, so its word +0
        // decides. Word +0 one-way: no step, f = 0, the point is B.
        let out = jink_point(&road([0x4000_0000, 0]), 0, Vec3::new(1.0, 0.0, 0.0), Vec3::X, -5.0, 0.0, 1);
        assert!(out.x.abs() < 1e-4, "{out:?}");
        // Word +4 one-way (the end at the shared node, the port's old reading): the step happens, t = 6 on A -> B.
        let out = jink_point(&road([0, 0x4000_0000]), 0, Vec3::new(1.0, 0.0, 0.0), Vec3::X, -5.0, 0.0, 1);
        assert!((out.x + 4.0).abs() < 1e-4, "{out:?}");
    }

    #[test]
    fn jink_prefers_the_most_collinear_neighbour_either_way() {
        // Past C(10, 0): a link doubling back to D(5, 1) (|u . x| ~ 0.98) beats one turning off to E(12, 10).
        let nodes = vec![node(0.0, 0.0, vec![0]), node(10.0, 0.0, vec![0, 1, 2]), node(5.0, 1.0, vec![1]), node(12.0, 10.0, vec![2])];
        let len_cd = (25.0f32 + 1.0).sqrt();
        let len_ce = (4.0f32 + 100.0).sqrt();
        let links = vec![link(0, 1, 10.0, 0), link(1, 2, len_cd, 0), link(1, 3, len_ce, 0)];
        let n = Network { name: "v".into(), byte_11: 0, links, nodes, route: vec![0xff; 16], zones: 0, extra: vec![] };
        let out = jink_point(&n, 0, Vec3::new(8.0, 0.0, 0.0), Vec3::X, 4.0, 0.0, 1);
        // Oriented along +x the doubling-back link runs D -> C; t = 2 on it.
        let u = Vec3::new(5.0, 0.0, -1.0) / len_cd;
        let want = Vec3::new(5.0, 0.0, 1.0) + u * 2.0;
        assert!((out - want).length() < 1e-4, "{out:?} vs {want:?}");
    }

    #[test]
    fn jink_without_a_qualifying_neighbour_keeps_the_last_direction() {
        // Past B(10, 0) with the only neighbour (to (10, 10)) one-way: no step, but u is that neighbour's.
        let mut l1 = link(1, 2, 10.0, 0);
        l1.dir = [0x4000_0000, 0x4000_0000];
        let nodes = vec![node(0.0, 0.0, vec![0]), node(10.0, 0.0, vec![0, 1]), node(10.0, 10.0, vec![1])];
        let n = Network { name: "q".into(), byte_11: 0, links: vec![link(0, 1, 10.0, 0), l1], nodes, route: vec![0xff; 9], zones: 0, extra: vec![] };
        let out = jink_point(&n, 0, Vec3::new(8.0, 0.0, 0.0), Vec3::X, 4.0, 0.0, 1);
        assert!((out - Vec3::new(0.0, 0.0, 10.0)).length() < 1e-4, "{out:?}");
    }

    /// A native-frame network from node points (radius 2, band y -1..1) and links with their stored yaw
    /// words (atan2(dx, dz) in 16-bit units) and lengths.
    fn native_net(points: &[(f32, f32)], pairs: &[(u8, u8)]) -> Network {
        let mut nodes: Vec<Node> = points.iter().map(|&(x, z)| node(x, z, vec![])).collect();
        let links: Vec<Link> = pairs
            .iter()
            .enumerate()
            .map(|(i, &(a, b))| {
                nodes[usize::from(a)].links.push(i as u16);
                nodes[usize::from(b)].links.push(i as u16);
                let (pa, pb) = (points[usize::from(a)], points[usize::from(b)]);
                let (dx, dz) = (pb.0 - pa.0, pb.1 - pa.1);
                let len = (dx * dx + dz * dz).sqrt();
                Link { a, b, dir: [0, 0], yaw: crate::firing::angle_units(dx, dz) as u16, types: 0, cost: len, length: len }
            })
            .collect();
        for n in &mut nodes {
            n.link_count = n.links.len() as u8;
        }
        // Next-hop table by breadth-first search over the links.
        let n = nodes.len();
        let mut route = vec![0xffu8; n * n];
        for to in 0..n {
            let mut seen = vec![false; n];
            seen[to] = true;
            let mut queue = std::collections::VecDeque::from([to]);
            while let Some(at) = queue.pop_front() {
                for &li in &nodes[at].links {
                    let l = links[usize::from(li)];
                    let other = if usize::from(l.a) == at { usize::from(l.b) } else { usize::from(l.a) };
                    if !seen[other] {
                        seen[other] = true;
                        let k = nodes[other].links.iter().position(|&x| x == li).unwrap();
                        route[other * n + to] = k as u8;
                        queue.push_back(other);
                    }
                }
            }
        }
        Network { name: "n".into(), byte_11: 0, links, nodes, route, zones: 0, extra: vec![] }
    }

    #[test]
    fn exact_corridor_matches_the_disc_hull() {
        let mut n = native_net(&[(0.0, 0.0), (13.0, 7.0), (-4.0, 15.0)], &[(0, 1), (1, 2)]);
        n.nodes[0].radius = 1.5;
        n.nodes[1].radius = 4.0;
        n.nodes[2].radius = 2.5;
        let mut seed = 7u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1u32 << 24) as f32
        };
        let mut agree = 0;
        for _ in 0..4000 {
            let p = Vec3::new(rnd() * 30.0 - 10.0, 0.0, rnd() * 30.0 - 8.0);
            for link in [0u16, 1] {
                let own = 0.5;
                let (hull, d) = containment(&n, link, p, own);
                // Skip points within 2 cm of the boundary (the old search is iterative).
                let edge = {
                    let l = n.links[usize::from(link)];
                    let r = |i: u8| half_width(n.nodes[usize::from(i)].radius, own);
                    let (pa, pb) = (node_pos(&n, usize::from(l.a)), node_pos(&n, usize::from(l.b)));
                    let g = |s: f32| (p - (pa + (pb - pa) * s)).length() - (r(l.a) + (r(l.b) - r(l.a)) * s);
                    (0..=200).map(|i| g(i as f32 / 200.0)).fold(f32::MAX, f32::min).abs() < 0.02
                };
                if edge || d > 0.0 && d < 0.02 {
                    continue;
                }
                assert_eq!(corridor(&n, link, p, own, Bands::Native).is_some(), hull, "{p:?} link {link}");
                agree += 1;
            }
        }
        assert!(agree > 7000, "{agree}");
    }

    #[test]
    fn corridor_bands_and_frame() {
        let mut n = native_net(&[(0.0, 0.0), (0.0, 10.0)], &[(0, 1)]);
        n.nodes[1].y_min = 3.0;
        n.nodes[1].y_max = 5.0;
        // Along +z: t from node a, lateral 0 on the axis.
        let (t, lat) = corridor(&n, 0, Vec3::new(0.0, 0.0, 1.0), 0.0, Bands::Native).unwrap();
        assert!((t - 0.1).abs() < 1e-5 && lat.abs() < 1e-5);
        // Middle: the band is interpolated between (-1, 1) and (3, 5) over [wa, len - wb] = [2, 8].
        assert!(corridor(&n, 0, Vec3::new(0.0, 2.0, 5.0), 0.0, Bands::Native).is_some());
        assert!(corridor(&n, 0, Vec3::new(0.0, 0.0, 5.0), 0.0, Bands::Native).is_none());
        assert!(corridor(&n, 0, Vec3::new(0.0, 0.0, 5.0), 0.0, Bands::Ignore).is_some());
        // Near node b only b's band counts.
        assert!(corridor(&n, 0, Vec3::new(0.0, 4.0, 9.5), 0.0, Bands::Native).is_some());
        assert!(corridor(&n, 0, Vec3::new(0.0, 0.5, 9.5), 0.0, Bands::Native).is_none());
    }

    /// L turn 0 (0, 0) - 1 (20, 0) - 2 (20, 20).
    fn l_turn() -> Network {
        native_net(&[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)], &[(0, 1), (1, 2)])
    }

    fn on(net: &Network, p: Vec3) -> NavState {
        let mut st = NavState::default();
        assert!(relocate_native(net, &mut st, p, 0.5, 0xff, Bands::Native));
        st
    }

    #[test]
    fn follower_cuts_the_inner_corner_of_a_turn() {
        let n = l_turn();
        let actor = Vec3::new(2.0, 0.0, 0.0);
        let mut st = on(&n, actor);
        assert_eq!(st.link, Some(0));
        let goal = NavGoal { pos: Vec3::new(20.0, 0.0, 18.0), net: None, r1: 0.0, r2: 0.0, link: Some(1), t: 0.9 };
        let (steer, stop) = follow(&n, &mut st, &goal, actor, 0.5, Bands::Native);
        // The goal is not in sight from link 0: the inner corner of the turn (radius 2 - 0.55 off both edges).
        assert_eq!(stop, 0.0);
        assert!((steer.x - 18.55).abs() < 0.05 && (steer.z - 1.45).abs() < 0.05, "{steer:?} {:?}", st.gates);
        assert!(st.flags & STEER_POINT != 0);
        // Inside link 1 already: the walk makes it current and the final leg steers at the goal.
        let actor = Vec3::new(19.5, 0.0, 1.5);
        let mut st = on(&n, actor);
        let (steer, stop) = follow(&n, &mut st, &goal, actor, 0.5, Bands::Native);
        assert_eq!(st.link, Some(1));
        assert_eq!((steer, stop), (goal.pos, 0.0));
    }

    #[test]
    fn follower_routes_through_junctions_and_respects_one_way() {
        // Straight 0 - 1 - 2 - 3 along x: from link 0 to link 2 the junction node 1 is in sight.
        let mut n = native_net(&[(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (30.0, 0.0)], &[(0, 1), (1, 2), (2, 3)]);
        let actor = Vec3::new(3.0, 0.0, 0.0);
        let mut st = on(&n, actor);
        let goal = NavGoal { pos: Vec3::new(27.0, 0.0, 0.0), net: None, r1: 0.0, r2: 1.0, link: Some(2), t: 0.7 };
        let (steer, _) = follow(&n, &mut st, &goal, actor, 0.5, Bands::Native);
        assert_eq!(st.target, Some(2));
        assert_eq!(steer, Vec3::new(10.0, 0.0, 0.0));
        // Heading back toward a (side 1): exiting at b (side 0) costs 7 + 10 + 7 = 24 against 3 + 20 + 7 = 30
        // via a, so the side flips ...
        let back = |n: &Network| {
            let mut st = NavState { link: Some(0), side: 1, ..NavState::default() };
            assert!(relocate_native(n, &mut st, actor, 0.5, 1, Bands::Native));
            follow(n, &mut st, &goal, actor, 0.5, Bands::Native);
            (st.side, st.target)
        };
        assert_eq!(back(&n), (0, Some(2)));
        // ... unless travel a -> b is one-way forbidden (word +0 = 0x40000000): the a exit stays.
        n.links[0].dir = [0x4000_0000, 0];
        assert_eq!(back(&n), (1, Some(2)));
        // The round-robin scan tests both words or'ed: a one-way link is never found that way (creatures
        // allow 0x4000000 only).
        assert!(!relocate_native(&n, &mut NavState::default(), actor, 0.5, 0xff, Bands::Native));
    }

    #[test]
    fn relocation_prefers_the_node_behind_then_ahead() {
        // Star at node 1 with links to 0 (behind), 2 and 3 (ahead) all overlapping near node 1.
        let n = native_net(&[(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (10.0, 10.0)], &[(0, 1), (1, 2), (1, 3)]);
        let mut st = on(&n, Vec3::new(2.0, 0.0, 0.0));
        assert_eq!((st.link, st.side), (Some(0), 0));
        // Move just past node 1 up the side street: link 0 fails, node[side] = 0 has no other links, node
        // b = 1 lists link 1 then 2; link 1's corridor does not reach z 3.5 at x 10.2, link 2 does.
        assert!(relocate_native(&n, &mut st, Vec3::new(10.2, 0.0, 3.5), 0.5, 1, Bands::Native));
        assert_eq!((st.link, st.side), (Some(2), 0));
        assert!(st.on_link && st.settled);
    }


    /// Two networks along x sharing the portal node at (10, 0): A = (0,0)-(10,0), B = (10,0)-(20,0), one group.
    fn two_nets() -> NetSet {
        let mut a = native_net(&[(0.0, 0.0), (10.0, 0.0)], &[(0, 1)]);
        let mut b = native_net(&[(10.0, 0.0), (20.0, 0.0)], &[(0, 1)]);
        a.name = "A".into();
        b.name = "B".into();
        a.nodes[1].byte_30 = 0;
        a.extra = vec![(1, 0)];
        b.nodes[0].byte_30 = 0;
        b.extra = vec![(0, 0)];
        NetSet::new(vec![a, b], vec![vec![0, 1]])
    }

    #[test]
    fn net_set_boxes_and_past_table_bytes() {
        let set = two_nets();
        // Box of A: x -2..12 and z -2..2 pushed out by a tenth: 1.4 and 0.4; y -1..1 by 0.2.
        let (lo, hi) = set.aabb[0];
        assert!((lo.x + 3.4).abs() < 1e-5 && (hi.x - 13.4).abs() < 1e-5 && (lo.z + 2.4).abs() < 1e-5 && (hi.y - 1.2).abs() < 1e-5);
        assert!(set.in_box(0, Vec3::new(13.3, 0.0, 0.0)) && !set.in_box(0, Vec3::new(13.5, 0.0, 0.0)));
        // One portal each: zero padding past both tables.
        assert_eq!(set.past_portal, vec![0, 0]);
        // Four portals: the next network's first name byte, after the last one group 0's member count.
        let mut nets = set.nets.clone();
        for n in &mut nets {
            n.extra = vec![(0, 0); 4];
        }
        assert_eq!(NetSet::new(nets, vec![vec![0, 1]]).past_portal, vec![b'B', 2]);
    }

    #[test]
    fn segment_distance_in_the_game_order() {
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0));
        assert_eq!(seg_d2(a, b, Vec3::new(4.0, 0.0, 3.0)), 9.0);
        assert_eq!(seg_d2(a, b, Vec3::new(-2.0, 0.0, 0.0)), 4.0);
        assert_eq!(seg_d2(a, b, Vec3::new(13.0, 4.0, 0.0)), 25.0);
    }

    #[test]
    fn relocation_finds_the_other_network_and_comes_back_when_lost() {
        let set = two_nets();
        let mut st = NavState { options: 6, ..NavState::default() };
        assert!(relocate_set(&set, &mut st, Vec3::new(18.0, 0.0, 0.0), 0.5, 0xff, true, Bands::Native));
        assert_eq!((st.net, st.link), (Some(1), Some(0)));
        // Far off both networks: no box holds the actor, the old network and link come back.
        assert!(!relocate_set(&set, &mut st, Vec3::new(18.0, 0.0, 50.0), 0.5, 0xff, true, Bands::Native));
        assert_eq!((st.net, st.link), (Some(1), Some(0)));
        // The activation locate snaps a point off the corridors to the nearest link.
        let mut st = NavState { options: 6, ..NavState::default() };
        let mut d = f32::MAX;
        assert!(!locate_set(&set, &mut st, Vec3::new(15.0, 0.0, 2.3), 0xffff, Some(&mut d), Bands::Native));
        assert_eq!((st.net, st.link, d), (Some(1), Some(0), 2.3f32 * 2.3));
    }

    #[test]
    fn follower_heads_for_the_portal_then_hops_to_the_goal_network() {
        let set = two_nets();
        let request = NavGoal { pos: Vec3::new(18.0, 0.0, 0.0), net: Some(1), r1: 0.0, r2: 1.0, link: Some(0), t: 0.8 };
        let mut oob = NavOob::default();
        let actor = Vec3::new(3.0, 0.0, 0.0);
        // No best node yet (a best node 0 with cursor 0 would skip portal slot 0: the game compares the two).
        let mut st = NavState { options: 6, near_best: 0xff, ..NavState::default() };
        assert!(relocate_set(&set, &mut st, actor, 0.5, 0xff, true, Bands::Native));
        assert_eq!(st.net, Some(0));
        // The goal is on B: it becomes A's nearest portal node (radius 2: ring max(2 - 1, 1) = 1).
        let mut goal = request;
        let (steer, stop) = follow_set(&set, &mut st, &mut goal, actor, 0.5, Bands::Native, &mut oob);
        assert_eq!((goal.net, goal.pos, goal.r2), (Some(0), Vec3::new(10.0, 0.0, 0.0), 1.0));
        assert!((steer - Vec3::new(9.0, 0.0, 0.0)).length() < 1e-5 && stop == 0.0, "{steer:?}");
        // Inside that ring: the request comes back and the portal's group moves the block to B (no link yet).
        let actor = Vec3::new(9.5, 0.0, 0.0);
        assert!(relocate_set(&set, &mut st, actor, 0.5, 1, true, Bands::Native));
        let mut goal = request;
        let (steer, _) = follow_set(&set, &mut st, &mut goal, actor, 0.5, Bands::Native, &mut oob);
        assert_eq!((st.net, st.link, goal), (Some(1), None, request));
        assert_eq!(steer, actor);
        // Without a link the dispatch heads straight for the goal; the next relocation finds B's link.
        let (steer, stop) = follow_set(&set, &mut st, &mut goal, actor, 0.5, Bands::Native, &mut oob);
        assert_eq!((steer, stop), (request.pos, 0.0));
        assert!(relocate_set(&set, &mut st, actor, 0.5, 1, true, Bands::Native));
        assert_eq!((st.net, st.link), (Some(1), Some(0)));
        assert_eq!(oob, NavOob::default());
    }

}

