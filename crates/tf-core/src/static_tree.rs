//! The static world's shape tree and the static meshes' local matrices (camera.md "CAM-2 static sweep gather and
//! ties (2026-12-02)", rules 2 and 3) [EMU: research/notes/native_static_sweep_oracle.py, 38 natively built trees].
//!
//! Tree. The static world (ctor 0x6353b0) keeps its meshes in an AABB tree. Insert 0x636310: the first mesh is the
//! root leaf; every later one gets a sibling from the search 0x635cd0 and a new internal node whose +0x28 child is that
//! sibling and whose +0x2c child is the new leaf; the new node takes the sibling's place and the boxes are refit up to
//! the root. Sibling search: a stack of (node, inherited cost) from (root, 0); per node U = volume(node box united
//! with the new box), delta = (U - volume(node)) + inherited; a leaf always becomes the best, at cost delta + U (even
//! when an earlier leaf was cheaper); a node whose delta + U exceeds the best cost is not opened, otherwise +0x28 and
//! then +0x2c are pushed with inherited = delta. Volume = (dz dy) dx, every step rounded to float.
//! Walk 0x6355e0: a stack from the root, inclusive box overlap, +0x28 pushed before +0x2c (so the +0x2c subtree is
//! visited first); each overlapped mesh is linked at the head of the shape list (0x635360), so the sweep runs the
//! meshes in reverse visit order.
//!
//! Mesh box (AABB getter, vtable +0x10): the union of the kd leaves; an axis thinner than 0.001 is padded by 0.001
//! on both sides (0x629ea0). With a local matrix the box goes through 0x62ac00: centre and half extent, the centre
//! through the matrix (0x611d70), the half extent times the matrix's absolute values.
use glam::Vec3;

/// 0.001 ([0x6808fc]).
const MILLI: f32 = f32::from_bits(0x3a83_126f);

/// A static mesh's local matrix as the KdTerrain set-matrix (vtable +4, 0x629e20) stores it: `m` at +0x40 (row-major
/// 4 x 4, translation in row 3, points as row vectors) and its inverse at +0x80 (0x6144a0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalMatrix {
    pub m: [f32; 16],
    pub inverse: [f32; 16],
}

impl LocalMatrix {
    /// The matrix and its native inverse.
    pub fn new(m: [f32; 16]) -> Self {
        Self { m, inverse: inverse3(&m) }
    }

    /// 0x611d70: p times the matrix, x' = ((m8 z + m4 y) + x m0) + m12, y' = ((m9 z + m1 x) + m5 y) + m13,
    /// z' = ((m10 z + m2 x) + m6 y) + m14 (operation order as executed).
    pub fn point(&self, p: [f32; 3]) -> [f32; 3] {
        let (m, [x, y, z]) = (&self.m, p);
        [
            ((m[8] * z + m[4] * y) + x * m[0]) + m[12],
            ((m[9] * z + m[1] * x) + m[5] * y) + m[13],
            ((m[10] * z + m[2] * x) + m[6] * y) + m[14],
        ]
    }

    /// 0x62a890 with the local-matrix flag: a world box to the mesh's local space. Centre c = (lo + hi) 0.5, half
    /// extent h = hi - c; d = c - translation; local centre k = (d.z i[8+k] + d.y i[4+k]) + d.x i[k], local half
    /// extent the same with |i|; returns (centre - half, centre + half).
    pub fn box_to_local(&self, lo: Vec3, hi: Vec3) -> (Vec3, Vec3) {
        let (m, i) = (&self.m, &self.inverse);
        let c = [0, 1, 2].map(|k| (lo[k] + hi[k]) * 0.5);
        let h = [0, 1, 2].map(|k| hi[k] - c[k]);
        let d = [0, 1, 2].map(|k| c[k] - m[12 + k]);
        let lc = [0, 1, 2].map(|k| (d[2] * i[8 + k] + d[1] * i[4 + k]) + d[0] * i[k]);
        let lh = [0, 1, 2].map(|k| (h[2] * i[8 + k].abs() + h[1] * i[4 + k].abs()) + h[0] * i[k].abs());
        (Vec3::from_array([0, 1, 2].map(|k| lc[k] - lh[k])), Vec3::from_array([0, 1, 2].map(|k| lc[k] + lh[k])))
    }

    /// 0x62ac00 with the local-matrix flag: a local box to world space. Centre c = (lo + hi) 0.5 through
    /// [`LocalMatrix::point`], half extent h = hi - c times |m|: e_k = (h.z |m[8+k]| + h.y |m[4+k]|) + h.x |m[k]|.
    pub fn box_to_world(&self, lo: [f32; 3], hi: [f32; 3]) -> ([f32; 3], [f32; 3]) {
        let m = &self.m;
        let c = [0, 1, 2].map(|k| (lo[k] + hi[k]) * 0.5);
        let h = [0, 1, 2].map(|k| hi[k] - c[k]);
        let cw = self.point(c);
        let e = [0, 1, 2].map(|k| (h[2] * m[8 + k].abs() + h[1] * m[4 + k].abs()) + h[0] * m[k].abs());
        ([0, 1, 2].map(|k| cw[k] - e[k]), [0, 1, 2].map(|k| cw[k] + e[k]))
    }
}

/// 0x6144a0: the inverse of the 3 x 3 part as adjugate times s = 1 / det (s = 0 when det is 0), translation row 0,
/// w 1. det = ((m5 m10 - m9 m6) m0 - (m10 m4 - m8 m6) m1) + (m9 m4 - m5 m8) m2.
pub fn inverse3(m: &[f32; 16]) -> [f32; 16] {
    let det = ((m[5] * m[10] - m[9] * m[6]) * m[0] - (m[10] * m[4] - m[8] * m[6]) * m[1]) + (m[9] * m[4] - m[5] * m[8]) * m[2];
    let s = if det == 0.0 { 0.0 } else { 1.0 / det };
    let mut o = [0.0; 16];
    o[0] = (m[5] * m[10] - m[9] * m[6]) * s;
    o[4] = -((m[10] * m[4] - m[8] * m[6]) * s);
    o[8] = (m[9] * m[4] - m[5] * m[8]) * s;
    o[1] = -((m[1] * m[10] - m[9] * m[2]) * s);
    o[5] = (m[0] * m[10] - m[8] * m[2]) * s;
    o[9] = -((m[9] * m[0] - m[1] * m[8]) * s);
    o[2] = (m[1] * m[6] - m[5] * m[2]) * s;
    o[6] = -((m[0] * m[6] - m[4] * m[2]) * s);
    o[10] = (m[5] * m[0] - m[1] * m[4]) * s;
    o[15] = 1.0;
    o
}

/// A KdTerrain's box from its kd leaves (0x629ea0), through the local matrix when there is one (0x62ac00).
pub fn mesh_box(terrain: &tf_formats::nu20::kd_terrain::KdTerrain, matrix: Option<&LocalMatrix>) -> ([f32; 3], [f32; 3]) {
    let mut lo = [f32::MAX; 3];
    let mut hi = [-f32::MAX; 3];
    for l in &terrain.leaves {
        for k in 0..3 {
            if l.min[k] < lo[k] {
                lo[k] = l.min[k];
            }
            if l.max[k] > hi[k] {
                hi[k] = l.max[k];
            }
        }
    }
    for k in 0..3 {
        if hi[k] - lo[k] < MILLI {
            hi[k] += MILLI;
            lo[k] -= MILLI;
        }
    }
    match matrix {
        Some(m) => m.box_to_world(lo, hi),
        None => (lo, hi),
    }
}

/// One node of the static shape tree: a leaf holds a mesh, an internal node its +0x28 / +0x2c children.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TreeNode {
    pub lo: [f32; 3],
    pub hi: [f32; 3],
    pub mesh: Option<usize>,
    pub child_28: Option<usize>,
    pub child_2c: Option<usize>,
    pub parent: Option<usize>,
}

/// The static world's AABB tree over its meshes (0x636310 / 0x635cd0 / 0x6355e0).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StaticTree {
    pub nodes: Vec<TreeNode>,
    pub root: Option<usize>,
}

/// (dz dy) dx (0x635870 / 0x635d6a).
fn volume(lo: &[f32; 3], hi: &[f32; 3]) -> f32 {
    let d = [0, 1, 2].map(|k| hi[k] - lo[k]);
    (d[2] * d[1]) * d[0]
}

fn union(a: (&[f32; 3], &[f32; 3]), b: (&[f32; 3], &[f32; 3])) -> ([f32; 3], [f32; 3]) {
    ([0, 1, 2].map(|k| if b.0[k] < a.0[k] { b.0[k] } else { a.0[k] }), [0, 1, 2].map(|k| if b.1[k] > a.1[k] { b.1[k] } else { a.1[k] }))
}

impl StaticTree {
    /// Inserts mesh `insert[0]`, `insert[1]`, ... with the boxes `boxes[mesh]` (0x636310 call order).
    pub fn build(boxes: &[([f32; 3], [f32; 3])], insert: &[usize]) -> Self {
        let mut t = Self::default();
        for &mesh in insert {
            t.insert(mesh, boxes[mesh]);
        }
        t
    }

    /// 0x636310.
    pub fn insert(&mut self, mesh: usize, (lo, hi): ([f32; 3], [f32; 3])) {
        let leaf = self.nodes.len();
        self.nodes.push(TreeNode { lo, hi, mesh: Some(mesh), child_28: None, child_2c: None, parent: None });
        let Some(_) = self.root else {
            self.root = Some(leaf);
            return;
        };
        let sib = self.sibling(&lo, &hi);
        let parent = self.nodes[sib].parent;
        let node = self.nodes.len();
        self.nodes.push(TreeNode { lo, hi, mesh: None, child_28: Some(sib), child_2c: Some(leaf), parent });
        self.nodes[leaf].parent = Some(node);
        self.nodes[sib].parent = Some(node);
        match parent {
            None => self.root = Some(node),
            Some(p) if self.nodes[p].child_28 == Some(sib) => self.nodes[p].child_28 = Some(node),
            Some(p) => self.nodes[p].child_2c = Some(node),
        }
        let mut at = Some(node);
        while let Some(n) = at {
            let (a, b) = (self.nodes[n].child_28.unwrap_or(n), self.nodes[n].child_2c.unwrap_or(n));
            let (lo, hi) = union((&self.nodes[a].lo, &self.nodes[a].hi), (&self.nodes[b].lo, &self.nodes[b].hi));
            self.nodes[n].lo = lo;
            self.nodes[n].hi = hi;
            at = self.nodes[n].parent;
        }
    }

    /// 0x635cd0: the sibling for a new box (see the module docs).
    fn sibling(&self, lo: &[f32; 3], hi: &[f32; 3]) -> usize {
        let (mut best_cost, mut best) = (f32::MAX, self.root.unwrap_or(0));
        let mut stack = vec![(self.root.unwrap_or(0), 0.0f32)];
        while let Some((n, inherited)) = stack.pop() {
            let node = &self.nodes[n];
            let (ulo, uhi) = union((&node.lo, &node.hi), (lo, hi));
            let u = volume(&ulo, &uhi);
            let delta = (u - volume(&node.lo, &node.hi)) + inherited;
            if node.mesh.is_some() {
                best = n;
                best_cost = delta + u;
            }
            if delta + u > best_cost {
                continue;
            }
            for child in [node.child_28, node.child_2c].into_iter().flatten() {
                stack.push((child, delta));
            }
        }
        best
    }

    /// 0x6355e0 + 0x635360: the meshes whose boxes overlap [lo, hi] (inclusive), in the order the sweep runs them.
    pub fn shape_list(&self, lo: Vec3, hi: Vec3) -> Vec<usize> {
        let mut visit = Vec::new();
        let mut stack: Vec<usize> = self.root.into_iter().collect();
        while let Some(n) = stack.pop() {
            let node = &self.nodes[n];
            if (0..3).any(|k| lo[k] > node.hi[k] || hi[k] < node.lo[k]) {
                continue;
            }
            if let Some(m) = node.mesh {
                visit.push(m);
            }
            stack.extend([node.child_28, node.child_2c].into_iter().flatten());
        }
        visit.reverse();
        visit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_box(x: f32) -> ([f32; 3], [f32; 3]) {
        ([x - 1.0, -0.001, -1.0], [x + 1.0, 0.001, 1.0])
    }

    #[test]
    fn identical_boxes_in_loader_order() {
        // camera.md rule 2 [EMU]: 3 identical boxes inserted 2, 1, 0 sweep as [2, 0, 1]; 4 as [3, 0, 1, 2].
        let all = Vec3::splat(-10.0);
        let t = StaticTree::build(&[unit_box(0.0); 3], &[2, 1, 0]);
        assert_eq!(t.shape_list(all, -all), vec![2, 0, 1]);
        let t = StaticTree::build(&[unit_box(0.0); 4], &[3, 2, 1, 0]);
        assert_eq!(t.shape_list(all, -all), vec![3, 0, 1, 2]);
        // Two meshes inserted A then B sweep A, B.
        let t = StaticTree::build(&[unit_box(0.0); 2], &[0, 1]);
        assert_eq!(t.shape_list(all, -all), vec![0, 1]);
    }

    #[test]
    fn walk_skips_boxes_outside() {
        let t = StaticTree::build(&[unit_box(0.0), unit_box(5.0)], &[1, 0]);
        assert_eq!(t.shape_list(Vec3::new(4.5, -1.0, -1.0), Vec3::new(4.6, 1.0, 1.0)), vec![1]);
        // Inclusive: touching the face counts.
        assert_eq!(t.shape_list(Vec3::new(1.0, -1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)), vec![0]);
    }

    #[test]
    fn inverse_of_a_rotation_round_trips() {
        let (c, s) = (0.6f32, 0.8f32);
        let m = LocalMatrix::new([c, 0.0, -s, 0.0, 0.0, 1.0, 0.0, 0.0, s, 0.0, c, 0.0, 3.0, 0.5, -2.0, 1.0]);
        let p = m.point([1.0, 2.0, 3.0]);
        let (lo, hi) = m.box_to_local(Vec3::from_array(p), Vec3::from_array(p));
        assert!((lo - Vec3::new(1.0, 2.0, 3.0)).abs().max_element() < 1e-5, "{lo}");
        assert_eq!(lo, hi);
    }
}
