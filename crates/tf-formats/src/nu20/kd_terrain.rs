//! Kind-5 collision meshes of an NU20 v1 level scene ("KdTerrain", Geoms\KdTerrain.cpp): the 0x30-byte
//! headers of the dynamics block's kind-5 table (block +0x3c count, +0x40 table) and its optional
//! static shape (+0x44). The shape builder 0x620500 makes one with the constructor 0x62aef0 for
//! every kind-5 primitive (header = table[mesh]; edge bits = the pointer in slot `mesh` of the +0x48
//! table, block version >= 0xc); primitives of body -1 (the level ground among them) and the +0x44
//! shape (edge bits +0x4c) go to the static world (0x636310). Layout from a private static read of
//! the constructor, its bounds pass 0x629ea0, the kd traversal 0x62a550 and the triangle emitter
//! 0x62b600; field names describe the code that reads them. (The scene's own pointer at g + 0x148,
//! read by the level loader 0x620a60, is null in every shipped scene.)
//!
//! Header (pointers self-relative like the rest of the metadata):
//! +0x00 version byte (3 = "Scene is too old : reconvert"; >= 4 carries the surface tables),
//! +0x04 vertex count (u16), +0x08 kd node count (u16), +0x0c quad count (i32), +0x10 leaf count
//! (u16), +0x14 vertices (f32 x 3), +0x18 quads (10 bytes), +0x1c kd nodes (12 bytes), +0x20 leaves
//! (0x20 bytes), +0x24 surface count (byte), +0x28 surfaces (4 bytes), +0x2c per-quad surface index
//! (byte).
//!
//! Quad: four vertex indices (u16) and a bounds word: 2-bit selectors (which of the four vertices
//! holds the min x, min y, min z, max x, max y, max z, bits 0-11) that the traversal uses as the
//! quad's AABB. A quad whose third and fourth indices are equal is one triangle. The emitter makes
//! triangle (v2, v1, v0) and, for a true quad, (v0, v3, v2) [owner words: quad index, | 0x20000 for
//! the second].
//!
//! Kd node: +0x00 f32 (the far child's upper bound on the axis), +0x04 f32 (the near child's lower
//! bound), +0x08 u16 (far child index, or the leaf index), +0x0a axis byte (0 / 1 / 2, 3 = leaf).
//! The near child is the next node. Leaf: min xyz +0x00, quad count +0x0c (u32), max xyz +0x10,
//! first quad +0x1c (u32).
//!
//! Surface (input to the 0x1c-byte runtime record built by 0x623730): +0x00 terrain class byte
//! (runtime +0x14: 5 = Building, the climb and dig tests), +0x02 word (runtime +0x18: a quad is
//! skipped when it shares a bit with the query mask [0x2bf2a94]; bits 0x1004 also bypass the
//! solver's cos45 walkable gate, character-solver.md 11).
//!
//! Edge bits (u16 per quad, optional): the low byte goes to the first triangle's node +0x14, the
//! high byte to the second's (the contact generator's internal-edge bits, character-solver.md 9a).
use super::Reader;
use super::scene::open;

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct KdNode {
    pub far_max: f32,
    pub near_min: f32,
    pub child: u16,
    pub axis: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct KdLeaf {
    pub min: [f32; 3],
    pub max: [f32; 3],
    pub first: u32,
    pub count: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
pub struct Quad {
    pub v: [u16; 4],
    pub bounds: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
pub struct Surface {
    pub class: u8,
    pub mask: u16,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct KdTerrain {
    pub version: u8,
    pub vertices: Vec<[f32; 3]>,
    pub quads: Vec<Quad>,
    pub nodes: Vec<KdNode>,
    pub leaves: Vec<KdLeaf>,
    pub surfaces: Vec<Surface>,
    /// Surface index per quad (empty before version 4).
    pub quad_surface: Vec<u8>,
    /// Internal-edge bits per quad (empty when the block has none).
    pub edges: Vec<u16>,
}

/// One emitted triangle (what 0x62b600 hands the collision list for a quad).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct TerrainTriangle {
    pub vertices: [[f32; 3]; 3],
    pub quad: u32,
    /// Owner word (node +0x18): quad index, | 0x20000 for the quad's second triangle.
    pub owner: u32,
    pub surface: Option<Surface>,
    /// Internal-edge bits (node +0x14).
    pub edge_bits: u8,
}

fn f(r: &Reader<'_>, at: usize) -> Result<f32, String> {
    Ok(f32::from_bits(r.u32(at)?))
}

/// The dynamics block's kind-5 meshes (table order) and its +0x44 static shape.
#[derive(Debug, Clone, serde::Serialize)]
pub struct Meshes {
    pub table: Vec<KdTerrain>,
    pub static_shape: Option<KdTerrain>,
}

/// Reads the kind-5 meshes of the scene's dynamics block; `Ok(None)` when the scene has no block.
pub fn parse(data: &[u8]) -> Result<Option<Meshes>, String> {
    let (r, g, _) = open(data)?;
    let Some(b) = r.ptr(g + 0x150)? else {
        return Ok(None);
    };
    r.table(b, 1, 0x50)?;
    let version = r.u32(b)?;
    let n = r.i32(b + 0x3c)?;
    if !(0..=100_000).contains(&n) {
        return Err(format!("kind-5 count {n} implausible"));
    }
    let n = n as usize;
    let edge_table = if version >= 0xc && n > 0 { r.ptr(b + 0x48)? } else { None };
    if let Some(t) = edge_table {
        r.table(t, n, 4)?;
    }
    let mut table = Vec::with_capacity(n);
    if n > 0 {
        let t = r.required_ptr(b + 0x40)?;
        r.table(t, n, 0x30)?;
        for k in 0..n {
            let edges = match edge_table {
                Some(e) => r.ptr(e + 4 * k)?,
                None => None,
            };
            table.push(header(&r, t + 0x30 * k, edges).map_err(|e| format!("kind-5 mesh {k}: {e}"))?);
        }
    }
    let static_shape = match r.ptr(b + 0x44)? {
        Some(h) => {
            let edges = if version >= 0xc { r.ptr(b + 0x4c)? } else { None };
            Some(header(&r, h, edges).map_err(|e| format!("static shape: {e}"))?)
        }
        None => None,
    };
    Ok(Some(Meshes { table, static_shape }))
}

fn header(r: &Reader<'_>, h: usize, edges_at: Option<usize>) -> Result<KdTerrain, String> {
    r.table(h, 1, 0x30)?;
    let version = r.bytes(h, 1)?[0];
    let nv = usize::from(r.u16(h + 4)?);
    let nn = usize::from(r.u16(h + 8)?);
    let nq = r.i32(h + 0xc)?;
    if !(0..=1_000_000).contains(&nq) {
        return Err(format!("terrain quad count {nq} implausible"));
    }
    let nq = nq as usize;
    let nl = usize::from(r.u16(h + 0x10)?);
    let table = |at: usize, n: usize, stride: usize| -> Result<usize, String> {
        if n == 0 {
            return Ok(r.ptr(h + at)?.unwrap_or(0));
        }
        let p = r.required_ptr(h + at)?;
        r.table(p, n, stride)?;
        Ok(p)
    };
    let pv = table(0x14, nv, 12)?;
    let pq = table(0x18, nq, 10)?;
    let pn = table(0x1c, nn, 12)?;
    let pl = table(0x20, nl, 0x20)?;
    let mut vertices = Vec::with_capacity(nv);
    for i in 0..nv {
        let e = pv + 12 * i;
        vertices.push([f(&r, e)?, f(&r, e + 4)?, f(&r, e + 8)?]);
    }
    let mut quads = Vec::with_capacity(nq);
    for i in 0..nq {
        let e = pq + 10 * i;
        let v = [r.u16(e)?, r.u16(e + 2)?, r.u16(e + 4)?, r.u16(e + 6)?];
        if let Some(bad) = v.iter().find(|x| usize::from(**x) >= nv) {
            return Err(format!("quad {i} vertex {bad} out of range ({nv})"));
        }
        quads.push(Quad { v, bounds: r.u16(e + 8)? });
    }
    let mut nodes = Vec::with_capacity(nn);
    for i in 0..nn {
        let e = pn + 12 * i;
        let node = KdNode { far_max: f(&r, e)?, near_min: f(&r, e + 4)?, child: r.u16(e + 8)?, axis: r.bytes(e + 10, 1)?[0] };
        match node.axis {
            0..=2 if usize::from(node.child) < nn && i + 1 < nn => {}
            3 if usize::from(node.child) < nl => {}
            _ => return Err(format!("kd node {i} axis {} child {} invalid", node.axis, node.child)),
        }
        nodes.push(node);
    }
    let mut leaves = Vec::with_capacity(nl);
    for i in 0..nl {
        let e = pl + 0x20 * i;
        let leaf = KdLeaf {
            min: [f(&r, e)?, f(&r, e + 4)?, f(&r, e + 8)?],
            count: r.u32(e + 0xc)?,
            max: [f(&r, e + 0x10)?, f(&r, e + 0x14)?, f(&r, e + 0x18)?],
            first: r.u32(e + 0x1c)?,
        };
        if leaf.count > 0 && (u64::from(leaf.first) + u64::from(leaf.count)) as usize > nq {
            return Err(format!("leaf {i} quads {}+{} beyond {nq}", leaf.first, leaf.count));
        }
        leaves.push(leaf);
    }
    let (mut surfaces, mut quad_surface) = (Vec::new(), Vec::new());
    if version >= 4 {
        let ns = usize::from(r.bytes(h + 0x24, 1)?[0]);
        let ps = table(0x28, ns, 4)?;
        for i in 0..ns {
            surfaces.push(Surface { class: r.bytes(ps + 4 * i, 1)?[0], mask: r.u16(ps + 4 * i + 2)? });
        }
        if nq > 0 {
            let pm = r.required_ptr(h + 0x2c)?;
            quad_surface = r.bytes(pm, nq)?.to_vec();
            if let Some(bad) = quad_surface.iter().find(|s| usize::from(**s) >= ns.max(1)) {
                return Err(format!("quad surface index {bad} beyond {ns}"));
            }
        }
    } else if version == 3 {
        return Err("terrain version 3 (the game refuses it: reconvert)".into());
    }
    let edges = match edges_at {
        Some(e) if nq > 0 => {
            r.table(e, nq, 2)?;
            (0..nq).map(|i| r.u16(e + 2 * i)).collect::<Result<_, _>>()?
        }
        _ => Vec::new(),
    };
    Ok(KdTerrain { version, vertices, quads, nodes, leaves, surfaces, quad_surface, edges })
}

impl KdTerrain {
    pub fn surface(&self, quad: usize) -> Option<Surface> {
        self.quad_surface.get(quad).and_then(|s| self.surfaces.get(usize::from(*s))).copied()
    }

    /// The quad's AABB as the traversal reads it (the bounds word's vertex selectors).
    pub fn quad_bounds(&self, q: &Quad) -> ([f32; 3], [f32; 3]) {
        let sel = |k: u16| self.vertices[usize::from(q.v[usize::from((q.bounds >> (2 * k)) & 3)])];
        ([sel(0)[0], sel(1)[1], sel(2)[2]], [sel(3)[0], sel(4)[1], sel(5)[2]])
    }

    /// Quads whose bounds overlap `[lo, hi]`, in the order the kd traversal 0x62a550 lists them
    /// (depth first, far child popped before the near one; within a leaf in quad order). Quads whose
    /// surface mask shares a bit with `mask` are skipped. The traversal stops listing at 500.
    pub fn query(&self, lo: [f32; 3], hi: [f32; 3], mask: u16) -> Vec<u32> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let mut stack: Vec<u16> = vec![0];
        while let Some(i) = stack.pop() {
            let n = self.nodes[usize::from(i)];
            if n.axis == 3 {
                let l = self.leaves[usize::from(n.child)];
                let overlaps = (0..3).all(|a| l.min[a] <= hi[a] && lo[a] <= l.max[a]);
                if !overlaps || l.count == 0 {
                    continue;
                }
                for k in 0..l.count {
                    let qi = (l.first + k) as usize;
                    let m = self.surface(qi).map_or(0, |s| s.mask);
                    if m != 0 && m & mask != 0 {
                        continue;
                    }
                    let (qlo, qhi) = self.quad_bounds(&self.quads[qi]);
                    if (0..3).all(|a| qlo[a] <= hi[a] && lo[a] <= qhi[a]) && out.len() < 500 {
                        out.push(qi as u32);
                    }
                }
            } else {
                let a = usize::from(n.axis);
                if n.near_min <= hi[a] {
                    stack.push(i + 1);
                }
                if lo[a] <= n.far_max {
                    stack.push(n.child);
                }
            }
        }
        out
    }

    /// Every quad in the traversal's fixed order (depth first, far child before near, leaf quads in
    /// order): any query lists a subsequence of it.
    pub fn dfs_order(&self) -> Vec<u32> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let mut stack: Vec<u16> = vec![0];
        while let Some(i) = stack.pop() {
            let n = self.nodes[usize::from(i)];
            if n.axis == 3 {
                let l = self.leaves[usize::from(n.child)];
                out.extend(l.first..l.first + l.count);
            } else {
                stack.push(i + 1);
                stack.push(n.child);
            }
        }
        out
    }

    /// The triangles of quad `qi` in emission order (0x62b600).
    pub fn triangles(&self, qi: u32) -> Vec<TerrainTriangle> {
        let q = self.quads[qi as usize];
        let v = |k: usize| self.vertices[usize::from(q.v[k])];
        let surface = self.surface(qi as usize);
        let e = self.edges.get(qi as usize).copied().unwrap_or(0);
        let mut out = vec![TerrainTriangle { vertices: [v(2), v(1), v(0)], quad: qi, owner: qi, surface, edge_bits: e as u8 }];
        if q.v[2] != q.v[3] {
            out.push(TerrainTriangle { vertices: [v(0), v(3), v(2)], quad: qi, owner: qi | 0x20000, surface, edge_bits: (e >> 8) as u8 });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthetic header: 5 vertices, quad 0 = triangle (v2 == v3), quad 1 = true quad, one leaf
    /// under a root leaf node, surfaces (class 1) and (class 5, word 0x80), edge words.
    fn synthetic() -> Vec<u8> {
        let mut d = vec![0u8; 0x200];
        let w32 = |d: &mut Vec<u8>, at: usize, v: u32| d[at..at + 4].copy_from_slice(&v.to_le_bytes());
        let w16 = |d: &mut Vec<u8>, at: usize, v: u16| d[at..at + 2].copy_from_slice(&v.to_le_bytes());
        let rel = |d: &mut Vec<u8>, at: usize, target: usize| d[at..at + 4].copy_from_slice(&((target as i32 - at as i32).to_le_bytes()));
        d[0] = 4;
        w16(&mut d, 4, 5);
        w16(&mut d, 8, 1);
        w32(&mut d, 0xc, 2);
        w16(&mut d, 0x10, 1);
        let (pv, pq, pn, pl, ps, pm, pe) = (0x40, 0x80, 0xa0, 0xb0, 0xd0, 0xd8, 0xe0);
        for (at, t) in [(0x14, pv), (0x18, pq), (0x1c, pn), (0x20, pl), (0x28, ps), (0x2c, pm)] {
            rel(&mut d, at, t);
        }
        d[0x24] = 2;
        let verts = [[0.0f32, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 0.0, 4.0], [4.0, 1.0, 4.0], [8.0, 0.0, 0.0]];
        for (i, v) in verts.iter().enumerate() {
            for (k, x) in v.iter().enumerate() {
                w32(&mut d, pv + 12 * i + 4 * k, x.to_bits());
            }
        }
        // Quad 0: (0, 1, 2, 2); bounds min x v0, min y v0, min z v0, max x v1, max y v0, max z v2.
        for (k, v) in [0u16, 1, 2, 2].iter().enumerate() {
            w16(&mut d, pq + 2 * k, *v);
        }
        w16(&mut d, pq + 8, 0 | 0 << 2 | 0 << 4 | 1 << 6 | 0 << 8 | 2 << 10);
        // Quad 1: (1, 4, 3, 2); selectors: min x 3 (vertex 2), min y 0, min z 0, max x 1 (vertex 4),
        // max y 2 (vertex 3), max z 2.
        for (k, v) in [1u16, 4, 3, 2].iter().enumerate() {
            w16(&mut d, pq + 10 + 2 * k, *v);
        }
        w16(&mut d, pq + 18, 3 | 0 << 2 | 0 << 4 | 1 << 6 | 2 << 8 | 2 << 10);
        // Root = leaf 0.
        w16(&mut d, pn + 8, 0);
        d[pn + 10] = 3;
        for (k, x) in [0.0f32, 0.0, 0.0].iter().enumerate() {
            w32(&mut d, pl + 4 * k, x.to_bits());
        }
        w32(&mut d, pl + 0xc, 2);
        for (k, x) in [8.0f32, 1.0, 4.0].iter().enumerate() {
            w32(&mut d, pl + 0x10 + 4 * k, x.to_bits());
        }
        w32(&mut d, pl + 0x1c, 0);
        d[ps] = 1;
        d[ps + 4] = 5;
        w16(&mut d, ps + 6, 0x80);
        d[pm] = 0;
        d[pm + 1] = 1;
        w16(&mut d, pe, 0x0004);
        w16(&mut d, pe + 2, 0x0201);
        d
    }

    #[test]
    fn header_tables_triangles_and_query() {
        let d = synthetic();
        let r = Reader { data: &d, metadata: 0 };
        let t = header(&r, 0, Some(0xe0)).unwrap();
        assert_eq!((t.version, t.vertices.len(), t.quads.len(), t.nodes.len(), t.leaves.len()), (4, 5, 2, 1, 1));
        assert_eq!(t.surface(1), Some(Surface { class: 5, mask: 0x80 }));
        assert_eq!(t.quad_bounds(&t.quads[0]), ([0.0, 0.0, 0.0], [4.0, 0.0, 4.0]));
        assert_eq!(t.quad_bounds(&t.quads[1]), ([0.0, 0.0, 0.0], [8.0, 1.0, 4.0]));
        // Quad 0 is one triangle (v2, v1, v0); quad 1 two: (v2, v1, v0), (v0, v3, v2) with owner | 0x20000.
        let a = t.triangles(0);
        assert_eq!(a.len(), 1);
        assert_eq!(a[0].vertices, [verts(2), verts(1), verts(0)]);
        assert_eq!((a[0].owner, a[0].edge_bits), (0, 0x04));
        let b = t.triangles(1);
        assert_eq!(b.iter().map(|x| (x.owner, x.edge_bits)).collect::<Vec<_>>(), vec![(1, 0x01), (0x20001, 0x02)]);
        assert_eq!(b[1].vertices, [verts(1), verts(2), verts(3)]);
        // Query: both quads; the masked one (word 0x80) drops out under a mask sharing the bit.
        assert_eq!(t.query([1.0, -1.0, 1.0], [2.0, 2.0, 2.0], 0), vec![0, 1]);
        assert_eq!(t.query([1.0, -1.0, 1.0], [2.0, 2.0, 2.0], 0xff), vec![0]);
        assert_eq!(t.query([5.0, -1.0, 1.0], [6.0, 2.0, 2.0], 0), vec![1]);
        assert_eq!(t.dfs_order(), vec![0, 1]);
    }

    fn verts(i: usize) -> [f32; 3] {
        [[0.0f32, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 0.0, 4.0], [4.0, 1.0, 4.0], [8.0, 0.0, 0.0]][i]
    }
}
