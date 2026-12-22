//! A lookup grid over the ground plane for triangle lists a host supplies. The original's level meshes carry their
//! own kd trees; a host's list has none, and scanning every triangle per query is too slow for a real level.
//! Only the candidate search is new: callers still test each box, in list order, so results equal the full scan.
use std::collections::HashMap;

/// Triangles covering more cells than this are tested on every query.
const LARGE: i64 = 256;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Grid {
    cell: f32,
    cells: HashMap<(i32, i32), Vec<u32>>,
    large: Vec<u32>,
    count: u32,
}

impl Grid {
    /// `boxes`: every triangle's (minimum, maximum) as x, y, z.
    pub fn build(boxes: impl Iterator<Item = ([f32; 3], [f32; 3])>, cell: f32) -> Self {
        let mut g = Self { cell, ..Self::default() };
        for (i, (lo, hi)) in boxes.enumerate() {
            let i = i as u32;
            g.count += 1;
            let (x0, z0, x1, z1) = g.span(lo, hi);
            if (i64::from(x1) - i64::from(x0) + 1) * (i64::from(z1) - i64::from(z0) + 1) > LARGE {
                g.large.push(i);
                continue;
            }
            for x in x0..=x1 {
                for z in z0..=z1 {
                    g.cells.entry((x, z)).or_default().push(i);
                }
            }
        }
        g
    }

    pub fn len(&self) -> usize {
        self.count as usize
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    fn span(&self, lo: [f32; 3], hi: [f32; 3]) -> (i32, i32, i32, i32) {
        let c = |v: f32| (v / self.cell).floor() as i32;
        (c(lo[0]), c(lo[2]), c(hi[0]), c(hi[2]))
    }

    /// Every triangle whose cells touch the box, ascending and without repeats (a superset of the overlaps).
    pub fn candidates(&self, lo: [f32; 3], hi: [f32; 3]) -> Vec<u32> {
        let (x0, z0, x1, z1) = self.span(lo, hi);
        if (i64::from(x1) - i64::from(x0) + 1).saturating_mul(i64::from(z1) - i64::from(z0) + 1) > self.cells.len() as i64 + LARGE {
            return (0..self.count).collect();
        }
        let mut out = self.large.clone();
        for x in x0..=x1 {
            for z in z0..=z1 {
                out.extend(self.cells.get(&(x, z)).into_iter().flatten());
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_grid_query_never_misses_an_overlap() {
        let mut seed = 7u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / 16_777_216.0
        };
        let boxes: Vec<_> = (0..2000)
            .map(|i| {
                let size = if i % 97 == 0 { 900.0 } else { 12.0 };
                let lo = [rnd() * 800.0 - 400.0, rnd() * 40.0, rnd() * 800.0 - 400.0];
                (lo, [lo[0] + rnd() * size, lo[1] + rnd() * 9.0, lo[2] + rnd() * size])
            })
            .collect();
        let g = Grid::build(boxes.iter().copied(), 8.0);
        assert!(!g.large.is_empty());
        let hits = |c: &[u32], lo: [f32; 3], hi: [f32; 3]| -> Vec<u32> {
            c.iter().copied().filter(|&i| (0..3).all(|k| boxes[i as usize].0[k] <= hi[k] && boxes[i as usize].1[k] >= lo[k])).collect()
        };
        let all: Vec<u32> = (0..2000).collect();
        let mut found = 0;
        for _ in 0..500 {
            let lo = [rnd() * 900.0 - 450.0, rnd() * 40.0, rnd() * 900.0 - 450.0];
            let hi = [lo[0] + rnd() * 30.0, lo[1] + 5.0, lo[2] + rnd() * 30.0];
            let c = hits(&g.candidates(lo, hi), lo, hi);
            assert_eq!(c, hits(&all, lo, hi));
            found += c.len();
        }
        assert!(found > 500, "the query boxes hit too little to prove anything: {found}");
    }
}
