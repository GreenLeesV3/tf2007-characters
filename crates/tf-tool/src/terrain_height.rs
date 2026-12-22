//! `terrain-height SCENE X Z [X Z ...]`: the level ground under live points (COLL-7 rest depth). For each (X, Z),
//! a vertical line through the scene's static kind-5 meshes (the same StaticWorld as `terrain-replay`, character
//! query mask); prints every surface height it crosses (top first) with the face normal's y, so a live body's
//! corners can be compared with the ground below them. Plain Moller-Trumbore in f64 (a measuring tool, not a port
//! of a native query).
use anyhow::{Context, Result, anyhow};
use tf_core::glam::DVec3;
use tf_source::GameSource;

pub fn run(source: &GameSource, scene: &str, coords: &[String]) -> Result<()> {
    if coords.first().map(String::as_str) == Some("--grid") {
        return grid(source, scene, &coords[1..]);
    }
    anyhow::ensure!(!coords.is_empty() && coords.len() % 2 == 0, "need X Z pairs");
    let w = super::terrain_replay::world(source, scene)?;
    println!("scene {scene}: {} triangles", w.triangles.len());
    for pair in coords.chunks(2) {
        let x: f64 = pair[0].parse().with_context(|| pair[0].clone())?;
        let z: f64 = pair[1].parse().with_context(|| pair[1].clone())?;
        let o = DVec3::new(x, 10_000.0, z);
        let d = DVec3::new(0.0, -1.0, 0.0);
        let mut hits: Vec<(f64, f64)> = Vec::new();
        for t in &w.triangles {
            let [a, b, c] = t.vertices.map(|v| v.as_dvec3());
            let (e1, e2) = (b - a, c - a);
            let p = d.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-12 {
                continue;
            }
            let inv = 1.0 / det;
            let s = o - a;
            let u = s.dot(p) * inv;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = s.cross(e1);
            let v = d.dot(q) * inv;
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let dist = e2.dot(q) * inv;
            if dist > 0.0 {
                let n = e1.cross(e2).normalize_or_zero();
                hits.push((o.y - dist, n.y));
            }
        }
        hits.sort_by(|a, b| b.0.total_cmp(&a.0));
        hits.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-6);
        let list: Vec<String> = hits.iter().take(6).map(|(y, ny)| format!("{y:.4} (n.y {ny:+.3})")).collect();
        println!("({x}, {z}): {}", if list.is_empty() { "no ground".to_string() } else { list.join(", ") });
    }
    if coords.is_empty() {
        return Err(anyhow!("no points"));
    }
    Ok(())
}

/// `--grid X0 Z0 X1 Z1 STEP`: the top surface height and normal y at every grid point (CSV on stdout: x,z,y,ny), for
/// finding flat open ground for live runs. Triangles are binned by their x/z bounds first.
fn grid(source: &GameSource, scene: &str, a: &[String]) -> Result<()> {
    anyhow::ensure!(a.len() == 5, "--grid X0 Z0 X1 Z1 STEP");
    let v: Vec<f64> = a.iter().map(|s| s.parse::<f64>().with_context(|| s.clone())).collect::<Result<_>>()?;
    let (x0, z0, x1, z1, step) = (v[0], v[1], v[2], v[3], v[4]);
    anyhow::ensure!(step > 0.0 && x1 > x0 && z1 > z0, "bad grid");
    let w = super::terrain_replay::world(source, scene)?;
    let cell = 8.0;
    let mut bins: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (i, t) in w.triangles.iter().enumerate() {
        let xs = t.vertices.map(|p| f64::from(p.x));
        let zs = t.vertices.map(|p| f64::from(p.z));
        let (lx, hx) = (xs.iter().cloned().fold(f64::MAX, f64::min), xs.iter().cloned().fold(f64::MIN, f64::max));
        let (lz, hz) = (zs.iter().cloned().fold(f64::MAX, f64::min), zs.iter().cloned().fold(f64::MIN, f64::max));
        if hx < x0 || lx > x1 || hz < z0 || lz > z1 {
            continue;
        }
        for bx in (lx / cell).floor() as i64..=(hx / cell).floor() as i64 {
            for bz in (lz / cell).floor() as i64..=(hz / cell).floor() as i64 {
                bins.entry((bx, bz)).or_default().push(i);
            }
        }
    }
    println!("x,z,y,ny");
    let mut z = z0;
    while z <= z1 {
        let mut x = x0;
        while x <= x1 {
            let o = DVec3::new(x, 10_000.0, z);
            let d = DVec3::new(0.0, -1.0, 0.0);
            let mut best: Option<(f64, f64)> = None;
            for &i in bins.get(&((x / cell).floor() as i64, (z / cell).floor() as i64)).map(Vec::as_slice).unwrap_or(&[]) {
                let [a, b, c] = w.triangles[i].vertices.map(|p| p.as_dvec3());
                let (e1, e2) = (b - a, c - a);
                let p = d.cross(e2);
                let det = e1.dot(p);
                if det.abs() < 1e-12 {
                    continue;
                }
                let inv = 1.0 / det;
                let s = o - a;
                let u = s.dot(p) * inv;
                if !(0.0..=1.0).contains(&u) {
                    continue;
                }
                let q = s.cross(e1);
                let vv = d.dot(q) * inv;
                if vv < 0.0 || u + vv > 1.0 {
                    continue;
                }
                let dist = e2.dot(q) * inv;
                if dist > 0.0 && best.is_none_or(|(y, _)| o.y - dist > y) {
                    best = Some((o.y - dist, e1.cross(e2).normalize_or_zero().y.abs()));
                }
            }
            match best {
                Some((y, ny)) => println!("{x:.2},{z:.2},{y:.4},{ny:.4}"),
                None => println!("{x:.2},{z:.2},,"),
            }
            x += step;
        }
        z += step;
    }
    Ok(())
}
