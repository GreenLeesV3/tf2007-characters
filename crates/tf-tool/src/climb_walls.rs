//! `climb-walls SCENE X Z [MAX_DIST]`: a survey of climbable wall faces for live vault checks (MOVE-1). Climbing
//! needs terrain class 5 ("Building", tf_core::climb::TERRAIN_BUILDING) under every probe ray; a vault needs a top
//! to stand on. For each steep class-5 triangle (|n.y| < 0.2) its centroid is tested: the ground 2 m in front (out
//! along the normal) and the surface 1.5 m behind its top edge (a vertical ray from 30 m above the top), and the face
//! is kept when the front is level ground, the behind surface is a flat top (n.y > 0.9) between 3 and 16 m above
//! the front ground and no higher than the face top + 0.5 (an open roof edge, not a wall under an overhang).
//! Prints the nearest candidates to (X, Z) (native frame): face point, outward normal, ground, top. A measuring
//! tool for picking a live route, not a port of a native query.
use anyhow::{Context, Result};
use tf_core::glam::Vec3;
use tf_source::GameSource;

pub fn run(source: &GameSource, scene: &str, a: &[String]) -> Result<()> {
    anyhow::ensure!(a.len() >= 2, "climb-walls SCENE X Z [MAX_DIST]");
    let x0: f32 = a[0].parse().context("X")?;
    let z0: f32 = a[1].parse().context("Z")?;
    let max_d: f32 = a.get(2).map(|s| s.parse()).transpose().context("MAX_DIST")?.unwrap_or(400.0);
    let w = super::terrain_replay::world(source, scene)?;
    let cell = 8.0f32;
    let mut bins: std::collections::HashMap<(i32, i32), Vec<usize>> = std::collections::HashMap::new();
    for (i, t) in w.triangles.iter().enumerate() {
        let (lx, hx) = t.vertices.iter().fold((f32::MAX, f32::MIN), |(l, h), v| (l.min(v.x), h.max(v.x)));
        let (lz, hz) = t.vertices.iter().fold((f32::MAX, f32::MIN), |(l, h), v| (l.min(v.z), h.max(v.z)));
        for bx in (lx / cell).floor() as i32..=(hx / cell).floor() as i32 {
            for bz in (lz / cell).floor() as i32..=(hz / cell).floor() as i32 {
                bins.entry((bx, bz)).or_default().push(i);
            }
        }
    }
    // Highest surface below `from_y` on the vertical line through (x, z): (y, n.y, class).
    let down = |x: f32, z: f32, from_y: f32| -> Option<(f32, f32, u8)> {
        let o = Vec3::new(x, from_y, z);
        let mut best: Option<(f32, f32, u8)> = None;
        for &i in bins.get(&((x / cell).floor() as i32, (z / cell).floor() as i32))? {
            let [p0, p1, p2] = w.triangles[i].vertices;
            let (e1, e2) = (p1 - p0, p2 - p0);
            let n = e1.cross(e2);
            if n.y.abs() < 1e-6 {
                continue;
            }
            // Barycentric test in x/z, then the plane height.
            let d = e1.x * e2.z - e1.z * e2.x;
            if d.abs() < 1e-9 {
                continue;
            }
            let (sx, sz) = (x - p0.x, z - p0.z);
            let u = (sx * e2.z - sz * e2.x) / d;
            let v = (e1.x * sz - e1.z * sx) / d;
            if u < 0.0 || v < 0.0 || u + v > 1.0 {
                continue;
            }
            let y = p0.y + u * e1.y + v * e2.y;
            if y <= o.y && best.is_none_or(|b| y > b.0) {
                best = Some((y, (n / n.length()).y.abs(), w.class(i).unwrap_or(0)));
            }
        }
        best
    };
    let mut out = Vec::new();
    for (i, t) in w.triangles.iter().enumerate() {
        if w.class(i) != Some(tf_core::climb::TERRAIN_BUILDING as u8) {
            continue;
        }
        let [p0, p1, p2] = t.vertices;
        let n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
        if n.y.abs() >= 0.2 || n == Vec3::ZERO {
            continue;
        }
        let c = (p0 + p1 + p2) / 3.0;
        let dist = ((c.x - x0).powi(2) + (c.z - z0).powi(2)).sqrt();
        if dist > max_d {
            continue;
        }
        let top = p0.y.max(p1.y).max(p2.y);
        // Outward = the side where the ground is lower; try both orientations.
        for s in [1.0f32, -1.0] {
            let out_n = Vec3::new(n.x, 0.0, n.z).normalize_or_zero() * s;
            let f = c + out_n * 2.0;
            let b = c - out_n * 1.5;
            let Some((g, gny, _)) = down(f.x, f.z, top + 30.0) else { continue };
            let Some((r, rny, rclass)) = down(b.x, b.z, top + 30.0) else { continue };
            if gny > 0.95 && rny > 0.9 && (3.0..=16.0).contains(&(r - g)) && r <= top + 0.5 && g < c.y {
                out.push((dist, c, out_n, g, r, rclass));
            }
        }
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    println!("scene {scene}: {} climbable faces with a reachable top within {max_d} of ({x0}, {z0})", out.len());
    let mut shown: Vec<Vec3> = Vec::new();
    for (d, c, n, g, r, rc) in out {
        if shown.iter().any(|s| s.distance(c) < 6.0) {
            continue;
        }
        shown.push(c);
        println!(
            "dist {d:6.1}  face ({:.1}, {:.1}, {:.1})  out ({:+.2}, {:+.2})  ground {g:.2}  top {r:.2} (class {rc})  rise {:.2}",
            c.x, c.y, c.z, n.x, n.z, r - g
        );
        if shown.len() >= 25 {
            break;
        }
    }
    Ok(())
}
