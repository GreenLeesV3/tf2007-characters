//! `static-sweep-replay <native-static-sweep.json>`: tf_core::sweep::static_sweep against the CAM-2 emulator run of
//! the game's own static-world sweep 0x635f80 -> 0x62c950 -> 0x638d60 -> 0x631320
//! (research/notes/native_static_sweep_oracle.py, camera.md "CAM-2 static sweep gather and ties (2026-12-02)").
//! Each world is rebuilt from the report's KdTerrain tables the way the port hosts a level (StaticWorld::from_kd_placed:
//! the report's insert order, local matrices from the +0x40 words with the port's own inverse), then every sweep runs
//! with its mode and mask. Compared by bits: the swept box, the shape (mesh) order, per mesh the test list and every
//! accepted travel, the per-mesh winner, and the output: hit flag, t, point xyz, normal xyz (w 1.0) and the winner's
//! surface (mesh, surface index). Not compared: hit+0x1c and hit+0x30 (undefined words, camera.md rule 8).
//! Also checked: the static AABB tree of every world, the port's 0x6144a0 inverse against the native +0x80 words.
use std::collections::BTreeMap;
use std::sync::Arc;

use anyhow::{Context, Result, anyhow};
use serde_json::Value;
use tf_core::glam::Vec3;
use tf_core::solver::{KdMesh, StaticWorld};
use tf_core::static_tree::{LocalMatrix, StaticTree, TreeNode};
use tf_formats::nu20::kd_terrain::{KdLeaf, KdNode, KdTerrain, Quad, Surface};

fn word(v: &Value) -> u32 {
    let s = v.as_str().unwrap_or("7fc00000");
    u32::from_str_radix(s.trim_start_matches("0x"), 16).unwrap_or(0x7fc0_0000)
}

fn bits(v: &Value) -> f32 {
    f32::from_bits(word(v))
}

fn arr3(v: &Value) -> [f32; 3] {
    [bits(&v[0]), bits(&v[1]), bits(&v[2])]
}

fn v3(v: &Value) -> Vec3 {
    Vec3::from_array(arr3(v))
}

fn usize_of(v: &Value) -> usize {
    v.as_u64().unwrap_or(u64::MAX) as usize
}

/// One report mesh as a KdTerrain (vertices recovered from the emitted triangles: half 0 = (q2, q1, q0), half 1 =
/// (q0, q3, q2)).
fn terrain(m: &Value) -> Result<KdTerrain> {
    let quads_v = m["quads"].as_array().ok_or_else(|| anyhow!("mesh without quads"))?;
    let mut quads = Vec::new();
    let mut quad_surface = Vec::new();
    let mut edges = Vec::new();
    let mut nv = 0usize;
    for q in quads_v {
        let v: Vec<u16> = q["v"].as_array().map(|a| a.iter().map(|x| x.as_u64().unwrap_or(0) as u16).collect()).unwrap_or_default();
        if v.len() != 4 {
            return Err(anyhow!("quad without 4 vertices"));
        }
        nv = nv.max(usize::from(*v.iter().max().unwrap_or(&0)) + 1);
        quads.push(Quad { v: [v[0], v[1], v[2], v[3]], bounds: word(&q["bounds_word"]) as u16 });
        quad_surface.push(q["surface"].as_u64().unwrap_or(0) as u8);
        edges.push(word(&q["edge_word"]) as u16);
    }
    let mut vertices: Vec<Option<[f32; 3]>> = vec![None; nv];
    for t in m["triangles"].as_array().ok_or_else(|| anyhow!("mesh without triangles"))? {
        let q = quads[usize_of(&t["quad"])];
        let slots = if t["half"].as_u64() == Some(0) { [2, 1, 0] } else { [0, 3, 2] };
        for (k, s) in slots.into_iter().enumerate() {
            let p = arr3(&t["v"][k]);
            let slot = &mut vertices[usize::from(q.v[s])];
            if slot.is_some_and(|o| o.map(f32::to_bits) != p.map(f32::to_bits)) {
                return Err(anyhow!("vertex {} disagrees between triangles", q.v[s]));
            }
            *slot = Some(p);
        }
    }
    let vertices = vertices.into_iter().enumerate().map(|(i, v)| v.ok_or_else(|| anyhow!("vertex {i} not recovered"))).collect::<Result<Vec<_>>>()?;
    let nodes = m["kd_nodes"]
        .as_array()
        .ok_or_else(|| anyhow!("no kd nodes"))?
        .iter()
        .map(|n| KdNode { far_max: bits(&n["far_max"]), near_min: bits(&n["near_min"]), child: n["far_or_leaf"].as_u64().unwrap_or(0) as u16, axis: n["axis"].as_u64().unwrap_or(3) as u8 })
        .collect();
    let leaves = m["leaves"]
        .as_array()
        .ok_or_else(|| anyhow!("no leaves"))?
        .iter()
        .map(|l| KdLeaf { min: arr3(&l["min"]), max: arr3(&l["max"]), first: l["first"].as_u64().unwrap_or(0) as u32, count: l["count"].as_u64().unwrap_or(0) as u32 })
        .collect();
    let surfaces = m["surfaces"]
        .as_array()
        .ok_or_else(|| anyhow!("no surfaces"))?
        .iter()
        .map(|s| Surface { class: s["class"].as_u64().unwrap_or(0) as u8, mask: word(&s["word"]) as u16 })
        .collect();
    Ok(KdTerrain { version: 4, vertices, quads, nodes, leaves, surfaces, quad_surface, edges })
}

/// The port's tree in the report's form, compared by structure and box bits.
fn tree_equal(t: &StaticTree, n: usize, r: &Value) -> bool {
    let node: &TreeNode = &t.nodes[n];
    let boxes = node.lo.map(f32::to_bits) == arr3(&r["min"]).map(f32::to_bits) && node.hi.map(f32::to_bits) == arr3(&r["max"]).map(f32::to_bits);
    match (node.mesh, node.child_28, node.child_2c) {
        (Some(m), ..) => boxes && r["mesh"].as_u64() == Some(m as u64),
        (None, Some(a), Some(b)) => boxes && r.get("mesh").is_none() && tree_equal(t, a, &r["child_28"]) && tree_equal(t, b, &r["child_2c"]),
        _ => false,
    }
}

struct World {
    world: StaticWorld,
    /// First world-triangle index of each mesh.
    base: Vec<usize>,
    /// Surface index per (mesh, triangle).
    surface: Vec<Vec<u64>>,
}

impl World {
    fn local(&self, i: usize) -> (usize, usize) {
        let mesh = self.base.iter().rposition(|b| *b <= i).unwrap_or(0);
        (mesh, i - self.base[mesh])
    }
}

#[derive(Default)]
struct Family {
    sweeps: usize,
    exact: usize,
    hits: usize,
}

pub fn run(path: &str, query_path: Option<&str>) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: Value = serde_json::from_str(&text)?;
    let worlds_v = d["worlds"].as_object().ok_or_else(|| anyhow!("no worlds"))?;
    let (mut trees_ok, mut inverses, mut inverses_ok) = (0usize, 0usize, 0usize);
    let mut problems = Vec::new();
    let mut worlds = BTreeMap::new();
    for (name, w) in worlds_v {
        let mut meshes = Vec::new();
        let (mut base, mut surface) = (Vec::new(), Vec::new());
        let mut count = 0usize;
        for (i, m) in w["meshes"].as_array().ok_or_else(|| anyhow!("{name}: no meshes"))?.iter().enumerate() {
            let terrain = terrain(m).with_context(|| format!("world {name} mesh {i}"))?;
            let matrix = w["matrices"].get(i.to_string()).map(|mv| {
                let m: [f32; 16] = std::array::from_fn(|k| bits(&mv["m"][k]));
                let lm = LocalMatrix::new(m);
                inverses += 1;
                if (0..16).all(|k| lm.inverse[k].to_bits() == word(&mv["inverse"][k])) {
                    inverses_ok += 1;
                } else {
                    problems.push(format!("{name} mesh {i}: inverse differs from the native +0x80 words"));
                }
                lm
            });
            let tris = m["triangles"].as_array().map_or(0, Vec::len);
            base.push(count);
            count += tris;
            surface.push(m["triangles"].as_array().map(|a| a.iter().map(|t| t["surface"].as_u64().unwrap_or(0)).collect()).unwrap_or_default());
            meshes.push(KdMesh { terrain: Arc::new(terrain), matrix });
        }
        let insert: Vec<usize> = w["insert"].as_array().map(|a| a.iter().map(usize_of).collect()).unwrap_or_default();
        let world = StaticWorld::from_kd_placed(meshes, &insert, 0);
        if world.triangles.len() != count {
            return Err(anyhow!("{name}: {} triangles hosted, {count} in the report", world.triangles.len()));
        }
        if world.tree.root.is_some_and(|r| tree_equal(&world.tree, r, &w["tree"])) {
            trees_ok += 1;
        } else {
            problems.push(format!("{name}: static AABB tree differs"));
        }
        worlds.insert(name.clone(), World { world, base, surface });
    }

    let sweeps = d["sweeps"].as_array().ok_or_else(|| anyhow!("no sweeps"))?;
    let mut families: BTreeMap<String, Family> = BTreeMap::new();
    let mut failures = Vec::new();
    for s in sweeps {
        let name = s["name"].as_str().unwrap_or("?");
        let w = worlds.get(s["world"].as_str().unwrap_or("")).ok_or_else(|| anyhow!("{name}: unknown world"))?;
        let i = &s["input"];
        let (origin, dir, len, r) = (v3(&i["origin"]), v3(&i["dir"]), bits(&i["len"]), bits(&i["radius"]));
        let mode = i["mode"].as_u64().unwrap_or(2) as u32;
        let mask = word(&i["mask"]) as u16;
        let mut trace = tf_core::sweep::StaticTrace::default();
        let hit = tf_core::sweep::static_sweep(&w.world, origin, dir, len, r, mode, mask, 1, Some(&mut trace));
        let mut issues: Vec<String> = Vec::new();
        if trace.lo.to_array().map(f32::to_bits) != arr3(&s["box"]["min"]).map(f32::to_bits) || trace.hi.to_array().map(f32::to_bits) != arr3(&s["box"]["max"]).map(f32::to_bits) {
            issues.push("box".into());
        }
        let shapes = s["shapes"].as_array().cloned().unwrap_or_default();
        let port_order: Vec<Option<usize>> = trace.shapes.iter().map(|t| t.mesh).collect();
        let native_order: Vec<Option<usize>> = shapes.iter().map(|x| Some(usize_of(&x["mesh"]))).collect();
        if port_order != native_order {
            issues.push(format!("shape order port {port_order:?} native {native_order:?}"));
        }
        for (pt, ns) in trace.shapes.iter().zip(&shapes) {
            let mesh = usize_of(&ns["mesh"]);
            let list: Vec<usize> = pt.tests.iter().map(|(i, _)| w.local(*i).1).collect();
            let nlist: Vec<usize> = ns["list"].as_array().map(|a| a.iter().map(usize_of).collect()).unwrap_or_default();
            if list != nlist {
                issues.push(format!("mesh {mesh} list port {list:?} native {nlist:?}"));
                continue;
            }
            for ((tri, t), nt) in pt.tests.iter().zip(ns["tests"].as_array().into_iter().flatten()) {
                let al = nt["al"].as_u64() == Some(1);
                let same = match t {
                    Some(t) => al && t.to_bits() == word(&nt["t"]),
                    None => !al,
                };
                if !same {
                    issues.push(format!("mesh {mesh} tri {} port {t:?} native al {al} t {}", w.local(*tri).1, nt["t"]));
                }
            }
            let best = pt.best.map(|b| w.local(b).1);
            if best.map(|b| b as u64) != ns["best"].as_u64() {
                issues.push(format!("mesh {mesh} best port {best:?} native {}", ns["best"]));
            }
        }
        let o = &s["output"];
        let al = o["ret_al"].as_u64() == Some(1);
        match (&hit, al) {
            (None, false) => {}
            (Some(h), true) => {
                if h.t.to_bits() != word(&o["t"]) {
                    issues.push(format!("t port {:08x} native {}", h.t.to_bits(), o["t"]));
                }
                if (0..3).any(|k| h.point[k].to_bits() != word(&o["point"][k])) {
                    issues.push(format!("point port {:?} native {}", h.point.to_array().map(f32::to_bits), o["point"]));
                }
                if (0..3).any(|k| h.normal[k].to_bits() != word(&o["normal"][k])) || word(&o["normal"][3]) != 1.0f32.to_bits() {
                    issues.push(format!("normal port {:?} native {}", h.normal.to_array().map(f32::to_bits), o["normal"]));
                }
                let (mesh, tri) = w.local(h.triangle);
                let port_surface = (mesh as u64, w.surface[mesh][tri]);
                let native_surface = (o["surface"]["mesh"].as_u64().unwrap_or(u64::MAX), o["surface"]["surface"].as_u64().unwrap_or(u64::MAX));
                if port_surface != native_surface {
                    issues.push(format!("surface port {port_surface:?} native {native_surface:?}"));
                }
            }
            (h, al) => issues.push(format!("hit port {} native al {al}", h.is_some())),
        }
        let fam = families.entry(s["family"].as_str().unwrap_or("?").to_string()).or_default();
        fam.sweeps += 1;
        fam.hits += usize::from(al);
        if issues.is_empty() {
            fam.exact += 1;
        } else {
            failures.push(format!("{} {name}: {}", s["id"], issues.join("; ")));
        }
    }
    for f in problems.iter().chain(&failures).take(16) {
        println!("FAIL {f}");
    }
    for (name, f) in &families {
        println!("  {name:<20} {:>4} / {:<4} exact  ({} hits)", f.exact, f.sweeps, f.hits);
    }
    let exact: usize = families.values().map(|f| f.exact).sum();
    let passed = failures.is_empty() && problems.is_empty() && !sweeps.is_empty();
    println!(
        "STATIC-SWEEP-REPLAY passed={passed} sweeps={} exact={exact} failures={} trees={trees_ok}/{} inverses={inverses_ok}/{inverses}",
        sweeps.len(),
        failures.len(),
        worlds.len()
    );
    let query_ok = match query_path {
        Some(q) => query_replay(q, &worlds)?,
        None => true,
    };
    if passed && query_ok { Ok(()) } else { Err(anyhow!("{} of {} sweeps differ, {} world problems, queries ok {query_ok}", failures.len(), sweeps.len(), problems.len())) }
}

/// `native-static-query.json` (research/notes/native_static_query_oracle.py, COLL-2): the static world's triangle
/// query 0x6356f0 run natively on the same worlds; StaticWorld::query_masked (the character solver's query) must
/// list the same (mesh, triangle) nodes in the same order.
fn query_replay(path: &str, worlds: &BTreeMap<String, World>) -> Result<bool> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: Value = serde_json::from_str(&text)?;
    let records = d["records"].as_array().ok_or_else(|| anyhow!("no query records"))?;
    let (mut exact, mut nodes, mut multi) = (0usize, 0usize, 0usize);
    let mut failures = Vec::new();
    for r in records {
        let w = worlds.get(r["world"].as_str().unwrap_or("")).ok_or_else(|| anyhow!("query {}: unknown world", r["case"]))?;
        let (lo, hi) = (Vec3::from_array(arr3(&r["box"]["min"])), Vec3::from_array(arr3(&r["box"]["max"])));
        let port: Vec<(usize, usize)> = w.world.query_masked(lo, hi, r["mask"].as_u64().unwrap_or(0) as u16).into_iter().map(|i| w.local(i)).collect();
        let native: Vec<(usize, usize)> = r["collection"]
            .as_array()
            .map(|a| a.iter().map(|n| (usize_of(&n[0]), usize_of(&n[1]))).collect())
            .unwrap_or_default();
        nodes += native.len();
        multi += usize::from(w.world.kd.len() > 1);
        if port == native {
            exact += 1;
        } else {
            failures.push(format!("query {} ({}): port {port:?} native {native:?}", r["case"], r["world"]));
        }
    }
    for f in failures.iter().take(8) {
        println!("FAIL {f}");
    }
    let passed = failures.is_empty() && !records.is_empty();
    println!("STATIC-QUERY-REPLAY passed={passed} queries={} exact={exact} nodes={nodes} multi_mesh={multi}", records.len());
    Ok(passed)
}
