//! `nav-replay <native-nav-oracle.json>`: tf_core::nav::corridor and tf_core::nav::gate_corner against the AI-4
//! emulator oracle (research/notes/native_nav_oracle.py: the game's own 0x541860 and 0x543e00 under Unicorn on
//! synthetic links). Corridor rows compare inside / outside and, inside, t and the lateral offset bit for bit; gate rows
//! compare the valid flag and the corner bit for bit.
use anyhow::{Context, Result, anyhow};
use tf_core::glam::Vec3;
use tf_core::nav::{Bands, corridor, gate_corner};
use tf_formats::ai2::{Link, Network, Node};

fn fb(v: &serde_json::Value) -> f32 {
    f32::from_bits(v.as_u64().unwrap_or(0x7fc0_0000) as u32)
}

fn node(v: &serde_json::Value) -> Node {
    let a = |i: usize| fb(&v[i]);
    Node {
        name: None,
        position: [a(0), a(1), a(2)],
        radius: a(3),
        y_min: a(4),
        y_max: a(5),
        link_count: 1,
        bytes: [0; 3],
        word: 0,
        byte_30: 0xff,
        object: None,
        links: vec![0],
        mask: 0,
        mask_clear: 0,
    }
}

fn net(nodes: Vec<Node>, links: Vec<Link>) -> Network {
    let n = nodes.len();
    Network { name: "oracle".into(), byte_11: 0, links, nodes, route: vec![0xff; n * n], zones: 0, extra: vec![] }
}

pub fn run(path: &str) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: serde_json::Value = serde_json::from_str(&text)?;
    let (mut rows, mut inside_same, mut exact, mut inside) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Vec<String> = Vec::new();
    for r in d["corridor"].as_array().ok_or_else(|| anyhow!("no corridor rows"))? {
        let link = Link { a: 0, b: 1, dir: [0, 0], yaw: r["yaw"].as_u64().unwrap_or(0) as u16, types: 0, cost: 0.0, length: fb(&r["length"]) };
        let n = net(vec![node(&r["nodes"][0]), node(&r["nodes"][1])], vec![link]);
        let p = Vec3::new(fb(&r["p"][0]), fb(&r["p"][1]), fb(&r["p"][2]));
        let got = corridor(&n, 0, p, fb(&r["own"]), Bands::Native);
        let want = r["inside"].as_u64() == Some(1);
        rows += 1;
        if got.is_some() == want {
            inside_same += 1;
            if let Some((t, lat)) = got {
                inside += 1;
                if t.to_bits() == r["t"].as_u64().unwrap_or(0) as u32 && lat.to_bits() == r["lateral"].as_u64().unwrap_or(0) as u32 {
                    exact += 1;
                } else if first.len() < 5 {
                    first.push(format!("t/lateral {:?} vs ({}, {})", got, fb(&r["t"]), fb(&r["lateral"])));
                }
            }
        } else if first.len() < 5 {
            first.push(format!("inside {} vs native {want} at {p:?} own {}", got.is_some(), fb(&r["own"])));
        }
    }
    let (mut gates, mut gate_same, mut gate_exact, mut gate_ok) = (0usize, 0usize, 0usize, 0usize);
    for r in d["gates"].as_array().ok_or_else(|| anyhow!("no gate rows"))? {
        let nodes: Vec<Node> = (0..3).map(|i| node(&r["nodes"][i])).collect();
        let lk = |i: usize| Link { a: 0, b: 0, dir: [0, 0], yaw: r["links"][i][0].as_u64().unwrap_or(0) as u16, types: 0, cost: 0.0, length: fb(&r["links"][i][1]) };
        let n = net(nodes, vec![lk(0), lk(1)]);
        let ang = |i: usize| r["angles"][i].as_i64().unwrap_or(0) as i32;
        let got = gate_corner(&n, fb(&r["own"]), 0, 1, 1, 0, 2, ang(0), ang(1));
        let want = r["ok"].as_u64() == Some(1);
        gates += 1;
        if got.is_some() == want {
            gate_same += 1;
            if let Some(v) = got {
                gate_ok += 1;
                let o = |i: usize| r["out"][i].as_u64().unwrap_or(0) as u32;
                if v.x.to_bits() == o(0) && v.y.to_bits() == o(1) && v.z.to_bits() == o(2) {
                    gate_exact += 1;
                } else if first.len() < 10 {
                    first.push(format!("gate {v:?} vs ({}, {}, {})", f32::from_bits(o(0)), f32::from_bits(o(1)), f32::from_bits(o(2))));
                }
            }
        } else if first.len() < 10 {
            first.push(format!("gate valid {} vs native {want}", got.is_some()));
        }
    }
    for f in &first {
        println!("  {f}");
    }
    let passed = inside_same == rows && gate_same == gates && exact == inside && gate_exact == gate_ok && inside > 0 && gate_ok > 0;
    println!(
        "NAV-REPLAY passed={passed} corridor={rows} inside_agree={inside_same} inside={inside} exact_t_lateral={exact} gates={gates} valid_agree={gate_same} valid={gate_ok} exact_corner={gate_exact}"
    );
    if !passed {
        anyhow::bail!("nav replay mismatch");
    }
    Ok(())
}
