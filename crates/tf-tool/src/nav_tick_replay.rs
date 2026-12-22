//! `nav-tick-replay <native-nav-tick-oracle.json>`: tf_core::nav::relocate_native and tf_core::nav::follow against
//! the AI-4 whole-tick oracle (research/notes/native_nav_tick_oracle.py: the game's own relocation 0x54b730 and
//! mode-1 follower 0x545410 under Unicorn on synthetic networks). The port's state is re-synchronised from the
//! game's before every call, so each relocation and each follower step is compared on its own: link, side, t,
//! lateral, on-link / settled bits, cursor; then link, side, t, lateral, route target, gate points, the
//! PathBlocked / not-allowed / steer-point bits, the steer point and the stop radius (bit for bit).
use anyhow::{Context, Result, anyhow};
use tf_core::glam::Vec3;
use tf_core::nav::{Bands, NavGoal, NavState, follow, relocate_native};
use tf_formats::ai2::{Link, Network, Node};

fn fb(v: &serde_json::Value) -> f32 {
    f32::from_bits(v.as_u64().unwrap_or(0x7fc0_0000) as u32)
}
fn ff(v: &serde_json::Value) -> f32 {
    v.as_f64().unwrap_or(f64::NAN) as f32
}
fn u(v: &serde_json::Value) -> u64 {
    v.as_u64().unwrap_or(0)
}
fn v3(v: &serde_json::Value) -> Vec3 {
    Vec3::new(fb(&v[0]), fb(&v[1]), fb(&v[2]))
}
fn opt16(v: &serde_json::Value) -> Option<u16> {
    v.as_u64().map(|x| x as u16)
}

fn network(g: &serde_json::Value) -> Result<Network> {
    let links: Vec<Link> = g["links"]
        .as_array()
        .ok_or_else(|| anyhow!("links"))?
        .iter()
        .map(|l| Link {
            a: u(&l["a"]) as u8,
            b: u(&l["b"]) as u8,
            dir: [u(&l["dir"][0]) as u32 as i32, u(&l["dir"][1]) as u32 as i32],
            yaw: u(&l["yaw"]) as u16,
            types: 0,
            cost: ff(&l["cost"]),
            length: ff(&l["length"]),
        })
        .collect();
    let nodes: Vec<Node> = g["nodes"]
        .as_array()
        .ok_or_else(|| anyhow!("nodes"))?
        .iter()
        .map(|n| {
            let ls: Vec<u16> = n["links"].as_array().map(|a| a.iter().map(|x| u(x) as u16).collect()).unwrap_or_default();
            Node {
                name: None,
                position: [ff(&n["pos"][0]), ff(&n["pos"][1]), ff(&n["pos"][2])],
                radius: ff(&n["r"]),
                y_min: ff(&n["ymin"]),
                y_max: ff(&n["ymax"]),
                link_count: ls.len() as u8,
                bytes: [0; 3],
                word: 0,
                byte_30: 0xff,
                object: None,
                links: ls,
                mask: 0,
                mask_clear: 0,
            }
        })
        .collect();
    let route: Vec<u8> = g["route"].as_array().ok_or_else(|| anyhow!("route"))?.iter().flat_map(|r| r.as_array().into_iter().flatten().map(|x| u(x) as u8)).collect();
    Ok(Network { name: "oracle".into(), byte_11: 0, links, nodes, route, zones: 0, extra: vec![] })
}

/// The port state as the game left it in a row (`r`: a follower row; `rel`: its relocation snapshot).
fn load(st: &mut NavState, link: &serde_json::Value, side: &serde_json::Value, f15e: &serde_json::Value, t: &serde_json::Value, lat: &serde_json::Value) {
    st.link = opt16(link);
    st.side = u(side) as u8;
    let f = u(f15e);
    st.on_link = f & 1 != 0;
    st.settled = f & 4 != 0;
    st.t = fb(t);
    st.lateral = fb(lat);
}

pub fn run(path: &str) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: serde_json::Value = serde_json::from_str(&text)?;
    let (mut reloc_n, mut reloc_ok, mut follow_n, mut follow_ok) = (0usize, 0usize, 0usize, 0usize);
    let mut firsts: Vec<String> = Vec::new();
    let mut fields: std::collections::BTreeMap<&'static str, usize> = Default::default();
    for (si, s) in d["scenarios"].as_array().ok_or_else(|| anyhow!("no scenarios"))?.iter().enumerate() {
        let net = network(&s["network"])?;
        let (lb, nb) = (u(&s["links_base"]), u(&s["nodes_base"]));
        let own = fb(&s["own"]);
        let goal = NavGoal { pos: v3(&s["goal"]), net: None, r1: fb(&s["r1"]), r2: fb(&s["r2"]), link: opt16(&s["goal_link"]), t: fb(&s["goal_t"]) };
        let mut st = NavState { allowed: u(&s["allowed"]) as u32, ..NavState::default() };
        let mut prev: Option<&serde_json::Value> = None;
        for (ti, r) in s["ticks"].as_array().ok_or_else(|| anyhow!("no ticks"))?.iter().enumerate() {
            let actor = v3(&r["actor"]);
            if let Some(p) = prev {
                load(&mut st, &p["link"], &p["side"], &p["f15e"], &p["t"], &p["lat"]);
                st.cursor = usize::from(u(&p["reloc"]["cursor"]) as u16);
            }
            // Relocation 0x54b730.
            relocate_native(&net, &mut st, actor, own, 1, Bands::Native);
            let rel = &r["reloc"];
            let mut bad: Vec<&'static str> = Vec::new();
            if st.link != opt16(&rel["link"]) { bad.push("reloc.link") }
            if st.link.is_some() && u64::from(st.side) != u(&rel["side"]) { bad.push("reloc.side") }
            if st.on_link != (u(&rel["f15e"]) & 1 != 0) { bad.push("reloc.on_link") }
            if st.settled != (u(&rel["f15e"]) & 4 != 0) { bad.push("reloc.settled") }
            if st.link.is_some() && (st.t.to_bits() != u(&rel["t"]) as u32 || st.lateral.to_bits() != u(&rel["lat"]) as u32) { bad.push("reloc.t_lat") }
            if st.cursor as u64 != u(&rel["cursor"]) { bad.push("reloc.cursor") }
            reloc_n += 1;
            if bad.is_empty() { reloc_ok += 1 } else {
                for b in &bad { *fields.entry(b).or_default() += 1 }
                if bad.iter().any(|b| fields.get(b).copied().unwrap_or(0) <= 2) { firsts.push(format!("s{si} t{ti} relocation {bad:?}: port link {:?} side {} on {} settled {} cursor {} vs {}", st.link, st.side, st.on_link, st.settled, st.cursor, rel)) }
            }
            // Follower 0x545410 from the game's post-relocation state.
            load(&mut st, &rel["link"], &rel["side"], &rel["f15e"], &rel["t"], &rel["lat"]);
            if let Some(p) = prev {
                st.target = p["target"].as_u64().map(|x| x as u8);
                let gp = (u(&p["gate_pair"][0]), u(&p["gate_pair"][1]));
                st.gate_pair = (gp.0 != 0).then(|| (((gp.0 - lb) / 0x24) as u16, ((gp.1 - lb) / 0x24) as u16));
                let fl = u(&p["flags"]);
                let g = |k: usize| Vec3::new(f32::from_bits(u(&p["gates"][k][0]) as u32), f32::from_bits(u(&p["gates"][k][1]) as u32), f32::from_bits(u(&p["gates"][k][2]) as u32));
                st.gates = [(fl & 0x20 != 0).then(|| g(0)), (fl & 0x40 != 0).then(|| g(1))];
            }
            let (steer, stop) = follow(&net, &mut st, &goal, actor, own, Bands::Native);
            let mut bad: Vec<&'static str> = Vec::new();
            if st.link != opt16(&r["link"]) { bad.push("link") }
            if st.link.is_some() && u64::from(st.side) != u(&r["side"]) { bad.push("side") }
            if st.link.is_some() && (st.t.to_bits() != u(&r["t"]) as u32 || st.lateral.to_bits() != u(&r["lat"]) as u32) { bad.push("t_lat") }
            if st.target.map(u64::from) != r["target"].as_u64() && r["target"].as_u64().map_or(false, |x| x < 255) { bad.push("target") }
            let fl = u(&r["flags"]) as u32;
            for (bit, name) in [(0x40_0000u32, "path_blocked"), (0x20_0000, "not_allowed"), (0x8_0000, "steer_point")] {
                if (st.flags & bit != 0) != (fl & bit != 0) { bad.push(name) }
            }
            for (k, bit) in [(0usize, 0x20u32), (1, 0x40)] {
                let want = (fl & bit != 0).then(|| (u(&r["gates"][k][0]) as u32, u(&r["gates"][k][1]) as u32, u(&r["gates"][k][2]) as u32));
                let got = st.gates[k].map(|v| (v.x.to_bits(), v.y.to_bits(), v.z.to_bits()));
                if want != got { bad.push(if k == 0 { "gate1" } else { "gate2" }) }
            }
            let sw = v3(&r["steer"]);
            if steer.x.to_bits() != sw.x.to_bits() || steer.y.to_bits() != sw.y.to_bits() || steer.z.to_bits() != sw.z.to_bits() { bad.push("steer") }
            if stop.to_bits() != u(&r["stop"]) as u32 { bad.push("stop") }
            follow_n += 1;
            if bad.is_empty() { follow_ok += 1 } else {
                for b in &bad { *fields.entry(b).or_default() += 1 }
                if bad.iter().any(|b| fields.get(b).copied().unwrap_or(0) <= 2) { firsts.push(format!("s{si} t{ti} follow {bad:?}: port link {:?} side {} target {:?} flags {:#x} steer {steer:?} stop {stop} | game link {} side {} target {} flags {:#x} steer {sw:?} stop {}", st.link, st.side, st.target, st.flags, r["link"], r["side"], r["target"], fl, f32::from_bits(u(&r["stop"]) as u32))) }
            }
            prev = Some(r);
        }
        let _ = nb;
    }
    for f in &firsts { println!("  {f}") }
    println!("  mismatching fields: {fields:?}");
    let passed = reloc_ok == reloc_n && follow_ok == follow_n && follow_n > 0;
    println!("NAV-TICK-REPLAY passed={passed} relocations={reloc_n} exact={reloc_ok} follower_steps={follow_n} exact={follow_ok}");
    if !passed { anyhow::bail!("nav tick replay mismatch") }
    Ok(())
}
