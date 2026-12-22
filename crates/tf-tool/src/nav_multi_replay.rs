//! `nav-multi-replay <native-nav-multi-oracle.json>`: the multi-network navigation of tf_core::nav (NetSet boxes,
//! relocate_set, locate_set, follow_set) against the AI-4 multi-network oracle (research/notes/
//! native_nav_multi_oracle.py: the game's 0x53f260, 0x54b730, 0x541fb0 and 0x545410 with option bits 6 under
//! Unicorn, on synthetic network sets joined by portal groups). Every relocation (the target's with budget 255,
//! the follower's with budget 1) and every follower step starts from the game's state of that moment, so each
//! is compared on its own: network, link, side, t, lateral, on-link / settled bits, cursors; then for the
//! follower the rewritten goal (position, radii, network, link, t), the nearest-node cursor and best node, the
//! route target, the PathBlocked / not-allowed / steer-point bits, the gate points, the steer point and the stop
//! radius, bit for bit.
use anyhow::{Context, Result, anyhow};
use serde_json::Value;
use tf_core::glam::Vec3;
use tf_core::nav::{Bands, NavGoal, NavOob, NavState, NetSet, follow_set, locate_set, relocate_set};
use tf_formats::ai2::{Link, Network, Node};

fn fb(v: &Value) -> f32 {
    f32::from_bits(v.as_u64().unwrap_or(0x7fc0_0000) as u32)
}
fn ff(v: &Value) -> f32 {
    v.as_f64().unwrap_or(f64::NAN) as f32
}
fn u(v: &Value) -> u64 {
    v.as_u64().unwrap_or(0)
}
fn v3(v: &Value) -> Vec3 {
    Vec3::new(fb(&v[0]), fb(&v[1]), fb(&v[2]))
}
fn opt_net(v: &Value) -> Option<usize> {
    v.as_u64().map(|x| x as usize)
}
/// A `[network, index]` pair (link or node) as the index on its network.
fn pair(v: &Value) -> Option<(usize, u16)> {
    Some((v.get(0)?.as_u64()? as usize, v.get(1)?.as_u64()? as u16))
}

fn network(g: &Value) -> Result<Network> {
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
                byte_30: u(&n["portal"]) as u8,
                object: None,
                links: ls,
                mask: 0,
                mask_clear: 0,
            }
        })
        .collect();
    let route: Vec<u8> = g["route"].as_array().ok_or_else(|| anyhow!("route"))?.iter().flat_map(|r| r.as_array().into_iter().flatten().map(|x| u(x) as u8)).collect();
    let extra: Vec<(u8, u16)> = g["portals"].as_array().map(|a| a.iter().map(|p| (u(&p[0]) as u8, u(&p[1]) as u16)).collect()).unwrap_or_default();
    // The name's bytes (the first one is what 0x544fa0 reads past the previous network's portal table).
    let name: String = g["name"].as_array().map(|a| a.iter().map(|b| char::from(u(b) as u8)).collect()).unwrap_or_default();
    Ok(Network { name, byte_11: 0, links, nodes, route, zones: 0, extra })
}

/// The game's block (`+0x150..+0x164`) into the port state.
fn load(st: &mut NavState, b: &Value) {
    st.net = opt_net(&b["net"]);
    st.link = pair(&b["link"]).map(|p| p.1);
    st.side = u(&b["side"]) as u8;
    st.net_cursor = u(&b["b159"]) as u8;
    st.cursor = u(&b["cursor"]) as usize;
    let f = u(&b["f15e"]);
    st.on_link = f & 1 != 0;
    st.settled = f & 4 != 0;
    st.t = fb(&b["t"]);
    st.lateral = fb(&b["lat"]);
}

/// The block fields that differ between the port state and the game's block.
fn block_diff(st: &NavState, b: &Value, tag: &'static [&'static str; 6], bad: &mut Vec<&'static str>) {
    if st.net != opt_net(&b["net"]) {
        bad.push(tag[0]);
    }
    let link = pair(&b["link"]);
    if st.link != link.map(|p| p.1) || link.is_some_and(|p| Some(p.0) != st.net) {
        bad.push(tag[1]);
    }
    if link.is_some() && u64::from(st.side) != u(&b["side"]) {
        bad.push(tag[2]);
    }
    let f = u(&b["f15e"]);
    if st.on_link != (f & 1 != 0) || st.settled != (f & 4 != 0) {
        bad.push(tag[3]);
    }
    if link.is_some() && (st.t.to_bits() != u(&b["t"]) as u32 || st.lateral.to_bits() != u(&b["lat"]) as u32) {
        bad.push(tag[4]);
    }
    if st.cursor as u64 != u(&b["cursor"]) || u64::from(st.net_cursor) != u(&b["b159"]) {
        bad.push(tag[5]);
    }
}

const SPAWN: [&str; 6] = ["spawn.net", "spawn.link", "spawn.side", "spawn.bits", "spawn.t_lat", "spawn.cursors"];
const TREL: [&str; 6] = ["t.net", "t.link", "t.side", "t.bits", "t.t_lat", "t.cursors"];
const FREL: [&str; 6] = ["f.net", "f.link", "f.side", "f.bits", "f.t_lat", "f.cursors"];
const FOL: [&str; 6] = ["follow.net", "follow.link", "follow.side", "follow.bits", "follow.t_lat", "follow.cursors"];

#[derive(Default)]
struct Tally {
    n: usize,
    ok: usize,
}

pub fn run(path: &str) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: Value = serde_json::from_str(&text)?;
    let (mut boxes, mut spawn, mut trel, mut frel, mut fol) = (Tally::default(), Tally::default(), Tally::default(), Tally::default(), Tally::default());
    let mut oob = NavOob::default();
    let mut firsts: Vec<String> = Vec::new();
    let mut fields: std::collections::BTreeMap<&'static str, usize> = Default::default();
    let (mut hops, mut portal_goals) = (0usize, 0usize);
    let note = |si: usize, ti: usize, what: &str, bad: &[&'static str], detail: String, fields: &mut std::collections::BTreeMap<&'static str, usize>, firsts: &mut Vec<String>| {
        for b in bad {
            *fields.entry(b).or_default() += 1;
        }
        if bad.iter().any(|b| fields.get(b).copied().unwrap_or(0) <= 2) {
            firsts.push(format!("s{si} t{ti} {what} {bad:?}: {detail}"));
        }
    };
    for (si, s) in d["scenarios"].as_array().ok_or_else(|| anyhow!("no scenarios"))?.iter().enumerate() {
        let nets: Vec<Network> = s["networks"].as_array().ok_or_else(|| anyhow!("networks"))?.iter().map(network).collect::<Result<_>>()?;
        let groups: Vec<Vec<u8>> = s["groups"].as_array().ok_or_else(|| anyhow!("groups"))?.iter().map(|g| g.as_array().map(|a| a.iter().map(|x| u(x) as u8).collect()).unwrap_or_default()).collect();
        let set = NetSet::new(nets, groups);
        for (k, g) in s["networks"].as_array().unwrap().iter().enumerate() {
            let (lo, hi) = set.aabb[k];
            let got = [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z].map(f32::to_bits);
            boxes.n += 1;
            if (0..6).all(|q| u64::from(got[q]) == u(&g["aabb"][q])) {
                boxes.ok += 1;
            } else {
                note(si, 0, "aabb", &["aabb"], format!("net {k} port {got:x?} game {}", g["aabb"]), &mut fields, &mut firsts);
            }
        }
        let r1 = fb(&s["r1"]);
        let r2 = fb(&s["r2"]);
        let own_t = fb(&s["own"]["T"]);
        let own_f = fb(&s["own"]["F"]);
        // Activation: relocation (budget 255, flag 0), then the locate when it left no network or link.
        for who in ["T", "F"] {
            let sp = &s["spawn"][who];
            let pos = v3(&sp["pos"]);
            let own = if who == "T" { own_t } else { own_f };
            let mut st = NavState { options: 6, ..NavState::default() };
            relocate_set(&set, &mut st, pos, own, 0xff, who == "T", Bands::Native);
            let mut bad = Vec::new();
            block_diff(&st, &sp["reloc"], &SPAWN, &mut bad);
            if st.net.is_none() || st.link.is_none() {
                let mut dist = f32::MAX;
                locate_set(&set, &mut st, pos, 0xffff, Some(&mut dist), Bands::Native);
                if u64::from(dist.to_bits()) != u(&sp["locate_dist"]) {
                    bad.push("spawn.dist");
                }
            } else if !sp["locate_dist"].is_null() {
                bad.push("spawn.dist");
            }
            block_diff(&st, &sp["block"], &SPAWN, &mut bad);
            spawn.n += 1;
            if bad.is_empty() {
                spawn.ok += 1;
            } else {
                note(si, 0, who, &bad, format!("port net {:?} link {:?} side {} cursors {} {} | game {}", st.net, st.link, st.side, st.cursor, st.net_cursor, sp["block"]), &mut fields, &mut firsts);
            }
        }
        let mut t = NavState { options: 6, ..NavState::default() };
        let mut f = NavState { options: 6, ..NavState::default() };
        let mut prev: Option<&Value> = None;
        for (ti, r) in s["ticks"].as_array().ok_or_else(|| anyhow!("no ticks"))?.iter().enumerate() {
            // Target: the player's relocation 0x463f40 (budget 255, flag 1).
            let tp = v3(&r["T"]["pos"]);
            load(&mut t, &r["T"]["before"]);
            relocate_set(&set, &mut t, tp, own_t, 0xff, true, Bands::Native);
            let mut bad = Vec::new();
            block_diff(&t, &r["T"]["after"], &TREL, &mut bad);
            trel.n += 1;
            if bad.is_empty() {
                trel.ok += 1;
            } else {
                note(si, ti, "T reloc", &bad, format!("port net {:?} link {:?} | game {}", t.net, t.link, r["T"]["after"]), &mut fields, &mut firsts);
            }
            // Follower: relocation with budget 1, then 0x545410 from the game's post-relocation state.
            let fr = &r["F"];
            let fp = v3(&fr["pos"]);
            load(&mut f, &fr["before"]);
            f.near_cursor = u(&fr["near_before"][0]) as u8;
            f.near_best = u(&fr["near_before"][1]) as u8;
            relocate_set(&set, &mut f, fp, own_f, 1, true, Bands::Native);
            let mut bad = Vec::new();
            block_diff(&f, &fr["reloc"], &FREL, &mut bad);
            frel.n += 1;
            if bad.is_empty() {
                frel.ok += 1;
            } else {
                note(si, ti, "F reloc", &bad, format!("port net {:?} link {:?} side {} cursors {} {} | game {}", f.net, f.link, f.side, f.cursor, f.net_cursor, fr["reloc"]), &mut fields, &mut firsts);
            }
            load(&mut f, &fr["reloc"]);
            f.target = None;
            f.gate_pair = None;
            f.gate_net = None;
            f.gates = [None; 2];
            if let Some(p) = prev {
                let pf = &p["F"];
                f.target = pair(&pf["target"]).map(|x| x.1 as u8);
                if let (Some(a), Some(b)) = (pair(&pf["gate_pair"][0]), pair(&pf["gate_pair"][1])) {
                    f.gate_pair = Some((a.1, b.1));
                    f.gate_net = Some(a.0);
                }
                let fl = u(&pf["flags"]);
                f.gates = [(fl & 0x20 != 0).then(|| v3(&pf["gates"][0])), (fl & 0x40 != 0).then(|| v3(&pf["gates"][1]))];
            }
            let ta = &r["T"]["after"];
            let mut goal = NavGoal { pos: tp, net: opt_net(&ta["net"]), r1, r2, link: pair(&ta["link"]).map(|p| p.1), t: fb(&ta["t"]) };
            let net_before = f.net;
            let (steer, stop) = follow_set(&set, &mut f, &mut goal, fp, own_f, Bands::Native, &mut oob);
            if f.net != net_before {
                hops += 1;
            }
            if goal.net != opt_net(&ta["net"]) || goal.pos != tp {
                portal_goals += 1;
            }
            let mut bad = Vec::new();
            block_diff(&f, &fr["after"], &FOL, &mut bad);
            let g = &fr["goal"];
            if goal.pos.to_array().map(f32::to_bits) != [u(&g["pos"][0]) as u32, u(&g["pos"][1]) as u32, u(&g["pos"][2]) as u32] || goal.r1.to_bits() != u(&g["r1"]) as u32 || goal.r2.to_bits() != u(&g["r2"]) as u32 {
                bad.push("goal.pos_r");
            }
            let gl = pair(&g["link"]);
            if goal.net != opt_net(&g["net"]) || goal.link != gl.map(|p| p.1) || gl.is_some_and(|p| Some(p.0) != goal.net) {
                bad.push("goal.block");
            }
            if goal.link.is_some() && goal.t.to_bits() != u(&g["t"]) as u32 {
                bad.push("goal.t");
            }
            if u64::from(f.near_cursor) != u(&fr["near"][0]) || u64::from(f.near_best) != u(&fr["near"][1]) {
                bad.push("near");
            }
            let want_target = pair(&fr["target"]);
            if f.target.map(u16::from) != want_target.map(|p| p.1) {
                bad.push("target");
            }
            let fl = u(&fr["flags"]) as u32;
            for (bit, name) in [(0x40_0000u32, "path_blocked"), (0x20_0000, "not_allowed"), (0x8_0000, "steer_point")] {
                if (f.flags & bit != 0) != (fl & bit != 0) {
                    bad.push(name);
                }
            }
            for (k, bit) in [(0usize, 0x20u32), (1, 0x40)] {
                let want = (fl & bit != 0).then(|| (u(&fr["gates"][k][0]) as u32, u(&fr["gates"][k][1]) as u32, u(&fr["gates"][k][2]) as u32));
                let got = f.gates[k].map(|v| (v.x.to_bits(), v.y.to_bits(), v.z.to_bits()));
                if want != got {
                    bad.push(if k == 0 { "gate1" } else { "gate2" });
                }
            }
            let sw = v3(&fr["steer"]);
            if steer.to_array().map(f32::to_bits) != sw.to_array().map(f32::to_bits) {
                bad.push("steer");
            }
            if stop.to_bits() != u(&fr["stop"]) as u32 {
                bad.push("stop");
            }
            fol.n += 1;
            if bad.is_empty() {
                fol.ok += 1;
            } else {
                note(
                    si,
                    ti,
                    "follow",
                    &bad,
                    format!(
                        "port net {:?} link {:?} side {} goal {:?}/{:?} {:?} r2 {} near {}/{} steer {steer:?} stop {stop} | game after {} goal {} near {} steer {sw:?} stop {} flags {fl:#x}",
                        f.net,
                        f.link,
                        f.side,
                        goal.net,
                        goal.link,
                        goal.pos,
                        goal.r2,
                        f.near_cursor,
                        f.near_best,
                        fr["after"],
                        g,
                        fr["near"],
                        f32::from_bits(u(&fr["stop"]) as u32)
                    ),
                    &mut fields,
                    &mut firsts,
                );
            }
            prev = Some(r);
        }
    }
    for f in &firsts {
        println!("  {f}");
    }
    println!("  mismatching fields: {fields:?}");
    println!("  follower network hops {hops}, portal / node goals {portal_goals}, unmodelled reads {oob:?}");
    let passed = boxes.ok == boxes.n && spawn.ok == spawn.n && trel.ok == trel.n && frel.ok == frel.n && fol.ok == fol.n && fol.n > 0;
    println!(
        "NAV-MULTI-REPLAY passed={passed} boxes={}/{} spawns={}/{} target_relocations={}/{} follower_relocations={}/{} follower_steps={}/{}",
        boxes.ok, boxes.n, spawn.ok, spawn.n, trel.ok, trel.n, frel.ok, frel.n, fol.ok, fol.n
    );
    if !passed {
        anyhow::bail!("nav multi replay mismatch")
    }
    Ok(())
}

/// `nav-locate-replay <native-nav-locate-oracle.json>`: tf_core::nav::locate_set against the game's 0x541fb0 in its
/// all-networks mode as the move actions call it on their goal blocks (research/notes/native_nav_locate_oracle.py):
/// each call from the game's block and best distance before it; network, link, side, both cursors, the on-link
/// bit, t and lateral, and the best distance after it, bit for bit.
pub fn run_locate(path: &str) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let d: Value = serde_json::from_str(&text)?;
    let (mut n, mut ok, mut inside, mut phase1) = (0usize, 0usize, 0usize, 0usize);
    let mut fields: std::collections::BTreeMap<&'static str, usize> = Default::default();
    let mut firsts: Vec<String> = Vec::new();
    for (si, s) in d["scenarios"].as_array().ok_or_else(|| anyhow!("no scenarios"))?.iter().enumerate() {
        let nets: Vec<Network> = s["networks"].as_array().ok_or_else(|| anyhow!("networks"))?.iter().map(network).collect::<Result<_>>()?;
        let groups: Vec<Vec<u8>> = s["groups"].as_array().ok_or_else(|| anyhow!("groups"))?.iter().map(|g| g.as_array().map(|a| a.iter().map(|x| u(x) as u8).collect()).unwrap_or_default()).collect();
        let set = NetSet::new(nets, groups);
        for (ci, c) in s["calls"].as_array().ok_or_else(|| anyhow!("no calls"))?.iter().enumerate() {
            let (b, a) = (&c["before"], &c["after"]);
            let mut st = NavState { options: 6, ..NavState::default() };
            st.net = opt_net(&b["net"]);
            st.link = pair(&b["link"]).map(|p| p.1);
            st.side = u(&b["side"]) as u8;
            st.net_cursor = u(&b["b9"]) as u8;
            st.cursor = u(&b["cursor"]) as usize;
            st.on_link = u(&b["flags"]) & 1 != 0;
            st.t = fb(&b["t"]);
            st.lateral = fb(&b["lat"]);
            let mut best = fb(&b["best"]);
            if st.link.is_some() {
                phase1 += 1;
            }
            let hit = locate_set(&set, &mut st, v3(&c["p"]), u(&c["budget"]) as u32, if c["nulldist"].as_bool() == Some(true) { None } else { Some(&mut best) }, Bands::Native);
            if hit {
                inside += 1;
            }
            let mut bad: Vec<&'static str> = Vec::new();
            if st.net != opt_net(&a["net"]) {
                bad.push("net");
            }
            let link = pair(&a["link"]);
            if st.link != link.map(|p| p.1) || link.is_some_and(|p| Some(p.0) != st.net) {
                bad.push("link");
            }
            if u64::from(st.side) != u(&a["side"]) {
                bad.push("side");
            }
            if u64::from(st.net_cursor) != u(&a["b9"]) || st.cursor as u64 != u(&a["cursor"]) {
                bad.push("cursors");
            }
            if st.on_link != (u(&a["flags"]) & 1 != 0) || hit != st.on_link {
                bad.push("on_link");
            }
            if st.t.to_bits() != u(&a["t"]) as u32 || st.lateral.to_bits() != u(&a["lat"]) as u32 {
                bad.push("t_lat");
            }
            if best.to_bits() != u(&a["best"]) as u32 {
                bad.push("best");
            }
            n += 1;
            if bad.is_empty() {
                ok += 1;
            } else {
                for b in &bad {
                    *fields.entry(b).or_default() += 1;
                }
                if bad.iter().any(|b| fields.get(b).copied().unwrap_or(0) <= 2) {
                    firsts.push(format!("s{si} c{ci} {bad:?}: port net {:?} link {:?} side {} cursors {} {} on {} best {best} | game {a}", st.net, st.link, st.side, st.net_cursor, st.cursor, st.on_link));
                }
            }
        }
    }
    for f in &firsts {
        println!("  {f}");
    }
    println!("  mismatching fields: {fields:?}");
    let passed = ok == n && n > 0;
    println!("NAV-LOCATE-REPLAY passed={passed} calls={n} exact={ok} inside={inside} with_link={phase1}");
    if !passed {
        anyhow::bail!("nav locate replay mismatch")
    }
    Ok(())
}
