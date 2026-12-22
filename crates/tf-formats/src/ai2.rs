//! `.ai2` AI path networks (`<AI2PATH|PATH>\ai\<scene>.ai2`), as read by the loader 0x549d20 ->
//! 0x53f430 (research notes ai-navigation.md 2.2). Little-endian, version-gated. Per network: links
//! (corridors between two nodes, two direction-flag words, yaw word, type mask, cost, length), nodes
//! (position, radius, vertical band, link list) and the precomputed next-hop table (N x N bytes, entry
//! [i][j] = index into node i's link list of the first link toward j, 0xff = none). Then network
//! groups, trigger areas, named locators and locator sets. The creature spawn records that follow
//! are kept as an undecoded tail.
use anyhow::{Context, Result, bail, ensure};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct Ai2 {
    pub version: i32,
    pub networks: Vec<Network>,
    /// Network groups (v >= 19): network indices per group.
    pub groups: Vec<Vec<u8>>,
    pub areas: u32,
    pub locators: Vec<Locator>,
    pub locator_sets: Vec<(String, Vec<u8>)>,
    /// Offset of the undecoded remainder (creature spawn records).
    pub tail_offset: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct Network {
    pub name: String,
    pub byte_11: u8,
    pub links: Vec<Link>,
    pub nodes: Vec<Node>,
    /// Next-hop table, row-major nodes x nodes.
    pub route: Vec<u8>,
    pub zones: u8,
    /// v >= 19 trailing {u8, u16} records (network +0x8c).
    pub extra: Vec<(u8, u16)>,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Link {
    pub a: u8,
    pub b: u8,
    /// Direction flags per end (0x40000000 one-way, 0x4000000 creature-only in shipped data).
    pub dir: [i32; 2],
    pub yaw: u16,
    pub types: u16,
    pub cost: f32,
    /// Length (0 is stored as 1e-5 by the loader).
    pub length: f32,
}

#[derive(Debug, Clone, Serialize)]
pub struct Node {
    pub name: Option<String>,
    pub position: [f32; 3],
    pub radius: f32,
    pub y_min: f32,
    pub y_max: f32,
    pub link_count: u8,
    pub bytes: [u8; 3],
    pub word: u16,
    pub byte_30: u8,
    pub object: Option<(String, [f32; 3])>,
    pub links: Vec<u16>,
    pub mask: u16,
    pub mask_clear: u16,
}

#[derive(Debug, Clone, Serialize)]
pub struct Locator {
    pub name: String,
    pub position: [f32; 3],
    pub yaw: i16,
    pub network: u8,
    pub byte: u8,
    pub link: u16,
    pub values: [f32; 2],
    pub extra: Option<i32>,
}

struct R<'a> {
    b: &'a [u8],
    p: usize,
}

impl<'a> R<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self.p.checked_add(n).filter(|e| *e <= self.b.len()).with_context(|| format!("ai2 truncated at {}", self.p))?;
        let v = &self.b[self.p..end];
        self.p = end;
        Ok(v)
    }
    fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }
    fn i8(&mut self) -> Result<i8> {
        Ok(self.u8()? as i8)
    }
    fn u16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into()?))
    }
    fn i16(&mut self) -> Result<i16> {
        Ok(self.u16()? as i16)
    }
    fn i32(&mut self) -> Result<i32> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into()?))
    }
    fn f32(&mut self) -> Result<f32> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into()?))
    }
    fn name(&mut self, n: usize) -> Result<String> {
        let raw = self.take(n)?;
        let end = raw.iter().position(|c| *c == 0).unwrap_or(raw.len());
        Ok(raw[..end].iter().map(|c| char::from(*c)).collect())
    }
}

pub fn parse(bytes: &[u8]) -> Result<Ai2> {
    let mut r = R { b: bytes, p: 0 };
    let v = r.i32()?;
    ensure!((1..=19).contains(&v), "ai2 version {v} unsupported");
    let count = (r.i32()? & 0xff) as usize;
    let mut networks = Vec::with_capacity(count);
    for _ in 0..count {
        let name = r.name(16)?;
        let nn = usize::from(r.u8()?);
        let byte_11 = r.u8()?;
        let nl = if v == 1 { usize::from(r.u8()?) } else { usize::from(r.u16()?) };
        let mut links = Vec::with_capacity(nl);
        for _ in 0..nl {
            let (a, b) = (r.u8()?, r.u8()?);
            let dir = if v > 11 {
                [r.i32()?, r.i32()?]
            } else if v > 8 {
                [i32::from(r.i16()?), i32::from(r.i16()?)]
            } else {
                [i32::from(r.i8()?), i32::from(r.i8()?)]
            };
            let (yaw, types, cost, length) = (r.u16()?, r.u16()?, r.f32()?, r.f32()?);
            ensure!(usize::from(a) < nn && usize::from(b) < nn, "link node index out of range");
            links.push(Link { a, b, dir, yaw, types, cost, length: if length == 0.0 { 1e-5 } else { length } });
        }
        if v == 1 {
            r.u8()?;
        }
        let mut nodes = Vec::with_capacity(nn);
        for _ in 0..nn {
            let len = r.i32()?;
            ensure!((0..=256).contains(&len), "node name length {len}");
            let name = if len > 0 { Some(r.name(len as usize)?) } else { None };
            let position = [r.f32()?, r.f32()?, r.f32()?];
            let radius = r.f32()?;
            let (y_min, y_max) = if v > 7 { (r.f32()?, r.f32()?) } else { (position[1] - 0.2, position[1] + 0.2) };
            let link_count = r.u8()?;
            let bytes = [r.u8()?, r.u8()?, r.u8()?];
            let word = r.u16()?;
            let byte_30 = r.u8()?;
            let on = r.i8()?;
            let object = if on > 0 {
                let n = r.name(on as usize)?;
                Some((n, [r.f32()?, r.f32()?, r.f32()?]))
            } else {
                ensure!(on == 0, "negative node object name length");
                None
            };
            let mut node_links = Vec::new();
            if nl > 0 && link_count > 0 {
                for _ in 0..link_count {
                    let li = r.u16()?;
                    ensure!(usize::from(li) < nl, "node link index out of range");
                    node_links.push(li);
                }
                if link_count & 1 == 1 {
                    r.u16()?;
                }
            }
            let (mask, mask_clear) = if v >= 5 { (r.u16()?, r.u16()?) } else { (0, 0) };
            nodes.push(Node { name, position, radius, y_min, y_max, link_count, bytes, word, byte_30, object, links: node_links, mask, mask_clear });
        }
        let route = r.take(nn * nn)?.to_vec();
        let mut zones = 0;
        if v >= 5 {
            zones = r.u8()?;
            for _ in 0..zones {
                let n = r.i8()?;
                if n != 0 {
                    r.take(n.max(0) as usize)?;
                    let (m, k) = (usize::from(r.u8()?), usize::from(r.u8()?));
                    r.u8()?;
                    r.u8()?;
                    if nn > 0 && m > 0 {
                        r.take(nn)?;
                        r.take(m)?;
                        r.take(m * m)?;
                        if k > 0 {
                            r.take(k)?;
                        }
                    }
                }
                let c = r.i8()?;
                for _ in 0..c.max(0) {
                    let l = r.i8()?;
                    r.take(l.max(0) as usize)?;
                }
            }
        }
        let mut extra = Vec::new();
        if v >= 19 {
            for _ in 0..r.u8()? {
                extra.push((r.u8()?, r.u16()?));
            }
        }
        networks.push(Network { name, byte_11, links, nodes, route, zones, extra });
    }
    let mut groups = Vec::new();
    if v >= 19 {
        for _ in 0..r.u16()? {
            let k = usize::from(r.u8()?);
            groups.push(r.take(k)?.to_vec());
        }
    }
    let mut areas = 0;
    if v >= 4 {
        let n = r.i32()?;
        ensure!(n >= 0, "negative area count");
        areas = n as u32;
        for _ in 0..n {
            r.take(16 + 24 + 4)?;
        }
    }
    let mut locators = Vec::new();
    if count > 0 && v >= 6 {
        let n = r.i32()?;
        ensure!(n >= 0, "negative locator count");
        for _ in 0..n {
            let name = r.name(16)?;
            let position = [r.f32()?, r.f32()?, r.f32()?];
            let (yaw, network, byte, link) = (r.i16()?, r.u8()?, r.u8()?, r.u16()?);
            let values = [r.f32()?, r.f32()?];
            let extra = if v > 14 { Some(r.i32()?) } else { None };
            locators.push(Locator { name, position, yaw, network, byte, link, values, extra });
        }
    }
    let mut locator_sets = Vec::new();
    if count > 0 && v > 17 {
        let n = r.i32()?;
        ensure!(n >= 0, "negative locator set count");
        for _ in 0..n {
            let name = r.name(16)?;
            let k = r.i8()?;
            locator_sets.push((name, r.take(k.max(0) as usize)?.to_vec()));
        }
    }
    Ok(Ai2 { version: v, networks, groups, areas, locators, locator_sets, tail_offset: r.p })
}

impl Network {
    pub fn hop(&self, from: usize, to: usize) -> u8 {
        self.route[from * self.nodes.len() + to]
    }

    /// Ordered pairs (i != j) the next-hop table marks unreachable.
    pub fn unreachable_pairs(&self) -> usize {
        let n = self.nodes.len();
        (0..n).flat_map(|i| (0..n).map(move |j| (i, j))).filter(|(i, j)| i != j && self.hop(*i, *j) == 0xff).count()
    }

    /// Structural checks: every next hop indexes the node's own link list and leads along a link that
    /// touches the node; the diagonal is 0xff.
    pub fn validate(&self) -> Result<()> {
        let n = self.nodes.len();
        for i in 0..n {
            ensure!(self.hop(i, i) == 0xff, "{}: route diagonal {i} is not 0xff", self.name);
            for j in 0..n {
                let h = self.hop(i, j);
                if i == j || h == 0xff {
                    continue;
                }
                let Some(li) = self.nodes[i].links.get(usize::from(h)) else {
                    bail!("{}: hop {i}->{j} = {h} beyond {} links", self.name, self.nodes[i].links.len())
                };
                let l = self.links[usize::from(*li)];
                ensure!(usize::from(l.a) == i || usize::from(l.b) == i, "{}: hop {i}->{j} link {li} does not touch node {i}", self.name);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn le(out: &mut Vec<u8>, v: &[u8]) {
        out.extend_from_slice(v);
    }

    /// Two nodes joined by one link (version 19), no areas / locators / sets.
    fn tiny() -> Vec<u8> {
        let mut b = Vec::new();
        le(&mut b, &19i32.to_le_bytes());
        le(&mut b, &1i32.to_le_bytes());
        let mut name = [0u8; 16];
        name[..3].copy_from_slice(b"net");
        le(&mut b, &name);
        b.push(2);
        b.push(0);
        le(&mut b, &1u16.to_le_bytes());
        b.extend([0, 1]);
        le(&mut b, &0x4000_0000i32.to_le_bytes());
        le(&mut b, &0i32.to_le_bytes());
        le(&mut b, &0x4000u16.to_le_bytes());
        le(&mut b, &0u16.to_le_bytes());
        le(&mut b, &10.0f32.to_le_bytes());
        le(&mut b, &0.0f32.to_le_bytes());
        for x in [0.0f32, 10.0] {
            le(&mut b, &0i32.to_le_bytes());
            for f in [x, 0.0, 0.0, 2.0, -1.0, 1.0] {
                le(&mut b, &f.to_le_bytes());
            }
            b.extend([1, 0, 0, 0]);
            le(&mut b, &0u16.to_le_bytes());
            b.push(0xff);
            b.push(0);
            le(&mut b, &0u16.to_le_bytes());
            le(&mut b, &0u16.to_le_bytes());
            le(&mut b, &0u16.to_le_bytes());
            le(&mut b, &0u16.to_le_bytes());
        }
        b.extend([0xff, 0, 0, 0xff]);
        b.push(0);
        b.push(0);
        le(&mut b, &0u16.to_le_bytes());
        le(&mut b, &0i32.to_le_bytes());
        le(&mut b, &0i32.to_le_bytes());
        le(&mut b, &0i32.to_le_bytes());
        b
    }

    #[test]
    fn parses_and_validates_tiny() {
        let a = parse(&tiny()).unwrap();
        assert_eq!(a.networks.len(), 1);
        let n = &a.networks[0];
        assert_eq!((n.nodes.len(), n.links.len()), (2, 1));
        assert_eq!(n.links[0].dir[0], 0x4000_0000);
        assert_eq!(n.links[0].length, 1e-5);
        assert_eq!(n.nodes[1].position, [10.0, 0.0, 0.0]);
        assert_eq!(n.nodes[0].links, vec![0]);
        assert_eq!(n.unreachable_pairs(), 0);
        n.validate().unwrap();
        assert_eq!(a.tail_offset, tiny().len());
    }

    #[test]
    fn rejects_bad_hop_and_truncation() {
        let mut b = tiny();
        let len = b.len();
        assert!(parse(&b[..len - 20]).is_err());
        // Route [0][1] = 3: beyond node 0's single link.
        let route = len - 4 * 3 - 2 - 2 - 4;
        b[route + 1] = 3;
        assert!(parse(&b).unwrap().networks[0].validate().is_err());
    }
}
