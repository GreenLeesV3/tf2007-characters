//! `levels\<level>\spline.dat`: the level's named splines (private bombing-run.md 5). Layout: u32 count, then
//! per spline a 32-byte NUL-terminated name (0xcd fill), u32 point count and that many f32 xyz points (native
//! frame). The file is read to its end exactly. Splines are looked up by name (0x586580, case-insensitive
//! 0x65e9a0) and evaluated as polylines (0x4f6ca0: linear between points; checked on live goal points).

#[derive(Debug, Clone, PartialEq)]
pub struct Spline {
    pub name: String,
    pub points: Vec<[f32; 3]>,
}

fn u32_at(d: &[u8], o: usize) -> Result<u32, String> {
    d.get(o..o + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).ok_or_else(|| "spline.dat truncated".to_string())
}

pub fn parse(data: &[u8]) -> Result<Vec<Spline>, String> {
    let count = u32_at(data, 0)? as usize;
    if count > 4096 {
        return Err(format!("spline.dat: implausible spline count {count}"));
    }
    let mut o = 4;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let raw = data.get(o..o + 32).ok_or("spline.dat truncated in a name")?;
        let end = raw.iter().position(|&c| c == 0).unwrap_or(32);
        let name: String = raw[..end].iter().map(|&c| c as char).collect();
        o += 32;
        let n = u32_at(data, o)? as usize;
        o += 4;
        if n > 65536 {
            return Err(format!("spline.dat: spline {name}: implausible point count {n}"));
        }
        let mut points = Vec::with_capacity(n);
        for _ in 0..n {
            let b = data.get(o..o + 12).ok_or_else(|| format!("spline.dat truncated in {name}"))?;
            points.push([0, 4, 8].map(|k| f32::from_le_bytes(b[k..k + 4].try_into().unwrap())));
            o += 12;
        }
        out.push(Spline { name, points });
    }
    if o != data.len() {
        return Err(format!("spline.dat has {} trailing bytes", data.len() - o));
    }
    Ok(out)
}

/// Case-insensitive lookup by name (0x586580).
pub fn find<'a>(splines: &'a [Spline], name: &str) -> Option<&'a Spline> {
    splines.iter().find(|s| s.name.eq_ignore_ascii_case(name))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn named_polylines_to_the_end() {
        let mut d = 2u32.to_le_bytes().to_vec();
        for (name, pts) in [("BR1", vec![[1.0f32, 2.0, 3.0], [4.0, 5.0, 6.0]]), ("Arrive", vec![[0.0, 0.0, 0.0]])] {
            let mut n = [0xcdu8; 32];
            n[..name.len()].copy_from_slice(name.as_bytes());
            n[name.len()] = 0;
            d.extend(n);
            d.extend((pts.len() as u32).to_le_bytes());
            for p in pts {
                for v in p {
                    d.extend(v.to_le_bytes());
                }
            }
        }
        let s = parse(&d).unwrap();
        assert_eq!(s.len(), 2);
        assert_eq!(s[0].points[1], [4.0, 5.0, 6.0]);
        assert_eq!(find(&s, "arrive").map(|s| s.points.len()), Some(1));
        d.push(0);
        assert!(parse(&d).unwrap_err().contains("trailing"));
    }
}
