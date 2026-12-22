//! `levels\<level>\<scene>_360.rtl`: a level's light records (private material-shading.md, "Light rig: the .rtl").
//! The PC build loads the `_360` variant (live: demoTranquility and qatar match it byte for byte; the plain
//! `tranquility.rtl` differs). Layout (loader 0x5a7580, 0x4f84 bytes): u32 version (5 in every shipped file; the
//! loader upgrades 1..4), then 128 records of 0x8c bytes; a record whose type byte is 0 ends the list. The rest of
//! the file (grid / editor data) is rebuilt at load time and not read here.

pub const RECORD_SIZE: usize = 0x8c;
pub const RECORDS: usize = 128;
pub const FILE_SIZE: usize = 0x4f84; // 4 + 128 records + 0x980 bytes of grid / editor data

/// One light record, native frame. Offsets are from the record start (file + 4 + 0x8c i).
#[derive(Debug, Clone, PartialEq)]
pub struct Light {
    /// +0x00: position (point lights; directional lights keep their editor gizmo here).
    pub position: [f32; 3],
    /// +0x0c: unit direction toward the light (directional, type 4).
    pub direction: [f32; 3],
    /// +0x18: the colour the rig reads.
    pub colour: [f32; 3],
    /// +0x24: second colour (differs only on ambient records; the running game uses it, see tf_core::light_rig).
    pub colour2: [f32; 3],
    /// +0x30: third colour (0.5 grey in every shipped record; no reader found).
    pub colour3: [f32; 3],
    /// +0x3c / +0x40: full weight inside `inner`, linear fade to 0 at `outer` (no fade when outer <= inner).
    pub inner: f32,
    pub outer: f32,
    /// +0x58: 1 ambient, 2 / 3 / 6 / 8 point, 4 directional, 5 always-on (weight 2), 7 shadow zone; 0 ends.
    pub kind: u8,
    /// +0x59: bit 0 disabled, bit 1 shadow-casting light candidate, bit 2 adds to the averaged light direction.
    pub flags: u8,
    /// +0x5a / +0x5c: yaw / pitch words for lights without a stored direction (kind 5).
    pub angles: [i16; 2],
    /// +0x5e / +0x60: group masks (shadow-zone matching / per-pass exclusion).
    pub masks: [u16; 2],
    /// +0x6a: id (renumbered at load).
    pub id: i16,
    /// +0x6c: intensity (the loader raises values below 1 to 1).
    pub intensity: f32,
    /// +0x78..+0x7b: group bytes; +0x7a must be 0xff for the light to be used; with +0x79 = +0x7a = 0xff the
    /// weight is multiplied by the animation table entry +0x7b.
    pub group: [u8; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub struct Rtl {
    pub version: u32,
    pub lights: Vec<Light>,
}

fn f(d: &[u8], o: usize) -> f32 {
    f32::from_le_bytes(d[o..o + 4].try_into().unwrap())
}

fn v3(d: &[u8], o: usize) -> [f32; 3] {
    [f(d, o), f(d, o + 4), f(d, o + 8)]
}

pub fn parse(data: &[u8]) -> Result<Rtl, String> {
    if data.len() < 4 + RECORDS * RECORD_SIZE {
        return Err(format!(".rtl: {} bytes, expected {FILE_SIZE}", data.len()));
    }
    let version = u32::from_le_bytes(data[0..4].try_into().unwrap());
    if version != 5 {
        // Versions 1..4 are upgraded by the loader's fall-through cases; no shipped file uses them.
        return Err(format!(".rtl: version {version} not supported (only 5 ships)"));
    }
    let mut lights = Vec::new();
    for i in 0..RECORDS {
        let r = &data[4 + i * RECORD_SIZE..4 + (i + 1) * RECORD_SIZE];
        let kind = r[0x58];
        if kind == 0 {
            break;
        }
        let i16_at = |o: usize| i16::from_le_bytes([r[o], r[o + 1]]);
        let u16_at = |o: usize| u16::from_le_bytes([r[o], r[o + 1]]);
        lights.push(Light {
            position: v3(r, 0),
            direction: v3(r, 0xc),
            colour: v3(r, 0x18),
            colour2: v3(r, 0x24),
            colour3: v3(r, 0x30),
            inner: f(r, 0x3c),
            outer: f(r, 0x40),
            kind,
            flags: r[0x59],
            angles: [i16_at(0x5a), i16_at(0x5c)],
            masks: [u16_at(0x5e), u16_at(0x60)],
            id: i16_at(0x6a),
            intensity: f(r, 0x6c).max(1.0),
            group: [r[0x78], r[0x79], r[0x7a], r[0x7b]],
        });
    }
    Ok(Rtl { version, lights })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(kind: u8, colour: [f32; 3], intensity: f32) -> Vec<u8> {
        let mut r = vec![0u8; RECORD_SIZE];
        for (k, v) in [0.0f32, 0.0, 0.0, 0.0, 1.0, 0.0].iter().chain(colour.iter()).enumerate() {
            r[k * 4..k * 4 + 4].copy_from_slice(&v.to_le_bytes());
        }
        r[0x40..0x44].copy_from_slice(&100.0f32.to_le_bytes());
        r[0x58] = kind;
        r[0x6c..0x70].copy_from_slice(&intensity.to_le_bytes());
        r[0x78..0x7c].copy_from_slice(&[0, 0xff, 0xff, 0]);
        r
    }

    #[test]
    fn parses_until_the_empty_record() {
        let mut d = 5u32.to_le_bytes().to_vec();
        d.extend(record(4, [1.0, 0.5, 0.25], 1.5));
        d.extend(record(1, [0.2, 0.2, 0.3], 0.5));
        d.resize(FILE_SIZE, 0);
        // A record after the terminator is ignored.
        let o = 4 + 3 * RECORD_SIZE;
        d[o + 0x58] = 4;
        let rtl = parse(&d).unwrap();
        assert_eq!(rtl.lights.len(), 2);
        assert_eq!(rtl.lights[0].kind, 4);
        assert_eq!(rtl.lights[0].direction, [0.0, 1.0, 0.0]);
        assert_eq!(rtl.lights[0].colour, [1.0, 0.5, 0.25]);
        assert_eq!(rtl.lights[0].intensity, 1.5);
        assert_eq!(rtl.lights[0].outer, 100.0);
        // The loader clamps intensities below 1.
        assert_eq!(rtl.lights[1].intensity, 1.0);
        assert_eq!(rtl.lights[1].group, [0, 0xff, 0xff, 0]);
    }

    #[test]
    fn rejects_other_versions_and_short_files() {
        let mut d = 4u32.to_le_bytes().to_vec();
        d.resize(FILE_SIZE, 0);
        assert!(parse(&d).is_err());
        assert!(parse(&[5, 0, 0, 0]).is_err());
    }
}
