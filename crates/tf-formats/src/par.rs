//! Effect-part files (`.par`, e.g. `misc\general.par`, `levels\<level>\level.par`): `u32 version`, `u32 count`, the
//! records, `u32 placed count`, the placed instances (reader 0x64f2e0, record reader 0x64eaf0; particles.md ".par
//! effect system" P.1). Versions 15 (433-byte records, no scales) and 16 (441 bytes) are read; every shipped file is
//! one of them. Older versions (1..14) drop more fields and are refused here (none ship).

/// One `.par` record (a part type). Memory offsets of the 0x178-byte runtime slot in the comments.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PartType {
    /// +0x00 type name (16 characters).
    pub name: String,
    /// +0xa0 per-mesh source: 0 = this file's model list, 1 = the general list.
    pub mesh_source: [u8; 8],
    /// +0x10 mesh names ("NULL instance" = a part with no model; "" = unused slot).
    pub meshes: [String; 8],
    /// +0xb1 mesh pick: 0 random, 1 sequential per instance.
    pub sequential: u8,
    /// +0xb4 Instance Scale (v16, else 1), +0xb8 Debris Scale (v16, else 1).
    pub instance_scale: f32,
    pub debris_scale: f32,
    /// +0xbc / +0xc0 part life: base + U x random (s).
    pub life: f32,
    pub life_random: f32,
    /// +0xc4 Emitter Vel (along +Y), +0xc8 Gravity (added to vy), +0xcc Emits per Second, +0xd0 Bounce.
    pub emit_velocity: f32,
    pub gravity: f32,
    pub emits_per_second: f32,
    pub bounce: f32,
    /// +0xd4..+0xdc Rand Start X/Y/Z (± box), +0xe0..+0xe8 Rand Emit X/Y/Z (± velocity).
    pub start: [f32; 3],
    pub emit: [f32; 3],
    /// +0xec..+0xf8 On Time, Random On Time, Off Time, Random Off Time.
    pub on: f32,
    pub on_random: f32,
    pub off: f32,
    pub off_random: f32,
    /// +0xfc..+0x110 Base Rotation X/Y/Z, Rotation Variation X/Y/Z (65536 = one turn).
    pub rotation: [i32; 3],
    pub rotation_variation: [i32; 3],
    /// +0x114 part flags (particles.md P.2).
    pub flags: u32,
    /// +0x118 / +0x11c trails, +0x128 Emitter Debris (`.ptl` names), +0x120 / +0x124 trail rates (per second).
    pub trails: [String; 2],
    pub emitter_debris: String,
    pub trail_rates: [f32; 2],
    /// +0x144 Die Debris, +0x12c Impact Debris (`.ptl`), +0x134 Impact Part (`.par`).
    pub die_debris: String,
    pub impact_debris: String,
    pub impact_part: String,
    /// +0x148 sample ids and +0x158 when each plays (1 window start, 2 window end, 3 each part, 4 every frame).
    pub sounds: [String; 4],
    pub sound_modes: [u8; 4],
    /// +0x15c CutOff Rad (0 = none), +0x160 Instance Tint.
    pub cutoff: f32,
    pub tint: [f32; 3],
}

/// A placed instance (none ship: every level.par has count 0).
#[derive(Debug, Clone, PartialEq)]
pub struct Placed {
    pub position: [f32; 3],
    pub name: String,
    /// s16 angles (-> inst +0x30 / +0x2e / +0x2c), trigger mode, trigger index.
    pub words: [i16; 5],
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParFile {
    pub version: u32,
    pub types: Vec<PartType>,
    pub placed: Vec<Placed>,
}

struct Reader<'a> {
    data: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], String> {
        let end = self.at.checked_add(n).filter(|&e| e <= self.data.len()).ok_or_else(|| format!(".par truncated at {}", self.at))?;
        let s = &self.data[self.at..end];
        self.at = end;
        Ok(s)
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn i32(&mut self) -> Result<i32, String> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn i16(&mut self) -> Result<i16, String> {
        Ok(i16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }
    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }
    fn name(&mut self) -> Result<String, String> {
        let b = self.take(16)?;
        let end = b.iter().position(|&c| c == 0).unwrap_or(16);
        Ok(b[..end].iter().map(|&c| c as char).collect())
    }
}

pub fn parse(data: &[u8]) -> Result<ParFile, String> {
    let mut r = Reader { data, at: 0 };
    let version = r.u32()?;
    if !(15..=16).contains(&version) {
        return Err(format!(".par version {version} not supported (15 and 16 ship)"));
    }
    let count = r.u32()?;
    let mut types = Vec::with_capacity(count.min(64) as usize);
    for _ in 0..count {
        let name = r.name()?;
        let mut mesh_source = [0u8; 8];
        for s in &mut mesh_source {
            *s = r.u8()?;
        }
        let mut meshes: [String; 8] = Default::default();
        for m in &mut meshes {
            *m = r.name()?;
        }
        let sequential = r.u8()?;
        let (instance_scale, debris_scale) = if version >= 16 { (r.f32()?, r.f32()?) } else { (1.0, 1.0) };
        let mut f = [0f32; 16];
        for v in &mut f {
            *v = r.f32()?;
        }
        let mut rot = [0i32; 6];
        for v in &mut rot {
            *v = r.i32()?;
        }
        let flags = r.u32()?;
        let trails = [r.name()?, r.name()?];
        let emitter_debris = r.name()?;
        let trail_rates = [r.f32()?, r.f32()?];
        let die_debris = r.name()?;
        let impact_debris = r.name()?;
        let impact_part = r.name()?;
        let sounds = [r.name()?, r.name()?, r.name()?, r.name()?];
        let sound_modes = [r.u8()?, r.u8()?, r.u8()?, r.u8()?];
        let cutoff = r.f32()?;
        let tint = [r.f32()?, r.f32()?, r.f32()?];
        types.push(PartType {
            name,
            mesh_source,
            meshes,
            sequential,
            instance_scale,
            debris_scale,
            life: f[0],
            life_random: f[1],
            emit_velocity: f[2],
            gravity: f[3],
            emits_per_second: f[4],
            bounce: f[5],
            start: [f[6], f[7], f[8]],
            emit: [f[9], f[10], f[11]],
            on: f[12],
            on_random: f[13],
            off: f[14],
            off_random: f[15],
            rotation: [rot[0], rot[1], rot[2]],
            rotation_variation: [rot[3], rot[4], rot[5]],
            flags,
            trails,
            emitter_debris,
            trail_rates,
            die_debris,
            impact_debris,
            impact_part,
            sounds,
            sound_modes,
            cutoff,
            tint,
        });
    }
    let placed_count = r.u32()?;
    let mut placed = Vec::new();
    for _ in 0..placed_count {
        let position = [r.f32()?, r.f32()?, r.f32()?];
        let name = r.name()?;
        let words = [r.i16()?, r.i16()?, r.i16()?, r.i16()?, r.i16()?];
        placed.push(Placed { position, name, words });
    }
    if r.at != data.len() {
        return Err(format!(".par: {} trailing bytes", data.len() - r.at));
    }
    Ok(ParFile { version, types, placed })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(version: u32, name: &str) -> Vec<u8> {
        let mut b = Vec::new();
        let name16 = |s: &str, b: &mut Vec<u8>| {
            let mut n = [0u8; 16];
            n[..s.len()].copy_from_slice(s.as_bytes());
            b.extend_from_slice(&n);
        };
        name16(name, &mut b);
        b.extend_from_slice(&[1; 8]);
        name16("NULL instance", &mut b);
        for _ in 1..8 {
            name16("", &mut b);
        }
        b.push(0);
        if version >= 16 {
            b.extend_from_slice(&2.0f32.to_le_bytes());
            b.extend_from_slice(&3.0f32.to_le_bytes());
        }
        for i in 0..16 {
            b.extend_from_slice(&(i as f32).to_le_bytes());
        }
        for i in 0..6 {
            b.extend_from_slice(&(i as i32 * 100).to_le_bytes());
        }
        b.extend_from_slice(&0x490u32.to_le_bytes());
        for s in ["Trail1", "", ""] {
            name16(s, &mut b);
        }
        b.extend_from_slice(&30.0f32.to_le_bytes());
        b.extend_from_slice(&15.0f32.to_le_bytes());
        for s in ["Die", "Impact", "", "", "", "", ""] {
            name16(s, &mut b);
        }
        b.extend_from_slice(&[0, 0, 0, 0]);
        b.extend_from_slice(&100.0f32.to_le_bytes());
        for _ in 0..3 {
            b.extend_from_slice(&1.0f32.to_le_bytes());
        }
        b
    }

    #[test]
    fn record_sizes_and_fields() {
        for (version, size) in [(16u32, 441usize), (15, 433)] {
            let rec = record(version, "BlackoutExp");
            assert_eq!(rec.len(), size);
            let mut file = Vec::new();
            file.extend_from_slice(&version.to_le_bytes());
            file.extend_from_slice(&1u32.to_le_bytes());
            file.extend_from_slice(&rec);
            file.extend_from_slice(&0u32.to_le_bytes());
            let p = parse(&file).unwrap();
            let t = &p.types[0];
            assert_eq!(t.name, "BlackoutExp");
            assert_eq!(t.meshes[0], "NULL instance");
            assert_eq!((t.life, t.emits_per_second, t.on, t.off_random), (0.0, 4.0, 12.0, 15.0));
            assert_eq!(t.instance_scale, if version >= 16 { 2.0 } else { 1.0 });
            assert_eq!(t.rotation_variation, [300, 400, 500]);
            assert_eq!((t.flags, t.trails[0].as_str(), t.trail_rates[1]), (0x490, "Trail1", 15.0));
            assert_eq!((t.die_debris.as_str(), t.impact_debris.as_str(), t.cutoff), ("Die", "Impact", 100.0));
        }
        assert!(parse(&[14, 0, 0, 0, 0, 0, 0, 0]).is_err());
    }
}
