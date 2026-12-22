//! Particle-type files (`.ptl`, e.g. `misc\general.ptl`): `u32 version` (0x25), `u32 count`, then
//! packed records read field by field (native reader 0x5d2c70). Offsets in the field names are the
//! runtime struct offsets the engine uses (private particles.md).

/// Envelope of 8 keys {time in [0,1], value}.
pub type Envelope = [(f32, f32); 8];

#[derive(Debug, Clone, PartialEq)]
pub struct ParticleType {
    pub name: String,
    /// +0x16 particles per second (continuous emitters), +0x14.
    pub pps: i16,
    pub field_14: i16,
    /// +0x18..+0x28: on / random on / off / random off (and +0x18).
    pub timing: [f32; 5],
    /// +0x2c emitter (spawner) type, +0x2d secondary, +0x12 disable in cut-scenes, +0x2e blend,
    /// +0x2f.
    pub emitter: u8,
    pub secondary: u8,
    pub cutscene_disable: u8,
    pub blend: u8,
    pub field_2f: u8,
    /// Floats +0x30..+0xa4 (index (offset - 0x30) / 4).
    pub floats: [f32; 30],
    pub field_a8: i16,
    pub field_aa: u8,
    pub field_ab: u8,
    /// +0xac..+0xbc: +0xac, jibber X frequency/amplitude, jibber Y frequency/amplitude.
    pub jibber_block: [f32; 5],
    /// +0xc0: 8 colour keys {time, r, g, b, a}.
    pub colour: [(f32, [u8; 4]); 8],
    /// +0x100 alpha envelope.
    pub alpha: Envelope,
    /// +0x140..+0x14c (Min/Max Size at +0x148/+0x14c: editor only).
    pub block_140: [f32; 4],
    /// +0x150 width and +0x190 height envelopes.
    pub width: Envelope,
    pub height: Envelope,
    /// +0x1d0/+0x1d4 Min/Max Rotation (editor only).
    pub rotation_range: [f32; 2],
    /// +0x1d8 rotation envelope (16-bit angle units).
    pub rotation: Envelope,
    pub env_218: Envelope,
    pub env_258: Envelope,
    /// +0x298..+0x2a4 UV rectangle source values (pixel + 524288).
    pub uv: [f32; 4],
    pub env_2b0: Envelope,
    /// +0x2f0 collision, +0x2f1 draw flag, +0x2f2, +0x2f3.
    pub flags_2f0: [u8; 4],
    pub block_2f8: [f32; 3],
    /// +0x2f4 Maximum Thinning.
    pub thinning: f32,
    pub block_304: [f32; 3],
    pub env_310: Envelope,
    pub env_350: Envelope,
    pub env_390: Envelope,
    /// Attached sounds (name, two ints).
    pub sounds: Vec<(String, i32, i32)>,
    /// +0x410 ghost count, +0x414 ghost separation, +0x412, +0x41c, +0x418 ramp time.
    pub ghosts: i32,
    pub ghost_separation: f32,
    pub field_412: i32,
    pub field_41c: f32,
    pub ramp_time: f32,
}

impl ParticleType {
    /// Float field at runtime offset `off` in +0x30..+0xa4.
    pub fn f(&self, off: usize) -> f32 {
        self.floats[(off - 0x30) / 4]
    }
    pub fn draw_flag(&self) -> u8 {
        self.flags_2f0[1]
    }
}

struct Reader<'a> {
    d: &'a [u8],
    o: usize,
}

impl Reader<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], String> {
        let v = self.d.get(self.o..self.o + n).ok_or("Particle file truncated")?;
        self.o += n;
        Ok(v)
    }
    fn f(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn i(&mut self) -> Result<i32, String> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn s(&mut self) -> Result<i16, String> {
        Ok(i16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }
    fn b(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }
    fn name(&mut self) -> Result<String, String> {
        let raw = self.take(16)?;
        let end = raw.iter().position(|&c| c == 0).unwrap_or(16);
        Ok(raw[..end].iter().map(|&c| c as char).collect())
    }
    fn env(&mut self) -> Result<Envelope, String> {
        let mut e = [(0.0, 0.0); 8];
        for k in &mut e {
            *k = (self.f()?, self.f()?);
        }
        Ok(e)
    }
}

pub fn parse(data: &[u8]) -> Result<Vec<ParticleType>, String> {
    let mut r = Reader { d: data, o: 0 };
    let version = r.i()?;
    if version != 0x25 {
        return Err(format!("Particle file version {version:#x} (only 0x25 supported)"));
    }
    let count = r.i()?;
    if !(0..=4096).contains(&count) {
        return Err("Particle type count implausible".into());
    }
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let name = r.name()?;
        let pps = r.s()?;
        let field_14 = r.s()?;
        let mut timing = [0.0; 5];
        for v in &mut timing {
            *v = r.f()?;
        }
        let (emitter, secondary, cutscene_disable, blend, field_2f) = (r.b()?, r.b()?, r.b()?, r.b()?, r.b()?);
        let mut floats = [0.0; 30];
        for v in &mut floats {
            *v = r.f()?;
        }
        let field_a8 = r.s()?;
        let (field_aa, field_ab) = (r.b()?, r.b()?);
        let mut jibber_block = [0.0; 5];
        for v in &mut jibber_block {
            *v = r.f()?;
        }
        let mut colour = [(0.0, [0u8; 4]); 8];
        for c in &mut colour {
            *c = (r.f()?, [r.b()?, r.b()?, r.b()?, r.b()?]);
        }
        let alpha = r.env()?;
        let block_140 = [r.f()?, r.f()?, r.f()?, r.f()?];
        let width = r.env()?;
        let height = r.env()?;
        let rotation_range = [r.f()?, r.f()?];
        let rotation = r.env()?;
        let env_218 = r.env()?;
        let env_258 = r.env()?;
        let uv = [r.f()?, r.f()?, r.f()?, r.f()?];
        let env_2b0 = r.env()?;
        let flags_2f0 = [r.b()?, r.b()?, r.b()?, r.b()?];
        let block_2f8 = [r.f()?, r.f()?, r.f()?];
        let thinning = r.f()?;
        let block_304 = [r.f()?, r.f()?, r.f()?];
        let env_310 = r.env()?;
        let env_350 = r.env()?;
        let env_390 = r.env()?;
        let n = r.i()?;
        if !(0..=64).contains(&n) {
            return Err(format!("Particle type {name}: implausible sound count {n}"));
        }
        let mut sounds = Vec::new();
        for _ in 0..n {
            sounds.push((r.name()?, r.i()?, r.i()?));
        }
        let ghosts = r.i()?;
        let ghost_separation = r.f()?;
        let field_412 = r.i()?;
        let field_41c = r.f()?;
        let ramp_time = r.f()?;
        out.push(ParticleType {
            name, pps, field_14, timing, emitter, secondary, cutscene_disable, blend, field_2f, floats,
            field_a8, field_aa, field_ab, jibber_block, colour, alpha, block_140, width, height,
            rotation_range, rotation, env_218, env_258, uv, env_2b0, flags_2f0, block_2f8, thinning,
            block_304, env_310, env_350, env_390, sounds, ghosts, ghost_separation, field_412,
            field_41c, ramp_time,
        });
    }
    if r.o != data.len() {
        return Err(format!("Particle file has {} trailing bytes", data.len() - r.o));
    }
    Ok(out)
}
