//! Bounded reader for the measured Transformers PC ANI4/ANI5 scalar-track layout.
//!
//! Format evidence: local 2,029-clip census and the MIT classic-pc research at
//! https://github.com/Loomirr/TTGames-Workshop/tree/main/formats/classic-pc .
//! This module implements the format independently; it does not infer rig ownership,
//! animation rate, Euler composition, or gameplay animation events.

#[derive(Debug, Clone)]
pub struct Clip {
    pub name: String,
    pub node_count: usize,
    pub frame_count: usize,
    pub original_frame_count: usize,
    pub channels: usize,
    pub version: u8,
    pub first_frame: u16,
    /// Raw per-node flags. Public format research labels bits 0/1/3/4 as
    /// rotation/translation/scale/inverse-scale; their evaluation semantics,
    /// especially parent scale compensation, remain a game-specific concern.
    pub node_flags: Vec<u8>,
    /// Per-channel interpolation controls. Bit zero holds the left stored sample.
    pub interpolation_flags: Vec<u8>,
    constants: Vec<f32>,
    tracks: Vec<Track>,
    words: Vec<u32>,
    slots: usize,
    segments: usize,
}

#[derive(Debug, Clone)]
enum Track {
    Constant(usize),
    Curve { slot: usize, scale: f32, low: f32 },
    /// Host-baked per-stored-frame values (labelled extensions, e.g. a retargeted clip); not a
    /// source key type.
    Baked(Vec<f32>),
}

fn bytes(d: &[u8], at: usize, size: usize) -> Result<&[u8], String> {
    d.get(at..at.checked_add(size).ok_or("AN3 range overflow")?)
        .ok_or_else(|| format!("AN3 range {at:#x}+{size:#x} outside {} bytes", d.len()))
}
fn u16_at(d: &[u8], p: usize) -> Result<u16, String> {
    Ok(u16::from_le_bytes(bytes(d, p, 2)?.try_into().unwrap()))
}
fn u32_at(d: &[u8], p: usize) -> Result<u32, String> {
    Ok(u32::from_le_bytes(bytes(d, p, 4)?.try_into().unwrap()))
}
fn f32_at(d: &[u8], p: usize) -> Result<f32, String> {
    let v = f32::from_bits(u32_at(d, p)?);
    if !v.is_finite() {
        return Err(format!("AN3 nonfinite float at {p:#x}"));
    }
    Ok(v)
}

pub fn parse(input: &[u8]) -> Result<Clip, String> {
    if input.len() > 64 * 1024 * 1024 {
        return Err("AN3 exceeds 64 MiB limit".into());
    }
    bytes(input, 0, 64)?;
    let (d, version) = if &input[..4] == b"4INA" {
        (input, 4)
    } else if &input[4..8] == b"5INA" {
        let table = u32_at(input, 0)? as usize;
        let count = u32_at(input, table)? as usize;
        if count != 7 || table.checked_add(4 + count * 4) != Some(input.len()) {
            return Err("AN3 unsupported ANI5 relocation table".into());
        }
        // Each relocation-table word is relative to its own position and names
        // one pointer slot. Verify the exact measured seven slots, including nulls.
        for (i, expected) in [24usize, 36, 40, 44, 48, 52, 56].iter().enumerate() {
            let at = table + 4 + i * 4;
            let relative = u32_at(input, at)? as i32 as i64;
            if at as i64 + relative != (*expected + 4) as i64 {
                return Err(format!("AN3 unsupported relocation record {i}"));
            }
        }
        (&input[4..table], 5)
    } else {
        return Err("AN3 unsupported signature (expected ANI4 or wrapped ANI5)".into());
    };
    let node_count = u16_at(d, 4)? as usize;
    let frame_count = u16_at(d, 6)? as usize;
    let group_bytes = u16_at(d, 8)? as usize;
    let original_frame_count = u16_at(d, 10)? as usize;
    let channels = u16_at(d, 12)? as usize;
    let first_frame = u16_at(d, 14)?;
    if node_count == 0
        || node_count > 4096
        || frame_count == 0
        || original_frame_count == 0
        || channels != 9
        || group_bytes % 4 != 0
    {
        return Err("AN3 invalid or unsupported track dimensions".into());
    }
    let pointer = |at: usize| -> Result<usize, String> {
        let raw = u32_at(d, at)? as usize;
        if raw == 0 {
            return Ok(0);
        }
        let resolved = if version == 5 {
            raw.checked_add(at).ok_or("AN3 pointer overflow")?
        } else {
            raw
        };
        if resolved > d.len() {
            return Err(format!("AN3 pointer at {at:#x} outside clip"));
        }
        Ok(resolved)
    };
    let parameters = pointer(36)?;
    let constants_at = pointer(40)?;
    let kinds_at = pointer(44)?;
    let keys_at = pointer(48)?;
    let keys_end = pointer(52)?;
    if constants_at != 92 || kinds_at < constants_at || (kinds_at - constants_at) % 2 != 0 {
        return Err("AN3 unsupported constant-table extent".into());
    }
    bytes(d, kinds_at, node_count * channels * 2)?;
    let interpolation_at = kinds_at + node_count * channels * 2;
    let interpolation_flags = bytes(d, interpolation_at, node_count * channels)?.to_vec();
    let next_table = if parameters == 0 {
        keys_end
    } else {
        parameters
    };
    if interpolation_at + interpolation_flags.len() > next_table {
        return Err("AN3 interpolation controls overlap following table".into());
    }
    let base = f32_at(d, 28)?;
    let quantization = f32_at(d, 32)?;
    let mut constants = Vec::with_capacity((kinds_at - constants_at) / 2);
    for p in (constants_at..kinds_at).step_by(2) {
        let value = base + f32::from(u16_at(d, p)?) * quantization;
        if !value.is_finite() {
            return Err("AN3 constant overflow".into());
        }
        constants.push(value);
    }
    let slots = group_bytes / 4;
    let mut tracks = Vec::with_capacity(node_count * channels);
    let mut moving = 0;
    for i in 0..node_count * channels {
        let k = u16_at(d, kinds_at + i * 2)?;
        if k >= 16 {
            let index = usize::from(k - 16);
            if index >= constants.len() {
                return Err(format!("AN3 track {i} has invalid constant index"));
            }
            tracks.push(Track::Constant(index));
        } else if k == 6 {
            if parameters == 0 {
                return Err("AN3 moving track without parameters".into());
            }
            tracks.push(Track::Curve {
                slot: moving,
                scale: f32_at(d, parameters + moving * 8)?,
                low: f32_at(d, parameters + moving * 8 + 4)?,
            });
            moving += 1;
        } else {
            return Err(format!("AN3 unsupported key type {k} at track {i}"));
        }
    }
    if moving != slots {
        return Err("AN3 track count does not match key stride".into());
    }
    let mut words = Vec::new();
    let segments;
    if slots == 0 {
        if keys_at != 0 || parameters != 0 {
            return Err("AN3 constant-only clip has unexpected key data".into());
        }
        segments = 0;
    } else {
        if parameters + moving * 8 != keys_at
            || keys_end < keys_at
            || (keys_end - keys_at) % group_bytes != 0
        {
            return Err("AN3 inconsistent parameter/key ranges".into());
        }
        segments = (keys_end - keys_at) / group_bytes;
        if segments < frame_count.div_ceil(4) {
            return Err("AN3 key data does not cover timeline".into());
        }
        bytes(d, keys_at, keys_end - keys_at)?;
        words.reserve((keys_end - keys_at) / 4);
        for p in (keys_at..keys_end).step_by(4) {
            words.push(u32_at(d, p)?);
        }
    }
    let name_bytes = bytes(d, 60, 32)?;
    let end = name_bytes
        .iter()
        .position(|v| *v == 0)
        .ok_or("AN3 unterminated name")?;
    let name = String::from_utf8_lossy(&name_bytes[..end]).into_owned();
    let node_flags = bytes(d, keys_end, node_count)?.to_vec();
    let padding = &d[keys_end + node_count..];
    if padding.len() > 3 || padding.iter().any(|v| *v != 0) {
        return Err("AN3 unsupported trailing flag-table padding".into());
    }
    Ok(Clip {
        name,
        node_count,
        frame_count,
        original_frame_count,
        channels,
        version,
        first_frame,
        node_flags,
        interpolation_flags,
        constants,
        tracks,
        words,
        slots,
        segments,
    })
}

impl Clip {
    /// A clip of host-baked rows: `frames[f][node]` = (tx,ty,tz,rx,ry,rz,sx,sy,sz) at stored frame f,
    /// sampled and interpolated (linearly) like a source clip. The timeline (stored/original frame
    /// counts, first frame) is the source clip's the rows were baked from.
    pub fn baked(
        name: String,
        frames: &[Vec<[f32; 9]>],
        node_flags: Vec<u8>,
        original_frame_count: usize,
        first_frame: u16,
        version: u8,
    ) -> Result<Clip, String> {
        let frame_count = frames.len();
        let node_count = node_flags.len();
        if frame_count == 0 || node_count == 0 || frames.iter().any(|f| f.len() != node_count) {
            return Err("Baked clip dimensions disagree".into());
        }
        if frames.iter().flatten().flatten().any(|v| !v.is_finite()) {
            return Err("Baked clip has a nonfinite value".into());
        }
        let tracks = (0..node_count * 9)
            .map(|i| Track::Baked(frames.iter().map(|f| f[i / 9][i % 9]).collect()))
            .collect();
        Ok(Clip {
            name,
            node_count,
            frame_count,
            original_frame_count,
            channels: 9,
            version,
            first_frame,
            node_flags,
            interpolation_flags: vec![0; node_count * 9],
            constants: Vec::new(),
            tracks,
            words: Vec::new(),
            slots: 0,
            segments: 0,
        })
    }

    /// Map zero-based original timeline position to stored frames using the measured
    /// native normal-evaluation rule. Native callers pass one-based frame numbers.
    /// Playback clock, wrapping and pose composition are separate responsibilities.
    pub fn sample_source_frame(&self, frame: f32) -> Result<Vec<[f32; 9]>, String> {
        if !frame.is_finite() {
            return Err("AN3 nonfinite source time".into());
        }
        if self.frame_count == 1 {
            return self.sample(0.0);
        }
        if self.original_frame_count <= 1 {
            return Err("AN3 invalid reduced timeline denominator".into());
        }
        let stored = (frame - f32::from(self.first_frame)) * (self.frame_count - 1) as f32
            / (self.original_frame_count - 1) as f32;
        self.sample(stored)
    }
    /// The two keys bracketing a source time and the fraction between them, as the quaternion sampler 0x563b00
    /// reads them: (left rows, right rows, fraction) with no per-channel interpolation flag (that table is read
    /// only by the Euler sampler 0x5667a0).
    pub fn sample_source_keys(&self, frame: f32) -> Result<(Vec<[f32; 9]>, Vec<[f32; 9]>, f32), String> {
        if !frame.is_finite() {
            return Err("AN3 nonfinite source time".into());
        }
        let stored = if self.frame_count == 1 {
            0.0
        } else {
            if self.original_frame_count <= 1 {
                return Err("AN3 invalid reduced timeline denominator".into());
            }
            (frame - f32::from(self.first_frame)) * (self.frame_count - 1) as f32 / (self.original_frame_count - 1) as f32
        };
        let t = stored.clamp(0.0, (self.frame_count - 1) as f32);
        let left = t.floor() as usize;
        let right = (left + 1).min(self.frame_count - 1);
        let rows = |f: usize| -> Vec<[f32; 9]> {
            (0..self.node_count)
                .map(|node| std::array::from_fn(|channel| self.scalar(&self.tracks[node * 9 + channel], f)))
                .collect()
        };
        Ok((rows(left), rows(right), t - left as f32))
    }

    fn scalar(&self, track: &Track, f: usize) -> f32 {
        match *track {
            Track::Constant(i) => self.constants[i],
            Track::Baked(ref values) => values[f.min(values.len() - 1)],
            Track::Curve { slot, scale, low } => {
                let segment = (f / 4).min(self.segments - 1);
                let next = (segment + 1).min(self.segments - 1);
                let a = self.words[segment * self.slots + slot];
                let b = self.words[next * self.slots + slot];
                let mix = ((a >> (8 + 6 * (f % 4))) & 63) as f32 / 63.0;
                low + scale * ((a & 255) as f32 + ((b & 255) as f32 - (a & 255) as f32) * mix)
            }
        }
    }

    /// Sample source scalar channels as (tx,ty,tz,rx,ry,rz,sx,sy,sz).
    /// Integer samples decode the stored curve; fractional samples interpolate
    /// adjacent scalar samples. Game-specific pose composition remains the host's job.
    pub fn sample(&self, frame: f32) -> Result<Vec<[f32; 9]>, String> {
        if !frame.is_finite() {
            return Err("AN3 nonfinite sample time".into());
        }
        let t = frame.clamp(0.0, (self.frame_count - 1) as f32);
        let left = t.floor() as usize;
        let right = (left + 1).min(self.frame_count - 1);
        let blend = t - left as f32;
        let scalar = |track: &Track, f: usize| -> f32 {
            match *track {
                Track::Constant(i) => self.constants[i],
                Track::Baked(ref values) => values[f.min(values.len() - 1)],
                Track::Curve { slot, scale, low } => {
                    let segment = (f / 4).min(self.segments - 1);
                    let next = (segment + 1).min(self.segments - 1);
                    let a = self.words[segment * self.slots + slot];
                    let b = self.words[next * self.slots + slot];
                    let mix = ((a >> (8 + 6 * (f % 4))) & 63) as f32 / 63.0;
                    low + scale * ((a & 255) as f32 + ((b & 255) as f32 - (a & 255) as f32) * mix)
                }
            }
        };
        let mut result = Vec::with_capacity(self.node_count);
        for node in 0..self.node_count {
            let mut row = [0.0; 9];
            for (channel, value) in row.iter_mut().enumerate() {
                let track = &self.tracks[node * 9 + channel];
                let a = scalar(track, left);
                let fraction = if self.interpolation_flags[node * 9 + channel] & 1 != 0 {
                    0.0
                } else {
                    blend
                };
                *value = a + (scalar(track, right) - a) * fraction;
                if !value.is_finite() {
                    return Err("AN3 sample overflow".into());
                }
            }
            result.push(row);
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn constant_fixture() -> Vec<u8> {
        let mut data = vec![0u8; 124];
        data[..4].copy_from_slice(b"4INA");
        for (at, value) in [(4, 1u16), (6, 1), (10, 1), (12, 9)] {
            data[at..at + 2].copy_from_slice(&value.to_le_bytes());
        }
        data[32..36].copy_from_slice(&0.001f32.to_le_bytes());
        for (at, value) in [(40, 92u32), (44, 94), (52, 121)] {
            data[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        data[92..94].copy_from_slice(&1000u16.to_le_bytes());
        for at in (94..112).step_by(2) {
            data[at..at + 2].copy_from_slice(&16u16.to_le_bytes());
        }
        data[121] = 3;
        data
    }
    #[test]
    fn parses_constant_track_and_flags() {
        let mut data = constant_fixture();
        let clip = parse(&data).unwrap();
        assert_eq!(clip.node_flags, vec![3]);
        assert_eq!(clip.sample(0.0).unwrap(), vec![[1.0; 9]]);
        assert_eq!(clip.sample_source_frame(100.0).unwrap(), vec![[1.0; 9]]);
        data[123] = 1;
        assert!(parse(&data).is_err());
    }
    #[test]
    fn parses_and_checks_relative_ani5_fixups() {
        let mut body = constant_fixture();
        body[..4].copy_from_slice(b"5INA");
        let slots = [24usize, 36, 40, 44, 48, 52, 56];
        for slot in slots {
            let absolute = u32_at(&body, slot).unwrap();
            if absolute != 0 {
                body[slot..slot + 4].copy_from_slice(&(absolute - slot as u32).to_le_bytes());
            }
        }
        let table = 4 + body.len();
        let mut wrapped = (table as u32).to_le_bytes().to_vec();
        wrapped.extend(body);
        wrapped.extend(7u32.to_le_bytes());
        for (i, slot) in slots.into_iter().enumerate() {
            let offset = (slot + 4) as i32 - (table + 4 + i * 4) as i32;
            wrapped.extend(offset.to_le_bytes());
        }
        let clip = parse(&wrapped).unwrap();
        assert_eq!(clip.version, 5);
        assert_eq!(clip.sample(0.0).unwrap(), vec![[1.0; 9]]);
        wrapped[table + 4] ^= 1;
        assert!(parse(&wrapped).is_err());
    }
    #[test]
    fn rejects_truncated_and_foreign_data() {
        assert!(parse(&[]).is_err());
        assert!(parse(&[0; 128]).is_err());
    }
    #[test]
    fn packed_curve_anchors_and_overlap() {
        let mut tracks = vec![Track::Constant(0); 9];
        tracks[0] = Track::Curve {
            slot: 0,
            scale: 2.0,
            low: -1.0,
        };
        let mut clip = Clip {
            name: "synthetic".into(),
            node_count: 1,
            frame_count: 8,
            original_frame_count: 8,
            channels: 9,
            version: 4,
            first_frame: 0,
            node_flags: vec![3],
            interpolation_flags: vec![0; 9],
            constants: vec![1.0],
            tracks,
            words: vec![10 | (21 << 14) | (42 << 20) | (63 << 26), 20],
            slots: 1,
            segments: 2,
        };
        assert_eq!(clip.sample(0.0).unwrap()[0][0], 19.0);
        assert_eq!(clip.sample(3.0).unwrap()[0][0], 39.0);
        assert_eq!(clip.sample(7.0).unwrap()[0][0], 39.0);
        let interpolated = clip.sample(0.5).unwrap()[0][0];
        assert!(interpolated > 19.0);
        clip.interpolation_flags[0] = 1;
        assert_eq!(clip.sample(0.5).unwrap()[0][0], 19.0);
        clip.interpolation_flags[0] = 0;
        assert!(clip.sample(f32::NAN).is_err());
        clip.original_frame_count = 15;
        clip.first_frame = 2;
        assert_eq!(clip.sample_source_frame(2.0).unwrap()[0][0], 19.0);
        assert_eq!(clip.sample_source_frame(8.0).unwrap()[0][0], 39.0);
        assert_eq!(clip.sample_source_frame(-5.0).unwrap()[0][0], 19.0);
        assert_eq!(clip.sample_source_frame(50.0).unwrap()[0][0], 39.0);
        assert!(clip.sample_source_frame(f32::NAN).is_err());
    }
}
