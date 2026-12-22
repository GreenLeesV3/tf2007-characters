//! RIFF/WAVE reader for the shipped audio (private audio.md 1.2): linear PCM (format tag 1),
//! 16-bit, 1-2 channels; chunks walked in order, unknown chunks skipped, `smpl` loops kept.

#[derive(Debug, Clone, PartialEq)]
pub struct Wav {
    pub channels: u16,
    pub sample_rate: u32,
    /// Interleaved 16-bit samples.
    pub samples: Vec<i16>,
    /// `smpl` loop (start, end) in sample frames, when present.
    pub loops: Vec<(u32, u32)>,
}

impl Wav {
    pub fn frames(&self) -> usize {
        self.samples.len() / usize::from(self.channels.max(1))
    }
}

fn u16_at(b: &[u8], o: usize) -> Result<u16, String> {
    b.get(o..o + 2).map(|s| u16::from_le_bytes([s[0], s[1]])).ok_or_else(|| "WAV truncated".into())
}

fn u32_at(b: &[u8], o: usize) -> Result<u32, String> {
    b.get(o..o + 4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]])).ok_or_else(|| "WAV truncated".into())
}

pub fn parse(b: &[u8]) -> Result<Wav, String> {
    if b.get(0..4) != Some(b"RIFF") || b.get(8..12) != Some(b"WAVE") {
        return Err("Not a RIFF/WAVE file".into());
    }
    let riff_end = (u32_at(b, 4)? as usize).saturating_add(8).min(b.len());
    let mut at = 12;
    let mut format: Option<(u16, u16, u32, u16)> = None;
    let mut samples = None;
    let mut loops = Vec::new();
    while at + 8 <= riff_end {
        let id = &b[at..at + 4];
        let size = u32_at(b, at + 4)? as usize;
        let body = at + 8;
        let end = body.checked_add(size).filter(|e| *e <= b.len()).ok_or("WAV chunk overruns the file")?;
        match id {
            b"fmt " => {
                if size < 16 {
                    return Err("WAV fmt chunk too small".into());
                }
                format = Some((u16_at(b, body)?, u16_at(b, body + 2)?, u32_at(b, body + 4)?, u16_at(b, body + 14)?));
            }
            b"data" => {
                let (tag, channels, _, bits) = format.ok_or("WAV data before fmt")?;
                if tag != 1 || bits != 16 || !(1..=2).contains(&channels) {
                    return Err(format!("Unsupported WAV format tag {tag}, {bits} bits, {channels} channels"));
                }
                samples = Some(b[body..end].chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]])).collect::<Vec<_>>());
            }
            b"smpl" => {
                // 36-byte header, loop count at +28, loops of 24 bytes (start +8, end +12).
                let count = u32_at(b, body + 28).unwrap_or(0) as usize;
                for i in 0..count.min(16) {
                    let o = body + 36 + 24 * i;
                    if let (Ok(s), Ok(e)) = (u32_at(b, o + 8), u32_at(b, o + 12)) {
                        loops.push((s, e));
                    }
                }
            }
            _ => {}
        }
        at = end + (size & 1);
    }
    let (_, channels, sample_rate, _) = format.ok_or("WAV has no fmt chunk")?;
    Ok(Wav { channels, sample_rate, samples: samples.ok_or("WAV has no data chunk")?, loops })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wav(extra: &[u8]) -> Vec<u8> {
        let mut d = Vec::new();
        let data: Vec<u8> = [1i16, -2, 300].iter().flat_map(|v| v.to_le_bytes()).collect();
        let body_len = 4 + 8 + 16 + 8 + data.len() + extra.len();
        d.extend(b"RIFF");
        d.extend((body_len as u32).to_le_bytes());
        d.extend(b"WAVE");
        d.extend(b"fmt ");
        d.extend(16u32.to_le_bytes());
        d.extend(1u16.to_le_bytes());
        d.extend(1u16.to_le_bytes());
        d.extend(22050u32.to_le_bytes());
        d.extend(44100u32.to_le_bytes());
        d.extend(2u16.to_le_bytes());
        d.extend(16u16.to_le_bytes());
        d.extend(b"data");
        d.extend((data.len() as u32).to_le_bytes());
        d.extend(&data);
        d.extend(extra);
        d
    }

    #[test]
    fn reads_pcm_and_skips_trailing_chunks() {
        let mut extra = Vec::new();
        extra.extend(b"bext");
        extra.extend(3u32.to_le_bytes());
        extra.extend([0u8; 4]);
        let w = parse(&wav(&extra)).unwrap();
        assert_eq!((w.channels, w.sample_rate, w.samples.clone()), (1, 22050, vec![1, -2, 300]));
        assert!(parse(b"RIFX0000WAVE").is_err());
    }
}
