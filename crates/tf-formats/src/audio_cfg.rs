//! `Audio\Audio_ng.cfg` sample catalogue (loader 0x5bea60, private audio.md 2.1): `Audio 1.00`,
//! `Sample` lines of keyword/value pairs (a trailing bare `Group` marks a group leader) and
//! `Group <leader> <member>...` lines. Unknown words are skipped as natively. `;` starts a comment.

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sample {
    pub name: String,
    /// Path without extension (".wav" is appended on PC, 0x5be0db).
    pub fname: String,
    /// Playback rate in Hz (negative for 45 engine loops; meaning OPEN).
    pub pitch: i32,
    pub priority: i32,
    pub pan: f32,
    pub looping: bool,
    pub pitch_rnd: f32,
    /// 0..16383.
    pub volume: i32,
    pub volume_rnd: f32,
    pub near: f32,
    pub far: f32,
    pub global: bool,
    pub nofade: bool,
    pub fcat: i32,
    pub disable: bool,
    pub comment: bool,
    pub group_leader: bool,
    /// `rumble buzzTime rumbleStr rumbleSustain rumbleRelease` (console pad rumble; the PC build has no
    /// vibration output, controls.md 4.6). Kept so a host game can drive its own rumble.
    pub rumble: Option<[f32; 4]>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Catalogue {
    pub samples: Vec<Sample>,
    /// Groups as written: the leader, then the members (the leader is itself the first member).
    pub groups: Vec<Vec<String>>,
}

/// Split a line into tokens: quoted strings keep spaces; `;` outside quotes ends the line.
fn tokens(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut quoted = false;
    let mut had = false;
    for ch in line.chars() {
        match ch {
            '"' => {
                quoted = !quoted;
                had = true;
            }
            ';' if !quoted => break,
            c if c.is_whitespace() && !quoted => {
                if had || !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                    had = false;
                }
            }
            c => cur.push(c),
        }
    }
    if had || !cur.is_empty() {
        out.push(cur);
    }
    out
}

pub fn parse(text: &str) -> Catalogue {
    let mut c = Catalogue::default();
    for line in text.lines() {
        let t = tokens(line);
        let Some(first) = t.first() else { continue };
        if first.eq_ignore_ascii_case("Sample") {
            let mut s = Sample { volume: 16383, ..Sample::default() };
            let mut i = 1;
            while i < t.len() {
                let k = t[i].to_ascii_lowercase();
                let v = t.get(i + 1).map(String::as_str).unwrap_or("");
                let f = || v.parse::<f32>().unwrap_or(0.0);
                let n = || v.parse::<f32>().map(|x| x as i32).unwrap_or(0);
                let mut takes = true;
                match k.as_str() {
                    "name" => s.name = v.to_string(),
                    "fname" => s.fname = v.to_string(),
                    "pitch" => s.pitch = n(),
                    "pri" => s.priority = n(),
                    "pan" => s.pan = f(),
                    "pitch_rnd" => s.pitch_rnd = f(),
                    "volume" => s.volume = n(),
                    "volume_rnd" => s.volume_rnd = f(),
                    "near" => s.near = f(),
                    "far" => s.far = f(),
                    "fcat" => s.fcat = n(),
                    "rumble" => {
                        // Four values.
                        let mut r = [0.0f32; 4];
                        for (j, slot) in r.iter_mut().enumerate() {
                            *slot = t.get(i + 1 + j).and_then(|x| x.parse().ok()).unwrap_or(0.0);
                        }
                        s.rumble = Some(r);
                        i += 4;
                        takes = false;
                    }
                    "loop" => {
                        s.looping = true;
                        takes = false;
                    }
                    "global" => {
                        s.global = true;
                        takes = false;
                    }
                    "nofade" => {
                        s.nofade = true;
                        takes = false;
                    }
                    "disable" => {
                        s.disable = true;
                        takes = false;
                    }
                    "comment" => {
                        s.comment = true;
                        takes = false;
                    }
                    "group" => {
                        s.group_leader = true;
                        takes = false;
                    }
                    // Unknown words (stray numbers in the shipped file) are skipped.
                    _ => takes = false,
                }
                i += if takes { 2 } else { 1 };
            }
            c.samples.push(s);
        } else if first.eq_ignore_ascii_case("Group") && t.len() >= 2 {
            c.groups.push(t[1..].to_vec());
        }
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_samples_and_groups() {
        let text = "Audio 1.00\nSample name \"Throw_Sma\" fname \"Audio\\_SoundFX\\Chars\\whoosh_by_sm_1\" pitch 22050 pitch_rnd 0.20 volume 13000 volume_rnd -0.50 Near 10 Far 100 GLOBAL Group\nSample name \"Car\" fname \"a\" pitch -22050 LOOP volume 10000 ; comment\nGroup \"Throw_Sma\" \"Throw_Sma_2\" ;\"x\"\n";
        let c = parse(text);
        assert_eq!(c.samples.len(), 2);
        let r = parse("Sample name \"Boom\" fname \"b\" rumble 0.3 0.8 0.1 0.2 volume 9000
");
        assert_eq!(r.samples[0].rumble, Some([0.3, 0.8, 0.1, 0.2]));
        assert_eq!(r.samples[0].volume, 9000);
        let s = &c.samples[0];
        assert_eq!((s.name.as_str(), s.pitch, s.volume, s.near, s.far, s.global, s.group_leader), ("Throw_Sma", 22050, 13000, 10.0, 100.0, true, true));
        assert_eq!(s.fname, "Audio\\_SoundFX\\Chars\\whoosh_by_sm_1");
        assert!((s.volume_rnd + 0.5).abs() < 1e-6);
        assert_eq!((c.samples[1].pitch, c.samples[1].looping), (-22050, true));
        assert_eq!(c.groups, vec![vec!["Throw_Sma".to_string(), "Throw_Sma_2".to_string()]]);
    }
}
