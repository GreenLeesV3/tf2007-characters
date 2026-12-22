//! Ordered animation declarations; event data is retained separately from execution.
use crate::Directive;
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct LayerWindow {
    pub start: f32,
    pub end: f32,
    pub set: u16,
    pub clear: u16,
}
impl LayerWindow {
    pub fn apply(&self, ratio: f32, mask: u16) -> u16 {
        if self.start <= ratio && ratio <= self.end {
            (mask | self.set) & !self.clear
        } else {
            mask
        }
    }
}
#[derive(Debug, Clone, Serialize)]
pub struct NextAnim {
    pub target_group: String,
    pub group: Option<String>,
    pub group_entry: Option<String>,
    pub start: f32,
    pub end: f32,
    /// BETWEENFRAME and FROMFRAME share the native frame-window flag.
    pub frame_window: bool,
    pub after: i8,
    /// Matched transitions default to external frame zero.
    pub from: f32,
    /// Negative values leave the ordinary incoming/outgoing blend choice intact.
    pub blend: f32,
    /// Negative values leave the outgoing entry's lock intact.
    pub lock_before: f32,
    pub automatic: bool,
    /// MATCHCYCLE (record flag 1): the incoming clip starts at the outgoing progress (ANIM-2).
    pub match_cycle: bool,
    /// HOLD / CYCLEOFF (record +0x29 bit 7): a match sets controller flag 2 (+0xd8), so the primary clip clamps at its
    /// end instead of cycling (0x535b20; host: activation::Decision `hold`).
    pub hold: bool,
    /// Words the native parser does not register (e.g. FRAME): ignored, kept for reporting (ANIM-2).
    pub ignored: Vec<String>,
    /// Retained modifiers outside the settled activation subset.
    pub unsupported: Vec<String>,
}

fn next_anim(row: &Directive) -> Result<NextAnim, String> {
    let mut next = NextAnim {
        target_group: row
            .arguments
            .first()
            .ok_or("NEXTANIM missing target")?
            .clone(),
        group: None,
        group_entry: None,
        start: 0.0,
        end: 1.0,
        frame_window: false,
        after: 0,
        from: 0.0,
        blend: -1.0,
        lock_before: -1.0,
        automatic: row.key.eq_ignore_ascii_case("NEXTANIMAUTO"),
        match_cycle: false,
        hold: false,
        ignored: Vec::new(),
        unsupported: Vec::new(),
    };
    let mut i = 1;
    while i < row.arguments.len() {
        let token = &row.arguments[i];
        i += 1;
        let argument = |at: usize| {
            row.arguments
                .get(at)
                .map(String::as_str)
                .ok_or_else(|| format!("{} line {} missing {} argument", row.key, row.line, token))
        };
        match token.to_ascii_lowercase().as_str() {
            "between" | "betweenframe" => {
                next.start = number(argument(i)?)?;
                next.end = number(argument(i + 1)?)?;
                next.frame_window |= token.eq_ignore_ascii_case("BETWEENFRAME");
                i += 2;
            }
            "from" | "fromframe" => {
                next.from = number(argument(i)?)?;
                next.frame_window |= token.eq_ignore_ascii_case("FROMFRAME");
                i += 1;
            }
            "blend" => {
                next.blend = number(argument(i)?)?;
                i += 1;
            }
            "lockbefore" => {
                next.lock_before = number(argument(i)?)?;
                i += 1;
            }
            "group" => {
                next.group = Some(argument(i)?.into());
                i += 1;
            }
            "groupentry" => {
                next.group_entry = Some(argument(i)?.into());
                i += 1;
            }
            "after" => {
                let value = argument(i)?;
                // Integer token parser 0x65e400 -> CRT atol 0x663cd0 [Observed]: leading blanks, an optional sign,
                // then digits up to the first other character ("0.23" -> 0, Megatron's strafe_idle AUTO record).
                next.after = atol(value) as i8;
                i += 1;
            }
            "matchcycle" => next.match_cycle = true,
            "hold" | "cycleoff" => next.hold = true,
            "freeze" | "freezecurrent" | "always" | "blendvel" => next.unsupported.push(token.clone()),
            _ => next.ignored.push(token.clone()),
        }
    }
    Ok(next)
}

#[derive(Debug, Clone, Serialize)]
pub struct Entry {
    pub group: String,
    pub name: String,
    /// Name-only native entries carry events without loading a skeletal clip.
    pub file: Option<String>,
    pub rate: f32,
    pub blend: f32,
    pub blend_out: f32,
    pub lock_before: f32,
    pub hold: bool,
    pub track_root: bool,
    /// Source terrain radius and vertical ratio; further TERRINFO tokens remain raw.
    pub terrain: [f32; 2],
    pub layers: Vec<LayerWindow>,
    pub next_anims: Vec<NextAnim>,
    /// Source declarations whose activation scope has not been implemented.
    pub activation_limits: Vec<String>,
    /// Complete ordered source commands, including commands the host does not yet execute.
    pub commands: Vec<Directive>,
}
/// CRT `atol` semantics (0x663cd0): skip leading white space, optional sign, decimal digits until the first other
/// character; no digits -> 0; overflow wraps as the 32-bit accumulator does.
pub fn atol(value: &str) -> i32 {
    let s = value.trim_start();
    let (negative, digits) = match s.as_bytes().first() {
        Some(b'-') => (true, &s[1..]),
        Some(b'+') => (false, &s[1..]),
        _ => (false, s),
    };
    let mut n: i32 = 0;
    for b in digits.bytes().take_while(u8::is_ascii_digit) {
        n = n.wrapping_mul(10).wrapping_add(i32::from(b - b'0'));
    }
    if negative { n.wrapping_neg() } else { n }
}
pub fn number(value: &str) -> Result<f32, String> {
    let parse = |s: &str| {
        s.parse::<f32>()
            .map_err(|_| format!("Invalid animation number {value}"))
    };
    let value = if let Some((a, b)) = value.split_once('/') {
        parse(a)? / parse(b)?
    } else {
        parse(value)?
    };
    if value.is_finite() {
        Ok(value)
    } else {
        Err("Nonfinite animation number".into())
    }
}
pub fn parse<'a>(rows: impl IntoIterator<Item = &'a Directive>) -> Result<Vec<Entry>, String> {
    let mut out = Vec::new();
    let mut group: Option<String> = None;
    let mut current: Option<Entry> = None;
    let mut default_rate = 24.0;
    let mut default_blend = 0.0;
    let mut default_track_root = false;
    let mut default_terrain = [0.3, 1.0];
    let mut default_activation_limits = Vec::new();
    for row in rows {
        let key = row.key.to_ascii_lowercase();
        let arg = |i: usize| {
            row.arguments
                .get(i)
                .map(String::as_str)
                .ok_or_else(|| format!("{} line {} missing argument {}", row.key, row.line, i))
        };
        match key.as_str() {
            "animgroup" => {
                if group.is_some() || current.is_some() {
                    return Err("Nested animation group".into());
                }
                group = Some(arg(0)?.to_string());
            }
            "endanimgroup" => {
                if group.take().is_none() {
                    return Err("Unbalanced animation group".into());
                }
                if let Some(entry) = current.take() {
                    out.push(entry);
                }
            }
            "animentry" => {
                if current.is_some() {
                    return Err("Nested animation entry".into());
                }
                current = Some(Entry {
                    group: group.clone().ok_or("Animation entry outside group")?,
                    name: arg(0)?.into(),
                    file: row.arguments.get(1).cloned(),
                    rate: default_rate,
                    blend: default_blend,
                    blend_out: -1.0,
                    lock_before: -1.0,
                    hold: false,
                    track_root: default_track_root,
                    terrain: default_terrain,
                    layers: Vec::new(),
                    next_anims: Vec::new(),
                    activation_limits: default_activation_limits.clone(),
                    commands: Vec::new(),
                });
            }
            "endanimentry" => out.push(current.take().ok_or("Unbalanced animation entry")?),
            "rate" | "framerate" => {
                let rate = number(arg(0)?)?;
                if let Some(c) = &mut current {
                    c.rate = rate;
                } else {
                    default_rate = rate;
                }
            }
            "blend" | "blendin" => {
                let blend = number(arg(0)?)?;
                if blend < 0.0 {
                    return Err("Negative animation blend".into());
                }
                if let Some(c) = &mut current {
                    c.blend = blend;
                } else {
                    default_blend = blend;
                }
            }
            "blendout" | "lockbefore" => {
                let value = number(arg(0)?)?;
                if let Some(c) = &mut current {
                    if key == "blendout" {
                        c.blend_out = value;
                    } else {
                        c.lock_before = value;
                    }
                } else {
                    // Some attachment files declare these outside an entry.
                    // Keep imports usable without inventing inherited lock rules.
                    default_activation_limits
                        .push(format!("{} outside an entry at line {}", row.key, row.line));
                }
            }
            "nextanim" | "ifnextanim" | "nextanimauto" => {
                let next = next_anim(row)?;
                current
                    .as_mut()
                    .ok_or("NEXTANIM outside animation entry")?
                    .next_anims
                    .push(next);
            }
            "hold" | "cycleoff" => {
                if let Some(c) = &mut current {
                    c.hold = true;
                }
            }
            "loop" | "cycleon" => {
                if let Some(c) = &mut current {
                    c.hold = false;
                }
            }
            "trackroot" => {
                if let Some(c) = &mut current {
                    c.track_root = true;
                } else {
                    default_track_root = true;
                }
            }
            "terrinfo" => {
                let terrain = [number(arg(0)?)?, number(arg(1)?)?];
                if let Some(c) = &mut current {
                    c.terrain = terrain;
                } else {
                    default_terrain = terrain;
                }
            }
            "activelayersmaskon" => {
                let c = current
                    .as_mut()
                    .ok_or("Layer window outside animation entry")?;
                let mut window = LayerWindow {
                    start: number(arg(0)?)?,
                    end: number(arg(1)?)?,
                    set: 0,
                    clear: 0,
                };
                let mut clearing = false;
                for token in row.arguments.iter().skip(2) {
                    if token.eq_ignore_ascii_case("set") {
                        clearing = false;
                    } else if token.eq_ignore_ascii_case("clear") {
                        clearing = true;
                    } else {
                        let bit: u32 = token.parse().map_err(|_| "Invalid layer index")?;
                        if bit >= 16 {
                            return Err("Layer mask exceeds native u16".into());
                        }
                        if clearing {
                            window.clear |= 1 << bit;
                        } else {
                            window.set |= 1 << bit;
                        }
                    }
                }
                c.layers.push(window);
            }
            _ => {}
        }
        if let Some(c) = &mut current {
            if key != "animentry" {
                c.commands.push(row.clone());
            }
        }
    }
    if current.is_some() || group.is_some() {
        return Err("Unterminated animation declaration".into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn terrain_defaults_inherit_and_entry_override_is_local() {
        let rows = crate::directives(
            "ANIMGROUP a\nANIMENTRY a a.an3\nENDANIMGROUP\nTERRINFO 2 3 7\nANIMGROUP b\nANIMENTRY b b.an3\nTERRINFO 4 5 6\nENDANIMENTRY\nANIMENTRY c c.an3\nENDANIMGROUP",
        );
        let entries = parse(&rows).unwrap();
        assert_eq!(entries[0].terrain, [0.3, 1.0]);
        assert_eq!(entries[1].terrain, [4.0, 5.0]);
        assert_eq!(entries[2].terrain, [2.0, 3.0]);
        assert_eq!(entries[1].commands[0].arguments, ["4", "5", "6"]);
    }
    #[test]
    fn unsupported_modifier_scope_is_retained_without_rejecting_import() {
        let rows = crate::directives("LOCKBEFORE 1\nANIMGROUP a\nANIMENTRY a a.an3\nENDANIMGROUP");
        let entries = parse(&rows).unwrap();
        assert_eq!(entries[0].lock_before, -1.0);
        assert_eq!(entries[0].activation_limits.len(), 1);
    }
    #[test]
    fn transition_metadata_preserves_order_aliases_and_unimplemented_tokens() {
        let rows = crate::directives(
            "ANIMGROUP launch\nANIMENTRY launch jump.an3\nLOCKBEFORE 1/2\nBLENDOUT 0.3\nCYCLEOFF\nNEXTANIM fall BETWEEN 1/4 1 AFTER 257 GROUP recovery FROM 0 BLEND 0.1 LOCKBEFORE 0\nIFNEXTANIM fall BETWEENFRAME 2 7 FROMFRAME 3 MATCHCYCLE\nNEXTANIMAUTO fall AFTER 0.23\nENDANIMGROUP",
        );
        let entries = parse(&rows).unwrap();
        let e = &entries[0];
        assert_eq!(e.lock_before, 0.5);
        assert_eq!(e.blend_out, 0.3);
        assert!(e.hold);
        assert_eq!(e.next_anims.len(), 3);
        let next = &e.next_anims[0];
        assert_eq!((next.start, next.end, next.after), (0.25, 1.0, 1));
        assert_eq!(next.group.as_deref(), Some("recovery"));
        assert_eq!((next.from, next.blend, next.lock_before), (0.0, 0.1, 0.0));
        assert!(!next.frame_window);
        assert!(e.next_anims[1].frame_window);
        assert!(e.next_anims[1].unsupported.is_empty() && e.next_anims[1].match_cycle);
        assert!(e.next_anims[2].automatic);
        assert!(e.next_anims[2].unsupported.is_empty());
        assert_eq!(e.next_anims[2].after, 0);
        assert_eq!((super::atol(" 12x"), super::atol("-3"), super::atol("x")), (12, -3, 0));
        assert_eq!(e.commands.last().unwrap().key, "NEXTANIMAUTO");
    }
    #[test]
    fn root_tracking_default_is_copied_to_subsequent_entries() {
        let rows = crate::directives(
            "ANIMGROUP a\nANIMENTRY a a.an3\nENDANIMGROUP\nTRACKROOT\nANIMGROUP b\nANIMENTRY b b.an3\nENDANIMGROUP",
        );
        let entries = parse(&rows).unwrap();
        assert!(!entries[0].track_root);
        assert!(entries[1].track_root);
    }
    #[test]
    fn preserves_group_binding_defaults_and_ordered_events() {
        let rows = crate::directives(
            "RATE 30\nANIMGROUP transform\nANIMENTRY named actual.an3\nHOLD\nACTIVELAYERSMASKON 1/4 1 set 0 2 clear 1\nACTIVATEPOI fist 0 1 GENERAL HIT\nENDANIMENTRY\nENDANIMGROUP\n",
        );
        let entries = parse(&rows).unwrap();
        assert_eq!(entries.len(), 1);
        let e = &entries[0];
        assert_eq!(e.group, "transform");
        assert_eq!(e.file.as_deref(), Some("actual.an3"));
        assert!(e.hold);
        assert_eq!(e.rate, 30.0);
        assert_eq!(e.layers[0].apply(0.25, 2), 5);
        assert_eq!(e.layers[0].apply(0.249, 2), 2);
        assert_eq!(e.layers[0].apply(1.0, 2), 5);
        assert_eq!(e.commands.last().unwrap().key, "ACTIVATEPOI");
        assert!(number("1/0").is_err());
        assert!(parse(&crate::directives("ANIMGROUP broken")).is_err());
    }
    #[test]
    fn group_end_closes_entry_and_name_only_entries_have_no_clip() {
        let rows = crate::directives(
            "ANIMGROUP example\nANIMENTRY event_only\nHOLD\nENDANIMGROUP\nANIMGROUP second\nANIMENTRY named clip.an3\nENDANIMENTRY\nENDANIMGROUP",
        );
        let entries = parse(&rows).unwrap();
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0].file, None);
        assert!(entries[0].hold);
        assert_eq!(entries[1].file.as_deref(), Some("clip.an3"));
    }
}
