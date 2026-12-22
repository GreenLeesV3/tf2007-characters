//! Settled, equal-priority animation requests. The caller owns the pending
//! request, both animation clocks, and actor state; this is not a full scheduler.
use crate::anim_config::Entry;

/// A settled primary record. There must be no incoming blend when calling decide.
#[derive(Clone, Copy, Debug)]
pub struct Active {
    pub entry: usize,
    pub external_frame: f32,
    /// Original frame count plus the clip's first-frame field.
    pub endpoint: f32,
    pub completions: i32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub destination_entry: usize,
    pub start_external_frame: f32,
    pub blend_duration: f32,
    /// Only matched zero-duration transitions promote during activation.
    /// Unmatched zero-duration requests promote in the elapsed clock update.
    pub immediate_promotion: bool,
    /// Index within the outgoing entry's ordered NEXTANIM records.
    pub matched_transition: Option<usize>,
    /// The matched record's MATCHCYCLE: the incoming frame = outgoing progress x incoming L (overrides FROM).
    pub match_cycle: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Decision {
    Unchanged,
    /// `hold`: the matched record had HOLD; natively flag 2 is set before the lock test, so it stays set.
    RejectedLock { threshold: f32, hold: bool },
    Accepted(Plan),
}

fn supported_entry(entry: &Entry) -> Result<(), String> {
    if !entry.activation_limits.is_empty() {
        return Err(format!(
            "Unsupported animation declaration scope: {:?}",
            entry.activation_limits
        ));
    }
    if entry.file.is_none() {
        return Err("Activation requires a skeletal clip in this subset".into());
    }
    if !entry.rate.is_finite() || entry.rate < 0.0 {
        return Err("Activation requires a finite forward rate".into());
    }
    if !entry.blend.is_finite()
        || entry.blend < 0.0
        || !entry.blend_out.is_finite()
        || !entry.lock_before.is_finite()
    {
        return Err("Invalid activation entry timing".into());
    }
    for command in &entry.commands {
        if [
            "blendpriority",
            "priority",
            "speedrate",
            "framedistance",
            "speedratecycle",
            "cycledistance",
            "ratecontrol",
            "distance",
            "speed",
            "exitframe",
            "loopframe",
            "storeanim",
            "lockafter",
            "nextanimauto",
        ]
        .iter()
        .any(|key| command.key.eq_ignore_ascii_case(key))
        {
            return Err(format!(
                "Activation directive {} requires extended policy",
                command.key
            ));
        }
    }
    // NEXTANIMAUTO records are ordinary NEXTANIM records for matching (0x535a40 scans them all); only the clock
    // acts on them by itself (0x536dd5, the host's job).
    Ok(())
}

/// Resolve one ordinary request against a settled primary. Only lock-bypass bit2
/// and the ordinary walk/run reversible bit64 are accepted. With no incoming
/// record, a reversible request for the primary is simply unchanged.
///
/// Rejected requests remain the caller's pending request; rejection is not an
/// instruction to discard them. No HOLD completion boolean participates in the
/// timing lock: its exact endpoint already satisfies a normalized lock of one.
pub fn decide(
    entries: &[Entry],
    current: Active,
    requested_group: &str,
    flags: u32,
) -> Result<Decision, String> {
    if flags & !(2 | 64) != 0 {
        return Err(format!("Unsupported activation flags {flags:#x}"));
    }
    if !current.external_frame.is_finite()
        || current.external_frame < 0.0
        || !current.endpoint.is_finite()
        || current.endpoint <= 0.0
        || current.completions < 0
    {
        return Err("Invalid primary activation clock".into());
    }
    let outgoing = entries
        .get(current.entry)
        .ok_or("Missing primary animation entry")?;
    let requested = entries
        .iter()
        .position(|entry| entry.group.eq_ignore_ascii_case(requested_group))
        .ok_or_else(|| format!("Requested animation group {requested_group} missing"))?;
    supported_entry(outgoing)?;
    if outgoing.group.eq_ignore_ascii_case(requested_group) {
        return Ok(Decision::Unchanged);
    }
    // The transition selector stores its normalized query as float32 before
    // comparing interval endpoints. The lock below compares without that store.
    let ratio = (f64::from(current.external_frame) / f64::from(current.endpoint)) as f32;
    let mut matched = None;
    for (index, next) in outgoing.next_anims.iter().enumerate() {
        if !next.target_group.eq_ignore_ascii_case(requested_group) {
            continue;
        }
        if [
            next.start,
            next.end,
            next.from,
            next.blend,
            next.lock_before,
        ]
        .iter()
        .any(|v| !v.is_finite())
        {
            return Err("Invalid NEXTANIM timing".into());
        }
        // Unsupported modifiers may affect eligibility itself. Do not treat a
        // partially understood record as a harmless miss in its requested group.
        if !next.unsupported.is_empty() {
            return Err(format!(
                "Unsupported NEXTANIM policy for {}: {:?}",
                requested_group, next.unsupported
            ));
        }
        let position = if next.frame_window {
            current.external_frame
        } else {
            ratio
        };
        if next.start <= position
            && position <= next.end
            && current.completions >= i32::from(next.after)
        {
            matched = Some(index);
            break;
        }
    }
    let next = matched.map(|index| &outgoing.next_anims[index]);
    // GROUP redirects to the first declared entry of that group. GROUPENTRY has
    // different group-identity behavior and remains explicitly outside this API.
    if next.is_some_and(|n| n.group_entry.is_some()) {
        return Err("NEXTANIM GROUPENTRY requires separate active-group identity".into());
    }
    let destination_entry = if let Some(group) = next.and_then(|n| n.group.as_deref()) {
        entries
            .iter()
            .position(|entry| entry.group.eq_ignore_ascii_case(group))
            .ok_or_else(|| format!("NEXTANIM destination group {group} missing"))?
    } else {
        requested
    };
    let incoming = &entries[destination_entry];
    supported_entry(incoming)?;
    let lock = next
        .filter(|n| n.lock_before >= 0.0)
        .map_or(outgoing.lock_before, |n| n.lock_before);
    if flags & 2 == 0 && lock > 0.0 {
        let position = if lock <= 1.0 {
            f64::from(current.external_frame) / f64::from(current.endpoint)
        } else {
            f64::from(current.external_frame)
        };
        if position < f64::from(lock) {
            return Ok(Decision::RejectedLock { threshold: lock, hold: next.is_some_and(|n| n.hold) });
        }
    }
    let base_blend = if outgoing.blend_out >= 0.0 {
        outgoing.blend_out
    } else {
        incoming.blend
    };
    let blend_duration = next
        .filter(|n| n.blend >= 0.0)
        .map_or(base_blend, |n| n.blend);
    let start_external_frame = next.map_or(1.0, |n| n.from);
    if start_external_frame < 0.0 {
        return Err("Negative NEXTANIM starting frames require extended clock policy".into());
    }
    Ok(Decision::Accepted(Plan {
        destination_entry,
        start_external_frame,
        blend_duration,
        immediate_promotion: next.is_some() && blend_duration == 0.0,
        matched_transition: matched,
        match_cycle: next.is_some_and(|n| n.match_cycle),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn entries(outgoing: &str, incoming: &str) -> Vec<Entry> {
        crate::anim_config::parse(&crate::directives(&format!(
            "ANIMGROUP launch\nANIMENTRY launch jump.an3\nHOLD\n{outgoing}\nENDANIMGROUP\nANIMGROUP cycle\nANIMENTRY cycle fall.an3\n{incoming}\nENDANIMGROUP"
        ))).unwrap()
    }
    fn active(frame: f32) -> Active {
        Active {
            entry: 0,
            external_frame: frame,
            endpoint: 32.0,
            completions: 0,
        }
    }
    fn plan(decision: Decision) -> Plan {
        match decision {
            Decision::Accepted(plan) => plan,
            other => panic!("Expected accepted: {other:?}"),
        }
    }
    #[test]
    fn held_endpoint_unlocks_without_a_completion_flag() {
        let rows = entries("LOCKBEFORE 0.1\nNEXTANIM cycle LOCKBEFORE 1 BLEND 0.2", "");
        assert!(rows[0].hold);
        assert_eq!(
            decide(&rows, active(31.999), "cycle", 0).unwrap(),
            Decision::RejectedLock { threshold: 1.0, hold: false }
        );
        let p = plan(decide(&rows, active(32.0), "cycle", 0).unwrap());
        assert_eq!(p.start_external_frame, 0.0);
        assert_eq!(p.blend_duration, 0.2);
        assert!(!p.immediate_promotion);
    }
    #[test]
    fn nextanim_hold_reports_the_hold_flag_even_when_locked() {
        // Barricade spin_hook_idle: NEXTANIM spin_hook_walk LOCKBEFORE 1.0 BLEND 0.0 HOLD (ANIM-2).
        let rows = entries("NEXTANIM cycle LOCKBEFORE 1.0 BLEND 0.0 HOLD", "");
        assert!(rows[0].next_anims[0].hold && rows[0].next_anims[0].unsupported.is_empty());
        assert_eq!(
            decide(&rows, active(16.0), "cycle", 0).unwrap(),
            Decision::RejectedLock { threshold: 1.0, hold: true }
        );
        assert!(matches!(decide(&rows, active(32.0), "cycle", 0).unwrap(), Decision::Accepted(_)));
    }
    #[test]
    fn entry_lock_units_zero_override_and_explicit_bypass() {
        let rows = entries("LOCKBEFORE 5", "");
        assert_eq!(
            decide(&rows, active(4.5), "cycle", 0).unwrap(),
            Decision::RejectedLock { threshold: 5.0, hold: false }
        );
        assert!(matches!(
            decide(&rows, active(5.0), "cycle", 0).unwrap(),
            Decision::Accepted(_)
        ));
        assert!(matches!(
            decide(&rows, active(1.0), "cycle", 2).unwrap(),
            Decision::Accepted(_)
        ));
        let rows = entries("LOCKBEFORE 1\nNEXTANIM cycle LOCKBEFORE 0", "");
        assert!(matches!(
            decide(&rows, active(1.0), "cycle", 0).unwrap(),
            Decision::Accepted(_)
        ));
    }
    #[test]
    fn matched_zero_promotes_immediately_unmatched_zero_starts_at_one() {
        let plain = entries("", "BLEND 0");
        let p = plan(decide(&plain, active(10.0), "cycle", 0).unwrap());
        assert_eq!(p.start_external_frame, 1.0);
        assert!(!p.immediate_promotion);
        assert_eq!(p.matched_transition, None);
        let matched = entries("NEXTANIM cycle BLEND 0", "BLEND 0.4");
        let p = plan(decide(&matched, active(10.0), "cycle", 0).unwrap());
        assert_eq!(p.start_external_frame, 0.0);
        assert!(p.immediate_promotion);
    }
    #[test]
    fn ordered_inclusive_windows_completion_count_and_blend_precedence() {
        let rows = entries(
            "BLENDOUT 0.3\nNEXTANIM cycle BETWEEN 1/4 1/2 AFTER 1 BLEND 0.1\nNEXTANIM cycle BETWEEN 1/4 1/2 BLEND 0.2",
            "BLEND 0.4",
        );
        let p = plan(decide(&rows, active(8.0), "cycle", 0).unwrap());
        assert_eq!((p.matched_transition, p.blend_duration), (Some(1), 0.2));
        let mut current = active(16.0);
        current.completions = 1;
        let p = plan(decide(&rows, current, "cycle", 0).unwrap());
        assert_eq!((p.matched_transition, p.blend_duration), (Some(0), 0.1));
        let p = plan(decide(&rows, active(17.0), "cycle", 0).unwrap());
        assert_eq!((p.matched_transition, p.blend_duration), (None, 0.3));
    }
    #[test]
    fn group_redirect_frame_window_from_and_unsupported_rules() {
        let rows = crate::anim_config::parse(&crate::directives(
            "ANIMGROUP launch\nANIMENTRY launch a.an3\nNEXTANIM cycle BETWEENFRAME 2 4 GROUP recovery FROMFRAME 3\nENDANIMGROUP\nANIMGROUP cycle\nANIMENTRY cycle b.an3\nENDANIMGROUP\nANIMGROUP recovery\nANIMENTRY recovery c.an3\nBLEND 0.5\nENDANIMGROUP"
        )).unwrap();
        let p = plan(decide(&rows, active(2.0), "cycle", 0).unwrap());
        assert_eq!(p.destination_entry, 2);
        assert_eq!(p.start_external_frame, 3.0);
        assert_eq!(p.blend_duration, 0.5);
        assert_eq!(
            decide(&rows, active(2.0), "launch", 64).unwrap(),
            Decision::Unchanged
        );
        assert!(decide(&rows, active(2.0), "cycle", 4).is_err());
        // MATCHCYCLE is supported (ANIM-2): the plan carries it.
        let m = plan(decide(&entries("NEXTANIM cycle MATCHCYCLE", ""), active(10.0), "cycle", 0).unwrap());
        assert!(m.match_cycle);
        for command in [
            "NEXTANIMAUTO cycle",
            "BLENDPRIORITY 1",
            "SPEEDRATE 2",
        ] {
            assert!(
                decide(&entries(command, ""), active(10.0), "cycle", 0).is_err(),
                "{command}"
            );
        }
    }
}
