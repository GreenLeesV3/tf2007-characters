//! Measured ordinary forward cyclic/held timelines. Other native modes remain separate.

/// Held clips preserve the endpoint and report completion only after crossing it.
pub fn advance_hold(
    frame: f32,
    delta_frames: f32,
    original_frames: usize,
    first_frame: u16,
) -> Result<(f32, bool), &'static str> {
    if !frame.is_finite()
        || !delta_frames.is_finite()
        || frame < -1.0
        || delta_frames < 0.0
        || original_frames == 0
    {
        return Err("Invalid held animation input");
    }
    let endpoint = original_frames as f32 + f32::from(first_frame) - 1.0;
    let next = frame + delta_frames;
    if !next.is_finite() {
        return Err("Held animation overflow");
    }
    Ok((next.min(endpoint), next > endpoint))
}

/// Zero-based equivalent of the native external frame accumulator. Matched
/// NEXTANIM defaults can begin at external zero (host -1), before the first pose.
/// The caller supplies the frame increment after rate/timestep/speed-factor evaluation.
pub fn advance_cycle(
    frame: f32,
    delta_frames: f32,
    original_frames: usize,
    first_frame: u16,
) -> Result<f32, &'static str> {
    if !frame.is_finite()
        || !delta_frames.is_finite()
        || frame < -1.0
        || delta_frames < 0.0
        || original_frames == 0
    {
        return Err("Invalid ordinary cyclic animation input");
    }
    let span = original_frames as f32 + f32::from(first_frame) - 1.0;
    if span == 0.0 {
        return Ok(0.0);
    }
    let mut next = frame + delta_frames;
    if !next.is_finite() || next / span > 10_000.0 {
        return Err("Animation increment exceeds bounded evaluation budget");
    }
    // Keep the endpoint itself; the native branch wraps strictly after it.
    while next > span {
        next -= span;
    }
    Ok(next)
}

/// Reverse playback, the negative-frame branch of the clock 0x536870 (0x536fc2..0x537007) [Observed]: the frame
/// drops by |delta|; while the native frame is below 0 (this zero-based frame below -1) it wraps up by L - 1 and the
/// completion counter (+0x58) increments. No flag clamps the low end: a held reverse clip wraps too, and its
/// first wrap is its completion. Returns the new frame and the number of wraps. Activation starts a clip at
/// native frame 1 (here 0) unless the request carries the start-at-end flag 8 (native L, here L - 1).
pub fn advance_reverse(
    frame: f32,
    delta_frames: f32,
    original_frames: usize,
    first_frame: u16,
) -> Result<(f32, u32), &'static str> {
    if !frame.is_finite() || !delta_frames.is_finite() || delta_frames > 0.0 || original_frames == 0 {
        return Err("Invalid reverse animation input");
    }
    let span = original_frames as f32 + f32::from(first_frame) - 1.0;
    let mut next = frame + delta_frames;
    if span <= 0.0 {
        return Ok((next.max(-1.0), 0));
    }
    if !next.is_finite() || -next / span > 10_000.0 {
        return Err("Animation decrement exceeds bounded evaluation budget");
    }
    let mut wraps = 0;
    while next < -1.0 {
        next += span;
        wraps += 1;
    }
    Ok((next, wraps))
}

#[cfg(test)]
mod tests {
    #[test]
    fn reverse_wraps_below_native_zero_and_counts() {
        // L = 31 (span 30): native frame 1 -> 0.5 -> 0 -> -0.5 (wraps to 29.5 native).
        let (f, w) = super::advance_reverse(0.0, -0.5, 31, 0).unwrap();
        assert_eq!((f, w), (-0.5, 0));
        let (f, w) = super::advance_reverse(-0.5, -0.5, 31, 0).unwrap();
        assert_eq!((f, w), (-1.0, 0));
        let (f, w) = super::advance_reverse(-1.0, -0.5, 31, 0).unwrap();
        assert_eq!((f, w), (28.5, 1));
    }

    use super::*;
    #[test]
    fn held_completion_requires_crossing_endpoint() {
        assert_eq!(advance_hold(-1.0, 0.5, 26, 0), Ok((-0.5, false)));
        assert_eq!(advance_hold(24.5, 0.5, 26, 0), Ok((25.0, false)));
        assert_eq!(advance_hold(25.0, 0.5, 26, 0), Ok((25.0, true)));
        assert_eq!(advance_hold(0.0, 0.0, 1, 0), Ok((0.0, false)));
        assert_eq!(advance_hold(0.0, 1.0, 1, 0), Ok((0.0, true)));
    }
    #[test]
    fn preserves_endpoint_then_wraps_and_handles_start_offset() {
        assert_eq!(advance_cycle(-1.0, 0.5, 120, 0), Ok(-0.5));
        assert!(advance_cycle(-1.01, 0.5, 120, 0).is_err());
        assert_eq!(advance_cycle(118.5, 0.5, 120, 0), Ok(119.0));
        assert_eq!(advance_cycle(119.0, 0.5, 120, 0), Ok(0.5));
        assert_eq!(advance_cycle(119.0, 119.0, 120, 0), Ok(119.0));
        assert_eq!(advance_cycle(0.0, 120.0, 120, 2), Ok(120.0));
        assert_eq!(advance_cycle(0.0, 123.0, 120, 2), Ok(2.0));
        assert_eq!(advance_cycle(0.0, 1.0, 1, 0), Ok(0.0));
        assert!(advance_cycle(0.0, f32::NAN, 120, 0).is_err());
        assert!(advance_cycle(0.0, 1e9, 2, 0).is_err());
    }
}
