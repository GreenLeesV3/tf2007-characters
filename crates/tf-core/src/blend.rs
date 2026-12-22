//! Ordinary incoming scalar-pose blend before hierarchy composition.
//! Playback selection, transition durations and the alternate evaluator are separate.

/// Initialize the ordinary sampled context before an incoming blend. Raw track
/// values in an absent channel group do not become context values.
pub fn initialize(samples: &[[f32; 9]], flags: &[u8]) -> Result<Vec<[f32; 9]>, &'static str> {
    if samples.len() != flags.len()
        || samples.is_empty()
        || samples.iter().flatten().any(|v| !v.is_finite())
    {
        return Err("Invalid initial scalar context");
    }
    Ok(samples
        .iter()
        .zip(flags)
        .map(|(sample, flag)| {
            let mut row = *sample;
            for (group, bit) in [2, 1, 8].into_iter().enumerate() {
                if flag & bit == 0 {
                    row[group * 3..group * 3 + 3].fill(if group == 2 { 1.0 } else { 0.0 });
                }
            }
            row
        })
        .collect())
}

/// Blend an already initialized scalar context with incoming sampled channels.
/// Entries beyond the incoming prefix remain unchanged. Missing incoming groups
/// fade translation/rotation toward zero and scale toward one.
pub fn blend(
    current: &[[f32; 9]],
    current_flags: &[u8],
    incoming: &[[f32; 9]],
    incoming_flags: &[u8],
    weight: f32,
) -> Result<(Vec<[f32; 9]>, Vec<u8>), &'static str> {
    if current.is_empty()
        || current.len() != current_flags.len()
        || incoming.len() != incoming_flags.len()
        || !weight.is_finite()
        || !(0.0..=1.0).contains(&weight)
        || current
            .iter()
            .chain(incoming)
            .flatten()
            .any(|v| !v.is_finite())
    {
        return Err("Invalid scalar blend input");
    }
    let mut rows = current.to_vec();
    let mut flags = current_flags.to_vec();
    let w = f64::from(weight);
    for i in 0..current.len().min(incoming.len()) {
        flags[i] |= incoming_flags[i];
        for j in 0..9 {
            let a = f64::from(current[i][j]);
            let present = incoming_flags[i] & [2, 1, 8][j / 3] != 0;
            let value = if present {
                let mut difference = f64::from(incoming[i][j]) - a;
                if (3..6).contains(&j)
                    && (difference > f64::from(std::f32::consts::PI)
                        || difference < -f64::from(std::f32::consts::PI))
                {
                    let units = difference * 10430.3779296875;
                    if units < i32::MIN as f64 || units > i32::MAX as f64 {
                        return Err("Scalar blend angle exceeds native integer range");
                    }
                    difference = f64::from((units.trunc() as i32) as i16)
                        * f64::from(0.0000958738019107841f32);
                }
                a + w * difference
            } else if j >= 6 {
                a * (1.0 - w) + w
            } else {
                a * (1.0 - w)
            };
            rows[i][j] = value as f32;
            if !rows[i][j].is_finite() {
                return Err("Scalar blend overflow");
            }
        }
    }
    Ok((rows, flags))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn initial_context_uses_flags_instead_of_unreferenced_raw_values() {
        assert_eq!(
            initialize(&[[5.0; 9]], &[0]).unwrap()[0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0]
        );
        assert_eq!(initialize(&[[5.0; 9]], &[11]).unwrap()[0], [5.0; 9]);
    }
    #[test]
    fn missing_groups_fade_to_defaults_and_leave_unprocessed_tail() {
        let current = [[2.0; 9], [3.0; 9]];
        let (rows, flags) = blend(&current, &[3, 8], &[[5.0; 9]], &[8], 0.25).unwrap();
        assert_eq!(&rows[0][..6], &[1.5; 6]);
        assert_eq!(&rows[0][6..], &[2.75; 3]);
        assert_eq!(rows[1], current[1]);
        assert_eq!(flags, [11, 8]);
        let (rows, _) = blend(&current, &[3, 8], &[[5.0; 9]], &[0], 0.25).unwrap();
        assert_eq!(&rows[0][6..], &[1.75; 3]);
    }
    #[test]
    fn rotation_wrap_is_strict_and_absent_rotation_does_not_wrap() {
        let current = [[0.0; 9]];
        let mut incoming = [[0.0; 9]];
        incoming[0][3] = std::f32::consts::PI;
        assert_eq!(
            blend(&current, &[0], &incoming, &[1], 0.5).unwrap().0[0][3],
            std::f32::consts::PI * 0.5
        );
        incoming[0][3] += 0.001;
        assert!(blend(&current, &[0], &incoming, &[1], 0.5).unwrap().0[0][3] < 0.0);
        assert_eq!(
            blend(&incoming, &[1], &current, &[0], 0.5).unwrap().0[0][3],
            incoming[0][3] * 0.5
        );
    }
}
