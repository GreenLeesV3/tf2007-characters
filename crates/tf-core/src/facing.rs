//! Measured wrapped integer-angle seek. Target selection and native atan lookup
//! are separate from this kernel; a full turn is 65,536 units.

/// Seek using the source's ordinary response exponent. The caller owns the
/// special-state branches and invokes this after movement/contact resolution.
pub fn ordinary(current: u16, target: u16, dt: f32) -> Result<u16, &'static str> {
    if !dt.is_finite() || dt < 0.0 {
        return Err("Invalid facing timestep");
    }
    seek(current, target, 1.0 - 2.0_f32.powf(-8.888_889 * dt))
}

/// The flagged seek (actor+0x62c bit 0x800): exponent 4, or 20 for actor category 12.
pub fn with_exponent(current: u16, target: u16, dt: f32, exponent: f32) -> Result<u16, &'static str> {
    if !dt.is_finite() || dt < 0.0 {
        return Err("Invalid facing timestep");
    }
    seek(current, target, 1.0 - 2.0_f32.powf(-exponent * dt))
}

pub fn seek(current: u16, target: u16, alpha: f32) -> Result<u16, &'static str> {
    if !alpha.is_finite() || !(0.0..=1.0).contains(&alpha) {
        return Err("Invalid facing response");
    }
    let delta = target.wrapping_sub(current) as i16;
    // Truncate the complete sum, not just the change. The signed representation
    // and the negative choice for exactly half a turn are source behavior.
    let result = f64::from(current as i16) + f64::from(delta) * f64::from(alpha);
    Ok((result.trunc() as i32) as u16)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wrap_half_turn_and_endpoints() {
        assert_eq!(seek(65530, 10, 0.5), Ok(2));
        assert_eq!(seek(10, 65530, 0.5), Ok(2));
        assert_eq!(seek(0, 32768, 0.5), Ok(49152));
        assert_eq!(seek(40000, 1000, 0.0), Ok(40000));
        assert_eq!(seek(40000, 1000, 1.0), Ok(1000));
    }
    #[test]
    fn truncates_sum_once_and_uses_ordinary_response() {
        assert_eq!(seek(65526, 65529, 0.5), Ok(65528));
        let half_time = 1.0 / 8.888_889;
        assert_eq!(ordinary(0, 16000, half_time), Ok(8000));
        assert!(ordinary(0, 0, f32::NAN).is_err());
        assert!(seek(0, 0, -0.1).is_err());
    }
}
