//! Integer-angle rotation used by the ordinary animation hierarchy.
use glam::{Mat4, Vec4};
use std::sync::OnceLock;

const ANGLE_SCALE: f64 = 10430.3779296875;
const TABLE_STEP: f32 = f32::from_bits(0x39490fdb);
static SINE: OnceLock<Vec<f32>> = OnceLock::new();
static SINE_SINGLE: OnceLock<Vec<f32>> = OnceLock::new();

/// Recreate the source's float table, retaining the float32 step before the
/// extended-precision product/sine. Independent native vectors verify tolerance;
/// platform libm is not claimed bit-identical to every x87 FSIN implementation.
pub fn sine_table() -> &'static [f32] {
    SINE.get_or_init(|| {
        (0..32768)
            .map(|i| (f64::from(i) * f64::from(TABLE_STEP)).sin() as f32)
            .collect()
    })
}

/// The table as the running game builds it: the initialiser 0x61d880 runs after the Direct3D
/// device is created without FPU_PRESERVE (behaviour flags 0x24/0x44/0x84), so the x87 is at
/// 24-bit precision and the angle product is rounded to f32 before FSIN. Verified bit for bit
/// through the air-frame heading turn (tf-tool flight-suite, control word 0x7f).
pub fn sine_table_single() -> &'static [f32] {
    SINE_SINGLE.get_or_init(|| {
        (0..32768)
            .map(|i| f64::from(i as f32 * TABLE_STEP).sin() as f32)
            .collect()
    })
}

pub fn angle_units(radians: f32) -> Result<i32, &'static str> {
    let scaled = f64::from(radians) * ANGLE_SCALE;
    if !scaled.is_finite() || scaled < i32::MIN as f64 || scaled > i32::MAX as f64 {
        return Err("Animation angle exceeds native integer range");
    }
    Ok(scaled.trunc() as i32)
}

/// Process-wide x87 precision model for animation rotations, like the native control word:
/// false = extended precision (the default the 0x37f animation oracles verified), true = the
/// in-game 24-bit precision (Direct3D sets it before the sine table is built).
static IN_GAME_PRECISION: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub fn set_in_game_precision(on: bool) {
    IN_GAME_PRECISION.store(on, std::sync::atomic::Ordering::Relaxed);
}

pub fn in_game_precision() -> bool {
    IN_GAME_PRECISION.load(std::sync::atomic::Ordering::Relaxed)
}

pub fn from_radians(x: f32, y: f32, z: f32) -> Result<Mat4, &'static str> {
    if in_game_precision() {
        return Ok(from_units_single([angle_units_single(x)?, angle_units_single(y)?, angle_units_single(z)?]));
    }
    Ok(from_units([
        angle_units(x)?,
        angle_units(y)?,
        angle_units(z)?,
    ]))
}

pub fn from_units(angles: [i32; 3]) -> Mat4 {
    let table = sine_table();
    let pair = |angle: i32| {
        (
            f64::from(table[((angle >> 1) & 0x7fff) as usize]),
            f64::from(table[((angle.wrapping_add(0x4000) >> 1) & 0x7fff) as usize]),
        )
    };
    let (sx, cx) = pair(angles[0]);
    let (sy, cy) = pair(angles[1]);
    let (sz, cz) = pair(angles[2]);
    Mat4::from_cols(
        Vec4::new((cy * cz) as f32, (cy * sz) as f32, -sy as f32, 0.0),
        Vec4::new(
            ((cz * sy) * sx - sz * cx) as f32,
            ((sz * sy) * sx + cz * cx) as f32,
            (cy * sx) as f32,
            0.0,
        ),
        Vec4::new(
            ((cz * sy) * cx + sz * sx) as f32,
            (f64::from((sz * sy) as f32) * cx - cz * sx) as f32,
            (cy * cx) as f32,
            0.0,
        ),
        Vec4::W,
    )
}

/// `angle_units` at the in-game 24-bit precision: the product is rounded to f32 before the
/// truncating conversion.
pub fn angle_units_single(radians: f32) -> Result<i32, &'static str> {
    let scaled = radians * ANGLE_SCALE as f32;
    if !scaled.is_finite() || scaled < i32::MIN as f32 || scaled >= i32::MAX as f32 {
        return Err("Animation angle exceeds native integer range");
    }
    Ok(scaled.trunc() as i32)
}

/// `from_units` at the in-game 24-bit precision (every product and sum rounded to f32) with
/// the in-game table.
pub fn from_units_single(angles: [i32; 3]) -> Mat4 {
    let table = sine_table_single();
    let pair = |angle: i32| {
        (
            table[((angle >> 1) & 0x7fff) as usize],
            table[((angle.wrapping_add(0x4000) >> 1) & 0x7fff) as usize],
        )
    };
    let (sx, cx) = pair(angles[0]);
    let (sy, cy) = pair(angles[1]);
    let (sz, cz) = pair(angles[2]);
    Mat4::from_cols(
        Vec4::new(cy * cz, cy * sz, -sy, 0.0),
        Vec4::new((cz * sy) * sx - sz * cx, (sz * sy) * sx + cz * cx, cy * sx, 0.0),
        Vec4::new((cz * sy) * cx + sz * sx, (sz * sy) * cx - cz * sx, cy * cx, 0.0),
        Vec4::W,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn table_aliases_adjacent_units_and_wraps_full_turn() {
        assert_eq!(sine_table().len(), 32768);
        assert_eq!(from_units([20, 30, 40]), from_units([21, 31, 41]));
        assert_eq!(from_units([20, 30, 40]), from_units([65556, 65566, 65576]));
        assert!(
            from_units([0, 0, 16384])
                .transform_vector3(glam::Vec3::X)
                .distance(glam::Vec3::Y)
                < 2e-7
        );
    }
    #[test]
    fn conversion_truncates_signed_angles_and_rejects_overflow() {
        assert_eq!(angle_units(0.0001), Ok(1));
        assert_eq!(angle_units(-0.0001), Ok(-1));
        assert!(angle_units(f32::INFINITY).is_err());
        assert!(angle_units(f32::MAX).is_err());
    }
}

/// 0x652c90: asin in 16-bit angle units (bit-exact against the game, tf-tool nav-replay), in the game's f32 order (the FPU runs at 24-bit precision). m = min(√(1 -
/// x²), |x|); g = clamp((|x| - 0.7071068) · FLT_MAX, ±1) picks the branch (π/2 - asin √(1 - x²) above 1/√2);
/// sx = clamp(x · FLT_MAX, ±1); y = g · sx · m; r = (g · sx + sx) · π/4 - y - y³/6 - 0.075 y⁵ - 0.0446429 y⁷ -
/// 0.0303819 y⁹ (odd Taylor terms, each in the routine's own products), times 32768/π and truncated.
pub fn asin_units(x: f32) -> i16 {
    let one_minus = 1.0 - x * x;
    let c = if one_minus < 0.0 { 0.0 } else { one_minus.sqrt() };
    let ax = x.abs();
    let m = if c < ax { c } else { ax };
    let clamp1 = |v: f64| v.clamp(-1.0, 1.0) as f32;
    let g = clamp1((f64::from(ax) - f64::from(f32::from_bits(0x3f3504f3))) * f64::from(f32::MAX));
    let sx = clamp1(f64::from(x) * f64::from(f32::MAX));
    let q = g * sx;
    let y = q * m;
    let y2 = y * y;
    let y3 = y2 * y;
    let y4 = y2 * y2;
    let a = (q + sx) * f32::from_bits(0x3f490fd8);
    let b = a + (f32::from_bits(0xbe2aaac1) * y) * y2;
    let b = b + -y;
    let b = b + (y4 * f32::from_bits(0xbcf8e376)) * (y3 * y2);
    let b = b + (y3 * f32::from_bits(0xbd36db79)) * y4;
    let r = b + (y2 * f32::from_bits(0xbd99999a)) * y3;
    let v = r * f32::from_bits(0x4622f99a);
    v.trunc() as i32 as i16
}
