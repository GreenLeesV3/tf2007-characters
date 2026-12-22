//! Full affine pose composition for the measured ordinary PC hierarchy path.
//!
//! Matrices use column vectors. Outputs are already in the lab's Z-mirrored
//! coordinates: the native animation reflection and the host reflection cancel.
//! Rotation uses the measured integer-angle lookup table. Blending, callbacks and the alternate evaluator are outside
//! this function's claim; they must not be mistaken for verified runtime parity.

use glam::{Mat3, Mat4, Vec3};

#[derive(Debug, Clone)]
pub struct Pose {
    /// Local matrices can contain shear and must not be decomposed into TRS.
    pub local: Vec<Mat4>,
    /// Matrices in character model space, before its host/world transform.
    pub world: Vec<Mat4>,
    pub cumulative_scale: Vec<Vec3>,
    /// The native ordinary path evaluates the shorter of rig and clip counts.
    pub processed_nodes: usize,
    /// Extra rig outputs are explicitly identity, not a guessed bind pose.
    pub trailing_identity_nodes: usize,
}

/// Compose the measured hierarchy rules using raw NU20 record matrices and AN3
/// scalar rows `(tx, ty, tz, rx, ry, rz, sx, sy, sz)`.
///
/// `local_bind` establishes the rig extent but is deliberately not an absent-
/// channel fallback. Missing rotation means identity unless flag 0x20 selects the
/// record matrix. Missing scale inherits the parent's cumulative scale ledger,
/// without applying a bind scale to this node's matrix. The actual parent matrix
/// still participates in the final hierarchy multiplication.
pub fn compose_pose(
    local_bind: &[[f32; 16]],
    record: &[[f32; 16]],
    parents: &[Option<usize>],
    flags: &[u8],
    samples: &[[f32; 9]],
) -> Result<Pose, String> {
    compose_pose_with_root_callback(local_bind, record, parents, flags, samples, false)
}

/// The measured ordinary actor callback clears the first evaluated local root's
/// translation before descendants compose. The caller must establish its state
/// gate and CURRENT entry TRACKROOT flag; incoming TRACKROOT alone is insufficient.
pub fn compose_pose_with_root_callback(
    local_bind: &[[f32; 16]],
    record: &[[f32; 16]],
    parents: &[Option<usize>],
    flags: &[u8],
    samples: &[[f32; 9]],
    clear_first_translation: bool,
) -> Result<Pose, String> {
    let count = local_bind.len();
    if count == 0 || count > 255 || record.len() != count || parents.len() != count {
        return Err("Pose rig dimensions disagree or exceed the measured limit".into());
    }
    if flags.is_empty() || flags.len() != samples.len() || flags.len() > 4096 {
        return Err("Pose clip flag/sample dimensions disagree or exceed the limit".into());
    }
    for (i, parent) in parents.iter().enumerate() {
        if parent.is_some_and(|p| p >= i) {
            return Err(format!("Pose node {i} parent must precede its child"));
        }
    }
    let processed_nodes = count.min(samples.len());
    let mut pose = Pose {
        local: vec![Mat4::IDENTITY; count],
        world: vec![Mat4::IDENTITY; count],
        cumulative_scale: vec![Vec3::ONE; count],
        processed_nodes,
        trailing_identity_nodes: count - processed_nodes,
    };
    for i in 0..processed_nodes {
        let flag = flags[i];
        if flag & !0x7b != 0 {
            return Err(format!("Pose node {i} has unsupported flags {flag:#04x}"));
        }
        let row = samples[i];
        if row.iter().any(|v| !v.is_finite()) {
            return Err(format!("Pose node {i} has a nonfinite scalar"));
        }
        let record_matrix = Mat4::from_cols_array(&record[i]);
        if flag & 0x20 != 0 && !record_matrix.is_finite() {
            return Err(format!("Pose node {i} has a nonfinite record matrix"));
        }
        let mut local = if flag & 1 != 0 {
            let rotation = crate::rotation::from_radians(row[3], row[4], row[5])?;
            if flag & 0x20 != 0 {
                // Native rotation-only multiplication resets translation, unlike
                // the full record copy in the rotation-absent branch below.
                Mat4::from_mat3(Mat3::from_mat4(record_matrix)) * rotation
            } else {
                rotation
            }
        } else if flag & 0x20 != 0 {
            record_matrix
        } else {
            Mat4::IDENTITY
        };
        let parent_scale = parents[i]
            .map(|parent| pose.cumulative_scale[parent])
            .unwrap_or(Vec3::ONE);
        let mut cumulative = parent_scale;
        if flag & 8 != 0 {
            let scale = Vec3::new(row[6], row[7], row[8]);
            // Right multiplication scales basis columns, not translation.
            local *= Mat4::from_scale(scale);
            cumulative *= scale;
        }
        if flag & 0x10 != 0 {
            // A zero in ANY parent axis collapses all three reciprocals. This is
            // an exact zero branch, not an epsilon clamp or per-axis fallback.
            let inverse = if parent_scale.x == 0.0 || parent_scale.y == 0.0 || parent_scale.z == 0.0
            {
                Vec3::ZERO
            } else {
                Vec3::ONE / parent_scale
            };
            local = Mat4::from_scale(inverse) * local;
            cumulative *= inverse;
        }
        if flag & 2 != 0 {
            local.w_axis.x += row[0];
            local.w_axis.y += row[1];
            local.w_axis.z += row[2];
        }
        if clear_first_translation && i == 0 {
            local.w_axis.x = 0.0;
            local.w_axis.y = 0.0;
            local.w_axis.z = 0.0;
        }
        if parents[i].is_none() && flag & 0x40 != 0 {
            cumulative = Vec3::ONE;
        }
        let world = parents[i]
            .map(|parent| pose.world[parent] * local)
            .unwrap_or(local);
        if !local.is_finite() || !world.is_finite() || !cumulative.is_finite() {
            return Err(format!("Pose node {i} overflowed affine composition"));
        }
        pose.local[i] = local;
        pose.world[i] = world;
        pose.cumulative_scale[i] = cumulative;
    }
    Ok(pose)
}

/// The quaternion evaluator 0x5769a0 (taken by 0x577050 when context byte +6 is set; live: the in-game actor
/// path, research/notes/native-animation-oracle.md "Quaternion evaluator"). `rows` are the context's 48-byte
/// rows as 12 floats: T xyz (+pad), a unit quaternion xyzw, S xyz (+pad). Per node, in order:
/// - q = row quaternion when flag 1 (else identity); with a parent, q = parent_q (x) q (0x55fba0); the basis is
///   the rotation matrix of q (0x616a20): no scale inheritance and no shear, unlike the ordinary branch;
/// - flag 8: the basis is scaled by the row's S (0x61e630; the base scale is 1 without a root matrix);
/// - flag 2: translation = the row T through the parent's world matrix (0x611d70), or the row T at a root;
///   no translation: a child takes its parent's translation, a root keeps 0;
/// - the first root runs the actor root callback (here `clear_first_translation`, as compose_pose_with_root_callback).
/// Matrices are returned in the same convention as compose_pose (column vectors; the native final z mirror and
/// the host mirror cancel). `cumulative_scale` holds the per-node scale ledger the routine writes.
pub fn compose_pose_quaternion(
    parents: &[Option<usize>],
    flags: &[u8],
    rows: &[[f32; 12]],
    clear_first_translation: bool,
) -> Result<Pose, String> {
    let count = parents.len();
    if count == 0 || count > 255 {
        return Err("Pose rig dimensions exceed the measured limit".into());
    }
    if flags.is_empty() || flags.len() != rows.len() {
        return Err("Pose clip flag/row dimensions disagree".into());
    }
    for (i, parent) in parents.iter().enumerate() {
        if parent.is_some_and(|p| p >= i) {
            return Err(format!("Pose node {i} parent must precede its child"));
        }
    }
    let processed_nodes = count.min(rows.len());
    let mut pose = Pose {
        local: vec![Mat4::IDENTITY; count],
        world: vec![Mat4::IDENTITY; count],
        cumulative_scale: vec![Vec3::ONE; count],
        processed_nodes,
        trailing_identity_nodes: count - processed_nodes,
    };
    let mut quats = vec![[0.0f32, 0.0, 0.0, 1.0]; count];
    let mut callback = clear_first_translation;
    for i in 0..processed_nodes {
        let flag = flags[i];
        let row = rows[i];
        if row.iter().any(|v| !v.is_finite()) {
            return Err(format!("Pose node {i} has a nonfinite value"));
        }
        let local_q = if flag & 1 != 0 { [row[4], row[5], row[6], row[7]] } else { [0.0, 0.0, 0.0, 1.0] };
        let q = match parents[i] {
            // 0x55fba0 with EAX = the parent's quaternion a and ECX = this node's b.
            Some(p) => {
                let a = quats[p];
                let b = local_q;
                [
                    (a[0] * b[3] + a[1] * b[2] + a[3] * b[0]) - a[2] * b[1],
                    (a[2] * b[0] + a[1] * b[3] + a[3] * b[1]) - a[0] * b[2],
                    (a[0] * b[1] + a[3] * b[2] + a[2] * b[3]) - a[1] * b[0],
                    ((0.0 - b[0] * a[0]) + (0.0 - b[1] * a[1]) + (0.0 - b[2] * a[2])) - (0.0 - b[3] * a[3]),
                ]
            }
            None => local_q,
        };
        quats[i] = q;
        // 0x616a20 (row-vector memory order).
        let [x, y, z, w] = q;
        let (ww, xx, yy, zz) = (w * w, x * x, y * y, z * z);
        let (xy, xz, xw, yz, yw, zw) = (y * x + y * x, z * x + z * x, x * w + x * w, z * y + z * y, y * w + y * w, z * w + z * w);
        let ww_xx = ww - xx;
        let mut m = [
            ((xx + ww) - yy) - zz, zw + xy, xz - yw, 0.0,
            xy - zw, (yy + ww_xx) - zz, yz + xw, 0.0,
            yw + xz, yz - xw, (ww_xx - yy) + zz, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ];
        let mut scale = Vec3::ONE;
        if flag & 8 != 0 {
            scale = Vec3::new(row[8], row[9], row[10]);
            for (r, s) in [scale.x, scale.y, scale.z].into_iter().enumerate() {
                for c in 0..3 {
                    m[r * 4 + c] *= s;
                }
            }
        }
        if flag & 0x10 != 0 {
            scale = Vec3::ONE;
        }
        let mut world = Mat4::from_cols_array(&m);
        match parents[i] {
            Some(p) => {
                let parent = pose.world[p];
                world.w_axis = if flag & 2 != 0 {
                    parent.transform_point3(Vec3::new(row[0], row[1], row[2])).extend(1.0)
                } else {
                    parent.w_axis
                };
            }
            None => {
                if flag & 2 != 0 {
                    world.w_axis = Vec3::new(row[0], row[1], row[2]).extend(1.0);
                }
                if callback {
                    world.w_axis = Vec3::ZERO.extend(1.0);
                    callback = false;
                }
                if flag & 0x40 != 0 {
                    scale = Vec3::ONE;
                }
            }
        }
        if !world.is_finite() {
            return Err(format!("Pose node {i} overflowed"));
        }
        pose.local[i] = parents[i].map_or(world, |p| pose.world[p].inverse() * world);
        pose.world[i] = world;
        pose.cumulative_scale[i] = scale;
    }
    Ok(pose)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn root_callback_precedes_children_and_affects_only_first_node() {
        let records = [Mat4::IDENTITY.to_cols_array(); 3];
        let pose = compose_pose_with_root_callback(
            &records,
            &records,
            &[None, Some(0), None],
            &[2, 2, 2],
            &[[10.0, 20.0, 30.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0]; 3],
            true,
        )
        .unwrap();
        assert_eq!(pose.world[0].w_axis.truncate(), Vec3::ZERO);
        assert_eq!(pose.world[1].w_axis.truncate(), Vec3::new(10.0, 20.0, 30.0));
        assert_eq!(pose.world[2].w_axis.truncate(), Vec3::new(10.0, 20.0, 30.0));
    }
    fn near(a: Mat4, b: Mat4) {
        let error = a
            .to_cols_array()
            .into_iter()
            .zip(b.to_cols_array())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f32, f32::max);
        assert!(error < 2e-6, "matrix error {error}");
    }
    fn compose(
        records: &[Mat4],
        parents: &[Option<usize>],
        flags: &[u8],
        rows: &[[f32; 9]],
    ) -> Pose {
        let records: Vec<_> = records.iter().map(Mat4::to_cols_array).collect();
        compose_pose(
            &vec![Mat4::from_scale(Vec3::splat(7.0)).to_cols_array(); records.len()],
            &records,
            parents,
            flags,
            rows,
        )
        .unwrap()
    }
    #[test]
    fn inverse_parent_scale_preserves_noncommuting_full_affine_basis() {
        let parent_s = Vec3::new(2.0, 3.0, 4.0);
        let child_s = Vec3::new(0.5, 1.5, 2.5);
        let parent_r = crate::rotation::from_radians(0.0, 0.3, 0.0).unwrap();
        let child_r = crate::rotation::from_radians(0.0, 0.0, 0.7).unwrap();
        let p = compose(
            &[Mat4::IDENTITY; 2],
            &[None, Some(0)],
            &[9, 0x1b],
            &[
                [0.0, 0.0, 0.0, 0.0, 0.3, 0.0, 2.0, 3.0, 4.0],
                [5.0, 6.0, 7.0, 0.0, 0.0, 0.7, 0.5, 1.5, 2.5],
            ],
        );
        let expected_local = Mat4::from_translation(Vec3::new(5.0, 6.0, 7.0))
            * Mat4::from_scale(Vec3::ONE / parent_s)
            * child_r
            * Mat4::from_scale(child_s);
        near(p.local[1], expected_local);
        near(
            p.world[1],
            parent_r * Mat4::from_scale(parent_s) * expected_local,
        );
        assert!(
            p.local[1]
                .x_axis
                .truncate()
                .dot(p.local[1].y_axis.truncate())
                .abs()
                > 0.01
        );
        assert!((p.cumulative_scale[1] - child_s).length() < 1e-6);
    }
    #[test]
    fn any_zero_parent_axis_collapses_all_reciprocals_but_not_new_translation() {
        let p = compose(
            &[Mat4::IDENTITY; 2],
            &[None, Some(0)],
            &[8, 0x1b],
            &[
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 3.0],
                [4.0, 5.0, 6.0, 0.2, 0.3, 0.4, 1.0, 1.0, 1.0],
            ],
        );
        near(
            p.local[1],
            Mat4::from_translation(Vec3::new(4.0, 5.0, 6.0)) * Mat4::from_scale(Vec3::ZERO),
        );
        assert_eq!(p.cumulative_scale[1], Vec3::ZERO);
    }
    #[test]
    fn record_matrix_branch_uses_basis_order_and_distinct_translation_rule() {
        let record =
            Mat4::from_translation(Vec3::new(10.0, 20.0, 30.0)) * Mat4::from_rotation_x(0.6);
        let row = [1.0, 2.0, 3.0, 0.0, 0.8, 0.0, 1.0, 1.0, 1.0];
        let a = compose(&[record], &[None], &[0x23], &[row]);
        near(
            a.local[0],
            Mat4::from_translation(Vec3::new(1.0, 2.0, 3.0))
                * Mat4::from_rotation_x(0.6)
                * crate::rotation::from_radians(0.0, 0.8, 0.0).unwrap(),
        );
        let b = compose(&[record], &[None], &[0x22], &[row]);
        near(
            b.local[0],
            Mat4::from_translation(Vec3::new(1.0, 2.0, 3.0)) * record,
        );
    }
    #[test]
    fn absent_channels_do_not_invent_bind_values_and_root_flag_resets_only_ledger() {
        let row = [1.0, 2.0, 3.0, 0.4, 0.5, 0.6, 2.0, 3.0, 4.0];
        let p = compose(
            &[Mat4::IDENTITY; 2],
            &[None, Some(0)],
            &[0x48, 0],
            &[row, row],
        );
        near(p.local[0], Mat4::from_scale(Vec3::new(2.0, 3.0, 4.0)));
        near(p.local[1], Mat4::IDENTITY);
        near(p.world[1], p.local[0]);
        assert_eq!(p.cumulative_scale, vec![Vec3::ONE; 2]);
    }
    #[test]
    fn missing_scale_inherits_parent_ledger_for_later_compensation() {
        let row = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 3.0, 4.0];
        let p = compose(
            &[Mat4::IDENTITY; 3],
            &[None, Some(0), Some(1)],
            &[8, 0, 0x10],
            &[row; 3],
        );
        assert_eq!(p.cumulative_scale[1], Vec3::new(2.0, 3.0, 4.0));
        near(p.world[2], Mat4::IDENTITY);
    }
    #[test]
    fn shortened_clip_has_explicit_identity_tail_and_extra_clip_nodes_are_ignored() {
        let row = [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let p = compose(&[Mat4::IDENTITY; 2], &[None, Some(0)], &[2], &[row]);
        assert_eq!(p.processed_nodes, 1);
        assert_eq!(p.trailing_identity_nodes, 1);
        near(p.world[1], Mat4::IDENTITY);
        let q = compose(&[Mat4::IDENTITY], &[None], &[2, 2], &[row, row]);
        assert_eq!(q.processed_nodes, 1);
        assert_eq!(q.trailing_identity_nodes, 0);
    }
    #[test]
    fn quaternion_evaluator_composes_world_quaternions_and_parent_points() {
        // Parent turned 90 deg about y (q = (0, sin 45, 0, cos 45)) at (1, 0, 0); child offset (0, 0, 2) with no
        // rotation of its own: world rotation = the parent's, position = parent point + rotated offset (2, 0, 0)
        // in the row-vector frame; no scale inheritance (the child scale stays 1).
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let parent = [1.0, 0.0, 0.0, 0.0, 0.0, h, 0.0, h, 2.0, 2.0, 2.0, 0.0];
        let child = [0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 0.0];
        let p = compose_pose_quaternion(&[None, Some(0)], &[1 | 2 | 8, 2], &[parent, child], false).unwrap();
        // Parent: rotation scaled by 2, translation (1, 0, 0).
        assert!((p.world[0].w_axis.truncate() - Vec3::new(1.0, 0.0, 0.0)).length() < 1e-6);
        assert!((p.world[0].x_axis.truncate().length() - 2.0).abs() < 1e-5);
        // Child: same orientation as the parent, unscaled basis, point through the parent matrix.
        assert!((p.world[1].x_axis.truncate().length() - 1.0).abs() < 1e-5);
        let expected = p.world[0].transform_point3(Vec3::new(0.0, 0.0, 2.0));
        assert!((p.world[1].w_axis.truncate() - expected).length() < 1e-5);
        // A child without translation takes the parent's.
        let q = compose_pose_quaternion(&[None, Some(0)], &[2, 0], &[parent, child], false).unwrap();
        assert_eq!(q.world[1].w_axis, q.world[0].w_axis);
    }
    #[test]
    fn malformed_graph_unknown_flags_and_nonfinite_samples_fail() {
        let bind = [Mat4::IDENTITY.to_cols_array()];
        let mut row = [[0.0; 9]];
        assert!(compose_pose(&bind, &bind, &[Some(0)], &[0], &row).is_err());
        assert!(compose_pose(&bind, &bind, &[None], &[4], &row).is_err());
        assert!(compose_pose(&bind, &bind, &[None], &[0x80], &row).is_err());
        row[0][0] = f32::NAN;
        assert!(compose_pose(&bind, &bind, &[None], &[2], &row).is_err());
    }
}
