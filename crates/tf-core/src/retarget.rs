//! EXTENSION (not native): carry one rig's animation onto another rig whose bones share names, for
//! characters the shipped data leaves without locomotion (Ratchet). The game has no such code; every
//! result of this module is labelled as an extension by its callers.
//!
//! Rule: each rig's own idle frame 0 is its reference pose. A mapped target bone takes the donor
//! bone's world rotation relative to the donor reference, applied to the target reference
//! (`world_t = world_d * ref_d^T * ref_t`); unmapped bones keep their reference local rotation.
//! Translations (bone offsets) stay the target's own, except the first translating node under the
//! root (the pelvis), which carries the donor's motion relative to its reference scaled by the
//! pelvis height ratio. Rows are written back through the target's node flags (record rotation
//! 0x20 x Euler, `rotation::from_radians` order) so the native pose composer evaluates them.
use glam::{Mat3, Mat4, Vec3};

/// The parts of a rig the retarget reads (from the model: `nu20::Bone`).
#[derive(Debug, Clone)]
pub struct Rig {
    pub names: Vec<String>,
    pub parents: Vec<Option<usize>>,
    pub bind_local: Vec<[f32; 16]>,
    pub record: Vec<[f32; 16]>,
}

/// One clip pose: node flags and sampled rows (tx,ty,tz,rx,ry,rz,sx,sy,sz).
#[derive(Debug, Clone)]
pub struct Pose<'a> {
    pub flags: &'a [u8],
    pub rows: &'a [[f32; 9]],
}

#[derive(Debug, Clone)]
pub struct Plan {
    /// Target node -> donor node (by bone name without its namespace prefix).
    pub map: Vec<Option<usize>>,
    target_flags: Vec<u8>,
    target_rest: Vec<[f32; 9]>,
    target_parents: Vec<Option<usize>>,
    target_record: Vec<Mat3>,
    target_ref_world: Vec<Mat3>,
    target_ref_local: Vec<Mat3>,
    donor: Rig,
    donor_ref_world: Vec<Mat3>,
    donor_ref_rows: Vec<[f32; 9]>,
    /// (target pelvis, donor pelvis, height ratio).
    pelvis: Option<(usize, usize, f32)>,
    /// Mapped root nodes (no parent): (target, donor); they take the donor root's translation whenever the clip
    /// translates it. Node 0's translation is the
    /// root motion the controller reads (root_motion.rs), so it follows the donor's, scaled like the pelvis.
    roots: Vec<(usize, usize)>,
}

pub fn bone_key(name: &str) -> String {
    name.rsplit(':').next().unwrap_or(name).to_ascii_lowercase()
}

fn rotation(m: &[f32; 16]) -> Mat3 {
    let m = Mat3::from_mat4(Mat4::from_cols_array(m));
    Mat3::from_cols(m.x_axis.normalize_or_zero(), m.y_axis.normalize_or_zero(), m.z_axis.normalize_or_zero())
}

/// Local rotation of one node as the pose composer builds it (flags 1 and 0x20; scale ignored).
fn local_rotation(flag: u8, row: &[f32; 9], record: Mat3) -> Result<Mat3, String> {
    let euler = || -> Result<Mat3, String> {
        Ok(Mat3::from_mat4(crate::rotation::from_radians(row[3], row[4], row[5]).map_err(String::from)?))
    };
    Ok(match (flag & 1 != 0, flag & 0x20 != 0) {
        (true, true) => record * euler()?,
        (true, false) => euler()?,
        (false, true) => record,
        (false, false) => Mat3::IDENTITY,
    })
}

/// Euler angles (x, y, z) with `rotation::from_radians(x, y, z)` == R (R = Rz * Ry * Rx).
pub fn euler(r: Mat3) -> [f32; 3] {
    let sy = (-r.x_axis.z).clamp(-1.0, 1.0);
    let y = sy.asin();
    if sy.abs() < 0.999_999 {
        [r.y_axis.z.atan2(r.z_axis.z), y, r.x_axis.y.atan2(r.x_axis.x)]
    } else {
        // Gimbal lock: put the whole yaw in x.
        [(-r.z_axis.y).atan2(r.y_axis.y), y, 0.0]
    }
}

fn world_rotations(parents: &[Option<usize>], locals: &[Mat3]) -> Vec<Mat3> {
    let mut world: Vec<Mat3> = Vec::with_capacity(locals.len());
    for (i, l) in locals.iter().enumerate() {
        let w = parents[i].filter(|p| *p < i).map_or(*l, |p| world[p] * *l);
        world.push(w);
    }
    world
}

fn pose_locals(flags: &[u8], rows: &[[f32; 9]], record: &[Mat3]) -> Result<Vec<Mat3>, String> {
    (0..record.len())
        .map(|i| match (flags.get(i), rows.get(i)) {
            (Some(f), Some(r)) => local_rotation(*f, r, record[i]),
            _ => Ok(Mat3::IDENTITY),
        })
        .collect()
}

fn pelvis(parents: &[Option<usize>], flags: &[u8]) -> Option<usize> {
    (0..parents.len()).find(|&i| flags.get(i).is_some_and(|f| f & 2 != 0) && parents[i].is_some_and(|p| parents[p].is_none()))
}

impl Plan {
    /// `aliases` = (target bone, donor bone) pairs (namespace-stripped, any case); empty = match by
    /// bone name.
    pub fn new(target: &Rig, target_ref: Pose, donor: &Rig, donor_ref: Pose, aliases: &[(String, String)]) -> Result<Plan, String> {
        let n = target.names.len();
        if target.parents.len() != n || target.record.len() != n || target_ref.flags.len() != n || target_ref.rows.len() != n {
            return Err("Retarget: target rig and reference pose disagree".into());
        }
        let m = donor.names.len();
        if donor.parents.len() != m || donor.record.len() != m || donor_ref.flags.len() != m || donor_ref.rows.len() != m {
            return Err("Retarget: donor rig and reference pose disagree".into());
        }
        let keys: Vec<String> = donor.names.iter().map(|n| bone_key(n)).collect();
        let map: Vec<Option<usize>> = target
            .names
            .iter()
            .map(|t| {
                let t = bone_key(t);
                let want = if aliases.is_empty() {
                    Some(t)
                } else {
                    aliases.iter().find(|(a, _)| bone_key(a) == t).map(|(_, b)| bone_key(b))
                };
                want.and_then(|w| keys.iter().position(|k| *k == w))
            })
            .collect();
        if map.iter().flatten().count() == 0 {
            return Err("Retarget: no bone names in common".into());
        }
        let target_record: Vec<Mat3> = target.record.iter().map(rotation).collect();
        let donor_record: Vec<Mat3> = donor.record.iter().map(rotation).collect();
        let target_ref_local = pose_locals(target_ref.flags, target_ref.rows, &target_record)?;
        let target_ref_world = world_rotations(&target.parents, &target_ref_local);
        let donor_ref_world = world_rotations(&donor.parents, &pose_locals(donor_ref.flags, donor_ref.rows, &donor_record)?);
        let pelvis = match (pelvis(&target.parents, target_ref.flags), pelvis(&donor.parents, donor_ref.flags)) {
            (Some(t), Some(d)) if map[t] == Some(d) => {
                let (ht, hd) = (target_ref.rows[t][1], donor_ref.rows[d][1]);
                (hd.abs() > 1e-4).then_some((t, d, ht / hd))
            }
            _ => None,
        };
        let roots: Vec<(usize, usize)> = (0..n)
            .filter(|&i| target.parents[i].is_none())
            .filter_map(|i| map[i].map(|j| (i, j)))
            .collect();
        let mut target_flags = target_ref.flags.to_vec();
        for &(t, _) in &roots {
            target_flags[t] |= 2;
        }
        Ok(Plan {
            map,
            target_flags,
            target_rest: target_ref.rows.to_vec(),
            target_parents: target.parents.clone(),
            target_record,
            target_ref_world,
            target_ref_local,
            donor: donor.clone(),
            donor_ref_world,
            donor_ref_rows: donor_ref.rows.to_vec(),
            pelvis,
            roots,
        })
    }

    pub fn target_flags(&self) -> &[u8] {
        &self.target_flags
    }

    pub fn pelvis_ratio(&self) -> Option<f32> {
        self.pelvis.map(|p| p.2)
    }

    /// Target rows for one donor pose. `previous` (the last baked rows) keeps Euler channels
    /// continuous so interpolation between baked frames never takes the long way round.
    pub fn bake(&self, donor: Pose, previous: Option<&[[f32; 9]]>) -> Result<Vec<[f32; 9]>, String> {
        let donor_record: Vec<Mat3> = self.donor.record.iter().map(rotation).collect();
        let donor_world = world_rotations(&self.donor.parents, &pose_locals(donor.flags, donor.rows, &donor_record)?);
        let n = self.target_rest.len();
        let mut world: Vec<Mat3> = Vec::with_capacity(n);
        let mut rows = self.target_rest.clone();
        for i in 0..n {
            let parent = self.target_parents[i].filter(|p| *p < i).map(|p| world[p]);
            let w = match self.map[i] {
                Some(j) => donor_world[j] * self.donor_ref_world[j].transpose() * self.target_ref_world[i],
                None => parent.map_or(self.target_ref_local[i], |p| p * self.target_ref_local[i]),
            };
            world.push(w);
            let flag = self.target_flags[i];
            if self.map[i].is_some() && flag & 1 != 0 {
                let local = parent.map_or(w, |p| p.transpose() * w);
                let e = if flag & 0x20 != 0 { self.target_record[i].transpose() * local } else { local };
                let mut angles = euler(e);
                if let Some(prev) = previous.and_then(|p| p.get(i)) {
                    for (k, a) in angles.iter_mut().enumerate() {
                        let tau = std::f32::consts::TAU;
                        *a += ((prev[3 + k] - *a) / tau).round() * tau;
                    }
                }
                rows[i][3..6].copy_from_slice(&angles);
            }
        }
        if let Some((t, d, ratio)) = self.pelvis {
            let delta = Vec3::from_slice(&donor.rows[d][0..3]) - Vec3::from_slice(&self.donor_ref_rows[d][0..3]);
            let at = Vec3::from_slice(&self.target_rest[t][0..3]) + delta * ratio;
            rows[t][0..3].copy_from_slice(&at.to_array());
        }
        let ratio = self.pelvis.map_or(1.0, |p| p.2);
        // The clip's own flags decide (an idle reference may leave the root still while a move clip translates it).
        for &(t, d) in self.roots.iter().filter(|&&(_, d)| donor.flags.get(d).is_some_and(|f| f & 2 != 0)) {
            let delta = Vec3::from_slice(&donor.rows[d][0..3]) - Vec3::from_slice(&self.donor_ref_rows[d][0..3]);
            let at = Vec3::from_slice(&self.target_rest[t][0..3]) + delta * ratio;
            rows[t][0..3].copy_from_slice(&at.to_array());
        }
        if rows.iter().flatten().any(|v| !v.is_finite()) {
            return Err("Retarget produced a nonfinite row".into());
        }
        Ok(rows)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_round_trips_the_native_rotation_order() {
        for (x, y, z) in [(0.3f32, -0.4f32, 1.2f32), (-2.0, 0.1, 0.5), (1.0, 1.2, -2.9)] {
            let r = Mat3::from_mat4(crate::rotation::from_radians(x, y, z).unwrap());
            let e = euler(r);
            let back = Mat3::from_mat4(crate::rotation::from_radians(e[0], e[1], e[2]).unwrap());
            assert!((back - r).to_cols_array().iter().all(|v| v.abs() < 2e-3), "{x} {y} {z} -> {e:?}");
        }
    }

    fn rig(names: &[&str], records: Vec<Mat3>) -> Rig {
        Rig {
            names: names.iter().map(|s| s.to_string()).collect(),
            parents: (0..names.len()).map(|i| i.checked_sub(1)).collect(),
            bind_local: vec![Mat4::IDENTITY.to_cols_array(); names.len()],
            record: records.into_iter().map(|r| Mat4::from_mat3(r).to_cols_array()).collect(),
        }
    }

    #[test]
    fn donor_motion_transfers_through_different_record_frames() {
        // Same chain, different record rotations: the target follows the donor's world motion.
        let t = rig(&["T:Root", "T:Pelvis", "T:Head"], vec![Mat3::IDENTITY, Mat3::from_rotation_y(3.0), Mat3::from_rotation_x(1.0)]);
        let d = rig(&["Root", "Pelvis", "Head", "Extra"], vec![Mat3::IDENTITY; 4]);
        let flags_t = [0x41u8, 0x23, 0x21];
        let flags_d = [0x41u8, 0x03, 0x01, 0x01];
        let t_ref = [[0.0; 9], [0.0, 4.2, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0], [0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0]];
        let d_ref = [[0.0; 9], [0.0, 4.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0], [0.0; 9], [0.0; 9]];
        let plan = Plan::new(&t, Pose { flags: &flags_t, rows: &t_ref }, &d, Pose { flags: &flags_d, rows: &d_ref }, &[]).unwrap();
        assert_eq!(plan.map, vec![Some(0), Some(1), Some(2)]);
        // The donor reference reproduces the target reference.
        let same = plan.bake(Pose { flags: &flags_d, rows: &d_ref }, None).unwrap();
        for (a, b) in same.iter().zip(&t_ref) {
            assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 2e-3), "{a:?} vs {b:?}");
        }
        // Donor pelvis turns 0.5 rad about Y and rises 1.0: the target pelvis world turns the same and
        // rises 1.0 x 4.2/4.0.
        let mut moved = d_ref;
        moved[1][4] = 0.5;
        moved[1][1] = 5.0;
        let rows = plan.bake(Pose { flags: &flags_d, rows: &moved }, None).unwrap();
        assert!((rows[1][1] - (4.2 + 1.05)).abs() < 1e-4);
        let local = Mat3::from_rotation_y(3.0) * Mat3::from_mat4(crate::rotation::from_radians(rows[1][3], rows[1][4], rows[1][5]).unwrap());
        let want = Mat3::from_mat4(crate::rotation::from_radians(0.0, 0.5, 0.0).unwrap()) * Mat3::from_rotation_y(3.0);
        assert!((local - want).to_cols_array().iter().all(|v| v.abs() < 3e-3));
    }

    #[test]
    fn root_motion_follows_the_donor_root() {
        // The donor root translates (flag 2): the target root takes the motion x the pelvis ratio 4.2 / 4.0 and gains
        // the translation flag; a root-only rest pose stays where it was.
        let t = rig(&["T:Root", "T:Pelvis"], vec![Mat3::IDENTITY; 2]);
        let d = rig(&["Root", "Pelvis"], vec![Mat3::IDENTITY; 2]);
        let (flags_t, flags_d) = ([0x41u8, 0x23], [0x41u8, 0x03]);
        let t_ref = [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0], [0.0, 4.2, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0]];
        let d_ref = [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0], [0.0, 4.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0]];
        let plan = Plan::new(&t, Pose { flags: &flags_t, rows: &t_ref }, &d, Pose { flags: &flags_d, rows: &d_ref }, &[]).unwrap();
        assert_eq!(plan.target_flags()[0] & 2, 2);
        let mut moved = d_ref;
        moved[0][2] = 8.0;
        moved[0][1] = 2.0;
        // An untranslated root (flag 0x41) stays; the move clip's root (0x43) carries the motion.
        let still = plan.bake(Pose { flags: &flags_d, rows: &moved }, None).unwrap();
        assert!(still[0][0..3].iter().all(|v| v.abs() < 1e-6));
        let rows = plan.bake(Pose { flags: &[0x43, 0x03], rows: &moved }, None).unwrap();
        assert!((rows[0][2] - 8.4).abs() < 1e-4 && (rows[0][1] - 2.1).abs() < 1e-4, "{:?}", rows[0]);
        let rest = plan.bake(Pose { flags: &flags_d, rows: &d_ref }, None).unwrap();
        assert!(rest[0][0..3].iter().all(|v| v.abs() < 1e-6));
    }
}
