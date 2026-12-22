//! A no-input, fixed-heading root-motion fixture using the actual Scorponok idle.
//! Expected position telescopes raw root samples within each cycle; this does not
//! call the production displacement kernel to calculate the reference result.
//! The reference is compared with the root displacement handed to the movement
//! solver. The solver itself drops planar remainders shorter than 0.01 (measured
//! native behaviour, collision-oracle.md), so the final position is reported
//! separately as `solver_shortfall` rather than asserted against raw telescoping.
use tf_bevy::{actor::Control, character::Preview};
use bevy::prelude::*;

#[derive(Resource, Default)]
pub struct RootProbe {
    first_root: Option<Vec3>,
    last_frame: f32,
    epoch_position: Vec3,
    expected: Vec3,
    samples: usize,
    moving_frames: usize,
    loops: usize,
    max_error: f32,
    errors: Vec<String>,
    fed: Vec3,
    dropped_frames: usize,
    last_position: Vec3,
}

impl RootProbe {
    pub fn observe(&mut self, actor: &Control, preview: &Preview) {
        if !actor.enabled {
            return;
        }
        let Some(sample) = preview.current_root else {
            self.errors
                .push("Controlled idle has no root sample".into());
            return;
        };
        if actor.heading_units != 0
            || actor.motion.velocity != Vec3::ZERO
            || !sample.track_root
            || !preview.root_callback_applied
            || preview.incoming_root.is_some()
            || preview.clip_name != "idle"
        {
            self.errors
                .push("Root fixture left its stationary tracked-idle scope".into());
        }
        if self.first_root.is_none() || sample.frame < self.last_frame {
            if self.first_root.is_some() {
                self.loops += 1;
            }
            self.epoch_position = self.expected;
            self.first_root = Some(sample.translation);
        }
        self.expected = self.epoch_position
            + (self.first_root.unwrap() - sample.translation) * Vec3::new(1.0, 0.0, -1.0);
        self.fed += actor.root_displacement;
        let planar = actor.root_displacement.with_y(0.0).length();
        if planar > 0.0
            && !tf_core::mover::displacement_applies(actor.root_displacement.with_y(0.0))
            && actor.position == self.last_position
        {
            self.dropped_frames += 1;
        }
        self.last_position = actor.position;
        let error = (self.fed - self.expected).length();
        self.max_error = self.max_error.max(error);
        if !error.is_finite() || error > 0.00001 {
            self.errors.push(format!(
                "Root position error {error} at sample {}",
                self.samples
            ));
        }
        self.moving_frames += usize::from(actor.root_displacement.length_squared() > 1e-16);
        self.last_frame = sample.frame;
        self.samples += 1;
    }

    pub fn passed(&self) -> bool {
        self.samples >= 500 && self.moving_frames >= 10 && self.loops >= 1 && self.errors.is_empty()
    }

    pub fn dump(&self, actor: &Control) -> serde_json::Value {
        serde_json::json!({"fed_root_position":self.fed.to_array(),
            "solver_position":actor.position.to_array(),
            "solver_shortfall":(self.fed - actor.position).with_y(0.0).length(),
            "solver_dropped_frames":self.dropped_frames,"samples":self.samples,"moving_frames":self.moving_frames,
            "loops":self.loops,"max_position_error":self.max_error,
            "expected_position":self.expected.to_array(),"errors":self.errors,
            "scope":"Scorponok SCALE1 idle, zero input/yaw, per-cycle raw-root telescoping vs displacement fed to the solver; the LAB flat-floor solver applies the native 0.01 minimum; no full native actor oracle"})
    }
}
