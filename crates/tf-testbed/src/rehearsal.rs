//! Phase-aware real-keyboard-path rehearsal, not an original-game fidelity test.
//! Every requested interaction must complete; unsupported actors fail explicitly.
use tf_bevy::{actor::Control, character::Preview};
use bevy::prelude::*;

#[derive(Clone, Copy, Default)]
enum Step {
    #[default]
    Boot,
    Enable,
    Walk,
    Run,
    Settle,
    Outgoing,
    Vehicle,
    Returning,
    AttackStart,
    Attack,
    FinalIdle,
    Drain,
    Done,
}

#[derive(Resource, Default)]
pub struct Rehearsal {
    pub stage: String,
    pub ticks: u32,
    pub results: Vec<serde_json::Value>,
    pub error: Option<String>,
    pub capture_frames: Vec<u32>,
    pub expected_transforms: usize,
    pub run_required: bool,
    pub dig_mode: bool,
    pub done: bool,
    pub passed: bool,
    pub walk_displacement: f32,
    /// Underground walk (MOVE-7): start position, displacement and whether the glide moved it after release.
    pub dig_walk_start: Option<[f32; 3]>,
    pub dig_walk_displacement: f32,
    pub dig_glide_displacement: f32,
    dig_release_at: Option<[f32; 3]>,
    pub run_displacement: f32,
    step: Step,
    entered_at: u32,
    position_start: Vec3,
    starting_transitions: usize,
    starting_attacks: usize,
    captured_walk: bool,
    captured_run: bool,
    captured_outgoing: bool,
    captured_vehicle: bool,
    captured_returning: bool,
    captured_attack: bool,
    captured_final: bool,
    attack_group: String,
    observed_dig_dive: bool,
    observed_dig_success: bool,
}

impl Rehearsal {
    pub fn diagnostics(&self) -> serde_json::Value {
        serde_json::json!({
            "stage":self.stage,"ticks":self.ticks,"done":self.done,"passed":self.passed,
            "error":self.error,"expected_transforms":self.expected_transforms,
            "run_required":self.run_required,"dig_mode":self.dig_mode,
            "observed_dig_dive":self.observed_dig_dive,"observed_dig_success":self.observed_dig_success,
            "walk_displacement":self.walk_displacement,"dig_walk_displacement":self.dig_walk_displacement,"dig_glide_displacement":self.dig_glide_displacement,"run_displacement":self.run_displacement,
            "attack_group":self.attack_group,"capture_frames":self.capture_frames,
            "results":self.results,"native_fidelity_verified":false,
            "scope":"Real-input movement, source pose playback, applicable form or digging round trip and one attack/recovery; no damage, vehicle/digging physics, full controller or original-runtime parity assertion",
        })
    }

    fn enter(&mut self, step: Step, name: &str, frame: u32) {
        self.step = step;
        self.stage = name.into();
        self.entered_at = frame;
        self.ticks = 0;
    }

    fn fail(&mut self, frame: u32, error: impl Into<String>) {
        let error = error.into();
        self.results
            .push(serde_json::json!({"frame":frame,"stage":self.stage,"error":error}));
        self.error = Some(error);
        self.passed = false;
        self.done = true;
        self.step = Step::Done;
    }

    fn shot(
        &mut self,
        keys: &mut ButtonInput<KeyCode>,
        frame: u32,
        label: &str,
        actor: &Control,
        preview: &Preview,
    ) {
        keys.press(KeyCode::F12);
        self.capture_frames.push(frame);
        self.results.push(serde_json::json!({
            "frame":frame,"capture":label,"actor_phase":actor.phase,
            "actor_position":actor.position.to_array(),"clip":preview.clip_name,
            "frame_ratio_before_update":preview.frame_ratio,"pose_nodes":preview.pose_nodes,
            "transitions":actor.transitions,"attacks":actor.attacks,
        }));
    }
}

fn release_all(keys: &mut ButtonInput<KeyCode>) {
    for key in [
        KeyCode::Tab,
        KeyCode::KeyW,
        KeyCode::ShiftLeft,
        KeyCode::KeyT,
        KeyCode::KeyJ,
        KeyCode::KeyK,
        KeyCode::F12,
    ] {
        keys.release(key);
    }
}

fn live_pose(preview: &Preview, group: &str) -> bool {
    preview.clip_name.eq_ignore_ascii_case(group)
        && preview.playing
        && preview.entry_index.is_some()
        && preview.pose_nodes > 0
        && preview.pose_world.len() == preview.bones
        && preview.pose_world.iter().all(|m| m.is_finite())
}

fn start_attack(
    keys: &mut ButtonInput<KeyCode>,
    frame: u32,
    preview: &Preview,
    state: &mut Rehearsal,
    melee_ability: bool,
) {
    let choice = [("punchcombo1", KeyCode::KeyJ), ("kick1", KeyCode::KeyK)]
        .into_iter()
        .find(|(group, _)| {
            preview
                .entries
                .iter()
                .any(|e| e.group.eq_ignore_ascii_case(group))
        });
    let Some((group, key)) = choice else {
        if !melee_ability {
            // No Punch/Kick ability and no melee groups (e.g. EnergonDrone): the character has no
            // melee attack; the attack step is not applicable.
            state.results.push(serde_json::json!({"frame": frame, "attack": "not_applicable_no_melee_ability"}));
            state.captured_attack = true;
            state.enter(Step::FinalIdle, "final_robot_idle", frame);
            return;
        }
        state.fail(frame,"No source punchcombo1 or kick1 binding for the implemented attack input; actor is not a passing rehearsal");
        return;
    };
    state.attack_group = group.into();
    keys.press(key);
    state.enter(Step::AttackStart, "request_attack", frame);
}

/// Call before the ordinary input/actor systems. Capabilities are latched at
/// frame 60 from the initial root definition, so source form changes cannot alter
/// the expectations halfway through the test. No actor state is mutated here.
pub fn inject(
    keys: &mut ButtonInput<KeyCode>,
    frame: u32,
    actor: &Control,
    preview: &Preview,
    has_transform: bool,
    has_run: bool,
    has_dig: bool,
    state: &mut Rehearsal,
) {
    // Pulse keys last one real input update. Movement keys are held by their stages.
    for key in [
        KeyCode::Tab,
        KeyCode::KeyT,
        KeyCode::KeyJ,
        KeyCode::KeyK,
        KeyCode::F12,
    ] {
        keys.release(key);
    }
    if state.done {
        release_all(keys);
        return;
    }
    state.ticks = frame.saturating_sub(state.entered_at);
    if frame >= 1800 {
        state.fail(
            frame,
            format!(
                "Rehearsal exceeded 1800 frames in {} (actor phase {}, clip {})",
                state.stage, actor.phase, preview.clip_name
            ),
        );
        release_all(keys);
        return;
    }
    if frame < 60 {
        return;
    }
    if let Some(error) = preview.error.as_ref().or(preview.animation_error.as_ref()) {
        state.fail(frame, format!("Source model/animation error: {error}"));
        release_all(keys);
        return;
    }
    if preview.meshes == 0 || preview.bones == 0 {
        state.fail(frame, "No source model geometry/skeleton submitted");
        release_all(keys);
        return;
    }
    if !matches!(state.step, Step::Boot | Step::Enable) && !actor.enabled {
        state.fail(frame, format!("Actor control disabled: {}", actor.status));
        release_all(keys);
        return;
    }
    if state.dig_mode {
        state.observed_dig_dive |=
            actor.phase == "dig_dive" && live_pose(preview, "digundergrounddivein");
        state.observed_dig_success |=
            actor.phase == "dig_success" && live_pose(preview, "digundergroundsuccess");
    }
    match state.step {
        Step::Boot => {
            state.expected_transforms = if has_transform || has_dig { 2 } else { 0 };
            state.run_required = has_run;
            state.dig_mode = has_dig;
            state.starting_transitions = actor.transitions;
            state.starting_attacks = actor.attacks;
            keys.press(KeyCode::Tab);
            state.enter(Step::Enable, "enable_controls", frame);
        }
        Step::Enable => {
            if actor.enabled && actor.phase == "robot" && live_pose(preview, "idle") {
                state.shot(keys, frame, "initial_robot_idle", actor, preview);
                state.position_start = actor.position;
                state.enter(Step::Walk, "walk", frame);
            } else if state.ticks > 120 {
                state.fail(
                    frame,
                    format!(
                        "Controls did not enter a posed robot idle: {}",
                        actor.status
                    ),
                );
            }
        }
        Step::Walk => {
            keys.press(KeyCode::KeyW);
            if state.ticks >= 20 && !state.captured_walk && live_pose(preview, "walk") {
                state.shot(keys, frame, "walking", actor, preview);
                state.captured_walk = true;
            }
            if state.ticks >= 32 {
                state.walk_displacement = actor.position.distance(state.position_start);
                if !state.walk_displacement.is_finite()
                    || state.walk_displacement <= 1e-4
                    || !state.captured_walk
                {
                    state.fail(frame,"Walk input did not produce measurable movement and a live source walk pose");
                } else if state.run_required {
                    state.position_start = actor.position;
                    keys.press(KeyCode::ShiftLeft);
                    state.enter(Step::Run, "run", frame);
                } else {
                    keys.release(KeyCode::KeyW);
                    keys.release(KeyCode::ShiftLeft);
                    state.results.push(serde_json::json!({"frame":frame,"run":"not_required_source_Run_ability_not_declared","run_pose_tested":false}));
                    state.enter(Step::Settle, "settle_robot_idle", frame);
                }
            }
        }
        Step::Run => {
            keys.press(KeyCode::KeyW);
            keys.press(KeyCode::ShiftLeft);
            if state.ticks >= 20 && !state.captured_run && live_pose(preview, "run") {
                state.shot(keys, frame, "running", actor, preview);
                state.captured_run = true;
            }
            if state.ticks >= 32 {
                state.run_displacement = actor.position.distance(state.position_start);
                keys.release(KeyCode::KeyW);
                keys.release(KeyCode::ShiftLeft);
                if !state.run_displacement.is_finite()
                    || state.run_displacement <= 1e-4
                    || !state.captured_run
                {
                    state.fail(
                        frame,
                        "Run input did not produce measurable movement and a live source run pose",
                    );
                } else {
                    state.enter(Step::Settle, "settle_robot_idle", frame);
                }
            }
        }
        Step::Settle => {
            if state.ticks >= 12 && actor.phase == "robot" && live_pose(preview, "idle") {
                if state.expected_transforms == 2 {
                    keys.press(KeyCode::KeyT);
                    state.enter(
                        Step::Outgoing,
                        if state.dig_mode {
                            "dig_underground"
                        } else {
                            "transform_to_alternate"
                        },
                        frame,
                    );
                } else {
                    state.results.push(serde_json::json!({"frame":frame,"transform":"not_required_by_initial_source_ability","expected_transforms":0}));
                    start_attack(keys, frame, preview, state, actor.ability_bits & (tf_core::melee::ability::PUNCH | tf_core::melee::ability::KICK) != 0);
                }
            }
        }
        Step::Outgoing => {
            let outgoing_pose = if state.dig_mode {
                (actor.phase == "dig_dive" && live_pose(preview, "digundergrounddivein"))
                    || (actor.phase == "dig_success" && live_pose(preview, "digundergroundsuccess"))
            } else {
                actor.phase == "to_vehicle" && live_pose(preview, "transformfromrobot")
            };
            if outgoing_pose
                && (0.2..0.85).contains(&preview.frame_ratio)
                && !state.captured_outgoing
            {
                state.shot(
                    keys,
                    frame,
                    if state.dig_mode {
                        "dig_entry"
                    } else {
                        "outgoing_transform"
                    },
                    actor,
                    preview,
                );
                state.captured_outgoing = true;
            }
            let ready = if state.dig_mode {
                actor.phase == "underground" && live_pose(preview, "digundergroundidle")
            } else {
                actor.phase == "vehicle" && live_pose(preview, "idle")
            };
            if ready {
                if !state.captured_outgoing
                    || (state.dig_mode && (!state.observed_dig_dive || !state.observed_dig_success))
                {
                    state.fail(
                        frame,
                        "Alternate/dig state reached without observing and capturing its live source entry sequence",
                    );
                } else {
                    state.enter(
                        Step::Vehicle,
                        if state.dig_mode {
                            "underground_hold"
                        } else {
                            "alternate_form_hold"
                        },
                        frame,
                    );
                }
            }
        }
        Step::Vehicle => {
            let held_pose = if state.dig_mode {
                actor.phase == "underground" && (live_pose(preview, "digundergroundidle") || live_pose(preview, "digundergroundwalk"))
            } else {
                actor.phase == "vehicle" && live_pose(preview, "idle")
            };
            if !held_pose {
                state.fail(
                    frame,
                    "Alternate/dig state did not maintain its loaded idle pose",
                );
            } else if state.ticks >= 24 && !state.captured_vehicle {
                state.shot(
                    keys,
                    frame,
                    if state.dig_mode {
                        "underground_idle"
                    } else {
                        "alternate_form"
                    },
                    actor,
                    preview,
                );
                state.captured_vehicle = true;
            } else if state.dig_mode && state.ticks == 26 {
                // Underground walk (MOVE-7): W for 30 ticks, then release; the 0.2 s glide keeps moving.
                state.dig_walk_start = Some(actor.position.to_array());
                keys.press(KeyCode::KeyW);
            } else if state.dig_mode && state.ticks == 56 {
                keys.release(KeyCode::KeyW);
                state.dig_release_at = Some(actor.position.to_array());
            } else if state.dig_mode && (57..90).contains(&state.ticks) {
                // Wait for the glide and the seek to rest.
            } else if state.ticks >= 26 && (!state.dig_mode || state.ticks >= 90) {
                if state.dig_mode {
                    let at = actor.position;
                    let start = state.dig_walk_start.map_or(at, Vec3::from_array);
                    let release = state.dig_release_at.map_or(at, Vec3::from_array);
                    state.dig_walk_displacement = (at - start).with_y(0.0).length();
                    state.dig_glide_displacement = (at - release).with_y(0.0).length();
                    if state.dig_walk_displacement < 5.0 || actor.dig_walk_ticks < 30 {
                        state.fail(frame, "Underground walk did not move Scorponok (MOVE-7)");
                        return;
                    }
                }
                keys.press(KeyCode::KeyT);
                state.enter(
                    Step::Returning,
                    if state.dig_mode {
                        "dig_emerge"
                    } else {
                        "transform_to_robot"
                    },
                    frame,
                );
            }
        }
        Step::Returning => {
            let returning_pose = if state.dig_mode {
                actor.phase == "dig_emerge" && live_pose(preview, "digundergroundjumpout")
            } else {
                actor.phase == "to_robot" && live_pose(preview, "transformfromvehicle")
            };
            if returning_pose
                && (0.2..0.85).contains(&preview.frame_ratio)
                && !state.captured_returning
            {
                state.shot(
                    keys,
                    frame,
                    if state.dig_mode {
                        "dig_emerge"
                    } else {
                        "returning_transform"
                    },
                    actor,
                    preview,
                );
                state.captured_returning = true;
            }
            // Air forms take off on transform (native flight), so the returning robot may
            // still be falling: wait for solver support before the attack stage.
            let grounded = actor.mover.is_none_or(|m| m.support.supported);
            if actor.phase == "robot" && live_pose(preview, "idle") && grounded {
                if !state.captured_returning || actor.transitions != state.starting_transitions + 2
                {
                    state.fail(frame,"Robot returned without two completed transitions and the return pose capture");
                } else {
                    start_attack(keys, frame, preview, state, actor.ability_bits & (tf_core::melee::ability::PUNCH | tf_core::melee::ability::KICK) != 0);
                }
            }
        }
        Step::AttackStart => {
            if actor.phase == "attack" && live_pose(preview, &state.attack_group) {
                state.enter(Step::Attack, "attack_and_recovery", frame);
            } else if state.ticks > 120 {
                state.fail(
                    frame,
                    format!("Attack input did not select {}", state.attack_group),
                );
            }
        }
        Step::Attack => {
            if actor.phase == "attack"
                && live_pose(preview, &state.attack_group)
                && !preview.completed
                && (0.2..0.85).contains(&preview.frame_ratio)
                && !state.captured_attack
            {
                state.shot(keys, frame, "source_attack", actor, preview);
                state.captured_attack = true;
            }
            if actor.phase == "robot" && live_pose(preview, "idle") {
                if !state.captured_attack || actor.attacks != state.starting_attacks + 1 {
                    state.fail(
                        frame,
                        "Attack returned to idle without exactly one observed source attack",
                    );
                } else {
                    state.enter(Step::FinalIdle, "final_robot_idle", frame);
                }
            }
        }
        Step::FinalIdle => {
            if state.ticks >= 12 {
                if actor.phase != "robot" || !live_pose(preview, "idle") {
                    state.fail(frame, "Post-attack idle pose was not maintained");
                } else {
                    state.shot(keys, frame, "final_robot_idle", actor, preview);
                    state.captured_final = true;
                    state.enter(Step::Drain, "capture_drain", frame);
                }
            }
        }
        Step::Drain => {
            if state.ticks >= 24 {
                let transforms_ok =
                    actor.transitions == state.starting_transitions + state.expected_transforms;
                let captures_ok = state.captured_walk
                    && (!state.run_required || state.captured_run)
                    && state.captured_attack
                    && state.captured_final
                    && (state.expected_transforms == 0
                        || (state.captured_outgoing
                            && state.captured_vehicle
                            && state.captured_returning));
                if !transforms_ok
                    || !captures_ok
                    || actor.phase != "robot"
                    || !live_pose(preview, "idle")
                {
                    state.fail(
                        frame,
                        "Final rehearsal interaction/pose/capture assertions failed",
                    );
                } else {
                    state.done = true;
                    state.passed = true;
                    state.results.push(serde_json::json!({"frame":frame,"completed":true,"transitions":actor.transitions-state.starting_transitions,"attacks":actor.attacks-state.starting_attacks}));
                    state.enter(Step::Done, "complete", frame);
                }
            }
        }
        Step::Done => {}
    }
    if state.done {
        release_all(keys);
    }
}
