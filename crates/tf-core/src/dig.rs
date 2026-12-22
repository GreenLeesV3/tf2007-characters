//! Static-derived stationary digging sequence with explicit host ground classification.
//! Movement-dependent animation locks, action interruptions, root displacement,
//! visibility, collision changes and automatic re-entry remain outside this module.

/// The native ordinary emergence branch declares this recovery interval. The host
/// owns its consumption; this module does not automatically dive again afterwards.
pub const EMERGE_RECOVERY_COOLDOWN_SECONDS: f32 = 5.0;
/// Cooldown after an attack emergence or an attack-interrupted dive (0x455199, 0x45527c, 0x468dba) [Observed].
pub const ATTACK_EMERGE_COOLDOWN_SECONDS: f32 = 4.5;
/// The success clip may still be interrupted by fire while its progress is at most 0.2 (0x45527c) [Observed].
pub const SUCCESS_INTERRUPT_PROGRESS: f32 = 0.2;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum DigPhase {
    #[default]
    Surface,
    Dive,
    Fail,
    Success,
    Underground,
    Emerge,
}

impl DigPhase {
    /// Surface animation selection belongs to the ordinary locomotion controller.
    pub fn animation_group(self) -> Option<&'static str> {
        match self {
            Self::Surface => None,
            Self::Dive => Some("digundergrounddivein"),
            Self::Fail => Some("digundergroundfail"),
            Self::Success => Some("digundergroundsuccess"),
            Self::Underground => Some("digundergroundidle"),
            Self::Emerge => Some("digundergroundjumpout"),
        }
    }
}

/// The host must supply a source-compatible contact classification. A ray hit
/// alone does not establish diggability; classes 2 and 3 are the accepted values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GroundSample {
    pub grounded: bool,
    pub terrain_class: u32,
}

impl GroundSample {
    fn diggable_class(self) -> bool {
        matches!(self.terrain_class, 2 | 3)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DigState {
    pub phase: DigPhase,
    /// Glide timer `C+0x58` and the stored walk input `C+0x5c` / `C+0x60` (x, z) of the underground walk.
    pub glide: f32,
    pub glide_input: [f32; 2],
    /// Shared state-controller cooldown `C+0x44` (5.0 after an emergence or a failed dive; 4.5 after an attack
    /// emergence or an attack-interrupted dive) and the "emerged here" bit `A+0x628 & 0x08000000`.
    pub cooldown: f32,
    pub emerged_here: bool,
    /// Forced flag `C+0x3c & 2`: an automatic dive succeeds whatever the ground at the clip end (0x4550a0).
    pub forced: bool,
    /// The jump-out under way is substate 4 (the attack emergence, -> actor state 8), not substate 3.
    pub attack_emerge: bool,
}

/// The actor input bits the dig substates read (`A+0x684`): fire = mask 0x18 (fire 1 / fire 2, held), attack =
/// bit 0x02 (the attack press), transform = bit 0x40 (the caller's gated edge).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DigInput {
    pub transform: bool,
    pub fire: bool,
    pub attack: bool,
}

/// What the state selector 0x44fc10's Scorponok branch decides this tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigSelect {
    /// No dive (cooldown running, not on diggable ground, or the emerged-here hold).
    None,
    /// Manual dig (Transform with the dig ability, not holding): ignores the cooldown.
    Manual,
    /// Automatic re-dig (cooldown over, grounded on class 2 / 3): forced success.
    Automatic,
}

/// Underground walk threshold |input|^2 (0x67c390) and the glide hold (0x3e4ccccd).
pub const UNDERGROUND_WALK_SQUARED: f32 = 0.25;
pub const GLIDE_SECONDS: f32 = f32::from_bits(0x3e4c_cccd);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DigStep {
    pub phase: DigPhase,
    pub animation_group: Option<&'static str>,
    /// Emitted only on ordinary emergence completion, not on failed digging.
    pub recovery_cooldown_seconds: Option<f32>,
    /// The dig leaves into actor state 8 (strafe / fire; Scorponok's class 0x404970): an attack emergence ended,
    /// or fire interrupted the dive-in / the early success clip.
    pub to_state8: bool,
}

impl DigState {
    /// Advance at most one phase. The caller applies ordinary ability/input gates
    /// before passing a transform edge. Progress is normalized and nonnegative;
    /// pass None until the current phase's matching animation is active. Supply
    /// fresh progress after an animation change, never the previous clip's value.
    /// This stationary subset uses lock threshold 1; dt is nonnegative seconds.
    /// Invalid input leaves state unchanged.
    pub fn step(
        &mut self,
        transform_edge: bool,
        matching_clip_progress: Option<f32>,
        dt: f32,
        ground: GroundSample,
    ) -> Result<DigStep, String> {
        self.step_input(DigInput { transform: transform_edge, ..Default::default() }, matching_clip_progress, dt, ground)
    }

    /// [`DigState::step`] with the attack and fire bits (scorponok-digging.md "Underground and emergence"):
    /// fire interrupts the dive-in, and the success clip while its progress is at most 0.2, into state 8 with the
    /// 4.5 s cooldown (0x455199, 0x45527c); underground, after the terrain test, fire or the attack press starts
    /// the attack jump-out (substate 4), the Transform press the ordinary one (substate 3); the attack jump-out
    /// ends in state 8 with the 4.5 s cooldown and clears the emerged-here bit (0x468dba) [Observed].
    pub fn step_input(
        &mut self,
        input: DigInput,
        matching_clip_progress: Option<f32>,
        dt: f32,
        ground: GroundSample,
    ) -> Result<DigStep, String> {
        let transform_edge = input.transform;
        if !dt.is_finite()
            || dt < 0.0
            || matching_clip_progress.is_some_and(|p| !p.is_finite() || p < 0.0)
        {
            return Err("Invalid stationary digging progress or timestep".into());
        }
        let transition_complete = matching_clip_progress.is_some_and(|p| p >= 1.0 - dt);
        // Fire interrupts the dive-in at any point and the success clip early: straight to state 8.
        let interrupt = input.fire
            && (self.phase == DigPhase::Dive
                || (self.phase == DigPhase::Success && matching_clip_progress.map_or(true, |p| p <= SUCCESS_INTERRUPT_PROGRESS)));
        if interrupt {
            self.cooldown = ATTACK_EMERGE_COOLDOWN_SECONDS;
            self.forced = false;
            self.attack_emerge = false;
            self.phase = DigPhase::Surface;
            return Ok(DigStep { phase: DigPhase::Surface, animation_group: DigPhase::Surface.animation_group(), recovery_cooldown_seconds: None, to_state8: true });
        }
        if self.phase == DigPhase::Underground {
            // 0x468c00 substate 5, in order: terrain -> 3; fire (0x18) -> 4; attack (0x02) -> 4; Transform -> 3.
            self.attack_emerge = ground.diggable_class() && (input.fire || input.attack);
        }
        let next = match self.phase {
            DigPhase::Surface if transform_edge => DigPhase::Dive,
            DigPhase::Dive if transition_complete => {
                if self.forced || (ground.grounded && ground.diggable_class()) {
                    DigPhase::Success
                } else {
                    DigPhase::Fail
                }
            }
            DigPhase::Fail if transition_complete => DigPhase::Surface,
            DigPhase::Success if transition_complete => DigPhase::Underground,
            // The native already-underground branch checks cached terrain class
            // without separately checking the grounded flag.
            DigPhase::Underground if transform_edge || self.attack_emerge || !ground.diggable_class() => DigPhase::Emerge,
            DigPhase::Emerge if matching_clip_progress.is_some_and(|p| p >= 1.0) => {
                DigPhase::Surface
            }
            phase => phase,
        };
        let attack_end = self.phase == DigPhase::Emerge && next == DigPhase::Surface && self.attack_emerge;
        let recovery_cooldown_seconds =
            if self.phase == DigPhase::Emerge && next == DigPhase::Surface && !attack_end {
                Some(EMERGE_RECOVERY_COOLDOWN_SECONDS)
            } else {
                None
            };
        // Substate 3 end (Transform or terrain emergence, 0x468dda): cooldown 5.0 and the emerged-here bit. Substate 4
        // end (0x468dba): cooldown 4.5, the bit cleared, actor state 8. The exit callback 0x410cec writes 5.0 only when
        // the cooldown is used up, which is what a failed dive leaves.
        if attack_end {
            self.cooldown = ATTACK_EMERGE_COOLDOWN_SECONDS;
            self.emerged_here = false;
            self.attack_emerge = false;
        } else if self.phase == DigPhase::Emerge && next == DigPhase::Surface {
            self.cooldown = EMERGE_RECOVERY_COOLDOWN_SECONDS;
            self.emerged_here = true;
        } else if self.phase == DigPhase::Fail && next == DigPhase::Surface && self.cooldown <= 0.0 {
            self.cooldown = EMERGE_RECOVERY_COOLDOWN_SECONDS;
        }
        if next != DigPhase::Dive && next != DigPhase::Success {
            self.forced = false;
        }
        if next == DigPhase::Underground && self.phase != DigPhase::Underground {
            self.glide = 0.0;
        }
        self.phase = next;
        Ok(DigStep {
            phase: next,
            animation_group: next.animation_group(),
            recovery_cooldown_seconds,
            to_state8: attack_end,
        })
    }
}

impl DigState {
    /// State selector 0x44fc10, Scorponok branch (0x44fd57..0x44feb7) [Observed], run on the surface in the states
    /// that call it (ordinary, strafe, jump / fall ticks). `diggable` = grounded on class 2 or 3. `automatic` = the
    /// host lets step 4 run (LAB gate, see the testbed). Returns the dive decision; a manual dig clears the forced
    /// flag, an automatic one sets it.
    pub fn select(&mut self, transform_edge: bool, dig_ability: bool, holding: bool, diggable: bool, automatic: bool, dt: f32) -> DigSelect {
        if transform_edge && dig_ability && !holding {
            self.forced = false;
            return DigSelect::Manual;
        }
        if self.emerged_here {
            if !diggable {
                self.cooldown = 0.0;
                self.emerged_here = false;
            }
            return DigSelect::None;
        }
        if self.cooldown > 0.0 {
            self.cooldown -= dt;
            return DigSelect::None;
        }
        if diggable && automatic {
            self.forced = true;
            return DigSelect::Automatic;
        }
        DigSelect::None
    }

    /// Underground walk input (dig substate 5, 0x45540f..0x455605) [Observed]: `input` = (x, z) stick direction x
    /// magnitude. The glide timer counts down first; |input|^2 >= 0.25 re-arms it to 0.2 s and stores the input;
    /// below that the stored input is reused while the timer is still positive (the glide frames). Returns the
    /// walk input and whether it is live (the burrow loop plays on live frames only); None = idle.
    pub fn underground_input(&mut self, input: [f32; 2], dt: f32) -> Option<([f32; 2], bool)> {
        if self.glide > 0.0 {
            self.glide -= dt;
        }
        if input[0] * input[0] + input[1] * input[1] >= UNDERGROUND_WALK_SQUARED {
            self.glide = GLIDE_SECONDS;
            self.glide_input = input;
            Some((input, true))
        } else if self.glide > 0.0 {
            Some((self.glide_input, false))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attack_emergence_ends_in_state_8_with_the_short_cooldown() {
        let g = ground(2);
        let mut s = DigState { phase: DigPhase::Underground, emerged_here: true, ..Default::default() };
        // Underground, the attack press starts the attack jump-out (substate 4).
        let st = s.step_input(DigInput { attack: true, ..Default::default() }, None, 1.0 / 60.0, g).unwrap();
        assert_eq!(st.phase, DigPhase::Emerge);
        assert!(s.attack_emerge);
        // Its end: state 8, cooldown 4.5, the emerged-here bit cleared, no ordinary recovery.
        let st = s.step_input(DigInput::default(), Some(1.0), 1.0 / 60.0, g).unwrap();
        assert_eq!(st.phase, DigPhase::Surface);
        assert!(st.to_state8);
        assert_eq!(st.recovery_cooldown_seconds, None);
        assert_eq!(s.cooldown, ATTACK_EMERGE_COOLDOWN_SECONDS);
        assert!(!s.emerged_here && !s.attack_emerge);
        // A Transform jump-out stays the ordinary one (5.0, emerged here).
        let mut s = DigState { phase: DigPhase::Underground, ..Default::default() };
        s.step_input(DigInput { transform: true, ..Default::default() }, None, 1.0 / 60.0, g).unwrap();
        let st = s.step_input(DigInput::default(), Some(1.0), 1.0 / 60.0, g).unwrap();
        assert!(!st.to_state8);
        assert_eq!(s.cooldown, EMERGE_RECOVERY_COOLDOWN_SECONDS);
        assert!(s.emerged_here);
        // Leaving diggable ground wins over the attack press (the terrain test comes first).
        let mut s = DigState { phase: DigPhase::Underground, ..Default::default() };
        s.step_input(DigInput { attack: true, ..Default::default() }, None, 1.0 / 60.0, ground(1)).unwrap();
        assert!(!s.attack_emerge);
    }

    #[test]
    fn fire_interrupts_the_dive_and_the_early_success() {
        let g = ground(2);
        for (phase, progress, interrupted) in [
            (DigPhase::Dive, Some(0.7), true),
            (DigPhase::Success, Some(0.2), true),
            (DigPhase::Success, Some(0.21), false),
        ] {
            let mut s = DigState { phase, ..Default::default() };
            let st = s.step_input(DigInput { fire: true, ..Default::default() }, progress, 1.0 / 60.0, g).unwrap();
            assert_eq!(st.to_state8, interrupted, "{phase:?} at {progress:?}");
            if interrupted {
                assert_eq!(st.phase, DigPhase::Surface);
                assert_eq!(s.cooldown, ATTACK_EMERGE_COOLDOWN_SECONDS);
            }
        }
        // The attack press alone does not interrupt the dive-in (mask 0x18 only).
        let mut s = DigState { phase: DigPhase::Dive, ..Default::default() };
        let st = s.step_input(DigInput { attack: true, ..Default::default() }, Some(0.5), 1.0 / 60.0, g).unwrap();
        assert!(!st.to_state8);
    }

    fn ground(terrain_class: u32) -> GroundSample {
        GroundSample {
            grounded: true,
            terrain_class,
        }
    }

    #[test]
    fn dive_accepts_only_grounded_classes_two_and_three() {
        for (sample, expected) in [
            (ground(2), DigPhase::Success),
            (ground(3), DigPhase::Success),
            (ground(1), DigPhase::Fail),
            (ground(4), DigPhase::Fail),
            (
                GroundSample {
                    grounded: false,
                    terrain_class: 2,
                },
                DigPhase::Fail,
            ),
            (
                GroundSample {
                    grounded: false,
                    terrain_class: 3,
                },
                DigPhase::Fail,
            ),
        ] {
            let mut state = DigState {
                phase: DigPhase::Dive,
                ..DigState::default()
            };
            let output = state.step(false, Some(1.0), 0.0, sample).unwrap();
            assert_eq!(output.phase, expected);
            assert_eq!(state.phase, expected);
            assert_eq!(output.animation_group, expected.animation_group());
            assert_eq!(output.recovery_cooldown_seconds, None);
        }
    }

    #[test]
    fn transitions_require_matching_progress_and_include_threshold() {
        for (phase, next) in [
            (DigPhase::Dive, DigPhase::Success),
            (DigPhase::Fail, DigPhase::Surface),
            (DigPhase::Success, DigPhase::Underground),
        ] {
            let mut state = DigState { phase, ..DigState::default() };
            assert_eq!(
                state.step(false, None, 0.25, ground(2)).unwrap().phase,
                phase
            );
            assert_eq!(
                state.step(false, Some(0.5), 0.25, ground(2)).unwrap().phase,
                phase
            );
            assert_eq!(
                state
                    .step(false, Some(0.75), 0.25, ground(2))
                    .unwrap()
                    .phase,
                next
            );
        }
        let mut state = DigState {
            phase: DigPhase::Emerge,
            ..DigState::default()
        };
        assert_eq!(
            state
                .step(false, Some(0.75), 0.25, ground(2))
                .unwrap()
                .phase,
            DigPhase::Emerge
        );
        assert_eq!(
            state.step(false, Some(1.0), 0.25, ground(2)).unwrap().phase,
            DigPhase::Surface
        );
    }

    #[test]
    fn transform_edges_follow_full_stationary_cycle_without_skipping_phases() {
        let mut state = DigState::default();
        assert_eq!(
            state.step(false, None, 0.0, ground(3)).unwrap().phase,
            DigPhase::Surface
        );
        let entered = state.step(true, Some(1.0), 0.0, ground(3)).unwrap();
        assert_eq!(entered.phase, DigPhase::Dive);
        assert_eq!(entered.animation_group, Some("digundergrounddivein"));
        assert_eq!(
            state.step(false, Some(1.0), 0.0, ground(3)).unwrap().phase,
            DigPhase::Success
        );
        let underground = state.step(false, Some(1.0), 0.0, ground(3)).unwrap();
        assert_eq!(underground.phase, DigPhase::Underground);
        assert_eq!(underground.animation_group, Some("digundergroundidle"));
        assert_eq!(
            state.step(false, None, 0.0, ground(3)).unwrap().phase,
            DigPhase::Underground
        );
        let emerging = state.step(true, Some(1.0), 0.0, ground(3)).unwrap();
        assert_eq!(emerging.phase, DigPhase::Emerge);
        assert_eq!(emerging.animation_group, Some("digundergroundjumpout"));
        let recovered = state.step(false, Some(1.0), 0.0, ground(3)).unwrap();
        assert_eq!(recovered.phase, DigPhase::Surface);
        assert_eq!(recovered.animation_group, None);
        assert_eq!(recovered.recovery_cooldown_seconds, Some(5.0));
        let later = state.step(false, None, 10.0, ground(3)).unwrap();
        assert_eq!(later.phase, DigPhase::Surface);
        assert_eq!(later.recovery_cooldown_seconds, None);
    }

    #[test]
    fn underground_exit_uses_terrain_class_without_grounded_gate() {
        let mut state = DigState {
            phase: DigPhase::Underground,
            ..DigState::default()
        };
        let airborne = GroundSample {
            grounded: false,
            terrain_class: 2,
        };
        assert_eq!(
            state.step(false, None, 0.0, airborne).unwrap().phase,
            DigPhase::Underground
        );
        assert_eq!(
            state.step(false, None, 0.0, ground(4)).unwrap().phase,
            DigPhase::Emerge
        );
    }

    #[test]
    fn underground_glide_holds_the_last_input_for_point_two_seconds() {
        let mut s = DigState { phase: DigPhase::Underground, ..DigState::default() };
        assert_eq!(s.underground_input([0.0, 1.0], 1.0 / 60.0), Some(([0.0, 1.0], true)));
        let mut glide = 0;
        while let Some((d, live)) = s.underground_input([0.0, 0.1], 1.0 / 60.0) {
            assert_eq!((d, live), ([0.0, 1.0], false));
            glide += 1;
        }
        assert!((11..=12).contains(&glide), "{glide}");
    }

    #[test]
    fn re_entry_policy_cooldowns_and_emerged_hold() {
        let mut s = DigState::default();
        // Manual dig ignores the cooldown.
        s.cooldown = 3.0;
        assert_eq!(s.select(true, true, false, true, true, 0.1), DigSelect::Manual);
        // Emergence: 5 s cooldown and the emerged-here hold, released only off diggable ground.
        s.phase = DigPhase::Emerge;
        s.step(false, Some(1.0), 0.0, ground(2)).unwrap();
        assert_eq!((s.cooldown, s.emerged_here), (5.0, true));
        assert_eq!(s.select(false, true, false, true, true, 10.0), DigSelect::None);
        assert_eq!(s.select(false, true, false, false, true, 0.1), DigSelect::None);
        assert_eq!((s.cooldown, s.emerged_here), (0.0, false));
        // Back on sand: an automatic forced dive (when the host allows step 4), which succeeds on any ground.
        assert_eq!(s.select(false, true, false, true, true, 0.1), DigSelect::Automatic);
        s.step(true, None, 0.0, ground(2)).unwrap();
        assert_eq!(s.step(false, Some(1.0), 0.0, ground(1)).unwrap().phase, DigPhase::Success);
        // A failed dive leaves 5 s.
        let mut f = DigState { phase: DigPhase::Fail, ..DigState::default() };
        f.step(false, Some(1.0), 0.0, ground(1)).unwrap();
        assert_eq!(f.cooldown, 5.0);
        assert_eq!(f.select(false, true, false, true, true, 4.0), DigSelect::None);
        assert!((f.cooldown - 1.0).abs() < 1e-6);
    }

    #[test]
    fn invalid_inputs_leave_phase_unchanged() {
        let mut state = DigState {
            phase: DigPhase::Dive,
            ..DigState::default()
        };
        let original = state;
        for (progress, dt) in [
            (Some(f32::NAN), 0.0),
            (Some(f32::INFINITY), 0.0),
            (Some(-0.1), 0.0),
            (Some(1.0), f32::NAN),
            (Some(1.0), f32::INFINITY),
            (Some(1.0), -0.1),
        ] {
            assert!(state.step(true, progress, dt, ground(2)).is_err());
            assert_eq!(state, original);
        }
    }
}
