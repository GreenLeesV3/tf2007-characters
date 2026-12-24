//! Ordinary Jump (actor state 19) and Fall (state 20) controllers, the dispatcher
//! branches that enter them, and the per-tick actor bookkeeping they read.
//!
//! Native actor tick order (private traversal.md / collision-oracle.md):
//!   A. controller update: generic dispatcher first, then the state's substates;
//!   B. the (possibly newly selected) state's movement callback;
//!   C. airborne marker from PRIOR solver support, fall timer, launch grace;
//!   D. animation request submission and clock advance (host);
//!   E. movement solve (`mover::Controller::step`), which updates support.
//! `Actor::update` performs A-C; the host performs D and E in that order.
//! Unported branches (jump slam, the substate-6 air action, special surfaces and
//! other dispatcher actions) are reported through `Event::Unsupported`, never skipped.
use crate::mover::Controller;
use crate::traversal::{self, LaunchGrace};
use glam::{Vec2, Vec3};

pub const GROUP_JUMP_LAUNCH: u16 = 103;
pub const GROUP_JUMP_CYCLE: u16 = 104;
pub const GROUP_JUMP_LAND: u16 = 105;
pub const GROUP_JUMP_SLAM: u16 = 106;
pub const GROUP_JUMP_SLAM_LAND: u16 = 107;
pub const GROUP_JUMP_SLAM_FALL: u16 = 108;
pub const GROUP_STRAFEJUMP_ENTER: u16 = 0x91;
pub const GROUP_STRAFEJUMP_FALL: u16 = 0x92;
pub const GROUP_STRAFEJUMP_LAND: u16 = 0x93;

pub mod permission {
    pub const FALL_AFTER_LONG_FALL: u32 = 0x20;
    pub const JUMP: u32 = 0x100;
    pub const FALL: u32 = 0x200;
    pub const JUMP_STATE: u32 = 0x400;
    pub const RESTORED: u32 = 0x7ff;
}

/// Definition-side data the ordinary jump consumes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JumpDefinition {
    pub jump_power: f32,
    pub jump_movement_scale: f32,
    pub fall_movement_scale: f32,
    pub can_jump: bool,
    pub can_fall: bool,
    /// Definition+0x1b4 bits 0x18000 let Jump continue with absent clip mappings.
    pub missing_clip_exception: bool,
    /// Definition+0x1b8 bit 0x80000. Both CanRunAfterJumping and CanRunAfterFalling
    /// parsers write this same bit (observed native behaviour, preserved).
    pub run_after_jumping: bool,
    /// Definition+0x1b8 bit 0x100000. No source parser writes it.
    pub run_after_falling: bool,
    pub run_after_jumping_time: f32,
    pub run_after_falling_time: f32,
    /// Actor base permission mask (+0x5a0). Its per-definition initialiser is not
    /// traced yet; hosts must state where their value comes from.
    pub base_permissions: u32,
    /// Definition +0x28/+0x2c select jump/landing sound-table rows; unparsed so far.
    pub sound_class: Option<(i32, i32)>,
    /// JumpSlam (+0x1b4 0x8000) and DoubleJump (0x10000) abilities, and the slam window /
    /// gravity scale (def +0x228 / +0x22c / +0x230).
    pub jump_slam: bool,
    pub double_jump: bool,
    /// StrafeJump (+0x1b4 0x20000): state 0x21.
    pub strafe_jump: bool,
    pub slam_enable_time: f32,
    pub slam_disable_time: f32,
    pub slam_gravity_scale: f32,
}

impl Default for JumpDefinition {
    /// Native constructor defaults: FallMovementScale 1, run-after-jumping bypass on,
    /// thresholds 0. JumpPower/JumpMovementScale have no meaningful default here.
    fn default() -> Self {
        Self {
            jump_power: 0.0,
            jump_movement_scale: 0.0,
            fall_movement_scale: 1.0,
            can_jump: false,
            can_fall: false,
            missing_clip_exception: false,
            run_after_jumping: true,
            run_after_falling: false,
            run_after_jumping_time: 0.0,
            run_after_falling_time: 0.0,
            base_permissions: permission::RESTORED,
            sound_class: None,
            jump_slam: false,
            double_jump: false,
            strafe_jump: false,
            // Definition constructor 0x424e84: JumpSlamEnable 0, JumpSlamDisable 1.1. +0x230 is not
            // written there [default INFERRED 1.0].
            slam_enable_time: 0.0,
            slam_disable_time: f32::from_bits(0x3f8c_cccd),
            slam_gravity_scale: 1.0,
        }
    }
}

fn controller_hint(actor: &Actor) -> bool {
    actor.airborne
}

/// Source integer reader used by CanRunAfter*: decimal with sign, `$hex` or `0x`.
pub fn source_integer(text: &str) -> Result<i64, String> {
    let t = text.trim();
    let parsed = if let Some(h) = t.strip_prefix('$') {
        i64::from_str_radix(h, 16)
    } else if let Some(h) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        i64::from_str_radix(h, 16)
    } else {
        // The decimal reader stops at the first non-digit; ON/OFF read as 0.
        let digits: String = t
            .char_indices()
            .take_while(|(i, c)| c.is_ascii_digit() || (*i == 0 && *c == '-'))
            .map(|(_, c)| c)
            .collect();
        if digits.is_empty() || digits == "-" {
            Ok(0)
        } else {
            digits.parse()
        }
    };
    parsed.map_err(|_| format!("Invalid source integer {text}"))
}

impl JumpDefinition {
    /// Apply one AnimControl/attribute directive in declaration order.
    pub fn apply(&mut self, key: &str, value: &str) -> Result<bool, String> {
        let number = || -> Result<f32, String> {
            crate::anim_config::number(value)
        };
        match key.to_ascii_lowercase().as_str() {
            "jumppower" => self.jump_power = number()?,
            "jumpmovementscale" => self.jump_movement_scale = number()?,
            "fallmovementscale" => self.fall_movement_scale = number()?,
            "canrunafterjumping" | "canrunafterfalling" => {
                self.run_after_jumping = source_integer(value)? & 1 == 1
            }
            "runafterjumpingtime" => self.run_after_jumping_time = number()?,
            "runafterfallingtime" => self.run_after_falling_time = number()?,
            "jumpslamenabletime" => self.slam_enable_time = number()?,
            "jumpslamdisabletime" => self.slam_disable_time = number()?,
            "jumpslamgravityscale" => self.slam_gravity_scale = number()?,
            _ => return Ok(false),
        }
        Ok(true)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Ordinary,
    Jump { substate: u8 },
    Fall,
    /// Strafe jump 0x21: 1 enter, 2 fall, 3 land.
    StrafeJump { substate: u8 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    StateChanged { from: State, to: State },
    /// The launch helper ran; `applied` false means its gates rejected the impulse.
    Impulse { applied: bool },
    /// Sound-table row 9..12 at Jump init (needs `sound_class`).
    JumpSound { row: Option<u32> },
    /// Landing camera shake 0x4623a0 (camera-shake.md 4.2): (1, 1, 0.7, 0.75), or the slam
    /// touchdown's (0.4, 2.5, 1.5, 0.5) at 0x46786a.
    LandingCue { slam: bool },
    /// Landing sound. Jump uses selector type 0xd through 0x40ddd0; Fall rows 13..16.
    LandingSound { row: Option<u32> },
    /// The launch landing 0x423720: a launch (bit 0x200000) cleared on the ground (dust, decal, thump).
    LaunchLanded,
    Unsupported(&'static str),
}

/// What the animation system reports to the controllers (before this tick's submit).
#[derive(Clone, Copy, Debug, Default)]
pub struct AnimationView {
    pub launch_mapped: bool,
    pub cycle_mapped: bool,
    pub land_mapped: bool,
    /// Helper 0x4027e0(group105, allowBlend=true): requested-unmapped, incoming
    /// (when blend weight > 0) or primary group identity. Not clip completion.
    pub land_active: bool,
    /// Primary clip cached progress (+0x98), even when the incoming clip matched.
    pub primary_progress: f32,
    /// +0x1b2c bit 0: pending-request lock.
    pub request_locked: bool,
    pub slam_mapped: bool,
    pub slam_land_mapped: bool,
    pub slam_fall_mapped: bool,
    /// jump_slam / jump_slam_land active (0x4027e0).
    pub slam_active: bool,
    pub slam_land_active: bool,
    /// strafejump_enter / _fall / _land mapped, and which one is active.
    pub strafe_jump_mapped: bool,
    pub strafe_enter_active: bool,
    pub strafe_land_active: bool,
    /// End threshold T for the primary (jump default 0.95; the entry LOCKBEFORE when the stick
    /// is pushed past 0.5).
    pub end_threshold: f32,
    /// The primary entry's LOCKBEFORE as a fraction of its clip, as 0x40e830 returns it (<= 0 when
    /// unset): the strafe jump's land exit compares it directly, whatever the stick.
    pub lock_before: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Input {
    /// Input bit 0x8000 as the dispatcher reads it (edge/hold mapping is host-side).
    pub jump: bool,
    /// Slam (0x10000) and substate-6 (0x20000) action bits, reported if used.
    pub slam: bool,
    pub air_action: bool,
    /// Actor desired planar direction (+0x650/+0x658) and magnitude (+0x660).
    pub direction: Vec2,
    pub magnitude: f32,
    /// actor+0x590 busy marker; nonzero blocks the jump branch.
    pub busy: bool,
    /// Planar velocity the strafe move asks for (the strafe jump keeps running it), m/s.
    pub strafe_target: Vec2,
    /// Current state is strafe (8), and the fire bits (input & 0x18).
    pub strafing: bool,
    pub fire: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Actor {
    pub state: State,
    /// Active permission mask (+0x59c).
    pub permissions: u32,
    /// +a88 bit1, refreshed from prior solver support.
    pub airborne: bool,
    /// +a88 bit2: set by a grounded refresh; Jump air control requires it.
    pub movement_enabled: bool,
    /// +a84 airborne duration.
    pub air_time: f32,
    /// +0x400 fall-eligibility timer.
    pub fall_timer: f32,
    /// Launch flag 0x200000 with timer +0x418.
    pub grace: LaunchGrace,
    one_shot: bool,
    landing_emitted: bool,
    /// Fall controller elapsed (+0x60).
    pub fall_elapsed: f32,
    /// Jump controller cooldown (+0x4c), set to 0.3 on landing.
    pub landing_cooldown: f32,
    /// Requested group (+0x1b24); persists until replaced, retried by the host.
    pub requested_group: Option<u16>,
    /// A+0x1b28 for the next submission of `requested_group` (one-shot): 5 = snap | force (ANIM-2).
    pub requested_flags: u8,
    /// Desired facing from air control (+0x6a0), for the heading seek.
    pub heading_direction: Option<Vec3>,
    /// Saved actor gravity (`C+0x58`), restored when the jump state exits.
    saved_gravity: Option<f32>,
    /// Slam started (`C+0x5c` bit 2).
    slam_started: bool,
    pub slams: u32,
    pub double_jumps: u32,
    /// HOST RULE, not native: the strafe jump forgives rough ground. Off: the original's.
    pub rough_ground: bool,
}

impl Actor {
    pub fn new(definition: &JumpDefinition) -> Self {
        Self {
            state: State::Ordinary,
            permissions: definition.base_permissions & permission::RESTORED,
            airborne: false,
            movement_enabled: false,
            air_time: 0.0,
            fall_timer: 0.0,
            grace: LaunchGrace::default(),
            one_shot: false,
            landing_emitted: false,
            fall_elapsed: 0.0,
            landing_cooldown: 0.0,
            requested_group: None,
            requested_flags: 0,
            heading_direction: None,
            saved_gravity: None,
            slam_started: false,
            slams: 0,
            double_jumps: 0,
            rough_ground: false,
        }
    }

    fn request(&mut self, view: &AnimationView, group: u16) {
        if !view.request_locked {
            self.requested_group = Some(group);
        }
    }

    /// Another controller takes over mid-air (the wall attach, state 3): the exit half of the state switch. The
    /// permissions the jump / fall state took away come back, and nothing it had requested is submitted later.
    pub fn leave(&mut self, definition: &JumpDefinition) {
        self.permissions |= definition.base_permissions & permission::RESTORED;
        self.state = State::Ordinary;
        self.requested_group = None;
        self.requested_flags = 0;
        self.heading_direction = None;
        self.one_shot = false;
        // On the wall the airborne marker is clear (live suburbs1: +0xa88 bit 0 off from the second wall frame to the
        // vault's end, and no fall follows a vault), so the fall delay starts over when the actor comes off.
        self.airborne = false;
        self.air_time = 0.0;
        self.fall_timer = 0.0;
    }

    fn sound_row(definition: &JumpDefinition, first: u32, alternate_first: u32) -> Option<u32> {
        definition.sound_class.map(|(k28, k2c)| {
            let base = if k28 == 1 { alternate_first } else { first };
            base + u32::from(k2c != 2)
        })
    }

    fn switch(
        &mut self,
        to: State,
        definition: &JumpDefinition,
        view: &AnimationView,
        events: &mut Vec<Event>,
    ) {
        let from = self.state;
        // Exit (Fall restores base bits; Jump restores saved gravity, which this
        // core never changes), then the switch restores base permissions.
        self.permissions |= definition.base_permissions & permission::RESTORED;
        self.state = to;
        events.push(Event::StateChanged { from, to });
        let base = definition.base_permissions;
        match to {
            State::Jump { .. } => {
                self.permissions = (self.permissions & !(base & permission::RESTORED))
                    | (base & permission::JUMP_STATE);
                self.one_shot = true;
                self.landing_emitted = false;
                if (!view.launch_mapped || !view.land_mapped) && !definition.missing_clip_exception {
                    self.switch(State::Ordinary, definition, view, events);
                    return;
                }
                self.request(view, GROUP_JUMP_LAUNCH);
                self.state = State::Jump { substate: 1 };
                events.push(Event::JumpSound {
                    row: Self::sound_row(definition, 9, 11),
                });
            }
            State::Fall => {
                self.permissions =
                    (self.permissions & !(base & permission::RESTORED)) | (base & 0x401);
                self.fall_elapsed = 0.0;
                if !view.cycle_mapped || !view.land_mapped {
                    self.switch(State::Ordinary, definition, view, events);
                    return;
                }
                self.request(view, GROUP_JUMP_CYCLE);
            }
            State::Ordinary | State::StrafeJump { .. } => {}
        }
    }

    /// Dispatcher jump and fall branches (0x44ff3b, 0x45020c). Returns handled.
    fn dispatch(
        &mut self,
        definition: &JumpDefinition,
        input: &Input,
        view: &AnimationView,
        events: &mut Vec<Event>,
    ) -> bool {
        // #5 strafe jump: cooldown (+0x4c) <= 0, StrafeJump, perm 0x400, not slam/double-jump
        // substates; from strafe on a jump press, or from jump/fall on fire.
        let slam_subs = matches!(self.state, State::Jump { substate: 4..=6 });
        if self.landing_cooldown <= 0.0
            && definition.strafe_jump
            && self.permissions & permission::JUMP_STATE != 0
            && !slam_subs
            && !matches!(self.state, State::StrafeJump { .. })
            && ((input.strafing && input.jump && !input.busy)
                || (matches!(self.state, State::Jump { .. } | State::Fall) && input.fire))
        {
            self.switch_strafe_jump(definition, view, controller_hint(self), events);
            return true;
        }
        if self.permissions & permission::JUMP != 0 && input.jump && !input.busy {
            if definition.can_jump {
                self.switch(State::Jump { substate: 0 }, definition, view, events);
            }
            return true;
        }
        if self.permissions & permission::FALL != 0
            && definition.can_fall
            && traversal::fall_eligible(true, true, self.airborne, self.fall_timer)
        {
            self.switch(State::Fall, definition, view, events);
            return true;
        }
        false
    }

    /// Init 0x450620: missing clips -> strafe (Ordinary here); airborne -> strafejump_fall;
    /// grounded -> strafejump_enter and the JUMPPOWER impulse (applied in update, sub 1).
    fn switch_strafe_jump(&mut self, definition: &JumpDefinition, view: &AnimationView, airborne: bool, events: &mut Vec<Event>) {
        let from = self.state;
        if !view.strafe_jump_mapped {
            return;
        }
        self.one_shot = !airborne;
        self.state = if airborne { State::StrafeJump { substate: 2 } } else { State::StrafeJump { substate: 1 } };
        self.request(view, if airborne { GROUP_STRAFEJUMP_FALL } else { GROUP_STRAFEJUMP_ENTER });
        events.push(Event::StateChanged { from, to: self.state });
        // 0x450776: the jump sound on every strafe-jump entry, grounded or airborne.
        events.push(Event::JumpSound { row: Self::sound_row(definition, 9, 11) });
    }

    /// Phases A-C of one actor tick. `controller` supplies prior support and
    /// receives the launch impulse and the state's planar velocity changes.
    pub fn update(
        &mut self,
        definition: &JumpDefinition,
        input: &Input,
        view: &AnimationView,
        controller: &mut Controller,
        dt: f32,
    ) -> Result<Vec<Event>, String> {
        if !dt.is_finite() || dt < 0.0 {
            return Err("Invalid jump tick".into());
        }
        let mut events = Vec::new();
        self.heading_direction = None;
        // A. controller update. The strafe jump's tick A 0x465aa0 runs no dispatcher (its own enter /
        // fall / land, slam and double-jump tests, then the strafe firing tick): no fall or jump branch
        // can leave it mid-air [REA; live: strafejump_enter holds to its clip end, ~1.03 s].
        let dispatched = !matches!(self.state, State::StrafeJump { .. }) && self.dispatch(definition, input, view, &mut events);
        if !dispatched {
            match self.state {
                State::Ordinary => {}
                State::Jump { mut substate } => {
                    if self.saved_gravity.is_none() {
                        self.saved_gravity = Some(controller.gravity);
                        self.slam_started = false;
                    }
                    // Tick A 0x467490: slam (attack press inside the JumpSlamEnable/Disable window
                    // of the launch clip) or double jump, from substate 2 only.
                    if substate == 2 {
                        let p = view.primary_progress;
                        if input.slam
                            && definition.jump_slam
                            && definition.slam_enable_time <= p
                            && p <= definition.slam_disable_time
                        {
                            substate = 4;
                            self.permissions &= !permission::FALL;
                            self.slams += 1;
                        } else if input.air_action && definition.double_jump {
                            substate = 6;
                            self.double_jumps += 1;
                        }
                        self.state = State::Jump { substate };
                    }
                    match substate {
                        1 if self.one_shot => {
                            let step = traversal::launch(traversal::LaunchInput {
                                velocity: controller.velocity,
                                body_velocity: controller.body_velocity,
                                direction: Vec3::Y,
                                power: definition.jump_power,
                                airborne: self.airborne,
                                already_launching: self.grace.active,
                                special_surface: false,
                                allow_airborne: false,
                                attached: false,
                            })?;
                            if step.applied {
                                controller.velocity = step.velocity;
                                controller.body_velocity = step.body_velocity;
                                controller.support.launch();
                                self.grace.launch();
                            }
                            events.push(Event::Impulse { applied: step.applied });
                            self.one_shot = false;
                            self.state = State::Jump { substate: 2 };
                        }
                        2 => {
                            if self.grace.active || self.airborne {
                                if controller.velocity.y <= 0.0 {
                                    self.permissions |= definition.base_permissions & permission::FALL;
                                }
                            } else {
                                self.requested_group = Some(GROUP_JUMP_LAND);
                                self.state = State::Jump { substate: 3 };
                                events.push(Event::LandingCue { slam: false });
                            }
                        }
                        3 if view.land_active => {
                            self.landing_cooldown = 0.3;
                            if !self.landing_emitted {
                                self.landing_emitted = true;
                                events.push(Event::LandingSound { row: None });
                            }
                            if definition.run_after_jumping
                                || view.primary_progress > definition.run_after_jumping_time
                            {
                                self.switch(State::Ordinary, definition, view, &mut events);
                            }
                        }
                        4 => {
                            self.landing_cooldown = 0.3;
                            self.request(view, GROUP_JUMP_SLAM);
                            if view.slam_active && !self.slam_started {
                                // Gravity x= JumpSlamGravityScale, velocity zeroed, then 0x404c80
                                // adds (0, gravity, 0) to the actor and body velocity.
                                controller.gravity *= definition.slam_gravity_scale;
                                controller.velocity = Vec3::new(0.0, controller.gravity, 0.0);
                                controller.body_velocity += Vec3::new(0.0, controller.gravity, 0.0);
                                self.slam_started = true;
                            } else if self.slam_started && !self.airborne {
                                self.state = State::Jump { substate: 5 };
                                events.push(Event::LandingCue { slam: true });
                                events.push(Event::LandingSound { row: None });
                            }
                        }
                        5 => {
                            self.landing_cooldown = 0.2;
                            self.request(view, GROUP_JUMP_SLAM_LAND);
                            if view.slam_land_active && view.primary_progress > view.end_threshold {
                                self.switch(State::Ordinary, definition, view, &mut events);
                            }
                        }
                        6 => {
                            self.landing_cooldown = 0.2;
                            self.request(view, GROUP_JUMP_SLAM);
                            let step = traversal::launch(traversal::LaunchInput {
                                velocity: controller.velocity,
                                body_velocity: controller.body_velocity,
                                direction: Vec3::Y,
                                power: definition.jump_power,
                                airborne: self.airborne,
                                already_launching: self.grace.active,
                                special_surface: false,
                                allow_airborne: true,
                                attached: false,
                            })?;
                            if step.applied {
                                controller.velocity = step.velocity;
                                controller.body_velocity = step.body_velocity;
                            }
                            events.push(Event::Impulse { applied: step.applied });
                            self.state = State::Jump { substate: 7 };
                        }
                        7 => {
                            self.landing_cooldown = 0.3;
                            if view.slam_active && view.primary_progress >= view.end_threshold {
                                // 0x453b39..0x453b45: jump_slam_fall goes out with flags 5 (snap | force), which
                                // skips the LOCKBEFORE test.
                                self.requested_group = Some(GROUP_JUMP_SLAM_FALL);
                                self.requested_flags = 5;
                            }
                            if !self.airborne {
                                self.state = State::Jump { substate: 5 };
                                events.push(Event::LandingCue { slam: true });
                            }
                        }
                        _ => {}
                    }
                }
                State::StrafeJump { substate } => {
                    // Attack press in the air: JumpSlam -> slam, else DoubleJump -> double jump.
                    if (input.slam || input.air_action) && substate != 3 && (definition.jump_slam || definition.double_jump) {
                        let sub = if definition.jump_slam { 4 } else { 6 };
                        self.state = State::Jump { substate: sub };
                        if sub == 4 {
                            self.permissions &= !permission::FALL;
                            self.slams += 1;
                        } else {
                            self.double_jumps += 1;
                        }
                    } else {
                        match substate {
                            1 => {
                                if self.one_shot {
                                    let step = traversal::launch(traversal::LaunchInput {
                                        velocity: controller.velocity,
                                        body_velocity: controller.body_velocity,
                                        direction: Vec3::Y,
                                        power: definition.jump_power,
                                        // HOST RULE, not native: he stood when it was pressed. On rough ground he may be off it
                                        // one tick later, and would roll on the spot for the whole clip.
                                        airborne: self.airborne && !self.rough_ground,
                                        already_launching: self.grace.active,
                                        special_surface: false,
                                        allow_airborne: false,
                                        attached: false,
                                    })?;
                                    if step.applied {
                                        controller.velocity = step.velocity;
                                        controller.body_velocity = step.body_velocity;
                                        controller.support.launch();
                                        self.grace.launch();
                                    }
                                    events.push(Event::Impulse { applied: step.applied });
                                    self.one_shot = false;
                                    if self.rough_ground && !step.applied {
                                        self.state = State::StrafeJump { substate: 2 };
                                    }
                                }
                                // HOST RULE, not native: down again before the clip ends (a ledge, a slope, a rock).
                                else if self.rough_ground && !self.grace.active && !self.airborne {
                                    self.requested_group = Some(GROUP_STRAFEJUMP_LAND);
                                    self.requested_flags = 5;
                                    self.state = State::StrafeJump { substate: 3 };
                                    events.push(Event::LandingCue { slam: false });
                                }
                                // enter -> fall at the clip end, with the landing sample (0x465b3d:
                                // the strafe jump's "land" sound plays at the top of the jump).
                                if matches!(self.state, State::StrafeJump { substate: 1 }) && view.strafe_enter_active && view.primary_progress >= 1.0 {
                                    self.request(view, GROUP_STRAFEJUMP_FALL);
                                    self.state = State::StrafeJump { substate: 2 };
                                    events.push(Event::LandingSound { row: Self::sound_row(definition, 13, 15) });
                                }
                            }
                            2 => {
                                if !self.grace.active && !self.airborne {
                                    self.request(view, GROUP_STRAFEJUMP_LAND);
                                    self.state = State::StrafeJump { substate: 3 };
                                    events.push(Event::LandingCue { slam: false });
                                }
                            }
                            _ => {
                                // 0x465aa0: land -> strafe once 0x40e830 (LOCKBEFORE) <= progress [REA; live:
                                // BumbleBee leaves strafejump_land at progress ~0.36, LOCKBEFORE 0.3, stick idle].
                                if view.strafe_land_active && view.primary_progress >= view.lock_before {
                                    // The touchdown (strafejump_land) plays no class sound.
                                    self.landing_cooldown = 0.25;
                                    self.switch(State::Ordinary, definition, view, &mut events);
                                }
                            }
                        }
                    }
                }
                State::Fall => {
                    if !self.airborne {
                        self.request(view, GROUP_JUMP_LAND);
                        events.push(Event::LandingCue { slam: false });
                    }
                    if view.land_active
                        && (definition.run_after_falling
                            || view.primary_progress > definition.run_after_falling_time)
                    {
                        events.push(Event::LandingSound {
                            row: Self::sound_row(definition, 13, 15),
                        });
                        self.switch(State::Ordinary, definition, view, &mut events);
                    }
                }
            }
        }
        if !matches!(self.state, State::Jump { .. }) {
            if let Some(g) = self.saved_gravity.take() {
                controller.gravity = g;
            }
        }
        // B. movement callback of the current state.
        match self.state {
            // Tick B 0x465a10 is the strafe move: it only sets the mover's target.
            State::StrafeJump { .. } => {}
            State::Jump { substate } => {
                let step = traversal::air_step(
                    controller.velocity,
                    input.direction,
                    input.magnitude,
                    definition.jump_movement_scale,
                    dt,
                    u32::from(substate),
                    self.movement_enabled,
                )?;
                controller.velocity = step.velocity;
                self.heading_direction = step.heading_direction;
            }
            State::Fall => self.fall_movement(definition, input, controller, dt)?,
            State::Ordinary => {}
        }
        // The mover's planar seek 0x4069c0, which every state's callback is followed by. Jump and fall ask for no
        // velocity, so it is what limits the stick's push in the air (30 / 1.386 = 21.6 m/s at scale 1). Ordinary
        // movement does its own in the host. [Observed; live suburbs1: 338 of 338 falling frames push 29.8..30.8]
        if self.state != State::Ordinary {
            let target = if matches!(self.state, State::StrafeJump { .. }) { input.strafe_target } else { Vec2::ZERO };
            let rate = self.seek_rate();
            let k = 1.0 - (-rate * dt).exp2();
            controller.velocity.x += (target.x - controller.velocity.x) * k;
            controller.velocity.z += (target.y - controller.velocity.z) * k;
        }
        // C. airborne marker from prior support, fall timer, launch grace.
        if controller.support.supported {
            self.airborne = false;
            self.air_time = 0.0;
            self.movement_enabled = true;
        } else {
            self.airborne = true;
            self.air_time += dt;
        }
        self.fall_timer = traversal::fall_timer(self.fall_timer, self.airborne, false, false, dt)?;
        if self.grace.update(self.airborne, dt)? {
            controller.support.launch_motion = false;
            if self.grace.previous_active {
                events.push(Event::LaunchLanded);
            }
        }
        self.landing_cooldown = (self.landing_cooldown - dt).max(0.0);
        Ok(events)
    }

    /// How fast 0x4069c0 pulls the planar velocity to its target (0x406a1d..0x406b27): the k of 1 - 2^(-k dt).
    fn seek_rate(&self) -> f32 {
        if !self.movement_enabled {
            0.0
        } else if self.grace.active {
            2.0
        } else if self.airborne {
            0.0
        } else {
            10.0
        }
    }

    /// Fall movement 0x40fc60: additive planar acceleration, no damping branch.
    fn fall_movement(
        &mut self,
        definition: &JumpDefinition,
        input: &Input,
        controller: &mut Controller,
        dt: f32,
    ) -> Result<(), String> {
        let scale = f64::from(definition.fall_movement_scale)
            * f64::from(input.magnitude)
            * f64::from(dt)
            * 30.0;
        let ax = (scale * f64::from(input.direction.x)) as f32;
        let az = (scale * f64::from(input.direction.y)) as f32;
        self.fall_elapsed += dt;
        if self.fall_elapsed > 5.0 {
            self.permissions |= definition.base_permissions & permission::FALL_AFTER_LONG_FALL;
        }
        controller.velocity.x += ax;
        controller.velocity.z += az;
        if f64::from(ax) * f64::from(ax) + f64::from(az) * f64::from(az) > 0.25 {
            let length = (f64::from(ax).powi(2) + f64::from(az).powi(2)).sqrt();
            self.heading_direction =
                Some(Vec3::new((f64::from(ax) / length) as f32, 0.0, (f64::from(az) / length) as f32));
        }
        if !controller.velocity.is_finite() {
            return Err("Fall velocity overflow".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mover::{DEFAULT_MARGIN, FlatFloor, Profile};

    fn definition() -> JumpDefinition {
        JumpDefinition {
            jump_power: 17.0,
            jump_movement_scale: 1.0,
            can_jump: true,
            can_fall: true,
            ..Default::default()
        }
    }
    fn view() -> AnimationView {
        AnimationView {
            launch_mapped: true,
            cycle_mapped: true,
            land_mapped: true,
            ..Default::default()
        }
    }

    #[test]
    fn source_integer_uses_low_bit_and_reads_on_as_zero() {
        let mut d = JumpDefinition::default();
        assert!(d.run_after_jumping);
        d.apply("CanRunAfterFalling", "0").unwrap();
        assert!(!d.run_after_jumping, "Falling parser writes the jumping bit");
        d.apply("CanRunAfterJumping", "ON").unwrap();
        assert!(!d.run_after_jumping);
        d.apply("CanRunAfterJumping", "$3").unwrap();
        assert!(d.run_after_jumping);
        assert_eq!(source_integer("-12x"), Ok(-12));
        assert!(!d.apply("Unrelated", "1").unwrap());
    }

    fn run_jump(d: &JumpDefinition) -> (Vec<State>, Actor, Controller) {
        let mut a = Actor::new(d);
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let mut c = Controller::new(profile, Vec3::ZERO);
        let mut floor = FlatFloor::default();
        let dt = 1.0 / 60.0;
        let mut v = view();
        for _ in 0..3 {
            a.update(d, &Input::default(), &v, &mut c, dt).unwrap();
            c.step(&mut floor, dt, Vec3::ZERO).unwrap();
        }
        assert!(c.support.supported && !a.airborne);
        let press = Input { jump: true, ..Default::default() };
        let events = a.update(d, &press, &v, &mut c, dt).unwrap();
        assert_eq!(a.state, State::Jump { substate: 1 });
        assert_eq!(a.requested_group, Some(GROUP_JUMP_LAUNCH));
        assert!(events.iter().any(|e| matches!(e, Event::JumpSound { row: None })));
        c.step(&mut floor, dt, Vec3::ZERO).unwrap();
        let events = a.update(d, &Input::default(), &v, &mut c, dt).unwrap();
        assert!(events.contains(&Event::Impulse { applied: true }));
        let mut states = vec![a.state];
        for _ in 0..240 {
            c.step(&mut floor, dt, Vec3::ZERO).unwrap();
            // The host's animation reports the landing group once it was requested.
            v.land_active = a.requested_group == Some(GROUP_JUMP_LAND);
            v.primary_progress = 0.5;
            a.update(d, &Input::default(), &v, &mut c, dt).unwrap();
            if states.last() != Some(&a.state) {
                states.push(a.state);
            }
            if a.state == State::Ordinary {
                break;
            }
        }
        (states, a, c)
    }

    #[test]
    fn leaving_for_the_wall_mid_jump_gives_the_jump_back() {
        let d = definition();
        let mut a = Actor::new(&d);
        let mut c = Controller::new(Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap(), Vec3::ZERO);
        let press = Input { jump: true, ..Default::default() };
        let mut floor = FlatFloor::default();
        for _ in 0..3 {
            a.update(&d, &Input::default(), &view(), &mut c, 1.0 / 30.0).unwrap();
            c.step(&mut floor, 1.0 / 30.0, Vec3::ZERO).unwrap();
        }
        a.update(&d, &press, &view(), &mut c, 1.0 / 30.0).unwrap();
        assert!(matches!(a.state, State::Jump { .. }) && a.permissions & permission::JUMP == 0);
        a.leave(&d);
        assert_eq!((a.state, a.requested_group), (State::Ordinary, None));
        a.update(&d, &press, &view(), &mut c, 1.0 / 30.0).unwrap();
        assert!(matches!(a.state, State::Jump { .. }), "{:?}", a.state);
    }

    #[test]
    fn jump_with_fall_ability_hands_over_to_fall_after_the_apex() {
        let d = definition();
        let (states, a, c) = run_jump(&d);
        assert_eq!(
            states,
            [State::Jump { substate: 2 }, State::Fall, State::Ordinary]
        );
        assert_eq!(c.foot().y, 0.0);
        assert_eq!(a.permissions, d.base_permissions & permission::RESTORED);
    }

    #[test]
    fn jump_without_fall_ability_lands_through_substate_three() {
        let mut d = definition();
        d.can_fall = false;
        let (states, _, c) = run_jump(&d);
        assert_eq!(
            states,
            [State::Jump { substate: 2 }, State::Jump { substate: 3 }, State::Ordinary]
        );
        assert_eq!(c.foot().y, 0.0);
    }

    #[test]
    fn fall_requires_ability_and_timer_and_denies_jump_inside_fall() {
        let d = definition();
        let mut a = Actor::new(&d);
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let mut c = Controller::new(profile, Vec3::new(0.0, 50.0, 0.0));
        let v = view();
        let dt = 1.0 / 60.0;
        let mut entered = None;
        for tick in 0..30 {
            a.update(&d, &Input::default(), &v, &mut c, dt).unwrap();
            if a.state == State::Fall {
                entered = Some(tick);
                break;
            }
            c.step(&mut FlatFloor::default(), dt, Vec3::ZERO).unwrap();
        }
        // Airborne from the first refresh; 0.15 s timer needs 9 accumulating ticks.
        assert_eq!(entered, Some(9));
        assert_eq!(a.requested_group, Some(GROUP_JUMP_CYCLE));
        let press = Input { jump: true, ..Default::default() };
        a.update(&d, &press, &v, &mut c, dt).unwrap();
        assert_eq!(a.state, State::Fall);
        let mut no_fall = definition();
        no_fall.can_fall = false;
        let mut b = Actor::new(&no_fall);
        for _ in 0..30 {
            b.update(&no_fall, &Input::default(), &v, &mut c, dt).unwrap();
        }
        assert_eq!(b.state, State::Ordinary);
    }

    #[test]
    fn fall_movement_adds_without_damping() {
        let d = definition();
        let mut a = Actor::new(&d);
        a.state = State::Fall;
        let profile = Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap();
        let mut c = Controller::new(profile, Vec3::new(0.0, 50.0, 0.0));
        c.velocity = Vec3::new(2.0, 0.0, 0.0);
        let input = Input { direction: Vec2::X, magnitude: 1.0, ..Default::default() };
        a.update(&d, &input, &view(), &mut c, 0.1).unwrap();
        assert!((c.velocity.x - 5.0).abs() < 1e-6);
        assert!(a.heading_direction.is_some());
        a.update(&d, &Input::default(), &view(), &mut c, 0.1).unwrap();
        assert!((c.velocity.x - 5.0).abs() < 1e-6);
    }

    /// A running jump of the original's BumbleBee, measured at 30 fps with the stick full forward: 13.36 m/s at the
    /// launch, 18.05 twenty frames later. He never gathers speed without end.
    #[test]
    fn a_running_jump_gains_what_the_original_gains() {
        let d = definition();
        let input = Input { direction: Vec2::X, magnitude: 1.0, ..Default::default() };
        let run = |frames: usize| {
            let mut a = Actor::new(&d);
            a.state = State::Fall;
            a.movement_enabled = true;
            a.airborne = true;
            a.grace.launch();
            let mut c = Controller::new(Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap(), Vec3::new(0.0, 50.0, 0.0));
            c.velocity = Vec3::new(13.36, 0.0, 0.0);
            for _ in 0..frames {
                a.update(&d, &input, &view(), &mut c, 1.0 / 30.0).unwrap();
            }
            c.velocity.x
        };
        assert!((run(1) - 13.70).abs() < 0.02, "{}", run(1));
        assert!((run(20) - 18.05).abs() < 0.03, "{}", run(20));
        assert!(run(600) < 21.7);
    }

    /// In the strafe jump he comes to the strafe's own speed; stepping off a ledge nothing pulls at him.
    #[test]
    fn the_strafe_jump_seeks_the_strafe_speed() {
        let d = definition();
        let input = Input { direction: Vec2::X, magnitude: 1.0, strafe_target: Vec2::new(16.0, 0.0), ..Default::default() };
        let mut a = Actor::new(&d);
        a.state = State::StrafeJump { substate: 2 };
        a.movement_enabled = true;
        a.airborne = true;
        let mut c = Controller::new(Profile::resize(2.0, 1.4, DEFAULT_MARGIN).unwrap(), Vec3::new(0.0, 50.0, 0.0));
        c.velocity = Vec3::new(10.0, 0.0, 0.0);
        a.update(&d, &input, &view(), &mut c, 1.0 / 30.0).unwrap();
        assert_eq!(c.velocity.x, 10.0);
        a.grace.launch();
        for _ in 0..300 {
            a.update(&d, &input, &view(), &mut c, 1.0 / 30.0).unwrap();
        }
        assert!((c.velocity.x - 16.0).abs() < 0.01, "{}", c.velocity.x);
    }
}
