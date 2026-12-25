//! The AI brain of an AI actor: the shipped `scripts\combat.scp` run by tf_core::scp, with the creature
//! conditions and actions it needs (ai-brain-survey.md, scp-interpreter.md 4.3) implemented over the
//! actor (`me`) and its opponent (the player). Actions write the native input word's buttons to the
//! actor's lab pad (0x02 attack J, 0x2000 kick K, 0x08 fire1 U, 0x20 strafe O, 0x200/0x400 block L,
//! 0x8000 jump Space, 0x40 transform T) and the AI stick (0x405d90) toward the move target.
//!
//! Ported: perception 0x464430 (known / LOS / unseen time), the attack ring (actors::ring, approach
//! tokens [0x7707bc]), the melee planner 0x456f80 on the `A+0x634` status bits, EngageOpponent's jink
//! and ring spacing, CloseStrafe (ai-brain-survey.md, ai-perception.md, ai-movement.md, fight-live.md).
//! LAB stand-ins (each counted in `lab_paths`, none silent; audited 2026-11-29): navigation without a
//! level .ai2 (one open corridor every point lies on; TF_NAV=none gives the native no-network
//! semantics), MoveSideways' screen side (INFERRED right), the jump attack (its 0x1000 | 0x4000 bits have no reader),
//! BlockRequest forceonmelee (INFERRED), AttackPOI (no mission POI module), CarDrive's smoke effect 30
//! (stop-for-lights needs level traffic lights, see CarDrive), SetPhysicsState immunity flags, the boss damage-window bit, IronHideShoot's
//! reload global, and any condition / action not ported
//! (counted by name), FIRERATE default 1.0 [INFERRED parser default].
use super::actor::Control;
use bevy::prelude::*;
use std::collections::BTreeMap;
use tf_core::firing::Lcg;
use tf_core::scp::{self, Host, Scratch, View};

/// Flag words `A+0x7ec` (take-hit bits) and `A+0x7f0` (script flags) as SetFlag / GetFlag see them.
mod flag {
    pub const TAKE_HIT_PHYSICS: u32 = 1 << 0;
    pub const TAKE_HIT_MELEE: u32 = 1 << 1;
    pub const TAKE_HIT_REFLECT: u32 = 1 << 2;
    pub const TAKE_HIT: u32 = 1 << 3;
    pub const STUCK_ESCAPE: u32 = 1 << 8;
    pub const TEMP_BLOCK: u32 = 1 << 9;
    pub const STUCK_BY_PICKUP: u32 = 1 << 10;
    pub const FORCE_DUMMY: u32 = 1 << 11;
    pub const REACHED_SPLINE_END: u32 = 1 << 12;
    pub const FOLLOWING_SPLINE: u32 = 1 << 13;
}

fn flag_bit(name: &str) -> Option<u32> {
    Some(match name.to_ascii_lowercase().as_str() {
        "takehitphysics" => flag::TAKE_HIT_PHYSICS,
        "takehitmelee" => flag::TAKE_HIT_MELEE,
        "takehitreflect" => flag::TAKE_HIT_REFLECT,
        "takehit" => flag::TAKE_HIT,
        "stuckescape" => flag::STUCK_ESCAPE,
        "tempblock" => flag::TEMP_BLOCK,
        "stuckbypickup" => flag::STUCK_BY_PICKUP,
        "forcedummy" => flag::FORCE_DUMMY,
        "reachedsplineend" => flag::REACHED_SPLINE_END,
        "followingspline" => flag::FOLLOWING_SPLINE,
        _ => return None,
    })
}

/// Where an action keeps a nav block of its own: the action record's `R+0x84` or the personal locator's `A+0x710`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockSlot {
    Own,
    Locator,
}

/// The goal block a move request passes: the opponent's block `B+0xd20` (its `E+0x150..0x164`) or a slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockRef {
    Opponent,
    Slot(BlockSlot),
}

/// One step of an action's goal-block upkeep, run by the host on the level's network set (actors::apply).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BlockOp {
    /// An empty block (no network, no link, cursors 0).
    Empty(BlockSlot),
    /// A copy of the opponent's block `B+0xd20`.
    FromOpponent(BlockSlot),
    /// A copy of the actor's own block `A+0xd20`.
    FromSelf(BlockSlot),
    /// The action's best squared distance (`R+0x70`, `R+0x6c`).
    SetBest(f32),
    /// 0x541fb0(ctx, point, block, 0, budget, 1, &best or null) on all networks (point in the lab frame).
    Locate { slot: BlockSlot, point: Vec3, budget: u32, best: bool },
}

/// What the brain asks of the body this tick.
#[derive(Debug, Clone, Default)]
pub struct Output {
    /// The move request of this tick (0x54bc10; cleared per tick with a nav network).
    pub request: Option<tf_core::ai::MoveRequest>,
    /// The goal block the request passes (0x54bc10 arg 4; None = the request site keeps none in the lab).
    pub block: Option<BlockRef>,
    /// The actions' work on their goal blocks this tick, in order (ai-navigation.md 1.1-1.4, ai-movement.md 3-4).
    pub blocks: Vec<BlockOp>,
    pub run: bool,
    /// Face target `E+0x1d8` (desired facing `A+0x6a0`).
    pub face: Option<Vec3>,
    pub press: Vec<KeyCode>,
    pub hold: Vec<KeyCode>,
    /// Input bits without a lab key (0x100 dodge / roll).
    pub bits: u32,
    /// SetPhysicsState (0x43b5b0) this tick: immune to shots / thrown / melee (None = key absent).
    pub immunity: Option<[Option<bool>; 3]>,
    /// Special input bit this tick (0x40000 / 0x80000 / 0x100000 / 0x200000 / 0x400000 / 0x800000).
    pub special: u32,
    /// CarDrive this tick: Some(new driver state) (Some(None) = driver off).
    pub car: Option<Option<super::actor::CarAi>>,
}

#[derive(Debug, Clone, Default)]
struct EngageRun {
    engage: Option<tf_core::ai::Engage>,
    /// `R+0x78` current delay, `R+0x7c` later delay, `R+0x9c` timer, `R+0x68` shots left, `R+0x6a` bit 1.
    delay: f32,
    later: f32,
    timer: f32,
    shots_left: Option<u32>,
    chain_done: bool,
    plan: Option<(tf_core::ai::MeleePlan, u8, u32)>,
}

#[derive(Debug, Clone, Copy, Default)]
struct CloseRun {
    sweep: f32,
    time: f32,
    range: f32,
    clockwise: bool,
    jump: bool,
    roll: bool,
    rollaway: bool,
    slam: bool,
    shoot: bool,
    start: Vec3,
    latched: bool,
    elapsed: f32,
    stuck_flips: u8,
}

#[derive(Debug, Clone, Copy, Default)]
struct PickupRun {
    acquire: f32,
    throw: f32,
    dont: bool,
    target: Option<(Vec3, f32)>,
    grab_pressed: bool,
    thrown: bool,
    carry_face: f32,
    post_grab: f32,
}

#[derive(Debug, Clone, Copy, Default)]
struct ChargeRun {
    delay: f32,
    range: f32,
    overshoot: f32,
    locked: Option<Vec3>,
    run_time: f32,
    overshoot_left: f32,
    wait: f32,
}

/// Scratch of the nav actions GoToOrigin / GoToLocator / GoToNearestNode / FlyAway.
#[derive(Debug, Clone, Copy, Default)]
struct GoRun {
    arrived: bool,
    face: Vec3,
    turn: f32,
    goal: f32,
    xz: bool,
    run: bool,
    locator: Option<Vec3>,
    face_opponent: bool,
    ignore_path: bool,
    phase: bool,
    timer: f32,
    speed: f32,
}

#[derive(Debug, Clone, Copy, Default)]
struct SideRun {
    start: Vec3,
    back: Vec3,
    side: Vec3,
    distance: f32,
    roll: bool,
    ray_time: f32,
    ray_timer: f32,
    stuck_flips: u8,
}

#[derive(Debug, Clone, Copy, Default)]
struct RetreatRun {
    goal: f32,
    range: f32,
    spread: f32,
    min: f32,
    max: f32,
    jink: f32,
    timer: f32,
}

/// Per-actor brain state besides the runner (host-side fields of `A` and `S`).
#[derive(Debug, Clone, Default)]
pub struct Mind {
    /// HoverAvoid candidates tried (lab counter).
    pub hover_avoid_candidates: u32,
    /// HoverAttack fire presses (lab counter).
    pub hover_shots: u32,
    pub memory: tf_core::ai::Memory,
    pub flags: u32,
    pub saved_take_hit: u32,
    pub awake: bool,
    pub strafe: bool,
    pub time: f32,
    pub last_struck: Option<f32>,
    /// `A+0x730`: game time of the last BlockRequest roll (0 = never rolled).
    pub block_roll: f32,
    pub overlap: f32,
    pub walk_to_locator_until: Option<f32>,
    engage: EngageRun,
    block: Option<(f32, bool, bool)>,
    close: Option<CloseRun>,
    retreat: Option<RetreatRun>,
    sideways: Option<SideRun>,
    go: GoRun,
    /// Personal locator "CreaturePos" `A+0x6f0` (SetLocator), origin `A+0x2b0` + heading `A+0x5ec`.
    pub locator: Option<Vec3>,
    pub origin: Option<(Vec3, f32)>,
    /// Nav: TF_NAV=none (native no network) vs the LAB open corridor; TimeOffPath `E+0x1fc`; the
    /// persisted request of the no-network dispatcher.
    pub nav_none: bool,
    pub time_off_path: f32,
    pub persisted: Option<tf_core::ai::MoveRequest>,
    /// StuckByObstacle `(A+0x7f0 >> 13) & 3` (one-frame pulse).
    pub stuck_obstacle: u8,
    /// `A+0x4f8` LOSTimer: time the target has been held continuously in sight.
    pub los_time: f32,
    /// Perception (0x464430, ai-perception.md): the opponent is known, and time it has been out of sight.
    pub known: bool,
    pub unseen: f32,
    pub los: bool,
    /// Attack ring (actors::ring): CanApproach granted, ring count.
    pub can_approach: bool,
    pub gang_size: usize,
    /// Category `A+0x5e4`, special phase `A+0x7c0`, last special time `A+0x758`.
    pub category: u8,
    pub phase: i32,
    /// SpecialCharge flag word: the delay bit this tick and a consumed restart request.
    pub charge_delay: bool,
    pub charge_restart: bool,
    pub last_special: Option<f32>,
    special_move: Option<(u32, f32, f32, bool)>,
    /// AI pickup (ai-pickup.md): this frame's candidate (prop index, position, radius) from the
    /// round-robin scan, the last EngageOpponentWithPickup call `A+0x77c`, and the action scratch.
    pub candidate: Option<(usize, Vec3, f32)>,
    pub last_pickup_action: Option<f32>,
    pickup: PickupRun,
    charge: Option<ChargeRun>,
    madman_timer: f32,
    /// EngageOpponent jink timer `A+0x72c` / point `A+0x6d0`; ring slot angle (16-bit units).
    jink_timer: f32,
    jink_point: Option<Vec3>,
    jink_side: bool,
    pub slot: Option<u16>,
    /// The level path network this actor walks on (`E+0x150`, lab space) and its current link
    /// (`E+0x154`), relocated every tick [LAB: a full nearest-link scan instead of 0x54b730's budget].
    pub network: Option<std::sync::Arc<tf_formats::ai2::Network>>,
    pub nav_link: Option<u16>,
    pub nav_cursor: usize,
    pub on_path: bool,
    /// The level's network set in its native frame (positions and y bands about the lab anchor, z not
    /// mirrored) and the mode-1 follower's state (tf_core::nav::follow_set, 0x545410).
    pub native: Option<std::sync::Arc<tf_core::nav::NetSet>>,
    pub nav: tf_core::nav::NavState,
    /// The player's nav block this tick and the player's lab position: a mode-1 request at the player takes
    /// this block as its goal block (0x54bc10 with &O+0xd20, ai-pickup.md 1).
    pub player_block: Option<(tf_core::nav::NavState, Vec3)>,
    /// The action record's goal block `R+0x84` and best distance `R+0x70`, and the personal locator's block.
    pub own_block: tf_core::nav::NavState,
    pub own_best: f32,
    pub locator_block: tf_core::nav::NavState,
    pub out: Output,
    pub lab_paths: BTreeMap<String, u32>,
    pub actions: BTreeMap<String, u32>,
    /// Transform tolerance block `A+0x794` (tf_core::tols). The lab AIs stand in for a module spawn without a
    /// #Transform* keyword: the module constructor's band (65 +- 35 m, 40 m/s) [LAB: no module record].
    pub tols: tf_core::tols::Tols,
}

impl Mind {
    /// SpecialCharge scratch (ai-specials.md 4.1) for traces: lock, run time, overshoot timer, delay.
    pub fn charge_dump(&self) -> Option<serde_json::Value> {
        self.charge.map(|c| serde_json::json!({
            "locked": c.locked.map(|p| p.to_array()), "run": c.run_time, "over": c.overshoot_left, "delay": c.wait,
        }))
    }
    pub fn jink_point_dump(&self) -> Option<[f32; 3]> {
        self.jink_point.map(|p| p.to_array())
    }
    /// MoodForMelee 0x4568c0 -> 0x448f80: aggression > 0.1, or more than 10 s since last struck
    /// [health / category 0x16-0x17 branches not ported].
    pub fn mood_for_melee(&self) -> bool {
        self.memory.script_aggression() > 0.1 || self.time - self.last_struck.unwrap_or(-100.0) > 10.0
    }

    fn lab(&mut self, what: &str) {
        *self.lab_paths.entry(what.to_string()).or_default() += 1;
    }

    /// Stuck probe results (0x44e300): StuckByPickup `A+0x7f0 |= 0x1000`, StuckByObstacle 1 / 2.
    pub fn stuck_pulse(&mut self, pickup: bool, obstacle: u8) {
        if pickup {
            self.flags |= flag::STUCK_BY_PICKUP;
        }
        self.stuck_obstacle = obstacle;
    }

    /// 0x4727e0 clears the stuck pulse bits every frame.
    pub fn clear_pulses(&mut self) {
        self.flags &= !flag::STUCK_BY_PICKUP;
        self.stuck_obstacle = 0;
    }
}

/// The opponent facts the brain reads (from the player's Control).
#[derive(Debug, Clone, Copy)]
pub struct Opponent {
    pub position: Vec3,
    pub centre: Vec3,
    pub radius: f32,
    pub alive: bool,
    pub large: bool,
    pub attacking: bool,
    pub heavy_recoil: bool,
    /// LOS eye point (ai-perception.md 4): the body point 0x445460 (capsule centre `A+0x920`) raised by
    /// 0.75 x `A+0xa04`, the controller half height h/2 + margin that resize 0x416b80 writes.
    pub eye: Vec3,
    /// Speed 0x4379c0: the car's last update speed V+0x294 / the air form's speed in vehicle form [air: start-of-frame
    /// |V| A+0x288 taken for node +0x2e8, INFERRED], else the horizontal body speed.
    pub speed: f32,
}

impl Opponent {
    pub fn of(c: &Control) -> Option<Opponent> {
        let m = c.mover?;
        Some(Opponent {
            position: c.position,
            centre: m.position,
            radius: m.profile.radius,
            alive: c.enabled && c.victim.as_ref().is_none_or(|v| !v.dead),
            large: c.victim.as_ref().is_some_and(|v| v.size_class >= 4),
            attacking: c.phase == "attack",
            heavy_recoil: c.recoil.as_ref().is_some_and(|r| r.group.starts_with("flyback")),
            eye: super::actors::eye_point(&m),
            speed: match (&c.car, &c.flight) {
                (Some(car), _) if c.phase == "vehicle" => car.car.speed.abs(),
                (_, Some((_, air))) if c.phase == "vehicle" => air.speed,
                _ => m.body_velocity.with_y(0.0).length(),
            },
        })
    }
}

pub struct Ctx<'a> {
    pub mind: &'a mut Mind,
    pub me: &'a Control,
    pub opp: Option<Opponent>,
}

impl Ctx<'_> {
    fn distance(&self, third_on_large: bool) -> f32 {
        let (Some(o), Some(m)) = (self.opp, self.me.mover) else { return f32::MAX };
        let d = (o.centre - m.position).length() - o.radius - m.profile.radius;
        let large = o.large || self.me.victim.as_ref().is_some_and(|v| v.size_class >= 4);
        if third_on_large && large { d * 0.333 } else { d }
    }
    fn ability(&self, name: &str) -> bool {
        self.me.abilities.iter().any(|a| a.eq_ignore_ascii_case(name))
    }
    fn robot_form(&self) -> bool {
        !matches!(self.me.phase.as_str(), "vehicle" | "to_vehicle" | "to_robot" | "vehicle_land" | "transform_land")
    }
    fn value(&mut self, text: &str, rng: &mut Lcg) -> f32 {
        if !text.chars().any(|c| c.is_ascii_alphabetic() || c == '(') {
            return scp::atof(text);
        }
        let mind = &*self.mind;
        let (agg, tm, tp) = (mind.memory.script_aggression(), mind.memory.thrashed_melee, mind.memory.thrashed_phys);
        let fire_rate = self.me.fire_rate;
        scp::evaluate(text, |name| match name.to_ascii_lowercase().as_str() {
            "rand" => rng.next(),
            "true" => 1.0,
            "false" => 0.0,
            "max" => f32::MAX,
            "aggression" | "aggresion" | "agression" | "agresion" => agg,
            "thrashed" | "thrashedmelee" => tm,
            "thrashedphys" => tp,
            "firerate" => fire_rate,
            "pickuprate" => 0.0,
            other => scp::atof(other),
        })
        .0
    }
}

impl Host for Ctx<'_> {
    fn condition(&mut self, name: &'static str, arg: Option<&str>, _prep: f32, _view: &View, rng: &mut Lcg) -> f32 {
        let b = |v: bool| if v { 1.0 } else { 0.0 };
        match name {
            "GotOpponent" => b(self.mind.known && self.opp.is_some_and(|o| o.alive)),
            "DistanceBetweenOpponent" => self.distance(arg.is_some_and(|a| a.eq_ignore_ascii_case("ThirdScaleOnLargeCreature"))),
            "OpponentRange" => self.distance(false),
            "RobotForm" => b(self.robot_form()),
            "CarForm" | "SecondaryForm" => b(matches!(self.me.phase.as_str(), "vehicle")),
            "OnGround" => b(self.robot_form() && self.me.mover.is_some_and(|m| m.support.supported)),
            "Ability" => {
                // 0x412c20: phase gates (Ironhide 7, Megatron 8) before the ability bit.
                let n = arg.unwrap_or("").to_ascii_lowercase();
                let (c, ph) = (self.mind.category, self.mind.phase);
                let gated = match (c, n.as_str()) {
                    (7, "specialcharge") => ph == 1,
                    (7, "specialshootlikeamadman") => ph == 0,
                    (8, "specialcharge") => ph == 0,
                    (8, "specialflail") => ph == 1,
                    (8, "specialmegatronflame") => ph == 2,
                    _ => true,
                };
                let v = gated
                    && match n.as_str() {
                        "pickup" => ["PickupPole", "PickupBlock", "PickupSmall"].iter().all(|a| self.ability(a)),
                        "specialelectrocute" => self.ability("CanElectrocute"),
                        "specialreelin" => self.ability("CanReelIn"),
                        other => self.ability(other),
                    };
                b(v)
            }
            "CanApproach" => b(self.mind.can_approach),
            "MoodForMelee" => b(self.mind.mood_for_melee()),
            "GetFlag" => {
                let n = arg.unwrap_or("");
                if n.eq_ignore_ascii_case("StuckByObstacle") {
                    f32::from(self.mind.stuck_obstacle)
                } else {
                    b(flag_bit(n).is_some_and(|f| self.mind.flags & f != 0))
                }
            }
            "HasPickup" => {
                // Holding, or in the pickup / carry state; "Pole" also needs a pole in carry mode.
                let held = self.me.holding || self.me.phase == "pickup";
                let pole = arg.is_some_and(|a| a.eq_ignore_ascii_case("pole"));
                b(held && (!pole || (self.me.holding && self.me.carry_kind == Some(tf_core::pickup::Kind::Pole))))
            }
            "PickupAvailable" => {
                let any = !self.me.pickup_abilities.is_empty();
                let rested = self.mind.last_pickup_action.is_none_or(|t| self.mind.time - t >= 8.0);
                b(any && rested && self.mind.candidate.is_some())
            }
            "CanOperateSpecialMove" => self.can_operate_special(),
            "SpecialPhase" => {
                if matches!(self.mind.category, 16 | 22 | 23) { self.mind.phase as f32 } else { 0.0 }
            }
            "PickupHot" => 0.0,
            // No #Creature / #AttackWave POI module and no #KeyLocation module in the lab: the native
            // values for their absence (ai-navigation.md 1.9).
            "HasActivePOI" | "StickToKeyLocation" | "OutsideKeyLocation" => 0.0,
            "OnPath" => {
                if self.mind.nav_none {
                    0.0
                } else {
                    self.mind.lab("nav: LAB open corridor (OnPath 1)");
                    1.0
                }
            }
            "TimeOffPath" => {
                if self.mind.nav_none {
                    self.mind.time_off_path
                } else {
                    0.0
                }
            }
            "StuckTime" => self.me.stuck_time,
            "BeenStruckTime" => self.mind.last_struck.map_or(f32::MAX, |t| self.mind.time - t),
            "BeenStruck" => b(self.mind.last_struck.is_some_and(|t| self.mind.time - t < 0.05)),
            // A+0x754: FLT_MAX stays FLT_MAX; a fresh actor reads 0 [zero-init INFERRED].
            "WalkToLocatorTime" => self.mind.walk_to_locator_until.map_or(0.0, |t| if t == f32::MAX { f32::MAX } else { (t - self.mind.time).max(0.0) }),
            "BlockRequest" => {
                if arg.is_some_and(|a| a.eq_ignore_ascii_case("forceonmelee")) {
                    self.mind.lab("BlockRequest forceonmelee: opponent attacking [INFERRED]");
                    b(self.opp.is_some_and(|o| o.attacking))
                } else {
                    // 0x43b500: at most one roll per 2 s (A+0x730 = time of the last roll, 0 = never): stamp the
                    // time, then U[0,1) (0x618540) < BlockChance (def+0x270; 0.5 unless the cfg sets it) -> 1.
                    let last = self.mind.block_roll;
                    if last != 0.0 && self.mind.time - last < 2.0 {
                        0.0
                    } else {
                        self.mind.block_roll = self.mind.time;
                        b(rng.next() < self.me.block_chance)
                    }
                }
            }
            "TolsRemainAsCar" | "TolsRemainAsRobot" | "TolsTransToCar" | "TolsTransToRobot" => {
                // ai-vehicles.md 1.3 / "Tols decoded" (0x465360, 0x44b670, 0x44b4a0, 0x44b5c0): the player [0x770614]
                // band test on the model positions; age A+0x430 = the brain's time since spawn [INFERRED same clock].
                let input = tf_core::tols::TolsInput {
                    vehicle: !self.robot_form(),
                    age: self.mind.time,
                    following_spline: self.mind.flags & flag::FOLLOWING_SPLINE != 0,
                    boss_gate: self.boss_gate(),
                    player: self.opp.map(|o| (o.position.distance_squared(self.me.position), o.speed)),
                };
                let t = self.mind.tols;
                b(match name {
                    "TolsRemainAsCar" => t.remain_as_car(&input),
                    "TolsRemainAsRobot" => t.remain_as_robot(&input),
                    "TolsTransToCar" => t.trans_to_car(&input),
                    _ => t.trans_to_robot(&input),
                })
            }
            "OpponentOverlapTime" => self.mind.overlap,
            "Awake" => b(self.mind.awake),
            "LOSTimer" => self.mind.los_time,
            "MoodForMeleeUnused" => 0.0,
            other => {
                self.mind.lab(&format!("condition {other}: 0 (not ported)"));
                0.0
            }
        }
    }

    fn action(&mut self, name: &'static str, args: &[String], first: bool, dt: f32, scratch: &mut Scratch, rng: &mut Lcg) -> bool {
        if first {
            *self.mind.actions.entry(name.to_string()).or_default() += 1;
        }
        match name {
            "SetFlag" => {
                for a in args {
                    let (n, v) = a.split_once('=').unwrap_or((a.as_str(), "1"));
                    if n.eq_ignore_ascii_case("TakeHitSave") {
                        self.mind.saved_take_hit = self.mind.flags & 0xf;
                    } else if n.eq_ignore_ascii_case("TakeHitRestore") {
                        self.mind.flags = (self.mind.flags & !0xf) | self.mind.saved_take_hit;
                    } else if let Some(bit) = flag_bit(n) {
                        let on = self.value(v, rng) != 0.0;
                        if on { self.mind.flags |= bit } else { self.mind.flags &= !bit }
                    }
                }
                true
            }
            "SetStrafe" => {
                if first {
                    self.mind.strafe = !args.first().is_some_and(|a| a.eq_ignore_ascii_case("false"));
                }
                true
            }
            "WakeUp" => {
                self.mind.awake = true;
                true
            }
            "SetMinAggression" => {
                let v = args.first().map_or(0.0, |a| self.value(a, rng));
                self.mind.memory.min_aggression = v;
                true
            }
            "SetWalkToLocatorTimer" => {
                let v = args.first().map_or(f32::MAX, |a| if a.eq_ignore_ascii_case("max") { f32::MAX } else { self.value(a, rng) });
                self.mind.walk_to_locator_until = Some(if v == f32::MAX { f32::MAX } else { self.mind.time + v });
                true
            }
            "SetPhysicsState" => {
                // 0x43b5b0: `static=` and the three immunity keys. `static=` [Observed 0x43b630..0x43b666]: f = 1.0 unless
                // the value is 0, then 0x4f3850(f, 0, 1) on the actor's entity: E+0x8a = f, E+0x48 = 0, E+0xa9 bit 4
                // set, body frozen when f != 0 else unfrozen (0x622c00). For a creature this does not last: the
                // controller update 0x416f00 re-freezes its body every call and the creature record zeroes E+0x8a
                // every tick (physics-contacts.md COLL-12), and E+0xa9 bit 4 is read only by the car ram's prop
                // query (no creature there). So nothing to host for actors (AI-3).
                let mut imm = [None; 3];
                for a in args {
                    let lower = a.trim_matches('"').to_ascii_lowercase();
                    let Some((key, value)) = lower.split_once('=') else { continue };
                    // Shipped spellings: "true" / "false" and 1 / 0 (0x53cbe0).
                    let value = value.trim();
                    let on = value == "true" || value.parse::<f32>().is_ok_and(|v| v != 0.0);
                    match key.trim() {
                        "immunetoshots" => imm[0] = Some(on),
                        "immunetothrown" => imm[1] = Some(on),
                        "immunetomelee" => imm[2] = Some(on),
                        "static" => {}
                        _ => {}
                    }
                }
                self.mind.out.immunity = Some(imm);
                true
            }
            "Transform" => {
                // 0x46f360 (scp-interpreter.md "LEVEL-3 action done rules") [Observed].
                let words: Vec<String> = args.iter().map(|a| a.trim_matches('"').to_ascii_lowercase()).collect();
                // RobotTime= only writes A+0x7b4 (0x46f499) and finishes, never pressing. A+0x7b4 is the robot hold T+0x20
                // of the tolerance block T = A+0x794: the Tols predicates read it (0x465360 / 0x44b670: > 0 -> remain a
                // robot) and nothing decrements it (ai-vehicles.md 1.3) [Observed, LEVEL-3].
                if let Some(w) = words.iter().find(|w| w.starts_with("robottime=")) {
                    self.mind.tols.robot_time = scp::atof(&w["robottime=".len()..]);
                    return true;
                }
                // The Car word clears the strafe flag on every call.
                if words.iter().any(|w| w == "car") {
                    self.mind.strafe = false;
                }
                // There is no `robot` word natively: the target is the robot whenever neither `car` nor `secondary`
                // is given (0x46f360 word parse, scp-interpreter.md) [Observed].
                let want_robot = !words.iter().any(|w| w == "car" || w == "secondary");
                let in_robot = self.robot_form();
                if want_robot != in_robot && first {
                    // Instant switches the form at once natively (0x46b640..); LAB: the ordinary transform.
                    if words.iter().any(|w| w == "instant") {
                        self.mind.lab("Transform Instant: ordinary transform in the lab");
                    }
                    self.mind.out.press.push(KeyCode::KeyT);
                }
                // UntilDone: the vehicle-form bit A+0x628 & 0x40000, which flips on the first tick of the transform
                // (car: to_vehicle / vehicle_land / vehicle; robot: anything else). UntilDoneState also waits until
                // the transform state 6 is left (the whole clip).
                let car_form = matches!(self.me.phase.as_str(), "to_vehicle" | "vehicle_land" | "vehicle");
                let bit = if want_robot { !car_form } else { car_form };
                if words.iter().any(|w| w == "untildonestate") {
                    bit && (if want_robot { in_robot } else { self.me.phase == "vehicle" })
                } else if words.iter().any(|w| w.starts_with("untildone")) {
                    bit
                } else {
                    true
                }
            }
            "CarDrive" => {
                // 0x45a5f0 (ai-vehicles.md 1.1). Guard: the vehicle simulation must run (A+0x628 &
                // 0x1000), else done at once (robot form).
                if self.robot_form() || (self.me.car.is_none() && self.me.flight.is_none()) {
                    return true;
                }
                let words: Vec<String> = args.iter().map(|a| a.trim_matches('"').to_ascii_lowercase()).collect();
                let has = |w: &str| words.iter().any(|a| a == w);
                let value = |key: &str| words.iter().find_map(|a| a.find(key).and_then(|i| a[i + key.len()..].trim().parse::<f32>().ok()));
                let overshoot = value("overshoot=").unwrap_or(0.0);
                let speed = value("speed=").unwrap_or(60.0);
                let range = value("range=");
                if has("shootatopp") {
                    // Action mask 0x08 (fire 1): the vehicle weapon key.
                    self.mind.out.hold.push(KeyCode::KeyU);
                }
                if has("smoke") {
                    self.mind.lab("CarDrive smoke: effect 30 not drawn");
                }
                if has("park") {
                    self.mind.out.car = Some(Some(super::actor::CarAi::Park));
                    return false;
                }
                if has("end") {
                    self.mind.out.car = Some(None);
                    return true;
                }
                // ignorelights is overwritten by A+0x7bc & 0x10. Stop-for-lights 0x43e940 sweeps proxy category 4, which
                // holds only the level's traffic lights (manager 0x48b510) and the queue of cars already stopped at
                // them (0x437000 -> 0x420d90; ai-vehicles.md "Stop-for-lights layer 4"). The lab has no lights, so the
                // sweep cannot hit and nothing stops, as natively without lights; the light records are level-side.
                // gotoopponent / gotoplayer: the lab opponent is the player.
                let target = if has("gotoopponent") || has("gotoplayer") { self.opp.map(|o| o.position) } else { None };
                let Some(t) = target else { return false };
                // Range test against the player (target to player, strict).
                if let (Some(r), Some(o)) = (range, self.opp) {
                    if (t - o.position).length_squared() < r * r {
                        self.mind.out.car = Some(None);
                        return true;
                    }
                }
                // Goal = the one-radius carrot pushed `overshoot` further along its direction.
                let pos = self.me.position;
                let dir = (t - pos).with_y(0.0).normalize_or_zero();
                let goal = pos + dir * (self.me.body_radius + overshoot);
                self.mind.out.car = Some(Some(super::actor::CarAi::Drive { goal, speed_mph: speed, arrival: None, k: 100.0 }));
                false
            }
            "HoverAttack" => self.hover_attack(args, dt, scratch, rng),
            "HoverAvoid" => self.hover_avoid(args, first, scratch, rng),
            "DoAttack" => {
                let a = args.first().map(|s| s.to_ascii_lowercase()).unwrap_or_default();
                let key = if a == "jumporkick" {
                    if (rng.next_raw() >> 16) > 0x8000 { KeyCode::Space } else { KeyCode::KeyK }
                } else if a.contains("jump") {
                    KeyCode::Space
                } else {
                    KeyCode::KeyK
                };
                self.mind.out.press.push(key);
                true
            }
            "SetBlocking" => {
                if first {
                    let mut time = f32::MAX;
                    let (mut attack, mut face) = (false, false);
                    for a in args {
                        let l = a.to_ascii_lowercase();
                        if let Some(v) = l.strip_prefix("time=") {
                            time = scp::atof(v);
                        } else if l == "attackatend" {
                            attack = true;
                        } else if l == "faceopp" {
                            face = true;
                        }
                    }
                    self.mind.block = Some((time, attack, face));
                    scratch.time = time;
                }
                let (_, attack, face) = self.mind.block.unwrap_or((0.0, false, false));
                if scratch.time <= 0.0 {
                    if attack {
                        self.mind.out.press.push(KeyCode::KeyJ);
                    }
                    self.mind.block = None;
                    return true;
                }
                scratch.time -= dt;
                self.mind.out.hold.push(KeyCode::KeyL);
                if face {
                    self.mind.out.face = self.opp.map(|o| o.position);
                }
                false
            }
            "EngageOpponent" => self.engage(args, first, dt, rng),
            "CloseStrafe" => self.close_strafe(args, first, dt, rng),
            "MoveSideways" => self.move_sideways(args, first, dt, scratch, rng),
            "Retreat" => self.retreat(args, first, dt, rng),
            "MoveAwayFromPlayer" => {
                // 0x54d000: keep-away ring (goal range, default the number word) around the player.
                if let Some(o) = self.opp {
                    let goal = args.iter().find_map(|a| {
                        let l = a.to_ascii_lowercase();
                        (l != "face" && l != "run" && l != "walk").then(|| scp::atof(a))
                    });
                    self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: o.position, r1: o.radius, r2: goal.unwrap_or(0.0), mode: 2 });
                    if args.iter().any(|a| a.eq_ignore_ascii_case("face")) {
                        self.mind.out.face = Some(o.position);
                    }
                }
                false
            }
            "SpecialMove" => self.special_move(args, first, dt),
            "SpecialCharge" => self.special_charge(args, first, dt),
            "IronHideShoot" => self.ironhide_shoot(args, first, dt),
            "SetSpecialPhase" => {
                // 0x413b90: strafe on for every category; the phase only for 16 / 22 / 23.
                self.mind.strafe = true;
                let v = args.iter().filter_map(|a| a.to_ascii_lowercase().find("val").map(|p| a[p + 4..].to_string())).last();
                let v = v.map_or(0.0, |t| self.value(&t, rng));
                if matches!(self.mind.category, 16 | 22 | 23) {
                    self.mind.phase = v as i32;
                }
                true
            }
            "EngageOpponentWithPickup" => self.engage_with_pickup(args, first, dt, rng),
            "DropCurrentPickup" => {
                // 0x413c70: press transform (drop) while holding; done when the pickup state ended.
                if self.me.holding {
                    self.mind.out.press.push(KeyCode::KeyT);
                    false
                } else {
                    self.me.phase != "pickup"
                }
            }
            "GoToOrigin" => self.go_to_origin(args, first, dt, rng),
            "GoToLocator" => self.go_to_locator(args, first, dt, rng),
            "SetLocator" => {
                if first {
                    self.set_locator(args, rng);
                }
                true
            }
            "GoToNearestNode" => self.go_to_nearest_node(first, dt),
            "FlyAway" => self.fly_away(args, first, rng),
            // 0x414820: without the Sumo ring or a #KeyLocation module (the lab has neither) -> done.
            "GoToKeyLocation" => true,
            "AttackPOI" => {
                // Reached only through HasActivePOI, which needs a mission POI module (none in the lab). Never done
                // natively (returns 0 always; LEVEL-3).
                self.mind.lab("AttackPOI: no mission POI module in the lab");
                false
            }
            // Never done natively (LEVEL-3) [Observed]; their movement is not ported in the lab (counted).
            "EngageTrackPos" | "EngageOpponentTC" | "EngageTCRandom" | "FollowPlayer" => {
                self.mind.lab(&format!("action {name}: never finishes natively; movement not ported"));
                false
            }
            // Splines (0x45b470 / 0x45bbc0 / 0x45c7d0): without a spline (none in the lab) FollowSpline and
            // FollowLandingSpline never finish; ApproachSpline finishes at once for an air vehicle.
            "FollowSpline" | "FollowLandingSpline" => {
                self.mind.lab(&format!("action {name}: no spline in the lab (never finishes)"));
                false
            }
            "ApproachSpline" => {
                self.mind.lab("ApproachSpline: no spline in the lab");
                self.me.flight.is_some() && !self.robot_form()
            }
            other => {
                self.mind.lab(&format!("action {other}: not ported (finishes at once)"));
                true
            }
        }
    }

    fn variable(&mut self, name: &str) -> Option<f32> {
        let m = &self.mind.memory;
        Some(match name.to_ascii_lowercase().as_str() {
            "aggression" | "aggresion" | "agression" | "agresion" => m.script_aggression(),
            "thrashed" | "thrashedmelee" => m.thrashed_melee,
            "thrashedphys" => m.thrashed_phys,
            "firerate" => self.me.fire_rate,
            "pickuprate" => self.me.pickup_bias,
            "gangsize" => self.mind.gang_size as f32,
            "health" | "energy" => self.me.victim.as_ref().map_or(0.0, |v| v.health),
            _ => return None,
        })
    }
}

impl Ctx<'_> {
    /// Arrival test T(g) (ai-navigation.md header): d^2 < (dt x Rec+0x50 + 0.5 + g)^2. Live batch 93
    /// (2026-12-19, ai-navigation.md Q1 / Q11) [Observed]: Rec+0x50 reads 0 on the player and a walking AI, and
    /// E+0x144 (= Rec+0x14) follows the actor every tick at its foot point (A+0x920 centre minus the centre
    /// offset), which is the port's `position`.
    fn arrived(&mut self, goal: Vec3, g: f32, xz: bool) -> bool {
        let d = goal - self.me.position;
        let d = if xz { d.with_y(0.0) } else { d };
        d.length() < 0.5 + g
    }

    /// GoToOrigin 0x4144f0 (ai-navigation.md 1.1).
    fn go_to_origin(&mut self, args: &[String], first: bool, dt: f32, rng: &mut Lcg) -> bool {
        if self.mind.nav_none {
            return true;
        }
        let Some((origin, heading)) = self.mind.origin else { return true };
        if first {
            let mut g = GoRun { turn: f32::from_bits(0x3400_0000), goal: 0.2, ..GoRun::default() };
            for a in args {
                let l = a.to_ascii_lowercase();
                if let Some(p) = l.find("turntime=") {
                    g.turn = self.value(&a[p + 9..], rng);
                } else if l == "xz_rangecheck" {
                    g.xz = true;
                } else if let Some(p) = l.find("goalrange=") {
                    g.goal = self.value(&a[p + 10..], rng);
                } else if l.contains("speed=") {
                    g.run = l.contains("run");
                }
            }
            self.mind.go = g;
            // R+0x84 located on the origin (budget 0xff from FLT_MAX), then R+0x70 = (float) the spawn heading word
            // A+0x5ec, which the per-tick locates keep using as their best distance (quirk, ai-navigation.md 1.1)
            // [LAB: the heading word is the lab heading in 1/65536 turns].
            let word = (heading / std::f32::consts::TAU * 65536.0).round() as i32;
            self.mind.out.blocks.extend([
                BlockOp::Empty(BlockSlot::Own),
                BlockOp::SetBest(f32::MAX),
                BlockOp::Locate { slot: BlockSlot::Own, point: origin, budget: 0xff, best: true },
                BlockOp::SetBest(word as f32),
            ]);
        }
        let mut g = self.mind.go;
        if !g.arrived {
            if self.mind.native.is_none() {
                self.mind.lab("nav: LAB open corridor (mode 1 final leg)");
            }
            self.mind.out.blocks.push(BlockOp::Locate { slot: BlockSlot::Own, point: origin, budget: 4, best: true });
            self.mind.out.block = Some(BlockRef::Slot(BlockSlot::Own));
            self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: origin, r1: 10.0, r2: 1.0, mode: 1 });
            self.mind.out.run = g.run;
            if self.arrived(origin, g.goal, g.xz) {
                // Face point origin + 50 along the spawn heading (the R+0x70 slot reuse quirk and the
                // face sign are OPEN, ai-navigation.md 6.4).
                g.arrived = true;
                g.face = origin + Quat::from_rotation_y(heading) * Vec3::Z * 50.0;
            }
            self.mind.go = g;
            return false;
        }
        self.mind.out.face = Some(g.face);
        if g.turn <= 0.0 {
            return true;
        }
        g.turn = (g.turn - dt).max(0.0);
        self.mind.go = g;
        false
    }

    /// SetLocator 0x459230 (ai-navigation.md 1.3): the personal locator; minrange / maxrange are
    /// evaluated and discarded.
    fn set_locator(&mut self, args: &[String], rng: &mut Lcg) {
        let pa = self.me.position;
        let mut point = pa;
        let mut s = 0.0;
        let mut opponent = false;
        for a in args {
            let l = a.to_ascii_lowercase();
            if l == "opponent" {
                opponent = true;
            } else if let Some(p) = l.find("strikesource=") {
                s = self.value(&a[p + 13..], rng);
            } else if let Some(p) = l.find("minrange=").or_else(|| l.find("maxrange=")) {
                let _ = self.value(&a[p + 9..], rng);
            }
        }
        // The locator's block A+0x710: the own block by default, the opponent's with `opponent`, and with a strike
        // source the own block located on the point (budget 0xff, no distance out).
        self.mind.out.blocks.push(BlockOp::FromSelf(BlockSlot::Locator));
        if opponent {
            if let Some(o) = self.opp {
                point = o.position;
                self.mind.out.blocks.push(BlockOp::FromOpponent(BlockSlot::Locator));
            }
        } else if s != 0.0 {
            // Strike source A+0x310: the last hit's source point [INFERRED: Victim.source].
            let src = if self.mind.last_struck.is_some() { self.me.victim.as_ref().map_or(pa, |v| v.source) } else { pa };
            point = pa + (src - pa).with_y(0.0).normalize_or_zero() * s;
            self.mind.out.blocks.push(BlockOp::Locate { slot: BlockSlot::Locator, point, budget: 0xff, best: false });
        }
        self.mind.locator = Some(point);
    }

    /// GoToLocator 0x54dbb0 (ai-navigation.md 1.4). Shipped .ai2 files hold no named locators, so a
    /// `name` / `teleport` lookup always fails (locator null -> done).
    fn go_to_locator(&mut self, args: &[String], first: bool, dt: f32, rng: &mut Lcg) -> bool {
        if self.mind.nav_none {
            return true;
        }
        if first {
            let mut g = GoRun { locator: self.mind.locator, goal: 1.0, ..GoRun::default() };
            let (mut min, mut max, mut wait) = (0.0, 0.0, None);
            for a in args {
                let l = a.to_ascii_lowercase();
                if l == "name" || l.contains("teleport") {
                    g.locator = None;
                } else if let Some(p) = l.find("waittime=") {
                    wait = Some(self.value(&a[p + 9..], rng));
                } else if let Some(p) = l.find("mintime=") {
                    min = self.value(&a[p + 8..], rng);
                } else if let Some(p) = l.find("maxtime=") {
                    max = self.value(&a[p + 8..], rng);
                } else if let Some(p) = l.find("goalrange=") {
                    g.goal = self.value(&a[p + 10..], rng);
                } else if l == "xz_rangecheck" {
                    g.xz = true;
                } else if l == "face_opponent" {
                    g.face_opponent = true;
                } else if l == "ignore_path" {
                    g.ignore_path = true;
                } else if l == "on_ground" {
                    // Rec+0x69 read 0 live (batch 93) and no shipped script passes on_ground: never reached.
                    self.mind.lab("GoToLocator on_ground (no shipped script uses it; Rec+0x69 = 0 live)");
                } else if l == "run" || l == "walk" {
                    g.run = l == "run";
                } else if l != "must_reach_destination" {
                    g.goal = self.value(a, rng);
                }
            }
            g.turn = wait.unwrap_or(if max > min { min + rng.next() * (max - min) } else { 0.01 });
            self.mind.go = g;
        }
        let mut g = self.mind.go;
        let Some(l) = g.locator else { return true };
        if self.mind.native.is_none() {
            self.mind.lab("nav: LAB open corridor (mode 1 final leg)");
        }
        self.mind.out.block = Some(BlockRef::Slot(BlockSlot::Locator));
        self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: l, r1: 0.0, r2: g.goal, mode: if g.ignore_path { 7 } else { 1 } });
        self.mind.out.run = g.run;
        if !self.arrived(l, g.goal, g.xz) {
            return false;
        }
        // Face point: locator + rot((0,0,1), yaw); the personal locator's yaw is 0.
        self.mind.out.face = Some(if g.face_opponent { self.opp.map_or(l + Vec3::Z, |o| o.position) } else { l + Vec3::Z });
        if g.turn <= 0.0 {
            return true;
        }
        g.turn = (g.turn - dt).max(0.0);
        self.mind.go = g;
        false
    }

    /// GoToNearestNode 0x45d230 (ai-navigation.md 1.6): alternating 5 s phases; phase 1 walks
    /// straight at the target, phase 0 walks to the nearer node of the nearest link (the lab has no
    /// nodes: stand). Never finishes.
    fn go_to_nearest_node(&mut self, first: bool, dt: f32) -> bool {
        if first {
            self.mind.go = GoRun { timer: 5.0, ..GoRun::default() };
        }
        let mut g = self.mind.go;
        g.timer -= dt;
        if g.timer <= 0.0 {
            g.phase = !g.phase;
            g.timer = 5.0;
        }
        let stand = tf_core::ai::MoveRequest { goal: self.me.position, r1: 0.0, r2: 0.0, mode: 0 };
        self.mind.out.request = Some(match (g.phase, self.opp) {
            // r1 is the target pointer reinterpreted as a float (about 0).
            (true, Some(o)) => tf_core::ai::MoveRequest { goal: o.position, r1: 0.0, r2: 1.0, mode: 7 },
            (true, None) => stand,
            (false, _) => {
                if !self.mind.nav_none {
                    self.mind.lab("GoToNearestNode: no nav nodes in the lab (stand)");
                }
                stand
            }
        });
        self.mind.go = g;
        false
    }

    /// FlyAway 0x45c3c0 (ai-dronemig.md 6): an upward random goal D out whose ray is clear (16 tries,
    /// all blocked -> done); done within goalrange horizontally; in vehicle form the jet's scripted goal
    /// (not ported), in robot form it waits.
    fn fly_away(&mut self, args: &[String], first: bool, rng: &mut Lcg) -> bool {
        let p = self.me.position;
        if first {
            let mut g = GoRun { speed: 50.0, ..GoRun::default() };
            let mut distance = 30.0;
            for a in args {
                let l = a.to_ascii_lowercase();
                if let Some(i) = l.find("speed=") {
                    g.speed = self.value(&a[i + 6..], rng);
                } else if let Some(i) = l.find("goalrange=") {
                    let v = self.value(&a[i + 10..], rng);
                    g.goal = v * v;
                } else if let Some(i) = l.find("distance=") {
                    distance = self.value(&a[i + 9..], rng);
                }
            }
            g.locator = None;
            for _ in 0..16 {
                let (u1, u2) = (rng.next(), rng.next());
                let dir = Vec3::new(2.0 * u1 - 1.0, 1.0, 2.0 * u2 - 1.0).normalize();
                if !super::actors::course_ray(p, dir, distance) {
                    g.locator = Some(p + dir * distance);
                    break;
                }
            }
            if g.locator.is_none() {
                return true;
            }
            if g.speed < 1.0 {
                g.speed = 0.0;
            }
            self.mind.go = g;
        }
        let g = self.mind.go;
        let Some(goal) = g.locator else { return true };
        if (p - goal).with_y(0.0).length_squared() <= g.goal {
            return true;
        }
        if !self.robot_form() {
            // Vehicle form: the scripted goal 0x43f350 (mode 0xe on a ground vehicle).
            self.mind.out.car = Some(Some(super::actor::CarAi::Drive { goal, speed_mph: g.speed, arrival: None, k: 100.0 }));
        }
        false
    }

    /// HoverAttack 0x45ab70 (ai-vehicles.md 3.3): hold a stand-off point DesiredRange (40: `range=` is
    /// matched first and swallows `desiredrange=`) from the player at `height` above the ground under
    /// the AI (lab floor y 0), flying the scripted goal at 50 mph with the player as the arrival point,
    /// and fire every `firerate` s while the vehicle faces the player within cos 0.85 (attack type > 0 ->
    /// fire 2, else fire 1). Never done, robot form included (LEVEL-3).
    fn hover_attack(&mut self, args: &[String], dt: f32, scratch: &mut Scratch, rng: &mut Lcg) -> bool {
        // Never done (LEVEL-3) [Observed]: 0 in robot form and without an opponent as well.
        if self.robot_form() || (self.me.car.is_none() && self.me.flight.is_none()) {
            return false;
        }
        let Some(o) = self.opp else { return false };
        let (mut range, desired, mut height, mut rate, mut kind) = (40.0f32, 40.0f32, 30.0f32, 1.0f32, false);
        for a in args {
            let l = a.to_ascii_lowercase();
            if l.contains("speed=") {
                // Parsed and never used (a fixed 50 mph is passed).
            } else if let Some(i) = l.find("range=") {
                range = self.value(&a[i + 6..], rng);
            } else if let Some(i) = l.find("height=") {
                height = self.value(&a[i + 7..], rng);
            } else if let Some(i) = l.find("firerate=") {
                rate = self.value(&a[i + 9..], rng);
            } else if let Some(i) = l.find("attacktype=") {
                kind = self.value(&a[i + 11..], rng) > 0.0;
            }
        }
        let _ = range;
        let me = self.me.position;
        let n = (o.position - me).with_y(0.0).normalize_or_zero();
        // Ground y (0x45af1f..0x45afb6) [Observed]: a 30000 m ray (mask 0xa) straight down from the AI; a miss (or
        // module flag A+0x7bc & 0x40, no lab module) uses the player's y. LAB: the ray sees the lab course mesh only.
        let ground = match super::actors::course_ray_distance(me, Vec3::NEG_Y, 30000.0) {
            Some(t) => me.y - t,
            None => {
                self.mind.lab("HoverAttack ground ray: miss on the lab course (player y)");
                o.position.y
            }
        };
        let goal = Vec3::new(o.position.x - n.x * desired, ground + height, o.position.z - n.z * desired);
        self.mind.out.car = Some(Some(super::actor::CarAi::Drive { goal, speed_mph: 50.0, arrival: Some(o.position), k: 0.0 }));
        // Fire: vehicle forward (flattened) . n > 0.85; the distance band test always passes.
        let forward = self.me.car_rotation.map_or(Quat::from_rotation_y(self.me.heading) * Vec3::Z, |q| q * Vec3::Z).with_y(0.0).normalize_or_zero();
        if forward.dot(n) > 0.85 {
            scratch.dwords[0] -= dt;
            if scratch.dwords[0] <= 0.0 {
                self.mind.out.press.push(if kind { KeyCode::KeyI } else { KeyCode::KeyU });
                scratch.dwords[0] = rate;
                self.mind.hover_shots += 1;
            }
        }
        false
    }

    /// HoverAvoid 0x45b140 (ai-vehicles.md "Air AI details") [Observed]: from a random start yaw, one candidate per
    /// tick 0x71c units further round the player at `range` (40) and the player's y + `height` (30) until the nav
    /// query accepts one (inside a link corridor; never re-tested); then the vehicle form flies the scripted goal to
    /// it at 50 mph with the arrival point one unit beyond it, and the action is done within 10 m. Robot form issues
    /// no move. No network (TF_NAV=none) never accepts, so it never moves (native). 0x6122f0(r, yaw) = r (sin, 0, cos)
    /// (yaw) in the native frame: its table 0x2c2b220 is the sine table (read live, max error 4e-7 over all 32768
    /// entries; AI-10) [Observed], so the lab (z-mirrored) offset is r (sin, 0, -cos).
    fn hover_avoid(&mut self, args: &[String], first: bool, scratch: &mut Scratch, rng: &mut Lcg) -> bool {
        let Some(o) = self.opp else { return false };
        let (mut range, mut height) = (40.0f32, 30.0f32);
        for a in args {
            let l = a.to_ascii_lowercase();
            if let Some(i) = l.find("range=") {
                range = self.value(&a[i + 6..], rng);
            } else if let Some(i) = l.find("height=") {
                height = self.value(&a[i + 7..], rng);
            }
        }
        if first {
            scratch.word6a = (rng.next() * 65536.0) as u32 as u16;
            scratch.wordb2 &= !1;
        }
        if scratch.wordb2 & 1 == 0 {
            scratch.word6a = scratch.word6a.wrapping_add(0x71c);
            let yaw = f32::from(scratch.word6a) * (std::f32::consts::TAU / 65536.0);
            let cand = Vec3::new(o.position.x + yaw.sin() * range, o.position.y + height, o.position.z - yaw.cos() * range);
            scratch.dwords[0..3].copy_from_slice(&cand.to_array());
            let accepted = if self.mind.nav_none {
                false
            } else if let Some(net) = self.mind.network.clone() {
                let mut block = tf_core::nav::Block::default();
                tf_core::nav::locate(&net, cand, &mut block, 0xff);
                block.link.is_some_and(|l| tf_core::nav::contains(&net, l, cand, 0.0))
            } else {
                self.mind.lab("HoverAvoid nav query: LAB open corridor accepts");
                true
            };
            if accepted {
                scratch.wordb2 |= 1;
            }
            self.mind.hover_avoid_candidates += 1;
            return false;
        }
        let cand = Vec3::new(scratch.dwords[0], scratch.dwords[1], scratch.dwords[2]);
        let me = self.me.position;
        if !self.robot_form() && (self.me.car.is_some() || self.me.flight.is_some()) {
            let arrival = cand + (cand - me).normalize_or_zero();
            self.mind.out.car = Some(Some(super::actor::CarAi::Drive { goal: cand, speed_mph: 50.0, arrival: Some(arrival), k: 0.0 }));
        }
        (me - cand).length_squared() < 100.0
    }

    /// EngageOpponentWithPickup 0x458e00 (ai-pickup.md 3).
    fn engage_with_pickup(&mut self, args: &[String], first: bool, dt: f32, rng: &mut Lcg) -> bool {
        let Some(o) = self.opp.filter(|_| self.mind.known) else { return false };
        if first {
            let mut r = PickupRun::default();
            for a in args {
                let l = a.to_ascii_lowercase();
                if let Some(p) = l.find("acquirerange=") {
                    r.acquire = self.value(&a[p + 13..], rng);
                } else if let Some(p) = l.find("throwrange=") {
                    r.throw = self.value(&a[p + 11..], rng);
                } else if l == "dontpickup" {
                    r.dont = true;
                }
            }
            self.mind.pickup = r;
        }
        self.mind.last_pickup_action = Some(self.mind.time);
        let mut r = self.mind.pickup;
        let pa = self.me.position;
        if self.me.prop_link.is_some() || r.grab_pressed || r.dont || self.me.holding {
            // Carry branch.
            r.carry_face += dt;
            self.mind.out.face = Some(if r.carry_face < 1.0 { r.target.map_or(Vec3::ZERO, |t| t.0) } else { o.position });
            if self.me.holding {
                self.mind.out.block = Some(BlockRef::Opponent);
                self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: o.position, r1: 1.0, r2: 1.0, mode: 1 });
                if r.throw != 0.0 && (o.position - pa).length_squared() < r.throw * r.throw {
                    r.thrown = true;
                    self.mind.out.press.push(KeyCode::KeyJ);
                }
            }
        } else {
            // Acquire branch: latch this frame's candidate; stand without one.
            if r.target.is_none() {
                r.target = self.mind.candidate.map(|(_, p, radius)| (p, radius));
            }
            match r.target {
                None => {}
                Some((t, radius)) => {
                    self.mind.out.face = Some(t);
                    let reach = self.radius() + radius + r.acquire;
                    let mut pressed = false;
                    if (t - pa).length_squared() < reach * reach {
                        let f = (Quat::from_rotation_y(self.me.heading) * Vec3::Z).with_y(0.0).normalize_or_zero();
                        let u = (t - pa).with_y(0.0).normalize_or_zero();
                        if f.dot(u) > 0.9 {
                            self.mind.out.press.push(KeyCode::KeyE);
                            r.grab_pressed = true;
                            pressed = true;
                        }
                    }
                    if !pressed && r.acquire != 0.0 {
                        self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: t, r1: 1.0, r2: 1.0, mode: 7 });
                    }
                }
            }
        }
        let done = if r.grab_pressed {
            r.post_grab += dt;
            r.post_grab > 1.0
        } else {
            r.thrown && !self.me.holding && self.me.phase != "pickup"
        };
        self.mind.pickup = r;
        done
    }

    /// Boss path 0x4059d0 (ai-vehicles.md 6.4): the window bosses read the damage-window bit A+0x7c0 bit 0
    /// (mind.phase = the boss filter's window open flag, set by actors.rs before the script runs); with no current
    /// target only the ArmouredCar categories 28 / 29 return 1.
    fn boss_gate(&self) -> bool {
        // A host's rule: always in the opening, where they fight without their guarding specials.
        if self.me.victim.as_ref().is_some_and(|v| v.plain) {
            return false;
        }
        let opponent = self.mind.known && self.opp.is_some_and(|o| o.alive);
        match self.mind.category {
            3 | 4 | 11 | 30 | 31 => opponent && self.mind.phase & 1 == 0,
            7 => opponent && self.mind.phase != 2,
            8 => opponent && match self.me.special.as_ref().map(|s| s.name()) {
                Some("flail") => self.mind.phase == 1,
                Some("charge") => self.mind.phase == 0,
                Some("megatron_flame") => self.mind.phase == 2,
                _ => self.mind.phase != 3,
            },
            28 | 29 => !opponent || self.mind.phase & 1 == 0,
            _ => false,
        }
    }

    /// CanOperateSpecialMove 0x456ce0 (ai-specials.md 1).
    fn can_operate_special(&mut self) -> f32 {
        if !self.robot_form() {
            return 0.0;
        }
        let elapsed = self.mind.time - self.mind.last_special.unwrap_or(f32::MIN / 2.0);
        match self.mind.category {
            18 | 19 | 26 | 27 => {
                // Pickup path: > 10 s since the last special, a candidate this frame, no ring slot,
                // 20 < distance < 45; success stamps the cooldown.
                let d = self.distance(false);
                if elapsed > 10.0 && self.mind.candidate.is_some() && !self.mind.can_approach && d < 45.0 && d > 20.0 {
                    self.mind.last_special = Some(self.mind.time);
                    1.0
                } else {
                    0.0
                }
            }
            22 | 23 => {
                let d = self.distance(false);
                match self.mind.phase {
                    1 => if d < 45.0 { 1.0 } else { 0.0 },
                    2..=4 => 1.0,
                    _ => 0.0,
                }
            }
            _ => if self.boss_gate() { 1.0 } else { 0.0 },
        }
    }

    /// The special kind a native special bit selects (the dispatcher rows #7/#8).
    fn special_kind(&self, bit: u32) -> Option<&'static str> {
        let kinds = &self.me.special_kinds;
        let has = |k: &str| kinds.iter().any(|x| *x == k);
        match bit {
            0x100000 if has("charge") => Some("charge"),
            0x200000 if has("flail") => Some("flail"),
            0x800000 if has("megatron_flame") => Some("megatron_flame"),
            0x400000 if has("sonic") => Some("sonic"),
            0x80000 if has("mad_man") => Some("mad_man"),
            0x40000 => ["flame", "electrocute"].into_iter().find(|k| has(k)),
            _ => None,
        }
    }

    /// SpecialMove 0x413cc0 (ai-specials.md 3).
    fn special_move(&mut self, args: &[String], first: bool, dt: f32) -> bool {
        if first {
            let mut hold = 0.0;
            let mut face = false;
            let mut flags = 0;
            for a in args {
                let l = a.to_ascii_lowercase();
                if let Some(p) = l.find("holddowntime") {
                    let v = &a[p + "holddowntime=".len().min(a.len() - p)..];
                    hold = if v.eq_ignore_ascii_case("max") { f32::MAX } else { scp::atof(v) };
                } else if l == "faceopp" {
                    face = true;
                } else if l == "holdcharge" {
                    flags |= 1;
                } else if l == "holdflail" {
                    flags |= 2;
                } else if l == "holdmegatronflame" {
                    flags |= 4;
                } else if l == "holdboom" {
                    flags |= 8;
                }
            }
            let bit = if flags & 1 != 0 { 0x100000 } else if flags & 2 != 0 { 0x200000 } else if flags & 4 != 0 { 0x800000 } else if flags & 8 != 0 { 0x400000 } else { 0x40000 };
            self.mind.last_special = Some(self.mind.time);
            self.mind.special_move = Some((bit, hold, hold, face));
            self.mind.out.special = bit;
            return false;
        }
        let Some((bit, hold, mut left, face)) = self.mind.special_move else { return true };
        if face {
            self.mind.out.face = self.opp.map(|o| o.position);
        }
        if left > 0.0 {
            left -= dt;
            self.mind.out.special = bit;
        }
        self.mind.special_move = Some((bit, hold, left, face));
        if hold == f32::MAX {
            self.mind.out.special = bit;
            return false;
        }
        // Done once the actor is not in the flame / electrocute state (status A+0x630 & 0x8000).
        let busy = self.me.special.as_ref().is_some_and(|s| matches!(s.name(), "flame" | "electrocute"));
        if !busy {
            self.mind.special_move = None;
            return true;
        }
        false
    }

    /// SpecialCharge 0x45a1e0 (ai-specials.md 4.1): lock, path run, 100-unit overshoot, delay; never done.
    fn special_charge(&mut self, args: &[String], first: bool, dt: f32) -> bool {
        if !matches!(self.mind.category, 7 | 8 | 28 | 29) {
            return true;
        }
        if first {
            let mut c = ChargeRun::default();
            for a in args {
                let l = a.to_ascii_lowercase();
                if let Some(v) = l.strip_prefix("delay=") {
                    c.delay = scp::atof(v);
                } else if let Some(v) = l.strip_prefix("range=") {
                    c.range = scp::atof(v).trunc();
                } else if let Some(v) = l.strip_prefix("overshoot=") {
                    c.overshoot = scp::atof(v).trunc();
                }
            }
            self.mind.charge = Some(c);
        }
        let Some(mut c) = self.mind.charge else { return true };
        // W &= ~1, press 0x100000; a restart request (W & 2, the ArmouredCar window close 0x438150)
        // unlocks and cancels the delay.
        self.mind.charge_delay = false;
        self.mind.out.special = 0x100000;
        if self.me.victim.as_ref().is_some_and(|v| v.boss.aux & 2 != 0) {
            self.mind.charge_restart = true;
            c.locked = None;
            c.wait = 0.0;
        }
        if c.wait > 0.0 {
            // Delay: the vulnerable window (W |= 1).
            c.wait -= dt;
            self.mind.charge_delay = true;
            self.mind.charge = Some(c);
            return false;
        }
        if c.locked.is_none() {
            if let Some(o) = self.opp {
                c.locked = Some(o.position);
                c.run_time = 0.0;
                // R+0x84 = B's block, kept for the whole run.
                self.mind.out.blocks.push(BlockOp::FromOpponent(BlockSlot::Own));
            }
        }
        let pa = self.me.position;
        if c.overshoot_left > 0.0 {
            c.overshoot_left -= dt;
            if c.overshoot_left <= 0.0 || self.me.stuck_time >= c.overshoot * 0.1 {
                // End run 0x45a4b0: delay and unlock only. The overshoot timer is left as it is, so a
                // stuck cut carries its remainder into the next cycle (mode 7 straight at the relocked
                // opponent after the delay).
                c.wait = c.delay;
                c.locked = None;
            } else if let Some(t) = c.locked {
                self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: t, r1: 1.0, r2: 1.0, mode: 7 });
            }
            self.mind.charge = Some(c);
            return false;
        }
        let Some(t) = c.locked else {
            self.mind.charge = Some(c);
            return false;
        };
        c.run_time += dt;
        self.mind.out.block = Some(BlockRef::Slot(BlockSlot::Own));
        self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: t, r1: 1.0, r2: 1.0, mode: 1 });
        if (t - pa).with_y(0.0).length() < c.range || self.me.stuck_time > 1.0 || c.run_time > 5.0 {
            c.overshoot_left = c.overshoot;
            let forward = Quat::from_rotation_y(self.me.heading) * Vec3::Z;
            c.locked = Some(pa + forward * 100.0);
        }
        self.mind.charge = Some(c);
        false
    }

    /// IronHideShoot 0x45cec0 (ai-specials.md 4.2). The reload re-arms at 1 - X, X = [0x770710] = 1 / F, the slow-frame
    /// factor F (1..6; 1 above ~21-24 fps, special-states.md "Special details" 3), so 0: Ironhide fires every tick in
    /// range, pausing only ~1 s after the target's heavy recoil. Pinned at X = 1 (frame rate never changes it).
    fn ironhide_shoot(&mut self, args: &[String], first: bool, dt: f32) -> bool {
        if self.mind.category != 7 || self.mind.phase != 0 {
            return true;
        }
        let _ = (args, first);
        let range = args.iter().find_map(|a| a.to_ascii_lowercase().find("range").map(|p| scp::atof(&a[p + 6..]))).unwrap_or(80.0);
        let Some(o) = self.opp else { return false };
        self.mind.out.face = Some(o.position);
        if o.heavy_recoil {
            self.mind.madman_timer = 1.0 - dt;
        } else if self.mind.madman_timer > 0.0 {
            self.mind.madman_timer -= dt;
        } else {
            self.mind.madman_timer = 0.0;
        }
        let d2 = (self.me.position - o.position).length_squared();
        let mut fire = false;
        if self.mind.madman_timer < 0.1 && d2 < range * range {
            self.mind.out.hold.push(KeyCode::KeyI);
            fire = true;
        }
        if fire {
            self.mind.out.special = 0x80000;
        }
        false
    }

    /// Own radius 0x437bc0 (RADIUS x SCALE).
    fn radius(&self) -> f32 {
        self.me.body_radius
    }

    /// Jink point 0x547470 (tf_core::nav::jink_point) on the current link; without a network or a
    /// current link the actor's own position (native no-nav result).
    fn jink_point(&mut self, p: Vec3, dir: Vec3, dist: f32, lat: f32) -> Vec3 {
        match (self.mind.network.clone(), self.mind.nav_link) {
            (Some(net), Some(link)) => {
                self.mind.lab("jink 0x547470: level network");
                tf_core::nav::jink_point(&net, link, p, dir, dist, lat, 1)
            }
            _ => {
                self.mind.lab("jink 0x547470: no nav network (own position, native no-nav result)");
                self.me.position
            }
        }
    }

    /// EngageOpponent 0x4575e0 (ai-movement.md 3).
    fn engage(&mut self, args: &[String], first: bool, dt: f32, rng: &mut Lcg) -> bool {
        // Hold words: input 0x200000 / 0x400000 every tick (before the no-opponent return).
        let hold_flail = args.iter().any(|a| a.eq_ignore_ascii_case("holdspecialflail"));
        let hold_boom = args.iter().any(|a| a.eq_ignore_ascii_case("holdspecialboom"));
        if hold_flail && self.special_kind(0x200000).is_some() {
            self.mind.out.special = 0x200000;
        } else if hold_boom && self.special_kind(0x400000).is_some() {
            self.mind.out.special = 0x400000;
        }
        if first {
            let u0 = rng.next();
            let e = {
                let mut values: Vec<(String, f32)> = Vec::new();
                for a in args {
                    if let Some((_, v)) = a.split_once('=') {
                        let x = self.value(v, rng);
                        values.push((v.to_string(), x));
                    }
                }
                tf_core::ai::Engage::parse(args, |t| values.iter().find(|(s, _)| s == t).map_or(0.0, |(_, x)| *x))
            };
            let (min, max) = (e.interval_min.unwrap_or(e.interval), e.interval_max.unwrap_or(e.interval));
            let (delay, later) = match e.chain_delay {
                Some(c) => (if e.instant { 0.0 } else { u0 * c }, c),
                None => {
                    let later = min + rng.next() * (max - min);
                    (if e.instant { 0.0 } else { u0 * min }, later)
                }
            };
            self.mind.jink_timer = 0.0;
            self.mind.jink_point = None;
            self.mind.engage = EngageRun { engage: Some(e), delay, later, timer: 0.0, shots_left: e.numshots.filter(|n| *n > 0), chain_done: false, plan: None };
        }
        let Some(o) = self.opp else { return false };
        let Some(e) = self.mind.engage.engage else { return true };
        let (pa, pb) = (self.me.position, o.position);
        let radii = o.radius + self.radius();
        let los = self.mind.los;
        // Point P: jink (with jinktime) or the ring slot point.
        let p = if let Some(jt) = e.jink_time.filter(|t| *t != 0.0) {
            self.mind.jink_timer -= dt;
            if self.mind.jink_timer <= 0.0 {
                // dir = normalize(Pa - Pb); dist = 39 + 3U; lat = 0.1 + 0.7U (draw order: dist first),
                // negative when the alternating bit is now set.
                let dist = 39.0 + 3.0 * rng.next();
                let lat = 0.1 + 0.7 * rng.next();
                self.mind.jink_side = !self.mind.jink_side;
                let dir = (pa - pb).normalize_or_zero();
                let point = self.jink_point(pb, dir, dist, if self.mind.jink_side { -lat } else { lat });
                self.mind.jink_point = Some(point);
                self.mind.jink_timer = (0.8 + 0.2 * rng.next()) * jt;
            }
            self.mind.jink_point.unwrap_or(pa)
        } else {
            let slot = *self.mind.slot.get_or_insert_with(|| tf_core::ai::yaw_units(pa - pb));
            tf_core::ai::ring_point(pa, pb, slot)
        };
        let mut request = true;
        let ring = if e.goal_range != 0.0 && (los || e.goal_range >= 10000.0) {
            if e.goal_range >= 10000.0 {
                request = false;
            }
            radii + e.goal_range
        } else {
            radii
        };
        if request {
            let r1 = self.radius();
            if self.mind.los_time < 1.0 {
                self.mind.out.block = Some(BlockRef::Opponent);
                self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: pb, r1, r2: ring, mode: 1 });
            } else {
                let d2 = (pa - p).length_squared();
                if e.retreat && d2 < ring * ring {
                    self.mind.out.block = Some(BlockRef::Opponent);
                    self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: pb, r1, r2: ring, mode: 2 });
                } else if d2 > ring * ring {
                    // R+0x84 = B's block, located on P with budget 2 and no distance out.
                    self.mind.out.blocks.extend([
                        BlockOp::FromOpponent(BlockSlot::Own),
                        BlockOp::Locate { slot: BlockSlot::Own, point: p, budget: 2, best: false },
                    ]);
                    self.mind.out.block = Some(BlockRef::Slot(BlockSlot::Own));
                    self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: p, r1, r2: ring, mode: 1 });
                }
            }
            self.mind.out.run = !e.walk;
        }
        self.mind.out.face = Some(pb);
        if self.mind.strafe {
            self.mind.out.hold.push(KeyCode::KeyO);
        }
        // Fire / attack timer (LOS, in range): x0.25 unless the actor was drawn (`A+0x62e & 1`, set by
        // the creature draw 0x46e2bf; fight-live.md).
        let in_range = (pa - pb).length_squared() < (radii + e.fire_range) * (radii + e.fire_range);
        if los && in_range {
            self.mind.engage.timer += if self.me.on_screen { dt } else { dt * 0.25 };
        }
        if self.mind.engage.plan.is_some() {
            // Planner runs every tick while its plan is in progress (`R+0x78` = 0).
            if self.run_plan(rng) {
                self.mind.engage.delay = self.mind.engage.later;
                self.mind.engage.chain_done = true;
                self.mind.engage.timer = f32::from_bits(0x3400_0000);
            }
            return false;
        }
        if los && in_range && self.mind.engage.timer >= self.mind.engage.delay {
            self.mind.engage.timer = f32::from_bits(0x3400_0000);
            self.mind.engage.delay = self.mind.engage.later;
            let mut counted = false;
            if self.mind.strafe {
                self.mind.out.hold.push(KeyCode::KeyU);
                counted = true;
            } else if e.chain_delay.is_none() {
                self.mind.out.press.push(KeyCode::KeyJ);
                counted = true;
            } else {
                self.mind.engage.delay = 0.0;
                if self.mind.engage.chain_done {
                    self.mind.engage.chain_done = false;
                    counted = true;
                } else {
                    let height = (pb.y - pa.y).abs();
                    let plan = tf_core::ai::plan_melee(self.mind.memory.script_aggression(), self.ability("Kick"), height, rng);
                    // Plan census for the trace (melee_plan_kick / melee_plan_1..3).
                    let key = if plan.kick { "melee_plan_kick".to_string() } else { format!("melee_plan_{}", plan.hits) };
                    *self.mind.actions.entry(key).or_default() += 1;
                    self.mind.engage.plan = Some((plan, 0, 0));
                    if self.run_plan(rng) {
                        self.mind.engage.delay = self.mind.engage.later;
                        self.mind.engage.chain_done = true;
                    }
                }
            }
            if counted {
                if let Some(n) = self.mind.engage.shots_left.as_mut() {
                    *n -= 1;
                    if *n == 0 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Melee planner execution 0x456f80 (REA decompile, fight-live.md) on the status bits the melee
    /// handler set on the last tick (`Control::status_634`): true when the plan is finished.
    /// Progress (plan word bits 2-3): attack (input 0x02, pressed every tick) until punch 1 is current
    /// (bit 4); then, for a longer plan, until punch 2 is (bit 8), and then punch 3 (bit 0x10); the
    /// attack ending early abandons the rest. Kick: input 0x2000 until attacking. Done once the progress
    /// reached the plan and the attack is over.
    fn run_plan(&mut self, _rng: &mut Lcg) -> bool {
        let s = self.me.status_634;
        let attacking = s & 1 != 0;
        let Some((plan, progress, _)) = self.mind.engage.plan.as_mut() else { return true };
        if plan.kick || plan.jump_attack {
            if !attacking {
                // Kick 0x2000. The jump attack ORs 0x1000 | 0x4000, which nothing in the PC build reads [Observed,
                // AI-1: all 166 accesses of A+0x684 scanned], so it presses nothing and the plan stays busy until a
                // melee state starts for another reason.
                if plan.kick {
                    self.mind.out.press.push(KeyCode::KeyK);
                } else {
                    *self.mind.actions.entry("melee_plan_jump_attack_stall".into()).or_default() += 1;
                }
            } else {
                *progress = plan.hits;
            }
        } else {
            if *progress == 0 && plan.hits != 0 {
                if !attacking {
                    self.mind.out.press.push(KeyCode::KeyJ);
                } else if s & 4 != 0 {
                    *progress = 1;
                }
            }
            if *progress == 1 && plan.hits > 1 {
                if !attacking {
                    *progress = 3;
                } else if s & 8 == 0 {
                    self.mind.out.press.push(KeyCode::KeyJ);
                } else {
                    *progress = 2;
                }
            }
            if *progress == 2 && plan.hits > 2 {
                if !attacking || s & 0x10 != 0 {
                    *progress = 3;
                } else {
                    self.mind.out.press.push(KeyCode::KeyJ);
                }
            }
        }
        let done = plan.hits <= *progress && !attacking;
        if done {
            self.mind.engage.plan = None;
        }
        done
    }

    /// Retreat 0x4580e0 (ai-movement.md 4): never finishes on its own.
    fn retreat(&mut self, args: &[String], first: bool, dt: f32, rng: &mut Lcg) -> bool {
        if first {
            let mut r = RetreatRun::default();
            for a in args {
                let l = a.to_ascii_lowercase();
                let v = |p: &str| a.get(p.len()..).unwrap_or("").to_string();
                if l.starts_with("jinktime=") {
                    r.jink = self.value(&v("jinktime="), rng);
                } else if l.starts_with("goalrange=") {
                    r.goal = self.value(&v("goalrange="), rng);
                } else if l.starts_with("retreatrange=") {
                    r.range = self.value(&v("retreatrange="), rng);
                } else if l.starts_with("spread=") {
                    r.spread = self.value(&v("spread="), rng);
                } else if l.starts_with("fireintervalmin=") {
                    r.min = self.value(&v("fireintervalmin="), rng);
                } else if l.starts_with("fireintervalmax=") {
                    r.max = self.value(&v("fireintervalmax="), rng);
                } else if l.starts_with("fireinterval=") {
                    let x = self.value(&v("fireinterval="), rng);
                    r.min = x;
                    r.max = x;
                }
            }
            self.mind.jink_timer = 0.0;
            self.mind.jink_point = None;
            if r.min != 0.0 && r.max != 0.0 {
                r.timer = r.min + rng.next() * (r.max - r.min);
            }
            self.mind.retreat = Some(r);
            // R+0x84 = the own block A+0xd20.
            self.mind.out.blocks.push(BlockOp::FromSelf(BlockSlot::Own));
        }
        let Some(o) = self.opp else { return false };
        let Some(mut r) = self.mind.retreat else { return false };
        let (pa, pb) = (self.me.position, o.position);
        self.mind.jink_timer -= dt;
        if self.mind.jink_timer <= 0.0 {
            // dist = retreatrange + 0 U, lat = 0 U (two draws), on the corridor centre line.
            let _ = 0.0 * rng.next();
            let _ = 0.0 * rng.next();
            let dir = (pa - pb).normalize_or_zero();
            let point = self.jink_point(pb, dir, r.range, 0.0);
            self.mind.jink_point = Some(point);
            self.mind.jink_timer = (0.8 + 0.2 * rng.next()) * r.jink;
        }
        let g = if r.goal != 0.0 { r.goal } else { 0.0 };
        let r1 = self.radius();
        if g < 10000.0 {
            let jp = self.mind.jink_point.unwrap_or(pa);
            if self.mind.los_time < 1.0 {
                self.mind.out.block = Some(BlockRef::Opponent);
                self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: pb, r1, r2: g, mode: 1 });
            } else if (pa - jp).length_squared() > g * g {
                // R+0x84 located on the retreat point, budget 15 (R+0x88 is 0), no distance out.
                self.mind.out.blocks.push(BlockOp::Locate { slot: BlockSlot::Own, point: jp, budget: 15, best: false });
                self.mind.out.block = Some(BlockRef::Slot(BlockSlot::Own));
                self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: jp, r1, r2: g, mode: 1 });
            }
            self.mind.out.run = true;
        }
        self.mind.out.face = Some(pb);
        r.timer -= dt;
        if r.timer <= 0.0 {
            r.timer = r.min + rng.next() * (r.max - r.min);
            if self.mind.strafe {
                self.mind.out.hold.push(KeyCode::KeyU);
            }
        }
        self.mind.retreat = Some(r);
        let _ = r.range;
        let _ = r.spread;
        false
    }

    /// CloseStrafe 0x459590 (ai-movement.md 5).
    fn close_strafe(&mut self, args: &[String], first: bool, dt: f32, rng: &mut Lcg) -> bool {
        let Some(o) = self.opp else { return true };
        let (pa, pb) = (self.me.position, o.position);
        if first {
            let mut c = CloseRun { sweep: 180.0, time: -1.0, range: 5.0, clockwise: true, start: pa, ..CloseRun::default() };
            c.clockwise = rng.next() > 0.5;
            let (mut min, mut max) = (None, None);
            for a in args {
                let l = a.to_ascii_lowercase();
                match l.as_str() {
                    "anticlockwise" => c.clockwise = false,
                    "jump" => c.jump = true,
                    "rollaway" => c.rollaway = true,
                    "roll" => c.roll = true,
                    "slam" => c.slam = true,
                    "shoot" => c.shoot = true,
                    _ => {
                        let after = |w: &str| a.get(w.len() + 1..).map(scp::atof);
                        if l.starts_with("minangle") {
                            min = after("MinAngle");
                        } else if l.starts_with("maxangle") {
                            max = after("MaxAngle");
                        } else if l.starts_with("time") {
                            c.time = after("time").unwrap_or(-1.0);
                        } else if l.starts_with("range") {
                            c.range = after("Range").unwrap_or(5.0);
                        }
                    }
                }
            }
            if let (Some(a), Some(b)) = (min, max) {
                c.sweep = a + rng.next() * (b - a);
            }
            self.mind.strafe = true;
            self.mind.close = Some(c);
        }
        let Some(mut c) = self.mind.close else { return true };
        let p = tf_core::ai::close_strafe_point(pa, pb, c.range, c.clockwise, dt);
        self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: p, r1: 10.0, r2: 1.0, mode: 7 });
        self.mind.out.hold.push(KeyCode::KeyO);
        // Swept angle around the opponent since the start.
        let yaw = |v: Vec3| f32::from(tf_core::ai::yaw_units(v)) * (360.0 / 65536.0);
        let mut delta = (yaw(c.start - pb) - yaw(pa - pb) + 540.0) % 360.0 - 180.0;
        if c.clockwise {
            if delta >= 0.0 {
                delta = 360.0 - delta;
            }
        } else if delta <= 0.0 {
            delta += 360.0;
        }
        let mut swept = delta.abs() % 360.0;
        if swept > 270.0 && swept < 360.0 {
            c.latched = true;
        }
        if c.latched && swept < 90.0 {
            swept += 360.0;
        }
        let dist = (pa - pb).length();
        let mut done = swept >= c.sweep || (c.time != -1.0 && c.elapsed >= c.time);
        if c.jump && (dist - c.range).abs() < 0.2 {
            self.mind.out.press.push(KeyCode::Space);
        } else if c.roll && (dist - c.range).abs() < 0.2 && swept < c.sweep {
            self.mind.out.bits |= 0x100;
        } else if c.slam && dist < 7.5 && !self.me.mover.is_some_and(|m| m.support.supported) {
            self.mind.out.press.push(KeyCode::KeyJ);
            done = true;
        } else if c.shoot && dist > 5.5 {
            self.mind.out.hold.push(KeyCode::KeyU);
        }
        // Stuck: the first StuckTime > 0.2 flips the direction, after that > 0.4 ends it.
        if c.stuck_flips == 0 && self.me.stuck_time > 0.2 {
            c.clockwise = !c.clockwise;
            c.stuck_flips = 1;
        } else if c.stuck_flips > 0 && self.me.stuck_time > 0.4 {
            done = true;
        }
        c.elapsed += dt;
        if done {
            self.mind.strafe = false;
            self.mind.close = None;
            return true;
        }
        self.mind.close = Some(c);
        false
    }

    /// MoveSideways 0x459d00 (ai-movement.md "AI-1 details") [Observed]: a side step along the start facing turned
    /// +0x4000 (k; the screen side, right, is INFERRED), Left/Right and the random side bit are never read (the draw
    /// stays for the RNG order); stuck rule as CloseStrafe; when the timer (tested before dt is added) reaches RayTime
    /// a ray along the backward axis (radius + 2) from Pa + k x radius + (1,1,1) (world axes) ends it on a hit.
    fn move_sideways(&mut self, args: &[String], first: bool, dt: f32, scratch: &mut Scratch, rng: &mut Lcg) -> bool {
        let pa = self.me.position;
        if first {
            let mut distance = 3.0;
            let (mut min, mut max) = (None, None);
            let mut roll = false;
            let mut ray_time = 1.0;
            let _left = rng.next() <= 0.5;
            for a in args {
                let l = a.to_ascii_lowercase();
                if l == "roll" {
                    roll = true;
                } else if let Some(p) = l.find("raytime") {
                    ray_time = a.get(p + 8..).map_or(1.0, scp::atof);
                } else if l.starts_with("mindist") {
                    min = a.get(8..).map(scp::atof);
                } else if l.starts_with("maxdist") {
                    max = a.get(8..).map(scp::atof);
                }
            }
            if let (Some(a), Some(b)) = (min, max) {
                distance = a + rng.next() * (b - a);
            }
            let f = Quat::from_rotation_y(self.me.heading) * Vec3::Z;
            // k = rot(+Z, psi0 - 0x4000) = the start facing turned +0x4000; s = rot(+Z, psi0) = the backward axis.
            let back = Vec3::new(f.z, 0.0, -f.x);
            let side = -f;
            self.mind.strafe = true;
            self.mind.sideways = Some(SideRun { start: pa, back, side, distance, roll, ray_time, ..SideRun::default() });
            scratch.time = 0.0;
        }
        let Some(mut sr) = self.mind.sideways else { return true };
        let (start, k, distance, roll) = (sr.start, sr.back, sr.distance, sr.roll);
        self.mind.out.request = Some(tf_core::ai::MoveRequest { goal: pa + k * 5.0, r1: 10.0, r2: 1.0, mode: 7 });
        let mut done = false;
        if sr.stuck_flips == 0 && self.me.stuck_time > 0.2 {
            sr.stuck_flips = 1;
        } else if sr.stuck_flips > 0 && self.me.stuck_time > 0.4 {
            done = true;
        }
        if sr.ray_timer >= sr.ray_time {
            let r = self.radius();
            if super::actors::course_ray(pa + k * r + Vec3::ONE, sr.side, r + 2.0) {
                done = true;
            } else {
                sr.ray_timer = 0.0;
            }
        }
        sr.ray_timer += dt;
        self.mind.sideways = Some(sr);
        self.mind.out.hold.push(KeyCode::KeyO);
        if roll {
            self.mind.out.bits |= 0x100;
        }
        scratch.time += dt;
        if done || (pa - start).length() >= distance {
            self.mind.strafe = false;
            self.mind.sideways = None;
            return true;
        }
        false
    }
}

/// Load the global script set (scripts\script.txt) from the install, in place.
pub fn load_scripts(source: &tf_source::GameSource) -> Result<scp::Library, String> {
    struct L<'a>(&'a tf_source::GameSource);
    impl scp::Loader for L<'_> {
        fn include(&mut self, name: &str) -> Option<String> {
            self.0.read(&format!("scripts\\{}", name.to_ascii_lowercase())).ok().map(|b| b.iter().map(|c| char::from(*c)).collect())
        }
    }
    let text = |p: &str| -> Result<String, String> { source.read(p).map(|b| b.iter().map(|c| char::from(*c)).collect()).map_err(|e| format!("{e:#}")) };
    let listing = text("scripts\\script.txt")?;
    let mut lib = scp::Library::default();
    for line in scp::lines(&listing) {
        let Some(name) = scp::tokens(&line).into_iter().next() else { continue };
        let body = text(&format!("scripts\\{}.scp", name.to_ascii_lowercase()))?;
        lib.global.push(scp::parse(&name, &body, &mut L(source)));
    }
    Ok(lib)
}
