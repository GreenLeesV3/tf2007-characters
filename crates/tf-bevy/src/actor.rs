//! Interactive rehearsal of measured grounded movement and source animation/form bindings.
//! Robot forms run the native Jump/Fall controllers and the ported native collision
//! solver (tf_core::solver) against the synthetic lab course (course.rs). Vehicle
//! physics and combat collision are not yet complete.
use super::{
    LabCamera, Library,
    character::{Preview, Source},
};
use bevy::prelude::*;

/// The AI vehicle driver's state (ai-vehicles.md 1.1-1.2): CarDrive park (G+0x7e0 & 0x40) or drive to
/// a goal (lab space) at a speed (mph) through the driver template; None = driver off.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CarAi {
    Park,
    /// `arrival` None = 1 m past the goal on the line of approach (0x43f350); `k` = the drive-gain
    /// speed (100 for CarDrive, 0 for HoverAttack).
    Drive { goal: Vec3, speed_mph: f32, arrival: Option<Vec3>, k: f32 },
}

/// A point particle effect request (actor-particle-slots.md 1.1): a one-shot chunk (0x5dce50) or a
/// per-frame emit at `rate` particles per second (0x5d6ea0), at a lab-space point, with optional native
/// Euler angles (16-bit units) for the emitter frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Fx {
    pub name: String,
    pub pos: Vec3,
    pub rate: Option<f32>,
    pub angles: Option<[i32; 3]>,
    /// Native emitter rows (overrides `angles`), e.g. the shield spray frame 0x614c80.
    pub frame: Option<[Vec3; 3]>,
    /// The scale-variant start 0x5dce80 (tf_core::particles::System::scaled).
    pub scale: Option<f32>,
    /// A keyed emitter (effect manager 0x41f7f0): refreshed while the caller keeps calling.
    pub key: Option<u64>,
}

impl Fx {
    pub fn burst(name: &str, pos: Vec3) -> Self {
        Self { name: name.into(), pos, rate: None, angles: None, frame: None, scale: None, key: None }
    }
    pub fn rate(name: &str, pos: Vec3, rate: f32) -> Self {
        Self { name: name.into(), pos, rate: Some(rate), angles: None, frame: None, scale: None, key: None }
    }
    pub fn keyed(name: &str, pos: Vec3, rows: [Vec3; 3], key: u64) -> Self {
        Self { name: name.into(), pos, rate: None, angles: None, frame: Some(rows), scale: None, key: Some(key) }
    }
    pub fn scaled(mut self, scale: f32) -> Self {
        self.scale = Some(scale);
        self
    }
    pub fn rotated(mut self, angles: [i32; 3]) -> Self {
        self.angles = Some(angles);
        self
    }
}

/// Shield counters for the dumps.
#[derive(Debug, Clone, Default)]
pub struct ShieldStats {
    /// Flashes from damage applications with the bit set (0x44bb30) and from projectiles on a
    /// blocker (0x465160).
    pub flashes: u32,
    pub blocked_projectiles: u32,
    pub sprays: u32,
    pub drawn_frames: u32,
    /// Ticks the ground-vehicle immunity (0x438720) held the shield bit.
    pub vehicle_frames: u32,
    /// Frames drawn with the vehicle-form placement 0x44ca60.
    pub vehicle_drawn: u32,
    pub max_alpha: f32,
    /// Lowest opacity while blocking after the first settle (reset by the scenario; expect ~0.2).
    pub hold_min: f32,
    pub no_waist: u32,
}

/// What the bombing-run module did (bombrun scenario checks).
#[derive(Debug, Clone, Default)]
pub struct BombStats {
    pub frames: u32,
    pub runs: u32,
    pub holds: u32,
    /// XZ distance to the player at each fire press (native frame).
    pub presses: Vec<f32>,
    pub scripts: Vec<String>,
    pub max_mph: f32,
    pub min_mph_near: f32,
    pub min_distance: f32,
    pub landed: Option<[f32; 3]>,
    pub done: bool,
}

#[derive(Resource, Default)]
pub struct Control {
    /// What a host game asked for that the original does not do.
    pub rules: super::host::Rules,
    pub wedge: Wedge,
    /// Something of the host's within reach, which he takes at a grab press; and the one he has in his hands (host.rs).
    pub host_offer: Option<super::host::Offer>,
    pub host_load: Option<super::host::Offer>,
    /// Where his hands hold it, seen from his feet and heading.
    pub host_grip: Option<Mat4>,
    /// Let go since the host last asked: which, and whether it was thrown.
    pub host_released: Vec<(u32, bool)>,
    pub enabled: bool,
    /// Host request: enter (or leave) play mode on the next tick, like the lab's Tab key.
    pub toggle: bool,
    /// This tick's shots on host targets (host.rs): (body id, impact name, damage, source).
    pub host_shots: Vec<(u32, String, f32, Vec3)>,
    /// The player's own shots of this tick, for the host.
    pub host_fired: Vec<super::host::Fired>,
    pub host_blasts: Vec<super::host::Blast>,
    /// The host drives the car: its own engine is heard, not this one.
    pub host_drives: bool,
    /// The host flies the jet or helicopter: for so many more ticks the flight model rests.
    pub host_flies: u8,
    pub position: Vec3,
    pub motion: tf_core::locomotion::GroundMotion,
    pub heading: f32,
    pub heading_units: u16,
    pub target_heading_units: u16,
    pub root_displacement: Vec3,
    root_history: tf_core::root_motion::RootMotion,
    motion_heading_units: u16,
    /// Waist aim angles A+0x5f4 / A+0x5f8 (tf_core::waist).
    pub aim_twist: tf_core::waist::Twist,
    /// Aim flag A+0x62c & 0x800, set by this tick's strafe move: slower heading seek, waist twist applied.
    pub aim_mode: bool,
    /// The ordinary strafe state ran last tick (its exit hands the waist yaw to the heading).
    strafe_was: bool,
    pub phase: String,
    pub status: String,
    pub transitions: usize,
    pub attacks: usize,
    pub dig_terrain: u32,
    pub dig_rejections: usize,
    pub dig_recovery_cooldown: Option<f32>,
    /// Underground walking ticks (live and glide) and the ticks the LAB gate held back an automatic re-dig (MOVE-7).
    pub dig_walk_ticks: u32,
    pub dig_auto_gated: u32,
    /// Dig exits into state 8 (attack emergences and fire-interrupted dives, MOVE-7).
    pub dig_attack_emergences: u32,
    pub dig: tf_core::dig::DigState,
    has_dig: bool,
    can_run: bool,
    pub can_transform: bool,
    can_punch: bool,
    can_kick: bool,
    pub family: Option<Family>,
    pending: Option<String>,
    /// The pending request carries flags 5 (snap | force, A+0x1b28; ANIM-2).
    pending_snap: bool,
    scale: f32,
    walk: f32,
    pub run: f32,
    pub actor_scale: f32,
    /// Last valid TERRINFO capsule (kept when an entry's TERRINFO is degenerate).
    last_profile: Option<tf_core::mover::Profile>,
    camera_origin: Vec3,
    /// Native movement controller (body centre); created from the active TERRINFO.
    pub mover: Option<tf_core::mover::Controller>,
    pub jump: Option<tf_core::jump::Actor>,
    pub jump_definition: tf_core::jump::JumpDefinition,
    /// Static triangles of the lab course (floor + lanes); built on first use.
    pub world: Option<tf_core::solver::StaticWorld>,
    extras: tf_core::solver::ControllerExtras,
    pub solver_stats: tf_core::solver::Stats,
    /// The other characters' capsules (COLL-1; C+0xa4 dynamic candidates), refreshed each tick from their
    /// previous-tick bodies by actors.rs. Vehicle forms and disabled actors are left out.
    pub dynamic_shapes: Vec<tf_core::solver::DynamicShape>,
    /// Rigid-body hits (callback 0x416940) and step-down presses (0x4168b0) of this actor's solves, drained by
    /// props::physics before the physics step (COLL-1).
    pub body_contacts: Vec<tf_core::solver::BodyContact>,
    pub body_presses: Vec<tf_core::solver::BodyContact>,
    /// Harness-only placement (autotests); resets the movement controller there.
    pub teleport: Option<Vec3>,
    /// An AI actor (actors.rs): no camera follow, stick from `stick_override` instead of the camera.
    pub ai: bool,
    /// World-space stick (direction, magnitude) replacing the camera-relative WASD stick.
    pub stick_override: Option<(Vec3, f32)>,
    /// AI: aim direction (strafe facing) and aim point (shots) replacing the camera's.
    pub aim_override: Option<Vec3>,
    pub aim_point: Option<Vec3>,
    /// Player: the locked target's position (lock record bit0, `A+0x548`) while the native targeting runs, for the
    /// flag10 shots' 0.7 forward cone (weapons.md 2.4 rule 3). None = no lock (or the lab without the native camera).
    pub lock_target: Option<Vec3>,
    /// Vehicle weapon lock (lock.rs `weapon`): the target body and the vehicle body translation the native
    /// aim subtracts (0x45f2d9: dir = normalize(target - body)).
    pub vehicle_lock: Option<(Vec3, Vec3)>,
    /// The lock latch [0x7134f0] (lock.rs: LB / MMB held, 0.07 s on foot, 0.065 s in a vehicle).
    pub lock_latched: bool,
    /// The lock record A+0x548 whether or not locked: (entity, target position), for the target hint (prompts.rs).
    pub lock_record: Option<(u32, Vec3)>,
    /// EnableAbility names, FIRERATE (def+0x26c, default 1.0 [INFERRED]) and AnimControl BlockChance.
    pub abilities: Vec<String>,
    pub fire_rate: f32,
    pub block_chance: f32,
    /// RADIUS x SCALE (0x437bc0, the AI's own radius); AI face target (desired facing) and extra
    /// input bits (0x100 dodge / roll) the lab keys do not cover.
    pub body_radius: f32,
    /// VIEWDISTANCE (def+8, default 100; ai-perception.md).
    pub view_distance: f32,
    /// AnimControl PickupBias (def+0x268, the script's PICKUPRATE): never -100000, always +100000.
    pub pickup_bias: f32,
    pub face_target: Option<Vec3>,
    pub extra_input: u32,
    /// AI special request (actors.rs): the special kind its native input bit selects, held while set.
    pub special_request: Option<&'static str>,
    /// Air form flight state (tf_core::flight) while a flying vehicle form is active.
    pub flight: Option<(tf_core::flight::AirSpec, tf_core::flight::AirState)>,
    /// Air position P (air +0x150, lab frame), written by every flight update: the camera's base point
    /// in air form. Live (air-live.md, air_bo2.csv): the eye holds 21.65 m behind P at every speed while
    /// the hull's row 3 ([air+0x3a0]+0x70) slides 1.25 m with the tilt, so the base is P, not the hull or
    /// the drawn root with VehicleOffset. None until the first update of this air form.
    pub air_body: Option<Vec3>,
    /// Air camera pitch (16-bit angle units) written by camera::follow from the vehicle rig while the native
    /// camera runs: the flight model's climb / dive input ([0x71848c]+0x7c, vehicle-physics.md 8.2; live
    /// air-live.md: mouse Y pitches the heli camera to its +5000 cap and the heli climbs). None = no native
    /// camera this tick (the LAB stand-in below is used).
    pub air_camera_pitch: Option<f32>,
    /// On-foot camera pitch (16-bit units, positive looks up): the active profile `[0x71848c]+0x7c` that the aim
    /// update 0x447380 reads while holding. Written by camera::follow from the robot rig; None = no native camera.
    pub robot_camera_pitch: Option<f32>,
    /// LABORATORY stand-in for the camera-pitch flight input when the native camera is off (degrees; R climbs,
    /// F dives, the pad's right stick Y).
    pub flight_pitch: f32,
    /// Velocity handed back to a newly created movement controller (air -> robot).
    carry_velocity: Option<Vec3>,
    /// A+0x920, the actor position nearly everything reads: after each physics step it moves [`FOLLOW`] of the way to
    /// the body centre A+0x850 (0x4170f0 from 0x447660). `position` is its foot. None = start at the body.
    follow_centre: Option<Vec3>,
    /// The transform press waits one tick for the body swap (transform-state.md 3; live suburbs1): the vehicle's
    /// position at the press (zero for the robot, whose swap uses the actor position).
    pub transform_pending: Option<Vec3>,
    /// Native strafe/aim state 8 (tf_core::strafe) while active; driven with shooting.rs.
    pub strafe: Option<tf_core::strafe::Strafe>,
    /// A+0x588: the strafe update's active slot (0 = Weapon1 input 0x08, 1 = Weapon2 input 0x10),
    /// 5 = none from the actor setup (0x47099d); written only by the strafe update 0x450b10, so it
    /// keeps the last slot after the state ends. The HUD icon alpha reads it (0x47f130).
    pub weapon_slot: u8,
    /// This tick's fire/aim inputs (LAB keys U = Weapon1, I = Weapon2, O = aim hold).
    pub strafe_input: tf_core::strafe::Input,
    /// Set by the shooting host when the move pass asks to leave the state.
    pub strafe_leave: bool,
    /// actor+0x480 re-entry timer and the controller cooldown +0x48.
    strafe_timers: [f32; 2],
    /// AnimControl StrafeForwardSpeed / StrafeBackwardSpeed.
    strafe_speeds: [f32; 2],
    pub can_shoot: bool,
    pub can_strafe: bool,
    /// LAB aim yaw (camera forward); the native aim point 0x422780 is the camera reticle.
    pub aim_yaw: f32,
    /// Vehicle-form fire buttons (Weapon1, Weapon2; LAB keys U / I).
    pub vehicle_fire: [bool; 2],
    /// Ground vehicle form physics (tf_core::car, native frame) while a wheeled form is active.
    pub car: Option<Box<tf_core::car::CarSim>>,
    /// Character pushes / presses on this car's body from the last tick's solves (COLL-1, 0x625740: force, world
    /// point): natively one actor frame of force feeds the scene step after it, so each acts on every car frame of
    /// the next tick (CAR_FRAMES sub-steps of dt / N), giving the same impulse F x 1/60 s at any CAR_FRAMES.
    pub car_pushes: Vec<([f32; 3], [f32; 3])>,
    car_globals: tf_core::car::Globals,
    car_world: Option<std::sync::Arc<super::driving::LabCarWorld>>,
    /// The car's mirror body in the props' rigid-body world (VEH-1, tf_core::physics::vehicle): the car's
    /// island steps through that world, so the car pushes props and props stop the car. Parked while
    /// not in car form.
    pub car_body: Option<tf_core::physics::BodyId>,
    /// The robot family's VehicleOffset (model placement below the physics root).
    pub vehicle_offset: Vec3,
    /// TransformOffset as a root-frame offset: the transform state (robot -> vehicle, subs 2/3)
    /// draws T(TransformOffset) * S(-s, s, -s) * Root, i.e. (-s x, s y, -s z) in the root frame,
    /// and no VehicleOffset (vehicle-dress.md 0, transform-state.md 6).
    pub transform_offset: Vec3,
    /// Lab model rotation from the car root (place() uses it while driving).
    pub car_rotation: Option<Quat>,
    /// Barricade siren (vehicle slot latch/timer) and the police light skin drawn this frame.
    pub siren: tf_core::vehicle_dress::Siren,
    pub police_light: Option<&'static str>,
    /// Vehicle -> robot draw (form mode 1, 0x44b020): the transform model turns from the vehicle
    /// orientation (turned 180 degrees) to the robot frame by slerp(V', R, 1 - a), a = actor+0x424
    /// (1.0 at the transfer, minus dt per tick); none when the vehicle was upside down
    /// (V.row1.y <= -0.1). LAB: V' is frozen at the transfer (native re-reads the parked vehicle).
    pub transfer_rotation: Option<Quat>,
    pub transfer_blend: f32,
    pub car_type: u32,
    /// Vehicle -> robot launch (0x46e710 -> 0x4075e0): seconds left and upward speed, applied when
    /// the timer runs out (consumer 0x4387a0 -> 0x405350 -> additive launch 0x404c80).
    v2r_launch: Option<(f32, f32)>,
    /// Velocity-seek hold A+0x438: every additive launch 0x404c80 sets 0.5 s (the VehicleToRobot jump,
    /// the recoil scheduler's impact impulse, the flyback launch); 0x4069c0 uses rate 0 while it runs
    /// and counts it down only while grounded [live: a drone punch keeps BumbleBee's push for 0.5 s].
    v2r_hold: f32,
    /// Push timer `A+0x434` and its skid flag `A+0x62c` bit 12: every additive launch 0x404c80 writes both (its third
    /// and second arguments). Only the blocked SHOCKWAVE knock-back (0x44f1e3) passes flag 1, with 1.0 s; the
    /// others pass 0 (throw 2.0, ram knock 1.0, drop 1.0, VehicleToRobot jump, slam 0, area push 0.1). While the
    /// timer runs, 0x463ef0 counts it down each tick and with the flag calls 0x44ae70: body speed^2 > 1 and the feet
    /// on the ground (a 5 m ray down from the model position, hit within 0.2 m of the body point) -> CarImpact1
    /// (row 7) at rate 15 and CarSparks1 (row 6) at rate 60 at the ground point -+ 0.7 x the model's side row
    /// [Observed 0x404c80 / 0x463ef0 / 0x44ae70; the ground ray is taken as the mover's support, INFERRED].
    push_timer: f32,
    push_skid: bool,
    /// Ticks on which the push skid emitted its sparks (0x44ae70) [LAB counter].
    pub push_skid_ticks: u32,
    /// Car -> robot drops clamped to the ground under the car [LAB].
    pub transfer_ground_clamps: u32,
    /// Transform landing sub-state after transformfromvehicle (transform-state.md): 8 fall,
    /// 9 land, 12 skid; and the skid timer actor+0x410 (2.5 s at the transfer, counts down while
    /// grounded).
    pub transform_sub: u8,
    pub skid_timer: f32,
    /// Time since the skid handler requested transformskid (0x78). The request is accepted on the tick
    /// after the grounded completion's forced transformland and crossfades from it; 0x78 counts as the
    /// active group only once that blend has finished [live: the anim record's clip +0x84 flips to the
    /// incoming clip at the end of its blend, while the clip's progress shows it started at the request
    /// (BumbleBee transformskid 0.25 s, Blackout idle 0.2 s); the skid exit follows the flip by one tick].
    transform_land_time: f32,
    /// Grounded time spent from the skid timer (diagnostic).
    pub skid_grounded: f32,
    can_skid: bool,
    /// Native melee states (tf_core::melee) and their shared per-actor data.
    pub melee: Option<tf_core::melee::Melee>,
    pub block: Option<tf_core::melee::Block>,
    /// DroneCement block-recoil sub-state moves by the zero-damage hit notify (COMB-19).
    pub block_recoil_notifies: u32,
    pub counter: Option<tf_core::melee::Counter>,
    pub dodge: Option<tf_core::melee::Dodge>,
    pub recoil: Option<tf_core::melee::Recoil>,
    flick: tf_core::melee::FlickDetector,
    combo_alternate: bool,
    melee_rng: Option<tf_core::firing::Lcg>,
    /// Requested group `A+0x1b24` (for "active" on clip-less groups).
    anim_request: Option<String>,
    /// Dispatcher cooldown `C+0x48` (dodge exit 0.3 s; gates dodge and strafe).
    dispatch_cooldown: f32,
    pub input_word: u32,
    stick: f32,
    /// Definition +0x1b4 ability bits, RecoilTypes (def+0x34), dodge roll times.
    pub ability_bits: u32,
    recoil_types: [i32; 5],
    roll_times: Option<(f32, f32)>,
    /// FLYBACKFORCE / FLYBACKUPFORCE (def+0x370/+0x374), FlyBackLandOnFeet, HasFlyBackIntoRecover.
    flyback_force: f32,
    flyback_up: Option<f32>,
    land_on_feet: bool,
    into_recover: bool,
    pub flybacks: u32,
    /// Special state (LAB key G for the player: natively AI/boss only) and the sonic boom ring.
    pub special: Option<Special>,
    pub special_kinds: Vec<&'static str>,
    special_speeds: [f32; 2],
    /// LAB: G enters special_kinds[cycle % n] (the boss phase word A+0x7c0 picks natively).
    special_cycle: usize,
    /// Kinds entered so far (scenario check).
    pub special_seen: Vec<&'static str>,
    /// Weapon specials -> shooting.rs this tick: the flame pair (slot 0 then 1 inside slot 0's
    /// canFire gate) and single shot requests (mad man).
    pub special_flame: bool,
    pub special_shots: Vec<tf_core::specials::ShotRequest>,
    /// Megatron flame: slots 0/1 hold fresh MegatronFlame records while set (init 0x43b170).
    pub weapon_override: Option<&'static str>,
    /// Aim pitch A+0x5f8 in angle units (flame attack).
    pub aim_pitch_units: i32,
    /// LAB: the neutral target's centre (the specials' "player"), written by combat.rs.
    pub lab_target: Option<Vec3>,
    /// Ticks with the flame loops requested (fire_md + veh_megatron_jet_afterburn_lp).
    pub flame_sound_ticks: u32,
    /// Mad man weapons_up ChargeBB effect requests.
    pub charge_effects: u32,
    /// Pickup / carry (state 1, tf_core::pickup; props.rs): the running state, holding `A+0x590`,
    /// the carried kind, abilities, carry speeds (pole, block, small), ThrowScale, MASS, the drop
    /// velocities (small, pole, block), the per-frame pickup target and the grab request.
    /// Sound requests for audio.rs this tick (sample names, at the actor), and the character's
    /// SETSOUND slots (DIE, TRANSVEH, TRANSROB, UTILITY1-5; other slot names are dropped natively).
    pub sound_requests: Vec<String>,
    /// Sample requests with their own emitter (thrown object, thrown victim).
    pub sound_requests_at: Vec<(String, Vec3)>,
    /// SFX enum requests (0x420c10(enum, position, volume)): SFX_ name, lab position, volume.
    pub sfx_requests: Vec<(String, Vec3, f32)>,
    /// SFX enum requests by value (vehicle shift clunk, horn).
    pub sfx_index_requests: Vec<(u8, Vec3, f32)>,
    /// Contact hits (0x4466e0 after 0x507750 returns 2): this attacker's contact requests by hit serial
    /// (fist / foot sound row, centre 0, frames waited) and the (serial, centre) pairs victims accepted
    /// as fresh since the last audio update (lab target, NPC, AI actors; AI victims report one frame
    /// late). A fresh centre spawns PhysobjImpact1 there; the request's sound plays once at centre 0.
    pub hit_sound_pending: std::collections::BTreeMap<u16, (Option<u8>, Vec3, u8)>,
    pub fresh_hits: Vec<(u16, Vec3)>,
    /// Particle types (misc\general.ptl) and VFX names to start at a point this tick.
    pub particle_starts: Vec<Fx>,
    pub vfx_starts: Vec<(String, Vec3)>,
    /// Ribbon trail calls this tick (0x423870): owner (actor << 8 | slot), the two edge points.
    pub ribbon_calls: Vec<(u64, [Vec3; 2])>,
    pub hit_sounds: u32,
    /// Ground engine sound model (player two-layer 0x42f320) and the horn cooldown G+0x118 (ticks).
    pub engine_sound: tf_core::audio::engine::Ground,
    horn_cooldown: i32,
    /// Previous nitro (ground, vehicle+0x7e1 bit 1) / boost (air) state for the start / end sounds.
    boost_sound_was: bool,
    /// Looping samples wanted this tick (audio.rs keeps one voice per name while wanted).
    pub loops_wanted: Vec<super::audio::LoopRequest>,
    /// Class-table column (SIDE Decepticon, SIZE Large) and the counters the per-tick sound
    /// watcher compares (landings, strafe dodges, dodges, blocks, reactions, grabs).
    pub side_decepticon: bool,
    pub size_large: bool,
    /// Character name and category `A+0x5e4` (tf_core::ai::category).
    pub character_name: String,
    pub category: u8,
    /// Block shield (shield.md): opacity / target / bit, the cached draw matrix `A+0xc0` (native
    /// space, lab units; None until first drawn), the drawn entity and counters.
    pub shield: tf_core::shield::Shield,
    pub shield_frame: Option<tf_core::shield::Frame>,
    pub shield_drawn: super::shield::Drawn,
    pub shield_stats: ShieldStats,
    sound_seen: [u32; 7],
    pub dodge_entries: u32,
    pub block_entries: u32,
    sound_slots: std::collections::BTreeMap<String, String>,
    pub pickup: Option<tf_core::pickup::Pickup>,
    pub holding: bool,
    pub carry_kind: Option<tf_core::pickup::Kind>,
    pub pickup_abilities: Vec<tf_core::pickup::Kind>,
    pickup_speeds: [f32; 3],
    pub throw_scale: f32,
    pub mass: f32,
    pub drop_velocity: [Vec3; 3],
    pub pickup_candidate: Option<(usize, tf_core::pickup::Kind)>,
    pub link_request: Option<usize>,
    /// Creature pickup (creature.rs): the lab NPC's body centre when pickable this frame (lying after a flyback),
    /// the lying AI actors' (index, body centre), the grab commit of the start-clip end (npc.rs / actors.rs take
    /// it), and the creature this actor carries (its carry link `A+0x520`).
    pub npc_candidate: Option<Vec3>,
    pub ai_creature_candidates: Vec<(usize, Vec3)>,
    pub creature_link: Option<super::creature::Creature>,
    pub carried: Option<super::creature::Creature>,
    /// This actor as a creature victim (AI actors: phase "picked_up", state 2), the grabber it reads this tick, and
    /// the brain inputs / reactions the picked-up state left unconsumed (tick A 0x4be0c0 is a no-op).
    pub creature: super::creature::Victim,
    /// Ticks a thrown robot drew the speed streaks (REND-8).
    pub robot_streak_ticks: u32,
    pub grabber_view: Option<super::creature::GrabberView>,
    pub picked_inputs_ignored: u32,
    pub picked_reactions_dropped: u32,
    /// The lab NPC's body centre and whether it is a live melee target (not lying / dead).
    pub npc_body: Option<(Vec3, bool)>,
    /// The lab NPC's physical body sphere (centre, radius) when it is not carried (projectile hits).
    pub npc_shape: Option<(Vec3, f32)>,
    /// The player's position and own radius (brain::Opponent::of: mover profile radius) for an AI actor's
    /// player-proximity tests (the flail stop 0x452ba0); filled by actors.rs every tick.
    pub player_body: Option<(Vec3, f32)>,
    /// The lab NPC capsule radius (horizontal contact).
    pub npc_capsule_radius: Option<f32>,
    /// The lab NPC's capsule (npc.rs) as the player's dynamic candidate (actors::bodies; COLL-1).
    pub npc_dynamic: Option<tf_core::solver::DynamicShape>,
    /// Per-actor carry state (props.rs): link (`A+0x520`: prop index, ease timer `A+0x408`, carry
    /// offset `A+0x1c0`), this tick's CARRYPOS release marker and pose.
    pub prop_link: Option<(usize, f32, Mat4)>,
    /// Actor id for ownership (0 the player, 1.. AI actors; actors.rs).
    pub actor_index: usize,
    /// Melee homing (melee-open-items.md 3): body points of the actors this one may home onto (type
    /// 6, opposite team, health > 1; filled by actors::bodies), the latched lock target (player), and
    /// this tick's turn-helper gap `A+0x690` (move speed 1.0) for the mover.
    pub melee_candidates: Vec<Vec3>,
    /// Kick candidates for the melee auto-kick test (props host: the non-held lab props) and the
    /// number of contextual kicks taken.
    pub kickables: Vec<Vec3>,
    pub auto_kicks: u32,
    pub melee_lock: Option<Vec3>,
    pub melee_homing: Option<Vec3>,
    pub melee_homing_ticks: u32,
    /// Transform landing sounds (car -> robot grounded completion, transformfall touchdown).
    pub transform_landing_sounds: u32,
    /// Dig TRANSVEH / TRANSROB sounds played; the jump-out clip progress of the last tick.
    pub dig_sounds: u32,
    pub dig_prev_ratio: f32,
    /// Ticks with the skid / Scorponok crawl / burrow loops requested.
    pub skid_sound_ticks: u32,
    pub crawl_sound_ticks: u32,
    pub burrow_sound_ticks: u32,
    pub whoosh_ticks: u32,
    /// Skid sound amount G+0xb0 (audio-loops-2.md 1) and Scorponok's crawl hold timer (0.2 s).
    pub skid_sound: tf_core::audio::engine::Skid,
    pub crawl_hold: f32,
    /// State 0 locomotion hold C+0x60 and the last stick vector C+0x64 / 0x68 (world space, magnitude kept).
    pub loco_hold: f32,
    pub loco_last: Vec3,
    /// Mission module CreatureBombingRun flying this AI actor (tf_core::bombing_run, bombing-run.md).
    pub bombing_run: Option<tf_core::bombing_run::BombingRun>,
    /// Player position supplied to AI actors every tick for bombing runs and flame pitch.
    pub player_position: Option<Vec3>,
    pub bomb_rng: tf_core::particles::Lcg,
    pub bomb_stats: BombStats,
    /// AI vehicle driver (set by the brain's CarDrive) and the frames it drove / parked the car.
    pub car_ai: Option<CarAi>,
    pub car_ai_frames: u32,
    pub car_ai_max_speed: f32,
    /// CarDrive avoidance 0x429bc0 (AI-9, tf_core::car_avoid): driver state D+0x50..0x58, the collision category-1
    /// proxies around this actor (lab space: centre, radius, body velocity; filled by actors.rs every tick, self
    /// excluded) and the frame outcomes [clear, separating, brake, glancing].
    pub car_avoid: tf_core::car_avoid::AvoidState,
    pub avoid_proxies: Vec<(Vec3, f32, Option<Vec3>)>,
    pub car_avoid_counts: [u32; 4],
    /// HUD nitro holder (hud-radar-nitro.md 1), carried across forms.
    pub nitro_meter: tf_core::car::NitroMeter,
    /// The player's feet (for an AI actor's recoil get-up heading; filled by actors::bodies) and the
    /// get-up heading `C+0x78` (FLT_MAX at construction, written by the recoil query, never reset).
    pub player_feet: Option<Vec3>,
    pub getup_heading: Option<u16>,
    /// Knock request `C+0x38` (carry hit by melee), the pending release of the held object (Some(true):
    /// recoil init, prop health := 0; Some(false): death), and "holding clears on the next state 0".
    pub knock_request: bool,
    /// Recoil groups entered from the scheduler / knock path.
    pub recoil_entries: std::collections::BTreeMap<&'static str, u32>,
    pub release_request: Option<bool>,
    pub knocked_release: bool,
    /// StuckTime `A+0xb8c` (0x423940, ai-navigation.md 4.1), updated after every physics step.
    pub stuck_time: f32,
    pub stuck_max: f32,
    pub carry_marker: bool,
    /// The stored CARRYPOS parameter A+0x1260: written by every live CARRYPOS event (list order) and kept
    /// until the next one; the actor tick 0x46cf9b / 0x46d075 releases on parameter 2.
    pub carry_parameter: Option<u8>,
    pub carry_pose: Option<Mat4>,
    /// Sphere set the current `world` was built from (rebuilt when any moved > 0.25).
    pub world_spheres: Vec<(Vec3, f32)>,
    /// Projectile / explosion damage on the lab NPC this tick: (impact name, susceptibility, source).
    pub npc_projectile_hits: Vec<(String, f32, Vec3)>,
    /// An AI actor that fights on the player's side now (sides.rs): its shots are of his team.
    pub friend: bool,
    /// Other actors its shots can hit: body id (`sides::ACTOR_BASE` + attacker id), centre, bounding radius.
    pub shot_bodies: Vec<(u32, Vec3, f32)>,
    /// Hits of its shots on them: attacker id, impact name, source.
    pub actor_shots: Vec<(usize, String, Vec3)>,
    /// Knock / recoil sweeps this actor's explosions made this tick (0x438af0), and the levels of
    /// the sweeps that reached it (applied with its hits).
    pub knocks_out: Vec<tf_core::damage::Knock>,
    /// Camera shake requests this tick (camera-shake.md 4; the player's camera applies them), the
    /// pre-step vertical body speed (`A+0x504`) and `A+0x4cc`.
    pub shake_requests: Vec<tf_core::camera_shake::Request>,
    /// The camera transform before this tick's shake (aim rays; CAM-8).
    pub unshaken_camera: Option<Transform>,
    pub pre_step_vy: f32,
    pub shake_scale: f32,
    /// Flyback flight direction (C+0x30: away from the hit source), RecoilHitWallEndFrame /
    /// HitWallInterruptFrame (AnimControl), wall hits counted.
    pub flyback_dir: Vec3,
    pub hit_wall_end_frame: f32,
    pub hit_wall_interrupt_frame: f32,
    pub wall_hits: u32,
    /// Launch-burnout smoke timer vehicle+0x104 (1/256 s).
    pub burnout_timer: i16,
    /// Ground vehicle death burn 0x444820 (vehicle-effects.md 1.9): timer vehicle+0xdc and stage
    /// vehicle+0x102 while burning; done once the timer ran out (removal not hosted).
    pub car_burn: Option<(f32, u8)>,
    pub car_burn_done: bool,
    /// Vehicle mode vehicle+0xf0 == 2 (instant explosion; VEH-15 V15.1): set by trigger B, a team-1 explosion on
    /// the burning car while its timer is under 5 s. Trigger A (a thrown car's impact sum > 22.5) has no lab thrower.
    pub car_burn_mode2: bool,
    /// H+0xa9 bit 0x2 for this step: a team-1 area damage request (0x506180) reached the car body. Set by the
    /// host before the vehicle update, cleared by it (0x4f3450 clears it at every world step).
    pub car_team1_hit: bool,
    /// Mode-2 instant explosions and stage-2 blasts of this actor's car (scenario checks).
    pub car_instant_explosions: u32,
    pub car_burn_blasts: u32,
    /// The player's explosion area requests of this tick (lab centre, record radius): team 1, delivered to the AI
    /// actors' car bodies by the actors host.
    pub team1_areas: Vec<(Vec3, f32)>,
    /// Explosion records requested by host code (name, lab centre): the vehicle death EFX_GENERIC_CAR.
    pub explosion_requests: Vec<(String, Vec3)>,
    pub wall_groups: Vec<&'static str>,
    /// Game clock for the boss filters (`now`) and the SpecialCharge delay flag from the brain.
    pub clock: f32,
    pub charge_delay: bool,
    /// Susceptibility bytes A+0x9d2 (the creature record A+0x930 +0xa2): every factor 1.0 (0x55) except
    /// EXPLOSION 0.5 (0x4facf0(0.5) in the actor setup tail 0x4717f8; live 55 53 55 55 55 55).
    pub susceptibility: [u8; 6],
    /// The vehicle body's bytes (H+0xa2) after a script changed them in vehicle form: SetPhysicsState writes
    /// through 0x437b30, the record of the form the actor is in at the time (COMB-14); None = the setup bytes
    /// (tf_core::damage::vehicle_body_susceptibility).
    pub vehicle_susceptibility: Option<[u8; 6]>,
    pub knocks_in: Vec<u8>,
    pub knocks_taken: u32,
    /// Mover gate 0x44a040 (actor-tick-order.md 1.4): ticks per phase with the primary clip's raw
    /// LOCKBEFORE above its progress (no stick / homing speed, no heading steps).
    pub lock_gate: std::collections::BTreeMap<String, u32>,
    /// This tick's facing copy and heading seek, deferred to the mover (0x44a040 runs after the
    /// animation clock): Some(target candidate) when the ordinary / jump path asked for a seek.
    pub heading_seek: Option<Option<u16>>,
    pub creature_target: bool,
    pub pickup_stats: PickupStats,
    pub throw_origin: Option<Vec3>,
    /// The lab actor as a damage victim (tf_core::damage): health, recoil level, mercy timer.
    pub victim: Option<tf_core::damage::Victim>,
    /// Kill feedback 0x438660 requests of this tick (the global slow motion arms them: tick.rs).
    pub slowmo_requests: Vec<tf_core::slowmo::Params>,
    /// Status bits `A+0x634` the melee handler 0x40e930 set on the last tick (read by the AI melee
    /// planner 0x456f80): 1 attacking, 4 punchcombo1, 8 punchcombo2a / 2b, 0x10 punchcombo3a..3d.
    pub status_634: u32,
    /// `A+0x62c` bit 0x10000, written by the creature draw 0x46e2bf after the model render 0x538f10:
    /// drawn this frame [INFERRED: visible]. The AI fire timer runs at x0.25 while it is clear.
    pub on_screen: bool,
    pub impacts: Vec<tf_core::damage::Impact>,
    /// IMPACTVELOCITY per impact id (velocity, up) from the character config.
    impact_velocity: std::collections::BTreeMap<u8, (f32, f32)>,
    /// LAB hit queued by X / Z / C (impact name); V = script kill 0x437eb0.
    pending_hit: Option<&'static str>,
    /// Hits from other actors this tick (actors.rs): impact name, source point, attacker size class.
    pub incoming: Vec<(String, Vec3, u8)>,
    /// Collision merge window of the body record 0x4f39f0 (thrown-collision.md 2 step 10) [Observed]: word E+0x90
    /// (1/256 s ticks, 51 on a hit, minus trunc(256 dt) per frame by 0x4faa10) and E+0x38, the last landed damage.
    /// Thrown (impacts 4..6) and run-over (33..35) hits share it.
    pub collision_window: (i32, f32),
    /// Collision hits dropped by the merge window, and refunds of a smaller earlier hit.
    pub collision_merged: u32,
    pub collision_refunds: u32,
    /// One hit per attacker serial: hit history per attacker (0 = the player, 1.. = AI actors).
    pub hit_histories: std::collections::BTreeMap<usize, tf_core::combat::HitHistory>,
    pub damage_stats: DamageStats,
    /// Death state 0x10 (terminal; flybackdie finishes a flyback death).
    pub death_finished: bool,
    /// An AI killed by a direct lethal hit (0x464c99..0x464ce5): its capsule `0x437aa0(A)` = `A+0xa3c` gets collision
    /// group 6 (touches only level geometry under filter 0x50ab60) and a no-collide pair with the player's body
    /// (0x4f26f0). A death finished by the flyback chain keeps its group. Read by props.rs while the phase is "death".
    pub corpse_group: bool,
    /// Common pre-check 0x43af60 time at health <= 1.0 (C+0x50 of states 0 / 8 / 0xe) [LAB: one timer
    /// shared by those states; natively each state object keeps its own].
    pub low_health_time: f32,
    /// Physics thumps 0x4f2b30 (point, radius, size) for the props host: FLOORIMPACT footsteps and the
    /// launch landing.
    pub thumps: Vec<(Vec3, f32, f32)>,
    /// Ground decal requests (lab position, size) for decals.rs (0x505500, REND-9), and the host's last dump.
    pub decal_requests: Vec<(Vec3, f32)>,
    /// Building-damage requests made this tick (COMB-29, lab frame): melee rows, explosions, the blade tip. The lab
    /// level has no buildings, so combat::building_host counts them; a host with buildings applies them (0x50a3b0).
    pub building_requests: Vec<tf_core::building::BuildingDamage>,
    /// The building host's tally (source, melee by row -> requests) and its last request, for the state dump.
    pub building_log: (std::collections::BTreeMap<String, u32>, Option<tf_core::building::BuildingDamage>),
    /// One-shot `.par` effects by name at a lab position (effect rows 0x41f9d0 / 0x41fa20 -> 0x64ded0, count 1),
    /// spawned by vfx.rs the same tick (VEH-15 CarTyres).
    pub par_requests: Vec<(String, Vec3)>,
    /// A FLAIL request with the player within 16 units (0x46ca63): the player's post-hit invulnerability +0x498 = 0.
    pub player_invuln_clear: bool,
    /// The player air form's sphere in the props world (VEH-18), whether it was placed for the current flight, the
    /// strike timer A+0x22a (s), the rotor clock, the nose-first transform press for the next tick, and counters.
    pub air_sphere: Option<tf_core::physics::BodyId>,
    pub air_sphere_placed: bool,
    pub air_strike: f32,
    pub air_clock: f32,
    pub air_nose_transform: bool,
    pub air_contact_steps: u32,
    pub air_nose_presses: u32,
    /// The air crash 0x42d620 (VEH-18 V18.4): the falling hull body, its timer A+0x29c, and the counts
    /// (crashes started, crash explosions).
    pub air_crash: Option<(tf_core::physics::BodyId, f32)>,
    pub air_crashes: u32,
    /// The falling hull touched something hard last step (closing speed sum > 1, set by props::physics).
    pub air_crash_touch: bool,
    pub air_crash_rng: tf_core::particles::Lcg,
    /// The flying hull A+0x340 (VEH-18 V18.1), whether it is placed, its impact-sound cooldown H+0x92 (s) and the
    /// impact sounds played.
    pub air_hull: Option<tf_core::physics::BodyId>,
    pub air_hull_placed: bool,
    pub air_hull_cooldown: f32,
    pub air_hull_sounds: u32,
    pub air_crash_explosions: u32,
    /// RECOILRUNOVERVELOCITIES (def+0x48..+0x58, parser 0x40bdd0: clamp(v, 0, 500) x 0.4469444 mph -> u/s): this
    /// character's thresholds as the run-over vehicle (thrown-collision.md 5); the stock 0 / 15 / 25 / 40 / 100 when the
    /// config has none (`runover_default`).
    pub runover: [f32; 5],
    pub runover_default: bool,
    pub decal_dump: serde_json::Value,
    /// Explosion area passes for the props host (shooting.rs Blast).
    pub blasts: Vec<super::shooting::Blast>,
    /// Launch landings (0x423720): (light, heavy, decals not hosted).
    pub launch_landings: [u32; 3],
    /// UseAlternateAnim / UseStandardAnim events (group, alternate) for the actor tick to apply.
    pub group_remap_events: Vec<(String, bool)>,
    /// Remaps applied (alternate, standard, restored at the recoil end).
    pub group_remaps: [u32; 3],
    /// DeathVFX / DeathVFXTime (def+0x364 / +0x368; drones only) and the once-only flag A+0x630 bit 16.
    pub death_vfx: Option<(String, f32)>,
    pub death_vfx_done: bool,
    /// PickupSpawn rows (def+0x62c, at most 5, config order) for the death drop 0x4392a0.
    pub pickup_rows: Vec<tf_core::energon::SpawnRow>,
    /// Death drops requested this tick by the death explosion (position = the victim's matrix
    /// origin, its rows, EnergonDrone category 0x11); the pickup host spawns them (energon.rs).
    pub death_drops: Vec<(Vec3, Vec<tf_core::energon::SpawnRow>, bool)>,
    /// Heal stamps (collect 0x4f67b0 writes 0x770738 = now; the HUD white flash reads it).
    pub heal_stamps: u32,
    /// Reactions that left a melee state (attack / block / counter / dodge / light recoil) at once, and
    /// recoil re-entries that restarted the playing recoil clip.
    pub interrupted_by_reaction: u32,
    pub recoil_restarts: u32,
    /// Recoil clips started at the reaction entry (the init's forced request).
    pub reaction_clip_starts: u32,
    /// Group chosen by the scheduler this tick, started by the dispatcher path.
    reaction: Option<&'static str>,
    /// The scheduled reaction's flyback table factor 0x6b6f00[victim + 6 attacker] and hit source
    /// `A+0x2a0` for the recoil init (None for a knock out of the hands: no source, factor 1).
    reaction_launch: Option<(f32, Vec3)>,
    /// Climb (state 3, tf_core::climb): wall data, the running state, abilities and speeds.
    pub wall: tf_core::climb::Wall,
    pub climb: Option<tf_core::climb::Climb>,
    pub can_climb: bool,
    pub climb_over: bool,
    pub climb_speeds: tf_core::climb::Speeds,
    pub climb_stats: ClimbStats,
    /// GameCamera climb writes this tick for the camera host: bit 0 climb attach (mode 1), bit 1
    /// vault start (`G+0x2ac & 0x100`), bit 2 the off-wall landing (mode 4 when non-zero).
    pub camera_climb: u8,
    /// Vault mover run (0x447ca0 split, stepped as the root callback 0x424290): `A+0x458..0x468`, `A+0x254`.
    vault: Option<tf_core::climb::VaultMotion>,
    /// Pose root offset of the vault, model space (lab frame): added to every pose that still carries the clip root
    /// (character::vault_root). It outlives `vault` by the tick that ends the climb.
    pub vault_pose: Option<Vec3>,
    /// Electrocute (LAB victim = the neutral target): victim state (0 / 0x16 / 0xf), its yaw,
    /// recoil commands issued, and the attacker's A+0x300 look point.
    pub electro_victim_state: u8,
    pub electro_victim_yaw: u16,
    pub electro_recoils: u32,
    /// Entry-tick lunges applied (COMB-22; skipped when the old clip's LOCKBEFORE gates the mover).
    pub electro_lunges: u32,
    /// Drop / throw releases found by the tick-head release tests 0x46d075 / 0x46cf87 (props.rs and npc.rs apply them).
    pub drop_release_due: bool,
    pub throw_release_due: bool,
    pub electro_look: Option<Vec3>,
    /// A+0x300 written this tick (consumed by the mover step, 0x406850); whether one was written last
    /// tick (the release tick sets the gravity bit again); whether the pulling state ignores the lab
    /// target body (LAB stand-in for the electrocute collision-ignore pair).
    pub pull: Option<Vec3>,
    pub pull_was_set: bool,
    pub pull_ignores_target: bool,
    /// Course-only world (no target / NPC spheres) for pull_ignores_target.
    pub bare_world: Option<tf_core::solver::StaticWorld>,
    /// DroneMig transform-fall hook 0x4534c0: ticks in phase 1 and the last body vertical speed.
    pub mig_fall_ticks: u32,
    pub mig_fall_speed: Option<f32>,
    /// Largest |A+0x300 - position| left after the solve during electrocute Main (gap closure check).
    pub electro_max_residual: f32,
    pub boom: Option<tf_core::specials::BoomRing>,
    /// Boom pulses (centre, radius) for combat.rs.
    pub boom_pulses: Vec<(Vec3, f32)>,
    /// Car-smoke timer A+0x4d0 and frame counter A+0x598 (actor-particle-slots.md 2.9): set only by the
    /// mission-module message SmokeCloud (hash 0x3d43f70b, 0x4eae10; FMT-4), here `smoke_cloud()` or
    /// TF_SMOKE_CLOUD=<seconds>; chunks started (CarSmokeCloud1 / 2).
    pub smoke_timer: f32,
    pub smoke_frame: u8,
    /// Single-layer engine model 0x42ecd0 state (AI cars, a player Brawl; AUD-4).
    pub engine_single: tf_core::audio::engine::Single,
    /// The global LCG 0x618540 as the car-burn hop reads it (fixed seed, LAB).
    pub burn_rng: Option<tf_core::audio::Lcg>,
    pub smoke_clouds: u32,
    smoke_env_applied: bool,
    pub special_entries: u32,
    pub booms: u32,
    pub combo_hits: [u32; 7],
    pub strafe_dodges: u32,
    last_melee_clip: String,
    /// TransformVehicleLand ability (def+0x1b8 & 0x40000).
    can_vehicle_land: bool,
    pub jump_stats: JumpStats,
}
/// Counted jump/physics outcomes for traces; nothing here is silently skipped.
#[derive(Default, Clone)]
pub struct JumpStats {
    pub impulses: usize,
    pub rejected_impulses: usize,
    pub falls: usize,
    pub landings: usize,
    /// Jump-init sound events (class slot 0x09; jump 0x453a40 / strafe jump 0x450620).
    pub jump_sounds: u32,
    pub lock_rejections: usize,
    /// In-flight requests that rebuilt the incoming record (0x535b20, ANIM-10).
    pub inflight_restarts: usize,
    /// Snap | force requests (A+0x1b28 = 5, ANIM-2): cut straight into the primary, restarting a primary group.
    pub snaps: usize,
    pub direct_plays: usize,
    pub pre_first_frames: usize,
    pub landing_cues: usize,
    pub profile_error: Option<String>,
    pub unsupported: Vec<String>,
    pub peak_foot: f32,
    /// Largest horizontal distance from the jump take-off point.
    pub peak_planar: f32,
    takeoff: Option<Vec3>,
}
#[test]
fn recoil_wall_ray_checks_clip_window_and_surface_inclination() {
    let mut state = Control::default();
    state.hit_wall_end_frame = 50.0;
    state.flyback_dir = Vec3::Z;
    let skip = |_, _, _| panic!("wall ray outside its window");
    for frame in [2.0, 50.0] {
        assert_eq!(state.recoil_wall_normal(true, "flybackinair", frame, skip), None);
    }
    assert_eq!(state.recoil_wall_normal(false, "flybackinair", 10.0, skip), None);
    let wall = [Vec3::new(-2.0, 2.0, 1.0), Vec3::new(2.0, 2.0, 1.0), Vec3::new(0.0, 4.0, 1.0)];
    let hit = |origin, dir, len| {
        assert_eq!((origin, dir, len), (3.0 * Vec3::Y, Vec3::Z, 2.0));
        super::shooting::ray_triangle(origin, dir, &wall)
    };
    for frame in [2.01, 49.99] {
        assert_eq!(state.recoil_wall_normal(true, "flybackinair", frame, hit), Some(Vec3::NEG_Z));
    }
    assert_eq!(state.recoil_wall_normal(true, "recoilhitwall", 51.0, hit), Some(Vec3::NEG_Z));
    for y in [-0.2_f32, 0.2] {
        let slope = Vec3::new(0.0, y, -(1.0 - y * y).sqrt());
        assert_eq!(state.recoil_wall_normal(true, "flybackinair", 10.0, |_, _, _| Some((1.0, slope))), None);
    }
}

#[test]
fn movement_hold_keeps_direction_and_expires_after_twelve_ticks() {
    let mut state = Control::default();
    let dt = 1.0 / 60.0;
    let half = Vec3::X * 0.5;
    let drift = Vec3::NEG_Z * (63.0 / 128.0);
    assert_eq!(state.held_movement(drift, dt), Vec3::ZERO);
    assert_eq!(state.held_movement(half, dt), half);
    assert_eq!(state.held_movement(drift, dt), half);
    // Changing direction rearms the timer. The f32 remainder is positive on tick 12.
    assert_eq!(state.held_movement(Vec3::Z, dt), Vec3::Z);
    for _ in 0..12 {
        assert_eq!(state.held_movement(Vec3::ZERO, dt), Vec3::Z);
    }
    assert_eq!(state.held_movement(Vec3::ZERO, dt), Vec3::ZERO);
}

impl Control {
    fn recoil_wall_normal(
        &self,
        has_clip: bool,
        group: &str,
        frame: f32,
        ray_hit: impl FnOnce(Vec3, Vec3, f32) -> Option<(f32, Vec3)>,
    ) -> Option<Vec3> {
        let in_window = group == "flybackinair" && frame > 2.0 && frame < self.hit_wall_end_frame;
        if !has_clip || !(in_window || group == "recoilhitwall") {
            return None;
        }
        let len = self.mover.map_or(2.0, |m| m.profile.radius.max(2.0));
        let (_, normal) = ray_hit(self.body_centre() + Vec3::Y * 3.0, self.flyback_dir, len)?;
        (normal.y.abs() < 0.2).then_some(normal)
    }

    /// Movement input persists for 0.2 seconds after dropping below half deflection.
    fn held_movement(&mut self, stick: Vec3, dt: f32) -> Vec3 {
        if self.loco_hold > 0.0 {
            self.loco_hold -= dt;
        }
        if stick.length_squared() < 0.25 {
            return if self.loco_hold <= 0.0 { Vec3::ZERO } else { self.loco_last };
        }
        self.loco_hold = 0.2;
        self.loco_last = stick;
        stick
    }

    /// Ground vehicle form as 0x438720 tests it: A+0x628 bit 18 (set from the first tick of robot -> vehicle,
    /// vehicleland and drive; cleared from the first tick of vehicle -> robot) and no air object.
    pub fn ground_vehicle_form(&self) -> bool {
        self.flight.is_none() && self.car.is_some() && matches!(self.phase.as_str(), "to_vehicle" | "vehicle_land" | "vehicle")
    }

    /// 0x437b30's choice: the vehicle body record while the actor is in vehicle form with its slot active.
    pub fn in_vehicle_record(&self) -> bool {
        (self.car.is_some() || self.flight.is_some()) && matches!(self.phase.as_str(), "vehicle_land" | "vehicle")
    }

    /// The current vehicle body's susceptibility bytes (H+0xa2).
    pub fn vehicle_body_bytes(&self) -> [u8; 6] {
        self.vehicle_susceptibility.unwrap_or_else(|| tf_core::damage::vehicle_body_susceptibility(!self.ai))
    }
}

impl Control {
    /// The mission-module message SmokeCloud=<seconds> (hash 0x3d43f70b, handler 0x4eae10 -> A+0x4d0): the host's
    /// way to make this character trail car smoke.
    pub fn smoke_cloud(&mut self, seconds: f32) {
        self.smoke_timer = seconds;
    }
    /// The static world changed: drop every copy of the old one.
    pub fn reset_worlds(&mut self) {
        self.world = None;
        self.bare_world = None;
        if self.car_world.is_some() {
            self.car_world = Some(std::sync::Arc::new(super::driving::LabCarWorld::course()));
        }
    }
    /// Puts the actor on its feet at a foot point, facing `heading` (radians about +Y, 0 = +Z).
    pub fn place(&mut self, foot: Vec3, heading: f32) {
        self.teleport = Some(foot);
        let units = (heading.rem_euclid(std::f32::consts::TAU) * (65536.0 / std::f32::consts::TAU)) as u32 as u16;
        self.heading_units = units;
        self.target_heading_units = units;
        self.heading = f32::from(units) * (std::f32::consts::TAU / 65536.0);
    }
    pub fn scale_factor(&self) -> f32 {
        self.scale
    }
    /// For a host that drives the vehicle form itself: the ground car on `ground` (the point under it), turned
    /// (identity = facing +Z, upright) and moving at `velocity`. A jet or helicopter goes to `ground` itself, the
    /// place its state reports. False when he has no vehicle form.
    pub fn carry_vehicle(&mut self, ground: Vec3, rotation: Quat, velocity: Vec3) -> bool {
        if self.phase != "vehicle" { return false }
        if let Some((spec, mut air)) = self.flight {
            // Shot down: the wreck falls by itself.
            if self.air_crash.is_some() { return true }
            let mirror = super::driving::mirror;
            let (up, forward) = (mirror(rotation * Vec3::Y), mirror(rotation * Vec3::Z));
            let right = up.cross(forward);
            let o = self.vehicle_offset;
            air.position = mirror(ground) - right * o.x - up * o.y - forward * o.z;
            air.previous_position = air.position;
            air.velocity = mirror(velocity);
            air.last_velocity = air.velocity;
            air.speed = velocity.length();
            air.heading = forward.with_y(0.0).normalize_or(air.heading);
            air.forward = air.heading;
            air.right = Vec3::Y.cross(air.heading);
            air.target_y = air.position.y;
            (air.pitch, air.bank, air.pitch_target, air.bank_target, air.boosting) = (0.0, 0.0, 0.0, 0.0, false);
            let p = air.position;
            let hull = [right.x, right.y, right.z, 0.0, up.x, up.y, up.z, 0.0, forward.x, forward.y, forward.z, 0.0, p.x, p.y, p.z, 1.0];
            let (turn, origin, heading) = super::driving::placement(&hull, o);
            (self.position, self.heading, self.car_rotation) = (origin, heading, Some(turn));
            self.air_body = Some(mirror(p));
            self.flight = Some((spec, air));
            self.host_flies = 4;
            return true;
        }
        let (Some(mut sim), Some(world)) = (self.car.take(), self.car_world.clone()) else { return false };
        let mirror = super::driving::mirror;
        // The reset finds the height of the resting body over its ground.
        let ahead = rotation * Vec3::Z;
        let level = super::driving::spawn_root(ground, ahead.x.atan2(ahead.z), 0.0);
        sim.upright_reset::<tf_core::car::F24>(world.as_ref(), &level);
        let rest = (sim.car.root[13] - level[13]).clamp(0.0, 1.5);
        let (up, forward) = (mirror(rotation * Vec3::Y), mirror(ahead));
        let right = up.cross(forward);
        let p = mirror(ground) + up * rest;
        let root = [right.x, right.y, right.z, 0.0, up.x, up.y, up.z, 0.0, forward.x, forward.y, forward.z, 0.0, p.x, p.y, p.z, 1.0];
        sim.car.carry(&root, mirror(velocity).to_array());
        let (turn, origin, heading) = super::driving::model_placement(&sim, self.vehicle_offset);
        self.position = origin;
        self.heading = heading;
        self.car_rotation = Some(turn);
        self.car = Some(sim);
        self.host_drives = true;
        true
    }
    pub fn jump_dump(&self) -> serde_json::Value {
        let s = &self.jump_stats;
        serde_json::json!({
            "state": self.jump.map(|j| format!("{:?}", j.state)),
            "airborne": self.jump.map(|j| j.airborne),
            "permissions": self.jump.map(|j| j.permissions),
            "requested_group": self.jump.and_then(|j| j.requested_group),
            "foot": self.mover.map(|m| m.foot().to_array()),
            "velocity": self.mover.map(|m| m.velocity.to_array()),
            "flags": self.mover.map(|m| m.flag_bits()),
            "support_counter": self.mover.map(|m| m.support.missed_contacts),
            "profile": self.mover.map(|m| [m.profile.radius, m.profile.half_segment, m.profile.center_offset]),
            "jump_power": self.jump_definition.jump_power,
            "can_jump": self.jump_definition.can_jump,
            "can_fall": self.jump_definition.can_fall,
            "impulses": s.impulses, "rejected_impulses": s.rejected_impulses, "falls": s.falls,
            "landings": s.landings, "landing_cues": s.landing_cues, "launch_landings": self.launch_landings, "lock_rejections": s.lock_rejections,
            "direct_plays": s.direct_plays, "pre_first_frames": s.pre_first_frames, "snaps": s.snaps,
            "collision_window": {"merged": self.collision_merged, "refunds": self.collision_refunds, "ticks": self.collision_window.0},
            "profile_error": s.profile_error, "unsupported": s.unsupported,
            "peak_foot": s.peak_foot, "peak_planar": s.peak_planar,
            "flight": self.flight.map(|(spec, a)| serde_json::json!({
                "type": spec.native_type, "position": a.position.to_array(), "velocity": a.velocity.to_array(),
                "speed": a.velocity.length(), "forward_speed": a.velocity.dot(a.heading), "boosting": a.boosting,
                "pitch": a.pitch, "bank": a.bank, "scope": "native air frame (bit-exact replay, tf-tool flight-suite); LAB host keeps P/V between frames"})),
            "world": "Native solver port on the synthetic lab course (course.rs)",
            "stuck": self.extras.stuck,
            "approximate_contacts": self.solver_stats.approximate_contacts,
            "dynamic_hits": self.solver_stats.dynamic_hits,
            "smoke_clouds": self.smoke_clouds,
            "dynamic_candidates": self.dynamic_shapes.len(),
            "base_permissions": format!("{:#x} (actor setup 0x47233f, Observed)", tf_core::ai::BASE_PERMISSIONS),
        })
    }
}
const JUMP_GROUPS: [&str; 3] = ["jump_launch", "jump_cycle", "jump_land"];
fn group_name(id: u16) -> Result<&'static str, String> {
    match id {
        tf_core::jump::GROUP_JUMP_LAUNCH => Ok("jump_launch"),
        tf_core::jump::GROUP_JUMP_CYCLE => Ok("jump_cycle"),
        tf_core::jump::GROUP_JUMP_LAND => Ok("jump_land"),
        tf_core::jump::GROUP_JUMP_SLAM => Ok("jump_slam"),
        tf_core::jump::GROUP_JUMP_SLAM_LAND => Ok("jump_slam_land"),
        tf_core::jump::GROUP_JUMP_SLAM_FALL => Ok("jump_slam_fall"),
        tf_core::jump::GROUP_STRAFEJUMP_ENTER => Ok("strafejump_enter"),
        tf_core::jump::GROUP_STRAFEJUMP_FALL => Ok("strafejump_fall"),
        tf_core::jump::GROUP_STRAFEJUMP_LAND => Ok("strafejump_land"),
        other => Err(format!("Unmapped animation group id {other}")),
    }
}
/// Native lock check for a request against the settled primary clip. Lock rejection
/// keeps the request pending (the caller retries next tick). Activation directives
/// outside the implemented subset fall back to a counted direct play.
fn lock_permits(preview: &mut Preview, group: &str, stats: &mut JumpStats) -> Result<Option<(f32, Option<usize>)>, String> {
    use tf_core::activation::{Active, Decision, decide};
    let (Some(entry), Some(clip)) = (preview.entry_index, preview.clip.as_ref()) else {
        return Ok(Some((1.0, None)));
    };
    let active = Active {
        entry,
        external_frame: preview.clip_frame + 1.0,
        endpoint: clip.original_frame_count as f32 + f32::from(clip.first_frame),
        completions: i32::from(preview.completed),
    };
    match decide(&preview.entries, active, group, 0) {
        Ok(Decision::RejectedLock { hold, .. }) => {
            // NEXTANIM ... HOLD (Barricade spin_hook_idle <-> walk, LOCKBEFORE 1.0): flag 2 is set before the lock test
            // (0x535b20), so the cycling primary clamps at its end and the request is taken at the cycle end (ANIM-2).
            if hold {
                preview.set_hold_flag();
            }
            stats.lock_rejections += 1;
            Ok(None)
        }
        Ok(Decision::Unchanged) => Ok(None),
        Ok(Decision::Accepted(plan)) => Ok(Some((plan.start_external_frame, Some(plan.destination_entry)))),
        Err(reason) => {
            if !stats.unsupported.contains(&reason) {
                stats.unsupported.push(reason);
            }
            // Never skip the lock when a record is only partly supported (ANIM-2): the outgoing entry's LOCKBEFORE
            // still decides acceptance, then the request falls back.
            let lock = preview.entries[entry].lock_before;
            if lock > 0.0 {
                let position = if lock <= 1.0 { active.external_frame / active.endpoint } else { active.external_frame };
                if position < lock {
                    stats.lock_rejections += 1;
                    return Ok(None);
                }
            }
            Ok(Some((1.0, None)))
        }
    }
}
/// A request while a blend is in flight (activation 0x535b20, ANIM-10) [Observed]: the NEXTANIM record is looked up
/// on the outgoing (primary) entry, but the lock is tested on the **dominant** record - the outgoing one while the
/// weight is <= 0.5, the incoming one after - with the matched record's LOCKBEFORE when it has one, else that
/// record's own lock; then the ordinary test on the outgoing record. An accepted request whose destination is the
/// incoming group again rebuilds the incoming record (the native compares the requested id, before the GROUP
/// redirect). So a robot asking idle every tick while punchcombo1 -> punchcombo1out blends (NEXTANIM idle GROUP
/// out) restarts the out clip until the weight passes 0.5, then the out clip's own NEXTANIM idle LOCKBEFORE 1.0
/// holds it to its end (live Barricade: out ends 0.705 s after the attack, not 0.567 s).
/// Returns Some(handled) when this path decided the request, None to fall through to the ordinary path.
fn in_flight_request(preview: &mut Preview, group: &str, stats: &mut JumpStats) -> Result<Option<bool>, String> {
    use tf_core::activation::{Active, Decision, decide};
    let Some((current, incoming, weight)) = preview.in_flight() else {
        return Ok(None);
    };
    let same = |i: usize| preview.entries.get(i).is_some_and(|e| e.group.eq_ignore_ascii_case(group));
    if same(incoming.entry) || same(current.entry) {
        return Ok(None);
    }
    let endpoint = |c: &tf_core::crossfade::Clock| c.original_frames as f32 + f32::from(c.first_frame);
    let active = Active {
        entry: current.entry,
        external_frame: current.frame + 1.0,
        endpoint: endpoint(&current),
        completions: i32::from(current.completed),
    };
    // Flag 2 skips decide's own lock: the native in-flight lock is the dominant record's, tested below.
    let plan = match decide(&preview.entries, active, group, 2) {
        Ok(Decision::Accepted(plan)) => plan,
        _ => return Ok(None),
    };
    let matched = plan
        .matched_transition
        .map(|i| preview.entries[current.entry].next_anims[i].lock_before)
        .filter(|l| *l >= 0.0);
    let locked = |clock: &tf_core::crossfade::Clock| {
        let lock = matched.unwrap_or(preview.entries[clock.entry].lock_before);
        if lock <= 0.0 {
            return false;
        }
        let frame = clock.frame + 1.0;
        let position = if lock <= 1.0 { frame / endpoint(clock) } else { frame };
        position < lock
    };
    let dominant = if weight <= 0.5 { &current } else { &incoming };
    if locked(dominant) || locked(&current) {
        stats.lock_rejections += 1;
        return Ok(Some(false));
    }
    if plan.destination_entry != incoming.entry {
        return Ok(None);
    }
    preview.restart_incoming((plan.start_external_frame - 1.0).max(-1.0));
    stats.inflight_restarts += 1;
    Ok(Some(true))
}
fn submit_group(
    lib: &Library,
    source: &Source,
    preview: &mut Preview,
    group: &str,
    stats: &mut JumpStats,
) -> Result<(), String> {
    if in_flight_request(preview, group, stats)?.is_some() {
        return Ok(());
    }
    if preview.clip_name.eq_ignore_ascii_case(group) {
        return Ok(());
    }
    let Some((start, destination)) = lock_permits(preview, group, stats)? else {
        return Ok(());
    };
    let index = match destination {
        Some(i) => i,
        None => preview
            .entries
            .iter()
            .position(|e| e.group.eq_ignore_ascii_case(group))
            .ok_or_else(|| format!("Animation group {group} missing"))?,
    };
    // Native crossfade into the accepted request (ANIM-1) from the policy's start frame; direct cuts (start-frame
    // directives, NEXTANIM matches, reverse rates) are counted.
    if start < 1.0 {
        stats.pre_first_frames += 1;
    }
    let blended = super::character::blend_into(&source.0, super::selected(lib), index, (start - 1.0).max(-1.0), preview, false)?;
    if !blended {
        stats.direct_plays += 1;
    }
    preview.playing = true;
    Ok(())
}
fn sync_profile(state: &mut Control, preview: &Preview) -> Result<(), String> {
    let entry = preview
        .entry_index
        .map(|i| &preview.entries[i])
        .ok_or("No active animation entry for TERRINFO")?;
    let profile = match tf_core::mover::Profile::resize_in_game(
        entry.terrain[0] * state.actor_scale,
        entry.terrain[1],
        tf_core::mover::DEFAULT_MARGIN,
    ) {
        Ok(p) => {
            state.last_profile = Some(p);
            p
        }
        Err(e) => {
            let error = format!("{e}: TERRINFO {:?} x SCALE {}", entry.terrain, state.actor_scale);
            // LAB: an entry without a usable TERRINFO (e.g. a transform config with no file-level
            // TERRINFO, R - 0.31 < 0) keeps the last valid capsule; the native resize with a
            // negative radius is untraced. Still reported as a profile error.
            match state.last_profile {
                Some(p) => {
                    if state.jump_stats.profile_error.is_none() {
                        state.jump_stats.profile_error = Some(format!("{error} (kept the previous capsule)"));
                    }
                    p
                }
                None => return Err(error),
            }
        }
    };
    match &mut state.mover {
        Some(m) if m.profile != profile => {
            // Resize 0x416b80 (MOVE-6) [Observed]: the capsule is rebuilt and the body moved by the change of the
            // centre offset (c+0x1f0) with its Y clamped at 0 (0x416d02): a growing capsule rises with the foot
            // fixed, a shrinking one keeps its centre (the foot lifts and the next steps drop it).
            let delta = (f64::from(profile.center_offset) - f64::from(m.profile.center_offset)).max(0.0);
            *m = tf_core::mover::Controller { profile, ..*m };
            m.position.y = (f64::from(m.position.y) + delta) as f32;
        }
        Some(_) => {}
        None => {
            state.follow_centre = None;
            let mut controller = tf_core::mover::Controller::new(profile, state.position);
            if let Some(v) = state.carry_velocity.take() {
                controller.velocity = v;
                controller.body_velocity = v;
            }
            state.mover = Some(controller);
        }
    }
    Ok(())
}
#[derive(Clone, Copy)]
pub struct Family {
    pub robot: usize,
    pub vehicle: usize,
    pub transition: usize,
    /// True when a PORT EXTENSION alias repaired an unresolvable source DEPENDS name.
    pub port_extension: bool,
}
/// PORT EXTENSION (not original behaviour): Ratchet_Transform's source DEPENDS lines name
/// `Rachet`/`RachetCar`, which match no definition, so the original cannot pair its forms.
/// Applied only when the source name itself resolves to nothing; reported on the family.
const DEPENDS_ALIASES: [(&str, &str); 2] = [("rachet", "ratchet"), ("rachetcar", "ratchetcar")];
fn record(lib: &Library, index: usize) -> &tf_source::catalog::CharacterRecord {
    &lib.catalog.characters[lib.candidates[index]]
}
fn numeric(c: &tf_source::catalog::CharacterRecord, key: &str) -> Result<f32, String> {
    c.tuning
        .get(key)
        .and_then(|v| v.first())
        .ok_or_else(|| format!("No source {key} for {}", c.name))?
        .parse()
        .map_err(|_| format!("Invalid {key}"))
}
pub fn family(lib: &Library, selection: usize) -> Result<Option<Family>, String> {
    let mut found = Vec::new();
    for (index, raw) in lib.candidates.iter().enumerate() {
        let c = &lib.catalog.characters[*raw];
        let has_transform = c.directives.iter().any(|r| {
            r.directive.key.eq_ignore_ascii_case("ANIMGROUP")
                && r.directive
                    .arguments
                    .first()
                    .is_some_and(|v| v.eq_ignore_ascii_case("transformfromrobot"))
        });
        if !has_transform {
            continue;
        }
        let names = c
            .directives
            .iter()
            .filter(|r| r.directive.key.eq_ignore_ascii_case("DEPENDS"))
            .flat_map(|r| r.directive.arguments.iter())
            .collect::<Vec<_>>();
        if names.len() > 4 {
            return Err(format!("Source dependency slot limit exceeded: {}", c.name));
        }
        let resolve = |name: &str| {
            lib.candidates.iter().position(|j| {
                lib.catalog.characters[*j]
                    .config
                    .eq_ignore_ascii_case(&format!("chars\\{name}.cfg"))
            })
        };
        let mut port_extension = false;
        let depends = names
            .into_iter()
            .filter_map(|name| {
                resolve(name).or_else(|| {
                    let alias = DEPENDS_ALIASES
                        .iter()
                        .find(|(from, _)| name.eq_ignore_ascii_case(from))?;
                    port_extension = true;
                    resolve(alias.1)
                })
            })
            .collect::<Vec<_>>();
        if depends.len() != 2 || (!depends.contains(&selection) && selection != index) {
            continue;
        }
        // Robot form: the dependency with ordinary walk tuning; failing that (Ratchet has
        // no locomotion tuning), the one whose OBJECT is a robot model.
        let robot = depends
            .iter()
            .copied()
            .find(|i| record(lib, *i).tuning.contains_key("AnimControl.WalkSpeed"))
            .or_else(|| {
                depends.iter().copied().find(|i| {
                    record(lib, *i)
                        .object
                        .as_deref()
                        .is_some_and(|o| o.to_ascii_lowercase().starts_with("robot"))
                })
            });
        if let Some(robot) = robot {
            let vehicle = *depends.iter().find(|i| **i != robot).unwrap();
            found.push(Family {
                robot,
                vehicle,
                transition: index,
                port_extension,
            });
        }
    }
    if found.len() > 1 {
        return Err("Ambiguous source form dependencies".into());
    }
    Ok(found.first().copied())
}
/// Robot -> vehicle transfer (0x46e4a0), run when the transform STARTS: the vehicle (air form or
/// ground car) is created at the actor with the transform dash and simulated from then on.
/// 0x4170f0: the share of the gap to the body the actor position closes per frame, whatever the frame time
/// (0x68e42c; suburbs1: 1336 samples, median 0.5998) [Observed].
const FOLLOW: f32 = 0.6;

/// Post-physics position sync 0x447660.
fn follow_body(state: &mut Control) {
    let Some(m) = state.mover else { return };
    let offset = m.position - m.foot();
    let from = state.follow_centre.unwrap_or(state.position + offset);
    let centre = from + (m.position - from) * FOLLOW;
    state.follow_centre = Some(centre);
    state.position = centre - offset;
}

fn enter_vehicle(state: &mut Control, lib: &Library, vehicle: usize, dt: f32) {
    // Robot -> air form: native transfer adds the transform dash to robot momentum.
    let vehicle_name = record(lib, vehicle).name.clone();
    // The air frame runs in the native (D3D) frame; positions and directions are mirrored at
    // the boundary like the car's.
    let mirror = super::driving::mirror;
    state.flight = tf_core::flight::for_vehicle(&vehicle_name).map(|spec| {
        let forward = Vec3::new(state.heading.sin(), 0.0, state.heading.cos());
        let velocity = state.mover.map(|m| m.velocity).unwrap_or(Vec3::ZERO);
        (spec, tf_core::flight::AirState::activate(&spec, mirror(state.position), mirror(velocity), mirror(forward)))
    });
    state.flight_pitch = -5.0;
    state.air_body = None;
    // VehicleOffset (actor+0x20 = robot definition +0x340) applies to ground and air bodies alike.
    let family_robot = state.family.map(|f| f.robot).unwrap_or(vehicle);
    let robot_definition = record(lib, family_robot);
    let directive = |key: &str| {
        robot_definition
            .directives
            .iter()
            .rev()
            .find_map(|r| {
                let d = &r.directive;
                (d.key.eq_ignore_ascii_case(key) && d.arguments.len() >= 3).then(|| {
                    Vec3::from_array([0, 1, 2].map(|k| tf_core::anim_config::number(&d.arguments[k]).unwrap_or(0.0)))
                })
            })
            .unwrap_or(Vec3::ZERO)
    };
    state.vehicle_offset = directive("VehicleOffset");
    let s = robot_definition
        .tuning
        .get("SCALE")
        .and_then(|v| v.first())
        .and_then(|v| tf_core::anim_config::number(v).ok())
        .unwrap_or(1.0);
    let t = directive("TransformOffset");
    state.transform_offset = Vec3::new(-s * t.x, s * t.y, -s * t.z);
    if state.flight.is_none() {
        // Robot -> ground car (0x46e4a0): placed at the actor, body velocity =
        // 15 * forward + (0, 5, 0) + robot velocity with vy >= -7 (native frame).
        let native_type = tf_core::vehicle_dress::for_vehicle(&vehicle_name).map(|d| d.native_type);
        if let Some(setup) = native_type.and_then(tf_core::car::setup) {
            let robot_record = record(lib, family_robot);
            if state.car_world.is_none() {
                state.car_world = Some(std::sync::Arc::new(super::driving::LabCarWorld::course()));
            }
            // Placed on the ground under the actor (upright reset 0x42e370 -> 0x654b10 -> 0x654670).
            let root = super::driving::spawn_root(state.position, state.heading, 0.0);
            let car = tf_core::car::Car::new::<tf_core::car::F24>(setup, root);
            let mut robot = super::driving::mirror(state.mover.map(|m| m.velocity).unwrap_or(Vec3::ZERO));
            robot.y = robot.y.max(-7.0);
            let slot = tf_core::car::character_slot(&robot_record.name, false);
            state.car_type = setup.native_type;
            let mut sim = tf_core::car::CarSim::new(car, tf_core::car::profile_for_slot(slot));
            if let Some(world) = state.car_world.clone() {
                sim.upright_reset::<tf_core::car::F24>(world.as_ref(), &root);
                let r = &sim.car.root;
                let forward = Vec3::new(r[8], r[9], r[10]);
                sim.car.body.velocity = (forward * 15.0 + Vec3::new(0.0, 5.0, 0.0) + robot).to_array();
                // The transfer comes after the vehicle update: this tick the car only takes the world step.
                let n = car_frames();
                for _ in 0..n {
                    sim.physics::<tf_core::car::F24>(world.as_ref(), dt / n as f32);
                }
            }
            let (rotation, origin, heading) = super::driving::model_placement(&sim, state.transform_offset);
            state.position = origin;
            state.heading = heading;
            state.car_rotation = Some(rotation);
            state.car = Some(Box::new(sim));
            state.car_pushes.clear();
            if state.ai {
                // AI cars are not player-driven (no nitro, no launch override).
                if let Some(sim) = state.car.as_mut() {
                    sim.player = false;
                }
            }
            // Player activation 0x444690: the nitro fuel used comes back from the HUD value, and the car's physics
            // shape gets flag 0x08 (0x653250(1): the box-triangle pre-test 0x63a530; AI cars get 0x653250(0)).
            if !state.ai {
                let used = state.nitro_meter.seed_used();
                if let Some(sim) = state.car.as_mut() {
                    sim.nitro.used = used;
                    sim.car.continuous_shape = true;
                }
            }
            state.car_globals = default();
        }
    }
    // The robot body is disabled while the vehicle is active.
    state.mover = None;
    state.extras = default();
}

/// A request with flags 5 = snap | force (A+0x1b28; animation-controller.md "ANIM-2 request flags per call site")
/// [Observed]: activation 0x535b20 skips the blend and the LOCKBEFORE test (0x535c86 -> 0x5362a8), clears the
/// incoming record and writes the entry straight into the primary at native frame 1, restarting a group that is
/// already primary. A group the model lacks is a clip-less request (nothing plays).
fn snap(lib: &Library, source: &Source, preview: &mut Preview, group: &str, stats: &mut JumpStats) -> Result<(), String> {
    let Some(index) = preview.entries.iter().position(|e| e.group.eq_ignore_ascii_case(group)) else { return Ok(()) };
    super::character::load_entry(&source.0, super::selected(lib), index, preview)?;
    preview.playing = true;
    stats.snaps += 1;
    Ok(())
}

fn play(lib: &Library, source: &Source, preview: &mut Preview, group: &str) -> Result<(), String> {
    // Native crossfade into the requested clip (ANIM-1), direct restart for the clip already playing.
    super::character::play_request(&source.0, super::selected(lib), group, preview)?;
    preview.playing = true;
    Ok(())
}
pub fn control(
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time>,
    mut state: ResMut<Control>,
    mut lib: ResMut<Library>,
    source: Res<Source>,
    mut preview: ResMut<Preview>,
    cameras: Query<&Transform, With<LabCamera>>,
    native: Option<Res<super::camera::Native>>,
    pad: Option<Res<super::pad::Pad>>,
    mut props: Option<ResMut<super::props::Props>>,
) {
    let pad_stick = pad.as_ref().and_then(|p| p.stick());
    // The raw left stick while a pad (or the native keyboard set) is present, zero included: state 0's
    // release hold reads it every tick.
    let pad_raw = pad.as_ref().filter(|p| p.present).map(|p| p.left);
    let native_camera = native.is_some_and(|n| n.0);
    state.aim_mode = false;
    if state.strafe.is_some() || !matches!(state.phase.as_str(), "robot" | "jump" | "fall") {
        // The release hold C+0x60 belongs to the state-0 controller, which is built anew on every entry: a stick
        // direction from before a transform, a pickup or a strafe never carries into it.
        state.loco_hold = 0.0;
    }
    let result = (|| -> Result<(), String> {
        if keys.just_pressed(KeyCode::Tab) || std::mem::take(&mut state.toggle) {
            if state.enabled {
                state.enabled = false;
                state.phase = "inspection".into();
                return Ok(());
            }
            state.family = family(&lib, lib.selected)?;
            let robot = state.family.map(|f| f.robot).unwrap_or(lib.selected);
            let c = record(&lib, robot);
            let ability = |name: &str| c.abilities.iter().any(|v| v.eq_ignore_ascii_case(name));
            state.can_run = ability("Run");
            state.can_transform = ability("Transform");
            state.can_punch = ability("Punch");
            state.can_kick = ability("Kick");
            state.can_shoot = ability("Shoot");
            state.can_strafe = ability("Strafe");
            state.can_skid = ability("TransformSkid");
            state.ability_bits = c.abilities.iter().map(|n| ability_bit(n)).fold(0, |a, b| a | b);
            state.recoil_types = c
                .directives
                .iter()
                .rev()
                .find(|r| r.directive.key.eq_ignore_ascii_case("RecoilTypes"))
                .map(|r| {
                    let v = |k: usize| r.directive.arguments.get(k).and_then(|a| a.parse::<i32>().ok()).unwrap_or(k as i32).clamp(0, 5);
                    [v(0), v(1), v(2), v(3), v(4)]
                })
                .unwrap_or([0, 1, 2, 3, 4]);
            state.roll_times = numeric(c, "SetDodgeStartRollTime").ok().zip(numeric(c, "SetDodgeEndRollTime").ok());
            let directive = |key: &str| {
                c.directives
                    .iter()
                    .rev()
                    .find(|r| r.directive.key.eq_ignore_ascii_case(key))
                    .and_then(|r| r.directive.arguments.first())
                    .and_then(|v| tf_core::anim_config::number(v).ok())
            };
            state.flyback_force = directive("FLYBACKFORCE").unwrap_or(0.0);
            state.abilities = c.abilities.clone();
            state.fire_rate = directive("FIRERATE").unwrap_or(1.0);
            // Fallbacks below are the definition constructor 0x424e30 defaults (actor-states.md "Definition defaults").
            state.block_chance = numeric(c, "AnimControl.BlockChance").unwrap_or(0.5);
            state.body_radius = numeric(c, "RADIUS").unwrap_or(1.0) * numeric(c, "SCALE").unwrap_or(1.0);
            state.view_distance = directive("VIEWDISTANCE").unwrap_or(100.0);
            state.pickup_bias = c.tuning.get("AnimControl.PickupBias").and_then(|v| v.first()).map_or(0.5, |v| match v.to_ascii_lowercase().as_str() {
                "never" => -100000.0,
                "always" => 100000.0,
                other => tf_core::anim_config::number(other).unwrap_or(0.0),
            });
            state.flyback_up = directive("FLYBACKUPFORCE");
            state.land_on_feet = ability("FlyBackLandOnFeet");
            // Specials in dispatcher priority (#7 0x40000 flail, #8 charge, sonic boom).
            state.special_kinds = [
                ("SpecialFlail", "flail"),
                ("SpecialFlameAttack", "flame"),
                ("SpecialCharge", "charge"),
                ("SpecialSonicBoom", "sonic"),
                ("SpecialShootLikeAMadMan", "mad_man"),
                ("SpecialMegatronFlame", "megatron_flame"),
                ("CanElectrocute", "electrocute"),
            ]
                .into_iter()
                .filter(|(n, _)| ability(n))
                .map(|(_, k)| k)
                .collect();
            state.special_speeds = [
                numeric(c, "AnimControl.SpecialFlailSpeed").unwrap_or(50.0),
                numeric(c, "AnimControl.SpecialChargeSpeed").unwrap_or(50.0),
            ];
            // Damage victim: ENERGY rounded up to 100s, size class by name, RecoilTypes.
            let energy = c.tuning.get("ENERGY").and_then(|v| v.first()).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(1500.0);
            let mut victim = tf_core::damage::Victim::new(energy, tf_core::damage::size_class(&c.name), !state.ai, state.recoil_types.map(|t| t.clamp(0, 5) as u8));
            victim.category = tf_core::ai::category(&c.name);
            state.category = victim.category;
            state.character_name = c.name.clone();
            state.shake_scale = tf_core::camera_shake::actor_scale(&c.name);
            state.hit_wall_end_frame = numeric(c, "AnimControl.RecoilHitWallEndFrame").unwrap_or(50.0);
            state.hit_wall_interrupt_frame = numeric(c, "AnimControl.HitWallInterruptFrame").unwrap_or(80.0);
            // Last definition wins (included shared attribs first, the character's own rows after).
            let key = |name: &str| c.directives.iter().rev().find(|r| r.directive.key.eq_ignore_ascii_case(name)).and_then(|r| r.directive.arguments.first().cloned());
            state.death_vfx = key("DeathVFX").map(|v| (v, key("DeathVFXTime").and_then(|t| tf_core::anim_config::number(&t).ok()).unwrap_or(0.0)));
            state.death_vfx_done = false;
            // PickupSpawn rows in config order (shared attribs first), at most 5 (parser 0x40abe0).
            state.pickup_rows = c
                .directives
                .iter()
                .filter(|r| r.directive.key.eq_ignore_ascii_case("PickupSpawn"))
                .filter_map(|r| match tf_core::energon::parse_row(&r.directive.arguments) {
                    Ok(row) => Some(row),
                    Err(e) => {
                        eprintln!("PickupSpawn row of {} refused: {e}", c.name);
                        None
                    }
                })
                .take(5)
                .collect();
            state.susceptibility = tf_core::shield::ACTOR_SUSCEPTIBILITY;
            state.vehicle_susceptibility = None;
            // AI spawn init 0x43ae00 / 0x40e2a0 (boss-filters.md 1.4): boss state and susceptibility.
            if state.ai {
                let c = victim.category;
                victim.boss.init(c);
                if let Some(b) = tf_core::boss::spawn_susceptibility(c) {
                    state.susceptibility = b;
                }
            }
            state.victim = Some(victim);
            {
                let values: Option<Vec<f32>> = c
                    .directives
                    .iter()
                    .find(|r| r.directive.key.eq_ignore_ascii_case("RECOILRUNOVERVELOCITIES"))
                    .map(|r| r.directive.arguments.clone())
                    .or_else(|| c.tuning.iter().find(|(k, _)| k.eq_ignore_ascii_case("RECOILRUNOVERVELOCITIES")).map(|(_, v)| v.clone()))
                    .map(|a| a.iter().filter_map(|v| tf_core::anim_config::number(v).ok()).collect());
                state.runover_default = values.as_ref().is_none_or(|v| v.len() < 5);
                let mph = values.filter(|v| v.len() >= 5).unwrap_or_else(|| vec![0.0, 15.0, 25.0, 40.0, 200.0]); // constructor 0x42509c..: 0 / 6.704 / 11.174 / 17.878 / 89.389 u/s
                for (k, v) in mph.iter().take(5).enumerate() {
                    state.runover[k] = v.clamp(0.0, 500.0) * 0.446_944_4;
                }
            }
            state.impact_velocity = c
                .directives
                .iter()
                .filter(|r| r.directive.key.eq_ignore_ascii_case("IMPACTVELOCITY"))
                .filter_map(|r| {
                    let a = &r.directive.arguments;
                    let id = tf_core::damage::impact_id(a.first()?)?;
                    let n = |i: usize| a.get(i).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(0.0);
                    Some((id, (n(1), n(2))))
                })
                .collect();
            if state.impacts.is_empty() {
                let bytes = source.0.read("impacttypes.cfg").map_err(|e| format!("{e:#}"))?;
                let text = std::str::from_utf8(&bytes).map_err(|e| e.to_string())?;
                state.impacts = tf_core::damage::parse_impacts(&tf_core::directives(text))?;
            }
            state.damage_stats = default();
            state.pending_hit = None;
            state.death_finished = false;
            // SIDE (def+0x28: AUTOBOT 0, DECEPTICON 1) and SIZE (def+0x2c: SMALL 0, MEDIUM 1, LARGE 2).
            let word = |k: &str| {
                c.directives
                    .iter()
                    .rev()
                    .find(|r| r.directive.key.eq_ignore_ascii_case(k))
                    .and_then(|r| r.directive.arguments.first())
                    .map(|v| v.to_ascii_uppercase())
            };
            state.side_decepticon = word("SIDE").as_deref() == Some("DECEPTICON");
            state.size_large = word("SIZE").as_deref() == Some("LARGE");
            state.sound_seen = [0; 7];
            state.sound_slots = c
                .directives
                .iter()
                .filter(|r| r.directive.key.eq_ignore_ascii_case("SETSOUND") || r.directive.key.eq_ignore_ascii_case("ATTACHSOUND"))
                .filter_map(|r| {
                    let a = &r.directive.arguments;
                    let slot = a.first()?.to_ascii_uppercase();
                    let ok = matches!(slot.as_str(), "DIE" | "TRANSVEH" | "TRANSROB" | "UTILITY1" | "UTILITY2" | "UTILITY3" | "UTILITY4" | "UTILITY5");
                    ok.then(|| (slot, a.get(1).cloned().unwrap_or_default()))
                })
                .collect();
            state.pickup_abilities = [("PickupPole", tf_core::pickup::Kind::Pole), ("PickupBlock", tf_core::pickup::Kind::Block), ("PickupSmall", tf_core::pickup::Kind::Small)]
                .into_iter()
                .filter(|(n, _)| ability(n))
                .map(|(_, k)| k)
                .collect();
            state.pickup_speeds = [
                numeric(c, "AnimControl.PickupPoleSpeed").unwrap_or(5.0),
                numeric(c, "AnimControl.PickupBlockSpeed").unwrap_or(5.0),
                numeric(c, "AnimControl.PickupSmallSpeed").unwrap_or(5.0),
            ];
            state.throw_scale = numeric(c, "AnimControl.ThrowScale").unwrap_or(1.0);
            // def+0x14: the ctor default is 1000 (0x470827), the cfg key MASS overrides it (750 / 1500).
            state.mass = c.tuning.get("MASS").and_then(|v| v.first()).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(1000.0);
            let triple = |key: &str| -> Vec3 {
                c.tuning
                    .get(&format!("AnimControl.{key}"))
                    .map(|v| {
                        let n = |i: usize| v.get(i).and_then(|x| tf_core::anim_config::number(x).ok()).unwrap_or(0.0);
                        Vec3::new(n(0), n(1), n(2))
                    })
                    .unwrap_or(Vec3::ZERO)
            };
            state.drop_velocity = [triple("SmallDropObjectVelocity"), triple("PoleDropObjectVelocity"), triple("BlockDropObjectVelocity")];
            state.pickup = None;
            state.holding = false;
            state.carry_kind = None;
            state.pickup_stats = default();
            state.can_climb = ability("Climb");
            state.climb_over = ability("ClimbOver");
            state.climb_speeds = tf_core::climb::Speeds {
                up: numeric(c, "AnimControl.ClimbSpeedUp").unwrap_or(2.0),
                down: numeric(c, "AnimControl.ClimbSpeedDown").unwrap_or(2.0),
                lateral: numeric(c, "AnimControl.ClimbSpeedLateral").unwrap_or(2.0),
            };
            state.wall = default();
            state.climb = None;
            state.vault = None;
            state.vault_pose = None;
            state.climb_stats = default();
            state.special = None;
            state.special_cycle = 0;
            state.special_seen.clear();
            state.weapon_override = None;
            // Actor setup 0x47099d: A+0x588 = 5 (no slot).
            state.weapon_slot = tf_core::strafe::NO_SLOT;
            state.aim_pitch_units = 0;
            state.into_recover = ability("HasFlyBackIntoRecover");
            state.melee = None;
            state.block = None;
            state.counter = None;
            state.dodge = None;
            state.recoil = None;
            state.can_vehicle_land = ability("TransformVehicleLand");
            state.strafe = None;
            state.strafe_leave = false;
            state.strafe_was = false;
            state.aim_twist = default();
            state.strafe_timers = [0.0; 2];
            let optional = |key: &str, fallback: f32| numeric(c, key).unwrap_or(fallback);
            state.has_dig = c.directives.iter().any(|r| {
                r.directive.key.eq_ignore_ascii_case("ANIMGROUP")
                    && r.directive
                        .arguments
                        .first()
                        .is_some_and(|v| v.eq_ignore_ascii_case("digundergrounddivein"))
            });
            state.dig = default();
            // This synthetic flat floor deliberately supplies a numeric diggable
            // material class. It is a host test setting, not a source terrain import.
            state.dig_terrain = std::env::var("TF_DIG_TERRAIN")
                .unwrap_or_else(|_| "2".into())
                .parse()
                .map_err(|_| "Invalid TF_DIG_TERRAIN")?;
            state.walk = numeric(c, "AnimControl.WalkSpeed")?;
            state.run = numeric(c, "AnimControl.RunSpeed")?;
            state.actor_scale = numeric(c, "SCALE")?;
            state.strafe_speeds = [
                optional("AnimControl.StrafeForwardSpeed", 5.0),
                optional("AnimControl.StrafeBackwardSpeed", 5.0),
            ];
            let mut definition = tf_core::jump::JumpDefinition::default();
            for row in &c.directives {
                let d = &row.directive;
                let (key, value) = if d.key.eq_ignore_ascii_case("AnimControl") {
                    (d.arguments.first(), d.arguments.get(1))
                } else {
                    (Some(&d.key), d.arguments.first())
                };
                if let (Some(key), Some(value)) = (key, value) {
                    definition.apply(key, value)?;
                }
            }
            definition.can_jump = ability("Jump");
            definition.can_fall = ability("Fall");
            definition.jump_slam = ability("JumpSlam");
            definition.double_jump = ability("DoubleJump");
            definition.strafe_jump = ability("StrafeJump");
            state.jump_definition = definition;
            state.jump = Some(tf_core::jump::Actor::new(&definition));
            state.mover = None;
            state.extras = default();
            state.jump_stats = default();
            state.position = Vec3::ZERO;
            state.motion = default();
            state.root_history = default();
            state.root_displacement = Vec3::ZERO;
            let start = 0u16;
            let _ = native_camera;
            state.heading = f32::from(start) * (std::f32::consts::TAU / 65536.0);
            state.heading_units = start;
            state.target_heading_units = start;
            state.camera_origin = cameras.single().map_err(|_| "Missing camera")?.translation;
            state.enabled = true;
            state.phase = "robot".into();
            state.status = match super::level::active() {
                Some(l) => format!("Native Jump/Fall + ported native collision solver on {} (real collision meshes); native vehicle and flight physics", l.name),
                None => "Native Jump/Fall + ported native collision solver on the lab course; native vehicle and flight physics".into(),
            };
            state.scale = 0.0;
            lib.selected = robot;
            state.pending = Some("idle".into());
        }
        if !state.enabled || preview.selected != Some(lib.selected) {
            return Ok(());
        }
        if let Some(group) = state.pending.take() {
            // A group the current model's config does not define is a clip-less request (active,
            // progress 1): the current clip keeps playing.
            if std::mem::take(&mut state.pending_snap) {
                let mut stats = std::mem::take(&mut state.jump_stats);
                let result = snap(&lib, &source, &mut preview, &group, &mut stats);
                state.jump_stats = stats;
                result?;
            } else if preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(&group)) {
                play(&lib, &source, &mut preview, &group)?;
            }
            if matches!(state.phase.as_str(), "to_vehicle" | "to_robot") {
                // The clip starts on the tick of the body swap; the model switch cost the port that tick.
                super::character::advance_clip(&mut preview, time.delta_secs());
            }
        }
        if state.scale == 0.0 {
            state.scale = preview.display_scale;
        }
        if let Some(at) = state.teleport.take() {
            state.position = at;
            state.mover = None;
            state.extras = default();
            state.motion = default();
            let definition = state.jump_definition;
            state.jump = Some(tf_core::jump::Actor::new(&definition));
            state.jump_stats.peak_foot = at.y;
        }
        // Scorponok burrow loop 0x45547f (dig substate 5, underground): only on frames with live stick
        // input |stick|^2 >= 0.25 (the 0.2 s glide after release is silent); 0x9a veh_skorponok_floor.
        if state.has_dig && state.phase == "underground" {
            let wasd = [KeyCode::KeyW, KeyCode::KeyA, KeyCode::KeyS, KeyCode::KeyD].iter().any(|k| keys.pressed(*k));
            let mag2 = match (state.stick_override, pad_stick) {
                (Some((_, m)), _) => m * m,
                (None, Some(v)) => v.length_squared(),
                (None, None) => if wasd { 1.0 } else { 0.0 },
            };
            if mag2 >= 0.25 {
                let p = state.position;
                state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "actor".into(), position: p, volume_scale: 1.0, pitch_scale: 1.0, sfx: Some(0x9a) });
                state.burrow_sound_ticks += 1;
            }
        }
        // Emerge (jump-out) dusts: ScorpDiveDust when the clip progress crosses 0.1 and 0.3.
        if state.has_dig && state.phase == "dig_emerge" {
            let (before, now) = (state.dig_prev_ratio, preview.frame_ratio);
            for t in [0.1f32, 0.3] {
                if before < t && now >= t {
                    let heading = i32::from(state.heading_units.wrapping_add(0x8000));
                    let p = state.position;
                    state.particle_starts.push(Fx::burst("ScorpDiveDust", p).rotated([0x4000, heading, 0]));
                    state.decal_requests.push((p, 1.6));
                }
            }
            state.dig_prev_ratio = now;
        } else {
            state.dig_prev_ratio = 0.0;
        }
        if state.has_dig
            && (state.phase == "robot"
                || state.phase.starts_with("dig_")
                || state.phase == "underground")
        {
            use tf_core::dig::{DigPhase, GroundSample};
            let transform = keys.just_pressed(KeyCode::KeyT);
            let before = state.dig.phase;
            let grounded = state.mover.map_or(state.position.y == 0.0, |m| m.support.supported);
            let diggable = grounded && matches!(state.dig_terrain, 2 | 3);
            // State selector 0x44fc10 Scorponok branch (MOVE-7): a manual Transform dig ignores the cooldown; the
            // emerged-here hold, the 5 s cooldown and the automatic forced re-dig. Step 4 (automatic dive) fires for
            // the player as natively (no player gate; Observed live, batch 46: Scorponok running onto SOCCENT sand
            // dove by himself). TF_DIG_AUTO=0 is the harness's opt-out on the synthetic all-diggable lab floor
            // (Run.ps1 / Check-Roster set it for scenarios that are not about digging); counted as dig_auto_gated.
            let edge = if before == DigPhase::Surface {
                let automatic = std::env::var("TF_DIG_AUTO").map_or(true, |v| v != "0");
                if !automatic && diggable && state.dig.cooldown <= 0.0 && !state.dig.emerged_here && !transform {
                    state.dig_auto_gated += 1;
                }
                let (can, holding) = (state.can_transform, state.holding);
                state.dig.select(transform, can, holding, diggable, automatic, time.delta_secs()) != tf_core::dig::DigSelect::None
            } else {
                transform && state.can_transform
            };
            // Attack-emergence inputs (A+0x684): fire = mask 0x18 (fire 1 / fire 2 held, lab U / I), attack = 0x02
            // (the attack press, lab J; AI presses through extra_input).
            let fire = keys.pressed(KeyCode::KeyU) || keys.pressed(KeyCode::KeyI) || state.extra_input & 0x18 != 0;
            let attack = keys.just_pressed(KeyCode::KeyJ) || state.extra_input & 0x02 != 0;
            if before != DigPhase::Surface || edge {
                let group = match before {
                    DigPhase::Surface => "idle",
                    DigPhase::Dive => "digundergrounddivein",
                    DigPhase::Fail => "digundergroundfail",
                    DigPhase::Success => "digundergroundsuccess",
                    DigPhase::Underground => "digundergroundidle",
                    DigPhase::Emerge => "digundergroundjumpout",
                };
                let progress = (preview.clip_name == group).then_some(preview.frame_ratio);
                let ground = GroundSample {
                    // Native airborne marker comes from solver support, not a height test.
                    grounded: state.mover.map_or(state.position.y == 0.0, |m| m.support.supported),
                    terrain_class: state.dig_terrain,
                };
                let input = tf_core::dig::DigInput { transform: edge, fire: fire && before != DigPhase::Surface, attack: attack && before != DigPhase::Surface };
                let next = state.dig.step_input(input, progress, time.delta_secs(), ground)?;
                if next.to_state8 {
                    // Into actor state 8 (Scorponok's class 0x404970: init 0x454800 plays the swipe sound), straight from
                    // the dig: the attack emergence's end, or fire during the dive-in / early success.
                    state.dig_attack_emergences += 1;
                    state.strafe = Some(tf_core::strafe::Strafe::enter_scorponok(state.heading_units));
                    state.sound_requests.push(tf_core::strafe::SWIPE_SOUND.into());
                }
                if next.phase != before {
                    let group = match next.phase {
                        DigPhase::Surface => "idle",
                        DigPhase::Dive => "digundergrounddivein",
                        DigPhase::Fail => "digundergroundfail",
                        DigPhase::Success => "digundergroundsuccess",
                        DigPhase::Underground => "digundergroundidle",
                        DigPhase::Emerge => "digundergroundjumpout",
                    };
                    play(&lib, &source, &mut preview, group)?;
                    state.phase = match next.phase {
                        DigPhase::Surface => "robot",
                        DigPhase::Dive => "dig_dive",
                        DigPhase::Fail => "dig_fail",
                        DigPhase::Success => "dig_success",
                        DigPhase::Underground => "underground",
                        DigPhase::Emerge => "dig_emerge",
                    }
                    .into();
                    if next.phase == DigPhase::Underground
                        || (next.phase == DigPhase::Surface && before == DigPhase::Emerge)
                    {
                        state.transitions += 1;
                    }
                    if next.phase == DigPhase::Fail {
                        state.dig_rejections += 1;
                    }
                    // Dig dusts (actor-particle-slots.md 2.7): Dive -> Fail ScorpFailDust, Dive ->
                    // Success ScorpDiveDust, bursts at the body with angles [0x4000, heading, 0] (the
                    // 1.6 dig decal is not drawn).
                    let heading = i32::from(state.heading_units.wrapping_add(0x8000));
                    let dust = match (before, next.phase) {
                        (DigPhase::Dive, DigPhase::Fail) => Some("ScorpFailDust"),
                        (DigPhase::Dive, DigPhase::Success) => Some("ScorpDiveDust"),
                        _ => None,
                    };
                    if let Some(name) = dust {
                        let p = state.position;
                        state.particle_starts.push(Fx::burst(name, p).rotated([0x4000, heading, 0]));
                        // Dig decal 0x426a70 (MOVE-7 5): size 1.6 at the body point when a 5-unit ray down from one unit
                        // above hits within 0.5 [LAB: the grounded lab floor always does].
                        state.decal_requests.push((p, 1.6));
                    }
                    // Scorponok's dig uses the transform sound slots (character-sounds.md 1.3): TRANSVEH
                    // on the dig entry 0x468df0 (0x468e15), TRANSROB on the emergence 0x462200(2)
                    // [mapped to the jump-out start: INFERRED].
                    let slot = match (before, next.phase) {
                        (DigPhase::Surface, DigPhase::Dive) => Some("TRANSVEH"),
                        (_, DigPhase::Emerge) => Some("TRANSROB"),
                        _ => None,
                    };
                    if let Some(n) = slot.and_then(|k| state.sound_slots.get(k).cloned()) {
                        state.sound_requests.push(n);
                        state.dig_sounds += 1;
                    }
                    if next.recovery_cooldown_seconds.is_some() {
                        state.dig_recovery_cooldown = next.recovery_cooldown_seconds;
                    }
                }
                // Movement (MOVE-7) [Observed]: the transition clips force A+0x690 = 0 and A+0x6b0 = 0 (the mover seeks
                // to rest; their TRACKROOT root moves the body); underground (substate 5) the stick (|x|^2 >= 0.25,
                // 0.2 s glide) gives the move direction and desired facing, speed RunSpeed (x 0.1 x SCALE through the
                // ordinary seek), digundergroundwalk / digundergroundidle (no TRACKROOT: no root motion). The heading
                // follows through the ordinary seek; the dig code itself does not limit the turn.
                let dt = time.delta_secs();
                let mut walk: Option<Vec3> = None;
                if state.dig.phase == DigPhase::Underground {
                    let (d, m) = match state.stick_override {
                        Some((d, m)) => (d.with_y(0.0).normalize_or_zero(), m),
                        None => lab_stick(&keys, &cameras, pad_stick)?,
                    };
                    if let Some((w, _live)) = state.dig.underground_input([d.x * m, d.z * m], dt) {
                        let v = Vec3::new(w[0], 0.0, w[1]).normalize_or_zero();
                        if v != Vec3::ZERO {
                            walk = Some(v);
                        }
                    }
                    let group = if walk.is_some() { "digundergroundwalk" } else { "digundergroundidle" };
                    if !preview.clip_name.eq_ignore_ascii_case(group) && preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group)) {
                        play(&lib, &source, &mut preview, group)?;
                    }
                    if walk.is_some() {
                        state.dig_walk_ticks += 1;
                        // Underground dusts on walking and glide frames (0x4555b1..0x4555f4, gated on ScorpWalkDust):
                        // ScorpUnderDust2 n 1 and ScorpUnderDust n 4 at the body, roll 0, yaw the heading.
                        let heading = i32::from(state.heading_units.wrapping_add(0x8000));
                        let p = state.position;
                        state.particle_starts.push(Fx::rate("ScorpUnderDust2", p, 30.0).rotated([0, heading, 0]));
                        state.particle_starts.push(Fx::rate("ScorpUnderDust", p, 120.0).rotated([0, heading, 0]));
                    }
                }
                let (dir, speed) = match walk {
                    Some(v) => (v, state.run),
                    None => (Vec3::ZERO, 0.0),
                };
                if let Some(v) = state.mover.map(|m| m.velocity) {
                    let scale = state.actor_scale;
                    state.motion.velocity = Vec3::new(v.x, 0.0, v.z);
                    state.motion.step(dir, speed, scale, dt)?;
                    let after = state.motion.velocity;
                    if let Some(m) = state.mover.as_mut() {
                        m.velocity.x = after.x;
                        m.velocity.z = after.z;
                    }
                }
                state.heading_seek = Some(walk.map(|v| ((v.x.atan2(v.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16));
                state.status = format!("Lab terrain class {}; dig phase {:?}", state.dig_terrain, state.dig.phase);
                return Ok(());
            }
        }
        // Sonic boom ring 0x429660: pulses of EFX_SonicBoom (combat.rs applies them).
        if let Some(mut ring) = state.boom.take() {
            if let Some(r) = ring.tick(time.delta_secs()) {
                let centre = ring.centre;
                state.boom_pulses.push((centre, r));
            }
            if ring.active {
                state.boom = Some(ring);
            }
        }
        // Car smoke 0x462e70 head (FMT-4): A+0x4d0 runs down by dt while above -20; while it is positive the 6-bit
        // counter A+0x598 advances and, on frames with bit 0x10, one chunk starts at the model position +
        // (0, 1.5, 0): CarSmokeCloud1 when bit 0x20 is set, else CarSmokeCloud2, yawed by the model node's
        // heading (0x5d6a70(h, 0, yaw)). Any character, either form.
        if !state.smoke_env_applied {
            state.smoke_env_applied = true;
            if let Some(v) = std::env::var("TF_SMOKE_CLOUD").ok().and_then(|v| v.parse::<f32>().ok()) {
                state.smoke_cloud(v);
            }
        }
        if state.smoke_timer > -20.0 {
            state.smoke_timer -= time.delta_secs();
            if state.smoke_timer > 0.0 {
                state.smoke_frame = (state.smoke_frame + 1) & 0x3f;
                if state.smoke_frame & 0x10 != 0 {
                    let name = if state.smoke_frame & 0x20 != 0 { "CarSmokeCloud1" } else { "CarSmokeCloud2" };
                    let heading = i32::from(state.heading_units);
                    let at = state.position + Vec3::Y * 1.5;
                    state.particle_starts.push(Fx::burst(name, at).rotated([0, heading, 0]));
                    state.smoke_clouds += 1;
                }
            }
        }
        // Skid timer A+0x410 (0x423ad0, every actor tick in any state): counts down while grounded,
        // so the time on the ground between the car -> robot transfer and the launch is spent too.
        if state.skid_timer > 0.0 && state.mover.is_some_and(|m| m.support.supported) {
            state.skid_timer -= time.delta_secs();
            state.skid_grounded += time.delta_secs();
        }
        // actor+0x424 loses dt every tick (0x472a80).
        state.transfer_blend -= time.delta_secs();
        // Sub 2 completion (0x466c10): progress >= 1 - dt. With TransformVehicleLand the transformer
        // holds its end pose while the car is airborne (fraction car+0x160 > 0.5; an air vehicle
        // waits for good), then plays "vehicleland" (sub 3). The second trigger, vehicle+0x580+0x3c > 0.1
        // ([0x6b7078]), is the vehicle entity's contact-speed sum of the last scene step (the contact pass
        // 0x50a620 step 2, swept at the next world step; VEH-3): a car still airborne by its wheels but
        // touching something lands too.
        // While the clip has ended but the car is still airborne the transform waits for touchdown;
        // the vehicle simulation keeps running meanwhile (it drives the vehicle phase), so the
        // wait must not skip it.
        let mut waiting_to_land = false;
        if state.phase == "to_vehicle" && preview.frame_ratio >= 1.0 - time.delta_secs() && state.can_vehicle_land {
            if state.flight.is_some() {
                return Ok(());
            }
            let has = preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("vehicleland"));
            if has {
                if state.car.as_ref().is_some_and(|sim| sim.car.airborne > 0.5 && !(sim.contact_speeds.sum > 0.1)) {
                    // Host rule: a car at once, in the air too.
                    waiting_to_land = !state.rules.transform_in_air;
                } else {
                    // No early return: the car takes its step on this tick too.
                    let mut stats = std::mem::take(&mut state.jump_stats);
                    let result = snap(&lib, &source, &mut preview, "vehicleland", &mut stats);
                    state.jump_stats = stats;
                    result?;
                    state.phase = "vehicle_land".into();
                    waiting_to_land = true;
                }
            }
        }
        let landed = state.phase == "vehicle_land"
            && preview.clip_name.eq_ignore_ascii_case("vehicleland")
            && preview.frame_ratio >= 1.0 - time.delta_secs();
        if !waiting_to_land && ((state.phase == "to_vehicle" && preview.frame_ratio >= 1.0 - time.delta_secs()) || landed) {
            lib.selected = state.family.ok_or("Missing form family")?.vehicle;
            state.pending = Some("idle".into());
            state.phase = "vehicle".into();
            state.transitions += 1;
        }
        if state.phase == "to_robot" && preview.frame_ratio >= 1.0 {
            lib.selected = state.family.ok_or("Missing form family")?.robot;
            state.transitions += 1;
            let airborne = state.mover.is_some_and(|m| !m.support.supported);
            if state.can_skid {
                // Completion (0x466f4a): airborne -> transformfall (8); grounded -> skid handler (12).
                state.phase = "transform_land".into();
                state.transform_sub = if airborne { 8 } else { 12 };
                state.pending = Some(if airborne { "transformfall" } else { "transformland" }.into());
                // 0x466f8d / 0x467011: transformfall / transformland go out with flags 5 (snap | force).
                state.pending_snap = true;
                state.transform_land_time = 0.0;
                if !airborne {
                    // Grounded completion 0x466fff: the class landing sound (base 0x0d).
                    state.class_sound(tf_core::audio::class::LAND);
                    state.transform_landing_sounds += 1;
                }
            } else {
                state.pending = Some("idle".into());
                state.phase = "robot".into();
            }
            return Ok(());
        }
        // Host rule: he is all robot here, so the key ends the fall or skid and is answered below.
        if state.rules.transform_in_air && state.phase == "transform_land" && keys.just_pressed(KeyCode::KeyT) && state.can_transform {
            state.phase = "robot".into();
        }
        if state.phase == "transform_land" {
            let (v, airborne) = state.mover.map_or((Vec3::ZERO, false), |m| (m.velocity, !m.support.supported));
            let body2 = state.mover.map_or(0.0, |m| m.body_velocity.length_squared());
            let keys_stick = (keys.pressed(KeyCode::KeyW) || keys.pressed(KeyCode::KeyS) || keys.pressed(KeyCode::KeyA) || keys.pressed(KeyCode::KeyD)) as u8 as f32;
            let stick = keys_stick.max(pad_stick.map_or(0.0, |v| v.length()));
            let groups: Vec<String> = preview.entries.iter().map(|e| e.group.to_ascii_lowercase()).collect();
            let has = |g: &str| groups.iter().any(|e| e == g);
            let mut c80 = state.skid_timer;
            match state.transform_sub {
                8 => {
                    // A group with no clip counts as active (requested, no clip: 0x4027e0).
                    let fall_active = preview.clip_name.eq_ignore_ascii_case("transformfall") || !has("transformfall");
                    let name = lib.catalog.characters[lib.selected].name.to_ascii_lowercase();
                    let mig = name == "dronemig" || name == "dronemig_a";
                    let landed = !(airborne && body2 >= 1.0) && fall_active;
                    if mig && fall_active {
                        let dt = time.delta_secs();
                        if let Some(m) = state.mover.as_mut() {
                            // Velocity A+0x810 zeroed in phases 1 and 2.
                            m.velocity = Vec3::ZERO;
                            if landed {
                                // Phase 2 (touchdown): point unset, gravity bit set.
                                m.body_gravity = true;
                            } else {
                                // Phase 1: A+0x300 = position - (0, 8.0 dt, 0) (const 0x6823bc), gravity
                                // off: a constant 8 u/s descent. The one-off ground probe and its effect
                                // (0x505d10 id 0x5f) and A+0x474 are not ported [OPEN].
                                m.body_gravity = false;
                                state.mig_fall_speed = Some(m.body_velocity.y);
                            }
                        }
                        if !landed {
                            state.pull = Some(state.position - Vec3::new(0.0, 8.0 * dt, 0.0));
                            state.mig_fall_ticks += 1;
                        }
                    }
                    if landed {
                        // Sub 8 touchdown 0x4670ef: the class landing sound before the speed tests;
                        // the touchdown outcomes shake by the fall speed (0x467157 / 0x4671bb / 0x4671dc).
                        state.class_sound(tf_core::audio::class::LAND);
                        let vy = state.landing_vy();
                        state.shake(tf_core::camera_shake::Kind::ImpactByFall(tf_core::camera_shake::IMPACT, vy));
                        state.transform_landing_sounds += 1;
                        let h2 = v.x * v.x + v.z * v.z;
                        if h2 < 225.0 {
                            state.transform_sub = 9;
                            state.skid_timer = 0.0;
                            if has("transformland") {
                                // 0x467011: flags 5 (snap | force).
                                let mut stats = std::mem::take(&mut state.jump_stats);
                                let result = snap(&lib, &source, &mut preview, "transformland", &mut stats);
                                state.jump_stats = stats;
                                result?;
                            }
                        } else if body2 > 1.0 {
                            state.transform_sub = 12;
                            if has("transformskid") { play(&lib, &source, &mut preview, "transformskid")?; }
                        } else {
                            play(&lib, &source, &mut preview, "idle")?;
                            state.phase = "robot".into();
                        }
                    }
                }
                9 => {
                    if !has("transformland") || (preview.clip_name.eq_ignore_ascii_case("transformland") && preview.completed) {
                        play(&lib, &source, &mut preview, "idle")?;
                        state.phase = "robot".into();
                    }
                }
                _ => {
                    if stick * stick >= 0.25 {
                        c80 = 0.0;
                        state.skid_timer = 0.0;
                    }
                    if body2 < 16.0 {
                        c80 = 0.0;
                    }
                    // 0x78 must already be the active group to leave: requested on an earlier tick and its
                    // crossfade from transformland finished (duration: the incoming BLEND, or the outgoing
                    // BLENDOUT when set, as tf_core::crossfade). The port draws the skid as a cut [LAB: no
                    // crossfade into one-shot clips], but its clock and the exit keep the native timing.
                    let playing_skid = preview.clip_name.eq_ignore_ascii_case("transformskid");
                    if playing_skid {
                        state.transform_land_time += time.delta_secs();
                    }
                    let entry = |g: &str| preview.entries.iter().find(|e| e.group.eq_ignore_ascii_case(g));
                    let blendout = entry("transformland").and_then(|e| {
                        e.commands.iter().find(|d| d.key.eq_ignore_ascii_case("BLENDOUT")).and_then(|d| d.arguments.first()).and_then(|v| tf_core::anim_config::number(v).ok())
                    });
                    let skid_blend = blendout.filter(|v| *v >= 0.0).or(entry("transformskid").map(|e| e.blend)).unwrap_or(0.0);
                    let skid_active = playing_skid && state.transform_land_time >= skid_blend;
                    if has("transformskid") && !playing_skid {
                        play(&lib, &source, &mut preview, "transformskid")?;
                        state.transform_land_time = 0.0;
                    }
                    if !has("transformskid") || (skid_active && c80 <= 0.0) {
                        play(&lib, &source, &mut preview, "idle")?;
                        state.phase = "robot".into();
                    }
                }
            }
            return Ok(());
        }
        state.vehicle_fire = [false; 2];
        if state.phase == "to_robot" {
            // Robot physics runs through the transform-out clip (the transfer re-enabled the body).
            // VehicleToRobotJumptime (0x4387a0 -> 0x405350 -> 0x404c80): when the timer runs out the
            // velocity seek is held at rate 0 for 0.5 s (A+0x438). The live game shows no upward launch
            // and the robot stays grounded (research/captures/live/skid*.csv, BumbleBee at 44 u/s), so
            // the vertical component is not applied [Observed live; why the launch vector is not
            // seen is OPEN].
            if let Err(error) = sync_profile(&mut state, &preview) {
                if state.jump_stats.profile_error.is_none() {
                    state.jump_stats.profile_error = Some(error);
                }
            }
            if let Some((timer, speed)) = state.v2r_launch {
                let left = timer - time.delta_secs();
                if left <= 0.0 {
                    state.v2r_launch = None;
                    let _ = speed;
                    state.v2r_hold = 0.5;
                    state.push_skid = false;
                } else {
                    state.v2r_launch = Some((left, speed));
                }
            }
        }
        // A dead car keeps its vehicle update while it burns (0x444820 runs in the vehicle update; the stage-2 hop and
        // rams act on the body), with no driver input (VEH-15).
        let burning = state.phase == "death" && state.car_burn.is_some() && state.car.is_some();
        // Out of car form the car's mirror body leaves the rigid-body world (parked, frozen).
        if (!matches!(state.phase.as_str(), "vehicle" | "to_vehicle" | "vehicle_land") && !burning) || state.car.is_none() {
            if let (Some(id), Some((pw, _))) = (state.car_body, props.as_mut().and_then(|p| p.world.as_mut())) {
                pw.park_vehicle(id);
            }
        }
        if matches!(state.phase.as_str(), "vehicle" | "to_vehicle" | "vehicle_land") || burning {
            if state.phase == "vehicle" {
                state.vehicle_fire = [keys.pressed(KeyCode::KeyU), keys.pressed(KeyCode::KeyI)];
            }
            if let (Some(mut sim), Some(world)) = (state.car.take(), state.car_world.clone()) {
                let controls = if burning { tf_core::car::Controls::default() } else { super::driving::controls(&keys, pad.as_deref()) };
                // LAB key H = the vehicle horn button (native mask 0x20; physical binding open).
                let car_type = state.car_type;
                let horn_press = keys.just_pressed(KeyCode::KeyH);
                let siren_sound = state.siren.update(horn_press, car_type);
                state.police_light = state.siren.draw(time.delta_secs());
                // Skid loop 0x42fd3d runs before the car update: the previous frame's peak and launch.
                let skid_inputs = (sim.car.skid_peak, sim.player.then_some(sim.car.launch), sim.car.wheels.iter().find(|w| w.setup.anchor[2] < 0.0).map(|w| w.material));
                let mut globals = state.car_globals;
                // Car frames per tick (car-live.md): the original steps the car once per rendered frame and
                // several of its terms do not scale with dt, so it handles differently at different frame rates.
                // The port runs CAR_FRAMES fixed frames of dt / N every tick, on every display: 1 in play = the
                // original at 30 fps (user 2026-12-21); 3 per 60 Hz autotest tick = the ~180 fps feel the vehicle
                // scenarios were calibrated on. TF_CAR_FRAMES=1 at 60 Hz is bit-exact with the emulated oracle.
                let n = car_frames();
                let dt_car = time.delta_secs() / n as f32;
                // The scene step of the car's island (VEH-1): through the props' rigid-body world when it
                // exists (the car alone in its island runs its own step unchanged; cars sharing an island step
                // together, props::step_car), else the car's own.
                let mut car_body = state.car_body;
                let now = time.elapsed_secs_f64();
                let mut props_ref = props.as_deref_mut();
                // Physics steps another car already ran for this one in this tick (car vs car co-step).
                let mut co_stepped = props_ref.as_deref_mut().map_or(0, |p| super::props::adopt_co_step(p, car_body, &mut sim, now));
                let pushes = std::mem::take(&mut state.car_pushes);
                let mut step_physics = |sim: &mut tf_core::car::CarSim| {
                    if co_stepped > 0 {
                        co_stepped -= 1;
                        return;
                    }
                    // The integrators clear the accumulators, so the pushes go in before every car frame.
                    for (f, at) in &pushes {
                        sim.car.body.apply_force_at::<tf_core::car::F24>(*f, *at);
                    }
                    match props_ref.as_deref_mut() {
                        Some(p) => super::props::step_car(p, &mut car_body, sim, world.as_ref(), dt_car, now),
                        None => sim.physics::<tf_core::car::F24>(world.as_ref(), dt_car),
                    }
                };
                match (state.ai, state.car_ai) {
                    // Vehicle wrapper 0x45fc90: the driver frame (CarDrive template, then the avoidance 0x429bc0) or
                    // the park reset, then the car update with that input block (ai-vehicles.md 1.2, 2.2). LAB: no
                    // stop-for-lights (counted by the brain).
                    (true, Some(CarAi::Park)) => {
                        for _ in 0..n {
                            let block = sim.park_reset();
                            sim.frame_input_before_physics::<tf_core::car::F24>(&mut globals, world.as_ref(), block, dt_car);
                            step_physics(&mut sim);
                        }
                        state.car_ai_frames += 1;
                    }
                    (true, Some(CarAi::Drive { goal, speed_mph, arrival, k })) => {
                        let g = super::driving::mirror(goal);
                        let p = Vec3::new(sim.car.root[12], sim.car.root[13], sim.car.root[14]);
                        let arrival = arrival.map_or(g + (g - p).normalize_or_zero(), super::driving::mirror);
                        let mut block = tf_core::car::InputBlock::ai_drive(g.to_array(), arrival.to_array(), speed_mph, k);
                        // Avoidance 0x429bc0 once per driver frame (the 60 Hz tick), in the car's native space: forward
                        // sweep against the category-1 proxies (other actors, mirrored in), 2 m side probe the same way.
                        {
                            use tf_core::car_avoid as av;
                            let r = &sim.car.root;
                            let right = Vec3::new(r[0], 0.0, r[2]).normalize_or(Vec3::X);
                            let forward = Vec3::new(r[8], 0.0, r[10]).normalize_or(Vec3::Z);
                            let view = av::CarView {
                                position: p,
                                right,
                                forward,
                                velocity: Vec3::from_array(sim.car.velocity),
                                steer: sim.car.steer_filter,
                                reversing: sim.car.flags & tf_core::car::flags::AI_REVERSE != 0,
                            };
                            let m = super::driving::mirror;
                            let proxies: Vec<(Vec3, f32, Option<Vec3>)> = state.avoid_proxies.iter().map(|&(c, rad, v)| (m(c), rad, v.map(m))).collect();
                            let mut aim = av::Aim {
                                goal: Vec3::from_array(block.goal),
                                arrival: Vec3::from_array(block.arrival),
                                max_speed: block.max_speed,
                                drive_gain: block.drive_gain,
                                ai_flags: block.ai_flags,
                            };
                            let out = av::avoid(&mut state.car_avoid, &mut aim, &view, time.delta_secs(),
                                |o, d, l| av::sweep_spheres(o, d, l, &proxies),
                                |o, d, l| av::sweep_spheres(o, d, l, &proxies).is_some());
                            state.car_avoid_counts[out as usize] += 1;
                            block.goal = aim.goal.to_array();
                            block.arrival = aim.arrival.to_array();
                            block.max_speed = aim.max_speed;
                            block.drive_gain = aim.drive_gain;
                            block.ai_flags = aim.ai_flags;
                        }
                        for _ in 0..n {
                            sim.frame_input_before_physics::<tf_core::car::F24>(&mut globals, world.as_ref(), block, dt_car);
                            step_physics(&mut sim);
                        }
                        state.car_ai_frames += 1;
                        state.car_ai_max_speed = state.car_ai_max_speed.max(sim.car.speed);
                    }
                    _ => {
                        for _ in 0..n {
                            sim.frame_before_physics::<tf_core::car::F24>(&mut globals, world.as_ref(), &controls, dt_car);
                            step_physics(&mut sim);
                        }
                    }
                }
                if let Some(p) = props.as_deref_mut() {
                    super::props::publish_car(p, car_body, &sim, &world, now);
                }
                state.car_body = car_body;
                state.car_globals = globals;
                let offset = if matches!(state.phase.as_str(), "to_vehicle" | "vehicle_land") { state.transform_offset } else { state.vehicle_offset };
                let (rotation, origin, heading) = super::driving::model_placement(&sim, offset);
                state.position = origin;
                state.heading = heading;
                state.car_rotation = Some(rotation);
                // Engine sound 0x42fcc0: idle layer + the player two-layer model, refreshed every
                // frame at the vehicle body; horn 0x430600 / Barricade siren keep-alive.
                {
                    use tf_core::audio::engine;
                    let slots = engine::ground_slots(car_type);
                    let mph = sim.car.speed * engine::MPH;
                    let dt = time.delta_secs();
                    let mut layers: Vec<engine::Layer> = engine::idle(slots.idle, mph).into_iter().collect();
                    // Model choice 0x42fcea (AUD-4): the two-layer model only for a player-driven non-Brawl car; AI cars and a
                    // player Brawl run the single-layer 0x42ecd0, whose shift timer [0x70f164] is one global for all.
                    let out = if !state.ai && car_type != 41 {
                        state.engine_sound.tick(slots, engine::pitch_scales(car_type), mph, sim.car.throttle > 0.0, sim.car.airborne, dt)
                    } else {
                        static SHIFT_TIMER: std::sync::Mutex<f32> = std::sync::Mutex::new(0.0);
                        let mut timer = SHIFT_TIMER.lock().map(|t| *t).unwrap_or(0.0);
                        let player = !state.ai;
                        let out = state.engine_single.tick(slots.med, mph, sim.car.airborne, player, &mut timer, dt);
                        if let Ok(mut t) = SHIFT_TIMER.lock() {
                            *t = timer;
                        }
                        out
                    };
                    layers.extend(out.layers);
                    let (peak, launch, material) = skid_inputs;
                    if let Some(l) = state.skid_sound.tick(peak, launch, material, dt) {
                        layers.push(l);
                        state.skid_sound_ticks += 1;
                    }
                    for l in layers {
                        state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "vehicle".into(), position: origin, volume_scale: l.volume, pitch_scale: l.pitch, sfx: Some(l.sfx) });
                    }
                    if let Some(v) = out.shift {
                        state.sfx_index_requests.push((engine::SHIFT, origin, v));
                    }
                    // Ground nitro 0x430660 (player): start once (G+0x110 = SFX_NITROSTART), the
                    // loop G+0x10e (SFX_NITROLOOP) every boosting frame, SFX_NITROEND once at the end.
                    let on = sim.nitro.sound_on;
                    boost_sounds(&mut state, on, origin);
                    state.horn_cooldown -= (dt * 256.0) as i32;
                    if car_type == 28 {
                        if siren_sound && slots.horn != engine::NONE {
                            state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "vehicle".into(), position: origin, volume_scale: 1.0, pitch_scale: 1.0, sfx: Some(slots.horn) });
                        }
                    } else if horn_press && slots.horn != engine::NONE && state.horn_cooldown <= 0 {
                        state.sfx_index_requests.push((slots.horn, origin, 1.0));
                        state.horn_cooldown = engine::HORN_COOLDOWN_TICKS;
                    }
                }
                state.status = format!(
                    "Car type {}: {:.1} m/s, throttle {:.2}, steer {:.1} deg, nitro {:.2}, parking holds {}",
                    state.car_type,
                    sim.car.speed,
                    sim.car.throttle,
                    sim.car.steer_angle,
                    sim.nitro.meter(),
                    sim.stats.parking_locks
                );
                state.car = Some(sim);
            }
            // The air crash (0x442220 -> 0x42d620, VEH-18 V18.4): at health <= 10 the flight stops, health is set to
            // 1.0 [on the hull record; see below], the sphere goes and the hull falls as a 2000 kg body (v += (5U, 10, 5U), w += 5U per axis) with the
            // crash explosion (EFX_JETDIE1 / EFX_HelicopterDie1); it blows up (EFX_HelicopterDie2, health -1 -> the
            // vehicle death) on the first step whose hull contacts sum a closing speed > 1, or below 1 s of the 10 s
            // timer. [LAB: U from the port's LCG; the hull rows are the flight's right / up / forward; only the player's hull
            // reports touches (AI aircraft blow up on the timer).]
            if let Some((spec, air)) = state.flight.filter(|_| state.phase == "vehicle") {
                let health = state.victim.as_ref().map_or(f32::MAX, |v| v.health);
                let world = props.as_mut().and_then(|p| p.world.as_mut()).map(|(w, _)| w);
                match (state.air_crash, world) {
                    (None, Some(w)) if health <= 10.0 => {
                        let up = air.forward.cross(air.right).normalize_or(Vec3::Y);
                        let rows = [air.right.to_array(), up.to_array(), air.forward.to_array()];
                        let id = w.add_falling_hull(2.0, 8.0, 2000.0, rows, air.position.to_array());
                        let mut u = || state.air_crash_rng.next() - 0.5;
                        let v = air.velocity + Vec3::new(10.0 * u(), 10.0, 10.0 * u());
                        let wv = Vec3::new(10.0 * u(), 10.0 * u(), 10.0 * u());
                        w.set_velocity(id, v.to_array(), wv.to_array());
                        if let Some(s) = state.air_sphere.filter(|_| state.air_sphere_placed) {
                            w.body_mut(s).flags |= tf_core::physics::phys_flags::FROZEN | tf_core::physics::phys_flags::ASLEEP;
                        }
                        // Native writes health 1.0 into the hull record H+0x24; whether a player air form's health is
                        // that record or the actor's is OPEN (V18.4). The port's health is the actor's, and the
                        // state-0xe low-health precheck (<= 1.0 for 1 s -> death) would end the crash early, so the
                        // actor's health is left as it is until the explosion [INFERRED].
                        state.air_crash = Some((id, 10.0));
                        state.air_crashes += 1;
                        let name = if spec.jet { "EFX_JETDIE1" } else { "EFX_HelicopterDie1" };
                        state.explosion_requests.push((name.into(), super::driving::mirror(air.position)));
                    }
                    (Some((id, timer)), Some(w)) => {
                        let timer = timer - time.delta_secs();
                        let b = w.body(id);
                        let at = Vec3::new(b.matrix[12], b.matrix[13], b.matrix[14]);
                        let (rotation, origin, heading) = super::driving::placement(&b.matrix, state.vehicle_offset);
                        state.position = origin;
                        state.heading = heading;
                        state.car_rotation = Some(rotation);
                        state.air_body = Some(super::driving::mirror(at));
                        let touched = state.air_crash_touch;
                        if touched || timer < 1.0 {
                            state.air_crash_explosions += 1;
                            state.explosion_requests.push(("EFX_HelicopterDie2".into(), super::driving::mirror(at)));
                            if let Some(v) = state.victim.as_mut() {
                                v.health = -1.0;
                            }
                            super::props::park_body(w, id);
                            state.air_crash = None;
                        } else {
                            state.air_crash = Some((id, timer));
                        }
                        state.air_crash_touch = false;
                    }
                    _ => {}
                }
            }
            // While crashing the flight model does not run (A+0xa2c |= 0x10: the matrix follows the hull).
            let crashing = state.air_crash.is_some();
            // Out of flight or crashing: the flying hull leaves the world (0x42b4f0) [the crash body is its own].
            // The host flies: it goes where `carry_vehicle` put it, and nothing of it is left in this world to touch anything.
            let carried = state.host_flies > 0 && state.phase == "vehicle" && !crashing;
            state.host_flies = state.host_flies.saturating_sub(1);
            // Out of the vehicle form the host's driving is over: his own engine is heard the next time.
            state.host_drives &= state.phase == "vehicle";
            if carried {
                state.air_nose_transform = false;
                if let (Some(id), true, Some(w)) = (state.air_sphere, state.air_sphere_placed, props.as_mut().and_then(|p| p.world.as_mut()).map(|(w, _)| w)) {
                    super::props::park_body(w, id);
                }
                state.air_sphere_placed = false;
            }
            if (state.flight.is_none() || crashing || carried) && state.air_hull_placed {
                if let (Some(id), Some(w)) = (state.air_hull, props.as_mut().and_then(|p| p.world.as_mut()).map(|(w, _)| w)) {
                    super::props::park_body(w, id);
                }
                state.air_hull_placed = false;
            }
            if let Some((spec, mut air)) = state.flight.filter(|_| !crashing && !carried) {
                // AI flyer: CarDrive on an air vehicle sets the scripted goal (0x43f350 -> 0x41c250:
                // arrival 1 m past the goal on the line of approach); the follower flies it.
                if let Some(mut br) = state.bombing_run.take().filter(|_| state.ai) {
                    // CreatureBombingRun 0x4eb5d0 (bombing-run.md): the module's carrot is the scripted goal
                    // (arrival = the player, live), its placement teleports the air form (0x4e21c0), the fire
                    // press goes to the input word (A+0x680 bit 0x8 live). The script switches (DummyAircraft,
                    // the melee script, FlyOff) are recorded [LAB: the brain keeps its script].
                    let mirror = super::driving::mirror;
                    let player = state.player_position.map_or(air.position, mirror);
                    let (energy, max_energy) = state.victim.as_ref().map_or((1500.0, 1500.0), |v| (v.health, v.max_health));
                    let inputs = tf_core::bombing_run::Inputs { dt: time.delta_secs(), flyer: air.position, forward: air.heading, player, energy, max_energy };
                    let rng = &mut state.bomb_rng;
                    let out = br.tick(&inputs, &mut || rng.next());
                    let mut stats = std::mem::take(&mut state.bomb_stats);
                    let stats = &mut stats;
                    stats.frames += 1;
                    if let Some((at, dir)) = out.place {
                        air.position = at;
                        air.previous_position = at;
                        air.velocity = Vec3::ZERO;
                        air.heading = dir.with_y(0.0).normalize_or(Vec3::Z);
                        air.forward = air.heading;
                        stats.runs += 1;
                    }
                    stats.holds += u32::from(!out.flying);
                    let d = (player - air.position).with_y(0.0).length();
                    stats.min_distance = if stats.frames == 1 { d } else { stats.min_distance.min(d) };
                    if let Some((_, mph)) = out.goal {
                        stats.max_mph = stats.max_mph.max(mph);
                        if d < 150.0 && mph > 1.0 {
                            stats.min_mph_near = if stats.min_mph_near == 0.0 { mph } else { stats.min_mph_near.min(mph) };
                        }
                    }
                    if out.fire.is_some() {
                        stats.presses.push(d);
                        state.extra_input |= 0x08;
                    }
                    if let Some(s) = out.script {
                        if s != "DummyAircraft" && stats.landed.is_none() {
                            stats.landed = Some(air.position.to_array());
                        }
                        stats.scripts.push(s);
                    }
                    stats.done = out.done;
                    state.bomb_stats = std::mem::take(stats);
                    air.scripted = if out.done { None } else { out.goal.map(|(goal, speed_mph)| tf_core::flight::ScriptedGoal { goal, arrival: player, speed_mph, height_offset: br.cfg.height_offset, climb: air.climb_smooth, look_bias: br.cfg.look_at_bias }) };
                    state.bombing_run = Some(br);
                } else if state.ai {
                    air.scripted = match state.car_ai {
                        Some(CarAi::Drive { goal, speed_mph, arrival, .. }) => {
                            let g = super::driving::mirror(goal);
                            let arrival = arrival.map_or(g + (g - air.position).normalize_or_zero(), super::driving::mirror);
                            Some(tf_core::flight::ScriptedGoal { goal: g, arrival, speed_mph, height_offset: 0.0, climb: air.climb_smooth, look_bias: 0.0 })
                        }
                        _ => air.scripted,
                    };
                    if air.scripted.is_some() {
                        state.car_ai_frames += 1;
                        state.car_ai_max_speed = state.car_ai_max_speed.max(air.speed);
                    }
                }
                let axis = |p: KeyCode, n: KeyCode| keys.pressed(p) as u8 as f32 - keys.pressed(n) as u8 as f32;
                if keys.pressed(KeyCode::KeyR) {
                    state.flight_pitch = (state.flight_pitch + 45.0 * time.delta_secs()).min(45.0);
                }
                if keys.pressed(KeyCode::KeyF) {
                    state.flight_pitch = (state.flight_pitch - 45.0 * time.delta_secs()).max(-45.0);
                }
                // Gamepad air layout (controls.md 5.2): LX turn, LY throttle, RX yaw2; the right-stick Y
                // moves the lab flight pitch stand-in (the camera pitch is not yet the flight input).
                let air_pad = pad.as_deref().filter(|p| p.present);
                if let Some(p) = air_pad {
                    state.flight_pitch = (state.flight_pitch + 45.0 * p.right.y * time.delta_secs()).clamp(-45.0, 45.0);
                }
                let pick = |k: f32, p: Option<f32>| p.filter(|v| v.abs() > 0.0).unwrap_or(k);
                let camera_pitch = state.air_camera_pitch.unwrap_or_else(|| tf_core::flight::camera_pitch_units(state.flight_pitch));
                let input = tf_core::flight::AirInput {
                    x: pick(axis(KeyCode::KeyD, KeyCode::KeyA), air_pad.map(|p| p.left.x)),
                    yaw2: pick(axis(KeyCode::KeyE, KeyCode::KeyQ), air_pad.map(|p| p.right.x)),
                    throttle: pick(axis(KeyCode::KeyW, KeyCode::KeyS), air_pad.map(|p| p.left.y)),
                    camera_pitch,
                    boost_held: keys.pressed(KeyCode::ShiftLeft),
                    boost_pressed: keys.just_pressed(KeyCode::ShiftLeft),
                    player: !state.ai,
                    // Lock-on (VEH-10): latch [0x7134f0] and a target (0x438310), in the native frame.
                    lock_target: state.lock_latched.then_some(state.lock_target).flatten().map(|t| Vec3::new(t.x, t.y, -t.z)),
                };
                // LAB ground probe: the synthetic course floor (y = 0). Ceiling by level id (tf_core::flight::
                // ceiling_for_level); the lab course has no level id, so the default 250 m.
                // Air frames per 60 Hz tick (user decision 2026-11-28, air-live.md): the original flies once
                // per rendered frame and its thrust, coast decel, drag and strafe terms have no dt
                // (vehicle-physics.md 8.3), so the port runs AIR_FRAMES fixed frames of dt / N every tick on
                // every display: 3 = the ~180 fps feel, the same as the car. The boost press counts once.
                // VEH-18 round trip (player only): the frame head takes P and the horizontal V from the sphere the last
                // world step solved (0x41a700); the first frame places it at P (0x41a5f0).
                let sphere_world = if state.ai { None } else { props.as_mut().and_then(|p| p.world.as_mut()).map(|(w, _)| w) };
                if let Some(w) = sphere_world {
                    let r = if spec.jet { 5.0 } else { 9.0 };
                    let id = *state.air_sphere.get_or_insert_with(|| w.add_air_sphere(r, air.position.to_array()));
                    if state.air_sphere_placed {
                        let b = w.body(id);
                        tf_core::flight::sphere_read_back(&mut air, Vec3::new(b.matrix[12], b.matrix[13], b.matrix[14]), Vec3::from_array(b.v));
                    }
                }
                let n = air_frames();
                for k in 0..n {
                    let input = if k == 0 { input } else { tf_core::flight::AirInput { boost_pressed: false, ..input } };
                    let dt = time.delta_secs() / n as f32;
                    if state.ai {
                        tf_core::flight::step(&mut air, &spec, input, 0.0, tf_core::flight::ceiling_for_level(None), dt)?;
                        // AI avoidance 0x42bd10 after the frame's motion (AI-10) [EMU]: the radius-6 sweep against the static
                        // level (the lab course; dynamic bodies of shape group 0 are not hosted), native frame in and out.
                        tf_core::flight::ai_avoid(&mut air, dt, |r| {
                            let m = super::driving::mirror;
                            super::camera::course_sphere_sweep(m(r.origin), m(r.dir), r.len, r.radius).map(|(d, n)| (d, m(n)))
                        });
                        if let Some(g) = air.scripted.as_mut() {
                            g.climb = air.climb_smooth;
                        }
                    } else {
                        // Player probe 0x42d1d0 (VEH-18): a world ray (mask 10) from P + (0, 50, 0) straight down, 550 m; a
                        // hit sets the ground and re-clamps the target altitude, a miss keeps the last ground. LAB: the
                        // ray sees the lab course mesh and is cast from the frame-start P.
                        let probe = super::actors::course_ray_distance(air.position + Vec3::Y * 50.0, Vec3::NEG_Y, 550.0)
                            .map(|t| air.position.y + 50.0 - t);
                        tf_core::flight::step_native(&mut air, &spec, input, probe, tf_core::flight::ceiling_for_level(None), dt)?;
                    }
                }
                // Tail 0x41a7a0: sphere v = (V.x, (P.y - sphere.y) / dt, V.z), no upward speed at the ceiling, w = 0,
                // woken; the world step (props::physics) moves it against the level.
                if let (Some(id), Some(w)) = (state.air_sphere.filter(|_| !state.ai), props.as_mut().and_then(|p| p.world.as_mut()).map(|(w, _)| w)) {
                    let dt = time.delta_secs().max(1e-6);
                    if !state.air_sphere_placed {
                        w.place_kinematic(id, air.position.to_array(), [0.0; 3]);
                        let b = w.body_mut(id);
                        b.flags &= !tf_core::physics::phys_flags::FROZEN;
                        state.air_sphere_placed = true;
                    }
                    let v = tf_core::flight::sphere_velocity(&air, w.body(id).matrix[13], tf_core::flight::ceiling_for_level(None), dt);
                    w.set_velocity(id, v.to_array(), [0.0; 3]);
                    w.wake(id);
                }
                // The hull (every air form): frozen at the drawn pose with v = (V.x, 0, V.z) [LAB: rows = the flight's
                // right / up / forward, no bank or lean].
                if let Some(w) = props.as_mut().and_then(|p| p.world.as_mut()).map(|(w, _)| w) {
                    let up = air.forward.cross(air.right).normalize_or(Vec3::Y);
                    let rows = [air.right.to_array(), up.to_array(), air.forward.to_array()];
                    let player = !state.ai;
                    let id = *state.air_hull.get_or_insert_with(|| w.add_air_hull(player, rows, air.position.to_array()));
                    w.place_kinematic_rows(id, rows, air.position.to_array(), [air.velocity.x, 0.0, air.velocity.z]);
                    state.air_hull_placed = true;
                }
                // Drawn with the hull = render matrix (incl. the jet lean) through the vehicle
                // body composition; the native physics step after the copy is a host boundary.
                // The lean measures (P - Pprev) / dt over the last native frame, so dt is that frame's (tick / air_frames),
                // not the tick's (the native frame-rate-dependent term at the ~180 fps the port runs, audit ledger).
                let render = tf_core::flight::render_matrix(&air, &spec, input.camera_pitch, time.delta_secs() / air_frames() as f32);
                state.air_body = Some(super::driving::mirror(air.position));
                let offset = if matches!(state.phase.as_str(), "to_vehicle" | "vehicle_land") { state.transform_offset } else { state.vehicle_offset };
                let (rotation, origin, heading) = super::driving::placement(&render.to_cols_array(), offset);
                state.position = origin;
                state.heading = heading;
                state.car_rotation = Some(rotation);
                // Air engine 0x442540: the jet curve on |V| at the body (boost trio not yet).
                // Air boost 0x42cd80 mirrors the ground nitro (+0x358 start, +0x35c loop, 0xad end).
                boost_sounds(&mut state, air.boosting, origin);
                if spec.jet {
                    let l = tf_core::audio::engine::jet(tf_core::audio::engine::air_slot(spec.native_type), air.velocity.length());
                    state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "vehicle".into(), position: origin, volume_scale: l.volume, pitch_scale: l.pitch, sfx: Some(l.sfx) });
                }
                state.flight = Some((spec, air));
                state.status = format!(
                    "Flight type {}: {:.1} m/s, altitude {:.1}, boost {}",
                    spec.native_type,
                    air.velocity.length(),
                    air.position.y,
                    air.boosting
                );
            }
        }
        if keys.just_pressed(KeyCode::KeyT) && state.holding && !state.creature_target && state.phase == "robot" {
            // State 0 tick A 0x45057a: transform press while holding a non-creature = drop.
            if let Some(kind) = state.carry_kind {
                let (p, _) = tf_core::pickup::Pickup::init(tf_core::pickup::descriptor(kind), true, false, tf_core::pickup::Request::Drop, false);
                state.pickup = Some(p);
                state.pickup_stats.drop_starts += 1;
                state.phase = "pickup".into();
                return Ok(());
            }
        }
        // A player jet's nose-first contact presses transform (owner +0x630 bit 0x4000000 -> A+0x684 |= 0x40, VEH-18).
        let forced_transform = std::mem::take(&mut state.air_nose_transform) && state.flight.is_some() && state.phase == "vehicle";
        let swap = state.transform_pending.take().filter(|_| matches!(state.phase.as_str(), "transform_start" | "vehicle"));
        if swap.is_none()
            && (keys.just_pressed(KeyCode::KeyT) || forced_transform)
            && state.can_transform
            && !state.holding
            // The original waits for the ground; by the host rule he changes in a jump or a fall too.
            && (matches!(state.phase.as_str(), "robot" | "vehicle") || state.rules.transform_in_air && matches!(state.phase.as_str(), "jump" | "fall"))
        {
            // The press only enters state 6 (sub 1 / 5): the robot's mover runs once more with a zero target, the
            // vehicle steps once more; the bodies change on the next tick (live suburbs1, 14 of 14 both ways).
            state.family.ok_or("No measured source form family for this actor")?;
            state.transform_pending = Some(match (&state.car, &state.flight) {
                (Some(sim), _) => Vec3::new(sim.car.root[12], sim.car.root[13], sim.car.root[14]),
                (_, Some((_, air))) => air.position,
                _ => Vec3::ZERO,
            });
            if state.phase != "vehicle" {
                if matches!(state.phase.as_str(), "jump" | "fall") {
                    // As a climb leaves a jump.
                    let definition = state.jump_definition;
                    if let Some(j) = state.jump.as_mut() {
                        j.leave(&definition);
                    }
                }
                state.phase = "transform_start".into();
                state.strafe = None;
                state.motion = default();
                return Ok(());
            }
        }
        if let Some(pressed_at) = swap {
            let f = state
                .family
                .ok_or("No measured source form family for this actor")?;
            let robot = state.phase == "transform_start";
            if let Some((spec, air)) = state.flight.take() {
                let pitch = state.air_camera_pitch.unwrap_or_else(|| tf_core::flight::camera_pitch_units(state.flight_pitch));
                let hull = tf_core::flight::render_matrix(&air, &spec, pitch, time.delta_secs() / air_frames() as f32);
                state.transfer_rotation = state.car_rotation.filter(|_| hull.y_axis.y > -0.1);
                state.transfer_blend = 1.0;
                // Air -> robot: actor velocity = flight velocity clamped to 100 mph (44.69 m/s).
                state.position = super::driving::mirror(pressed_at) - Vec3::Y * 0.9;
                state.skid_timer = 2.5;
                state.mover = None;
                state.extras = default();
                state.car_rotation = None;
                state.carry_velocity = Some(super::driving::mirror(air.velocity).clamp_length_max(44.69));
            }
            if let Some(sim) = state.car.take() {
                state.car_pushes.clear();
                state.transfer_rotation = state.car_rotation.filter(|_| sim.car.root[5] > -0.1);
                state.transfer_blend = 1.0;
                // Car -> robot (0x46e710): actor velocity = car+0xc0 clamped to 100 mph, at the root.
                // The transfer runs before the frame's world step: the place is the press tick's, the velocity this
                // tick's (suburbs1: first robot step 0.6 x v dt from the press position, 14 exits).
                let t = pressed_at;
                // Robot placed at the vehicle position minus 0.9 in y (transform-state.md 3). The live game
                // leaves it standing on the ground (research/captures/live/skid*.csv); the lab car's body
                // origin rests near floor level, so the drop is clamped to the ground under it [LAB].
                state.position = super::driving::mirror(t) - Vec3::Y * 0.9;
                let probe = super::driving::mirror(t) + Vec3::Y * 2.0;
                if let Some(d) = super::actors::course_ray_distance(probe, Vec3::NEG_Y, 10.0) {
                    let ground = probe.y - d;
                    if state.position.y < ground {
                        state.position.y = ground;
                        state.transfer_ground_clamps += 1;
                    }
                }
                state.skid_timer = 2.5;
                state.mover = None;
                state.extras = default();
                state.car_rotation = None;
                state.carry_velocity = Some(super::driving::mirror(Vec3::from_array(sim.car.velocity)).clamp_length_max(44.69));
            }
            if robot {
                enter_vehicle(&mut state, &lib, f.vehicle, time.delta_secs());
            } else {
                // The robot takes the vehicle's heading and its target with it (live suburbs1, all 7 car exits): a
                // turn left unfinished before the transform never resumes.
                let units = ((state.heading * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
                state.heading_units = units;
                state.target_heading_units = units;
                state.motion_heading_units = units;
                let robot_record = record(&lib, f.robot);
                let tune = |key: &str| {
                    robot_record
                        .tuning
                        .iter()
                        .find(|(k, _)| k.eq_ignore_ascii_case(key))
                        .and_then(|(_, v)| v.first())
                        .and_then(|v| tf_core::anim_config::number(v).ok())
                        .unwrap_or(0.0)
                };
                let time = tune("AnimControl.VehicleToRobotJumptime");
                let velocity = tune("AnimControl.VehicleToRobotJumpVelocity");
                // The body is live again on this tick and takes its first step (0x46e710).
                if let (Some(profile), None) = (state.last_profile, state.mover) {
                    let mut m = tf_core::mover::Controller::new(profile, state.position);
                    if let Some(v) = state.carry_velocity.take() {
                        m.velocity = v;
                        m.body_velocity = v;
                    }
                    state.follow_centre = None;
                    state.mover = Some(m);
                }
                state.v2r_launch = (velocity != 0.0).then_some((time, velocity));
            }
            state.phase = if robot { "to_vehicle" } else { "to_robot" }.into();
            // SETSOUND TRANSVEH / TRANSROB at the transform start [TRANSVEH consumer INFERRED symmetric].
            if let Some(n) = state.sound_slots.get(if robot { "TRANSVEH" } else { "TRANSROB" }).cloned() {
                state.sound_requests.push(n);
            }
            lib.selected = f.transition;
            state.pending = Some(
                if robot {
                    "transformfromrobot"
                } else {
                    "transformfromvehicle"
                }
                .into(),
            );
            // The transform clips go out with flags 5 (snap | force), like vehicleland.
            state.pending_snap = true;
            state.motion = default();
            return Ok(());
        }
        // Native melee states: input word, double-flick dodge, then the active state's ticks.
        let dt = time.delta_secs();
        let (stick_dir, stick_mag) = match state.stick_override {
            Some(s) => s,
            None => lab_stick(&keys, &cameras, pad_stick)?,
        };
        {
            use tf_core::melee::input;
            let native = super::driving::mirror(stick_dir);
            let units = (native.x.atan2(native.z) * 65536.0 / std::f32::consts::TAU) as i32;
            let mut word = 0u32;
            if keys.just_pressed(KeyCode::KeyJ) {
                word |= input::ATTACK;
            }
            // LAB key L = block (held); K = the AI kick request (attack + kick bits; player kicks
            // are contextual natively).
            if keys.pressed(KeyCode::KeyL) {
                word |= input::BLOCK | input::BLOCK_HELD;
            }
            if keys.just_pressed(KeyCode::KeyK) {
                word |= input::ATTACK | input::KICK;
            }
            if state.flick.update(stick_mag, units, dt) {
                word |= input::DODGE;
            }
            // AI-only bits (actors.rs; e.g. 0x100 roll from CloseStrafe / MoveSideways).
            word |= state.extra_input;
            state.input_word = word;
            state.stick = stick_mag;
            state.dispatch_cooldown -= dt;
        }
        // LAB hits (X light wobble MELEENORMAL_MIN, Z step back MELEENORMAL_MED, C flyback
        // MELEECOMBO_MAX from a size-3 attacker 4 units ahead; V script kill) through the creature
        // pipeline, then the one-frame recoil scheduler.
        if keys.just_pressed(KeyCode::KeyX) {
            state.pending_hit = Some("IMPACT_MELEENORMAL_MIN");
        } else if keys.just_pressed(KeyCode::KeyZ) {
            state.pending_hit = Some("IMPACT_MELEENORMAL_MED");
        } else if keys.just_pressed(KeyCode::KeyC) {
            state.pending_hit = Some("IMPACT_MELEECOMBO_MAX");
        }
        let recoil_clip = recoil_clip_playing(&state, &preview);
        damage_tick(&mut state, keys.just_pressed(KeyCode::KeyV), recoil_clip, dt);
        // Shield tick step 7 (after this tick's hits, as for a victim later in the list than its
        // attacker: the flash lands before the victim's step 7).
        state.shield.begin_tick();
        class_sound_watch(&mut state);
        for (g, alternate) in std::mem::take(&mut state.group_remap_events) {
            let target = format!("{g}_{}", if alternate { "alternate" } else { "standard" });
            preview.group_remap.insert(g, target);
            state.group_remaps[usize::from(!alternate)] += 1;
        }
        if state.phase == "death" {
            run_death(&mut state, &lib, &source, &mut preview)?;
            return Ok(());
        }
        if state.phase == "picked_up" {
            run_picked_up(&mut state, &lib, &source, &mut preview, dt)?;
            return Ok(());
        }
        low_health_precheck(&mut state, dt);
        if state.phase == "death" {
            return Ok(());
        }
        if state.phase == "pickup" {
            run_pickup(&mut state, &lib, &source, &mut preview, dt)?;
            return Ok(());
        }
        if state.phase == "climb" {
            // Tick A is a no-op: no dispatcher while climbing.
            run_climb(&mut state, &lib, &source, &mut preview, &keys, pad_raw, dt)?;
            return Ok(());
        }
        if state.phase == "special" {
            run_special(&mut state, &lib, &source, &mut preview, &keys, stick_dir, stick_mag, dt)?;
            if state.phase != "robot" {
                return Ok(());
            }
        }
        state.melee_homing = None;
        if state.phase == "attack" {
            // Melee tick B 0x451930 homing (before the block cancel): lock path (player, latched) at
            // rate 3072, else the nearest candidate in the 5.5 sphere 7 ahead and 3 up at rate 768
            // (no turn for a latched player); turn helper 0x406d70 sets the gap as the move direction
            // with speed 1.0 for this tick. p = the body point 0x4026f0 = the actor matrix applied to -A+0x9f0, where
            // A+0x9f0 = (0, h/2 + margin, 0) from the resize 0x416b80: the capsule centre lowered by the profile's
            // centre offset, i.e. the foot (ai-movement.md 9.5). Candidates are entity positions (capsule centres).
            let p = state.mover.map_or(state.position, |m| m.foot());
            let fwd = Quat::from_rotation_y(state.heading) * Vec3::Z;
            let latched = !state.ai && state.melee_lock.is_some();
            let turn = if let Some(t) = state.melee_lock.filter(|_| !state.ai) {
                Some((t - state.position, 3072.0))
            } else {
                let centre = Vec3::new(p.x + 7.0 * fwd.x, p.y + 3.0, p.z + 7.0 * fwd.z);
                let best = state.melee_candidates.iter().copied().filter(|c| (*c - centre).length() <= 5.5).min_by(|a, b| (*a - p).length_squared().total_cmp(&(*b - p).length_squared()));
                best.map(|c| (c - p, if latched { 0.0 } else { 768.0 }))
            };
            if let Some((d, rate)) = turn {
                if rate > 0.0 && d.with_y(0.0).length_squared() > 1e-8 {
                    let want = ((d.x.atan2(d.z) * (65536.0 / std::f32::consts::TAU)) as i32) as u16;
                    let err = tf_core::melee::wrap16(i32::from(want) - i32::from(state.heading_units));
                    let max = (dt * rate * 30.0) as i32;
                    let units = (i32::from(state.heading_units) + err.clamp(-max, max)) as u16;
                    state.heading_units = units;
                    state.target_heading_units = units;
                    state.heading = f32::from(units) * (std::f32::consts::TAU / 65536.0);
                }
                state.melee_homing = Some(d);
                state.melee_homing_ticks += 1;
            }
        }
        // The recoil scheduler 0x438da0 switches to state 0xf from whatever state the hit query let the
        // reaction through (0x404830: the old state's exit, then the recoil init, which force-requests the
        // group: a re-hit restarts the playing recoil clip; live fight1.csv 5.93 s / 17.18 s, the drone hit
        // mid-punchcombo3c at 7.09 s). Heavy recoils are immune (hit query 0).
        let light_recoil = state.phase == "recoil" && state.recoil.as_ref().is_some_and(|r| matches!(r.group, "recoil1" | "recoil2"));
        if state.reaction.is_some() && (matches!(state.phase.as_str(), "attack" | "block" | "counter" | "dodge") || light_recoil) {
            state.melee = None;
            state.block = None;
            state.counter = None;
            state.dodge = None;
            let before = preview.clip_name.clone();
            if let Some(next) = reaction_entry(&mut state) {
                let dir = state.stick_override.map_or(Vec3::ZERO, |s| s.0);
                switch_melee(&mut state, &lib, &source, &mut preview, next, dir)?;
                start_reaction_clip(&mut state, &lib, &source, &mut preview, &before)?;
                state.interrupted_by_reaction += 1;
                state.motion = default();
                return Ok(());
            }
        }
        if matches!(state.phase.as_str(), "attack" | "block" | "counter" | "dodge" | "recoil") {
            let step = run_melee(&mut state, &lib, &source, &mut preview, dt)?;
            if let Some(next) = step.next {
                switch_melee(&mut state, &lib, &source, &mut preview, next, stick_dir)?;
            }
            if let Some(progress) = step.rewind {
                if let Some(clip) = preview.clip.as_ref() {
                    let endpoint = clip.original_frame_count as f32 + f32::from(clip.first_frame);
                    preview.clip_frame = (progress * endpoint - 1.0).max(0.0);
                }
            }
            if state.phase != "robot" {
                return Ok(());
            }
        }
        let airborne_phase = state.phase == "jump" || state.phase == "fall";
        if state.phase != "robot" && !airborne_phase {
            return Ok(());
        }
        // Native state 8 entry (dispatcher first branch) and exit 0x450f80.
        let dt = time.delta_secs();
        state.strafe_input = tf_core::strafe::Input {
            fire1: keys.pressed(KeyCode::KeyU),
            fire2: keys.pressed(KeyCode::KeyI),
            aim: keys.pressed(KeyCode::KeyO),
        };
        // Controller cooldown +0x48 (decrement site not traced: every tick here). The re-entry timer A+0x480 counts
        // down below, in state 0's tick B only.
        if state.strafe_timers[1] > 0.0 {
            state.strafe_timers[1] -= dt;
        }
        if std::mem::take(&mut state.strafe_leave) {
            match state.strafe.take().map(|s| s.kind) {
                // Scorponok exit 0x454880: re-entry A+0x480 = 0.5 and the swipe sound; the controller cooldown
                // of the ordinary class is not written [A+0x484 = 1.0 also written, reader not traced].
                Some(tf_core::strafe::Kind::Scorponok) => {
                    state.strafe_timers = [tf_core::strafe::SCORPONOK_REENTRY, 0.0];
                    state.sound_requests.push(tf_core::strafe::SWIPE_SOUND.into());
                }
                Some(tf_core::strafe::Kind::Ordinary) => {
                    state.strafe_timers = [tf_core::strafe::REENTRY_TIMER, tf_core::strafe::EXIT_COOLDOWN];
                }
                None => {}
            }
        }
        if state.strafe.is_none()
            && !airborne_phase
            && !state.holding
            && state.dispatch_cooldown <= 0.0
            // Base permissions A+0x5a0 = 0x7ff (actor setup 0x47233f) include the state-8 bit 0x08.
            && tf_core::strafe::may_enter(tf_core::ai::BASE_PERMISSIONS, state.can_strafe, state.strafe_input, state.strafe_timers[0], state.strafe_timers[1])
        {
            // Factory 0x42642f: category 0xc gets the Scorponok class (init 0x454800 plays the swipe sound).
            state.strafe = Some(match tf_core::strafe::kind_for(state.category) {
                tf_core::strafe::Kind::Scorponok => {
                    state.sound_requests.push(tf_core::strafe::SWIPE_SOUND.into());
                    tf_core::strafe::Strafe::enter_scorponok(state.heading_units)
                }
                tf_core::strafe::Kind::Ordinary => tf_core::strafe::Strafe::enter(state.strafe_input),
            });
        }
        // Re-entry timer A+0x480: state 0's tick B 0x4507d0 (0x45084e..0x45086d), after the dispatcher's entry test
        // (tick A): t -= dt, a negative result stored as 0. Not in strafe, jump or the other states (frozen there).
        if state.strafe.is_none() && state.phase == "robot" {
            let t = state.strafe_timers[0] - dt;
            state.strafe_timers[0] = if t >= 0.0 { t } else { 0.0 };
        }
        if !airborne_phase && state.strafe.is_none() {
            use tf_core::melee::{ability, input, state as id};
            let (w, ab) = (state.input_word, state.ability_bits);
            // Dispatcher 0x44fc10 #2 melee, #4 dodge, #10 block (transform and jump are handled
            // by their own paths above/below).
            // Rows 11/12 (LAB key E = grab 0x800): a grab press on the frame's pickup target
            // starts state 1; while carrying, attack or grab -> state 1 (throw; pole + attack with a
            // poleattack clip = pole attack) instead of melee.
            // Back in state 0 after a recoil that released the held object: holding clears now.
            if std::mem::take(&mut state.knocked_release) {
                state.holding = false;
                state.carry_kind = None;
                state.creature_target = false;
            }
            // Knock request C+0x38 (recoil-and-knockout.md B.2): while holding, the next state-0 tick
            // runs the pickup init (level 2 for a creature, 1 otherwise, overwriting) into recoil.
            if std::mem::take(&mut state.knock_request) && state.holding {
                if let Some(kind) = state.carry_kind {
                    let (_, out) = tf_core::pickup::Pickup::init(tf_core::pickup::descriptor(kind), true, state.creature_target, tf_core::pickup::Request::Knocked, false);
                    let level = out.recoil_level.unwrap_or(1);
                    state.pickup_stats.knocks += 1;
                    if let Some(v) = state.victim.as_mut() {
                        v.level = level;
                        // Bonecrusher (category 14) is forced to recoil2 by the recoil init.
                        let group = if v.category == 14 { Some("recoil2") } else { tf_core::damage::recoil_group(&v.recoil_types, level, v.impact) };
                        state.reaction = group;
                        state.reaction_launch = None;
                    }
                }
            }
            let grab = keys.just_pressed(KeyCode::KeyE);
            let attack = w & input::ATTACK != 0;
            if state.holding && (grab || attack) {
                if let Some(kind) = state.carry_kind {
                    let has_attack = preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("poleattack"));
                    let pole_attack = attack && kind == tf_core::pickup::Kind::Pole && has_attack;
                    let (p, _) = tf_core::pickup::Pickup::init(tf_core::pickup::descriptor(kind), true, false, tf_core::pickup::Request::None, pole_attack);
                    state.pickup = Some(p);
                    if pole_attack {
                        state.pickup_stats.pole_attacks += 1;
                    } else {
                        state.pickup_stats.throw_starts += 1;
                    }
                    state.phase = "pickup".into();
                    state.motion = default();
                    return Ok(());
                }
            }
            // A lying creature in reach (the lab NPC or an AI actor) takes the block descriptor (dispatcher 0x450417).
            let creature = super::creature::target(&state).is_some();
            if grab && !state.holding && state.pickup_candidate.is_none() && creature && !state.pickup_abilities.is_empty() {
                let (p, _) = tf_core::pickup::Pickup::init(tf_core::pickup::BLOCK, false, false, tf_core::pickup::Request::None, false);
                state.pickup = Some(p);
                state.carry_kind = Some(tf_core::pickup::Kind::Block);
                state.creature_target = true;
                state.pickup_stats.starts += 1;
                state.phase = "pickup".into();
                state.motion = default();
                return Ok(());
            }
            if grab && !state.holding {
                if let Some((_, kind)) = state.pickup_candidate {
                    let (p, _) = tf_core::pickup::Pickup::init(tf_core::pickup::descriptor(kind), false, false, tf_core::pickup::Request::None, false);
                    state.pickup = Some(p);
                    state.carry_kind = Some(kind);
                    if let Some(o) = state.host_offer {
                        // He turns to what he takes.
                        state.target_heading_units = tf_core::specials::bearing_units(state.position, o.at);
                    }
                    state.pickup_stats.starts += 1;
                    state.phase = "pickup".into();
                    state.motion = default();
                    return Ok(());
                }
            }
            let melee = !state.holding
                && ((ab & ability::PUNCH != 0 && w & input::ATTACK != 0)
                    || (ab & ability::KICK != 0 && w & (input::ATTACK | input::KICK) != 0));
            // The scheduler's reaction (and a knock) switches to recoil before any input row.
            let from_reaction = state.reaction.is_some();
            let before_clip = preview.clip_name.clone();
            let next = if state.reaction.is_some() {
                reaction_entry(&mut state)
            } else if melee {
                Some(id::MELEE)
            } else if ab & ability::DODGE != 0 && w & input::DODGE != 0 && state.dispatch_cooldown <= 0.0 {
                Some(id::DODGE)
            } else if ab & ability::BLOCK != 0 && w & input::BLOCK != 0 {
                Some(id::BLOCK)
            } else if (keys.just_pressed(KeyCode::KeyG) || state.special_request.is_some()) && !state.special_kinds.is_empty() {
                // LAB: G sets the special input bit (natively AI/boss-only); each press takes the
                // next enabled special, standing in for the boss phase word A+0x7c0. An AI actor's
                // brain names the special its native bit selects (special_request).
                let kind = match state.special_request.filter(|k| state.special_kinds.contains(k)) {
                    Some(k) => k,
                    None => {
                        let k = state.special_kinds[state.special_cycle % state.special_kinds.len()];
                        state.special_cycle += 1;
                        k
                    }
                };
                state.special = Some(match kind {
                    "flail" => Special::Flail(tf_core::specials::Flail::init(state.special_speeds[0]).with_wary(
                        state.category,
                        state.victim.as_ref().map_or(1.0, |v| if v.max_health > 0.0 { v.health / v.max_health } else { 1.0 }),
                    )),
                    "charge" => Special::Charge(tf_core::specials::Charge::init(state.special_speeds[1])),
                    "flame" => Special::Flame(tf_core::specials::FlameAttack::init()),
                    "mad_man" => Special::MadMan(tf_core::specials::MadMan::init(state.run)),
                    "megatron_flame" => {
                        state.weapon_override = Some("MegatronFlame");
                        Special::MegatronFlame(tf_core::specials::MegatronFlame::init())
                    }
                    "electrocute" => {
                        // Init 0x4556d0: the radius-36 search finds the neutral target, which stands
                        // in for a CanBeElectrocuted robot facing the attacker [LAB].
                        let candidates: Vec<_> = state
                            .lab_target
                            .map(|t| tf_core::specials::ElectroCandidate { id: 1, position: t.with_y(0.0), height: t.y * 2.0 })
                            .into_iter()
                            .collect();
                        let mut stats = std::mem::take(&mut state.jump_stats);
                        let mut requested = state.anim_request.take();
                        let mut anim = LabAnim { lib: &lib, source: &source, preview: &mut preview, stats: &mut stats, requested: &mut requested, error: None };
                        let forward = Quat::from_rotation_y(state.heading) * Vec3::Z;
                        let (e, yaw) = tf_core::specials::Electrocute::init(&mut anim, state.position, state.position, forward, state.heading_units, &candidates, time.delta_secs());
                        let error = anim.error.take();
                        state.jump_stats = stats;
                        state.anim_request = requested;
                        if let Some(e) = error {
                            return Err(e);
                        }
                        // Init clamps the actual heading by dt*15360 toward the victim; the mover of the same tick
                        // copies the full bearing into the heading target (0x406c70, A+0x6b0 > 0) and seeks toward it,
                        // and applies the one-tick lunge (target speed SCALE x 1.0 x 0.1 along the raw offset, Y
                        // ignored) unless the old primary clip's LOCKBEFORE gates the mover (0x44a0c7) [COMB-22].
                        state.heading_units = yaw;
                        state.target_heading_units = e.bearing.unwrap_or(yaw);
                        state.motion = default();
                        if !mover_gated(&preview) {
                            let dt = time.delta_secs();
                            state.heading_units = tf_core::facing::ordinary(yaw, state.target_heading_units, dt)?;
                            if let (Some(d), Some(v)) = (e.lunge, state.mover.map(|m| m.velocity)) {
                                let scale = state.actor_scale;
                                state.motion.velocity = Vec3::new(v.x, 0.0, v.z);
                                state.motion.step(Vec3::new(d.x, 0.0, d.z), 1.0, scale, dt)?;
                                let after = state.motion.velocity;
                                if let Some(mover) = state.mover.as_mut() {
                                    mover.velocity.x = after.x;
                                    mover.velocity.z = after.z;
                                }
                                state.electro_lunges += 1;
                            }
                        }
                        let yaw = state.heading_units;
                        state.heading = f32::from(yaw) * (std::f32::consts::TAU / 65536.0);
                        state.electro_victim_state = 0;
                        state.electro_victim_yaw = state.lab_target.map_or(0, |t| tf_core::specials::bearing_units(t, state.position));
                        Special::Electrocute(e)
                    }
                    _ => Special::Sonic(tf_core::specials::SonicBoom::init(state.walk)),
                });
                state.special_seen.push(kind);
                state.special_entries += 1;
                if state.special_seen.last().copied() != Some("electrocute") {
                    state.motion = default();
                }
                state.phase = "special".into();
                return Ok(());
            } else {
                None
            };
            if let Some(next) = next {
                let (dir, _) = match state.stick_override {
                    Some(s) => s,
                    None => lab_stick(&keys, &cameras, pad_stick)?,
                };
                switch_melee(&mut state, &lib, &source, &mut preview, next, dir)?;
                if from_reaction {
                    start_reaction_clip(&mut state, &lib, &source, &mut preview, &before_clip)?;
                }
                state.motion = default();
                return Ok(());
            }
        }
        let camera = cameras.single().map_err(|_| "Missing camera")?;
        let forward = (camera.rotation * Vec3::NEG_Z)
            .with_y(0.0)
            .normalize_or_zero();
        let right = (camera.rotation * Vec3::X).with_y(0.0).normalize_or_zero();
        let axis = |positive, negative| {
            (keys.pressed(positive) as u8 as f32) - (keys.pressed(negative) as u8 as f32)
        };
        // State 0 tick B 0x4507d0 (pad and AI stick): s = movement direction x stick magnitude. The hold
        // C+0x60 counts down first; |s|^2 >= 0.25 (0x67c390) re-arms it to 0.2 s; below that the actor keeps
        // the last s (C+0x64 / 0x68) until the hold has run out, then idles. Run from |s|^2 >= 0.81
        // (0x6838b4) when the run speed is set, else walk. Live 2026-11-27 (loco_bb.csv): a released run
        // walks for about 0.2 s before idling. The LAB keyboard keeps its Shift-run.
        let native_s = match (state.stick_override, pad_raw) {
            (Some((d, m)), _) => Some(d.with_y(0.0).normalize_or_zero() * m),
            // A centred pad stick only matters while the release hold runs; otherwise the LAB keys drive.
            (None, Some(v)) if v != Vec2::ZERO || state.loco_hold > 0.0 => Some(forward * v.y + right * v.x),
            (None, _) => None,
        };
        let native_s = native_s.map(|s| {
            if state.strafe.is_some() {
                // The strafe move reads the stick directly: no release hold, |m|^2 >= 0.16.
                if s.length_squared() >= tf_core::strafe::IDLE_MOVE_SQUARED { s } else { Vec3::ZERO }
            } else {
                state.held_movement(s, time.delta_secs())
            }
        });
        let pad_mag2 = native_s.map_or(0.0, |s| s.length_squared());
        let direction = match native_s {
            Some(s) => s.normalize_or_zero(),
            None => (forward * axis(KeyCode::KeyW, KeyCode::KeyS) + right * axis(KeyCode::KeyD, KeyCode::KeyA)).normalize_or_zero(),
        };
        // Scorponok crawl loop 0x450a93 (state 0, actor type 12): every frame with |stick|^2 >= 0.25
        // and for 0.2 s after (audio-loops-2.md 2.1); 0x99 anim_skorponok_move_lp at the feet.
        if state.has_dig && state.phase == "robot" {
            let mag2 = match (state.stick_override, pad_stick) {
                (Some((_, m)), _) => m * m,
                (None, Some(v)) => v.length_squared(),
                (None, None) => if direction == Vec3::ZERO { 0.0 } else { 1.0 },
            };
            if mag2 >= 0.25 {
                state.crawl_hold = 0.2;
            } else {
                state.crawl_hold -= time.delta_secs();
            }
            if mag2 >= 0.25 || state.crawl_hold > 0.0 {
                let p = state.position;
                state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "actor".into(), position: p, volume_scale: 1.0, pitch_scale: 1.0, sfx: Some(0x99) });
                state.crawl_sound_ticks += 1;
            }
        }
        let running = state.can_run
            && state.strafe.is_none()
            && (keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight) || (native_s.is_some() && pad_mag2 >= 0.81));
        state.aim_yaw = match state.aim_override {
            Some(d) if d.with_y(0.0).length_squared() > 1e-6 => d.x.atan2(d.z),
            // The aim point 0x422780 (the lock target, else the reticle hit) as seen from the actor.
            _ => match state.aim_point.map(|p| (p - state.position).with_y(0.0)) {
                Some(d) if d.length_squared() > 1e-6 => d.x.atan2(d.z),
                _ => forward.x.atan2(forward.z),
            },
        };
        // Strafe: face the aim; strafe_n/strafe_s by the movement sector relative to it.
        let mut strafe_group = None;
        let mut dodge_group: Option<&'static str> = None;
        let scorponok = state.strafe.as_ref().is_some_and(|s| s.kind == tf_core::strafe::Kind::Scorponok);
        // Scorponok speed rate (A+0x4e8 / A+0x6b0 = rate * StrafeForward/BackwardSpeed; 0 while standing).
        let mut strafe_rate = 1.0;
        // Scorponok back-dodge (0x454900 dodge field 2): strafe_dodge_s until it is current at progress 1.0; the
        // heading target A+0x600 is not written meanwhile, and the roll moves by the clip's root motion.
        if scorponok {
            if let Some(mut strafe) = state.strafe.take() {
                if let Some(group) = strafe.dodge_group() {
                    if preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group)) {
                        let mut stats = std::mem::take(&mut state.jump_stats);
                        let r = submit_group(&lib, &source, &mut preview, group, &mut stats);
                        state.jump_stats = stats;
                        r?;
                        let active = preview.group_active(group, false);
                        let progress = preview.primary_layer().map_or(preview.frame_ratio, |p| p.progress);
                        strafe.scorponok_dodge_tick(active, progress, state.heading_units);
                        if active && !state.last_melee_clip.eq_ignore_ascii_case(group) {
                            state.strafe_dodges += 1;
                        }
                        state.last_melee_clip = if active { group.to_string() } else { String::new() };
                        if strafe.dodge_group().is_some() {
                            dodge_group = Some(group);
                        }
                    } else {
                        strafe.scorponok_dodge_tick(true, 1.0, state.heading_units);
                        state.status = format!("Strafe dodge group {group} missing for this character");
                    }
                }
                state.strafe = Some(strafe);
            }
        }
        // Strafe dodge (state 8 tick B): roll by the strafe sector; heading toward the stick within
        // +-90 degrees of the current heading; the roll moves by the clip's root motion.
        if let Some(mut strafe) = (!scorponok).then(|| state.strafe.take()).flatten() {
            // The dodge belongs to state 8's tick B: a jump or fall is another state, which does not run it and starts without it.
            // Both at once fight over the clip: the roll repeats, the landing never ends, and the stick is not read.
            let on_foot = state.jump.is_none_or(|j| j.state == tf_core::jump::State::Ordinary);
            if !on_foot {
                strafe.flags &= !0x38;
            }
            let can = on_foot && state.ability_bits & 0x800 != 0;
            strafe.dodge_enter(state.input_word & tf_core::melee::input::DODGE != 0, can);
            if let Some(group) = strafe.dodge_group() {
                if preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group)) {
                    let mut stats = std::mem::take(&mut state.jump_stats);
                    let r = submit_group(&lib, &source, &mut preview, group, &mut stats);
                    state.jump_stats = stats;
                    r?;
                    // 0x4027e0 / 0x402880 / 0x40e830 read the primary record (ANIM-6).
                    let active = preview.group_active(group, false);
                    let lock = preview.primary_lock_fraction();
                    let t = tf_core::melee::end_threshold(state.stick, lock);
                    let press = state.input_word & tf_core::melee::input::DODGE != 0;
                    let primary_progress = preview.primary_layer().map_or(preview.frame_ratio, |p| p.progress);
                    if let Some(progress) = strafe.dodge_tick(press, active, primary_progress, t, state.roll_times) {
                        if let Some(clip) = preview.clip.as_ref() {
                            let endpoint = clip.original_frame_count as f32 + f32::from(clip.first_frame);
                            preview.clip_frame = (progress * endpoint - 1.0).max(0.0);
                        }
                    }
                    if direction != Vec3::ZERO {
                        let current = i32::from(state.heading_units as i16);
                        let want = (direction.x.atan2(direction.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32;
                        let d = tf_core::melee::wrap16(want - current).clamp(-0x4000, 0x4000);
                        state.target_heading_units = (current + d) as u16;
                    }
                    if active && !state.last_melee_clip.eq_ignore_ascii_case(group) {
                        state.strafe_dodges += 1;
                    }
                    state.last_melee_clip = if active { group.to_string() } else { String::new() };
                    if strafe.dodge_group().is_some() {
                        dodge_group = Some(group);
                    }
                    state.strafe = Some(strafe);
                }
                else {
                    // No roll clip for this character: clear the sub-state (reported).
                    strafe.dodge_tick(false, true, 1.0, 0.0, None);
                    state.status = format!("Strafe dodge group {group} missing for this character");
                    state.strafe = Some(strafe);
                }
            } else {
                state.strafe = Some(strafe);
            }
        }
        // While rolling the clip's root motion moves the actor (LAB: no stick seek).
        let direction = if dodge_group.is_some() { Vec3::ZERO } else { direction };
        if let Some(g) = dodge_group {
            strafe_group = Some(g);
        } else if let Some(mut strafe) = state.strafe.take() {
            let aim_units = (state.aim_yaw * (65536.0 / std::f32::consts::TAU)).trunc() as i32;
            let move_units = (direction.x.atan2(direction.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32;
            let delta = ((move_units - aim_units) as i16) as i32;
            if scorponok {
                // m = movement * A+0x660 (stick magnitude; LAB keys = 1).
                let magnitude = if native_s.is_some() { pad_mag2.sqrt() } else if direction == Vec3::ZERO { 0.0 } else { 1.0 };
                let press = state.input_word & tf_core::melee::input::DODGE != 0;
                let can = state.ability_bits & 0x800 != 0;
                let (group, rate) = strafe.scorponok_group(magnitude * magnitude, magnitude, delta, state.heading_units, press, can);
                strafe_group = Some(group);
                strafe_rate = rate;
            } else {
                strafe_group = Some(strafe.locomotion_group(direction.length_squared(), delta));
            }
            state.strafe = Some(strafe);
            // Scorponok crawl in the strafe state 0x454da5 (state 8 tick B, no dodge running): 0x99 on
            // frames with |stick|^2 >= 0.16000001 (0x6838c8), no hold (audio-loops-2.md 2.2). The
            // charge-weapon modes 1..5 return before it (not reached by the lab strafe).
            if state.has_dig {
                let mag2 = match (state.stick_override, pad_stick) {
                    (Some((_, m)), _) => m * m,
                    (None, Some(v)) => v.length_squared(),
                    (None, None) => if direction == Vec3::ZERO { 0.0 } else { 1.0 },
                };
                if mag2 >= f32::from_bits(0x3e23_d70b) {
                    let p = state.position;
                    state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "actor".into(), position: p, volume_scale: 1.0, pitch_scale: 1.0, sfx: Some(0x99) });
                    state.crawl_sound_ticks += 1;
                }
            }
        }
        // A+0x660, the stick's length: over 1 on a keyboard diagonal.
        let stick = if native_s.is_some() { pad_mag2.sqrt() } else if direction == Vec3::ZERO { 0.0 } else { 1.0 };
        let speed = match strafe_group {
            _ if scorponok && strafe_group.is_some() && dodge_group.is_none() => match strafe_group {
                Some("strafe_n") => strafe_rate * state.strafe_speeds[0],
                Some("strafe_s") => strafe_rate * state.strafe_speeds[1],
                // Standing / turning: movement (0,0,0,1) and A+0x6b0 = 0.
                _ => 0.0,
            },
            // The strafe move does not normalise the stick, the run does (live suburbs1: 15.9 m/s at 1.0, 21.8 at 1.4).
            Some("strafe_s") => state.strafe_speeds[1] * stick,
            Some(_) => state.strafe_speeds[0] * stick,
            None if running => state.run,
            None => state.walk,
        };
        let actor_scale = state.actor_scale;
        // Native tick phases A-C: dispatcher/state update, state movement, airborne
        // refresh. Space is a LAB mapping for input bit 0x8000.
        if let Err(error) = sync_profile(&mut state, &preview) {
            if state.jump_stats.profile_error.is_none() {
                state.jump_stats.profile_error = Some(error);
            }
        }
        let mut jump_state = tf_core::jump::State::Ordinary;
        if let (Some(mut mover), Some(mut jump)) = (state.mover, state.jump) {
            let has = |g: &str| preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(g));
            // 0x40e830: the primary entry's LOCKBEFORE as a clip fraction (frames when > 1).
            let primary_lock = preview.primary_lock_fraction();
            let view = tf_core::jump::AnimationView {
                launch_mapped: has("jump_launch"),
                cycle_mapped: has("jump_cycle"),
                land_mapped: has("jump_land"),
                // 0x4027e0(jump_land, allowBlend 1) in 0x467490 / 0x4679e0 (ebx = 1 there).
                land_active: preview.group_active("jump_land", true),
                primary_progress: preview.primary_layer().map_or(preview.frame_ratio, |p| p.progress),
                request_locked: false,
                slam_mapped: has("jump_slam"),
                slam_land_mapped: has("jump_slam_land"),
                slam_fall_mapped: has("jump_slam_fall"),
                slam_active: preview.clip_name.eq_ignore_ascii_case("jump_slam"),
                slam_land_active: preview.clip_name.eq_ignore_ascii_case("jump_slam_land"),
                strafe_jump_mapped: has("strafejump_enter") && has("strafejump_fall") && has("strafejump_land"),
                strafe_enter_active: preview.clip_name.eq_ignore_ascii_case("strafejump_enter"),
                strafe_land_active: preview.clip_name.eq_ignore_ascii_case("strafejump_land"),
                // T: 0.95 by default for jump; the entry LOCKBEFORE when the stick is pushed.
                end_threshold: if state.stick > 0.5 && primary_lock > 0.0 { primary_lock } else { 0.95 },
                lock_before: primary_lock,
            };
            // Attack press while in the jump state sets 0x10000 (slam) and 0x20000 (double jump).
            let air_attack = matches!(jump.state, tf_core::jump::State::Jump { .. } | tf_core::jump::State::StrafeJump { .. })
                && keys.just_pressed(KeyCode::KeyJ);
            let input = tf_core::jump::Input {
                jump: keys.just_pressed(KeyCode::Space),
                slam: air_attack,
                air_action: air_attack,
                strafing: state.strafe.is_some(),
                fire: keys.pressed(KeyCode::KeyU) || keys.pressed(KeyCode::KeyI),
                // A+0x590: no jump with his hands full.
                busy: state.holding,
                direction: Vec2::new(direction.x, direction.z),
                magnitude: stick,
                strafe_target: if mover_gated(&preview) { Vec2::ZERO } else { Vec2::new(direction.x, direction.z) * (speed * actor_scale * 0.1) },
                ..default()
            };
            let definition = state.jump_definition;
            jump.rough_ground = state.rules.unstick;
            let events = jump.update(&definition, &input, &view, &mut mover, dt)?;
            let mut cues: Vec<bool> = Vec::new();
            let mut launch_landed = false;
            for event in events {
                use tf_core::jump::{Event, State};
                let stats = &mut state.jump_stats;
                match event {
                    Event::Impulse { applied: true } => stats.impulses += 1,
                    Event::Impulse { applied: false } => stats.rejected_impulses += 1,
                    Event::StateChanged { to: State::Fall, .. } => stats.falls += 1,
                    Event::LandingSound { .. } => stats.landings += 1,
                    Event::JumpSound { .. } => stats.jump_sounds += 1,
                    Event::LandingCue { slam } => {
                        stats.landing_cues += 1;
                        cues.push(slam);
                    }
                    Event::LaunchLanded => launch_landed = true,
                    Event::Unsupported(what) => {
                        if !stats.unsupported.iter().any(|u| u == what) {
                            stats.unsupported.push(what.into());
                        }
                    }
                    _ => {}
                }
            }
            if launch_landed {
                // Launch landing 0x423720 (0x4237a1..0x423837): A+0xa54 < -15 (0x6810ac) -> heavy: decal
                // 0x505500 size 3.0, punchfloor1 one-shot at A+0xa60, thump (15, 7.5); else
                // decal 1.5, FootImpact one-shot, thump (15, 1.25). A+0xa54 is the ground-contact vertical
                // speed, not the fall speed: live -0.05..-0.07 on the ground and at a jump landing
                // (live-session 18), so static ground is never heavy [LAB: contact speed 0]; A+0xa60 =
                // the foot contact point (2.28 below the body centre live).
                let contact_vy = 0.0f32;
                let heavy = contact_vy < -15.0;
                let at = state.mover.map_or(state.position, |m| m.foot());
                state.particle_starts.push(Fx::burst(if heavy { "punchfloor1" } else { "FootImpact" }, at));
                // The decal is laid at the body point 0x4026f0 = the foot (A+0x9f0 = centre offset, ai-movement.md 9.5).
                state.decal_requests.push((at, if heavy { 3.0 } else { 1.5 }));
                state.thumps.push((at, 15.0, if heavy { 7.5 } else { 1.25 }));
                state.launch_landings[usize::from(heavy)] += 1;
                state.launch_landings[2] += 1;
            }
            for slam in cues {
                // Jump / fall landings 0x467683 / 0x467a91 and the slam touchdown 0x46786a.
                let c = if slam { tf_core::camera_shake::SLAM } else { tf_core::camera_shake::IMPACT };
                let vy = state.landing_vy();
                state.shake(tf_core::camera_shake::Kind::ImpactByFall(c, vy));
            }
            jump_state = jump.state;
            if jump.state == tf_core::jump::State::Ordinary {
                // Ordinary movement callback: the grounded seek writes actor planar velocity.
                state.motion.velocity = Vec3::new(mover.velocity.x, 0.0, mover.velocity.z);
                state.motion.step(direction, speed, actor_scale, dt)?;
                mover.velocity.x = state.motion.velocity.x;
                mover.velocity.z = state.motion.velocity.z;
            } else if let Some(heading) = jump.heading_direction {
                state.target_heading_units = ((heading.x.atan2(heading.z)
                    * (65536.0 / std::f32::consts::TAU))
                    .trunc() as i32) as u16;
            }
            // Phase D: submit the persistent requested group (lock-rejected requests retry).
            if let Some(id) = jump.requested_group {
                let group = group_name(id)?;
                let mut stats = std::mem::take(&mut state.jump_stats);
                // A+0x1b28 is one-shot: the dispatch clears it after the first submission (0x42467b).
                let result = if std::mem::take(&mut jump.requested_flags) & 1 != 0 {
                    snap(&lib, &source, &mut preview, group, &mut stats)
                } else {
                    submit_group(&lib, &source, &mut preview, group, &mut stats)
                };
                state.jump_stats = stats;
                result?;
                if preview.clip_name.eq_ignore_ascii_case(group) && jump.state == tf_core::jump::State::Ordinary {
                    jump.requested_group = None;
                }
            }
            state.mover = Some(mover);
            state.jump = Some(jump);
        } else {
            let delta = state.motion.step(direction, speed, actor_scale, dt)?;
            state.position += delta;
        }
        state.phase = match jump_state {
            tf_core::jump::State::Ordinary => "robot",
            tf_core::jump::State::Jump { .. } | tf_core::jump::State::StrafeJump { .. } => "jump",
            tf_core::jump::State::Fall => "fall",
        }
        .into();
        state.motion_heading_units = state.heading_units;
        // Facing copy 0x406c70 and heading seek 0x4ab1f0: chosen here, applied in the mover after the
        // animation clock (apply_root_motion), where the LOCKBEFORE gate reads this tick's progress.
        let candidate = if jump_state == tf_core::jump::State::Ordinary && scorponok && dodge_group.is_some() {
            // Scorponok dodging: A+0x600 is not written (the yaw is computed and dropped, 0x454f54).
            None
        } else if jump_state == tf_core::jump::State::Ordinary && dodge_group.is_some() {
            // The strafe dodge wrote its own target above.
            None
        } else if let (tf_core::jump::State::Ordinary, Some(group)) = (jump_state, strafe_group) {
            let units = |yaw: f32| ((yaw * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
            let aim = units(state.aim_yaw);
            if scorponok {
                Some(aim)
            } else {
                // Strafe move 0x451000: the legs face the travel direction, the waist turns to the aim.
                state.aim_mode = true;
                let lock_waist = state.ability_bits & tf_core::strafe::LOCK_WAIST != 0;
                Some(tf_core::strafe::facing(group, lock_waist, units(direction.x.atan2(direction.z)), aim))
            }
        } else if let (tf_core::jump::State::Ordinary, true, Some(t)) = (jump_state, direction.length_squared() == 0.0, state.face_target) {
            // AI face target (`A+0x6a0` from `E+0x1d8`) seeks through the ordinary heading kernel.
            let d = t - state.position;
            (d.with_y(0.0).length_squared() > 1e-6).then(|| ((d.x.atan2(d.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16)
        } else if jump_state == tf_core::jump::State::Ordinary && direction.length_squared() > 0.0 {
            // Camera-relative target selection remains a lab input mapping.
            // Native atan lookup is still pending; the subsequent seek uses
            // the measured wrapped-angle kernel instead of instant facing.
            Some(((direction.x.atan2(direction.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16)
        } else {
            None
        };
        state.heading_seek = Some(candidate);
        if jump_state != tf_core::jump::State::Ordinary {
            return Ok(());
        }
        if let Some(group) = strafe_group {
            // Strafe groups switch directly (the scalar crossfade covers idle/walk/run only).
            if !preview.clip_name.eq_ignore_ascii_case(group) {
                if preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group)) {
                    play(&lib, &source, &mut preview, group)?;
                } else {
                    state.status = format!("Strafe group {group} missing for this character");
                }
            }
            return Ok(());
        }
        if let (true, Some(kind)) = (state.holding, state.carry_kind) {
            // Carry mode (state-0 ctor 0x40e5c0): the descriptor's idle/walk, no running.
            let d = tf_core::pickup::descriptor(kind);
            let group = if direction == Vec3::ZERO { d.idle } else { d.walk };
            state.pickup_stats.carry_ticks += 1;
            if !preview.clip_name.eq_ignore_ascii_case(group) && preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(group)) {
                let mut stats = std::mem::take(&mut state.jump_stats);
                let result = submit_group(&lib, &source, &mut preview, group, &mut stats);
                state.jump_stats = stats;
                result?;
            }
            return Ok(());
        }
        let group = if direction == Vec3::ZERO {
            "idle"
        } else if running {
            "run"
        } else {
            "walk"
        };
        // State 0 requests its locomotion group every tick through the ordinary request path: a
        // non-locomotion primary (a jump clip, a melee *out clip reached through NEXTANIM ... GROUP)
        // keeps playing until its lock permits the request (live 2026-11-27: punchcombo1out runs to its
        // LOCKBEFORE 0.5 before idle takes over).
        let leaving_jump = JUMP_GROUPS
            .iter()
            .any(|g| preview.clip_name.eq_ignore_ascii_case(g))
            || !["idle", "combat_idle", "walk", "run", ""].iter().any(|g| preview.clip_name.eq_ignore_ascii_case(g));
        {
            let mut stats = std::mem::take(&mut state.jump_stats);
            let handled = in_flight_request(&mut preview, group, &mut stats);
            state.jump_stats = stats;
            if handled?.is_some() {
                return Ok(());
            }
        }
        if leaving_jump {
            let mut stats = std::mem::take(&mut state.jump_stats);
            let permitted = lock_permits(&mut preview, group, &mut stats);
            state.jump_stats = stats;
            if permitted?.is_none() {
                return Ok(());
            }
        }
        if preview.clip_name != group || preview.needs_locomotion_start() {
            super::character::play_locomotion(
                &source.0,
                super::selected(&lib),
                group,
                &mut preview,
            )?;
        }
        Ok(())
    })();
    if let Err(error) = result {
        state.status = error.clone();
        preview.animation_error = Some(error);
        state.enabled = false;
    }
}
/// Ordinary authored displacement follows this tick's sampled animation and uses
/// the orientation captured before the facing seek. Display scale is applied later.
pub fn apply_root_motion(mut state: ResMut<Control>, preview: Res<Preview>, time: Res<Time>) {
    state.root_displacement = Vec3::ZERO;
    let dt = time.delta_secs();
    let strafing = state.phase == "robot" && state.strafe.as_ref().is_some_and(|s| s.kind == tf_core::strafe::Kind::Ordinary);
    if std::mem::replace(&mut state.strafe_was, strafing) && !strafing && state.enabled {
        // Strafe exit 0x450f80: the body takes over the waist's yaw.
        let h = state.aim_twist.exit_heading(state.heading_units);
        state.heading_units = h;
        state.target_heading_units = h;
        state.motion_heading_units = h;
        state.heading = f32::from(h) * (std::f32::consts::TAU / 65536.0);
    }
    if state.heading_seek.is_none() && matches!(state.phase.as_str(), "attack" | "block" | "counter" | "dodge" | "recoil" | "pickup") && !mover_gated(&preview) {
        // The mover's heading seek is not a state-0 step: in these states it goes on toward the target they were
        // entered with (live suburbs1: exponent 8.89 in states 1 and 4).
        state.heading_seek = Some(None);
    }
    if let Some(candidate) = state.heading_seek.take() {
        // Mover gate 0x44a040 on this tick's progress (after the clock advance): while the primary
        // clip's LOCKBEFORE is above it, the facing copy and the heading seek are skipped. The root
        // delta below uses the pre-seek heading (motion_heading_units).
        if mover_gated(&preview) {
            let phase = state.phase.clone();
            *state.lock_gate.entry(phase).or_default() += 1;
        } else {
            if let Some(t) = candidate {
                state.target_heading_units = t;
            }
            let seek = match (state.aim_mode, state.category) {
                (false, _) => tf_core::facing::ordinary(state.heading_units, state.target_heading_units, dt),
                (true, 12) => tf_core::facing::with_exponent(state.heading_units, state.target_heading_units, dt, tf_core::strafe::AIM_SEEK_CATEGORY_12),
                (true, _) => tf_core::facing::with_exponent(state.heading_units, state.target_heading_units, dt, tf_core::strafe::AIM_SEEK),
            };
            match seek {
                Ok(h) => state.heading_units = h,
                Err(e) => state.status = e.to_string(),
            }
            state.heading = f32::from(state.heading_units) * (std::f32::consts::TAU / 65536.0);
        }
    }
    if state.enabled && state.car.is_none() && state.flight.is_none() {
        seek_waist(&mut state, dt);
    }
    if state.enabled && state.creature.held {
        // Carried creature: its body is the grabber's carry link, placed by the grabber's CARRYPOS attach 0x408040 at
        // the frame's pose (+2.0 up, velocity zeroed); no mover step of its own.
        let pose = state.grabber_view.as_ref().and_then(|g| g.carry_pose);
        if let (Some(pose), Some(m)) = (pose, state.mover.as_mut()) {
            super::creature::hold(m, pose);
            let (foot, centre) = (m.foot(), m.position);
            state.position = foot;
            state.follow_centre = Some(centre);
        }
        state.root_history = default();
        state.stuck_time = 0.0;
        return;
    }
    let physical = state.enabled
        && matches!(state.phase.as_str(), "robot" | "jump" | "fall" | "attack" | "recovery" | "transform_start" | "to_robot" | "transform_land" | "block" | "counter" | "dodge" | "recoil" | "special" | "climb"
            | "dig_dive" | "dig_fail" | "dig_success" | "underground" | "dig_emerge" | "picked_up" | "pickup");
    // Mover rate 0x4069c0 steps 6-7 during the transform out and the skid: the hold A+0x438 keeps
    // the velocity (rate 0, counted down while grounded); otherwise while the skid timer A+0x410 runs
    // the seek is 1 - 2^(-0.25 dt) toward a stopped target [target INFERRED zero]. Live: 43.1 -> 37.9
    // over the first 0.74 s, flat for 0.5 s from 0.76 s, then the 4 s half-life until the timer ends.
    let grounded = state.mover.is_some_and(|m| m.support.supported);
    let held = physical && state.v2r_hold > 0.0 && grounded;
    if held {
        state.v2r_hold -= time.delta_secs();
    }
    // 0x463ef0: while A+0x434 > 0 it is counted down; with A+0x62c bit 12 the skid sparks 0x44ae70 run.
    if state.push_timer > 0.0 {
        state.push_timer -= time.delta_secs();
        if state.push_skid {
            if let Some(m) = state.mover.filter(|m| m.support.supported && m.body_velocity.length_squared() > 1.0) {
                let foot = m.foot();
                let side = Vec3::new(state.heading.cos(), 0.0, -state.heading.sin()) * 0.7;
                for p in [foot - side, foot + side] {
                    state.particle_starts.push(Fx::rate("CarImpact1", p, 15.0));
                    state.particle_starts.push(Fx::rate("CarSparks1", p, 60.0));
                }
                state.push_skid_ticks += 1;
            }
        }
    }
    if physical && !held && matches!(state.phase.as_str(), "to_robot" | "transform_land") && state.skid_timer > 0.0 {
        let keep = 2f32.powf(-0.25 * time.delta_secs());
        if let Some(m) = state.mover.as_mut() {
            m.velocity.x *= keep;
            m.velocity.z *= keep;
        }
    }
    let flyback = state.recoil.as_ref().is_some_and(|r| r.group == "flybackinair");
    // A released picked-up victim (flight, landing) has no move of its own: zero target, SEEK10 while grounded, rate
    // 0 in the air and during the 0.5 s push hold of the throw's 0x404c80 [INFERRED: state 2 has no speed slot].
    if physical && !held && (matches!(state.phase.as_str(), "attack" | "recovery" | "transform_start" | "block" | "counter" | "dodge" | "picked_up" | "pickup") || (state.phase == "recoil" && !flyback)) {
        // Melee states (0x44a040 with 0x4069c0): planar target velocity = 0.1 x scale x the homing gap
        // (speed 1.0), zero without a homing target or while the gate holds (the primary clip's raw
        // LOCKBEFORE > progress: every shipped combo has 1.0, so the creep only acts once the clip has
        // reached its end); seeked with SEEK10 while grounded, kept unchanged while airborne (rate 0).
        // Clip root motion moves them on top.
        let gated = mover_gated(&preview);
        if gated {
            let phase = state.phase.clone();
            *state.lock_gate.entry(phase).or_default() += 1;
        }
        let homing = if state.phase == "attack" && !gated { state.melee_homing } else { None };
        let scale = state.actor_scale;
        let k = 1.0 - (-10.0 * time.delta_secs()).exp2();
        if let Some(m) = state.mover.as_mut() {
            if m.support.supported {
                let target = homing.map_or(Vec3::ZERO, |d| d * (0.1 * scale));
                m.velocity.x += (target.x - m.velocity.x) * k;
                m.velocity.z += (target.z - m.velocity.z) * k;
            }
        }
    }
    if physical && state.phase == "climb" && state.wall.on_wall {
        // 0x4069c0 on the wall, after the driver wrote A+0x810: the on-wall bit (A+0x628 bit 24;
        // not airborne, launch bit cleared by the wall hit) selects SEEK10 [0x71867c] = 1 - 2^(-10 dt),
        // and the planar velocity seeks a zero target (vertical untouched). Live (climb-live.md): x and
        // z both read ~3.1 % under the driver command at ~200 fps, vy exact [target 0 = Observed fit;
        // A+0x6b0 not read]. Per tick here: x 0.891 at 60 Hz (the original is frame-rate dependent).
        let k = 1.0 - (-10.0 * time.delta_secs()).exp2();
        if let Some(m) = state.mover.as_mut() {
            m.velocity.x -= m.velocity.x * k;
            m.velocity.z -= m.velocity.z * k;
        }
    }
    // 0x4069c0 after its seek, on every frame with ground support: the contact friction against the support normal
    // A+0xa70 (controller ground normal here [INFERRED mapping]); only bites while moving into the ground (uphill).
    if physical && !state.wall.on_wall {
        let n = state.extras.ground_normal;
        let friction = if state.character_name.eq_ignore_ascii_case("starscream") {
            tf_core::mover::STARSCREAM_FRICTION
        } else {
            tf_core::mover::ACTOR_FRICTION
        };
        // The outer gravity stage (0x406a02: vy += frame step x A+0x4ec when the body gravity bit +0x2a & 4 is set)
        // runs before this friction natively, so the friction sees the downward vy even on flat ground: the planar
        // speed loses min(|t|, 9.8 dt x 0.04) per frame, a steady 0.392 m/s per s at any frame rate, and a run
        // plateaus 0.0566 m/s under its target (live: Megatron 27.9415 / 28, Ironhide 19.942 / 20, Jazz 16.06 /
        // 16.117; Frida on 0x4069c0, ROS-6). The port's solver adds that stage itself, so the friction is evaluated
        // on the velocity with it and the solver is handed the equivalent pre-gravity velocity.
        let dt = time.delta_secs();
        if let Some(m) = state.mover.as_mut() {
            if m.support.supported && n.w != 0.0 {
                let g = if m.body_gravity { dt * tf_core::mover::OUTER_GRAVITY } else { 0.0 };
                let v = Vec3::new(m.velocity.x, m.velocity.y + g, m.velocity.z);
                let out = tf_core::mover::contact_friction(v, n.truncate(), friction);
                m.velocity = Vec3::new(out.x, out.y - g, out.z);
            }
        }
    }
    // HOST RULE, not native.
    if physical && state.rules.limit_fall && let Some(m) = state.mover.as_mut() {
        m.velocity.y = m.velocity.y.max(-super::host::FALL_LIMIT);
    }
    if physical {
        // Climb: jump_on_roof's planar root carries the vault past its planned end (suburbs1 rows 3518-3530).
        let ordinary_root = matches!(state.phase.as_str(), "robot" | "climb" | "attack" | "block" | "counter" | "dodge" | "recoil" | "special" | "pickup"
            | "dig_dive" | "dig_fail" | "dig_success" | "underground" | "dig_emerge")
            && preview.current_root.is_some()
            && preview.playing;
        let root = if ordinary_root { root_delta(&mut state, &preview) } else {
            state.root_history = default();
            Ok(Vec3::ZERO)
        };
        // The mover ends by building the yaw basis A+0x8f0 from the heading (0x44a546); the next root step uses it.
        state.motion_heading_units = state.heading_units;
        // A+0x300 term (0x406850): on wall no term; a written point pulls by the whole gap from the
        // actor position A+0x920 (foot); the first unset tick after a point sets gravity again (the
        // other unset ticks leave the host's own gravity handling alone [LAB]).
        let point = state.pull.take();
        let pull = if state.wall.on_wall {
            Some(tf_core::solver::Pull::OnWall)
        } else if let Some(p) = point {
            Some(tf_core::solver::Pull::Gap(p - state.position))
        } else if state.pull_was_set {
            Some(tf_core::solver::Pull::Unset)
        } else {
            None
        };
        state.pull_was_set = point.is_some();
        let bare = std::mem::take(&mut state.pull_ignores_target) && point.is_some();
        // StuckTime inputs: the requested displacement A+0x9e0 = actor velocity x dt + authored root
        // + the A+0x300 gap (the step's proposed move), against the solved body velocity.
        let requested_velocity = state.mover.map(|m| m.velocity);
        let gap = match pull {
            Some(tf_core::solver::Pull::Gap(g)) => g,
            _ => Vec3::ZERO,
        };
        // A+0x504 (0x416f20): the body's vertical speed just before the physics step.
        state.pre_step_vy = state.mover.map_or(0.0, |m| m.body_velocity.y);
        let was_supported = state.mover.is_none_or(|m| m.support.supported);
        let free = pull.is_none() && !state.wall.on_wall;
        let solved = root.and_then(|root| {
            state.root_displacement = root;
            let Control { mover, world, bare_world, extras, solver_stats, dynamic_shapes, body_contacts, body_presses, .. } = &mut *state;
            let world = if bare {
                bare_world.get_or_insert_with(|| super::course::world())
            } else {
                world.get_or_insert_with(player_world)
            };
            match mover.as_mut() {
                Some(m) => {
                    let mut log = tf_core::solver::Log::default();
                    // The contact generator's edge cache is the one global table (props::edge_cache_load) [COLL-4].
                    extras.edge_cache = super::props::edge_cache_load();
                    let result = tf_core::solver::step_controller_dynamic(m, extras, world, dynamic_shapes, time.delta_secs(), root, pull, &mut log)
                        .map(|_| Some(m.foot()));
                    super::props::edge_cache_store(extras.edge_cache);
                    solver_stats.approximate_contacts += log.stats.approximate_contacts;
                    solver_stats.cast_iteration_caps += log.stats.cast_iteration_caps;
                    solver_stats.dynamic_hits += log.stats.dynamic_hits;
                    body_contacts.append(&mut log.body_contacts);
                    body_presses.extend(log.step_down_press);
                    result
                }
                None => Ok(None),
            }
        });
        match solved {
            Ok(Some(foot)) => {
                if free && state.rules.unstick { hold_when_wedged(&mut state, time.delta_secs()) } else { state.wedge = default() }
                follow_body(&mut state);
                // Hard contact landing decal 0x405618 (ground-contact update 0x4054a0): airborne -> grounded this tick
                // with body vy < -15: size 1.0 at the contact point [INFERRED: vy = the pre-step body speed].
                if !was_supported && state.mover.is_some_and(|m| m.support.supported) && state.pre_step_vy < -15.0 {
                    state.decal_requests.push((foot, 1.0));
                }
                if let (Some(p), Some(Special::Electrocute(e))) = (point, state.special.as_ref()) {
                    if e.main_entered {
                        state.electro_max_residual = state.electro_max_residual.max((p - foot).length());
                    }
                }
                let airborne_phase = state.phase == "jump" || state.phase == "fall";
                let stats = &mut state.jump_stats;
                stats.peak_foot = stats.peak_foot.max(foot.y);
                if airborne_phase {
                    let takeoff = *stats.takeoff.get_or_insert(foot);
                    stats.peak_planar = stats
                        .peak_planar
                        .max((foot - takeoff).with_y(0.0).length());
                } else {
                    stats.takeoff = None;
                }
            }
            Ok(None) => {
                let root = state.root_displacement;
                state.position += root;
            }
            Err(error) => {
                state.status = error;
                state.enabled = false;
            }
        }
        let dt = time.delta_secs();
        if let (Some(v0), Some(m), true) = (requested_velocity, state.mover, dt > 0.0) {
            let requested = (v0 * dt + state.root_displacement + gap).with_y(0.0).length() / dt;
            state.stuck_time = tf_core::ai::stuck_time(state.stuck_time, requested, m.body_velocity.with_y(0.0).length(), dt);
            state.stuck_max = state.stuck_max.max(state.stuck_time);
        }
        thrown_creature_tail(&mut state, dt);
        return;
    }
    // Vehicle forms: StuckTime A+0xb8c grows while the car's blocked time C+0x184 > 0.15 (0x6562a0,
    // ai-vehicles.md 0.8), else resets.
    let blocked = state.car.as_ref().is_some_and(|c| c.car.ai_blocked_time > 0.15);
    state.stuck_time = if blocked { state.stuck_time + time.delta_secs() } else { 0.0 };
    state.root_history = default();
    thrown_creature_tail(&mut state, time.delta_secs());
}

/// HOST RULE, not native: held between steep faces, by a rock's edge or by another body he falls faster and faster
/// without moving, and stays in the air (or in the strafe jump's roll) for good, as none of these counts as ground.
/// The original's levels have no such places; a foreign world has. What stops a fall is ground.
#[derive(Clone, Copy, Debug, Default)]
pub struct Wedge {
    last: [Vec3; 4],
    ticks: u8,
    /// Where he is held.
    at: Option<Vec3>,
    pub holds: u32,
    /// Ticks a roof has kept him from rising, and how often one took his speed.
    roof: u8,
    pub roofs: u32,
}
fn hold_when_wedged(state: &mut Control, dt: f32) {
    let airborne = state.phase == "jump" || state.phase == "fall";
    let Control { mover: Some(m), wedge: w, extras, .. } = state else { return };
    // The stick adds speed in the air, against a rock without end. No more than he really moves; a little for the push.
    if airborne && w.ticks > 0 && dt > 0.0 {
        let real = (m.position - w.last[0]).with_y(0.0).length() / dt;
        let planar = m.velocity.with_y(0.0).clamp_length_max(real.max(8.0));
        m.velocity = Vec3::new(planar.x, m.velocity.y, planar.z);
    }
    let at = m.position;
    // Under a roof the original keeps the upward speed until gravity has used it up (character-solver.md, the
    // recorded ceiling jump), and he hangs there meanwhile. The first tick of a jump has not moved him yet.
    let blocked = airborne && dt > 0.0 && m.velocity.y > 2.0 && (at.y - w.last[0].y) / dt < 0.2 * m.velocity.y;
    w.roof = if blocked { w.roof + 1 } else { 0 };
    if w.roof >= 2 {
        m.velocity.y = 0.0;
        m.body_velocity.y = 0.0;
        w.roof = 0;
        w.roofs += 1;
    }
    // On the steepest slope he covers more than 0.7 of what he would fall; this is less than 0.3.
    let far = -1.2 * m.velocity.y * dt;
    let near = w.ticks >= 4 && w.last.iter().all(|p| p.distance(at) < far);
    w.last.rotate_right(1);
    w.last[0] = at;
    w.ticks = (w.ticks + 1).min(4);
    if m.support.current_contact {
        w.at = None;
        return;
    }
    // Rising: a jump gets him out.
    if m.velocity.y > 0.0 {
        w.at = None;
        w.ticks = 0;
        return;
    }
    if w.at.is_some_and(|p| p.distance(at) > 0.4) {
        w.at = None;
    }
    if w.at.is_none() {
        if !near || m.velocity.y > -3.0 {
            return;
        }
        w.at = Some(at);
        w.holds += 1;
        m.velocity.x = (at.x - w.last[3].x) / (3.0 * dt);
        m.velocity.z = (at.z - w.last[3].z) / (3.0 * dt);
    }
    m.velocity.y = 0.0;
    m.body_velocity.y = 0.0;
    m.support.supported = true;
    m.support.current_contact = true;
    m.support.missed_contacts = 0;
    m.support.launch_motion = false;
    extras.ground_normal = Vec3::Y.extend(1.0);
}

/// After the body step of a thrown creature (AI actor): the grabber-ignore pair with the thrower and the thrown bit /
/// whoosh (creature.rs), against the thrower's capsule of this tick.
fn thrown_creature_tail(state: &mut Control, dt: f32) {
    if !(state.creature.thrown || state.creature.ignore.is_some()) {
        return;
    }
    let Some(m) = state.mover else { return };
    let thrower = state.grabber_view.as_ref().and_then(|g| g.body);
    state.creature.ignore_tick(&m, thrower.as_ref(), dt);
    let emitter = format!("ai{}-whoosh", state.actor_index);
    let mut loops = std::mem::take(&mut state.loops_wanted);
    state.creature.thrown_tick(&m, thrower.as_ref(), &emitter, &mut loops);
    state.loops_wanted = loops;
}
/// Mover gate 0x44a0b4: the primary clip's raw LOCKBEFORE (entry +0x74, default -1, no frame
/// conversion) strictly above its progress rob+0x98.
fn mover_gated(preview: &Preview) -> bool {
    preview.primary_layer().is_some_and(|p| preview.entries[p.entry].lock_before > p.progress)
}

/// The mover's waist seeks (0x44a3b6..0x44a534), toward the aim point as seen from the actor position.
fn seek_waist(state: &mut Control, dt: f32) {
    let units = |yaw: f32| ((yaw * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
    let (aim, pitch) = match state.aim_point.map(|p| p - state.position) {
        Some(d) if d.with_y(0.0).length_squared() > 1e-6 => (units(d.x.atan2(d.z)), tf_core::waist::pitch_target(d.y, d.with_y(0.0).length())),
        _ => (units(state.aim_yaw), 0),
    };
    let heading = state.heading_units;
    if let Err(e) = state.aim_twist.seek(heading, aim, pitch, dt) {
        state.status = e.to_string();
    }
    // A flaming special writes its own pitch (0x4070d0 from 0x452b0f).
    if state.phase != "special" {
        state.aim_pitch_units = i32::from(state.aim_twist.pitch);
    }
}
/// Ordinary authored displacement for this tick, rotated by the pre-seek heading.
fn root_delta(state: &mut Control, preview: &Preview) -> Result<Vec3, String> {
    let native_heading = -(i32::from(state.motion_heading_units as i16));
    let basis =
        Mat3::from_mat4(tf_core::rotation::from_units([0, native_heading, 0])) * state.actor_scale;
    state
        .root_history
        .step(
            preview.current_root,
            preview.incoming_root,
            preview.root_weight,
            basis,
        )
        .map(|native_delta| native_delta * Vec3::new(1.0, 1.0, -1.0))
        .map_err(Into::into)
}
pub fn place(
    state: Res<Control>,
    preview: Res<Preview>,
    lib: Res<Library>,
    mut transforms: Query<&mut Transform, Without<LabCamera>>,
    mut cameras: Query<&mut Transform, With<LabCamera>>,
    native: Res<super::camera::Native>,
) {
    if !state.enabled || preview.selected != Some(lib.selected) {
        return;
    }
    if let Some(root) = preview.root {
        if let Ok(mut t) = transforms.get_mut(root) {
            // A stable robot-derived display scale is shared by all forms.
            // Actor placement/camera are lab controls, not native camera or physics parity.
            t.translation = state.position * state.scale + Vec3::Y * crate::lift();
            t.rotation = state
                .car_rotation
                .filter(|_| state.car.is_some() || state.flight.is_some())
                .unwrap_or(Quat::from_rotation_y(state.heading));
            if state.phase == "to_robot" {
                if let Some(vehicle) = state.transfer_rotation {
                    t.rotation = vehicle.slerp(t.rotation, 1.0 - state.transfer_blend.clamp(0.0, 1.0));
                }
            }
            t.scale = Vec3::splat(state.scale);
        }
    }
    // The native camera rig (camera.rs) places the camera unless TF_LAB_CAMERA=1.
    if let (Ok(mut camera), false, false) = (cameras.single_mut(), state.ai, native.0) {
        camera.translation = state.camera_origin + state.position * state.scale;
    }
}

impl Control {
    /// A+0x920: the body (capsule) centre, the controller position (live 2026-10-19: 2.30 above the
    /// model root for BumbleBee). `position` is the foot.
    pub fn body_centre(&self) -> Vec3 {
        self.mover.map_or(self.position, |m| self.follow_centre.unwrap_or(m.position))
    }

    /// Queue a camera shake from this actor (applied by the player's camera).
    pub fn shake(&mut self, kind: tf_core::camera_shake::Kind) {
        let r = tf_core::camera_shake::Request { kind, at: self.position, player: !self.ai, actor_scale: self.shake_scale };
        self.shake_requests.push(r);
    }

    /// v = min(body vy, A+0x504): the body's vertical speed now and before the last physics step. Live
    /// 2026-10-19: a flat jump landing leaves amp ~1.0 channels, i.e. v ~ 0 when the state sees it.
    pub fn landing_vy(&self) -> f32 {
        self.mover.map_or(0.0, |m| m.body_velocity.y).min(self.pre_step_vy)
    }

    /// A LAB hit from a size-3 attacker 4 units ahead (the X / Z / C keys' path), e.g. IMPACT_SHOCKWAVE.
    pub fn lab_hit(&mut self, impact: &'static str) {
        self.pending_hit = Some(impact);
    }

    /// Face a world direction at once (heading, heading units, target heading).
    pub fn face(&mut self, dir: Vec3) {
        if dir.with_y(0.0).length_squared() < 1e-6 {
            return;
        }
        let units = ((dir.x.atan2(dir.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
        self.heading_units = units;
        self.target_heading_units = units;
        self.heading = f32::from(units) * (std::f32::consts::TAU / 65536.0);
    }

    /// Whether a level-3 hit (LAB key C) maps to a flyback through this character's RecoilTypes.
    pub fn recoil_types_flyback(&self) -> bool {
        tf_core::melee::recoil_group(&self.recoil_types, 3, false) == Some("flybackinair")
    }
}

/// EnableAbility name -> definition +0x1b4 bit (parser 0x4084c0; the +0x1b8 word is not needed
/// by the ported melee states).
fn ability_bit(name: &str) -> u32 {
    const BITS: [(&str, u32); 30] = [
        ("Walk", 0x1), ("Run", 0x2), ("PickupPole", 0x4), ("PickupBlock", 0x8), ("PickupSmall", 0x10),
        ("Block", 0x20), ("Transform", 0x40), ("Kick", 0x80), ("Punch", 0x100), ("Shoot", 0x200),
        ("Strafe", 0x400), ("StrafeDodge", 0x800), ("StrafeTurn", 0x1000), ("Dodge", 0x2000),
        ("Jump", 0x4000), ("JumpSlam", 0x8000), ("DoubleJump", 0x1_0000), ("StrafeJump", 0x2_0000),
        ("Fall", 0x4_0000), ("Climb", 0x8_0000), ("ClimbOver", 0x10_0000), ("KickToPunch", 0x20_0000),
        ("RapidBlockAttack", 0x40_0000), ("ChargeUpWeapons", 0x100_0000), ("IdleShootAnims", 0x200_0000),
        ("PickedUp", 0x400_0000), ("FlyBack", 0x800_0000), ("LockWaist", 0x1000_0000),
        ("PreventRecoil", 0x2000_0000), ("TransformSkid", 0x4000_0000),
    ];
    if name.eq_ignore_ascii_case("FlyBackLandOnFeet") {
        return 0x8000_0000;
    }
    BITS.iter().find(|(n, _)| n.eq_ignore_ascii_case(name)).map_or(0, |(_, b)| *b)
}

/// LAB stick: WASD relative to the camera (digital, magnitude 0 or 1).
fn lab_stick(keys: &ButtonInput<KeyCode>, cameras: &Query<&Transform, With<LabCamera>>, pad: Option<Vec2>) -> Result<(Vec3, f32), String> {
    let camera = cameras.single().map_err(|_| "Missing camera")?;
    let forward = (camera.rotation * Vec3::NEG_Z).with_y(0.0).normalize_or_zero();
    let right = (camera.rotation * Vec3::X).with_y(0.0).normalize_or_zero();
    if let Some(v) = pad {
        // Gamepad left stick: camera-relative, magnitude unclamped (about 1.41 on a full diagonal
        // after the circle -> square mapping, controls.md 2.2).
        return Ok(((forward * v.y + right * v.x).normalize_or_zero(), v.length()));
    }
    let axis = |p: KeyCode, n: KeyCode| keys.pressed(p) as u8 as f32 - keys.pressed(n) as u8 as f32;
    let dir = (forward * axis(KeyCode::KeyW, KeyCode::KeyS) + right * axis(KeyCode::KeyD, KeyCode::KeyA)).normalize_or_zero();
    Ok((dir, if dir == Vec3::ZERO { 0.0 } else { 1.0 }))
}

/// The robot animation controller as seen by the native melee states.
struct LabAnim<'a> {
    lib: &'a Library,
    source: &'a Source,
    preview: &'a mut Preview,
    stats: &'a mut JumpStats,
    requested: &'a mut Option<String>,
    error: Option<String>,
}

impl LabAnim<'_> {
    /// The group whose clip plays for a logical group (Preview::group_remap).
    fn mapped(&self, group: &str) -> String {
        self.preview.group_remap.get(&group.to_ascii_lowercase()).cloned().unwrap_or_else(|| group.to_string())
    }
}

impl tf_core::melee::Anim for LabAnim<'_> {
    fn request(&mut self, group: &str) {
        *self.requested = Some(group.to_string());
        if self.has(group) {
            let g = self.mapped(group);
            if let Err(e) = submit_group(self.lib, self.source, self.preview, &g, self.stats) {
                self.error = Some(e);
            }
        }
    }
    /// Flags 5 = snap | force (see `snap`): recoil init / re-hit, the flyback chain rows, pickedup_struggle,
    /// climb_down.
    fn force(&mut self, group: &str) {
        *self.requested = Some(group.to_string());
        let g = self.mapped(group);
        if self.has(group) {
            if let Err(e) = snap(self.lib, self.source, self.preview, &g, self.stats) {
                self.error = Some(e);
            }
        }
    }
    fn has(&self, group: &str) -> bool {
        let g = self.mapped(group);
        self.preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(&g))
    }
    /// 0x4027e0 with allowBlend 0 (ANIM-6): the group's clip is the primary record +0x84, which flips to a
    /// crossfaded request only at the blend end.
    fn active(&self, group: &str) -> bool {
        self.preview.group_active(&self.mapped(group), false)
            || (self.requested.as_deref().is_some_and(|r| r.eq_ignore_ascii_case(group)) && !self.has(group))
    }
    /// 0x402880: the primary record's progress +0x98.
    fn progress(&self) -> f32 {
        match self.requested.as_deref() {
            Some(r) if !self.has(r) => 1.0,
            _ => self.preview.primary_layer().map_or(self.preview.frame_ratio, |p| p.progress),
        }
    }
    fn lock_before(&self) -> f32 {
        self.preview.primary_lock_fraction()
    }
}

/// One tick of the active melee state (tick A then tick B, as the actor tick runs them).
fn run_melee(state: &mut Control, lib: &Library, source: &Source, preview: &mut Preview, dt: f32) -> Result<tf_core::melee::Step, String> {
    // The homing turn (tick B 0x451930 step 1) runs once in `control` before this call.
    let mut alternate = state.combo_alternate;
    let mut rng = state.melee_rng.take().unwrap_or_else(|| tf_core::firing::Lcg::new(0));
    let mut stats = std::mem::take(&mut state.jump_stats);
    let mut requested = state.anim_request.take();
    // Read before the animation host borrows the preview (the flyback wall ray).
    let has_wall_clip = preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("recoilhitwall"));
    let clip_frame_now = preview.clip_frame;
    let mut anim = LabAnim { lib, source, preview, stats: &mut stats, requested: &mut requested, error: None };
    let mut ctx = tf_core::melee::Ctx {
        input: state.input_word,
        stick: state.stick,
        dt,
        abilities: state.ability_bits,
        player: true,
        holding: false,
        alternate: &mut alternate,
        rng: &mut rng,
    };
    let mut step = tf_core::melee::Step::default();
    match state.phase.as_str() {
        "attack" => {
            if let Some(m) = state.melee.as_mut() {
                m.tick_a(&mut anim);
                step = m.tick_b(&mut ctx, &mut anim);
                let clip = anim.preview.clip_name.clone();
                if !clip.eq_ignore_ascii_case(&state.last_melee_clip) {
                    if let Some(i) = tf_core::melee::COMBO.iter().position(|g| g.eq_ignore_ascii_case(&clip)) {
                        state.combo_hits[i] += 1;
                    }
                    state.last_melee_clip = clip;
                }
            }
        }
        "block" => {
            if let Some(b) = state.block.as_mut() {
                b.tick_a(&ctx);
                step = b.tick_b(&ctx, &mut anim);
            }
        }
        "counter" => {
            if let Some(c) = state.counter.as_mut() {
                step = c.tick(&ctx, &mut anim);
            }
        }
        "dodge" => {
            if let Some(d) = state.dodge.as_mut() {
                step = d.tick_b(&ctx, &mut anim, state.roll_times);
            }
        }
        "recoil" => {
            // The recoil rows read the player-controlled bit A+0x62c bit 14 (AI lie 3 s, get-up
            // requests, the 0.8 block-out gate).
            ctx.player = !state.ai;
            // Flight-direction wall ray (flybackinair and recoilhitwall ticks).
            let group = state.recoil.as_ref().map_or("", |r| r.group);
            let frame = clip_frame_now;
            let flight = state.flyback_dir;
            let health = state.victim.as_ref().map_or(f32::MAX, |v| v.health);
            let wall = state.recoil_wall_normal(has_wall_clip, group, frame, super::actors::course_ray_hit);
            let facts = tf_core::melee::FlybackFacts {
                grounded: state.mover.is_some_and(|m| m.support.supported),
                body_speed: state.mover.map_or(0.0, |m| m.body_velocity.length()),
                alive: health > 1.0,
                land_on_feet: state.land_on_feet,
                into_recover: state.into_recover,
                wall,
                flight_dir: flight,
                clip_frame: frame,
                wall_interrupt_frame: state.hit_wall_interrupt_frame,
                horizontal_speed: state.mover.map_or(0.0, |m| m.body_velocity.with_y(0.0).length()),
                health_positive: health > 0.0,
                no_air_death: matches!(state.category, 24 | 25),
                ground_object: false,
                body_vy: state.mover.map_or(0.0, |m| m.body_velocity.y),
            };
            // Tick B head: flybackdie runs the death explosion 0x44c8b0 first.
            if group == "flybackdie" {
                let p = if anim.preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("flybackdie")) { anim.preview.frame_ratio } else { 1.0 };
                death_explosion(state, p);
            }
            if let Some(r) = state.recoil.as_mut() {
                step = r.tick_a(&ctx, &anim);
                if step.next.is_none() {
                    step = if r.group.starts_with("flyback") || r.group == "recoilhitwall" {
                        r.flyback_tick(&ctx, &mut anim, facts)
                    } else {
                        r.tick_b(&ctx, &mut anim)
                    };
                }
            }
            // A wall hit: heading from the wall normal and the impact shake.
            let hit = state.recoil.as_mut().and_then(|r| {
                let f = r.face.take()?;
                r.wall_shake = false;
                Some((f, r.group))
            });
            if let Some((f, g)) = hit {
                state.wall_groups.push(g);
                let u = ((f.x.atan2(f.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
                state.heading_units = u;
                state.target_heading_units = u;
                state.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
                state.wall_hits += 1;
                state.shake(tf_core::camera_shake::Kind::Impact(tf_core::camera_shake::IMPACT));
            }
            // flybackgetup snaps the heading to the stored get-up heading every tick (no turn rate).
            if let (Some(h), true) = (state.getup_heading, state.recoil.as_ref().is_some_and(|r| r.group == "flybackgetup")) {
                state.heading_units = h;
                state.target_heading_units = h;
                state.heading = f32::from(h) * (std::f32::consts::TAU / 65536.0);
            }
        }
        _ => {}
    }
    let error = anim.error.take();
    state.combo_alternate = alternate;
    state.melee_rng = Some(rng);
    state.jump_stats = stats;
    state.anim_request = requested;
    if let Some(e) = error {
        return Err(e);
    }
    Ok(step)
}

/// State switch 0x405090 for the melee family: exit the old state, init the new one.
/// Recoil scheduler reaction entry (0x438da0 -> state 0xf, init 0x467b20): the camera shake for a
/// player-controlled victim, the light recoil or flyback launch; returns the state to switch to.
fn reaction_entry(state: &mut Control) -> Option<u8> {
    use tf_core::melee::state as id;
    let group = state.reaction.take()?;
    let launch = state.reaction_launch.take();
    // Init 0x467b20: heading A+0x5fe = A+0x600 = yaw(body point - hit source A+0x2a0) for every group,
    // so the victim faces the source (facing = -(sin h, cos h) natively).
    if let Some((_, source)) = launch {
        let towards = (source - state.body_centre()).with_y(0.0);
        if towards.length_squared() > 1e-8 {
            let h = towards.x.atan2(towards.z);
            state.heading = h;
            state.heading_units = ((h * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
            state.heading = f32::from(state.heading_units) * (std::f32::consts::TAU / 65536.0);
            state.target_heading_units = state.heading_units;
        }
    }
    // Recoil init 0x467b20 shakes a player-controlled victim (0x467cc7 / 0x467d48).
    if !state.ai {
        state.shake(tf_core::camera_shake::Kind::Impact(tf_core::camera_shake::IMPACT));
    }
    // Recoil scheduler 0x438da0 reaction (from a LAB hit through tf_core::damage).
    let level = 0;
    match Some(group) {
        Some(g @ ("recoil1" | "recoil2")) => {
            state.recoil = Some(tf_core::melee::Recoil::init(g));
            *state.recoil_entries.entry(g).or_default() += 1;
            knock_release(state);
            Some(id::RECOIL)
        }
        Some("flybackinair") => {
            // Init 0x467b20: launch away from the facing (the source), scaled by the impulse
            // table entry 0x6b6f00[victim + 6 attacker] (1.0 for a knock without a source).
            state.recoil = Some(tf_core::melee::Recoil::init("flybackinair"));
            *state.recoil_entries.entry("flybackinair").or_default() += 1;
            knock_release(state);
            let facing = Vec3::new(state.heading.sin(), 0.0, state.heading.cos());
            // C+0x30: the flight heading, away from the hit source (the actor faces it).
            state.flyback_dir = -facing;
            let table = launch.map_or(1.0, |(t, _)| t);
            let kick = tf_core::melee::flyback_launch(facing, state.flyback_up, state.flyback_force, table);
            if let Some(m) = state.mover.as_mut() {
                m.velocity += kick;
                m.body_velocity += kick;
                m.support.launch();
            }
            // 0x405350 -> 0x404c80: the hold A+0x438 = 0.5; skid flag 0.
            state.v2r_hold = 0.5;
            state.push_skid = false;
            state.flybacks += 1;
            Some(id::RECOIL)
        }
        other => {
            // 0x406e40 returns only recoil1 / recoil2 / flybackinair; anything else is "none" (0x97) and the recoil
            // init leaves at once (damage-recoil-death.md 2.3) [Observed]: no state switch. Counted, not hidden.
            state.status = format!("Reaction {other:?} (level {level}): none, recoil init leaves at once (0x406e40)");
            None
        }
    }
}

/// The recoil init 0x467b20 force-requests its group; the animation controller activates it on the
/// frame after the scheduler fired, which is this tick (the port's scheduler runs at the end of the
/// previous one). Live fight1.csv: BumbleBee's recoil clip 16 ms after the hit, 5 ms (one frame) after
/// state 0xf. A forced request restarts the group when it is the playing clip (a light re-hit).
fn start_reaction_clip(state: &mut Control, lib: &Library, source: &Source, preview: &mut Preview, before: &str) -> Result<(), String> {
    let Some(g) = state.recoil.as_ref().map(|r| r.group) else { return Ok(()) };
    let mapped = preview.group_remap.get(&g.to_ascii_lowercase()).cloned().unwrap_or_else(|| g.to_string());
    if !preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(&mapped)) {
        return Ok(());
    }
    play(lib, source, preview, &mapped)?;
    if before.eq_ignore_ascii_case(&mapped) {
        state.recoil_restarts += 1;
    }
    state.reaction_clip_starts += 1;
    Ok(())
}

/// Native vehicle frames per fixed tick when no override is set: 1 in play (one car or air frame per 30 Hz
/// tick = the original at 30 fps, its accurate rate; user 2026-12-21), 3 at the 60 Hz autotest tick (the
/// ~180 fps feel the vehicle scenarios were calibrated on, user 2026-11-28).
fn default_vehicle_frames() -> u32 {
    if super::tick::tick_hz() < super::tick::AUTOTEST_HZ { 1 } else { 3 }
}

/// Car frames per fixed tick (see the car update): [`default_vehicle_frames`], `TF_CAR_FRAMES=N` overrides
/// (1 = the original at the tick rate).
pub fn car_frames() -> u32 {
    static FRAMES: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *FRAMES.get_or_init(|| std::env::var("TF_CAR_FRAMES").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or_else(default_vehicle_frames).max(1))
}

/// Air frames per fixed tick (see the flight update): [`default_vehicle_frames`], `TF_AIR_FRAMES=N`
/// overrides (1 = the original at the tick rate).
pub fn air_frames() -> u32 {
    static FRAMES: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *FRAMES.get_or_init(|| std::env::var("TF_AIR_FRAMES").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or_else(default_vehicle_frames).max(1))
}

fn switch_melee(
    state: &mut Control,
    lib: &Library,
    source: &Source,
    preview: &mut Preview,
    next: u8,
    stick_dir: Vec3,
) -> Result<(), String> {
    use tf_core::melee::state as id;
    let old = std::mem::take(&mut state.phase);
    if old == "recoil" && next != id::RECOIL {
        recoil_exit_remap(state, preview);
    }
    if old == "dodge" {
        state.dispatch_cooldown = tf_core::melee::DODGE_COOLDOWN;
    }
    let counter_group = state.block.as_ref().and_then(|b| b.counter);
    state.melee = None;
    state.block = None;
    state.counter = None;
    state.dodge = None;
    let idle = if preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("combat_idle")) { "combat_idle" } else { "idle" };
    match next {
        id::MELEE => {
            state.last_melee_clip.clear();
            let mut alternate = state.combo_alternate;
            let mut rng = state.melee_rng.take().unwrap_or_else(|| tf_core::firing::Lcg::new(0));
            let ctx = tf_core::melee::Ctx {
                input: state.input_word,
                stick: state.stick,
                dt: 0.0,
                abilities: state.ability_bits,
                player: true,
                holding: false,
                alternate: &mut alternate,
                rng: &mut rng,
            };
            // Contextual auto-kick test (init 0x43afc0): a point (capsule radius A+0xa48 + 4) ahead of the
            // body point; a mask-0x80 entity within 3.0 of it [LAB: the lab props] and no live other actor
            // (mask 0x200 query, entity type 6) within 6.0 [LAB: the other actors' body points].
            let radius = state.mover.map_or(state.body_radius, |m| m.profile.radius);
            let forward = Quat::from_rotation_y(state.heading) * Vec3::Z;
            // Body point 0x4026f0 = the foot (ai-movement.md 9.5), so the 3.0 / 6.0 spheres sit at foot height.
            let foot = state.mover.map_or(state.position, |m| m.foot());
            let point = foot + forward * (radius + 4.0);
            let near = |p: &Vec3, r: f32| (*p - point).length() < r;
            let auto_kick = state.kickables.iter().any(|p| near(p, 3.0)) && !state.melee_candidates.iter().any(|p| near(p, 6.0));
            if auto_kick {
                state.auto_kicks += 1;
            }
            state.melee = Some(tf_core::melee::Melee::init(&ctx, auto_kick));
            state.melee_rng = Some(rng);
            state.attacks += 1;
            state.phase = "attack".into();
            state.recoil = None;
        }
        id::BLOCK => {
            state.block_entries += 1;
            state.block = Some(tf_core::melee::Block::init_for(false, state.category));
            state.recoil = None;
            // Init 0x4545f0 force-requests the idle group with flags 5 (0x45462f / 0x454635: snap | force).
            let mut stats = std::mem::take(&mut state.jump_stats);
            let result = snap(lib, source, preview, idle, &mut stats);
            state.jump_stats = stats;
            result?;
            state.phase = "block".into();
        }
        id::COUNTER => {
            state.counter = Some(tf_core::melee::Counter { group: counter_group.unwrap_or("blockcounter") });
            state.phase = "counter".into();
        }
        id::DODGE => {
            state.dodge_entries += 1;
            // Init 0x4544b0: heading to the stick direction when pushed past 0.5.
            // MOVE-5 (live 2026-12-02, dodgeaxes): the roll heading is exactly camera yaw + stick angle (D +90.0,
            // W+D +44.6, A -89.9 deg), so the 16-bit heading A+0x5fe and the target A+0x600 snap too, not only the
            // float (the turn still in progress used to win: up to 36 deg off).
            if state.stick > 0.5 && stick_dir != Vec3::ZERO {
                let yaw = stick_dir.x.atan2(stick_dir.z).rem_euclid(std::f32::consts::TAU);
                let units = (yaw * (65536.0 / std::f32::consts::TAU)) as u32 as u16;
                state.heading_units = units;
                state.target_heading_units = units;
                state.motion_heading_units = units;
                state.heading = f32::from(units) * (std::f32::consts::TAU / 65536.0);
            }
            state.dodge = Some(tf_core::melee::Dodge::default());
            state.phase = "dodge".into();
        }
        id::RECOIL => {
            state.phase = "recoil".into();
        }
        id::DEATH => {
            // flybackhitfloor / flybackdie -> state 0x10 (the flybackdie clip keeps playing).
            state.recoil = None;
            enter_death(state);
        }
        id::FALL => {
            return Err("flyback fall exit 0x468b57 (ground object A+0x998) is not hosted".into());
        }
        _ => {
            state.recoil = None;
            state.phase = "robot".into();
            // Exit 0x40eb00 requests the idle group through the ordinary request path, so the
            // clip's NEXTANIM ... GROUP redirect (e.g. punchcombo1out) plays.
            let mut stats = std::mem::take(&mut state.jump_stats);
            let before = preview.clip_name.clone();
            let result = submit_group(lib, source, preview, idle, &mut stats);
            state.jump_stats = stats;
            result?;
            if preview.clip_name.eq_ignore_ascii_case(&before) && !before.eq_ignore_ascii_case(idle) {
                // Lock rejected: the ordinary state keeps requesting idle.
                state.pending = None;
            }
        }
    }
    Ok(())
}

/// A running special state.
#[derive(Debug, Clone)]
pub enum Special {
    Flail(tf_core::specials::Flail),
    Charge(tf_core::specials::Charge),
    Sonic(tf_core::specials::SonicBoom),
    Flame(tf_core::specials::FlameAttack),
    MegatronFlame(tf_core::specials::MegatronFlame),
    MadMan(tf_core::specials::MadMan),
    Electrocute(tf_core::specials::Electrocute),
}

impl Special {
    pub fn name(&self) -> &'static str {
        match self {
            Special::Flail(_) => "flail",
            Special::Charge(_) => "charge",
            Special::Sonic(_) => "sonic",
            Special::Flame(_) => "flame",
            Special::MegatronFlame(_) => "megatron_flame",
            Special::MadMan(_) => "mad_man",
            Special::Electrocute(_) => "electrocute",
        }
    }
}

impl Control {
    fn flame_target_offset(&self) -> Option<Vec3> {
        // A manually controlled lab actor uses the range target. AI reads the local player.
        let target = if self.ai { self.player_position } else { self.lab_target };
        target.map(|t| t - self.position)
    }

    fn stationary_weapon_heading(&self, flaming: bool, stick: Vec3, magnitude: f32) -> Option<u16> {
        // [INFERRED] Keep honoring the script's faceopp during the slow flame turn.
        // The ordinary stationary facing path is bypassed while a special is active.
        if flaming && self.ai {
            if let Some(target) = self.face_target {
                if (target - self.position).with_y(0.0).length_squared() > 1e-6 {
                    return Some(tf_core::specials::bearing_units(self.position, target));
                }
            }
        }
        (magnitude > 0.5).then(|| tf_core::specials::bearing_units(Vec3::ZERO, stick))
    }
}

#[test]
fn stationary_flame_follows_the_script_face_target() {
    let mut state = Control::default();
    state.ai = true;
    state.position = Vec3::new(9.0, 0.0, 11.0);
    state.face_target = Some(Vec3::new(0.0, 2.0, 11.0));
    assert_eq!(state.stationary_weapon_heading(true, Vec3::ZERO, 0.0), Some(0xc000));
    state.face_target = Some(Vec3::new(9.0, 0.0, 14.0));
    assert_eq!(state.stationary_weapon_heading(true, Vec3::ZERO, 0.0), Some(0));
    assert_eq!(state.stationary_weapon_heading(false, Vec3::ZERO, 0.0), None);
    state.face_target = Some(state.position + Vec3::Y);
    assert_eq!(state.stationary_weapon_heading(true, Vec3::ZERO, 0.0), None);
    state.ai = false;
    state.face_target = Some(Vec3::ZERO);
    assert_eq!(state.stationary_weapon_heading(true, Vec3::X, 1.0), Some(0x4000));
    assert_eq!(state.stationary_weapon_heading(true, Vec3::X, 0.5), None);
}

#[test]
fn flame_pitch_tracks_the_player_instead_of_the_range_target() {
    let mut state = Control::default();
    state.position = Vec3::new(3.0, 7.0, 5.0);
    state.lab_target = Some(state.position - Vec3::Y);
    state.player_position = Some(state.position + Vec3::Y);
    assert_eq!(state.flame_target_offset(), Some(-Vec3::Y));
    state.ai = true;
    assert_eq!(state.flame_target_offset(), Some(Vec3::Y));
    state.player_position = None;
    assert_eq!(state.flame_target_offset(), None);
}

/// One tick of the special state: animation and locomotion through the native helpers, the
/// sonic boom ring, and the LAB release exit (natively these states end only on a hit).
#[allow(clippy::too_many_arguments)]
fn run_special(
    state: &mut Control,
    lib: &Library,
    source: &Source,
    preview: &mut Preview,
    keys: &ButtonInput<KeyCode>,
    stick_dir: Vec3,
    stick_mag: f32,
    dt: f32,
) -> Result<(), String> {
    let Some(mut special) = state.special.take() else {
        state.phase = "robot".into();
        return Ok(());
    };
    let mut stats = std::mem::take(&mut state.jump_stats);
    let mut requested = state.anim_request.take();
    let mut anim = LabAnim { lib, source, preview, stats: &mut stats, requested: &mut requested, error: None };
    let mut boom = false;
    let held = keys.pressed(KeyCode::KeyG) || state.special_request.is_some();
    let mut weapon = None;
    let movement = match &mut special {
        Special::Flail(f) => {
            // 0x452ba0: the gap to the player (an AI flailer; a lab player flailer has no player to read).
            let gap = state.ai.then_some(()).and(state.player_body).map(|(p, r)| (p.distance(state.position) - (r + state.body_radius)).max(0.0));
            f.tick(&mut anim, stick_dir, stick_mag, gap, dt)
        }
        Special::Charge(c) => c.tick(&mut anim, stick_dir, stick_mag, dt),
        Special::Sonic(sb) => {
            // In range: the neutral lab target stands within 75 units + radii of the lab start.
            let out = sb.tick(&mut anim, stick_dir, stick_mag, true, "walk", "idle", dt);
            boom = out.boom;
            out.movement
        }
        Special::Flame(f) => {
            weapon = Some(f.tick(&mut anim, held, state.flame_target_offset(), dt));
            None
        }
        Special::MegatronFlame(m) => {
            weapon = Some(m.tick(&mut anim, held, dt));
            None
        }
        Special::MadMan(m) => {
            // LAB: a G-driven Ironhide counts as the boss category 7 and G held as boss phase 0
            // (release = phase change: leave after weapons_down). Fire inputs: U (0x08), I (0x10).
            let out = m.tick(&mut anim, true, held, keys.pressed(KeyCode::KeyU), keys.pressed(KeyCode::KeyI), stick_dir, stick_mag, dt);
            let movement = out.movement;
            weapon = Some(out);
            movement
        }
        Special::Electrocute(e) => {
            let target = state.lab_target.unwrap_or(state.position);
            let victim = tf_core::specials::ElectroVictim {
                can_be_electrocuted: true,
                airborne: false,
                state: state.electro_victim_state,
                yaw_units: state.electro_victim_yaw,
                position: target.with_y(0.0),
                height: target.y * 2.0,
            };
            let out = e.tick(&mut anim, state.heading_units, state.position, &victim, dt);
            state.electro_look = out.point;
            state.pull = out.point;
            state.pull_ignores_target = out.point.is_some();
            match out.victim {
                Some(tf_core::specials::VictimCommand::Electrocuted) => state.electro_victim_state = 0x16,
                Some(tf_core::specials::VictimCommand::Recoil) => {
                    // The recoil's type is not set by the electrocute code; by default it resolves to none, so the
                    // victim goes 0x16 -> 0xf -> state 0 within the tick and plays no recoil clip [Observed static,
                    // COMB-22; a hit during the electrocution could change it, INFERRED].
                    state.electro_victim_state = 0;
                    state.electro_recoils += 1;
                }
                None => {}
            }
            if state.electro_victim_state == 0x16 {
                state.electro_victim_yaw = tf_core::specials::electrocuted_heading(state.electro_victim_yaw, state.heading_units, dt);
            }
            weapon = Some(tf_core::specials::WeaponOut { exit: out.exit, ..Default::default() });
            None
        }
    };
    let error = anim.error.take();
    state.jump_stats = stats;
    state.anim_request = requested;
    if let Some(e) = error {
        return Err(e);
    }
    if boom {
        // TICK-2: the ring manager (systems table [0x7403b0] index 13, after the actor manager at index 8)
        // runs its first frame in the frame the boom fires, after every actor, and 0x505810 applies the pulse
        // at once (it calls the area pass 0x507460), so the victims react on their next tick. Tick the new
        // ring once here (its later frames tick at the head of the actor tick); combat::resolve applies the
        // pulse at the head of the next tick, as before.
        let mut ring = tf_core::specials::BoomRing::start(state.position);
        if let Some(r) = ring.tick(dt) {
            state.boom_pulses.push((ring.centre, r));
        }
        state.boom = ring.active.then_some(ring);
        state.booms += 1;
        // Sonic release (BumbleBee categories 3/4): bb_shockwave_blast (executable string 0x683750).
        state.sound_requests.push("bb_shockwave_blast".into());
    }
    let mut slow_turn = false;
    let mut weapon_exit = None;
    if let Some(out) = &weapon {
        state.special_flame = out.flame;
        state.special_shots.extend(out.shot);
        state.flame_sound_ticks += u32::from(out.flame_sound);
        if out.flame_sound {
            // fire_md + veh_megatron_jet_afterburn_lp at the actor (both LOOP samples).
            for name in ["fire_md", "veh_megatron_jet_afterburn_lp"] {
                state.loops_wanted.push(super::audio::LoopRequest { name: name.into(), emitter: "actor".into(), position: state.position, volume_scale: 1.0, pitch_scale: 1.0, sfx: None });
            }
        }
        state.charge_effects += u32::from(out.charge_effect);
        if out.charge_effect {
            // ChargeBB A+0x1b1c (actor-particle-slots.md 2.5): emitted at 60 / s at the model while the
            // charge clip runs, yawed to the heading [sonic boom chunk handling LAB].
            let heading = i32::from(state.heading_units.wrapping_add(0x8000));
            let p = state.position;
            state.particle_starts.push(Fx::rate("ChargeBB", p, 60.0).rotated([0, heading, 0]));
        }
        if let Some(p) = out.pitch_target {
            // LAB: set directly (native seeks A+0x5f8 with the global seek factor, 0x4070d0).
            state.aim_pitch_units = p;
        }
        slow_turn = out.slow_turn;
        weapon_exit = Some(out.exit);
        if movement.is_none() {
            if let Some(heading) = state.stationary_weapon_heading(slow_turn, stick_dir, stick_mag) {
                state.target_heading_units = heading;
            }
        }
    }
    // Velocity locomotion with the ordinary seek (def scale x speed x 0.1).
    if let (Some(mover), Some((dir, speed))) = (state.mover.as_mut(), movement) {
        state.motion.velocity = Vec3::new(mover.velocity.x, 0.0, mover.velocity.z);
        let actor_scale = state.actor_scale;
        state.motion.step(dir, speed, actor_scale, dt)?;
        mover.velocity.x = state.motion.velocity.x;
        mover.velocity.z = state.motion.velocity.z;
        state.target_heading_units = ((dir.x.atan2(dir.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
    } else if let Some(mover) = state.mover.as_mut() {
        mover.velocity.x = 0.0;
        mover.velocity.z = 0.0;
    }
    // The heading follows the move direction through the ordinary seek (special-states.md 1).
    // A+0x62c & 0x800 while flaming: exponent 4 (20 for category 12) instead of 8.89 (traversal.md).
    state.heading_units = if slow_turn {
        tf_core::facing::with_exponent(state.heading_units, state.target_heading_units, dt, 4.0)?
    } else {
        tf_core::facing::ordinary(state.heading_units, state.target_heading_units, dt)?
    };
    state.heading = f32::from(state.heading_units) * (std::f32::consts::TAU / 65536.0);
    // Megatron (8): the charge / flail / flame tick A leave for state 0 when the boss phase word is not
    // theirs (0x40f2b0 / 0x40ef80 / 0x40f8a0: p != 0 / 1 / 2), whatever the input (live specials-live.md:
    // the charge left on the frame a thrown hit in the delay set p = 4). AI actors only: a lab player Megatron
    // has no phase driver; others keep the LAB release.
    let megatron = (state.category == 8 && state.ai)
        .then(|| state.victim.as_ref().map(|v| v.boss.phase))
        .flatten()
        .and_then(|p| match special {
            Special::Charge(_) => Some(p != 0),
            Special::Flail(_) => Some(p != 1),
            Special::MegatronFlame(_) => Some(p != 2),
            _ => None,
        });
    let exit = match megatron {
        Some(leave) => leave || weapon_exit.unwrap_or(false),
        None => weapon_exit.unwrap_or_else(|| tf_core::specials::lab_release_exit(held).next.is_some()),
    };
    if exit {
        // Exits: flame 0x40eeb0 (A+0x480 = 0.1 strafe re-entry delay), Megatron flame 0x43b1e0
        // (fresh records from the saved names).
        if matches!(special, Special::MegatronFlame(_)) {
            state.weapon_override = None;
        }
        if matches!(special, Special::Flame(_)) {
            state.strafe_timers[0] = state.strafe_timers[0].max(0.1);
            state.aim_pitch_units = 0;
        }
        state.phase = "robot".into();
        state.pending = Some("idle".into());
    } else {
        state.special = Some(special);
    }
    Ok(())
}

#[derive(Debug, Clone, Default)]
pub struct ClimbStats {
    pub attaches: u32,
    pub push_offs: u32,
    pub vaults: u32,
    pub vault_ends: u32,
    pub hang_ends: u32,
    pub climb_ticks: u32,
    /// The last vault split (native frame) and the foot position at the vault end (lab).
    pub vault_plan: Option<tf_core::climb::VaultPlan>,
    pub vault_end: Option<Vec3>,
    pub max_foot: f32,
    pub subs: std::collections::BTreeSet<u8>,
    pub groups: std::collections::BTreeSet<String>,
}

impl ClimbStats {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({"attaches": self.attaches, "push_offs": self.push_offs, "vaults": self.vaults, "vault_ends": self.vault_ends, "hang_ends": self.hang_ends, "climb_ticks": self.climb_ticks, "max_foot": self.max_foot, "subs": self.subs, "groups": self.groups, "vault_plan": self.vault_plan.map(|p| serde_json::json!({"turned": [p.turned.0, p.turned.1], "origin": p.origin.to_array(), "headroom": p.headroom, "roof": p.roof, "target": p.target.to_array(), "dy": p.dy, "dh": p.dh, "remaining": p.remaining, "rise": p.motion.rise, "forward": p.motion.forward, "rise_rate": p.motion.rise_rate, "forward_rate": p.motion.forward_rate, "root_y": p.motion.root_y})), "vault_end": self.vault_end.map(|v| v.to_array())})
    }
}

/// Leave state 3 for state 0 (0x405630 / push off): gravity back on, idle requested.
fn leave_climb(state: &mut Control) {
    state.extras.step_down_disabled = false;
    state.climb = None;
    state.vault = None;
    state.wall.on_wall = false;
    state.wall.hang = false;
    if let Some(m) = state.mover.as_mut() {
        m.body_gravity = true;
    }
    state.phase = "robot".into();
    state.pending = Some("idle".into());
}

/// The player's solver world: a loaded level (level.rs), else the lab course plus the neutral
/// combat target as a solid [LAB].
fn player_world() -> tf_core::solver::StaticWorld {
    if let Some(w) = super::level::lab_world() {
        return (*w).clone();
    }
    let target = super::combat::Combat::default().target;
    super::course::world_with_target(target.center, target.radius)
}

/// Climb tick B 0x466240 (sub machine). The wall driver runs after it (`climb_driver`).
fn run_climb(state: &mut Control, lib: &Library, source: &Source, preview: &mut Preview, keys: &ButtonInput<KeyCode>, pad: Option<Vec2>, dt: f32) -> Result<(), String> {
    let Some(mut c) = state.climb.take() else {
        leave_climb(state);
        return Ok(());
    };
    // The raw stick, not camera-relative, as the native climb reads the pad. In play the pad and the game's own
    // keyboard set both arrive here as `pad`; the LAB keys W/S/D/A are the autotests' stand-in.
    let axis = |p: KeyCode, n: KeyCode| keys.pressed(p) as u8 as f32 - keys.pressed(n) as u8 as f32;
    let stick = match pad {
        Some(v) if v != Vec2::ZERO => (v.x, v.y),
        _ => (axis(KeyCode::KeyD, KeyCode::KeyA), axis(KeyCode::KeyW, KeyCode::KeyS)),
    };
    let jump = keys.just_pressed(KeyCode::Space);
    let centre8 = state.body_centre();
    let world = state.world.get_or_insert_with(player_world);
    let ground8 = {
        use tf_core::climb::WallHost;
        // From the capsule centre: 0x466240 (0x4665c2) starts the ray at 0x445460 = A+0x920.
        let centre = centre8;
        super::course::LabWalls { world }.ray(centre, Vec3::NEG_Y, 8.0).is_some()
    };
    let mut stats = std::mem::take(&mut state.jump_stats);
    let mut requested = state.anim_request.take();
    let mut anim = LabAnim { lib, source, preview, stats: &mut stats, requested: &mut requested, error: None };
    let input = tf_core::climb::Inputs {
        stick,
        stick_magnitude: Vec2::new(stick.0, stick.1).length().min(1.0),
        jump,
        climb_over: state.climb_over,
        ground_within_8: ground8,
        // A+0xa88 bit 0: the mover's support test failed.
        airborne: state.mover.is_some_and(|m| !m.support.supported),
    };
    let out = c.tick(&mut anim, &state.wall, input, dt);
    // The wanted group A+0x1b24 is submitted again every tick until the clip lock lets it in (0x424609). Sub 7 asks for
    // jump_on_roof once; next to climb_idle's LOCKBEFORE it is refused, and without this the actor hangs for good.
    if c.sub == 8 && anim.requested.as_deref() == Some("jump_on_roof") {
        tf_core::melee::Anim::request(&mut anim, "jump_on_roof");
    }
    let error = anim.error.take();
    state.jump_stats = stats;
    state.anim_request = requested;
    if let Some(e) = error {
        return Err(e);
    }
    state.climb_stats.climb_ticks += 1;
    state.climb_stats.subs.insert(c.sub);
    state.climb_stats.groups.insert(preview.clip_name.to_ascii_lowercase());
    state.climb_stats.max_foot = state.climb_stats.max_foot.max(state.position.y);
    if out.attach {
        state.camera_climb |= 1;
        // Climb attach 0x4668d5: 0x462300 (1, 1, 0.7, 0.75).
        state.shake(tf_core::camera_shake::Kind::Impact(tf_core::camera_shake::IMPACT));
    }
    if out.vault {
        state.camera_climb |= 2;
        state.climb_stats.vaults += 1;
        state.vault = None;
    }
    if out.camera_exit {
        state.camera_climb |= 4;
    }
    if out.land_shake {
        // 0x4623a0(1, 1, 0.7, 0.75) scaled by the vertical speed.
        let vy = state.mover.map_or(0.0, |m| m.velocity.y);
        state.shake(tf_core::camera_shake::Kind::ImpactByFall(tf_core::camera_shake::IMPACT, vy));
    }
    if out.push {
        let v = tf_core::climb::push_off(&mut state.wall, Some(&mut c), tf_core::climb::PUSH_OFF_SPEED);
        if let Some(m) = state.mover.as_mut() {
            m.velocity += v;
            m.support.launch_motion = true;
        }
        state.climb_stats.push_offs += 1;
        leave_climb(state);
        return Ok(());
    }
    if out.exit {
        // Sub 0x11 can leave before the vault mover's own end test (same outcome: state 0).
        if preview.clip_name.eq_ignore_ascii_case("jump_on_roof") {
            state.climb_stats.vault_ends += 1;
            if std::env::var("TF_VAULT_DEBUG").is_ok_and(|v| v == "1") {
                eprintln!("VAULTDBG end(sub 0x11) pos={:?} foot={:?} vault={:?}", state.mover.map(|m| m.position), state.position, state.vault);
            }
        } else if state.wall.hang {
            state.climb_stats.hang_ends += 1;
        }
        leave_climb(state);
        return Ok(());
    }
    // The heading follows the wall normal through the ordinary seek.
    state.heading_units = tf_core::facing::ordinary(state.heading_units, state.target_heading_units, dt)?;
    state.heading = f32::from(state.heading_units) * (std::f32::consts::TAU / 65536.0);
    state.climb = Some(c);
    Ok(())
}

/// Wall driver 0x463700, after the controller ticks and before the animation update and mover.
/// Player-only natively (`A+0x62c & 0x4000`); the lab actor is the player.
pub fn climb_driver(mut state: ResMut<Control>, mut preview: ResMut<Preview>, lib: Res<Library>, source: Res<Source>, time: Res<Time>) {
    if !state.enabled || state.mover.is_none() {
        return;
    }
    let dt = time.delta_secs();
    let caller = match state.phase.as_str() {
        "climb" => tf_core::climb::Caller::Climb,
        "robot" if state.strafe.is_some() => tf_core::climb::Caller::Strafe,
        "robot" => tf_core::climb::Caller::Ordinary {
            cooldown_clear: state.dispatch_cooldown <= 0.0,
            horizontal_speed: state.mover.map_or(0.0, |m| m.velocity.with_y(0.0).length()),
        },
        "jump" => match state.jump.map(|j| j.state) {
            Some(tf_core::jump::State::Jump { substate }) => tf_core::climb::Caller::Jump { sub: substate },
            _ => tf_core::climb::Caller::Other,
        },
        "fall" => tf_core::climb::Caller::Fall,
        _ => tf_core::climb::Caller::Other,
    };
    let m = state.mover.unwrap();
    let profile = m.profile;
    let body = tf_core::climb::Body {
        // The probes run in the actor matrix A+0x8f0 (0x4453d0), whose translation is A+0x920.
        position: state.body_centre(),
        forward: Quat::from_rotation_y(state.heading) * Vec3::Z,
        radius: profile.radius,
        // (A+0xa4c + 2) * r * 0.75 = the profile's capsule height.
        height: 2.0 * (profile.half_segment + profile.radius),
        // A+0xa40: 0.0 live (BumbleBee, live_climb.py --probe); no direct writer found, and every
        // shipped TERRINFO line's third value (the likely source) is 0 [INFERRED source].
        look_ahead: 0.0,
    };
    let (can_climb, speeds) = (state.can_climb, state.climb_speeds);
    let group_current = state.climb.as_ref().is_some_and(|c| preview.clip_name.eq_ignore_ascii_case(tf_core::climb::group(c.sub)));
    let Control { world, wall, climb, .. } = &mut *state;
    let world = world.get_or_insert_with(|| {
        let target = super::combat::Combat::default().target;
        super::course::world_with_target(target.center, target.radius)
    });
    let mut host = super::course::LabWalls { world };
    let was_hanging = wall.hang;
    let out = tf_core::climb::driver(wall, climb, &mut host, &body, caller, can_climb, false, m.velocity.y, speeds, group_current, dt);
    // Vault / ledge hang mover 0x447ca0 (runs instead of the wall logic while A+0x5c4 is set).
    if was_hanging {
        vault_mover(&mut state, &preview, dt);
        return;
    }
    if out.request_idle {
        // The driver's 0x402460(0x61) comes after tick B: it is this tick's last request.
        let mut stats = std::mem::take(&mut state.jump_stats);
        let mut requested = state.anim_request.take();
        let mut anim = LabAnim { lib: &lib, source: &source, preview: &mut preview, stats: &mut stats, requested: &mut requested, error: None };
        tf_core::melee::Anim::request(&mut anim, "climb_idle");
        if let Some(e) = anim.error.take() {
            state.status = format!("climb idle request: {e}");
        }
        state.jump_stats = stats;
        state.anim_request = requested;
    }
    if let Some(_seed) = out.enter {
        // The driver switched to state 3 (from 0/8/0x13/0x14) and already ran its first pass.
        state.climb_stats.attaches += 1;
        state.strafe = None;
        let definition = state.jump_definition;
        if let Some(j) = state.jump.as_mut() {
            j.leave(&definition);
        }
        state.phase = "climb".into();
    }
    // Wall hit: controller flags (+0x7c = A+0x87c) launch bit off, step-down disabled on; the
    // clear-wall helper 0x405630 turns step-down back on.
    let on_wall = state.wall.on_wall;
    state.extras.step_down_disabled = on_wall;
    if let Some(mover) = state.mover.as_mut() {
        if on_wall {
            mover.support.launch_motion = false;
        }
        mover.body_gravity = !out.gravity_off;
        if let Some(v) = out.velocity {
            mover.velocity = v;
            mover.body_velocity = v;
        }
        if let Some(push) = out.push {
            mover.velocity += push;
            mover.support.launch_motion = true;
        }
    }
    if std::env::var("TF_CLIMB_DEBUG").is_ok_and(|v| v == "1") && state.phase == "climb" {
        // LAB probe: the driver output and the mover it feeds.
        eprintln!("CLIMBDBG out={out:?} mover_v={:?} pos={:?} bits={:x?} sub={:?} group_current={group_current}", state.mover.map(|m| m.velocity), state.mover.map(|m| m.position), state.climb.as_ref().map(|c| c.bits), state.climb.as_ref().map(|c| c.sub));
    }
    if let Some(face) = out.face {
        state.target_heading_units = ((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
    }
    if out.push.is_some() {
        state.climb_stats.push_offs += 1;
        if state.phase == "climb" {
            leave_climb(&mut state);
        }
    }
    // Landing (0x423720 at 0x4726bd, after the driver's call at 0x472673) clears the re-attach cooldown A+0x41c with
    // the launch bit, so the wall can be taken again from the next tick.
    if state.mover.is_some_and(|m| m.support.supported && !m.support.launch_motion) {
        state.wall.cooldown = 0.0;
    }
}

/// Vault mover 0x447ca0 with the root callback 0x424290 (actor-states.md 10.11): when jump_on_roof is
/// current, tf_core::climb::vault_plan turns the clip's end root by the heading, finds the roof with the
/// two sphere casts (up for headroom, then down to the reference height; mode 0xa) and splits the clip's
/// remaining time into a rise phase and a forward phase; tf_core::climb::VaultMotion steps them.
/// Otherwise, in state 3, the hang ends once the current clip's progress (frame / L) reaches 1 and the
/// sub is not 7; a looping clip wraps before frame L, so a hang on a looping clip lasts until the vault
/// takes over.
///
/// Frames: the plan runs in the native frame. The lab is the native frame mirrored in z: positions go
/// through `mirror_z` both ways, the native heading word is the negated lab heading (as root_delta), and
/// the casts run on the lab world at the mirrored origin (vertical, so only the origin mirrors; slip
/// vertex 2 on a mirrored world, as the camera sweep).
/// [INFERRED / LAB mappings] reference `A+0xb5c` = body position `A+0x920` = the mover's capsule centre;
/// H = the capsule's full height 2 (half segment + r) (its AABB height; native: the body's broadphase box);
/// r = the capsule radius (`A+0xa48`); root = bone 0 of the hierarchy evaluated at frame L
/// (Preview::hierarchy_root) times SCALE (as the ordinary root motion); static world only, kd mask 0xff7f (no group-0 bodies hosted).
fn vault_mover(state: &mut Control, preview: &Preview, dt: f32) {
    if let Some(m) = state.mover.as_mut() {
        m.velocity = Vec3::ZERO;
        m.body_velocity = Vec3::ZERO;
        m.body_gravity = false;
    }
    if state.phase != "climb" {
        // Not in state 3: A+0x5c4 = 0.
        state.wall.hang = false;
        return;
    }
    // C+0x84 is the primary record: during the blend out of the climb clip it is still that clip, so the split waits
    // until jump_on_roof has taken over (live: progress 0.18-0.19) and reads its progress then.
    let on_roof_clip = preview.group_active("jump_on_roof", false);
    let progress = preview.primary_layer().map_or(preview.frame_ratio, |p| p.progress);
    // A+0x458 still -1 and jump_on_roof current: the split is computed this tick (no end test).
    let compute = on_roof_clip && state.vault.is_none();
    if compute
        && let (Some(clip), Some(m)) = (preview.clip.as_ref(), state.mover)
    {
        // Clip endpoint L = original frames + first frame (0x562230); the root at L, not a delta.
        let endpoint = clip.original_frame_count as f32 + f32::from(clip.first_frame);
        let mirror = |v: Vec3| v * Vec3::new(1.0, 1.0, -1.0);
        let centre = state.body_centre();
        if let Ok((raw, composed)) = preview.hierarchy_root(endpoint) {
            let profile = m.profile;
            let inputs = tf_core::climb::VaultInputs {
                // The port's composed hierarchy is model space in the lab frame (tf_core::pose: the native
                // animation reflection and the host reflection cancel), so the native buffer 0x6f59a0 is its z
                // mirror. Checked: the turned root lands on the facing (TF_VAULT_DEBUG facing_dot = 1.0 in the
                // climb scenario; without this mirror it points straight back, off the roof).
                root: mirror(composed) * state.actor_scale,
                heading: (state.heading_units as i16).wrapping_neg(),
                reference: mirror(centre),
                position: mirror(centre),
                height: 2.0 * (profile.half_segment + profile.radius),
                radius: profile.radius,
                endpoint,
                rate: preview.rate,
                progress,
            };
            let world = state.world.get_or_insert_with(player_world);
            let slip = if world.mirror_z { 2 } else { 1 };
            let plan = tf_core::climb::vault_plan(&inputs, |origin, dir, len, r| {
                tf_core::sweep::static_sweep(world, mirror(origin), mirror(dir), len, r, tf_core::climb::VAULT_CAST_MODE, 0xff7f, slip, None).map(|h| h.t)
            });
            if std::env::var("TF_VAULT_DEBUG").is_ok_and(|v| v == "1") {
                let facing = Quat::from_rotation_y(state.heading) * Vec3::Z;
                let turned = mirror(Vec3::new(plan.turned.0, 0.0, plan.turned.1));
                eprintln!(
                    "VAULTDBG split pos={:?} foot={:?} heading={} raw={raw:?} composed={composed:?} scale={} root={:?} turned_lab={turned:?} facing_dot={} target_lab={:?} t1={} t2={:?} dy={} dh={} R={} motion={:?}",
                    m.position, state.position, state.heading_units, state.actor_scale, inputs.root, turned.normalize_or_zero().dot(facing), mirror(plan.target), plan.headroom, plan.roof, plan.dy, plan.dh, plan.remaining, plan.motion
                );
            }
            state.climb_stats.vault_plan = Some(plan);
            state.vault = Some(plan.motion);
        }
    }
    let centre = state.body_centre();
    if let (Some(motion), Some(m)) = (state.vault.as_mut(), state.mover.as_mut()) {
        let running = motion.rise > 0.0 || motion.forward > 0.0;
        // The native forward phase moves along -row 2 of the yaw matrix A+0x8f0 = the facing [LAB axis].
        let facing = Quat::from_rotation_y(state.heading) * Vec3::Z;
        let step = motion.step(dt);
        if running {
            // Commit 0x424060: actor position and body both = the actor position + this step (no trailing).
            m.position = centre + Vec3::Y * step.up + facing * step.forward;
            state.follow_centre = Some(m.position);
        }
        // The clip root is unscaled model space; the body travel is not.
        state.vault_pose = Some(Vec3::new(0.0, motion.root_offset_y, motion.root_offset_forward) / state.actor_scale.max(1e-6));
    }
    // End: in state 3 with progress >= 1 and sub != 7 (0x405630, no push, no cooldown).
    let sub = state.climb.as_ref().map_or(0, |c| c.sub);
    // A looping clip never reaches L natively; on exact ticks the port's can stand on it, so the climb clip that
    // jump_on_roof is still blending out of does not end the hang.
    let blending_in = !on_roof_clip && preview.clip_name.eq_ignore_ascii_case("jump_on_roof");
    if !compute && !blending_in && progress >= 1.0 && sub != 7 {
        if on_roof_clip {
            state.climb_stats.vault_ends += 1;
            state.climb_stats.vault_end = state.mover.map(|m| m.foot());
            if std::env::var("TF_VAULT_DEBUG").is_ok_and(|v| v == "1") {
                eprintln!("VAULTDBG end pos={:?} foot={:?} vault={:?}", state.mover.map(|m| m.position), state.position, state.vault);
            }
        } else {
            state.climb_stats.hang_ends += 1;
        }
        leave_climb(state);
    }
}

#[derive(Debug, Clone, Default)]
pub struct DamageStats {
    pub hits: u32,
    pub applied: u32,
    pub refused: u32,
    pub ignored: u32,
    pub damage: f32,
    pub reactions: std::collections::BTreeMap<String, u32>,
    pub impulses: u32,
    pub deaths: u32,
    /// Deaths from the 0x43af60 low-health pre-check.
    pub low_health_deaths: u32,
    /// Death explosions started (0x44c8b0).
    pub death_explosions: u32,
    /// Vehicle-form deaths (0x44781c; burn sequence not hosted).
    pub vehicle_deaths: u32,
    pub last: Option<String>,
    pub recoil_upgrades: u32,
    /// AI get-up requests from hits on a lying actor (recoil query step 3).
    pub get_up_requests: u32,
}

impl DamageStats {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({"hits": self.hits, "applied": self.applied, "refused": self.refused, "ignored": self.ignored, "damage": self.damage, "reactions": self.reactions, "impulses": self.impulses, "deaths": self.deaths, "low_health_deaths": self.low_health_deaths, "death_explosions": self.death_explosions, "vehicle_deaths": self.vehicle_deaths, "last": self.last})
    }
}

/// The lab actor's state hit query (vtable +0x18) by phase [LAB mapping: state 0 / default query
/// 0x40e750 / 0x40e7f0 for the ordinary and melee phases, block 0x4106c0, climb 3, death 0].
/// Native state id of this actor for the hit queries (melee-open-items.md 1.1).
pub fn native_state(state: &Control) -> u8 {
    use tf_core::damage::state as s;
    match state.phase.as_str() {
        "robot" => if state.strafe.is_some() { s::STRAFE } else { s::ORDINARY },
        "attack" | "recovery" => s::MELEE,
        "block" => s::BLOCK,
        "counter" => s::COUNTER,
        "dodge" => s::DODGE,
        "jump" if state.jump.as_ref().is_some_and(|j| matches!(j.state, tf_core::jump::State::StrafeJump { .. })) => s::STRAFE_JUMP,
        "jump" => s::JUMP,
        "fall" => s::FALL,
        "climb" => s::CLIMB,
        "pickup" => s::PICKUP,
        "picked_up" => s::PICKED_UP,
        "recoil" => s::RECOIL,
        "death" => s::DEATH,
        "special" => match state.special.as_ref() {
            Some(Special::Flail(_)) => s::FLAIL,
            Some(Special::Charge(_)) => s::CHARGE,
            Some(Special::Sonic(_)) => s::SONIC,
            Some(Special::Flame(_)) => s::FLAME,
            Some(Special::MegatronFlame(_)) => s::MEGATRON_FLAME,
            Some(Special::MadMan(_)) => s::MAD_MAN,
            Some(Special::Electrocute(_)) => s::ELECTROCUTE,
            None => s::ORDINARY,
        },
        // Sub 3 "vehicleland" is still the transform state: 0x0e is requested only when its clip completes
        // (transform-state.md sub 3; live session suburbs1 rows 2775-2785: state 6, sub 3) [Observed].
        "transform_start" | "to_vehicle" | "to_robot" | "transform_land" | "vehicle_land" => s::TRANSFORM,
        "vehicle" if state.transform_pending.is_some() => s::TRANSFORM,
        "vehicle" => s::DRIVE,
        p if p.starts_with("dig_") || p == "underground" => s::DIG,
        _ => s::ORDINARY,
    }
}

/// The victim-state callbacks of the damage handler for this actor: the recoil notify and the
/// state's hit query (melee-open-items.md 1.2, 5.1), called after this hit's bookkeeping.
struct Hooks<'a> {
    state: &'a mut Control,
    impact: tf_core::damage::Impact,
    /// The running recoil1 / recoil2 clip is the primary (0x453f20 step 3).
    recoil_clip: bool,
}

/// Shield flash 0x44ad60 at a hit point: opacity and target 1.0, then the ShieldAuto / ShieldDec
/// burst at the point projected onto the shield capsule (0x44a7a0), its +Y from the cached shield
/// centre `A+0xf0` through the point (0x614c80). The cache is the last drawn matrix (stale while the shield is
/// hidden); before the shield was ever drawn A+0xc0 is all zeros (read live, run log 305): a zero-size capsule at the
/// world origin, so the projection misses and the spray points from the world origin through the hit [Observed].
fn shield_flash(state: &mut Control, hit: Vec3) {
    state.shield.flash();
    state.shield_stats.flashes += 1;
    let mirror = super::driving::mirror;
    let native_hit = mirror(hit);
    let native_pos = mirror(state.position);
    let (p, centre) = match state.shield_frame {
        Some(f) => (tf_core::shield::project_hit(&f, native_pos, native_hit), f.t),
        None => (native_hit, Vec3::ZERO),
    };
    let dir = (p - centre).normalize_or_zero();
    let name = tf_core::shield::spray_type(state.side_decepticon);
    let mut fx = Fx::burst(name, mirror(p));
    fx.frame = Some(tf_core::shield::spray_frame(dir));
    state.particle_starts.push(fx);
    state.shield_stats.sprays += 1;
}

impl tf_core::damage::HitHooks for Hooks<'_> {
    fn bookkeeping(&mut self, _v: &tf_core::damage::Victim, hit_point: Vec3) {
        // 0x44bb30: robot creature (every lab character), the shield-up bit from the last tick, and
        // both ShieldAuto / ShieldDec resolved (general.ptl; an unknown type is counted by the
        // particle host).
        if self.state.shield.up {
            shield_flash(self.state, hit_point);
        }
    }
    fn notify(&mut self, _v: &tf_core::damage::Victim, raw: f32) {
        // Recoil notify 0x410020: the window sum gets this hit's raw damage (any kind).
        if native_state(self.state) == tf_core::damage::state::RECOIL {
            if let Some(r) = self.state.recoil.as_mut() {
                r.notify(raw);
            }
        }
    }

    fn query(&mut self, v: &tf_core::damage::Victim) -> tf_core::damage::Query {
        use tf_core::damage::{Query, QueryEffect, QueryInput};
        let state = &mut *self.state;
        let sid = native_state(state);
        let kind = self.impact.kind;
        if sid == tf_core::damage::state::RECOIL {
            // Recoil query 0x453f20 (the window sum already holds this hit).
            let Some(r) = state.recoil.as_mut() else { return Query::React };
            let (q, upgrade) = r.query_after_notify(u32::from(kind), self.recoil_clip);
            if upgrade {
                r.upgrade();
                state.damage_stats.recoil_upgrades += 1;
            }
            if q == 0 {
                let face_player = r.ai_get_up(u32::from(kind), self.recoil_clip, !state.ai);
                if r.get_up {
                    state.damage_stats.get_up_requests += 1;
                }
                // Face-the-player heading C+0x78 (kept on the actor, never reset).
                if let Some(p) = state.player_feet.filter(|p| face_player && (state.position - *p).length_squared() < 56.25) {
                    let face = p - state.position;
                    state.getup_heading = Some(((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16);
                }
            }
            return match q {
                1 => Query::React,
                3 => Query::PhysicsOnly,
                _ => Query::Refuse,
            };
        }
        let input = QueryInput {
            state: sid,
            impact: self.impact.id,
            kind,
            player: !state.ai,
            prevent_recoil: state.ability_bits & 0x2000_0000 != 0,
            holding: state.holding,
            guard_break: false,
            block_startup: state.block.as_ref().is_some_and(|b| b.startup > 0.0),
            // Picked-up hit query 0x40ef70: 0 until landed (`C+0x68`), 3 after.
            landed: state.creature.picked.as_ref().is_some_and(|p| p.landed),
        };
        let (q, effect) = tf_core::damage::state_query(&input, v);
        if effect == QueryEffect::KnockFromHands {
            state.knock_request = true;
        }
        q
    }
}

/// Per-tick damage: the queued LAB hit, mercy/invulnerability timers, the recoil scheduler.
fn damage_tick(state: &mut Control, script_kill: bool, recoil_clip: bool, dt: f32) {
    let Some(mut v) = state.victim.take() else { return };
    // Facts the category filters read (vehicle form, blocking), and the DroneMig per-frame hook.
    v.vehicle_form = matches!(state.phase.as_str(), "vehicle" | "to_vehicle" | "vehicle_land");
    v.vehicle_body = state.phase == "vehicle";
    v.blocking = state.phase == "block";
    // The requested group A+0x1b24 is pickedup_thrown 0x58: no lethal-in-flyback flag (0x464aba).
    v.pickedup_thrown = state.phase == "picked_up" && state.anim_request.as_deref().is_some_and(|r| r.eq_ignore_ascii_case("pickedup_thrown"));
    // Merge window countdown 0x4faa10: E+0x90 -= [0x71866c] = trunc(256 dt) (4 ticks at 60 Hz).
    if state.collision_window.0 > 0 {
        state.collision_window.0 -= (dt * 256.0) as i32;
    }
    // Boss facts and the per-tick phase hooks (boss-filters.md 9; AI alive).
    state.clock += dt;
    v.now = state.clock;
    // DroneMig hook 0x4462a0 reads this tick's game time against the last-hit stamp A+0x7cc.
    tf_core::damage::mig_tick(&mut v, dt);
    v.charging = matches!(state.special, Some(Special::Charge(_)));
    v.charge_delay = state.charge_delay;
    v.size_large = state.size_large;
    v.level_id_5 = super::level::level_id_5();
    v.plain = state.rules.plain_bosses && !v.player;
    if !v.player && !v.dead {
        let (c, h, now, l5) = (v.category, v.health, v.now, v.level_id_5);
        v.boss.tick(c, h, now, l5);
    }
    let pulses = v.boss.flashes;
    if script_kill && !v.dead {
        // Script kill 0x437eb0: health := 0, state 0x10.
        v.health = 0.0;
        v.dead = true;
        state.damage_stats.deaths += 1;
        state.phase = "death".into();
        state.death_finished = false;
    }
    // LAB keys: a size-3 attacker 4 units ahead; other actors' hits carry their own source and class.
    let mut hits: Vec<(String, Vec3, u8)> = std::mem::take(&mut state.incoming);
    if let Some(name) = state.pending_hit.take() {
        let forward = Quat::from_rotation_y(state.heading) * Vec3::Z;
        hits.insert(0, (name.to_string(), state.position + forward * 4.0, 3));
    }
    apply_hits(state, &mut v, hits, recoil_clip, dt);
    // Boss filter opacity pulses (0x44ecc4 / 0x44ed60 / 0x44eddd): no spray.
    if v.boss.flashes != pulses {
        state.shield.flash();
        state.shield_stats.flashes += 1;
    }
    tf_core::damage::invulnerability_tick(&mut v, dt);
    tf_core::damage::mercy_tick(&mut v, dt);
    state.victim = Some(v);
    vehicle_death_check(state);
}

/// Post-physics vehicle death 0x44781c (vehicle-damage.md 4): vehicle form with the shared health <= 0 ->
/// state 0x10. The vehicle's burn sequence (vehicle-effects.md 1.9) runs in vehicle_fx.rs.
fn vehicle_death_check(state: &mut Control) {
    if state.phase == "vehicle" && state.victim.as_ref().is_some_and(|v| !v.dead && v.health <= 0.0) {
        state.damage_stats.vehicle_deaths += 1;
        state.status = "vehicle death: 6 s burn (vehicle_fx.rs); radial blast and wreck removal not hosted".into();
        enter_death(state);
    }
}

/// Hits from an actor that ticks after this one (the player hit by an AI actor), applied at once in
/// the attacker's consumer pass as native does (actor-tick-order.md 3.4): the victim's state is the
/// one its own tick left, its scheduler fires on its next tick, and a shield flash is drawn at 1.0 on
/// this frame (shield.md 5.1).
pub fn apply_late_hits(state: &mut Control, recoil_clip: bool, dt: f32) {
    if !state.enabled || (state.incoming.is_empty() && state.knocks_in.is_empty()) {
        return;
    }
    let Some(mut v) = state.victim.take() else { return };
    v.vehicle_form = matches!(state.phase.as_str(), "vehicle" | "to_vehicle" | "vehicle_land");
    v.vehicle_body = state.phase == "vehicle";
    v.blocking = state.phase == "block";
    let hits = std::mem::take(&mut state.incoming);
    apply_hits(state, &mut v, hits, recoil_clip, dt);
    state.victim = Some(v);
    vehicle_death_check(state);
}

/// Melee handler 0x40e930 status bits (`A+0x634`): in the melee state, bit 1, and the combo stage
/// whose group (node list `C+0x58` = punchcombo1, 2a, 2b, 3a..3d) is the current clip.
pub fn melee_status(state: &Control, preview: &Preview) -> u32 {
    if state.phase != "attack" {
        return 0;
    }
    let clip = preview.clip_name.to_ascii_lowercase();
    1 | match clip.as_str() {
        "punchcombo1" => 4,
        "punchcombo2a" | "punchcombo2b" => 8,
        "punchcombo3a" | "punchcombo3b" | "punchcombo3c" | "punchcombo3d" => 0x10,
        _ => 0,
    }
}

/// Whether the recoil1 / recoil2 clip of the current reaction is playing (the recoil hit query).
pub fn recoil_clip_playing(state: &Control, preview: &Preview) -> bool {
    state.recoil.as_ref().is_some_and(|r| {
        let g = preview.group_remap.get(r.group).map_or(r.group, String::as_str);
        matches!(r.group, "recoil1" | "recoil2") && preview.clip_name.eq_ignore_ascii_case(g)
    })
}

fn apply_hits(state: &mut Control, v: &mut tf_core::damage::Victim, hits: Vec<(String, Vec3, u8)>, recoil_clip: bool, dt: f32) {
    for (name, source, attacker) in hits {
        let impact = tf_core::damage::impact_id(&name).and_then(|id| state.impacts.iter().find(|i| i.id == id).copied());
        if let Some(impact) = impact {
            state.damage_stats.hits += 1;
            state.damage_stats.last = Some(name.to_string());
            // Block state 0xc: projectile / armour-piercing / missile factors are 0 between block init
            // and exit (shield.md, tf_core::shield::block_susceptibility); such a hit is a zero-damage
            // hit and the projectile alert 0x465160 flashes the shield at the hit point.
            let blocking = state.phase == "block";
            let own = if v.plain && tf_core::boss::handles(v.category) { tf_core::shield::ACTOR_SUSCEPTIBILITY } else { state.susceptibility };
            let bytes = if v.vehicle_body {
                state.vehicle_body_bytes()
            } else if blocking {
                tf_core::shield::blocking_bytes(own)
            } else {
                own
            };
            let susceptibility = tf_core::firing::susceptibility(&bytes, impact.id);
            // Collision merge window 0x4f39f0 (steps 8-10) for thrown 4..6 / run-over 33..35 hits: f == 0 exits
            // before the window; d = f x DAMAGE; within the window (E+0x90 > 0) d <= E+0x38 is dropped, a larger d
            // first refunds the earlier hit (0x4225b0(+E+0x38): health += it, clamped to max) and then lands;
            // E+0x90 = 51, E+0x38 = d. So within ~0.2 s only the largest hit on one body counts.
            if matches!(impact.id, 4..=6 | 33..=35) && susceptibility >= 0.0 {
                if susceptibility == 0.0 {
                    continue;
                }
                let d = susceptibility * impact.damage;
                if state.collision_window.0 > 0 {
                    if d <= state.collision_window.1 {
                        state.collision_merged += 1;
                        continue;
                    }
                    v.health = (v.health + state.collision_window.1).min(v.max_health);
                    state.collision_refunds += 1;
                }
                state.collision_window = (51, d);
            }
            if blocking && tf_core::shield::blocked_projectile(impact.id) {
                state.shield_stats.blocked_projectiles += 1;
                shield_flash(state, source);
            }
            let outcome = {
                let mut hooks = Hooks { state: &mut *state, impact, recoil_clip };
                tf_core::damage::hit_with(v, &impact, susceptibility, attacker, source, &mut hooks, dt)
            };
            // A blocked SHOCKWAVE: the knock-back 2 m/s away from the hit point through the additive launch 0x404c80
            // (push hold A+0x438 = 0.5 s).
            if std::mem::take(&mut v.shock_knock) {
                let push = tf_core::damage::shock_knock_push(state.position, source);
                if let Some(m) = state.mover.as_mut() {
                    m.velocity += push;
                    m.body_velocity += push;
                }
                state.v2r_hold = 0.5;
                // 0x44f1e3: flag 1, timer 1.0 (the skid sparks of 0x44ae70).
                state.push_timer = 1.0;
                state.push_skid = true;
                state.damage_stats.impulses += 1;
            }
            // Zero-damage hits notify the state with flag 1: the block's 0x410740 moves DroneCement's sub-state.
            if std::mem::take(&mut v.zero_damage_notify) {
                if let Some(b) = state.block.as_mut() {
                    let before = b.sub;
                    b.notify();
                    if b.sub != before {
                        state.block_recoil_notifies += 1;
                    }
                }
            }
            match outcome {
                tf_core::damage::Outcome::Applied { damage, death, lethal } => {
                    state.damage_stats.applied += 1;
                    state.damage_stats.damage += damage;
                    // Kill feedback 0x438660: strong for an AI death, weak for a lethal hit that leaves
                    // the flyback chain to finish the death. [INFERRED: creature bodies carry the
                    // `+0xa9 & 2` flag; a live DroneForklift kill slowed the game]
                    if lethal && (!death || state.ai) {
                        if let Some(p) = tf_core::slowmo::kill_feedback(v.category, true, v.impact, death) {
                            state.slowmo_requests.push(p);
                        }
                    }
                    if death {
                        state.damage_stats.deaths += 1;
                        state.phase = "death".into();
                        state.death_finished = false;
                        state.corpse_group = state.ai;
                        // Death init 0x454190 releases a held object (no health write).
                        state.carried = None;
                        if state.holding || state.prop_link.is_some() || state.host_load.is_some() {
                            state.release_request = Some(false);
                        }
                    }
                }
                tf_core::damage::Outcome::Refused => state.damage_stats.refused += 1,
                tf_core::damage::Outcome::Ignored => state.damage_stats.ignored += 1,
            }
        } else {
            state.status = format!("{name} is not in impacttypes.cfg");
        }
    }
    // Knock / recoil sweeps (0x438af0), after the damage pass as 0x505810 orders them: the state's
    // hit query with kind 2 on the last impact `A+0x5d8`; exactly a reaction (1) pushes (0x404f80).
    for level in std::mem::take(&mut state.knocks_in) {
        let impact = tf_core::damage::Impact { id: v.impact, kind: tf_core::damage::kind::PHYSICS_RECOIL, ..Default::default() };
        let q = {
            let mut hooks = Hooks { state: &mut *state, impact, recoil_clip };
            tf_core::damage::HitHooks::query(&mut hooks, v)
        };
        if q == tf_core::damage::Query::React {
            tf_core::damage::physics_push(v, level, dt);
            state.knocks_taken += 1;
        }
    }
}

/// HUD nitro holder for the player: the vehicle writer after the ground nitro / air boost frame, the
/// on-foot refill otherwise.
pub fn nitro_meter(mut state: ResMut<Control>, time: Res<Time>) {
    if state.ai || !state.enabled {
        return;
    }
    if let Some((u, cd)) = state.car.as_ref().map(|s| (s.nitro.used, s.nitro.cooldown)) {
        state.nitro_meter.vehicle(u, cd);
    } else if let Some((u, cd)) = state.flight.as_ref().map(|(_, a)| (a.fuel_used, a.cooldown)) {
        state.nitro_meter.vehicle(u, cd);
    } else {
        let dt = time.delta_secs();
        state.nitro_meter.on_foot(dt);
    }
}

/// Recoil scheduler 0x438da0 at the end of the actor tick, after the mover (actor-tick-order.md 2.3
/// step 14): a fired reaction's init belongs to this tick, its state ticks A / B and group activation
/// to the next one (the dispatcher takes `reaction` there).
pub fn recoil_scheduler(mut state: ResMut<Control>, time: Res<Time>) {
    let dt = time.delta_secs();
    if !state.enabled || dt <= 0.0 {
        return;
    }
    // Shield steps 9-10 (block tick A sets the bit; no level object in the lab) and step 15 (the
    // opacity seek, after the scheduler: the order inside the tail does not matter).
    let (blocking, category) = (state.phase == "block", state.category);
    state.shield.set_up(blocking, category, false);
    // Step 10, 0x438720: in ground vehicle form (A+0x628 bit 18, no air object) the bit is set while the vehicle
    // body is projectile-immune (0x4f3e20: PROJECTILE, ARMOURPEN and MISSILE nibbles all 0), so a script-made
    // shot-immune car shows the 0.2 shield on its body (COMB-14) [Observed].
    if state.ground_vehicle_form() && tf_core::shield::projectile_immune(&state.vehicle_body_bytes()) {
        state.shield.up = true;
        state.shield_stats.vehicle_frames += 1;
    }
    state.shield.seek(dt);
    if blocking {
        state.shield_stats.hold_min = state.shield_stats.hold_min.min(state.shield.opacity);
    }
    let Some(mut v) = state.victim.take() else { return };
    let airborne = matches!(state.phase.as_str(), "jump" | "fall");
    let velocity_up = state.impact_velocity.get(&v.impact).copied();
    let recover = state.recoil.as_ref().is_some_and(|r| r.group == "flybackrecover");
    if let Some(r) = tf_core::damage::schedule(&mut v, state.position, airborne, state.wall.on_wall, velocity_up, 1.0, recover, dt) {
        let name = r.group.unwrap_or("none");
        *state.damage_stats.reactions.entry(name.to_string()).or_default() += 1;
        if let Some(impulse) = r.impulse {
            if let Some(m) = state.mover.as_mut() {
                m.velocity += impulse;
                m.body_velocity += impulse;
            }
            // 0x405350 -> 0x404c80: the hold A+0x438 = 0.5; skid flag 0.
            state.v2r_hold = 0.5;
            state.push_skid = false;
            state.damage_stats.impulses += 1;
        }
        if let Some(face) = r.face {
            // The scheduler writes the heading to both A+0x5fe and A+0x600 (0x438f03 / 0x438f0a): a snap, not a turn.
            let u = ((face.x.atan2(face.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
            state.target_heading_units = u;
            state.heading_units = u;
            state.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        if !v.dead {
            state.reaction = r.group;
            state.reaction_launch = Some((r.flyback_table, r.source));
        }
    }
    state.victim = Some(v);
}

/// Enter death state 0x10 outside the damage handler (flyback chain, the 0x43af60 pre-check): the
/// actor is marked dead (no more hits) and a held object is released (death init 0x454190).
fn enter_death(state: &mut Control) {
    state.damage_stats.deaths += 1;
    state.phase = "death".into();
    state.death_finished = false;
    // Not the direct-lethal branch: the capsule keeps its group.
    state.corpse_group = false;
    if let Some(v) = state.victim.as_mut() {
        v.dead = true;
    }
    state.carried = None;
    if state.holding || state.prop_link.is_some() || state.host_load.is_some() {
        state.release_request = Some(false);
    }
}

/// Death explosion 0x44c8b0 (flyback-chain.md 5), from the flybackdie head and normal death tick B:
/// once, when the running clip's progress (1.0 with no clip) reaches DeathVFXTime: the DeathVFX
/// effect and the positional sound "expl_md" at the model position plus the anim record's +0xa0
/// offset rotated by the model yaw (zero: the record +0x1c words have no writer, COMB-18; live player read 0). Then the death drop 0x4392a0
/// for a non-player victim (PickupSpawn by the player's health fraction; energon.rs spawns it).
fn death_explosion(state: &mut Control, progress: f32) {
    if state.death_vfx_done {
        return;
    }
    let Some((name, time)) = state.death_vfx.clone() else { return };
    if progress < time {
        return;
    }
    state.death_vfx_done = true;
    let at = state.position;
    state.vfx_starts.push((name, at));
    state.sound_requests_at.push(("expl_md".into(), at));
    state.damage_stats.death_explosions += 1;
    if state.ai {
        // Spawn frame = the victim's matrix: its translation is the body centre [live 2026-11-27: the
        // cube starts ~1 m above the ground, pickups1.csv].
        let centre = state.body_centre();
        state.death_drops.push((centre, state.pickup_rows.clone(), state.category == 0x11));
    }
}

/// Common pre-check 0x43af60 (tick B of states 0, 8 and drive 0xe): health <= 1.0 accumulates C+0x50;
/// past 1.0 s (strict) -> state 0x10; health above 1.0 resets it. Catches actors left at 1.0 by a
/// lethal hit during a flyback that did not end in flybackdie.
fn low_health_precheck(state: &mut Control, dt: f32) {
    if !matches!(state.phase.as_str(), "robot" | "vehicle") {
        return;
    }
    let Some(health) = state.victim.as_ref().filter(|v| !v.dead).map(|v| v.health) else { return };
    if health <= 1.0 {
        state.low_health_time += dt;
        if state.low_health_time > 1.0 {
            state.damage_stats.low_health_deaths += 1;
            enter_death(state);
        }
    } else {
        state.low_health_time = 0.0;
    }
}

/// Death state 0x10 (init 0x454190, tick B 0x4542a0): terminal; a normal death plays death1 to its
/// end, a flyback death has already finished flybackdie. Hits are refused and 0.5 s
/// invulnerability is refreshed every tick.
fn run_death(state: &mut Control, lib: &Library, source: &Source, preview: &mut Preview) -> Result<(), String> {
    state.melee = None;
    state.block = None;
    state.counter = None;
    state.dodge = None;
    state.special = None;
    state.strafe = None;
    if let Some(m) = state.mover.as_mut() {
        m.velocity.x = 0.0;
        m.velocity.z = 0.0;
    }
    let flyback = preview.clip_name.eq_ignore_ascii_case("flybackdie");
    let has = preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("death1"));
    if !flyback {
        death_explosion(state, if has { preview.frame_ratio } else { 1.0 });
    }
    if !flyback && has && !preview.clip_name.eq_ignore_ascii_case("death1") {
        // Tick B 0x4542a0: death1 is requested when the group lock is clear, so a kill during a locked
        // clip (recoil2, a punch: LOCKBEFORE 1.0) finishes that clip first (live fight1.csv: death1
        // 1.0-1.8 s after the lethal hit).
        submit_group(lib, source, preview, "death1", &mut state.jump_stats)?;
    }
    let done = !has || ((flyback || preview.clip_name.eq_ignore_ascii_case("death1")) && preview.completed);
    if let Some(v) = state.victim.as_mut() {
        if tf_core::damage::death_tick(v, flyback, done) {
            state.death_finished = true;
        }
    }
    Ok(())
}

#[derive(Debug, Clone, Default)]
pub struct PickupStats {
    pub starts: u32,
    pub grabs: u32,
    pub fails: u32,
    pub throw_starts: u32,
    pub throws: u32,
    /// Creature throws (0x439e80: the lab NPC or an AI actor).
    pub creature_throws: u32,
    /// Throws aimed at the lock / aim point (inside the facing cone) vs straight ahead.
    pub throws_aimed: u32,
    /// Player throws that took the lab-camera fallback (no native camera rig, so no 0x447380 aim point) [LAB].
    pub throws_lab_aim: u32,
    /// Angle (deg) between the facing and the lock / aim point at the last throw release (None: no lock).
    pub last_throw_off_deg: Option<f32>,
    pub drop_starts: u32,
    pub drops: u32,
    pub pole_attacks: u32,
    pub carry_ticks: u32,
    /// Knock requests turned into recoil (carry hit by melee).
    pub knocks: u32,
    pub groups: std::collections::BTreeSet<String>,
}

impl PickupStats {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({"starts": self.starts, "grabs": self.grabs, "fails": self.fails, "throw_starts": self.throw_starts, "throws": self.throws, "creature_throws": self.creature_throws, "throws_aimed": self.throws_aimed, "throws_lab_aim": self.throws_lab_aim, "drop_starts": self.drop_starts, "drops": self.drops, "pole_attacks": self.pole_attacks, "carry_ticks": self.carry_ticks, "knocks": self.knocks, "groups": self.groups})
    }
}

/// Recoil init 0x467b20 releases whatever is held (recoil-and-knockout.md B.3): a prop's health is
/// set to 0 and it drops with no velocity (props.rs); a carried creature returns to state 0 by itself
/// (npc.rs, grabber recoiling). `holding` clears on the next state-0 entry.
fn knock_release(state: &mut Control) {
    // A carried creature's link ends with the release: it sees its grabber recoiling and drops (creature.rs).
    state.carried = None;
    if state.holding || state.prop_link.is_some() || state.host_load.is_some() {
        state.release_request = Some(true);
        state.knocked_release = true;
    }
}

/// Recoil end 0x410050: groups mapped to "_alternate" go back to "_standard".
fn recoil_exit_remap(state: &mut Control, preview: &mut Preview) {
    for v in preview.group_remap.values_mut() {
        if let Some(base) = v.strip_suffix("_alternate") {
            *v = format!("{base}_standard");
            state.group_remaps[2] += 1;
        }
    }
}

/// Whether this actor is a creature-pickup target: lying after a flyback (`A+0x62c & 0x40000`, creature.rs).
impl Control {
    pub fn lying(&self) -> bool {
        self.enabled && self.phase == "recoil" && self.recoil.as_ref().is_some_and(|r| super::creature::lying_group(r.group)) && self.victim.as_ref().is_none_or(|v| !v.dead)
    }
}

/// The grabber's start-clip end switched this AI actor to picked up 2 (0x45266b; factory 0x4266f8, init 0x40ef10):
/// the old state's exit (recoil end 0x410050 from the lying recoil), then sub 0 with the current heading. Its brain's
/// pad and stick reach no state from here (tick A 0x4be0c0 is a no-op).
pub fn enter_picked_up(state: &mut Control, preview: &mut Preview) {
    if state.phase == "recoil" {
        recoil_exit_remap(state, preview);
    }
    state.melee = None;
    state.block = None;
    state.counter = None;
    state.dodge = None;
    state.recoil = None;
    state.special = None;
    state.strafe = None;
    state.pickup = None;
    state.phase = "picked_up".into();
    state.motion = default();
    let h = state.heading_units;
    state.creature.grab(h);
}

/// The creature throw 0x439e80 launched this AI actor (creature.rs `throw`): 0x4053c0 replaces the velocity through
/// 0x404c80, which also arms the push hold `A+0x438` = 0.5 s (the mover keeps the velocity on the ground for 0.5 s).
pub fn creature_launched(state: &mut Control, velocity: Vec3) {
    if let Some(mut m) = state.mover {
        state.creature.launch(&mut m, velocity);
        state.mover = Some(m);
        state.v2r_hold = 0.5;
        // 0x4053c0 -> 0x404c80(v, 0, 2.0): skid flag 0.
        state.push_timer = 2.0;
        state.push_skid = false;
    }
}

/// Picked up 2 for an AI actor (actor-states.md 11; tick B 0x465c90 through creature.rs): the grabber read from
/// `grabber_view`, the heading `A+0x5fe` = `A+0x600` = `C+0x64`, the landing damage through this actor's damage
/// handler with the picked-up hit query, and the exit to state 0 (or death). Tick A is a no-op: no dispatcher, no
/// input, so the brain's outputs are not consumed [Observed]; nothing else suspends the brain [INFERRED: no reader
/// of the picked-up status `A+0x630 & 0x80` was traced].
fn run_picked_up(state: &mut Control, lib: &Library, source: &Source, preview: &mut Preview, dt: f32) -> Result<(), String> {
    if state.input_word != 0 || state.stick > 0.1 {
        state.picked_inputs_ignored += 1;
    }
    if state.reaction.take().is_some() {
        // The picked-up hit query (0 / 3) lets no reaction through; counted, not hidden.
        state.picked_reactions_dropped += 1;
    }
    // Tick B pre-step (boss-filters.md 1.5): categories 3/4, 11, 28..31 stamp the window's last-hit time S+4.
    if let Some(v) = state.victim.as_mut() {
        if matches!(v.category, 3 | 4 | 11 | 28..=31) {
            v.boss.win.last_hit = v.now;
        }
    }
    let view = state.grabber_view.clone();
    let (grounded, speed) = state.mover.map_or((true, 0.0), |m| (m.support.supported, m.body_velocity.length()));
    let cement = matches!(state.category, 24 | 25);
    let mut stats = std::mem::take(&mut state.jump_stats);
    let mut requested = state.anim_request.take();
    let (out, error) = {
        let mut anim = LabAnim { lib, source, preview, stats: &mut stats, requested: &mut requested, error: None };
        let out = state.creature.tick(&mut anim, view.as_ref(), grounded, speed, cement, dt);
        (out, anim.error.take())
    };
    state.jump_stats = stats;
    state.anim_request = requested;
    if let Some(e) = error {
        return Err(e);
    }
    state.creature.stats.groups.insert(preview.clip_name.to_ascii_lowercase());
    let Some(out) = out else {
        return switch_melee(state, lib, source, preview, tf_core::melee::state::NORMAL, Vec3::ZERO);
    };
    state.heading_units = out.heading;
    state.target_heading_units = out.heading;
    state.heading = f32::from(out.heading) * (std::f32::consts::TAU / 65536.0);
    if let Some(d) = out.landing_damage {
        // Thrown-creature landing decal 0x465f34: size 3.0 at the body point.
        state.decal_requests.push((state.position, 3.0));
        let impact = super::creature::landing_impact(d);
        if let Some(mut v) = state.victim.take() {
            // 0x4659a0 calls the damage handler 0x464960 directly (no 0x464e90): the hit source A+0x2a0 keeps the last
            // hit's point (boss-filters.md 10.4), and the bookkeeping point is the actor position 0x445460.
            let kept_source = v.source;
            let position = state.position;
            let outcome = {
                let mut hooks = Hooks { state: &mut *state, impact, recoil_clip: false };
                tf_core::damage::hit_with(&mut v, &impact, 1.0, 0, position, &mut hooks, dt)
            };
            v.source = kept_source;
            state.damage_stats.hits += 1;
            state.damage_stats.last = Some("IMPACT_CREATURETHROWN".into());
            let died = match outcome {
                tf_core::damage::Outcome::Applied { damage, death, .. } => {
                    state.damage_stats.applied += 1;
                    state.damage_stats.damage += damage;
                    state.creature.stats.landing_applied += damage;
                    death
                }
                tf_core::damage::Outcome::Refused => {
                    state.damage_stats.refused += 1;
                    false
                }
                tf_core::damage::Outcome::Ignored => {
                    state.damage_stats.ignored += 1;
                    false
                }
            };
            state.victim = Some(v);
            if died {
                state.creature.stats.landing_deaths += 1;
                state.creature.picked = None;
                enter_death(state);
                return Ok(());
            }
        }
    }
    if out.exit {
        // Exit 0x40ef30 -> state 0 (the ordinary state requests idle).
        return switch_melee(state, lib, source, preview, tf_core::melee::state::NORMAL, Vec3::ZERO);
    }
    Ok(())
}

/// Pickup state 1 tick A 0x452290 (grab at the start-clip end through the frame's target).
fn run_pickup(state: &mut Control, lib: &Library, source: &Source, preview: &mut Preview, dt: f32) -> Result<(), String> {
    if state.reaction.is_some() {
        // A reacting hit in state 1 (AI kinds 2-4, player SPECIAL / SHOCKWAVE): the scheduler's recoil
        // releases the object [LAB: through state 0 on the next tick].
        state.pickup = None;
        state.phase = "robot".into();
        state.knocked_release = true;
        return Ok(());
    }
    let Some(mut p) = state.pickup.take() else {
        state.phase = "robot".into();
        return Ok(());
    };
    // The drop release test of the consumer pass (0x46d075..0x46d14d) runs at the tick head, before this state
    // update [Observed]: with the drop flag 0x200 and a carry link, release when the stored CARRYPOS parameter
    // A+0x1260 is 2.0, or the drop group has no clip, or the requested drop group is the primary clip (+0x84) with
    // progress +0x98 >= 1.0. With both anim layers' events (ANIM-5) a marker that fires during the blend is
    // overwritten by the carry clip's CARRYPOS 0/1 dispatched after it (Starscream smalldrop), so the clip end is
    // what releases; the state then exits on the same tick.
    let drop_group = p.desc.drop;
    let no_clip = !preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(drop_group));
    let finished = preview.group_active(drop_group, false) && preview.primary_layer().is_some_and(|l| l.progress >= 1.0);
    if p.drop_release && (state.prop_link.is_some() || state.host_load.is_some()) && (state.carry_marker || no_clip || finished) {
        state.drop_release_due = true;
    }
    // The throw release test just before it (0x46cf87..0x46cfae) [Observed]: holding (A+0x590), the throw flag 0x100
    // and the stored CARRYPOS parameter 2.0 -> throw 0x44d730 (props or the carried creature). TICK-2: both releases
    // run here, at the tick head, not after this tick's state update.
    if p.throw_release && (state.prop_link.is_some() || state.host_load.is_some() || state.carried.is_some()) && state.carry_marker {
        state.throw_release_due = true;
    }
    let mut stats = std::mem::take(&mut state.jump_stats);
    let mut requested = state.anim_request.take();
    let mut holding = state.holding;
    let out = {
        let mut anim = LabAnim { lib, source, preview, stats: &mut stats, requested: &mut requested, error: None };
        let mut out = p.tick(&mut anim, &mut holding, state.stick, true);
        if out.grab {
            // Re-scan at the start-clip end (0x439c50) + kind match + validate 0x424c70 + grab 0x44cdd0.
            // A creature start re-scans the lying creatures (lab NPC, AI actors) with the same cone and reach.
            let creature = if state.creature_target { super::creature::target(state) } else { None };
            let target = if state.creature_target { creature.map(|_| (usize::MAX, p.desc.kind)) } else { state.pickup_candidate.filter(|(_, k)| *k == p.desc.kind) };
            match target {
                Some((index, _)) => {
                    state.pickup_stats.grabs += 1;
                    if let Some((c, at)) = creature {
                        // Victim -> state 2 (npc.rs / actors.rs commit it this tick); H2H_Grab (SFX 0x4a) at the
                        // grabbed creature (0x45268d), before the lift.
                        state.creature_link = Some(c);
                        state.sfx_index_requests.push((0x4a, at, 1.0));
                    } else {
                        state.link_request = Some(index);
                    }
                    p.grab_result(&mut anim, true);
                }
                None => {
                    state.pickup_stats.fails += 1;
                    p.grab_result(&mut anim, false);
                }
            }
            out.grab = false;
        }
        if let Some(e) = anim.error.take() {
            return Err(e);
        }
        out
    };
    state.jump_stats = stats;
    state.anim_request = requested;
    // props.rs releases (throw / drop) clear `holding` between ticks; the tick sets it at lift end.
    state.holding = holding;
    state.pickup_stats.groups.insert(preview.clip_name.to_ascii_lowercase());
    if out.aim {
        // Heading closes 15 dt of the wrapped error toward the lock target. Without a lock the held aim point lies
        // straight ahead (0x447380 while holding), so there is no turn. LAB without the native camera: the neutral
        // target.
        let target = if state.ai {
            state.aim_point
        } else if state.host_load.is_some() {
            // The host's crosshair says where it goes.
            state.lock_target.or(state.aim_point)
        } else if state.aim_point.is_some() || state.robot_camera_pitch.is_some() {
            state.lock_target
        } else {
            state.lab_target
        };
        if let Some(t) = target {
            let want = tf_core::specials::bearing_units(state.position, t);
            let err = tf_core::melee::wrap16(i32::from(want) - i32::from(state.heading_units));
            state.heading_units = (i32::from(state.heading_units) + (err as f32 * (15.0 * dt).min(1.0)) as i32) as u16;
            state.heading = f32::from(state.heading_units) * (std::f32::consts::TAU / 65536.0);
        }
        // 0x452790 / 0x452797 write the target with the heading: the turn before the throw ends here.
        state.target_heading_units = state.heading_units;
    }
    if out.exit {
        if !state.holding {
            state.carry_kind = None;
            state.creature_target = false;
        }
        if out.cancelled {
            state.strafe_timers[0] = 0.0;
        } else {
            state.strafe_timers[0] = state.strafe_timers[0].max(0.1);
        }
        state.phase = "robot".into();
        state.pending = Some(if state.holding { tf_core::pickup::descriptor(p.desc.kind).idle } else { "idle" }.into());
        return Ok(());
    }
    state.pickup = Some(p);
    Ok(())
}

impl Control {
    /// Class sound name for a table base and this actor's side/size column (0x40ddd0).
    pub fn class_name(&self, base: usize) -> &'static str {
        tf_core::audio::CLASS_TABLE[tf_core::audio::class_index(base, self.side_decepticon, self.size_large).min(48)]
    }
    pub fn class_sound(&mut self, base: usize) {
        let n = self.class_name(base).to_string();
        self.sound_requests.push(n);
    }
    /// Class sound at an explicit emitter (0x40dd80 with a non-feet position).
    pub fn class_sound_at(&mut self, base: usize, at: Vec3) {
        let n = self.class_name(base).to_string();
        self.sound_requests_at.push((n, at));
    }
}

/// Class sounds of the state hooks (0x40dd80 callers and the actor-states.md consumers): landing
/// 0xd (jump/fall touchdown), roll 0x15 (dodge init, strafe dodge start), block 0x19 (block init),
/// hurt 0x2d (recoil init), pickup lift 0x21 / 0x1d (grab success).
fn class_sound_watch(state: &mut Control) {
    use tf_core::audio::class;
    let reactions: u32 = state.damage_stats.reactions.iter().filter(|(k, _)| k.as_str() != "none").map(|(_, v)| *v).sum();
    let now = [state.jump_stats.landings as u32, state.strafe_dodges, state.dodge_entries, state.block_entries, reactions, state.pickup_stats.grabs, state.jump_stats.jump_sounds];
    let bases = [class::LAND, class::ROLL, class::ROLL, class::BLOCK, class::HURT, usize::MAX, class::JUMP];
    for i in 0..7 {
        if now[i] > state.sound_seen[i] {
            let base = if bases[i] == usize::MAX {
                if state.carry_kind == Some(tf_core::pickup::Kind::Block) { class::LIFT_BLOCK } else { class::LIFT_OTHER }
            } else {
                bases[i]
            };
            state.class_sound(base);
        }
    }
    state.sound_seen = now;
}

/// Nitro / boost sound trio: SFX_NITROSTART (0xab) on the first boosting frame, SFX_NITROLOOP
/// (0xac) refreshed while boosting, SFX_NITROEND (0xad) once when it ends (the loop then fades).
fn boost_sounds(state: &mut Control, on: bool, position: Vec3) {
    if on && !state.boost_sound_was {
        state.sfx_index_requests.push((0xab, position, 1.0));
    }
    if on {
        state.loops_wanted.push(super::audio::LoopRequest { name: String::new(), emitter: "vehicle".into(), position, volume_scale: 1.0, pitch_scale: 1.0, sfx: Some(0xac) });
    }
    if !on && state.boost_sound_was {
        state.sfx_index_requests.push((tf_core::audio::engine::SHIFT, position, 1.0));
    }
    state.boost_sound_was = on;
}

