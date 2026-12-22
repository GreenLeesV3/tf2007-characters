//! Creature pickup, victim side (research/notes/actor-states.md 11, 12.4, 12.5): what the lab NPC (npc.rs) and
//! the AI actors (actor.rs "picked_up", actors.rs) share when the player grabs, carries and throws them. One code
//! path for both victims: the target choice, the grabber as the victim reads it (`G = V+0x524`), the picked-up
//! state 2 (tf_core::pickup::PickedUp, tick B 0x465c90), the carry attach, the creature throw (0x439e80), the
//! thrown bit and its whoosh, the landing damage (0x4659a0) and the grabber-ignore no-collide pair (0x44d2b0 /
//! 0x407e30). Each host keeps its own body (mover), animation host and damage handler.
use super::actor::Control;
use bevy::prelude::*;

/// Which creature the player targets / carries. `Ai` holds the AI actor's index (`AiActor::index`, 1..).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Creature {
    Npc,
    Ai(usize),
}

/// Lying after a flyback: `A+0x62c & 0x40000`, set by recoil tick B for AI actors while flybackrecover /
/// flybackintorecover play, cleared at get-up (0x46832a) and on recoil exit (0x40ff7b) [Observed, 11.1]. The only
/// pickable creature (pickable test 0x424be0); the `PickedUp` ability has no reader on this path.
pub fn lying_group(group: &str) -> bool {
    matches!(group, "flybackrecover" | "flybackintorecover")
}

/// The player's creature target this frame (dispatcher row 11, and the re-scan at the start-clip end): lying
/// creatures within 60 degrees of the facing (scan 0x439c50) and within 5.76 x scale of the grab point (validate
/// 0x424c70). Several in reach: the nearest to the grab point [INFERRED tie-break; the native score multiplies the
/// class weight (100 for actors) by the candidate record +0x24, whose meaning is OPEN].
pub fn target(c: &Control) -> Option<(Creature, Vec3)> {
    let facing = Quat::from_rotation_y(c.heading) * Vec3::Z;
    let scale = c.actor_scale.max(1e-6);
    let grab = c.position + Vec3::Y + facing.with_y(0.0).normalize_or_zero() * 4.0;
    c.npc_candidate
        .map(|p| (Creature::Npc, p))
        .into_iter()
        .chain(c.ai_creature_candidates.iter().map(|(i, p)| (Creature::Ai(*i), *p)))
        .filter(|(_, p)| tf_core::pickup::in_front(c.position, facing, *p) && tf_core::pickup::in_reach(c.position, facing, scale, *p))
        .min_by(|a, b| (a.1 - grab).length_squared().total_cmp(&(b.1 - grab).length_squared()))
}

/// The grabber as the victim's tick reads it, snapshotted from the player's Control and primary clip.
#[derive(Debug, Clone, Default)]
pub struct GrabberView {
    pub heading_units: u16,
    /// G's primary group (blockpickupstart / blockpickup / blockpickupfail keep sub 0; blockthrow / blockdrop).
    pub group: String,
    /// G in state 0 (ordinary / carry) or 1 (pickup).
    pub ordinary_or_pickup: bool,
    /// G in recoil 0xf: the victim is dropped (0x465d14).
    pub recoiling: bool,
    /// G still holds (`G+0x590`).
    pub holding: bool,
    /// G's CARRYPOS pose this frame (props.rs).
    pub carry_pose: Option<Mat4>,
    /// G's capsule (the thrower for the thrown-bit contact and the no-collide pair).
    pub body: Option<tf_core::mover::Controller>,
}

impl GrabberView {
    /// The victim's `held` flag (the carry link is this victim) is set from `g.carried` by its host.
    pub fn of(g: &Control, group: &str) -> Self {
        Self {
            heading_units: g.heading_units,
            group: group.to_string(),
            ordinary_or_pickup: matches!(g.phase.as_str(), "robot" | "pickup"),
            recoiling: g.phase == "recoil",
            holding: g.holding,
            carry_pose: g.carry_pose,
            body: g.mover.filter(|_| g.enabled),
        }
    }

    fn grabber(&self) -> tf_core::pickup::Grabber<'_> {
        tf_core::pickup::Grabber {
            heading_units: self.heading_units,
            group: &self.group,
            ordinary_or_pickup: self.ordinary_or_pickup,
            recoiling: self.recoiling,
            holding: self.holding,
            // The failed-throw re-hold (12.5b) is not hosted [LAB]: the lab's throws are never obstructed.
            hold_flags: false,
        }
    }
}

/// Counters of one creature victim.
#[derive(Debug, Clone, Default)]
pub struct VictimStats {
    pub grabs: u32,
    pub throws: u32,
    /// Landing damage requested by sub 3 (500, DroneCement 100) and the landings.
    pub landing_damage: f32,
    pub landings: u32,
    /// Landing damage that killed.
    pub landing_deaths: u32,
    /// Landing damage the victim's damage handler applied (after its own filters).
    pub landing_applied: f32,
    /// Clips seen while picked up (pickedup_struggle / pickedup_thrown / pickedup_land ...).
    pub groups: std::collections::BTreeSet<String>,
    /// Picked-up subs and groups requested while picked up.
    pub subs: std::collections::BTreeSet<u8>,
    /// Ticks held (sub 1) and the largest |heading - (G heading + 180 deg)| then (deg).
    pub held_ticks: u32,
    pub held_heading_error_deg: f32,
    /// Exits of state 2 by reason.
    pub exits: std::collections::BTreeMap<&'static str, u32>,
    /// Thrown-robot whoosh frames (0x4f3670 on the creature record) and how the thrown bit ended.
    pub whoosh_ticks: u32,
    pub whoosh_max_volume: f32,
    pub thrown_clears: std::collections::BTreeMap<&'static str, u32>,
    /// Ticks the no-collide pair with the grabber outlived its 0x407e30 tick (bodies still touching), and the ends.
    pub ignore_ticks: u32,
    pub ignore_ends: u32,
    /// Throw speed and the launch velocity of the last throw.
    pub last_throw_speed: f32,
    pub last_throw_velocity: Option<Vec3>,
}

impl VictimStats {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({
            "grabs": self.grabs, "throws": self.throws, "landing_damage": self.landing_damage, "landings": self.landings,
            "landing_deaths": self.landing_deaths, "landing_applied": self.landing_applied, "groups": self.groups, "subs": self.subs, "held_ticks": self.held_ticks,
            "held_heading_error_deg": self.held_heading_error_deg, "exits": self.exits, "whoosh_ticks": self.whoosh_ticks,
            "whoosh_max_volume": self.whoosh_max_volume, "thrown_clears": self.thrown_clears, "ignore_ticks": self.ignore_ticks,
            "ignore_ends": self.ignore_ends, "last_throw_speed": self.last_throw_speed,
            "last_throw_velocity": self.last_throw_velocity.map(|v| v.to_array()),
        })
    }
}

/// A creature victim: picked-up state, thrown bit, grabber-ignore link.
#[derive(Debug, Clone, Default)]
pub struct Victim {
    pub picked: Option<tf_core::pickup::PickedUp>,
    /// The body is the grabber's carry link `G+0x520`: out of world collision (0x622530 at the grab, back at the
    /// release 0x429600) and placed by the grabber's CARRYPOS attach.
    pub held: bool,
    /// Creature record `rec+0xa9` bit 8 (thrown; set by the creature throw 0x43a13c) and whether the capsule has
    /// left the thrower's capsule since the release (LAB stand-in for the entity-contact clear, see `thrown_tick`).
    pub thrown: bool,
    pub thrown_clear_of_thrower: bool,
    /// This tick's thrown-object streak (0x45da30 from the whoosh pass, REND-8): the capsule centre, its radius and
    /// core half length (shape +0x2c / +0x3c), while thrown with |body v|^2 >= 25; None otherwise.
    pub streak: Option<(Vec3, f32, f32)>,
    /// Grabber-ignore timer `A+0x404` (0.01 at the release 0x44d2b0): while set, the victim's capsule and the
    /// grabber's form a no-collide pair.
    pub ignore: Option<f32>,
    pub stats: VictimStats,
}

impl Victim {
    /// Grab commit 0x44cdd0 -> state 2 (factory 0x4266f8, init 0x40ef10): sub 0, the current heading. Holding and
    /// thrown are exclusive (the commit clears the held record's thrown bit).
    pub fn grab(&mut self, heading_units: u16) {
        self.picked = Some(tf_core::pickup::PickedUp::init(heading_units));
        self.stats.grabs += 1;
        self.ignore = None;
        if std::mem::take(&mut self.thrown) {
            *self.stats.thrown_clears.entry("grab").or_default() += 1;
        }
    }

    /// Picked-up tick B 0x465c90 with the seek factor of this frame (global 0x718684 "SEEK_0_25" = 1 - 2^(-4 dt),
    /// written by 0x4ab50e). `grounded` = not airborne (`A+0xa88 & 1` clear), `speed` = |A+0xa10|, `cement` =
    /// DroneCement (categories 24/25). The grabber link holds until the 0.25 s release of sub 3.
    #[allow(clippy::too_many_arguments)]
    pub fn tick(&mut self, anim: &mut impl tf_core::melee::Anim, g: Option<&GrabberView>, grounded: bool, speed: f32, cement: bool, dt: f32) -> Option<tf_core::pickup::PickedOut> {
        let p = self.picked.as_mut()?;
        let grabber = g.filter(|_| !p.released).map(GrabberView::grabber);
        let recoiling = grabber.is_some_and(|g| g.recoiling);
        let seek = 1.0 - 2.0f32.powf(-4.0 * dt);
        let out = p.tick(anim, grabber, grounded, speed, cement, seek, dt);
        self.stats.subs.insert(p.sub);
        if p.sub == 1 {
            if let Some(g) = g {
                self.stats.held_ticks += 1;
                let err = tf_core::melee::wrap16(i32::from(out.heading) - i32::from(g.heading_units.wrapping_add(0x8000))).unsigned_abs() as f32 * (360.0 / 65536.0);
                self.stats.held_heading_error_deg = self.stats.held_heading_error_deg.max(err);
            }
        }
        if let Some(d) = out.landing_damage {
            self.stats.landing_damage += d;
            self.stats.landings += 1;
        }
        if out.exit {
            let why = if recoiling {
                "grabber recoil"
            } else if p.sub == 5 {
                "landed"
            } else if p.sub >= 6 {
                "get down"
            } else {
                "grabber lost"
            };
            *self.stats.exits.entry(why).or_default() += 1;
            self.picked = None;
        }
        Some(out)
    }

    /// The creature throw has launched this body (0x439e80): velocity replaced, the thrown bit 0x43a13c, and the
    /// release 0x44d2b0 arms the grabber-ignore timer `A+0x404` = 0.01.
    pub fn launch(&mut self, m: &mut tf_core::mover::Controller, velocity: Vec3) {
        m.velocity = velocity;
        m.body_velocity = velocity;
        m.support.launch();
        self.thrown = true;
        self.thrown_clear_of_thrower = false;
        self.ignore = Some(0.01);
        self.stats.throws += 1;
        self.stats.last_throw_speed = velocity.length();
        self.stats.last_throw_velocity = Some(velocity);
    }

    /// Grabber-ignore tick 0x407e30 (as for props, props.rs `grabber_ignore`): the timer runs down from 0.01, an
    /// exact 0 waits one more frame (0.001), below 0 the pair ends once the two bodies no longer touch, else it
    /// re-arms 0.001. Returns whether the pair still holds this tick.
    pub fn ignore_tick(&mut self, me: &tf_core::mover::Controller, grabber: Option<&tf_core::mover::Controller>, dt: f32) -> bool {
        let Some(t) = self.ignore else { return false };
        let touching = grabber.is_some_and(|g| capsules_touch(me, g));
        match super::props::ignore_step(t, dt, || touching) {
            Some(t) => {
                self.ignore = Some(t);
                self.stats.ignore_ticks += 1;
                true
            }
            None => {
                self.ignore = None;
                self.stats.ignore_ends += 1;
                false
            }
        }
    }

    /// Thrown-robot whoosh (AUD-4 C, audio-loops-2.md 3.2) [Observed]: the creature record A+0x930 runs the prop
    /// path 0x4faa10 -> 0x4f3670 on its capsule body: while thrown and |body v| > 0.5, SFX 0x51 (robot MASS is
    /// always > 50) at the proxy body matrix with volume clamp01((s - 0.5) 0.05), its own voice. The bit ends at the
    /// first contact with an entity-bearing body (0x4f38d0) or below y = -170; plain ground does not clear it, so a
    /// landed robot that walks off keeps a quiet whoosh [INFERRED consequence]. LAB: entity contact = the capsule
    /// overlapping the thrower's capsule after it has once left it (no other lab entity meets a thrown creature);
    /// the asleep clear (+0x8e <= 0) has no creature-capsule counterpart here.
    pub fn thrown_tick(&mut self, m: &tf_core::mover::Controller, thrower: Option<&tf_core::mover::Controller>, emitter: &str, loops: &mut Vec<super::audio::LoopRequest>) {
        self.streak = None;
        if !self.thrown {
            return;
        }
        let overlap = thrower.is_some_and(|p| capsules_touch(m, p));
        let clear = if m.position.y < -170.0 {
            Some("below -170")
        } else if overlap && self.thrown_clear_of_thrower {
            Some("entity contact")
        } else {
            None
        };
        if !overlap {
            self.thrown_clear_of_thrower = true;
        }
        if let Some(why) = clear {
            self.thrown = false;
            *self.stats.thrown_clears.entry(why).or_default() += 1;
            return;
        }
        let s = m.body_velocity.length();
        // The whoosh pass also feeds the speed streaks 0x45da30 (|v|^2 >= 25, distance tested by the drawer).
        if s * s >= 25.0 {
            self.streak = Some((m.position, m.profile.radius, m.profile.half_segment));
        }
        if s > 0.5 {
            let volume = ((s - 0.5) * 0.05).clamp(0.0, 1.0);
            loops.push(super::audio::LoopRequest { name: String::new(), emitter: emitter.into(), position: m.position, volume_scale: volume, pitch_scale: 1.0, sfx: Some(0x51) });
            self.stats.whoosh_ticks += 1;
            self.stats.whoosh_max_volume = self.stats.whoosh_max_volume.max(volume);
        }
    }
}

/// Two character capsules in contact (LAB: radii summed horizontally, segments plus radii vertically).
pub fn capsules_touch(a: &tf_core::mover::Controller, b: &tf_core::mover::Controller) -> bool {
    let flat = Vec2::new(a.position.x - b.position.x, a.position.z - b.position.z).length();
    let vertical = (a.position.y - b.position.y).abs();
    flat < a.profile.radius + b.profile.radius && vertical < a.profile.half_segment + b.profile.half_segment + a.profile.radius + b.profile.radius
}

/// Carry attach 0x408040 for a creature: the body sits at the grabber's CARRYPOS pose, +2.0 up for creatures, its
/// linear velocity zeroed. The victim's own PickedupPosition / PickedupRotation offset (`def+0x2c0` / `def+0x2b0`,
/// INFERRED pairing) and the 0x407f20 ease-in are not applied [LAB].
pub fn hold(m: &mut tf_core::mover::Controller, pose: Mat4) {
    m.position = pose.w_axis.truncate() + Vec3::Y * 2.0;
    m.velocity = Vec3::ZERO;
    m.body_velocity = Vec3::ZERO;
}

/// Creature throw 0x44d730 -> 0x439e80 for the grabber `g` and a victim body at `body` of mass `victim_mass`:
/// the throw direction d of 12.5 (aim, arc lead, normalised: props.rs `throw_direction_for`), then y + 0.2
/// (0x439f07) with no second normalise, times (40 - 10 f) x ThrowScale (f = clamp((m_V - 750) / m_G, 0, 1))
/// [Observed 0x439e80..0x439fb4]. The grabber lets go (holding 0, link cleared) and plays the block throw sound
/// 0x29 at the victim's body (0x43a117). Returns the launch velocity.
pub fn throw(g: &mut Control, body: Vec3, victim_mass: f32) -> Vec3 {
    let d = super::props::throw_direction_for(g, body);
    let speed = tf_core::pickup::creature_throw(victim_mass, g.mass, g.throw_scale);
    g.class_sound_at(tf_core::audio::class::BLOCK_THROW, body);
    g.holding = false;
    g.carried = None;
    g.pickup_stats.creature_throws += 1;
    (d + Vec3::Y * 0.2) * speed
}

/// Landing damage 0x4659a0(5.0) as an impact: IMPACT_CREATURETHROWN 0x26 (no impacttypes.cfg record), kind 1,
/// through the victim's damage handler 0x464960 with its picked-up hit query (3 once landed).
pub fn landing_impact(damage: f32) -> tf_core::damage::Impact {
    tf_core::damage::Impact { id: 38, kind: tf_core::damage::kind::PHYSICS, recoil: 0, damage, ..Default::default() }
}
