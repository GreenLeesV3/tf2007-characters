//! AI Transformers in a host's game: whose side they are on, whom they fight and what the host tells them to do.
//! None of it is the original's, where every AI actor fights the player (actors.rs); without a call from the host an
//! AI Transformer behaves as there.
use crate::actor::{CarAi, Control};
use crate::actors::{AiActor, course_ray_hit};
use crate::brain::{Opponent, Output};
use crate::host::Host;
use bevy::prelude::*;

/// Body ids of actors in another actor's shooting world: this plus the attacker id (0 = the player).
pub const ACTOR_BASE: u32 = 0x2_0000;

/// Whom an AI Transformer fights.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Foe {
    #[default]
    Player,
    /// Its index in the list of AI actors.
    Ai(usize),
    /// A host target's id.
    Host(u32),
    Nobody,
}

/// Who decides that.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Choice {
    /// The nearest of the other side.
    #[default]
    Nearest,
    /// The host; when that one is gone, the nearest again.
    Host(Foe),
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum Order {
    /// The original's fighting script. An ally with nobody to fight follows the player.
    #[default]
    Fight,
    Wait,
    /// To a point, and to stand within `near` of it.
    Go { to: Vec3, near: f32 },
    /// After the player, `near` behind.
    Follow { near: f32 },
}

/// The form the host wants an AI Transformer in.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Form {
    /// As its script has it; on the way after the player: a vehicle when he is one and far ahead.
    #[default]
    Free,
    Robot,
    Vehicle,
}

/// What the host has said about one AI Transformer.
#[derive(Debug, Clone, Default)]
pub struct Will {
    pub ally: bool,
    pub choice: Choice,
    pub order: Order,
    pub form: Form,
    /// Whom it fights this tick.
    pub foe: Foe,
    detour: Detour,
    /// Seconds until it may change form again.
    pause: f32,
    /// It is a vehicle because of an order, not by its script (the original has opponents that drive and fly).
    sent: bool,
}

impl Will {
    /// Whether the original's script has the word.
    fn scripted(&self, vehicle: bool) -> bool {
        self.order == Order::Fight
            && self.foe != Foe::Nobody
            && match self.form {
                Form::Free => !(vehicle && self.sent),
                Form::Robot => !vehicle,
                Form::Vehicle => false,
            }
    }
}

/// An ally sees the other side this far away.
const SIGHT: f32 = 90.0;
/// It keeps this far from the player when it has nobody to fight.
const NEAR: f32 = 10.0;

/// The player as the choice and the orders need him.
#[derive(Clone, Copy)]
pub struct Leader {
    pub position: Vec3,
    pub alive: bool,
    pub vehicle: bool,
    pub speed: f32,
}
impl Leader {
    pub fn of(c: &Control) -> Self {
        let o = Opponent::of(c);
        Self { position: c.position, alive: o.is_some_and(|o| o.alive), vehicle: c.phase == "vehicle", speed: o.map_or(0.0, |o| o.speed) }
    }
}

pub fn alive(c: &Control) -> bool {
    c.enabled && c.victim.as_ref().is_none_or(|v| !v.dead)
}

/// Whether actor `a` may hurt `b`: the other side, or the one it has been set on.
pub fn hostile(actors: &[AiActor], a: usize, b: usize) -> bool {
    a != b && (actors[a].will.ally != actors[b].will.ally || actors[a].will.foe == Foe::Ai(b))
}

/// Whether actor `a` may hurt the player.
pub fn hurts_player(w: &Will) -> bool {
    !w.ally || w.foe == Foe::Player
}

/// Every AI actor's opponent for this tick. It stays with the one it has until another is clearly nearer.
pub fn choose(actors: &mut [AiActor], player: Leader, host: &Host) {
    let there: Vec<(bool, bool, Vec3)> = actors.iter().map(|a| (!a.removed && alive(&a.control), a.will.ally, a.control.position)).collect();
    for i in 0..actors.len() {
        let w = &actors[i].will;
        let set = match w.choice {
            Choice::Nearest => None,
            Choice::Host(Foe::Player) => player.alive.then_some(Foe::Player),
            Choice::Host(Foe::Ai(j)) => there.get(j).filter(|t| t.0 && j != i).map(|_| Foe::Ai(j)),
            Choice::Host(Foe::Host(id)) => host.targets.iter().any(|t| t.id == id).then_some(Foe::Host(id)),
            Choice::Host(Foe::Nobody) => Some(Foe::Nobody),
        };
        actors[i].will.foe = set.unwrap_or_else(|| nearest(i, &there, w, player));
    }
}

fn nearest(i: usize, there: &[(bool, bool, Vec3)], w: &Will, player: Leader) -> Foe {
    let at = there[i].2;
    let mut all: Vec<(Foe, f32)> = there
        .iter()
        .enumerate()
        .filter(|(j, t)| *j != i && t.0 && t.1 != w.ally)
        .map(|(j, t)| (Foe::Ai(j), t.2.distance(at)))
        .filter(|(_, d)| *d < SIGHT)
        .collect();
    if !w.ally {
        // The original's AI knows nobody but him, dead or alive.
        if all.is_empty() { return Foe::Player }
        if player.alive { all.push((Foe::Player, player.position.distance(at))) }
    }
    let Some(best) = all.iter().copied().min_by(|a, b| a.1.total_cmp(&b.1)) else { return Foe::Nobody };
    all.into_iter().find(|(f, d)| *f == w.foe && *d < 1.4 * best.1 + 4.0).unwrap_or(best).0
}

/// A target of the host's in the brain's terms.
pub fn of_target(t: &crate::host::Target) -> Opponent {
    let foot = t.position - Vec3::Y * t.half_height;
    Opponent {
        position: foot,
        centre: t.position,
        radius: t.radius,
        alive: true,
        large: false,
        attacking: false,
        heavy_recoil: false,
        eye: t.position + Vec3::Y * (0.75 * t.half_height),
        speed: 0.0,
    }
}

/// A way around what stands between an actor and its goal, for worlds without the original's path networks: along the
/// obstacle on one side until the way to the goal is free. It has no map: out of a courtyard the host must lead it with
/// [`Order::Go`].
#[derive(Debug, Clone, Copy, Default)]
struct Detour {
    /// 0: straight on.
    side: f32,
    angle: f32,
    time: f32,
}

impl Detour {
    /// Where to steer. `free(direction, distance)`: nothing in the way.
    fn steer(&mut self, here: Vec3, goal: Vec3, look: f32, dt: f32, free: impl Fn(Vec3, f32) -> bool) -> Vec3 {
        let to = (goal - here).with_y(0.0);
        let far = to.length();
        if far < 1e-3 { return goal }
        let ahead = to / far;
        let turned = |deg: f32| Quat::from_rotation_y(deg.to_radians()) * ahead;
        self.time += dt;
        // Back to the straight way only when it is free for longer than the look that blocked it.
        if free(ahead, far.min(if self.side == 0.0 { look } else { 2.0 * look })) && (self.side == 0.0 || self.time > 0.4) {
            *self = Self::default();
            return goal;
        }
        const STEP: f32 = 15.0;
        if self.side == 0.0 {
            let open = |side: f32| (1..=11).map(|k| k as f32 * STEP).find(|a| free(turned(side * a), look)).unwrap_or(180.0);
            self.side = if open(1.0) <= open(-1.0) { 1.0 } else { -1.0 };
            (self.angle, self.time) = (0.0, 0.0);
        } else if self.time > 15.0 {
            // Nothing on this side.
            self.side = -self.side;
            (self.angle, self.time) = (0.0, 0.0);
        }
        // Along the obstacle: the least turn that is free, but no more than a quarter back at a time.
        let from = ((self.angle - 90.0) / STEP).max(0.0) as i32;
        self.angle = (from..=12).map(|k| k as f32 * STEP).find(|a| free(turned(self.side * a), look)).unwrap_or(180.0);
        here + turned(self.side * self.angle) * look
    }
}

/// Nothing steeper than he can walk within `far`: rays at half his height, down the middle and along both sides.
fn free(centre: Vec3, width: f32, dir: Vec3, far: f32) -> bool {
    let side = Vec3::Y.cross(dir) * width;
    [Vec3::ZERO, side, -side].iter().all(|s| course_ray_hit(centre + *s, dir, far + width).is_none_or(|(_, n)| n.y.abs() > 0.6))
}

/// The steer point `to` or a way around what is in between.
pub fn around(w: &mut Will, me: &Control, to: Vec3, dt: f32) -> Vec3 {
    let here = me.position;
    if (to - here).with_y(0.0).length() < 2.0 { return to }
    let vehicle = me.phase == "vehicle";
    let centre = if vehicle { here + Vec3::Y * 1.5 } else { me.body_centre() };
    let look = if vehicle { 25.0 } else { 9.0 };
    let width = me.mover.map_or(me.body_radius, |m| m.profile.radius).max(1.0);
    w.detour.steer(here, to, look, dt, |d, far| free(centre, width, d, far))
}

/// The host's order for this tick, in the brain's terms. None: his script goes on.
pub fn march(w: &mut Will, me: &Control, player: Leader, foe: Option<Opponent>, dt: f32) -> Option<Output> {
    w.pause = (w.pause - dt).max(0.0);
    let vehicle = me.phase == "vehicle";
    if me.phase == "robot" && w.pause == 0.0 {
        w.sent = false;
    }
    if w.scripted(vehicle) {
        return None;
    }
    let (goal, near) = match w.order {
        // A vehicle runs its opponent down.
        Order::Fight if w.foe != Foe::Nobody && w.form == Form::Vehicle => (foe.map(|o| o.position), 0.0),
        Order::Fight if w.foe != Foe::Nobody => (None, 0.0),
        Order::Fight if w.ally => (Some(player.position), NEAR),
        Order::Fight | Order::Wait => (None, 0.0),
        Order::Go { to, near } => (Some(to), near),
        Order::Follow { near } => (Some(player.position), near),
    };
    let mut out = Output::default();
    let far = goal.map_or(0.0, |g| (g - me.position).with_y(0.0).length());
    let after = matches!(w.order, Order::Follow { .. }) || (w.order == Order::Fight && w.foe == Foe::Nobody && w.ally);
    let want = match w.form {
        Form::Robot => false,
        Form::Vehicle => true,
        Form::Free if after => (player.vehicle && far > 15.0) || (vehicle && far > 40.0),
        // Told to go or to wait he stays what he is; to fight he stands up.
        Form::Free => vehicle && !matches!(w.order, Order::Fight),
    };
    if want != vehicle && w.pause == 0.0 && (vehicle || me.phase == "robot") && me.can_transform {
        out.press.push(KeyCode::KeyT);
        w.pause = 2.0;
        w.sent = want;
    }
    if vehicle {
        out.car = Some(if me.host_drives || me.host_flies > 0 {
            None
        } else {
            goal.filter(|_| far > near.max(4.0)).map_or(Some(CarAi::Park), |g| {
                let speed_mph = (12.0 + far * 1.2 + if after { 2.3 * player.speed } else { 0.0 }).min(90.0);
                Some(CarAi::Drive { goal: around(w, me, g, dt), speed_mph, arrival: None, k: 100.0 })
            })
        });
        return Some(out);
    }
    if let Some(g) = goal.filter(|_| far > near.max(0.5)) {
        out.request = Some(tf_core::ai::MoveRequest { goal: g, r1: 0.0, r2: near, mode: 7 });
        out.run = far > near + 5.0 || (after && player.speed > 8.0);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn will(ally: bool, foe: Foe) -> Will {
        Will { ally, foe, ..default() }
    }
    fn hero(x: f32, alive: bool) -> Leader {
        Leader { position: Vec3::X * x, alive, vehicle: false, speed: 0.0 }
    }

    #[test]
    fn without_allies_everyone_fights_the_player() {
        let there = [(true, false, Vec3::ZERO), (true, false, Vec3::X * 3.0)];
        for alive in [true, false] {
            assert_eq!(nearest(0, &there, &will(false, Foe::Player), hero(500.0, alive)), Foe::Player);
        }
    }

    #[test]
    fn sides_fight_the_nearest_of_the_other_and_stay_with_it() {
        // Two enemies, an ally between them.
        let there = [(true, false, Vec3::ZERO), (true, true, Vec3::X * 20.0), (true, false, Vec3::X * 45.0)];
        assert_eq!(nearest(1, &there, &will(true, Foe::Nobody), hero(20.0, true)), Foe::Ai(0));
        // The other is 25 away against 20: not enough to change.
        assert_eq!(nearest(1, &there, &will(true, Foe::Ai(2)), hero(20.0, true)), Foe::Ai(2));
        assert_eq!(nearest(0, &there, &will(false, Foe::Player), hero(5.0, true)), Foe::Player);
        assert_eq!(nearest(0, &there, &will(false, Foe::Player), hero(60.0, true)), Foe::Ai(1));
        // With the enemies down the ally has nobody.
        let there = [(false, false, Vec3::ZERO), there[1], (false, false, Vec3::ZERO)];
        assert_eq!(nearest(1, &there, &will(true, Foe::Ai(0)), hero(0.0, true)), Foe::Nobody);
    }

    #[test]
    fn the_script_keeps_its_own_vehicles() {
        assert!(will(false, Foe::Player).scripted(true) && will(false, Foe::Player).scripted(false));
        assert!(!Will { sent: true, ..will(true, Foe::Ai(0)) }.scripted(true), "an ally that followed as a car stands up to fight");
        assert!(!Will { form: Form::Robot, ..default() }.scripted(true));
        assert!(!will(true, Foe::Nobody).scripted(false));
        assert!(!Will { order: Order::Wait, ..default() }.scripted(false));
    }

    #[test]
    fn a_wall_is_walked_around() {
        // A wall across the way at z = 10, from x = -30 to x = 12, one unit thick.
        let blocked = |p: Vec3| (9.0..11.0).contains(&p.z) && (-30.0..12.0).contains(&p.x);
        let (mut d, mut p, goal) = (Detour::default(), Vec3::ZERO, Vec3::Z * 40.0);
        let mut steps = 0;
        while p.distance(goal) > 1.0 {
            let to = d.steer(p, goal, 6.0, 0.05, |dir, far| (0..=(far * 4.0) as i32).all(|k| !blocked(p + dir * (k as f32 * 0.25))));
            p += (to - p).with_y(0.0).normalize() * 0.5;
            assert!(!blocked(p), "in the wall at {p}");
            steps += 1;
            assert!(steps < 250, "lost at {p}");
        }
        assert_eq!(d.side, 0.0);
    }
}
