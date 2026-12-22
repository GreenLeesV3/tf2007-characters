//! Pickup / carry / throw / drop: state 1 and carry-mode state 0 (private actor-states.md
//! section 12), plus the throw and drop velocity rules. World objects, the carry link and the
//! CARRYPOS attachment are host side.
use crate::melee::{Anim, end_threshold};
use glam::Vec3;

/// Object kind (`+0xaa & 3`, from PhysObjType HoldType: BOX 0, POLE 1, SMALL 2; CYLINDER -> BOX).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Block,
    Pole,
    Small,
}

impl Kind {
    pub fn from_hold_type(s: &str) -> Kind {
        match s.to_ascii_uppercase().as_str() {
            "POLE" => Kind::Pole,
            "SMALL" => Kind::Small,
            _ => Kind::Block,
        }
    }
}

/// Descriptor (table 0x6b5cdc): carry idle/walk, attack, start, pickup, fail, throw, drop groups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Descriptor {
    pub kind: Kind,
    pub idle: &'static str,
    pub walk: &'static str,
    pub attack: Option<&'static str>,
    pub start: &'static str,
    pub pickup: &'static str,
    /// The pole descriptor uses the BLOCK fail group (0x31), not polepickupfail.
    pub fail: &'static str,
    pub throw: &'static str,
    pub drop: &'static str,
}

pub const BLOCK: Descriptor = Descriptor {
    kind: Kind::Block,
    idle: "blockidle",
    walk: "blockwalk",
    attack: None,
    start: "blockpickupstart",
    pickup: "blockpickup",
    fail: "blockpickupfail",
    throw: "blockthrow",
    drop: "blockdrop",
};
pub const POLE: Descriptor = Descriptor {
    kind: Kind::Pole,
    idle: "poleidle",
    walk: "polewalk",
    attack: Some("poleattack"),
    start: "polepickupstart",
    pickup: "polepickup",
    fail: "blockpickupfail",
    throw: "polethrow",
    drop: "poledrop",
};
pub const SMALL: Descriptor = Descriptor {
    kind: Kind::Small,
    idle: "smallidle",
    walk: "smallwalk",
    attack: None,
    start: "smallpickupstart",
    pickup: "smallpickup",
    fail: "smallpickupfail",
    throw: "smallthrow",
    drop: "smalldrop",
};

pub fn descriptor(kind: Kind) -> Descriptor {
    match kind {
        Kind::Block => BLOCK,
        Kind::Pole => POLE,
        Kind::Small => SMALL,
    }
}

/// Controller flags `C+0x58`.
pub mod flags {
    pub const DONE: u32 = 0x01;
    pub const THROW: u32 = 0x02;
    pub const POLE_ATTACK: u32 = 0x04;
    pub const DROP: u32 = 0x08;
    pub const ATTEMPT: u32 = 0x10;
    pub const FAIL: u32 = 0x20;
    pub const LIFT: u32 = 0x40;
    pub const LIFT_HALF: u32 = 0x80;
}

/// State-0 request `C+0x38` handed to the pickup init.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    None,
    /// Hit by melee while holding: knocked out of the hands -> recoil.
    Knocked,
    /// Transform press while holding a non-creature.
    Drop,
}

/// Pickup state 1 (vtable 0x680e78; init 0x40ecc0, tick A 0x452290, exit 0x40edf0).
#[derive(Debug, Clone, PartialEq)]
pub struct Pickup {
    pub desc: Descriptor,
    pub flags: u32,
    /// Throw release flag `A+0x62c & 0x100` / drop release `& 0x200` raised this state.
    pub throw_release: bool,
    pub drop_release: bool,
}

/// What a tick asks of the host.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Out {
    /// Leave for state 0 (carry mode when holding).
    pub exit: bool,
    /// The start clip reached T: re-scan, kind-match and grab now; answer with `grab_result`.
    pub grab: bool,
    /// Knocked: switch to recoil 0xf with this level (2 creature, 1 object).
    pub recoil_level: Option<u8>,
    /// Throw: aim/turn toward the lock target this tick (heading closes 15 dt of the error).
    pub aim: bool,
    /// Throw follow-through cancelled by the stick (strafe re-entry delay 0).
    pub cancelled: bool,
}

impl Pickup {
    /// Init 0x40ecc0. `holding` = `A+0x590`; `pole_attack` = attack pressed while carrying a pole
    /// with a poleattack clip.
    pub fn init(desc: Descriptor, holding: bool, holding_creature: bool, request: Request, pole_attack: bool) -> (Self, Out) {
        let mut p = Self { desc, flags: 0, throw_release: false, drop_release: false };
        let mut out = Out::default();
        if !holding {
            p.flags |= flags::ATTEMPT;
        }
        match request {
            Request::Knocked => out.recoil_level = Some(if holding_creature { 2 } else { 1 }),
            Request::Drop => p.flags |= flags::DROP,
            Request::None => {
                if pole_attack {
                    p.flags |= flags::POLE_ATTACK;
                }
            }
        }
        (p, out)
    }

    /// The host's grab answer at the start-clip end (0x44cdd0 success, or failure / wrong kind).
    pub fn grab_result(&mut self, anim: &mut impl Anim, success: bool) {
        if success {
            self.flags |= flags::DONE | flags::LIFT | flags::LIFT_HALF;
        } else {
            anim.request(self.desc.fail);
            self.flags |= flags::FAIL;
        }
    }

    /// Tick A 0x452290 (after the host's hold re-confirm and the permission-free dispatcher rows).
    /// `holding` = `A+0x590` (written here); `stick` = stick magnitude; `player` for the half-way bit.
    pub fn tick(&mut self, anim: &mut impl Anim, holding: &mut bool, stick: f32, player: bool) -> Out {
        let mut out = Out::default();
        let t = end_threshold(stick, anim.lock_before());
        let f = self.flags;
        if f & flags::FAIL != 0 {
            anim.request(self.desc.fail);
            if anim.active(self.desc.fail) && anim.progress() >= t {
                out.exit = true;
            }
            return out;
        }
        if f & flags::LIFT != 0 {
            anim.request(self.desc.pickup);
            if anim.active(self.desc.pickup) {
                if player && anim.progress() >= 0.5 {
                    self.flags &= !flags::LIFT_HALF;
                }
                if anim.progress() >= t {
                    *holding = true;
                    out.exit = true;
                }
            }
            return out;
        }
        if f & flags::DONE != 0 {
            return out;
        }
        if f & flags::DROP != 0 {
            anim.request(self.desc.drop);
            if anim.active(self.desc.drop) || !anim.has(self.desc.drop) {
                let p = anim.progress();
                if *holding && p >= 0.2 {
                    self.drop_release = true;
                }
                if (!*holding && p >= t) || p >= 1.0 {
                    *holding = false;
                    out.exit = true;
                }
            }
            return out;
        }
        if f & flags::POLE_ATTACK != 0 {
            let g = self.desc.attack.unwrap_or("poleattack");
            anim.request(g);
            if anim.active(g) && anim.progress() >= t {
                out.exit = true;
            }
            return out;
        }
        if !*holding && f & flags::THROW == 0 {
            // Start.
            anim.request(self.desc.start);
            if f & flags::ATTEMPT != 0 && anim.active(self.desc.start) && anim.progress() >= t {
                self.flags &= !flags::ATTEMPT;
                out.grab = true;
            }
            return out;
        }
        // Throw.
        out.aim = true;
        self.flags |= flags::THROW;
        anim.request(self.desc.throw);
        if anim.active(self.desc.throw) {
            let p = anim.progress();
            if *holding && p >= 0.2 {
                self.throw_release = true;
            }
            if p >= t {
                self.flags |= flags::DONE;
                *holding = false;
                self.throw_release = false;
                out.exit = true;
            } else if p >= 0.3 && !*holding && stick > 0.5 {
                out.exit = true;
                out.cancelled = true;
            }
        }
        out
    }
}

/// Object throw speed and spin (0x44d730): f = clamp((m - 100) / (m_grabber + 150), 0, 1);
/// speed = lerp(75, 30, f) * ThrowScale, spin = lerp(10, 2.5, f).
pub fn object_throw(mass: f32, grabber_mass: f32, throw_scale: f32) -> (f32, f32) {
    let f = ((mass - 100.0) / (grabber_mass + 150.0)).clamp(0.0, 1.0);
    ((75.0 + (30.0 - 75.0) * f) * throw_scale, 10.0 + (2.5 - 10.0) * f)
}

/// Creature throw speed: (40 - 10 f) * ThrowScale, f = clamp((m_victim - 750) / m_grabber, 0, 1).
pub fn creature_throw(victim_mass: f32, grabber_mass: f32, throw_scale: f32) -> f32 {
    let f = ((victim_mass - 750.0) / grabber_mass).clamp(0.0, 1.0);
    (40.0 - 10.0 * f) * throw_scale
}

/// Throw direction: toward the aim point with the arc lead d.y -= 0.5 g max(|d| - 10, 0) /
/// (50 ThrowScale) (world gravity g, negative), normalised; degenerate -> facing.
pub fn throw_direction(object: Vec3, aim: Vec3, facing: Vec3, gravity: f32, throw_scale: f32) -> Vec3 {
    let mut d = aim - object;
    let len = d.length();
    if len < 1e-4 {
        return facing;
    }
    d.y -= 0.5 * gravity * (len - 10.0).max(0.0) / (50.0 * throw_scale);
    d.normalize_or(facing)
}

/// Carry-mode state 0 (ctor 0x40e5c0): walk speed = PickupPole/Block/SmallSpeed, no running, the
/// descriptor's idle/walk groups, attack -> state 1 (throw), strafe permission removed.
pub fn carry_speed(kind: Kind, pole: f32, block: f32, small: f32) -> f32 {
    match kind {
        Kind::Pole => pole,
        Kind::Block => block,
        Kind::Small => small,
    }
}

/// Reach test 0x424c70: body centre within 5.76 x scale of the grab point 0x407b50 (position +
/// (0, 1, 0) + 4.0 x flat facing).
pub fn in_reach(position: Vec3, facing: Vec3, scale: f32, body_centre: Vec3) -> bool {
    let grab = position + Vec3::Y + facing.with_y(0.0).normalize_or_zero() * 4.0;
    (body_centre - grab).length() <= 5.76 * scale
}

/// Candidate scan 0x439c50 facing gate: within 60 degrees of the facing (dot >= 0.5).
pub fn in_front(position: Vec3, facing: Vec3, body_centre: Vec3) -> bool {
    let d = (body_centre - position).with_y(0.0).normalize_or_zero();
    d.dot(facing.with_y(0.0).normalize_or_zero()) >= 0.5
}

/// One PhysObjType record (levels/*/physobjtypes*.ini).
#[derive(Debug, Clone, PartialEq)]
pub struct PhysObjType {
    pub global_id: String,
    pub name: String,
    pub size: Vec3,
    pub mass: f32,
    pub kind: Kind,
    /// PickupMode: ALWAYS 0, NEVER 1, UNPINNEDONLY 2 (table 0x6bdf94).
    pub pickup_mode: u8,
    /// PickupRotX/Y/Z (degrees) and PickupOffsetX/Y/Z: the authored carry offset.
    pub pickup_rot: Vec3,
    pub pickup_offset: Vec3,
    /// PinRelease and Energy: the spawn pins the prop (0x4f3850: frozen, E+0x8a = ftol(PinRelease x Energy)) when
    /// their product truncates to non-zero (physics::ram). Missing keys read 0 [INFERRED: the template ctor 0x4f59b0
    /// defaults not read].
    pub pin_release: f32,
    pub energy: f32,
    /// BlockAutoUnpin (key 44, template +0x128 bit 1 -> E+0xa9 bit 4): the car's unfreeze-ahead skips the prop.
    pub block_auto_unpin: bool,
}

/// Parse `PhysObjType { Key = value ... }` blocks.
pub fn parse_physobj_types(text: &str) -> Vec<PhysObjType> {
    let mut out = Vec::new();
    let mut cur: Option<PhysObjType> = None;
    for line in text.lines() {
        let line = line.split(';').next().unwrap_or("").trim();
        if line.eq_ignore_ascii_case("PhysObjType") {
            cur = Some(PhysObjType {
                global_id: String::new(),
                name: String::new(),
                size: Vec3::ONE,
                mass: 0.0,
                kind: Kind::Block,
                pickup_mode: 0,
                pickup_rot: Vec3::ZERO,
                pickup_offset: Vec3::ZERO,
                pin_release: 0.0,
                energy: 0.0,
                block_auto_unpin: false,
            });
            continue;
        }
        if line == "}" {
            out.extend(cur.take());
            continue;
        }
        let (Some(c), Some((k, v))) = (cur.as_mut(), line.split_once('=')) else { continue };
        let k = k.trim().to_ascii_lowercase();
        let v = v.trim().trim_matches('"');
        let n = || v.parse::<f32>().unwrap_or(0.0);
        match k.as_str() {
            "globalid" => c.global_id = v.to_string(),
            "specialname" => c.name = v.to_string(),
            "sizex" => c.size.x = n(),
            "sizey" => c.size.y = n(),
            "sizez" => c.size.z = n(),
            "mass" => c.mass = n(),
            "holdtype" => c.kind = Kind::from_hold_type(v),
            "pickupmode" => {
                c.pickup_mode = match v.to_ascii_uppercase().as_str() {
                    "NEVER" => 1,
                    "UNPINNEDONLY" => 2,
                    _ => 0,
                }
            }
            "pickuprotx" => c.pickup_rot.x = n(),
            "pickuproty" => c.pickup_rot.y = n(),
            "pickuprotz" => c.pickup_rot.z = n(),
            "pickupoffsetx" => c.pickup_offset.x = n(),
            "pickupoffsety" => c.pickup_offset.y = n(),
            "pickupoffsetz" => c.pickup_offset.z = n(),
            "pinrelease" => c.pin_release = n(),
            "energy" => c.energy = n(),
            "blockautounpin" => c.block_auto_unpin = n() != 0.0 || v.eq_ignore_ascii_case("true"),
            _ => {}
        }
    }
    out
}

/// What the victim reads of its grabber `G` (= `V+0x524`) each tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grabber<'a> {
    pub heading_units: u16,
    /// G's primary group.
    pub group: &'a str,
    /// G is in state 0 (ordinary / carry) or 1 (pickup).
    pub ordinary_or_pickup: bool,
    /// G is in recoil 0xf (the victim is dropped).
    pub recoiling: bool,
    /// G still holds (`G+0x590`).
    pub holding: bool,
    /// G's hold flags `G+0x630 & 0x18000000` (the throw failed: back to struggling).
    pub hold_flags: bool,
}

/// Picked up 2 (victim): init 0x40ef10, tick B 0x465c90, exit 0x40ef30.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PickedUp {
    pub sub: u8,
    /// `C+0x64` heading.
    pub heading: u16,
    /// Flight timer `C+0x60`.
    pub flight: f32,
    /// Landed `C+0x68` (hit query 3 from here; 0 before) and released `C+0x6c` (link dropped).
    pub landed: bool,
    pub released: bool,
}

/// What a tick asks of the host.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PickedOut {
    pub exit: bool,
    /// Landing damage through the damage handler (kind 1, IMPACT_CREATURETHROWN 0x26).
    pub landing_damage: Option<f32>,
    /// The grabber link was released this tick (`V+0x524` = 0 after 0.25 s of flight).
    pub release: bool,
    /// Heading this tick (`A+0x5fe` = `A+0x600` = `C+0x64`).
    pub heading: u16,
}

/// Grabber pickup groups that keep the victim in sub 0 (blockpickupstart / blockpickup / blockpickupfail).
fn grabbing(group: &str) -> bool {
    ["blockpickupstart", "blockpickup", "blockpickupfail"].iter().any(|g| group.eq_ignore_ascii_case(g))
}

impl PickedUp {
    pub fn init(heading: u16) -> Self {
        Self { heading, ..Self::default() }
    }

    /// Hit query 0x40ef70: no reaction while held / airborne; kinds 1/2 (3) after landing.
    pub fn hit_query(&self) -> crate::damage::Query {
        if self.landed { crate::damage::Query::PhysicsOnly } else { crate::damage::Query::Refuse }
    }

    /// Tick B 0x465c90. `grounded` = not airborne (`A+0xa88 & 1` clear); `speed` = |A+0xa10|;
    /// `cement` = DroneCement (categories 24/25: landing factor clamped to 1 -> 100); `seek` = the global
    /// 0x718684 "SEEK_0_25" = 1 - 2^(-4 dt), written every frame by 0x4ab50e (actor-states.md, COMB-26).
    #[allow(clippy::too_many_arguments)]
    pub fn tick(&mut self, anim: &mut impl crate::melee::Anim, grabber: Option<Grabber>, grounded: bool, speed: f32, cement: bool, seek: f32, dt: f32) -> PickedOut {
        let mut out = PickedOut::default();
        let Some(g) = grabber.filter(|_| !self.released) else {
            if !self.released {
                out.exit = true;
                out.heading = self.heading;
                return out;
            }
            return self.after_release(anim, None, grounded, speed, cement, dt, out);
        };
        if g.recoiling {
            // Dropped when the grabber is hit.
            out.exit = true;
            out.heading = self.heading;
            return out;
        }
        match self.sub {
            0 => {
                anim.request("pickedup_struggle");
                // The native call passes (goal, current, k) the other way round [Observed, COMB-26]: only k of the
                // error survives each frame, so the victim snaps to face the grabber within 3-4 frames.
                self.heading = crate::facing::seek(g.heading_units.wrapping_sub(0x8000), self.heading, seek.clamp(0.0, 1.0)).unwrap_or(self.heading);
                if !grabbing(g.group) {
                    self.sub = 1;
                }
            }
            1 => {
                self.heading = g.heading_units.wrapping_add(0x8000);
                if g.group.eq_ignore_ascii_case("blockthrow") {
                    anim.request("pickedup_thrown");
                    self.sub = 2;
                } else if g.group.eq_ignore_ascii_case("blockdrop") || !g.ordinary_or_pickup {
                    self.sub = 6;
                } else {
                    anim.request("pickedup_struggle");
                }
            }
            2 => {
                anim.request("pickedup_thrown");
                if anim.active("pickedup_thrown") {
                    if g.hold_flags {
                        self.sub = 1;
                        anim.force("pickedup_struggle");
                    } else {
                        self.sub = 3;
                        self.flight = 0.0;
                    }
                }
            }
            _ => return self.after_release(anim, Some(g), grounded, speed, cement, dt, out),
        }
        out.heading = self.heading;
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn after_release(&mut self, anim: &mut impl crate::melee::Anim, g: Option<Grabber>, grounded: bool, speed: f32, cement: bool, dt: f32, mut out: PickedOut) -> PickedOut {
        match self.sub {
            3 => {
                if g.is_some_and(|g| g.hold_flags) {
                    self.sub = 1;
                    anim.force("pickedup_struggle");
                } else {
                    self.flight += dt;
                    if self.flight > 0.25 && !self.released {
                        self.released = true;
                        out.release = true;
                    }
                    if self.flight > 0.5 && grounded {
                        self.landed = true;
                        // 0x4659a0(5.0): 100 x 5 = 500; DroneCement clamps the factor to 1 -> 100.
                        out.landing_damage = Some(if cement { 100.0 } else { 500.0 });
                        anim.request("pickedup_land");
                        self.sub = 4;
                    }
                }
            }
            4 => {
                if !anim.has("pickedup_land") || (anim.active("pickedup_land") && anim.progress() >= 1.0) {
                    self.sub = 5;
                }
            }
            5 => out.exit = true,
            6 => {
                if g.is_some_and(|g| g.holding) {
                    anim.request("pickedup_struggle");
                } else {
                    anim.request("pickedup_getdown");
                    if anim.active("pickedup_getdown") || !anim.has("pickedup_getdown") {
                        self.sub = 7;
                    }
                }
            }
            7 => {
                anim.request("pickedup_getdown");
                if grounded || speed < 0.1 {
                    self.sub = 8;
                }
            }
            _ => {
                anim.request("pickedup_getdownland");
                if !anim.has("pickedup_getdownland") || (anim.active("pickedup_getdownland") && anim.progress() >= 1.0) {
                    out.exit = true;
                }
            }
        }
        out.heading = self.heading;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct A {
        active: &'static str,
        progress: f32,
    }
    impl Anim for A {
        fn request(&mut self, g: &str) {
            for d in [BLOCK, POLE, SMALL] {
                for n in [d.start, d.pickup, d.fail, d.throw, d.drop] {
                    if n == g {
                        self.active = n;
                    }
                }
            }
        }
        fn force(&mut self, g: &str) {
            self.request(g)
        }
        fn has(&self, _: &str) -> bool {
            true
        }
        fn active(&self, g: &str) -> bool {
            self.active == g
        }
        fn progress(&self) -> f32 {
            self.progress
        }
        fn lock_before(&self) -> f32 {
            0.0
        }
    }

    #[test]
    fn picked_up_is_thrown_lands_for_500_and_leaves() {
        let mut a = A { active: "", progress: 0.0 };
        let mut v = PickedUp::init(0);
        let g = |group: &'static str| Grabber { heading_units: 0x4000, group, ordinary_or_pickup: true, recoiling: false, holding: true, hold_flags: false };
        v.tick(&mut a, Some(g("blockpickup")), true, 0.0, false, 0.5, 0.016);
        assert_eq!(v.sub, 0);
        v.tick(&mut a, Some(g("blockidle")), true, 0.0, false, 0.5, 0.016);
        assert_eq!(v.sub, 1);
        let o = v.tick(&mut a, Some(g("blockidle")), true, 0.0, false, 0.5, 0.016);
        assert_eq!(o.heading, 0xc000);
        v.tick(&mut a, Some(g("blockthrow")), true, 0.0, false, 0.5, 0.016);
        assert_eq!(v.sub, 2);
        a.active = "pickedup_thrown";
        v.tick(&mut a, Some(g("blockthrow")), false, 10.0, false, 0.5, 0.016);
        assert_eq!(v.sub, 3);
        let mut released = false;
        let mut damage = None;
        for i in 0..60 {
            let o = v.tick(&mut a, Some(g("blockthrow")), i > 40, 10.0, false, 0.5, 0.016);
            released |= o.release;
            damage = damage.or(o.landing_damage);
        }
        assert!(released && v.released && v.landed);
        assert_eq!(damage, Some(500.0));
        assert_eq!(v.hit_query(), crate::damage::Query::PhysicsOnly);
        // After release the grabber no longer matters: land clip ends -> exit.
        a.active = "pickedup_land";
        a.progress = 1.0;
        v.tick(&mut a, None, true, 0.0, false, 0.5, 0.016);
        assert!(v.tick(&mut a, None, true, 0.0, false, 0.5, 0.016).exit);
        // Dropped when the grabber recoils.
        let mut w = PickedUp::init(0);
        let mut hit = g("blockidle");
        hit.recoiling = true;
        assert!(w.tick(&mut a, Some(hit), true, 0.0, false, 0.5, 0.016).exit);
    }


    #[test]
    fn grab_lift_then_throw() {
        let mut a = A { active: "", progress: 0.0 };
        let mut holding = false;
        let (mut p, _) = Pickup::init(BLOCK, false, false, Request::None, false);
        assert!(!p.tick(&mut a, &mut holding, 0.0, true).grab);
        assert_eq!(a.active, "blockpickupstart");
        a.progress = 1.0;
        assert!(p.tick(&mut a, &mut holding, 0.0, true).grab);
        p.grab_result(&mut a, true);
        a.progress = 0.4;
        assert!(!p.tick(&mut a, &mut holding, 0.0, true).exit);
        assert_eq!(a.active, "blockpickup");
        a.progress = 1.0;
        assert!(p.tick(&mut a, &mut holding, 0.0, true).exit);
        assert!(holding);
        // Attack while carrying -> state 1 again -> throw.
        let (mut p, _) = Pickup::init(BLOCK, true, false, Request::None, false);
        a.progress = 0.1;
        let o = p.tick(&mut a, &mut holding, 0.0, true);
        assert!(o.aim && a.active == "blockthrow" && !p.throw_release);
        a.progress = 0.25;
        p.tick(&mut a, &mut holding, 0.0, true);
        assert!(p.throw_release);
        a.progress = 1.0;
        assert!(p.tick(&mut a, &mut holding, 0.0, true).exit);
        assert!(!holding);
    }

    #[test]
    fn miss_plays_fail_and_knock_recoils() {
        let mut a = A { active: "", progress: 1.0 };
        let mut holding = false;
        let (mut p, _) = Pickup::init(POLE, false, false, Request::None, false);
        p.tick(&mut a, &mut holding, 0.0, true);
        p.tick(&mut a, &mut holding, 0.0, true);
        p.grab_result(&mut a, false);
        assert!(p.tick(&mut a, &mut holding, 0.0, true).exit);
        assert_eq!(a.active, "blockpickupfail");
        let (_, o) = Pickup::init(BLOCK, true, true, Request::Knocked, false);
        assert_eq!(o.recoil_level, Some(2));
    }

    #[test]
    fn parses_physobj_types() {
        let t = parse_physobj_types("PhysObjType
{
    GlobalID = \"A\"
    SizeX = 11.7
    Mass = 300.00
    HoldType = \"POLE\"
    PickupMode = \"NEVER\"
    PickupOffsetY = 3.00
}
");
        assert_eq!(t.len(), 1);
        assert_eq!((t[0].kind, t[0].pickup_mode, t[0].mass, t[0].size.x, t[0].pickup_offset.y), (Kind::Pole, 1, 300.0, 11.7, 3.0));
    }

    #[test]
    fn throw_numbers() {
        let (s, spin) = object_throw(100.0, 750.0, 1.0);
        assert_eq!((s, spin), (75.0, 10.0));
        let (s, _) = object_throw(1000.0, 750.0, 1.5);
        assert!((s - 45.0).abs() < 1e-4, "{s}");
        assert_eq!(creature_throw(750.0, 750.0, 1.0), 40.0);
        assert!(in_reach(Vec3::ZERO, Vec3::Z, 1.0, Vec3::new(0.0, 1.0, 6.0)));
        assert!(!in_reach(Vec3::ZERO, Vec3::Z, 1.0, Vec3::new(0.0, 1.0, 12.0)));
    }
}
