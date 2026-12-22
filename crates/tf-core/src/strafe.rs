//! Robot strafe/aim state (native state 8, ordinary controller vtable 0x680c94), decoded from
//! its init 0x450ee0, update 0x450b10, move 0x451000 and exit 0x450f80 (private weapons.md
//! section 2, corrections in 10.2). Static decode, not oracle-checked.
//!
//! The update selects the weapon slot from the held fire buttons (a 0.15 s grace keeps a single
//! held button's slot), handles HoldBurst charging, and gates shots: the first shot of the state
//! fires on a tap, later ones need the button held or a charge release. The host performs the
//! shot routine (muzzle event, animation group, aim) and reports success with `shot_fired`, which
//! counts the shot, re-arms the 2 s linger and consumes a round. The move pass counts the linger
//! down and asks to leave once it expires with no aim hold. The move (0x451000, re-read 2026-12-21) picks the
//! forward / backward strafe group (9 / 0xb) from the aim vs move angle. The legs face the travel direction
//! (its opposite while backing up), the aim point only while standing or with LockWaist (`facing`); the waist
//! turns the upper body to the aim (waist.rs) [Observed live, suburbs1: 2,168 moving frames]. Strafe-jump
//! sub-states and the AI targeting timer are not ported.
//!
//! Scorponok (category 0xc) runs its own state-8 class (factory 0x42642f -> ctor 0x404970, vtable 0x681030:
//! update 0x4546e0, init 0x454800, exit 0x454880, move 0x454900; weapons.md COMB-6) [Observed static decode]:
//! a 0.5 s linger that shots do not re-arm, a fire path with no tap gate / grace / HoldBurst that consumes a
//! round whatever the shot routine returns, strafe_n / strafe_s by a fixed 90-degree sector (no dwell), turn
//! groups while standing, and a back-dodge only. Its charge-weapon modes 1..5 are unreachable (no store).
use crate::firing::WeaponState;

/// Which controller class runs state 8 (factory 0x42642f picks it from the category A+0x5e4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Kind {
    #[default]
    Ordinary,
    Scorponok,
}

pub fn kind_for(category: u8) -> Kind {
    if category == 0xc {
        Kind::Scorponok
    } else {
        Kind::Ordinary
    }
}

/// Scorponok init 0x454800: linger C+0x58.
pub const SCORPONOK_LINGER: f32 = 0.5;
/// Scorponok exit 0x454880: re-entry timer A+0x480 (A+0x484 = 1.0 is written too; its reader is not traced).
pub const SCORPONOK_REENTRY: f32 = 0.5;
/// Turn-group threshold [0x6b4bb0] = 100 heading units per tick.
pub const TURN_THRESHOLD: i32 = 100;
/// Walking rate cap 0x67c410 (A+0x4e8 = min(2 |stick|, 1.5)).
pub const SCORPONOK_MAX_RATE: f32 = 1.5;
/// The init / exit sound (0x6838b8 through 0x5d4600 at the body point 0x445460).
pub const SWIPE_SOUND: &str = "mov_swipe_sma";

/// No weapon slot selected (controller +0x74 = 5).
pub const NO_SLOT: u8 = 5;
/// Linger after the last selection or shot (+0x58).
pub const LINGER: f32 = 2.0;
/// Grace for a held single button to keep its slot (+0x70).
pub const GRACE: f32 = f32::from_bits(0x3e19_999a); // 0.15
/// Jump-class permissions (base & 0x112) return once the linger drops to this.
pub const PERMISSION_RETURN: f32 = 1.75;
/// Squared movement below which the state idles (0x6838c8).
pub const IDLE_MOVE_SQUARED: f32 = f32::from_bits(0x3e23_d70b); // 0.16
/// Re-entry timer actor+0x480 and controller cooldown +0x48 written at exit.
pub const REENTRY_TIMER: f32 = f32::from_bits(0x3dcc_cccd); // 0.1
pub const EXIT_COOLDOWN: f32 = f32::from_bits(0x3e99_999a); // 0.3

/// Input bits of actor+0x684 the state reads.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Input {
    /// 0x08 fire Weapon1 (slot 0), 0x10 fire Weapon2 (slot 1).
    pub fire1: bool,
    pub fire2: bool,
    /// 0x20: keeps the state alive after the linger (aim hold).
    pub aim: bool,
}

/// Entry test of the dispatcher's first branch (0x44fc10).
pub fn may_enter(permissions: u32, strafe_ability: bool, input: Input, reentry_timer: f32, cooldown: f32) -> bool {
    permissions & 0x08 != 0 && strafe_ability && (input.fire1 || input.fire2) && reentry_timer <= 0.0 && cooldown <= 0.0
}

/// Controller fields (+0x58.. of the state-8 controller) plus the actor's charge fields.
#[derive(Debug, Clone, PartialEq)]
pub struct Strafe {
    /// +0x74 active slot (0, 1, or NO_SLOT); mirrored to actor+0x588.
    pub slot: u8,
    pub linger: f32,
    pub grace: f32,
    /// +0x78 shots this state.
    pub shots: u32,
    /// +0x7c: bit1 = selection lost, bit0 forward sector, bits 3-4 strafe-jump sub-state.
    pub flags: u32,
    /// +0x68 strafe direction dwell timer, +0x64 (0.25 at init; reader not traced).
    pub dwell: f32,
    pub field_64: f32,
    /// actor+0x470 hold time and actor+0x628 bits 9-10 (charging slot 0 / slot 1).
    pub hold: f32,
    pub charging: u8,
    /// Controller class (factory 0x42642f).
    pub kind: Kind,
    /// Scorponok C+0x74: the heading at the end of the previous move pass (turn-group delta).
    pub last_heading: u16,
    /// Scorponok A+0x4e8 locomotion rate this tick (1.0 idle / dodging, min(2 |stick|, 1.5) walking). LAB: recorded
    /// and applied to the strafe speed; the port has no animation-rate consumer yet.
    pub rate: f32,
}

/// Result of the move pass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Move {
    Stay,
    /// Request the ordinary state (0x405090).
    Leave,
}

/// LockWaist ability bit (def+0x1b4): the whole body faces the aim while strafing.
pub const LOCK_WAIST: u32 = 0x1000_0000;
/// Heading seek exponent while the aim flag A+0x62c & 0x800 is set (0x44a377; category 12 uses 20, 0x44a36f).
pub const AIM_SEEK: f32 = 4.0;
pub const AIM_SEEK_CATEGORY_12: f32 = 20.0;

/// Heading target A+0x600 of the ordinary strafe move 0x451000 for this tick's locomotion group.
pub fn facing(group: &str, lock_waist: bool, move_heading: u16, aim_heading: u16) -> u16 {
    match group {
        "strafe_n" if !lock_waist => move_heading,
        "strafe_s" if !lock_waist => move_heading.wrapping_add(0x8000),
        _ => aim_heading,
    }
}

impl Strafe {
    /// Init 0x450ee0. Weapon1 wins over Weapon2 here (checked last).
    pub fn enter(input: Input) -> Self {
        let mut slot = NO_SLOT;
        if input.fire2 {
            slot = 1;
        }
        if input.fire1 {
            slot = 0;
        }
        // Fields the init does not write start from the in-place constructor [INFERRED zero].
        Self {
            slot,
            linger: LINGER,
            grace: 0.0,
            shots: 0,
            flags: 0,
            dwell: 0.0,
            field_64: 0.25,
            hold: 0.0,
            charging: 0,
            kind: Kind::Ordinary,
            last_heading: 0,
            rate: 1.0,
        }
    }

    /// Scorponok init 0x454800: linger 0.5, C+0x64 = 0.25, C+0x5c = C+0x6c = 0, mode C+0x34 = 0, C+0x74 = heading.
    /// The slot field is not written by this class (A+0x588 keeps its value): `slot` stays NO_SLOT.
    pub fn enter_scorponok(heading: u16) -> Self {
        Self { kind: Kind::Scorponok, slot: NO_SLOT, linger: SCORPONOK_LINGER, last_heading: heading, ..Self::enter(Input::default()) }
    }

    /// Scorponok update 0x4546e0 (after the Block -> state 0xc test and the targeting call): Weapon1 held picks
    /// slot 0 when it has a round and its cooldown is over, else nothing; only without Weapon1 does Weapon2 pick
    /// slot 1 on the same test. The caller runs the shot routine 0x44f490(A, slot, 0, 1, 1.0) and then consumes
    /// one round whatever it returned (`consume_after_attempt`). No shot count, grace or charge; the linger is
    /// not re-armed.
    pub fn update_scorponok(&self, input: Input, weapons: &[WeaponState]) -> Option<usize> {
        let slot = if input.fire1 {
            0
        } else if input.fire2 {
            1
        } else {
            return None;
        };
        weapons.get(slot).filter(|w| w.can_fire(1)).map(|_| slot)
    }

    /// The 0x415350 call after the Scorponok shot routine, made whether or not the shot spawned.
    pub fn consume_after_attempt(weapon: &mut WeaponState, infinite_ammo: bool) {
        weapon.consume(1, infinite_ammo);
    }

    /// Update 0x450b10 after the common pre-check and dispatcher. Returns the slot to shoot
    /// and the charge multiplier when the gate opens and that weapon can fire.
    pub fn update(&mut self, input: Input, weapons: &mut [WeaponState], dt: f32) -> Option<(usize, f32)> {
        // Slot selection: the grace window keeps a single held button's slot.
        let mut keep = false;
        if self.grace > 0.0 {
            self.grace -= dt;
            if self.shots == 0 || (input.fire1 && input.fire2) {
                self.flags |= 2;
            } else {
                let only = match self.slot {
                    1 => input.fire2 && !input.fire1,
                    0 => input.fire1 && !input.fire2,
                    _ => false,
                };
                if only && self.flags & 2 == 0 {
                    self.grace = GRACE;
                    self.linger = LINGER;
                    keep = true;
                }
            }
        }
        if !keep {
            // Weapon2 is checked first here, so it wins when both buttons are held.
            if input.fire2 {
                self.select(1, weapons);
            } else if input.fire1 {
                self.select(0, weapons);
            } else {
                self.slot = NO_SLOT;
            }
        }
        // HoldBurst charging (every shipped HoldBurst is 0: release every tick).
        let mut m_slot = None;
        let mut release = false;
        if self.charging != 0 && !input.fire2 {
            self.slot = if self.charging == 1 { 0 } else { 1 };
            release = true;
        }
        let hold_burst = |slot: usize, weapons: &[WeaponState]| weapons.get(slot).map_or(0.0, |w| w.hold_burst);
        if input.fire1 || input.fire2 {
            let slot = if input.fire1 { 0 } else { 1 };
            self.charging = if slot == 0 { 1 } else { 2 };
            if hold_burst(slot, weapons) > self.hold {
                self.slot = NO_SLOT;
                self.hold += dt;
            } else {
                release = true;
            }
        }
        if release {
            let burst = hold_burst(if self.slot == 0 { 0 } else { 1 }, weapons);
            let ratio = if burst == 0.0 || self.hold == 0.0 { 0.0 } else { self.hold / burst };
            let m = ratio * 5.0 + 1.0;
            m_slot = Some(if m < 1.0 { 1.0 } else if m > 6.0 { 6.0 } else { m });
            self.hold = 0.0;
            self.charging = 0;
        }
        let m = m_slot.unwrap_or(1.0);
        // Fire gate for the selected slot.
        let (slot, held) = match self.slot {
            0 => (0usize, input.fire1),
            1 => (1usize, input.fire2),
            _ => return None,
        };
        if self.shots != 0 && !held && !release {
            return None;
        }
        weapons.get(slot).filter(|w| w.can_fire(1)).map(|_| (slot, m))
    }

    fn select(&mut self, slot: u8, weapons: &mut [WeaponState]) {
        self.slot = slot;
        self.linger = LINGER;
        self.grace = GRACE;
        self.flags &= !2;
        if let Some(w) = weapons.get_mut(slot as usize) {
            w.rate = 1.0;
        }
    }

    /// After a successful shot routine: count, re-arm the linger, consume one round.
    pub fn shot_fired(&mut self, weapon: &mut WeaponState, infinite_ammo: bool) {
        self.shots += 1;
        self.linger = LINGER;
        weapon.consume(1, infinite_ammo);
    }

    /// Move pass 0x451000 (timers and the leave test). The strafe locomotion group choice is
    /// `locomotion_group`.
    pub fn move_pass(&mut self, input: Input, dt: f32) -> Move {
        if self.kind == Kind::Scorponok {
            // Mode 0 of 0x454900: linger, then leave when not dodging, the linger is over and neither fire
            // button is held (input & 0x18; the aim hold 0x20 does not keep this class alive).
            if self.linger > 0.0 {
                self.linger -= dt;
            }
            if self.flags & 0x18 == 0 && self.linger <= 0.0 && !input.fire1 && !input.fire2 {
                return Move::Leave;
            }
            if self.dwell > 0.0 {
                self.dwell -= dt;
            }
            return Move::Stay;
        }
        if self.linger > 0.0 {
            self.linger -= dt;
        }
        if self.flags & 0x18 == 0 && self.linger <= 0.0 && !input.aim {
            return Move::Leave;
        }
        if self.dwell > 0.0 {
            self.dwell -= dt;
        }
        Move::Stay
    }

    /// Strafe dodge entry (tick B 0x451000): with StrafeDodge and the dodge bit, the dodge
    /// sub-state (flags bits 3..4) takes the current strafe sector: forward (strafe_n) -> 0x8
    /// (strafe_dodge_n), backward or idle -> 0x10 (strafe_dodge_s).
    pub fn dodge_enter(&mut self, dodge_pressed: bool, strafe_dodge: bool) -> bool {
        if self.kind == Kind::Scorponok {
            // Scorponok enters its dodge only from the standing branch: `scorponok_group`.
            return false;
        }
        if strafe_dodge && dodge_pressed && self.flags & 0x18 == 0 {
            self.flags |= if self.flags & 1 != 0 { 0x8 } else { 0x10 };
            return true;
        }
        false
    }

    pub fn dodge_group(&self) -> Option<&'static str> {
        match self.flags & 0x18 {
            0x8 => Some("strafe_dodge_n"),
            0x10 => Some("strafe_dodge_s"),
            _ => None,
        }
    }

    /// While dodging: a further dodge press arms the chain (0x20); with both roll times the clip
    /// rewinds from EndRollTime to StartRollTime (returned new progress); otherwise the dodge
    /// sub-state clears at progress >= T. The leave test stays suppressed while it is set.
    pub fn dodge_tick(&mut self, dodge_pressed: bool, group_active: bool, progress: f32, t: f32, roll_times: Option<(f32, f32)>) -> Option<f32> {
        if self.flags & 0x18 == 0 || !group_active {
            return None;
        }
        if dodge_pressed {
            self.flags |= 0x20;
        }
        if let Some((start, end)) = roll_times {
            if self.flags & 0x20 != 0 && progress >= end {
                self.flags &= !0x20;
                return Some(progress - end + start);
            }
        }
        if progress >= t {
            self.flags &= !0x38;
        }
        None
    }

    /// Scorponok move 0x454900 mode 0 locomotion (after `move_pass`, when no dodge is running): `move_squared` =
    /// |movement * A+0x660|^2, `magnitude` = A+0x660, `delta` = wrap16(aimYaw - movement yaw), `heading` = A+0x5fe.
    /// Walking (>= 0.16): strafe_n inside +-0x4000 of the aim, else strafe_s, with no dwell; rate = min(2 |stick|,
    /// 1.5) scales StrafeForward/BackwardSpeed. Standing: StrafeDodge + the dodge bit enters the back-dodge
    /// (strafe_dodge_s from next tick); the group is strafe_turn_left / right when the heading moved more than 100
    /// units since the last pass, else strafe_idle. Returns the group and the speed rate (0 when standing).
    pub fn scorponok_group(&mut self, move_squared: f32, magnitude: f32, delta: i32, heading: u16, dodge_pressed: bool, strafe_dodge: bool) -> (&'static str, f32) {
        self.rate = 1.0;
        let out = if move_squared >= IDLE_MOVE_SQUARED {
            self.rate = (magnitude + magnitude).min(SCORPONOK_MAX_RATE);
            (if delta.unsigned_abs() <= 0x4000 { "strafe_n" } else { "strafe_s" }, self.rate)
        } else {
            if strafe_dodge && dodge_pressed {
                // (C+0x70 & ~4) | 8: dodge field (C+0x70 >> 2) & 3 = 2 -> strafe_dodge_s (port flag 0x10).
                self.flags |= 0x10;
            }
            let turn = crate::melee::wrap16(i32::from(heading as i16) - i32::from(self.last_heading));
            let group = if turn < -TURN_THRESHOLD {
                "strafe_turn_left"
            } else if turn > TURN_THRESHOLD {
                "strafe_turn_right"
            } else {
                "strafe_idle"
            };
            (group, 0.0)
        };
        self.last_heading = heading;
        out
    }

    /// Scorponok dodge pass: strafe_dodge_s clears once it is the current clip and its progress reaches 1.0
    /// (0x402880 vs 0x6808a0); the heading target is not written while dodging; C+0x74 still follows the heading.
    pub fn scorponok_dodge_tick(&mut self, group_active: bool, progress: f32, heading: u16) {
        if group_active && progress >= 1.0 {
            self.flags &= !0x38;
        }
        self.last_heading = heading;
    }

    /// Whether the jump-class permissions are back (linger <= 1.75 s).
    pub fn jump_permissions_restored(&self) -> bool {
        self.linger <= PERMISSION_RETURN
    }

    /// Strafe locomotion group: strafe_idle below the movement threshold, else strafe_n inside
    /// the forward sector (0x2000 units entering, 0x6000 staying, 0.25 s dwell) and strafe_s
    /// outside it. `delta` is the movement direction relative to the aim in 16-bit units
    /// [sign convention INFERRED: 0 = moving toward the aim].
    pub fn locomotion_group(&mut self, move_squared: f32, delta: i32) -> &'static str {
        if move_squared < IDLE_MOVE_SQUARED {
            return "strafe_idle";
        }
        let forward = self.flags & 1 != 0;
        let sector = if forward { 0x6000 } else { 0x2000 };
        let inside = delta.unsigned_abs() <= sector;
        let go_forward = match (inside, forward) {
            (true, true) => true,
            (true, false) => {
                if self.dwell > 0.0 {
                    false
                } else {
                    self.dwell = 0.25;
                    true
                }
            }
            (false, true) => {
                if self.dwell > 0.0 {
                    true
                } else {
                    self.dwell = 0.25;
                    false
                }
            }
            (false, false) => false,
        };
        if go_forward {
            self.flags |= 1;
            "strafe_n"
        } else {
            self.flags &= !1;
            "strafe_s"
        }
    }
}

/// The shot routine's group test with its category override: 0x44f490 forces categories 0xc (Scorponok) and
/// 0x10 to group 0x56 (chargeweaponfire, in the table), so they pass whatever is playing.
pub fn shoot_group_for(category: u8, group: &str) -> bool {
    matches!(category, 0xc | 0x10) || shoot_group(group)
}

/// Animation groups in which the shot routine 0x44f490 may fire (byte table 0x44fb78).
pub fn shoot_group(group: &str) -> bool {
    matches!(
        group.to_ascii_lowercase().as_str(),
        "strafe_idle" | "strafe_n" | "strafe_s" | "chargeweaponfire" | "special_flame" | "strafejump_enter"
            | "strafejump_fall" | "strafejump_land" | "weapons_fire"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legs_face_the_travel_direction_and_the_aim_when_standing() {
        let (travel, aim) = (0x3000, 0x1000);
        assert_eq!(facing("strafe_n", false, travel, aim), travel);
        assert_eq!(facing("strafe_s", false, travel, aim), 0xb000);
        assert_eq!(facing("strafe_idle", false, travel, aim), aim);
        assert_eq!(facing("strafe_n", true, travel, aim), aim);
        assert_eq!(facing("strafe_s", true, travel, aim), aim);
    }
    use crate::firing::{WeaponDef, WeaponState};

    fn gun() -> WeaponState {
        let mut def = WeaponDef::default_record("lab");
        def.clip = 20;
        def.ammo = 20;
        def.post_fire_delay = 0.2;
        WeaponState::new(&def)
    }

    #[test]
    fn tap_fires_once_then_hold_is_required_and_linger_leaves() {
        let mut weapons = [gun(), gun()];
        let tap = Input { fire1: true, ..Default::default() };
        let mut s = Strafe::enter(tap);
        assert_eq!(s.slot, 0);
        let shot = s.update(tap, &mut weapons, 1.0 / 60.0);
        assert_eq!(shot, Some((0, 1.0)));
        s.shot_fired(&mut weapons[0], false);
        assert_eq!(weapons[0].ammo, 19);
        // Released: no further shot; the linger runs out after 2 s.
        let none = Input::default();
        let mut left = false;
        for _ in 0..130 {
            assert_eq!(s.update(none, &mut weapons, 1.0 / 60.0), None);
            if s.move_pass(none, 1.0 / 60.0) == Move::Leave {
                left = true;
                break;
            }
        }
        assert!(left);
    }

    #[test]
    fn weapon2_wins_in_update_and_weapon1_at_entry() {
        let mut weapons = [gun(), gun()];
        let both = Input { fire1: true, fire2: true, aim: false };
        let mut s = Strafe::enter(both);
        assert_eq!(s.slot, 0);
        let shot = s.update(both, &mut weapons, 1.0 / 60.0);
        assert_eq!(shot.map(|s| s.0), Some(1));
        assert!(shoot_group("Strafe_N") && !shoot_group("strafe_e"));
        assert!(shoot_group_for(0xc, "walk") && shoot_group_for(0x10, "idle") && !shoot_group_for(3, "walk"));
    }

    #[test]
    fn scorponok_fires_every_ready_tick_and_leaves_after_half_a_second() {
        let mut weapons = [gun(), gun()];
        let s = Strafe::enter_scorponok(0);
        assert_eq!((s.kind, s.slot, s.linger), (Kind::Scorponok, NO_SLOT, 0.5));
        let mut s = s;
        let fire1 = Input { fire1: true, ..Default::default() };
        // Weapon1 held blocks slot 1 even when slot 0 cannot fire.
        weapons[0].cooldown = 1.0;
        assert_eq!(s.update_scorponok(Input { fire1: true, fire2: true, aim: false }, &weapons), None);
        weapons[0].cooldown = 0.0;
        assert_eq!(s.update_scorponok(fire1, &weapons), Some(0));
        Strafe::consume_after_attempt(&mut weapons[0], false);
        assert_eq!(weapons[0].ammo, 19);
        assert_eq!(s.update_scorponok(Input { fire2: true, ..Default::default() }, &weapons), Some(1));
        // Held fire keeps the state; the aim hold does not; 0.5 s linger without re-arm.
        let aim = Input { aim: true, ..Default::default() };
        let mut ticks = 0;
        while s.move_pass(aim, 1.0 / 60.0) == Move::Stay {
            ticks += 1;
            assert!(ticks < 40);
        }
        assert!((29..=31).contains(&ticks), "{ticks}");
    }

    #[test]
    fn scorponok_locomotion_sector_turns_and_back_dodge() {
        let mut s = Strafe::enter_scorponok(1000);
        assert_eq!(s.scorponok_group(1.0, 1.0, 0x4000, 1000, false, true), ("strafe_n", 1.5));
        assert_eq!(s.scorponok_group(1.0, 0.5, 0x4001, 1000, false, true).0, "strafe_s");
        assert_eq!(s.scorponok_group(0.25, 0.5, -0x4001, 1000, false, true), ("strafe_s", 1.0));
        assert_eq!(s.scorponok_group(0.0, 0.0, 0, 1101, false, true).0, "strafe_turn_right");
        assert_eq!(s.scorponok_group(0.0, 0.0, 0, 1000, false, true).0, "strafe_turn_left");
        assert_eq!(s.scorponok_group(0.0, 0.0, 0, 1100, false, true).0, "strafe_idle");
        // The dodge enters only while standing and only with StrafeDodge.
        assert!(!s.dodge_enter(true, true));
        s.scorponok_group(1.0, 1.0, 0, 1100, true, true);
        assert_eq!(s.dodge_group(), None);
        s.scorponok_group(0.0, 0.0, 0, 1100, true, false);
        assert_eq!(s.dodge_group(), None);
        s.scorponok_group(0.0, 0.0, 0, 1100, true, true);
        assert_eq!(s.dodge_group(), Some("strafe_dodge_s"));
        assert_eq!(s.move_pass(Input::default(), 10.0), Move::Stay);
        s.scorponok_dodge_tick(true, 0.99, 1100);
        assert_eq!(s.dodge_group(), Some("strafe_dodge_s"));
        s.scorponok_dodge_tick(true, 1.0, 1100);
        assert_eq!(s.dodge_group(), None);
        assert_eq!(s.move_pass(Input::default(), 1.0 / 60.0), Move::Leave);
    }
}
