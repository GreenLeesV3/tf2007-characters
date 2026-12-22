//! Transform tolerances: the AI's car / robot form choice (research/notes/ai-vehicles.md 1.3 and "Tols decoded",
//! run log 377) [Observed: 0x465360, 0x44b670, 0x44b4a0, 0x44b5c0, helpers 0x44b420 / 0x44b520 / 0x402360].
//!
//! The block `T = A+0x794` is copied at spawn from the spawning module record +0xa4 (0x4c55dd). The module
//! constructor 0x4d4590 writes D0 = 65, dD = 35, S0 = 40, dS = 0 (the same band as the `#TransformMixed` preset
//! 0x402340); the module keywords set the flag byte `b = T+0x24`: `#TransformForceRobot` b |= 0x80, b &= !0x20;
//! `#TransformForceCar` b |= 0xa0; `#TransformBothWays=` b |= 5, b &= !0x10 (meter mode; the value goes to the
//! module's +0x6c8); `#Escape` the Mixed preset (and the FollowSplineEsc script). The scripts read the four
//! conditions as 1.0 / 0.0 (Rules.scp: RuleVehicle = TolsRemainAsCar, RuleCombat = TolsRemainAsRobot).

/// The tolerance block `T` (offsets of `A+0x794`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tols {
    /// T+0 distance D0, T+4 hysteresis dD, T+8 player speed S0, T+0xc dS.
    pub d0: f32,
    pub dd: f32,
    pub s0: f32,
    pub ds: f32,
    /// T+0x10 / T+0x1c: the transform meter (0x402360).
    pub meter_num: f32,
    pub meter_den: f32,
    /// T+0x20 = A+0x7b4: robot hold, written only by Transform "RobotTime=" (0x46f499), never decremented.
    pub robot_time: f32,
    /// Flag bytes T+0x24 / T+0x25.
    pub b: u8,
    pub c: u8,
}

impl Default for Tols {
    /// The module constructor 0x4d4590 [Observed]; meter and flags are not written there [zero INFERRED].
    fn default() -> Self {
        Tols { d0: 65.0, dd: 35.0, s0: 40.0, ds: 0.0, meter_num: 0.0, meter_den: 0.0, robot_time: 0.0, b: 0, c: 0 }
    }
}

/// What the predicates read besides `T`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TolsInput {
    /// `A+0x628 & 0x40000`: the actor is in vehicle form.
    pub vehicle: bool,
    /// Age `A+0x430` (seconds since spawn).
    pub age: f32,
    /// `A+0x7f0 & 0x20000` (FollowingSpline).
    pub following_spline: bool,
    /// 0x4059d0: the boss / armoured robot-form gate.
    pub boss_gate: bool,
    /// The player `[0x770614]`: squared distance between the two model positions (0x445460, 0x4abde0) and the
    /// player's speed 0x4379c0; None without a player (both band helpers return false).
    pub player: Option<(f32, f32)>,
}

impl Tols {
    /// 0x402360: T+0x10 / T+0x1c, 0 when either is 0.
    pub fn meter(&self) -> f32 {
        if self.meter_num == 0.0 || self.meter_den == 0.0 { 0.0 } else { self.meter_num / self.meter_den }
    }

    /// 0x44b420: |A - P|^2 >= (D0 + dD)^2 or speed(P) >= S0 + dS.
    pub fn far_or_fast(&self, i: &TolsInput) -> bool {
        let Some((d2, speed)) = i.player else { return false };
        let r = self.d0 + self.dd;
        d2 >= r * r || speed >= self.s0 + self.ds
    }

    /// 0x44b520: |A - P|^2 < (D0 - dD)^2 and speed(P) < S0 - dS.
    pub fn near_and_slow(&self, i: &TolsInput) -> bool {
        let Some((d2, speed)) = i.player else { return false };
        let r = self.d0 - self.dd;
        d2 < r * r && speed < self.s0 - self.ds
    }

    /// TolsRemainAsCar 0x468ea0 -> 0x465360.
    pub fn remain_as_car(&self, i: &TolsInput) -> bool {
        if self.c & 4 != 0 {
            return false;
        }
        if self.b & 0xc0 != 0 {
            return (self.b >> 5) & 1 != 0;
        }
        if self.b & 0x10 != 0 {
            return true;
        }
        if self.b & 1 != 0 {
            return self.meter() < 1.0;
        }
        if self.c & 1 != 0 {
            return false;
        }
        if !i.vehicle && i.age < 4.0 {
            return false;
        }
        if i.boss_gate || self.robot_time > 0.0 {
            return false;
        }
        !self.near_and_slow(i)
    }

    /// TolsRemainAsRobot 0x456880 -> 0x44b670.
    pub fn remain_as_robot(&self, i: &TolsInput) -> bool {
        if self.c & 2 != 0 {
            return false;
        }
        if self.b & 0x80 != 0 {
            return (self.b >> 5) & 1 == 0;
        }
        if self.b & 0x10 != 0 && i.following_spline {
            return false;
        }
        if self.b & 1 != 0 {
            return i.vehicle || self.meter() > 0.0;
        }
        if self.c & 1 != 0 {
            return true;
        }
        if i.vehicle && i.age < 4.0 {
            return false;
        }
        if i.boss_gate || self.robot_time > 0.0 {
            return true;
        }
        !self.far_or_fast(i)
    }

    /// TolsTransToCar 0x456800 -> 0x44b4a0 (the 0x4059d0 call at its end does not change the result).
    pub fn trans_to_car(&self, i: &TolsInput) -> bool {
        if self.c & 4 != 0 {
            return false;
        }
        if self.b & 0x10 != 0 {
            return true;
        }
        if !i.vehicle && i.age < 4.0 {
            return false;
        }
        if self.b & 1 != 0 && !i.vehicle {
            return self.meter() <= 0.0;
        }
        if self.c & 1 != 0 {
            return false;
        }
        self.far_or_fast(i)
    }

    /// TolsTransToRobot 0x456840 -> 0x44b5c0.
    pub fn trans_to_robot(&self, i: &TolsInput) -> bool {
        if self.c & 2 != 0 {
            return false;
        }
        if self.b & 0x10 != 0 && i.following_spline {
            return false;
        }
        if self.b & 1 != 0 && i.vehicle {
            return self.meter() >= 1.0;
        }
        if self.c & 1 != 0 || self.near_and_slow(i) {
            return true;
        }
        if i.vehicle && i.age < 4.0 {
            return false;
        }
        i.boss_gate || self.robot_time > 0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(vehicle: bool, dist: f32, speed: f32) -> TolsInput {
        TolsInput { vehicle, age: 10.0, following_spline: false, boss_gate: false, player: Some((dist * dist, speed)) }
    }

    #[test]
    fn default_band_has_hysteresis() {
        let t = Tols::default();
        // Far (>= 100 m): car, not robot. Near and slow (< 30 m, < 40 m/s): robot, not car.
        assert!(t.remain_as_car(&input(true, 120.0, 0.0)) && !t.remain_as_robot(&input(true, 120.0, 0.0)));
        assert!(!t.remain_as_car(&input(false, 20.0, 0.0)) && t.remain_as_robot(&input(false, 20.0, 0.0)));
        // Inside the band both hold: the current script stays.
        assert!(t.remain_as_car(&input(true, 50.0, 0.0)) && t.remain_as_robot(&input(false, 50.0, 0.0)));
        // A fast player (>= 40 m/s) counts as far.
        assert!(!t.remain_as_robot(&input(false, 20.0, 45.0)));
        assert!(t.trans_to_car(&input(false, 120.0, 0.0)) && t.trans_to_robot(&input(true, 20.0, 0.0)));
    }

    #[test]
    fn robot_time_and_young_gates() {
        let t = Tols { robot_time: 5.0, ..Tols::default() };
        assert!(t.remain_as_robot(&input(false, 500.0, 0.0)) && !t.remain_as_car(&input(true, 500.0, 0.0)));
        let young = TolsInput { age: 1.0, ..input(false, 500.0, 0.0) };
        assert!(!Tols::default().remain_as_car(&young) && !Tols::default().trans_to_car(&young));
        let none = TolsInput { player: None, ..input(true, 0.0, 0.0) };
        // No player: neither band helper fires, so both remain predicates hold (the current script stays).
        assert!(Tols::default().remain_as_car(&none) && Tols::default().remain_as_robot(&none));
    }

    #[test]
    fn module_keywords() {
        let robot = Tols { b: 0x80, ..Tols::default() };
        let car = Tols { b: 0xa0, ..Tols::default() };
        assert!(robot.remain_as_robot(&input(true, 500.0, 0.0)) && !robot.remain_as_car(&input(true, 500.0, 0.0)));
        assert!(car.remain_as_car(&input(false, 1.0, 0.0)) && !car.remain_as_robot(&input(false, 1.0, 0.0)));
        let meter = Tols { b: 5, meter_num: 1.0, meter_den: 1.0, ..Tols::default() };
        assert!(!meter.remain_as_car(&input(true, 0.0, 0.0)) && meter.trans_to_robot(&input(true, 500.0, 0.0)));
    }
}
