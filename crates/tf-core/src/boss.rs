//! Boss hit filters, zero-damage hooks and per-tick phase machines (research boss-filters.md): the shared
//! damage window, BumbleBee's sonic-recover window, Megatron's stage machine, Ironhide's static / charge /
//! combat cycle, Barricade / TowTruck / ArmouredCar windows, TripleCTurret's script phase and DroneCement's
//! thrown-only kill. Categories are `A+0x5e4` (crate::ai::category). Player actors pass untouched except
//! where noted.

/// Window struct S (`A+0x7c0`, Megatron `A+0x7d4`): open, the "thrown MIN does not open" and "melee opens"
/// bits, the last-hit time S+4 and the health saved at opening S+8. Bit 4 gates impacts 21..29 (melee normal /
/// combo / weapon: jump table 0x43a76c / 0x43a77c); ranged impacts 7..20 never open (EMU boss filter oracle).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Window {
    pub open: bool,
    pub no_thrown_min: bool,
    pub melee_opens: bool,
    pub last_hit: f32,
    pub saved: f32,
}

/// Per-actor boss state (only the fields a category uses).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Boss {
    /// `A+0x7c0` as a phase (7, 8, 16).
    pub phase: i32,
    pub win: Window,
    /// 3/4: `A+0x7cc` {1 in range, 2 recovering, 4 samples}; 28/29: the charge flag word (1 delay, 2 restart).
    pub aux: u32,
    /// 7: `A+0x7c4` (bit 4 = melee normal / combo also opens).
    pub ih_flags: u32,
    /// 7: health saved when combat starts (`A+0x7d4`).
    pub saved: f32,
    /// 7: `A+0x7dc` {1 to charge, 2 to combat, 4 back to static}; 8: `A+0x7e8` {1, 2, 4, 8, 0x10 sequence, 0x20 hit}.
    pub req: u32,
    /// Shield opacity pulses requested by the filters (0x44ecc4 / 0x44ed60 / 0x44eddd): the host flashes.
    pub flashes: u32,
    pub initialised: bool,
}

/// Facts the filters read from the host.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Facts {
    pub player: bool,
    pub now: f32,
    /// Current health H (0x437c60).
    pub health: f32,
    /// This hit's raw damage (body record +0x38: susceptibility x DAMAGE).
    pub raw: f32,
    /// SpecialCharge delay flag (`A+0x7d0 & 1` for 7 / 8, `A+0x7cc & 1` for 28 / 29).
    pub charge_delay: bool,
    /// Charging this tick (status `A+0x634 & 0x100`).
    pub charging: bool,
    /// The definition's SIZE is large (`def+0x2c` == 2).
    pub size_large: bool,
    /// The level object exists with level id 5 (Barricade's 600-HP window).
    pub level_id_5: bool,
}

/// What a filter did to the hit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    pub damage: f32,
    /// New pending level (None = unchanged).
    pub level: Option<u8>,
    /// Clear the impact (`A+0x5d8` = 0).
    pub clear_impact: bool,
    /// 0x4026c0(t): invulnerability for t seconds.
    pub invulnerable: Option<f32>,
    /// Cap the pending level afterwards (Megatron: no flyback).
    pub max_level: Option<u8>,
}

impl Hit {
    fn pass(damage: f32) -> Self {
        Self { damage, level: None, clear_impact: false, invulnerable: None, max_level: None }
    }
    fn none(level: Option<u8>, clear: bool) -> Self {
        Self { damage: 0.0, level, clear_impact: clear, invulnerable: None, max_level: None }
    }
    fn opening(level: u8) -> Self {
        Self { damage: 0.0, level: Some(level), clear_impact: false, invulnerable: Some(0.5), max_level: None }
    }
}

/// Window size K x 100 (0x40e490): 9 Ironhide, 6 Barricade on level id 5, else 3.
pub fn window_k(category: u8, level_id_5: bool) -> f32 {
    match category {
        7 => 9.0,
        11 if level_id_5 => 6.0,
        _ => 3.0,
    }
}

/// Whether a category has a boss filter (the port routes these through `filter`).
pub fn handles(category: u8) -> bool {
    matches!(category, 3 | 4 | 7 | 8 | 11 | 16 | 24 | 25 | 28..=31)
}

/// AI spawn susceptibility (0x43ae00, table 0x43ae78): every nibble 1.0, the blocking set (PROJECTILE,
/// MISSILE, ARMOURPEN 0) and the per-category extras; DroneCement keeps only THROWN and MELEEWEAPON (plus
/// RUNOVER, SPECIAL); TripleCTurret also loses COLLISION and EXPLOSION. None = not a boss category.
pub fn spawn_susceptibility(category: u8) -> Option<[u8; 6]> {
    // byte 0: COLLISION hi, THROWN lo; 1: MELEENORMAL hi, EXPLOSION lo; 2: MELEESLAM hi, MELEECOMBO lo;
    // 3: PROJECTILE hi, MELEEWEAPON lo; 4: ARMOURPEN hi, MISSILE lo; 5: RUNOVER hi, SPECIAL lo.
    let blocking = [0x55, 0x55, 0x55, 0x05, 0x00, 0x55];
    let mut b = blocking;
    match category {
        3 | 4 => b[1] &= 0xf0,
        7 => {
            b[2] &= 0x0f;
            b[1] &= 0xf0;
        }
        8 | 11 => b[1] &= 0xf0,
        16 => {
            b[2] &= 0x0f;
            b[0] &= 0x0f;
            b[1] &= 0xf0;
        }
        24 | 25 => b = [0x05, 0x00, 0x00, 0x05, 0x00, 0x55],
        28 | 29 | 30 | 31 => {}
        // DroneMig init 0x40e2a0 (ai-dronemig.md 2.1): the blocking set and MELEESLAM 0.1 (nibble 1).
        22 | 23 => b[2] = 0x15,
        _ => return None,
    }
    Some(b)
}

impl Boss {
    /// Spawn state (AI only): Megatron window bits 2 | 4, ArmouredCar bit 4, Ironhide `A+0x7c4 |= 4`,
    /// TripleCTurret phase 1.
    pub fn init(&mut self, category: u8) {
        *self = Boss::default();
        self.initialised = true;
        match category {
            8 => {
                self.win.no_thrown_min = true;
                self.win.melee_opens = true;
            }
            28 | 29 => self.win.melee_opens = true,
            7 => self.ih_flags |= 4,
            16 => self.phase = 1,
            _ => {}
        }
    }

    /// The shared window filter 0x43a620.
    fn window(&mut self, impact: u8, dmg: f32, f: &Facts, k: f32) -> Hit {
        self.win.last_hit = f.now;
        if f.player {
            return Hit::pass(dmg);
        }
        if !self.win.open {
            let opens = match impact {
                4 => !self.win.no_thrown_min,
                5 | 6 => true,
                21..=29 => self.win.melee_opens,
                _ => false,
            };
            if opens {
                self.win.open = true;
                self.win.saved = f.health;
                let level = if f.size_large { 1 } else { 2 };
                return Hit::opening(level);
            }
            return Hit::none(Some(0), false);
        }
        let limit = self.win.saved - k * 100.0;
        let mut d = f.raw;
        if f.health - d < limit {
            d = f.health - limit;
        }
        Hit::pass(d)
    }

    /// Category filter for a damaging hit (handler step 5); the shared tail (MELEESLAM -> 0 etc.) runs
    /// after it in the caller.
    pub fn filter(&mut self, category: u8, impact: u8, dmg: f32, f: &Facts) -> Hit {
        match category {
            3 | 4 => {
                if f.player {
                    return Hit::pass(dmg);
                }
                self.win.last_hit = f.now;
                if !self.win.open {
                    if self.aux & 2 == 0 {
                        return Hit::none(Some(0), false);
                    }
                    if (21..=26).contains(&impact) {
                        self.win.open = true;
                        self.win.saved = f.health;
                        return Hit::opening(2);
                    }
                    return Hit::none(None, false);
                }
                let limit = self.win.saved - 300.0;
                let d = if f.health - dmg < limit { f.health - limit } else { dmg };
                Hit::pass(d)
            }
            8 => {
                if f.player {
                    // The Optimus thrown rule: impact 4..6 with level >= 3 -> 2.
                    let mut h = Hit::pass(dmg);
                    if (4..=6).contains(&impact) {
                        h.max_level = Some(2);
                    }
                    return h;
                }
                let mut h = match self.phase {
                    0 => {
                        if f.charge_delay && (impact == 5 || impact == 6) {
                            self.req |= 0x20;
                            Hit::none(Some(1), false)
                        } else {
                            Hit::none(Some(0), true)
                        }
                    }
                    1 => {
                        let h = self.window(impact, dmg, f, 3.0);
                        if self.win.open {
                            self.req |= 0x20;
                        }
                        h
                    }
                    2 => {
                        if impact == 5 || impact == 6 {
                            self.req |= 0x20;
                            Hit::opening(1)
                        } else {
                            Hit::none(Some(0), true)
                        }
                    }
                    3 => Hit::pass(dmg),
                    _ => Hit::none(Some(0), true),
                };
                // AI Megatron never flies back: level := min(level, 2).
                h.max_level = Some(2);
                h
            }
            7 => {
                if f.player {
                    return Hit::pass(dmg);
                }
                match self.phase {
                    0 => {
                        self.flashes += 1;
                        Hit::none(Some(0), true)
                    }
                    1 => {
                        if f.charge_delay {
                            let opens = matches!(impact, 5 | 6 | 28 | 29 | 34 | 35) || ((21..=26).contains(&impact) && self.ih_flags & 4 != 0);
                            if opens {
                                self.req |= 2;
                                Hit::opening(2)
                            } else {
                                Hit::none(Some(0), true)
                            }
                        } else if f.charging {
                            Hit::none(Some(0), true)
                        } else {
                            Hit::pass(dmg)
                        }
                    }
                    2 => {
                        let limit = self.saved - 900.0;
                        let d = if f.health - dmg < limit { f.health - limit } else { dmg };
                        Hit::pass(d)
                    }
                    _ => Hit::pass(dmg),
                }
            }
            11 | 30 | 31 => self.window(impact, dmg, f, window_k(category, f.level_id_5)),
            28 | 29 => {
                if f.charging && !f.charge_delay {
                    Hit::none(Some(0), true)
                } else {
                    self.window(impact, dmg, f, 3.0)
                }
            }
            16 => match impact {
                4..=6 | 27..=29 => {
                    self.phase = 3;
                    Hit { level: Some(0), ..Hit::pass(f.raw) }
                }
                21..=26 => {
                    self.flashes += 1;
                    self.phase = 2;
                    Hit::none(Some(0), false)
                }
                _ => Hit::pass(f.raw),
            },
            24 | 25 => match impact {
                4 | 27 => Hit::none(Some(0), true),
                5 | 6 | 28 | 29 => Hit::none(Some(3), false),
                38 => {
                    let d = if f.health - dmg < 50.0 { f.health + 1.0 } else { dmg };
                    Hit::pass(d)
                }
                _ => Hit::none(None, false),
            },
            _ => Hit::pass(dmg),
        }
    }

    /// Zero-damage hook (0x44f290): only Ironhide (0x44ed10): AI phase 0 -> flash, impact and level cleared.
    pub fn zero_damage(&mut self, category: u8, player: bool) -> Option<Hit> {
        if category == 7 && !player && self.phase == 0 {
            self.flashes += 1;
            return Some(Hit::none(Some(0), true));
        }
        None
    }

    /// Window close 0x438080.
    fn close(&mut self, health: f32, now: f32, k: f32) {
        if self.win.open && ((self.win.saved != 0.0 && self.win.saved - health >= k * 100.0) || (self.win.last_hit != 0.0 && now - self.win.last_hit > 20.0)) {
            self.win.open = false;
        }
    }

    /// Per-tick hook (AI alive): 3/4 0x446370 (close; the in-range bit is the host's), 7 0x438180,
    /// 8 0x405110, 11 / 30 / 31 0x438080, 28 / 29 0x438150.
    pub fn tick(&mut self, category: u8, health: f32, now: f32, level_id_5: bool) {
        match category {
            3 | 4 | 11 | 30 | 31 => self.close(health, now, window_k(category, level_id_5)),
            28 | 29 => {
                let was = self.win.open;
                self.close(health, now, 3.0);
                if was && !self.win.open {
                    self.aux |= 2;
                }
            }
            7 => match self.phase {
                0 => {
                    if self.req & 1 != 0 {
                        self.req &= !1;
                        self.phase = 1;
                    }
                }
                1 => {
                    if self.req & 2 != 0 {
                        self.phase = 2;
                        self.saved = health;
                        self.req &= !2;
                    }
                }
                2 => {
                    if self.saved != 0.0 && self.saved - health >= 900.0 {
                        self.req |= 4;
                    }
                    if self.req & 4 != 0 {
                        self.req &= !4;
                        self.phase = 0;
                    }
                }
                _ => {}
            },
            8 => {
                for (bit, p) in [(1, 0), (2, 1), (4, 2), (8, 3)] {
                    if self.req & bit != 0 {
                        self.req &= !bit;
                        self.phase = p;
                    }
                }
                if self.req & 0x20 != 0 {
                    self.req &= !0x20;
                    if self.req & 0x10 != 0 {
                        self.phase = match self.phase {
                            0 => 1,
                            1 => 2,
                            2 | 3 => 3,
                            4 => 0,
                            p => p,
                        };
                    } else {
                        self.phase = 4;
                    }
                }
            }
            _ => {}
        }
    }

    /// Script group events (0x40ce30): MegatronTo{Charge, Flail, Flame, Combat, Sequence} and IronHideToCharge.
    pub fn event(&mut self, category: u8, name: &str) -> bool {
        let bits = match (category, name.to_ascii_lowercase().as_str()) {
            (8, "megatrontocharge") => 1,
            (8, "megatrontoflail") => 2,
            (8, "megatrontoflame") => 4,
            (8, "megatrontocombat") => 8,
            (8, "megatrontosequence") => 0x11,
            (7, "ironhidetocharge") => 1,
            _ => return false,
        };
        self.req |= bits;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn facts(h: f32) -> Facts {
        Facts { now: 1.0, health: h, raw: 150.0, ..Default::default() }
    }

    #[test]
    fn window_bosses() {
        // Barricade: closed and immune; a thrown MED opens (no damage, stepback, 0.5 s); then capped at 300.
        let mut b = Boss::default();
        b.init(11);
        let h = b.filter(11, 22, 150.0, &facts(1500.0));
        assert!(h.damage == 0.0 && h.level == Some(0) && !b.win.open);
        let h = b.filter(11, 5, 150.0, &facts(1500.0));
        assert!(b.win.open && h.damage == 0.0 && h.level == Some(2) && h.invulnerable == Some(0.5));
        let h = b.filter(11, 22, 400.0, &Facts { raw: 400.0, ..facts(1500.0) });
        assert_eq!(h.damage, 300.0);
        // Closes after 300 lost.
        b.tick(11, 1200.0, 2.0, false);
        assert!(!b.win.open);
        // Quiet close after > 20 s.
        let mut t = Boss::default();
        t.init(30);
        t.filter(30, 6, 0.0, &facts(900.0));
        t.tick(30, 900.0, 21.0, false);
        assert!(t.win.open);
        t.tick(30, 900.0, 21.01, false);
        assert!(!t.win.open);
    }

    #[test]
    fn ironhide_cycle() {
        let mut b = Boss::default();
        b.init(7);
        let h = b.filter(7, 22, 150.0, &facts(1500.0));
        assert!(h.damage == 0.0 && h.clear_impact && b.flashes == 1);
        assert!(b.event(7, "IronHideToCharge"));
        b.tick(7, 1500.0, 1.0, false);
        assert_eq!(b.phase, 1);
        // Charging: immune; in the pause a punch staggers and starts combat.
        assert_eq!(b.filter(7, 22, 150.0, &Facts { charging: true, ..facts(1500.0) }).damage, 0.0);
        let h = b.filter(7, 22, 150.0, &Facts { charge_delay: true, ..facts(1500.0) });
        assert_eq!(h.level, Some(2));
        b.tick(7, 1500.0, 1.0, false);
        assert_eq!((b.phase, b.saved), (2, 1500.0));
        assert_eq!(b.filter(7, 22, 1000.0, &facts(1500.0)).damage, 900.0);
        b.tick(7, 600.0, 2.0, false);
        assert_eq!(b.phase, 0);
    }

    #[test]
    fn megatron_charge_stage_hit() {
        // Live (specials-live.md): phase 0, a heavy thrown hit in the charge delay -> stage hit -> p = 4 on that
        // frame and a light recoil; outside the delay nothing opens and no damage passes.
        let mut b = Boss::default();
        b.init(8);
        let h = b.filter(8, 5, 150.0, &facts(1500.0));
        b.tick(8, 1500.0, 1.0, false);
        assert_eq!((b.phase, h.damage), (0, 0.0));
        let h = b.filter(8, 6, 150.0, &Facts { charge_delay: true, ..facts(1500.0) });
        assert_eq!(h.level, Some(1));
        b.tick(8, 1500.0, 1.0, false);
        assert_eq!(b.phase, 4);
        // The mission script then sends MegatronToCombat (auto6chap1.scp, with energy 1200 / floor 11).
        b.event(8, "MegatronToCombat");
        b.tick(8, 1200.0, 1.1, false);
        assert_eq!(b.phase, 3);
    }

    #[test]
    fn megatron_stages() {
        let mut b = Boss::default();
        b.init(8);
        b.event(8, "MegatronToFlail");
        b.tick(8, 1200.0, 1.0, false);
        assert_eq!(b.phase, 1);
        // Thrown MIN does not open (bit 2); MED opens -> stage hit -> phase 4.
        b.filter(8, 4, 100.0, &facts(1200.0));
        assert!(!b.win.open);
        let h = b.filter(8, 5, 100.0, &facts(1200.0));
        assert!(b.win.open && h.level == Some(2));
        b.tick(8, 1200.0, 1.0, false);
        assert_eq!(b.phase, 4);
        b.event(8, "MegatronToSequence");
        b.tick(8, 1200.0, 1.0, false);
        assert_eq!(b.phase, 0);
        assert_eq!(b.filter(8, 22, 100.0, &facts(1200.0)).damage, 0.0);
    }

    #[test]
    fn turret_and_cement() {
        let mut t = Boss::default();
        t.init(16);
        assert_eq!(t.phase, 1);
        t.filter(16, 22, 50.0, &facts(500.0));
        assert_eq!((t.phase, t.flashes), (2, 1));
        assert_eq!(t.filter(16, 5, 50.0, &facts(500.0)).damage, 150.0);
        assert_eq!(t.phase, 3);
        let mut c = Boss::default();
        c.init(24);
        assert_eq!(c.filter(24, 5, 100.0, &facts(300.0)).level, Some(3));
        assert_eq!(c.filter(24, 38, 100.0, &facts(120.0)).damage, 121.0);
        assert_eq!(c.filter(24, 38, 100.0, &facts(300.0)).damage, 100.0);
        assert_eq!(spawn_susceptibility(3), Some([0x55, 0x50, 0x55, 0x05, 0x00, 0x55]));
    }
}
