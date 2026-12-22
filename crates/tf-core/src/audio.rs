//! Engine-free sound cue resolution (private audio.md 2-3): the sample bank (name lookup
//! 0x5bd810, case-insensitive; misses are -1 and silent), group pick 0x5bd780, and the core
//! play routine 0x5bd930 (rate, near/far cull, volume, pitch_rnd / volume_rnd, loop sign). The
//! host only plays the resolved buffer.
use glam::Vec3;
use std::collections::HashMap;
use tf_formats::audio_cfg::{Catalogue, Sample};

/// Engine LCG (0x618570; the play routine uses the state at 0x6eb790, static seed 0x20558057).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lcg(pub u32);

impl Default for Lcg {
    fn default() -> Self {
        Lcg(0x2055_8057)
    }
}

impl Lcg {
    pub fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(0x0019_660d).wrapping_add(0x3c6e_f35f);
        self.0
    }
    /// 0x618510: a step, then the low 23 bits as the mantissa of [1, 2) minus 1.
    pub fn unit(&mut self) -> f32 {
        f32::from_bits((self.next() & 0x7f_ffff) | 0x3f80_0000) - 1.0
    }
}

/// Class sound table 0x6f5028 as filled by 0x40da90 (49 sample names, audio.md 2.4; the native
/// quirks are kept: the autobot-large climb slot uses the small name, the autobot block slots use the
/// decepticon names, slot 8 Opt_FS_Stop is not a sample).
pub const CLASS_TABLE: [&str; 49] = [
    "anim_autobot_lg_walk", "anim_autobot_sm_walk", "anim_decepticon_lg_walk", "anim_decepticon_sm_walk",
    "anim_autobot_lg_run", "anim_autobot_sm_run", "anim_decepticon_lg_run", "anim_decepticon_sm_run",
    "Opt_FS_Stop",
    "anim_autobot_lg_jump", "anim_autobot_sm_jump", "anim_decepticon_lg_jump", "anim_decepticon_sm_jump",
    "anim_autobot_lg_land", "anim_autobot_sm_land", "anim_decepticon_lg_land", "anim_decepticon_sm_land",
    "anim_autobot_sm_climb", "anim_autobot_sm_climb", "anim_decepticon_lg_climb", "anim_decepticon_sm_climb",
    "anim_autobot_lg_roll_forwards", "anim_autobot_sm_roll_forwards", "anim_decepticon_lg_roll", "anim_decepticon_sm_roll",
    "anim_decepticon_lg_block", "anim_decepticon_sm_block", "anim_decepticon_lg_block", "anim_decepticon_sm_block",
    "anim_autobot_sm_climb", "anim_autobot_sm_climb", "anim_autobot_sm_climb", "anim_autobot_sm_climb",
    "anim_dec_lg_pickup_block_lift", "anim_dec_lg_pickup_block_lift", "anim_dec_lg_pickup_block_lift", "anim_dec_lg_pickup_block_lift",
    "anim_dec_lg_pickup_small_throw", "anim_dec_sm_pickup_small_throw", "anim_dec_lg_pickup_small_throw", "anim_dec_sm_pickup_small_throw",
    "anim_dec_lg_pickup_block_throw", "anim_dec_sm_pickup_block_throw", "anim_dec_lg_pickup_block_throw", "anim_dec_sm_pickup_block_throw",
    "anim_autobot_lg_recoil", "anim_autobot_sm_recoil", "anim_decepticon_lg_recoil", "anim_decepticon_sm_recoil",
];

/// Class table bases.
pub mod class {
    pub const WALK: usize = 0x00;
    pub const RUN: usize = 0x04;
    pub const JUMP: usize = 0x09;
    pub const LAND: usize = 0x0d;
    pub const CLIMB: usize = 0x11;
    pub const ROLL: usize = 0x15;
    pub const BLOCK: usize = 0x19;
    /// The 0x1d group (all anim_autobot_sm_climb): the non-block pickup lift.
    pub const LIFT_OTHER: usize = 0x1d;
    pub const LIFT_BLOCK: usize = 0x21;
    pub const SMALL_THROW: usize = 0x25;
    pub const BLOCK_THROW: usize = 0x29;
    pub const HURT: usize = 0x2d;
}

/// Melee hit sound row (character-sounds.md 2.3): the attack routine 0x4466e0 plays SFX row
/// base + index at centre 0 after a fresh contact; base 0x4e for LEFT/RIGHTFIST, 0x4b for
/// LEFT/RIGHTFOOT (and FLAIL, 0x46ca53); index (jump table 0x446d84) 0 / 1 / 2 for MELEENORMAL and MELEECOMBO
/// MIN / MED / MAX. Any other impact keeps the index 0 (initialised at 0x4467a9) and still sets the hit byte
/// (0x446c27), so it plays the base row (e.g. a multi-centre FLAIL's MELEEWEAPON hit plays 0x4b) [Observed,
/// melee-open-items.md "Melee audit row 37"]. (The row names are swapped against the enum names: a light punch
/// plays H2H_Punch_Lg.)
pub fn melee_hit_row(fist: bool, impact: &str) -> Option<u8> {
    let i = match impact.to_ascii_uppercase().as_str() {
        "IMPACT_MELEENORMAL_MED" | "IMPACT_MELEECOMBO_MED" => 1,
        "IMPACT_MELEENORMAL_MAX" | "IMPACT_MELEECOMBO_MAX" => 2,
        _ => 0,
    };
    Some(if fist { 0x4e } else { 0x4b } + i)
}

/// Index helper 0x40ddd0: base + 2 for a Decepticon (SIDE 1) + 1 when SIZE is not Large (2).
pub fn class_index(base: usize, decepticon: bool, large: bool) -> usize {
    base + if decepticon { 2 } else { 0 } + if large { 0 } else { 1 }
}

/// Global near/far defaults (0x6c0be4 / 0x6c0be0).
pub const DEFAULT_NEAR: f32 = 2.0;
pub const DEFAULT_FAR: f32 = 15.0;

#[derive(Debug, Clone, Default)]
pub struct Bank {
    pub samples: Vec<Sample>,
    index: HashMap<String, usize>,
    /// Per group: members (sample indices) and the sequential cursor.
    groups: Vec<(Vec<usize>, usize)>,
    group_of: Vec<Option<usize>>,
    pub unresolved_group_members: Vec<String>,
}

/// A resolved play request.
#[derive(Debug, Clone, PartialEq)]
pub struct Resolved {
    pub sample: usize,
    pub name: String,
    pub fname: String,
    /// Rate in the low layer's units (pitch x 3763 / 44100, truncated; a negative value freezes the
    /// pitch after the voice starts).
    pub rate_units: i32,
    /// Volume 0..16383 after scale, fader and volume_rnd.
    pub volume: i32,
    pub looping: bool,
    pub near: f32,
    pub far: f32,
    pub position: Option<Vec3>,
}

impl Resolved {
    /// Playback rate in Hz: the units read as 0x1000 = 48 kHz [INFERRED PS2-SPU-style units].
    pub fn rate_hz(&self) -> f32 {
        self.rate_units.unsigned_abs() as f32 * (48_000.0 / 4096.0)
    }
    pub fn linear_volume(&self) -> f32 {
        (self.volume as f32 / 16383.0).clamp(0.0, 1.0)
    }
}

impl Bank {
    pub fn new(cat: &Catalogue) -> Self {
        let mut b = Bank { samples: cat.samples.clone(), ..Bank::default() };
        for (i, s) in b.samples.iter().enumerate() {
            b.index.entry(s.name.to_ascii_lowercase()).or_insert(i);
        }
        b.group_of = vec![None; b.samples.len()];
        for g in &cat.groups {
            let mut members = Vec::new();
            for n in g {
                match b.lookup(n) {
                    Some(i) => members.push(i),
                    None => b.unresolved_group_members.push(n.clone()),
                }
            }
            if let Some(leader) = g.first().and_then(|n| b.lookup(n)) {
                let gi = b.groups.len();
                b.groups.push((members, 0));
                b.group_of[leader] = Some(gi);
            }
        }
        b
    }

    pub fn lookup(&self, name: &str) -> Option<usize> {
        self.index.get(&name.to_ascii_lowercase()).copied()
    }

    pub fn group_count(&self) -> usize {
        self.groups.len()
    }

    /// Group pick 0x5bd780: round-robin when sequential, else (seed >> 16) mod count.
    fn pick(&mut self, group: usize, sequential: bool, lcg: &mut Lcg) -> usize {
        let (members, cursor) = &mut self.groups[group];
        let count = members.len().max(1);
        let i = if sequential {
            let i = *cursor;
            *cursor = if i + 1 >= count { 0 } else { i + 1 };
            i
        } else {
            (lcg.next() >> 16) as usize % count
        };
        members.get(i).copied().unwrap_or(0)
    }

    /// Core play 0x5bd930(id, position, volume scale, pitch scale). `listener` = camera position;
    /// `fader` = the SFX fader (0x551820). None = not played (unknown, disabled, comment, culled).
    pub fn resolve(&mut self, id: usize, position: Option<Vec3>, listener: Vec3, volume_scale: f32, pitch_scale: f32, fader: f32, lcg: &mut Lcg) -> Option<Resolved> {
        let s = self.samples.get(id)?;
        if s.disable || s.comment {
            return None;
        }
        let id = match self.group_of.get(id).copied().flatten() {
            // The sequential flag (0x10000) has no config keyword found [INFERRED random].
            Some(g) => self.pick(g, false, lcg),
            None => id,
        };
        let s = &self.samples[id];
        let mut rate = (s.pitch as f32 * 3763.0 * f32::from_bits(0x37be_37c6)) as i32;
        let (near, far) = if s.near != 0.0 || s.far != 0.0 {
            (DEFAULT_NEAR * s.near * 0.5, DEFAULT_FAR * s.far * f32::from_bits(0x3d88_8889))
        } else {
            (DEFAULT_NEAR, DEFAULT_FAR)
        };
        if let Some(p) = position {
            if (p - listener).length_squared() > far * far {
                return None;
            }
        }
        if pitch_scale != 1.0 {
            // 0x5bdb14: recomputed from the cfg pitch, not by scaling the truncated rate.
            rate = (s.pitch as f32 * pitch_scale * 3763.0 * f32::from_bits(0x37be_37c6)) as i32;
        }
        let mut volume = s.volume as f32 * volume_scale.min(1.0);
        if !s.nofade {
            volume *= fader;
        }
        let mut volume = volume as i32;
        if s.pitch_rnd != 0.0 {
            let r = lcg.unit() * s.pitch_rnd;
            let factor = if lcg.next() & 1 != 0 { 1.0 + r } else { 1.0 - r * 0.5 };
            rate = (rate as f32 * factor) as i32;
            // The loop negation sits inside this branch only (0x5bdc24): negative final rate =
            // pitch frozen after start (0x54f920 skips updates), not "looping".
            if s.looping {
                rate = -rate;
            }
        }
        if s.volume_rnd != 0.0 {
            volume = ((lcg.unit() * s.volume_rnd + 1.0) * volume as f32) as i32;
        }
        // Volume 0 (a scale of exactly 0, e.g. an explosion without SoundEffectVolume): the starter
        // 0x54f780 returns 0 and no voice is taken.
        if volume <= 0 {
            return None;
        }
        Some(Resolved { sample: id, name: s.name.clone(), fname: s.fname.clone(), rate_units: rate, volume, looping: s.looping, near, far, position })
    }
}

/// Linear roll-off 0x54f780: full inside near, (far - d) / (far - near) between, 0 beyond far.
pub fn rolloff(distance: f32, near: f32, far: f32) -> f32 {
    if distance <= near {
        1.0
    } else if distance >= far || far <= near {
        0.0
    } else {
        (far - distance) / (far - near)
    }
}

/// Volume to DirectSound attenuation: table 0x779808 T[v] = 2000 log10(v / 16383) mB (T[0] =
/// -10000), applied as clamp(T[v] - 600, -10000, 0) mB; returned as a linear gain. An index
/// above 0x3fff is silent.
pub fn volume_gain(v: i32) -> f32 {
    if v <= 0 || v > 0x3fff {
        return 0.0;
    }
    let mb = (2000.0 * (v as f32 / 16383.0).log10() - 600.0).clamp(-10000.0, 0.0);
    10f32.powf(mb / 2000.0)
}

/// Playback frequency 0x54f5c0 / 0x54f920: trunc(|rate| sr / 4096) x trunc(48 / trunc(sr / 1000)).
/// For 22,050 Hz files the integer factor is 2 (unit pitch plays at 20,252 Hz, x0.918); 48 kHz
/// files come out exact. [Observed arithmetic; needs an in-game check, hence `native_quirk`.]
pub fn frequency(rate_units: i32, file_rate: u32, native_quirk: bool) -> f32 {
    let r = rate_units.unsigned_abs() as u64;
    if native_quirk {
        let k = 48 / (file_rate as u64 / 1000).max(1);
        ((r * file_rate as u64 / 4096) * k) as f32
    } else {
        r as f32 * 48_000.0 / 4096.0
    }
}

/// Voice allocator 0x54f4c0(file, is_loop) on the voice manager 0x7898a0 (64 voices of 0x34 bytes): one-shots take
/// the first free voice of 0-31, loops of 32-63. A voice is free when it holds no buffer; the reaper 0x5505c0
/// releases a one-shot once it stops playing and a loop once its fade passes LOOP_STOP_MB. A full range or a file
/// that is not resident (slot +0x404 = 0) returns -1: the request is dropped. Nothing is stolen and the cfg
/// priority is never read here [Observed].
pub const ONE_SHOT_VOICES: usize = 32;
pub const LOOP_VOICES: usize = 32;

/// Loop voice timing (0x5505c0): a loop not refreshed for 133 ms fades at -3500 mB per second and
/// stops below -7000 mB.
pub const LOOP_TIMEOUT: f32 = 0.133;
pub const LOOP_FADE_MB_PER_S: f32 = -3500.0;
pub const LOOP_STOP_MB: f32 = -7000.0;

/// Vehicle engine sound models (private audio.md 7.2-7.5): slot tables per DDRIVETYPE, the
/// ground idle layer 0x42ea90 and two-layer player model 0x42f320, the jet curve 0x42d840.
pub mod engine {
    /// SFX enum value 0xd9 = none.
    pub const NONE: u8 = 0xd9;
    /// SFX_NITROEND (gear-change clunk, played at the gear's shift volume).
    pub const SHIFT: u8 = 0xad;

    /// Ground vehicle sound slots (G+0x108 idle, +0x10a med, +0x10c hi, +0x112 horn / siren) set by
    /// the DDRIVETYPE switch 0x442b29 for the transformer cars.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct Slots {
        pub idle: u8,
        pub med: u8,
        pub hi: u8,
        pub horn: u8,
    }

    pub fn ground_slots(native_type: u32) -> Slots {
        let s = |idle, med, hi, horn| Slots { idle, med, hi, horn };
        match native_type {
            26 | 27 => s(0x65, 0x66, 0x67, 0x5d),
            28 => s(0x6d, 0x6e, 0x6f, 0x70),
            29 | 51 => s(0x88, 0x89, 0x8a, 0x8b),
            36 => s(0x84, 0x85, 0x86, 0x87),
            37 => s(0x88, 0x89, NONE, 0x8b),
            39 => s(0x69, 0x6a, 0x6b, 0x6c),
            41 => s(0x82, 0x83, NONE, NONE),
            // Constructor defaults 0x442880 (SFX_ENG_IDLE / SFX_ENG_ACC: samples absent, silent).
            _ => s(0x55, 0x56, NONE, NONE),
        }
    }

    /// Air engine loop A+0x354 (default 0xa2 SFX_HELICOPTER).
    pub fn air_slot(native_type: u32) -> u8 {
        match native_type {
            38 => 0xa7,
            40 | 52 => 0xa6,
            42 => 0xa4,
            _ => 0xa2,
        }
    }

    /// Per-type pitch scales 0x41db70: (med k0, hi k1); the cap is 5.0 for every type.
    pub fn pitch_scales(native_type: u32) -> (f32, f32) {
        match native_type {
            26 | 27 => (1.1, 0.7),
            28 => (0.95, 0.7),
            29 | 51 => (0.7, 0.54),
            36 => (2.04, 1.0),
            39 => (1.8, 1.4),
            _ => (1.0, 1.0),
        }
    }

    /// Player gear table (built at 0x70f230): mph window, cross-fade over x 0.4..0.6, pitch range
    /// (layer 1's fields, read by both layers), med and hi volume ranges, shift volume.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Gear {
        pub lo: f32,
        pub hi: f32,
        pub pitch: (f32, f32),
        pub med: (f32, f32),
        pub high: (f32, f32),
        pub shift: f32,
    }

    pub const PLAYER_GEARS: [Gear; 6] = [
        Gear { lo: 0.0, hi: 35.0, pitch: (0.65, 1.9), med: (1.0, 0.0), high: (0.0, 1.0), shift: 0.30 },
        Gear { lo: 30.0, hi: 65.0, pitch: (1.0, 2.0), med: (1.0, 0.0), high: (0.0, 1.0), shift: 0.30 },
        Gear { lo: 60.0, hi: 100.0, pitch: (1.3, 2.1), med: (1.0, 0.0), high: (0.3, 1.0), shift: 0.32 },
        Gear { lo: 95.0, hi: 130.0, pitch: (1.5, 2.15), med: (1.0, 0.0), high: (0.5, 1.0), shift: 0.35 },
        Gear { lo: 125.0, hi: 165.0, pitch: (1.8, 2.5), med: (1.0, 0.0), high: (0.5, 1.0), shift: 0.35 },
        Gear { lo: 160.0, hi: 1000.0, pitch: (2.2, 2.5), med: (0.0, 0.0), high: (1.0, 1.0), shift: 0.50 },
    ];

    /// m/s (G+0x294) to mph (0x682958).
    pub const MPH: f32 = 2.2374;

    fn lerp(a: f32, b: f32, t: f32) -> f32 {
        a + (b - a) * t
    }

    /// One layer request: SFX enum, volume scale, pitch scale.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Layer {
        pub sfx: u8,
        pub volume: f32,
        pub pitch: f32,
    }

    /// Skid loops (audio-loops-2.md 1.4): SFX_SKID_ROAD / _MUD / _SAND.
    pub const SKID_ROAD: u8 = 0x5e;
    pub const SKID_MUD: u8 = 0x5f;
    pub const SKID_SAND: u8 = 0x60;

    /// Jump table 0x4305ec on the first rear wheel's hit material (1 Tarmac, 2 Grass, 3 Sand, 4 Mud
    /// [names INFERRED]): 2 / 4 -> mud loop, 3 -> sand loop, anything else -> pavement.
    pub fn skid_sfx(material: u32) -> u8 {
        match material {
            2 | 4 => SKID_MUD,
            3 => SKID_SAND,
            _ => SKID_ROAD,
        }
    }

    /// Skid amount G+0xb0 (0x42fd3d, before the car update): b += (peak - b) clamp01(6 dt); for the
    /// player b = 10 L while the launch timer L > 0.1; nothing below 0.05; volume clamp01(0.2 b),
    /// pitch clamp(b + 1.3, 1.3, 1.4); the first rear wheel's material picks the loop.
    #[derive(Debug, Clone, Copy, Default, PartialEq)]
    pub struct Skid {
        pub amount: f32,
    }

    impl Skid {
        pub fn tick(&mut self, peak: f32, launch: Option<f32>, rear_material: Option<u32>, dt: f32) -> Option<Layer> {
            let mut b = self.amount + (peak - self.amount) * (6.0 * dt).clamp(0.0, 1.0);
            if let Some(l) = launch.filter(|l| *l > 0.1) {
                b = 10.0 * l;
            }
            self.amount = b;
            if b < 0.05 {
                return None;
            }
            let m = rear_material?;
            Some(Layer { sfx: skid_sfx(m), volume: (0.2 * b).clamp(0.0, 1.0), pitch: (b + 1.3).clamp(1.3, 1.4) })
        }
    }

    #[derive(Debug, Clone, Default, PartialEq)]
    pub struct Out {
        pub layers: Vec<Layer>,
        /// Gear change: play SFX_NITROEND once at this volume.
        pub shift: Option<f32>,
    }

    /// Idle layer 0x42ea90 (all ground vehicles): fades out linearly to 50 mph while its pitch rises.
    pub fn idle(slot: u8, mph: f32) -> Option<Layer> {
        let s = (mph * 0.02).clamp(0.0, 1.0);
        let volume = 1.0 - s;
        (slot != NONE && volume > 0.0).then_some(Layer { sfx: slot, volume, pitch: 1.0 + s })
    }

    /// One row of the single-layer gear table 0x70f168: mph range, pitch and volume ranges, the shift volume.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct SingleGear {
        pub lo: f32,
        pub hi: f32,
        pub pitch: (f32, f32),
        pub volume: (f32, f32),
        pub shift: f32,
    }

    /// Gear table 0x70f168 (built once, guard bit 0x70f228) [Observed, audio-loops-2.md AUD-4].
    pub const SINGLE_GEARS: [SingleGear; 6] = [
        SingleGear { lo: 0.0, hi: 25.0, pitch: (0.1, 0.75), volume: (0.8, 1.0), shift: 0.40 },
        SingleGear { lo: 20.0, hi: 45.0, pitch: (0.5, 1.5), volume: (0.8, 1.0), shift: 0.45 },
        SingleGear { lo: 40.0, hi: 70.0, pitch: (0.7, 1.75), volume: (1.0, 1.0), shift: 0.50 },
        SingleGear { lo: 65.0, hi: 95.0, pitch: (0.8, 2.0), volume: (1.0, 1.0), shift: 0.55 },
        SingleGear { lo: 90.0, hi: 130.0, pitch: (1.5, 3.0), volume: (1.0, 1.0), shift: 0.55 },
        SingleGear { lo: 130.0, hi: 1000.0, pitch: (3.0, 3.0), volume: (1.0, 1.0), shift: 0.55 },
    ];

    /// Single-layer model 0x42ecd0 (AUD-4) [Observed]: every ground vehicle that is not a player-driven non-Brawl
    /// car (AI cars, a player Brawl). One layer on the med slot (G+0x10a), no throttle term, no volume gate.
    /// The shift timer is a global (0x70f164) shared by every vehicle on this model: the host passes one timer.
    #[derive(Debug, Clone, Default, PartialEq)]
    pub struct Single {
        pub gear: usize,
        /// G+0x114 free-rev ticks.
        pub free_rev: i32,
        /// G+0xb8 / +0xbc smoothed pitch and volume.
        pub pitch: f32,
        pub volume: f32,
    }

    impl Single {
        /// `timer` = the shared shift timer [0x70f164]; `airborne` = car+0x160 (0x653f90); `player` = G+0x7e0 bit 3
        /// (the shift clunk plays only for a player-driven vehicle).
        pub fn tick(&mut self, slot: u8, mph: f32, airborne: f32, player: bool, timer: &mut f32, dt: f32) -> Out {
            let mut out = Out::default();
            let row = SINGLE_GEARS[self.gear];
            let span = row.hi - row.lo;
            let x = if mph - row.lo == 0.0 || span == 0.0 { 0.0 } else { ((mph - row.lo) / span).clamp(0.0, 1.0) };
            let mut pitch = row.pitch.0 + (row.pitch.1 - row.pitch.0) * x;
            let mut vol = (row.volume.0 + (row.volume.1 - row.volume.0) * x).clamp(0.0, 1.0);
            if *timer > 0.0 || airborne >= 0.25 {
                *timer -= dt;
            } else if mph < row.lo || mph > row.hi {
                self.gear = if mph < row.lo { self.gear.saturating_sub(1) } else { (self.gear + 1).min(5) };
                *timer = 0.5;
                if player {
                    out.shift = Some(SINGLE_GEARS[self.gear].shift);
                }
            }
            let ticks = (dt * 256.0) as i32;
            if airborne > 0.5 {
                self.free_rev += ticks;
                pitch = (pitch + 1.0).min(2.5);
                let c = 1.0 - (self.free_rev as f32 / 256.0 - 1.0) * 0.125;
                pitch *= c;
                vol *= c;
            } else {
                self.free_rev = 0;
            }
            if *timer > 0.0 {
                pitch *= 0.95;
                vol *= 0.95;
            }
            let r = if self.free_rev > 0 { 1.0 } else if *timer > 0.0 { 10.0 } else { 20.0 };
            let a = (dt * r).clamp(0.0, 1.0);
            self.pitch += (pitch - self.pitch) * a;
            self.volume += (vol - self.volume) * a;
            if slot != NONE {
                out.layers.push(Layer { sfx: slot, volume: self.volume, pitch: self.pitch });
            }
            out
        }
    }

    /// Two-layer player model 0x42f320 state (G+0xfe gear, +0x116 shift lock, +0x114 free-rev,
    /// +0xc0/+0xc8 smoothed pitch / volume per layer).
    #[derive(Debug, Clone, Default, PartialEq)]
    pub struct Ground {
        pub gear: usize,
        pub shift_lock: i32,
        pub free_rev: i32,
        pub pitch: [f32; 2],
        pub volume: [f32; 2],
    }

    impl Ground {
        /// `ticks` = trunc(dt x 256); `airborne` = car+0x160; `throttle` = G+0x574 bit 1.
        pub fn tick(&mut self, slots: Slots, scales: (f32, f32), mph: f32, throttle: bool, airborne: f32, dt: f32) -> Out {
            let mut out = Out::default();
            let ticks = (dt * 256.0) as i32;
            if self.shift_lock > 0 {
                self.shift_lock -= ticks;
            } else if airborne < 0.25 {
                let g = PLAYER_GEARS[self.gear];
                let next = if mph > g.hi { (self.gear + 1).min(5) } else if mph < g.lo { self.gear.saturating_sub(1) } else { self.gear };
                if next != self.gear {
                    self.gear = next;
                    self.shift_lock = 0x80;
                    out.shift = Some(PLAYER_GEARS[next].shift);
                }
            }
            if airborne > 0.5 {
                self.free_rev += 2 * ticks;
            } else {
                self.free_rev = 0;
            }
            let g = PLAYER_GEARS[self.gear];
            let x = ((mph - g.lo) / (g.hi - g.lo)).clamp(0.0, 1.0);
            let u = ((x - 0.4) / 0.2).clamp(0.0, 1.0);
            for (i, (sfx, range, k)) in [(slots.med, g.med, scales.0), (slots.hi, g.high, scales.1)].into_iter().enumerate() {
                if sfx == NONE {
                    continue;
                }
                let mut vol = lerp(range.0, range.1, u).clamp(0.0, 1.0);
                let mut pitch = (k * lerp(g.pitch.0, g.pitch.1, x)).clamp(0.0, 5.0);
                if self.free_rev > 0 {
                    pitch = (pitch + 1.0).min(k * g.pitch.1);
                    let c = 1.0 - (self.free_rev as f32 / 256.0 - 1.0) * 0.125;
                    pitch *= c;
                    vol *= c;
                }
                let r = if self.free_rev > 0 { 1.0 } else { 20.0 };
                let a = (dt * r).clamp(0.0, 1.0);
                self.pitch[i] += (pitch - self.pitch[i]) * a;
                self.volume[i] += (vol - self.volume[i]) * a;
                let fin = (0.7 * self.volume[i] + 0.3 * f32::from(u8::from(throttle))).min(1.0);
                if fin > 0.01 {
                    out.layers.push(Layer { sfx, volume: fin, pitch: self.pitch[i] });
                }
            }
            out
        }
    }

    /// Jet model 0x42d840: t = clamp01(0.01 |V|), volume 0.75 + 0.25 t, pitch 0.8 + 1.5 t.
    pub fn jet(slot: u8, speed: f32) -> Layer {
        let t = (0.01 * speed).clamp(0.0, 1.0);
        Layer { sfx: slot, volume: 0.75 + 0.25 * t, pitch: 0.8 + 1.5 * t }
    }

    /// Horn 0x430600: one-shot with a 0.5 s (0x80 tick) cooldown for player cars except type 28,
    /// whose horn slot is the siren loop kept alive while latched.
    pub const HORN_COOLDOWN_TICKS: i32 = 0x80;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skid_stage() {
        use engine::*;
        let dt = 1.0 / 60.0;
        let mut s = Skid::default();
        // Peak 2.0 from rest: b = 0.2 after one frame (clamp01(6 dt) = 0.1).
        let l = s.tick(2.0, None, Some(1), dt).unwrap();
        assert!((s.amount - 0.2).abs() < 1e-6 && l.sfx == SKID_ROAD && (l.volume - 0.04).abs() < 1e-6 && (l.pitch - 1.4).abs() < 1e-6);
        // Player launch override: b = 10 L.
        let l = s.tick(0.0, Some(0.3), Some(3), dt).unwrap();
        assert!((s.amount - 3.0).abs() < 1e-6 && l.sfx == SKID_SAND && (l.volume - 0.6).abs() < 1e-6);
        // No rear wheel: no request; under 0.05: none.
        assert!(s.tick(0.0, None, None, dt).is_none());
        let mut q = Skid { amount: 0.04 };
        assert!(q.tick(0.0, None, Some(2), dt).is_none());
        assert_eq!([skid_sfx(0), skid_sfx(2), skid_sfx(4), skid_sfx(5)], [SKID_ROAD, SKID_MUD, SKID_MUD, SKID_ROAD]);
    }

    #[test]
    fn melee_hit_rows() {
        let names = ["IMPACT_MELEENORMAL_MIN", "IMPACT_MELEENORMAL_MED", "IMPACT_MELEENORMAL_MAX", "IMPACT_MELEECOMBO_MIN", "IMPACT_MELEECOMBO_MED", "IMPACT_MELEECOMBO_MAX"];
        let fist: Vec<_> = names.iter().map(|n| melee_hit_row(true, n)).collect();
        let foot: Vec<_> = names.iter().map(|n| melee_hit_row(false, n)).collect();
        assert_eq!(fist, [0x4e, 0x4f, 0x50, 0x4e, 0x4f, 0x50].map(Some));
        assert_eq!(foot, [0x4b, 0x4c, 0x4d, 0x4b, 0x4c, 0x4d].map(Some));
        // Outside 0x15..0x1a the index stays 0: the base row.
        assert_eq!(melee_hit_row(true, "IMPACT_MELEESLAM_MIN"), Some(0x4e));
        assert_eq!(melee_hit_row(false, "IMPACT_MELEEWEAPON_MAX"), Some(0x4b));
    }

    #[test]
    fn lcg_matches_the_engine_generator() {
        let mut l = Lcg(0);
        assert_eq!(l.next(), 0x3c6e_f35f);
        let u = Lcg(0x2055_8057).unit();
        assert!((0.0..1.0).contains(&u));
    }

    #[test]
    fn resolves_groups_rates_and_culls() {
        let cat = tf_formats::audio_cfg::parse(
            "Sample name \"a\" fname \"x\\\\a1\" pitch 22050 volume 13000 Near 10 Far 100 Group\nSample name \"a2\" fname \"x\\\\a2\" pitch 22050 volume 13000 Near 10 Far 100\nSample name \"l\" fname \"x\\\\l\" pitch 22050 LOOP\nGroup \"a\" \"a2\"\n",
        );
        let mut b = Bank::new(&cat);
        let mut lcg = Lcg::default();
        assert_eq!(b.lookup("A"), Some(0));
        assert_eq!(b.lookup("missing"), None);
        let r = b.resolve(0, Some(Vec3::new(0.0, 0.0, 50.0)), Vec3::ZERO, 1.0, 1.0, 1.0, &mut lcg).unwrap();
        assert!(r.name == "a" || r.name == "a2");
        assert_eq!(r.rate_units, 1881);
        assert!((r.rate_hz() - 22042.97).abs() < 0.1);
        assert_eq!(r.volume, 13000);
        // 15 x far x 1/15 stores to f32 as 100.000008, as natively.
        assert_eq!((r.near, r.far), (10.0, 15.0 * 100.0 * f32::from_bits(0x3d88_8889)));
        assert!(b.resolve(0, Some(Vec3::new(0.0, 0.0, 150.0)), Vec3::ZERO, 1.0, 1.0, 1.0, &mut lcg).is_none());
        let l = b.resolve(2, None, Vec3::ZERO, 1.0, 1.0, 1.0, &mut lcg).unwrap();
        // No pitch_rnd: the loop keeps a positive rate (negation only inside the jitter branch).
        assert!(l.looping && l.rate_units > 0);
        assert_eq!(frequency(1881, 22050, true), 20250.0); // trunc(1881 x 22050 / 4096) = 10125, x 2
        assert_eq!(frequency(4096, 48000, true), 48000.0);
        assert!((volume_gain(16383) - 0.5012).abs() < 1e-3);
        assert_eq!(volume_gain(0), 0.0);
        assert_eq!(rolloff(45.0, 10.0, 80.0), 0.5);
        assert_eq!((l.near, l.far), (DEFAULT_NEAR, DEFAULT_FAR));
    }

    #[test]
    fn engine_models_match_the_worked_example() {
        use engine::*;
        let slots = ground_slots(26);
        // At rest: idle full at x1.
        assert_eq!(idle(slots.idle, 0.0), Some(Layer { sfx: 0x65, volume: 1.0, pitch: 1.0 }));
        // 30 mph: idle volume 0.4, pitch 1.6.
        let l = idle(slots.idle, 30.0).unwrap();
        assert!((l.volume - 0.4).abs() < 1e-6 && (l.pitch - 1.6).abs() < 1e-6);
        assert_eq!(idle(slots.idle, 50.0), None);
        // Settled at 30 mph in gear 0 (x = 0.857, u = 1): med pitch 1.1 x 1.721, hi 0.7 x 1.721;
        // med silent without throttle, hi 0.7.
        let mut g = Ground::default();
        let mut out = Out::default();
        for _ in 0..600 {
            out = g.tick(slots, pitch_scales(26), 30.0, false, 0.0, 1.0 / 60.0);
        }
        assert_eq!(g.gear, 0);
        let hi = out.layers.iter().find(|l| l.sfx == 0x67).unwrap();
        assert!((hi.volume - 0.7).abs() < 1e-3 && (hi.pitch - 0.7 * 1.7214).abs() < 1e-2, "{hi:?}");
        assert!(out.layers.iter().all(|l| l.sfx != 0x66));
        // 36 mph shifts up with the 0.30 clunk and a 0.5 s lock.
        let o = g.tick(slots, pitch_scales(26), 36.0, true, 0.0, 1.0 / 60.0);
        assert_eq!((g.gear, o.shift, g.shift_lock), (1, Some(0.30), 0x80));
        let j = jet(air_slot(38), 100.0);
        assert_eq!((j.sfx, j.volume, j.pitch), (0xa7, 1.0, 2.3));
    }
}
