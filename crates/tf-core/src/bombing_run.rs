//! The CreatureBombingRun mission module (private bombing-run.md): factory 0x4e2180, keys 0x4e2910, update
//! 0x4eb5d0. It flies a creature in air form along the level's splines (arrival spline, then NumRuns runs),
//! bombs the player on each pass, lands on the last pass and hands over to a melee script, then sends it off
//! (FlyOff). Host-free: the host supplies the flyer / player positions and the flyer's facing, applies the
//! returned scripted goal (tf_core::flight::scripted_follow), placement, script switches and the fire bit.
//! Positions are native frame.
use glam::Vec3;

/// mph -> m/s factor of the module and the follower (0x44694445 as f32).
pub const MPH: f32 = 0.446_944_45;

/// A spline as 0x4f6ca0 evaluates it: a polyline over its cumulative 3D length [the length table's builder
/// was not read: INFERRED cumulative chord length; the live goal points lie on the polylines within 5 cm].
#[derive(Debug, Clone, PartialEq)]
pub struct Path {
    pub points: Vec<Vec3>,
    pub cumulative: Vec<f32>,
    pub length: f32,
    /// Roll points (AddSplineRollPoint): (t, roll) applied when t passes them, at most 8.
    pub rolls: Vec<(u16, i16)>,
}

impl Path {
    pub fn new(points: &[[f32; 3]]) -> Self {
        let points: Vec<Vec3> = points.iter().map(|p| Vec3::from(*p)).collect();
        let mut cumulative = Vec::with_capacity(points.len());
        let mut acc = 0.0f32;
        for (i, p) in points.iter().enumerate() {
            if i > 0 {
                acc += p.distance(points[i - 1]);
            }
            cumulative.push(acc);
        }
        Self { length: acc, points, cumulative, rolls: Vec::new() }
    }

    /// 0x4f6ca0 (non-looping): t clamped to [0, length - 0.01] (0x4f6bc0), the segment by binary search of the
    /// cumulative table (0x4f6b60), linear between its points (0x6128d0).
    pub fn point(&self, t: f32) -> Vec3 {
        let n = self.points.len();
        if n == 0 {
            return Vec3::ZERO;
        }
        if n == 1 {
            return self.points[0];
        }
        let hi = self.length - 0.01;
        let t = if t < 0.0 { 0.0 } else if t <= hi { t } else { hi };
        let i = match self.cumulative.iter().rposition(|&c| c <= t) {
            Some(i) if i + 1 < n => i,
            Some(_) => n - 2,
            None => 0,
        };
        let (a, b) = (self.cumulative[i], self.cumulative[i + 1]);
        let f = if b > a { (t - a) / (b - a) } else { 0.0 };
        self.points[i] * (1.0 - f) + self.points[i + 1] * f
    }
}

/// Module settings (the `#Key=value` words of SendToModule, 0x4e2910). `Default` is the module reset 0x4cf460
/// (run by the constructor 0x4e2180): what a script that leaves a key out gets.
#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    pub splines: Vec<Path>,
    /// ArrivalSpline: its index among `splines` (+0xdc).
    pub arrival: Option<usize>,
    /// NumRuns +0xd8, SpeedValueMin / Max +0x94 / +0x98 (mph).
    pub runs: i32,
    pub speed_min: f32,
    pub speed_max: f32,
    /// UseFirstSpline / LandAtEndOfSpline / AttackFiringMode (+0x134 bits 0 / 2 / 3).
    pub use_first: bool,
    pub land_at_end: bool,
    pub attack_firing: bool,
    /// Attack firing parameters +0xb8 / +0xbc / +0xc0: burst period (s), burst length (s), primary bias (keys
    /// 0x74176ca7 / 0x02caf0f5, names not matched, no shipped use; +0xc0 has no key). Reset 2.0 / 0.5 / 0.6.
    pub attack_period: f32,
    pub attack_burst: f32,
    pub attack_bias: f32,
    /// LookAtBias +0xac / HeightOffset +0xb0 (handed to the flyer).
    pub look_at_bias: f32,
    pub height_offset: f32,
    /// MeleeScript / MeleeLeaveScript (empty -> "Default" / "FlyOff"), MeleeTime +0xc8, MeleeEnergyLeave +0xcc.
    pub melee_script: String,
    pub melee_leave_script: String,
    pub melee_time: f32,
    pub melee_energy_leave: f32,
    /// ForceTransformEnergy +0xd0 (fraction of the maximum energy kept as a floor).
    pub force_transform_energy: f32,
}

impl Default for Config {
    /// 0x4cf460: SpeedValueMin / Max 75 / 150 mph, NumRuns and the arrival -1 (none), +0x134 bit 0
    /// (UseFirstSpline) set, attack firing 2.0 / 0.5 / 0.6; everything else 0 / empty.
    fn default() -> Self {
        Self {
            splines: Vec::new(),
            arrival: None,
            runs: -1,
            speed_min: 75.0,
            speed_max: 150.0,
            use_first: true,
            land_at_end: false,
            attack_firing: false,
            attack_period: 2.0,
            attack_burst: 0.5,
            attack_bias: 0.6,
            look_at_bias: 0.0,
            height_offset: 0.0,
            melee_script: String::new(),
            melee_leave_script: String::new(),
            melee_time: 0.0,
            melee_energy_leave: 0.0,
            force_transform_energy: 0.0,
        }
    }
}

/// What the host feeds in each frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Inputs {
    pub dt: f32,
    /// The flyer's air-form position (P) and its facing (matrix row 2; only x / z are used).
    pub flyer: Vec3,
    pub forward: Vec3,
    pub player: Vec3,
    /// The creature's energy and maximum energy (health record +0x24 / +0x88).
    pub energy: f32,
    pub max_energy: f32,
}

/// What the host applies.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Outputs {
    /// Scripted goal for the follower this frame: (goal, speed mph) — mode 0xe.
    pub goal: Option<(Vec3, f32)>,
    /// Place the flyer (0x4e21c0): position and facing; forces air form.
    pub place: Option<(Vec3, Vec3)>,
    /// Script switch of the creature (DummyAircraft, the melee script, FlyOff, Default).
    pub script: Option<String>,
    /// The weapon fire bit: bombs (record +0x14) / attack (+0x10 or +0x14) pressed this frame.
    pub fire: Option<Fire>,
    /// A roll point reached: the roll to apply (0x43f2e0).
    pub roll: Option<i16>,
    /// The energy written back when the floor holds it.
    pub energy: Option<f32>,
    /// A+0x62c bit 0: set while flying a run, clear during the between-run hold.
    pub flying: bool,
    /// The module's work is over (bit 7).
    pub done: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fire {
    /// Weapon record +0x14 (live: input bit 0x8).
    Primary,
    /// Weapon record +0x10.
    Secondary,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct BombingRun {
    pub cfg: Config,
    /// Spline parameter +0x9c, current spline +0xd4, the carrot point +0x80.
    pub t: f32,
    pub index: Option<usize>,
    pub carrot: Vec3,
    /// Current speed +0x90 (mph), between-run hold +0xa0, fire timer +0xa8, burst +0xb4, melee timer +0xc4.
    pub speed: f32,
    pub hold: f32,
    pub fire_timer: f32,
    pub burst: f32,
    pub melee_timer: f32,
    pub runs_left: i32,
    pub arrival: Option<usize>,
    pub roll_index: usize,
    /// +0x134 bits: 1 last run (land at the player), 0x10 burst kind, 0x20 arrival selected, 0x40 arrived,
    /// 0x80 done.
    pub last_run: bool,
    pub burst_primary: bool,
    pub arrival_selected: bool,
    pub arrived: bool,
    pub done: bool,
}

fn xz(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}

impl BombingRun {
    pub fn new(cfg: Config) -> Self {
        Self { runs_left: cfg.runs, arrival: cfg.arrival, cfg, ..Default::default() }
    }

    /// 0x4e21c0: start spline `i` at t = 1; unless the arrival already brought the flyer here (bit 0x40), place
    /// it 10 m behind spline(1), facing spline(11) - spline(1).
    fn select(&mut self, i: usize, place: bool, out: &mut Outputs) {
        self.done = false;
        self.index = Some(i);
        self.t = 1.0;
        if self.arrived || !place {
            self.arrived = false;
            return;
        }
        let path = &self.cfg.splines[i];
        let (p0, p1) = (path.point(1.0), path.point(11.0));
        let dir = (p1 - p0).normalize_or(Vec3::Z);
        self.roll_index = 0;
        out.place = Some((p0 - dir * 10.0, dir));
    }

    /// 0x4cf720: t past length - 0.5 and the flyer within 5 m (XZ) of spline(length - 0.1).
    fn finished(&self, flyer: Vec3) -> bool {
        let Some(path) = self.index.map(|i| &self.cfg.splines[i]) else { return false };
        path.length - 0.5 < self.t && xz(path.point(path.length - 0.1) - flyer).length() <= 5.0
    }

    /// 0x4cf530: the carrot P = spline(t); within 50 m (XZ) t advances at speed (mph); the goal is P.
    fn follow(&mut self, inp: &Inputs, out: &mut Outputs) {
        let Some(path) = self.index.map(|i| &self.cfg.splines[i]) else { return };
        self.carrot = path.point(self.t);
        if xz(self.carrot - inp.flyer).length() < 50.0 {
            self.t += inp.dt * self.speed * MPH;
        }
        out.goal = Some((self.carrot, self.speed));
        if let Some(&(at, roll)) = path.rolls.get(self.roll_index) {
            if f32::from(at) <= self.t {
                out.roll = Some(roll);
                self.roll_index += 1;
            }
        }
    }

    /// 0x4cf830: hand over to the melee script; the melee timer, or done when MeleeTime is 0.
    fn land(&mut self, out: &mut Outputs) {
        let s = &self.cfg.melee_script;
        out.script = Some(if s.is_empty() { "Default".into() } else { s.clone() });
        if self.cfg.melee_time > 0.0 {
            self.melee_timer = self.cfg.melee_time;
        } else {
            self.done = true;
        }
    }

    /// One frame of 0x4eb5d0. `rng` = a uniform draw in [0, 1) for the spline choice / bursts (host RNG).
    pub fn tick(&mut self, inp: &Inputs, rng: &mut impl FnMut() -> f32) -> Outputs {
        let mut out = Outputs { flying: true, ..Default::default() };
        if self.done {
            out.done = true;
            return out;
        }
        // 1. Arrival 0x4e2720.
        if let Some(a) = self.arrival {
            if !self.arrival_selected {
                self.select(a, true, &mut out);
                self.arrival_selected = true;
            }
            self.follow(inp, &mut out);
            if self.finished(inp.flyer) {
                self.index = None;
                self.arrival = None;
                self.t = 0.0;
                self.arrival_selected = false;
                self.arrived = true;
            }
        }
        // 2. Runs 0x4e2490.
        if self.arrival.is_none() && self.runs_left >= 0 {
            self.runs(inp, rng, &mut out);
        }
        // 3. Energy floor 0x4cfb00 (outside the melee timer).
        if self.melee_timer <= 0.0 && !self.done {
            let floor = inp.max_energy * self.cfg.force_transform_energy;
            if inp.energy <= floor {
                out.energy = Some(floor);
                if xz(inp.player - inp.flyer).length() < 150.0 {
                    self.land(&mut out);
                    self.hold = 1.0;
                    self.index = None;
                    self.arrival = None;
                    self.runs_left = -1;
                }
            }
        }
        // 4. Melee timer 0x4e2790.
        if self.melee_timer > 0.0 {
            self.melee_timer -= inp.dt;
            if self.melee_timer <= 0.0 || inp.energy < self.cfg.melee_energy_leave {
                let s = &self.cfg.melee_leave_script;
                out.script = Some(if s.is_empty() { "FlyOff".into() } else { s.clone() });
                self.melee_timer = self.melee_timer.min(0.0);
                self.done = true;
            }
        }
        out.done = self.done;
        out
    }

    fn runs(&mut self, inp: &Inputs, rng: &mut impl FnMut() -> f32, out: &mut Outputs) {
        if self.hold > 0.0 {
            // Between runs: hold on the last carrot at speed 1 (0x43f350), not flying.
            out.goal = Some((self.carrot, 1.0));
            self.hold -= inp.dt;
            out.flying = false;
            return;
        }
        if self.index.is_none() {
            let n = self.cfg.splines.len().max(1);
            let i = if self.cfg.use_first { 0 } else { ((rng() * n as f32) as usize).min(n - 1) };
            self.select(i, true, out);
            self.cfg.use_first = false;
            self.runs_left -= 1;
            self.last_run = self.runs_left < 1 && !self.cfg.land_at_end;
            if !self.last_run {
                out.script = Some("DummyAircraft".into());
            }
        }
        if !self.finished(inp.flyer) {
            let to = xz(inp.player - inp.flyer);
            let d = to.length();
            let f = inp.forward.x * to.x + inp.forward.z * to.z;
            let target = if d < 200.0 || f < 0.0 { self.cfg.speed_min } else { self.cfg.speed_max };
            self.speed += (target - self.speed) * (inp.dt * 10.0).clamp(0.0, 1.0);
            if self.cfg.attack_firing {
                self.attack_fire(inp.dt, rng, out);
            } else if !self.last_run && d < 150.0 {
                // Bombs 0x4cf8d0: every 0.5 s while the player is more than 25 m ahead.
                self.fire_timer -= inp.dt;
                if self.fire_timer <= 0.0 && f > 25.0 {
                    out.fire = Some(Fire::Primary);
                    self.fire_timer = 0.5;
                }
            }
            self.follow(inp, out);
            if self.last_run && f < 50.0 {
                self.land(out);
                self.runs_left = -1;
            }
        } else {
            self.hold = 1.0;
            self.index = None;
            if self.cfg.land_at_end {
                self.land(out);
                self.runs_left = -1;
            }
        }
    }

    /// 0x4cfa00: a burst of (1 + r) x burst seconds every (1 + 0.5 r) x period seconds; a burst is one primary
    /// press (r > bias) or the secondary bit held for its length. The shipped runs keep the reset values.
    fn attack_fire(&mut self, dt: f32, rng: &mut impl FnMut() -> f32, out: &mut Outputs) {
        if self.burst <= 0.0 {
            if self.fire_timer > 0.0 {
                self.fire_timer -= dt;
                return;
            }
            self.fire_timer = self.cfg.attack_period * 0.5 * rng() + self.cfg.attack_period;
            self.burst = (rng() + 1.0) * self.cfg.attack_burst;
            self.burst_primary = self.cfg.attack_bias < rng();
            return;
        }
        self.burst -= dt;
        if self.burst_primary {
            self.burst = 0.0;
            out.fire = Some(Fire::Primary);
        } else {
            out.fire = Some(Fire::Secondary);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(len: f32) -> Path {
        Path::new(&[[0.0, 50.0, 0.0], [0.0, 50.0, len]])
    }

    fn cfg(runs: i32) -> Config {
        Config { splines: vec![line(1000.0), line(800.0)], runs, speed_min: 150.0, speed_max: 600.0, use_first: true, melee_script: "Combat".into(), ..Default::default() }
    }

    fn inputs(flyer: Vec3, player: Vec3) -> Inputs {
        Inputs { dt: 1.0 / 60.0, flyer, forward: Vec3::Z, player, energy: 1500.0, max_energy: 1500.0 }
    }

    #[test]
    fn polyline_point_and_clamp() {
        let p = Path::new(&[[0.0, 0.0, 0.0], [3.0, 4.0, 0.0], [3.0, 4.0, 10.0]]);
        assert_eq!(p.length, 15.0);
        assert!((p.point(2.5) - Vec3::new(1.5, 2.0, 0.0)).length() < 1e-5);
        assert!((p.point(10.0) - Vec3::new(3.0, 4.0, 5.0)).length() < 1e-5);
        assert!((p.point(99.0) - Vec3::new(3.0, 4.0, 9.99)).length() < 1e-4);
        assert_eq!(p.point(-1.0), Vec3::ZERO);
    }

    #[test]
    fn first_run_places_bombs_and_switches_speed() {
        let mut b = BombingRun::new(cfg(3));
        let mut rng = || 0.6;
        let player = Vec3::new(0.0, 0.0, 600.0);
        let o = b.tick(&inputs(Vec3::new(0.0, 50.0, 0.0), player), &mut rng);
        // Placed 10 m behind spline(1), facing along it; DummyAircraft while runs remain.
        let (at, dir) = o.place.unwrap();
        assert!((at - Vec3::new(0.0, 50.0, -9.0)).length() < 1e-4 && (dir - Vec3::Z).length() < 1e-5);
        assert_eq!(o.script.as_deref(), Some("DummyAircraft"));
        assert_eq!(b.runs_left, 2);
        // Far and approaching: the speed seeks the max; inside 200 m the min.
        for _ in 0..30 {
            b.tick(&inputs(Vec3::new(0.0, 50.0, 0.0), player), &mut rng);
        }
        assert!(b.speed > 590.0, "{}", b.speed);
        let mut fires = 0;
        for _ in 0..60 {
            let o = b.tick(&inputs(Vec3::new(0.0, 50.0, 480.0), player), &mut rng);
            fires += usize::from(o.fire.is_some());
        }
        assert!(b.speed < 151.0, "{}", b.speed);
        // 120 m away, 120 ahead: a bomb at once, then every 0.5 s.
        assert_eq!(fires, 2);
        // The carrot only moves while the flyer is within 50 m of it.
        let t = b.t;
        b.tick(&inputs(Vec3::new(500.0, 50.0, 480.0), player), &mut rng);
        assert_eq!(b.t, t);
    }

    #[test]
    fn hold_between_runs_then_land_on_the_last() {
        let mut b = BombingRun::new(cfg(2));
        let mut rng = || 0.9;
        let player = Vec3::new(0.0, 0.0, 5000.0);
        b.tick(&inputs(Vec3::ZERO, player), &mut rng);
        // Teleport the flyer onto the end of spline 0: the run finishes -> 1 s hold, not flying.
        b.t = 999.8;
        b.tick(&inputs(Vec3::new(0.0, 50.0, 999.9), player), &mut rng);
        assert_eq!((b.index, b.hold), (None, 1.0));
        let mut held = 0;
        while b.hold > 0.0 {
            held += usize::from(!b.tick(&inputs(Vec3::new(0.0, 50.0, 999.9), player), &mut rng).flying);
        }
        assert!((59..=61).contains(&held), "{held}");
        // The next run: random spline (0.9 -> 1), the last run: no DummyAircraft; lands when the player is less
        // than 50 m ahead.
        let o = b.tick(&inputs(Vec3::ZERO, Vec3::new(0.0, 0.0, 30.0)), &mut rng);
        assert_eq!(b.index, Some(1));
        assert!(b.last_run && o.script.as_deref() == Some("Combat") && b.done, "{o:?}");
    }

    #[test]
    fn melee_timer_then_fly_off() {
        let mut c = cfg(1);
        c.melee_time = 1.0;
        c.melee_energy_leave = 100.0;
        let mut b = BombingRun::new(c);
        let mut rng = || 0.0;
        let o = b.tick(&inputs(Vec3::ZERO, Vec3::new(0.0, 0.0, 30.0)), &mut rng);
        assert_eq!(o.script.as_deref(), Some("Combat"));
        let mut leave = None;
        for k in 0..70 {
            if let Some(s) = b.tick(&inputs(Vec3::ZERO, Vec3::new(0.0, 0.0, 30.0)), &mut rng).script {
                leave = Some((k, s));
                break;
            }
        }
        assert_eq!(leave.map(|(_, s)| s).as_deref(), Some("FlyOff"));
        assert!(b.done);
    }

    #[test]
    fn config_default_is_the_module_reset() {
        let c = Config::default();
        assert_eq!((c.speed_min, c.speed_max, c.runs, c.arrival, c.use_first), (75.0, 150.0, -1, None, true));
        assert_eq!((c.attack_period, c.attack_burst, c.attack_bias), (2.0, 0.5, 0.6));
    }

    /// The shipped AttackFiringMode runs (Megatron / Blackout arrivals) keep the reset parameters: with r = 0.5 a
    /// burst lasts 0.75 s (46 frames of the secondary bit, as 0.6 >= r: 45 f32 steps of 1/60 leave a
    /// small remainder above 0) and the next starts 2.5 s later.
    #[test]
    fn attack_firing_with_reset_parameters_fires_bursts() {
        let mut c = cfg(3);
        c.attack_firing = true;
        let mut b = BombingRun::new(c);
        let mut rng = || 0.5;
        let fires: Vec<Option<Fire>> =
            (0..300).map(|_| b.tick(&inputs(Vec3::new(0.0, 50.0, 10.0), Vec3::new(0.0, 0.0, 120.0)), &mut rng).fire).collect();
        assert!(fires.iter().all(|f| *f != Some(Fire::Primary)));
        let secondary: Vec<usize> = fires.iter().enumerate().filter(|(_, f)| **f == Some(Fire::Secondary)).map(|(i, _)| i).collect();
        assert_eq!(secondary.len(), 92, "two bursts of 46 frames in 5 s");
        let mut c = cfg(3);
        c.attack_firing = true;
        let mut b = BombingRun::new(c);
        let mut rng = || 0.9;
        let primary = (0..300)
            .filter(|_| b.tick(&inputs(Vec3::new(0.0, 50.0, 10.0), Vec3::new(0.0, 0.0, 120.0)), &mut rng).fire == Some(Fire::Primary))
            .count();
        assert!(primary >= 1 && primary <= 3, "one primary press per burst ({primary})");
    }
}
