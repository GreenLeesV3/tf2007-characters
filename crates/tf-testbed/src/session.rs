//! Session replay (research/notes/session-replay.md): plays a recorded play session of the original game
//! (research/scripts/frida_session.js -> session_record.py decode -> session.jsonl) through the port, frame for
//! frame, on a real level's collision (`TF_LEVEL=demotranquility`), and writes the port's state per tick for the
//! offline comparison (research/scripts/session_compare.py).
//!
//! Recording point: the end of native frame N. Its row holds the finished state of frame N, the pad record
//! frame N acted on (the transform press and state 6 share a row; the run stick and the first turn too) and
//! the dt frame N+1 will step with (clip time advances by 30 dt of the previous row through slow motion,
//! session suburbs1 rows 11342-11362) [Observed]. So the port tick reproducing row N is fed row N's pad record
//! and row N-1's dt.
//!
//! - Input: the native game pad record (held word +0x70, sticks +0x20 / +0x24 / +0x38 / +0x3c), post-chain, set
//!   as `Pad::synthetic` before pad::update; `TF_SESSION_KBM=1` marks a keyboard + mouse session (camera rule).
//! - Time: each tick's game step is the recorded native dt (after the game's 0.05 s cap and slow-motion
//!   override), so the port's own slow motion is bypassed while replaying (tick.rs game_clock).
//! - Start: `TF_SESSION_START=<row>` or the first row of the longest still stretch (player at rest, neutral
//!   pad, 30 frames) in the first minute. The player is placed at that row's capsule centre and heading; the
//!   camera rig is rebuilt behind it.
//! - `TF_SESSION_ROWS=<n>` limits the replay; `TF_SESSION_RESYNC=<seconds>` re-places the player (position,
//!   heading, stopped motion) at the live row every so many seconds when both are in the same native state, so
//!   later stretches are judged from a common start [LAB].
//!
//! Not replayed (no host in the lab): enemies, props, destructible buildings, scripts. The comparison flags the
//! stretches where the live player was hit, held a prop or locked a target.
use tf_bevy::actor::Control;
use bevy::prelude::*;
use std::io::Write;

/// The lab's centre-to-foot offset for the placement (BumbleBee's TERRINFO, as level.rs).
const FOOT: f32 = 2.30375;
/// Harness ticks before the replay: play mode at 60 / 61 (Tab), placement at 62, settle to 70.
const BEGIN: u32 = 70;

#[derive(Clone, Debug, Default)]
pub struct Pad {
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
    pub held: u32,
}

#[derive(Clone, Debug, Default)]
pub struct Row {
    pub index: usize,
    pub dt: f32,
    pub pad: Pad,
    pub actor: u32,
    pub state: u32,
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub heading: u16,
    pub caller: u32,
    /// Render camera eye (game frame), when recorded.
    pub eye: Option<[f32; 3]>,
}

impl Row {
    fn from_json(v: &serde_json::Value) -> Result<Self, String> {
        let f = |v: &serde_json::Value, k: &str| v.get(k).and_then(|x| x.as_f64()).map(|x| x as f32);
        let u = |v: &serde_json::Value, k: &str| v.get(k).and_then(|x| x.as_u64());
        let v3 = |k: &str| -> [f32; 3] {
            v.get(k).and_then(|x| x.as_array()).map_or([0.0; 3], |a| [0, 1, 2].map(|i| a.get(i).and_then(|x| x.as_f64()).unwrap_or(0.0) as f32))
        };
        let pad = v.get("pad").ok_or("no pad")?;
        Ok(Row {
            index: u(v, "index").ok_or("no index")? as usize,
            dt: f(v, "dt").ok_or("no dt")?,
            pad: Pad {
                lx: f(pad, "lx").unwrap_or(0.0),
                ly: f(pad, "ly").unwrap_or(0.0),
                rx: f(pad, "rx").unwrap_or(0.0),
                ry: f(pad, "ry").unwrap_or(0.0),
                held: u(pad, "held").unwrap_or(0) as u32,
            },
            actor: u(v, "actor").unwrap_or(0) as u32,
            state: u(v, "state").unwrap_or(0) as u32,
            pos: v3("pos"),
            vel: v3("vel"),
            heading: u(v, "heading").unwrap_or(0) as u16,
            caller: u(v, "caller").unwrap_or(0) as u32,
            eye: v.get("eye").and_then(|x| x.as_array()).filter(|a| a.len() == 3).map(|a| [0, 1, 2].map(|i| a[i].as_f64().unwrap_or(0.0) as f32)),
        })
    }
}

#[derive(Resource, Default)]
pub struct Session {
    /// The recorded rows of the stretch, every frame function included.
    pub rows: Vec<Row>,
    /// The rows a port tick reproduces: frames of the gameplay frame function (the start row's caller), after
    /// the first. A pause menu or loading frame runs another frame function and no simulation [INFERRED], so it
    /// is skipped; each target is fed the row just before it (the end of the previous native frame, whatever
    /// ran it).
    pub targets: Vec<usize>,
    /// Next target (tick j reproduces targets[j - 1]).
    pub pos: usize,
    pub tick: u32,
    pub kbm: bool,
    pub resync: Option<f32>,
    since_resync: f32,
    pub resyncs: u32,
    out: Option<std::io::BufWriter<std::fs::File>>,
    pub error: Option<String>,
    pub done: bool,
    /// The dt this tick runs with (set by `feed`'s peek in game_clock).
    pub dt: Option<f32>,
}

impl Session {
    pub fn active(&self) -> bool {
        !self.targets.is_empty() && !self.done
    }

    /// The row before the current target: its dt is the step of the current tick.
    fn input(&self) -> Option<&Row> {
        let t = *self.targets.get(self.pos)?;
        self.rows.get(t - 1)
    }

    /// The row the current tick should reproduce.
    fn target(&self) -> Option<&Row> {
        self.rows.get(*self.targets.get(self.pos)?)
    }

    /// The dt of the current tick (FixedFirst, before `feed` advances), once the replay runs.
    pub fn peek_dt(&self) -> Option<f32> {
        (self.active() && self.tick >= BEGIN).then(|| self.input().map(|r| r.dt)).flatten()
    }

    pub fn load(output: &std::path::Path) -> Self {
        let Ok(path) = std::env::var("TF_SESSION") else { return Self::default() };
        let mut s = Self { kbm: std::env::var("TF_SESSION_KBM").is_ok_and(|v| v == "1"), ..Self::default() };
        s.resync = std::env::var("TF_SESSION_RESYNC").ok().and_then(|v| v.parse::<f32>().ok()).filter(|v| *v > 0.0);
        let text = match std::fs::read_to_string(&path) {
            Ok(t) => t,
            Err(e) => {
                s.error = Some(format!("{path}: {e}"));
                return s;
            }
        };
        let mut all = Vec::new();
        for (n, line) in text.lines().enumerate() {
            match serde_json::from_str::<serde_json::Value>(line).map_err(|e| e.to_string()).and_then(|v| Row::from_json(&v)) {
                Ok(r) => all.push(r),
                Err(e) => {
                    s.error = Some(format!("{path} line {}: {e}", n + 1));
                    return s;
                }
            }
        }
        let start = std::env::var("TF_SESSION_START").ok().and_then(|v| v.parse::<usize>().ok()).or_else(|| still_start(&all));
        let Some(start) = start.and_then(|i| all.iter().position(|r| r.index >= i)) else {
            s.error = Some("no start row (TF_SESSION_START or a still stretch)".into());
            return s;
        };
        // One contiguous stretch with the player present.
        let mut rows: Vec<Row> = all[start..].iter().take_while(|r| r.actor != 0).cloned().collect();
        if let Some(n) = std::env::var("TF_SESSION_ROWS").ok().and_then(|v| v.parse::<usize>().ok()) {
            rows.truncate(n + 1);
        }
        let game = rows.first().map_or(0, |r| r.caller);
        s.targets = (1..rows.len()).filter(|&i| rows[i].caller == game).collect();
        s.rows = rows;
        match std::fs::File::create(output.join("session-replay.jsonl")) {
            Ok(f) => s.out = Some(std::io::BufWriter::new(f)),
            Err(e) => s.error = Some(format!("session-replay.jsonl: {e}")),
        }
        s
    }
}

/// The last row of the first stretch of 30 or more rows at rest with a neutral pad.
fn still_start(rows: &[Row]) -> Option<usize> {
    // Placed (not the loading frames at the origin), neutral pad, at rest: the live idle player still reads a
    // small residual velocity (about 0.056 m/s at The Suburbs start), so the bound is 0.1 m/s. The level's intro
    // camera sweeps while the player waits, so the start is the last still row before the first input (the
    // camera has settled by then).
    // Gameplay frames only: the frame function that ran the most frames with the player present (loading frames
    // run another one and can hold a placeholder position).
    let mut counts = std::collections::HashMap::new();
    for r in rows.iter().filter(|r| r.actor != 0) {
        *counts.entry(r.caller).or_insert(0usize) += 1;
    }
    let game = counts.into_iter().max_by_key(|&(_, n)| n).map(|(c, _)| c)?;
    let still = |r: &Row| {
        r.actor != 0 && r.caller == game && Vec3::from(r.pos).length() > 1.0 && r.pad.held == 0 && r.pad.lx == 0.0 && r.pad.ly == 0.0 && r.pad.rx == 0.0 && r.pad.ry == 0.0 && Vec3::from(r.vel).length() < 0.1
    };
    let mut run = 0;
    for (i, r) in rows.iter().enumerate() {
        if still(r) {
            run += 1;
        } else if run >= 30 {
            return Some(rows[i - 1].index);
        } else {
            run = 0;
        }
    }
    (run >= 30).then(|| rows.last().map(|r| r.index)).flatten()
}

/// Native capsule centre -> lab foot; native heading units -> lab units (facing (-sin h, -cos h) natively,
/// lab z mirrored).
fn lab_foot(p: [f32; 3]) -> Vec3 {
    Vec3::new(p[0], p[1] - FOOT, -p[2])
}

fn lab_heading(h: u16) -> u16 {
    0u16.wrapping_sub(h)
}

fn place(actor: &mut Control, camera_rig: &mut super::camera::CameraRig, r: &Row) {
    actor.teleport = Some(lab_foot(r.pos));
    let u = lab_heading(r.heading);
    actor.heading_units = u;
    actor.target_heading_units = u;
    actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
    camera_rig.robot = None;
}

/// FixedUpdate (with the scenario driver): play mode, placement, resync.
pub fn setup(
    mut session: ResMut<Session>,
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mut actor: ResMut<Control>,
    mut camera_rig: ResMut<super::camera::CameraRig>,
) {
    if session.rows.is_empty() && session.error.is_none() {
        return;
    }
    session.tick += 1;
    if session.rows.is_empty() {
        return;
    }
    let t = session.tick;
    if t == 60 {
        keys.press(KeyCode::Tab);
    }
    if t == 61 {
        keys.release(KeyCode::Tab);
    }
    if t == 62 {
        let r = session.rows[0].clone();
        place(&mut actor, &mut camera_rig, &r);
    }
    // The rig is rebuilt behind the player by the next camera tick; turn it to the recorded view: the horizontal
    // direction from the live eye to the player (the eye sits on the line through the focus and the look point).
    if (63..=BEGIN).contains(&t) {
        let r = &session.rows[0];
        if let (Some(eye), Some(rig)) = (r.eye, camera_rig.robot.as_mut()) {
            let d = lab_foot(r.pos) - Vec3::new(eye[0], eye[1], -eye[2]);
            if d.x.abs() + d.z.abs() > 1e-3 {
                rig.face(d.x.atan2(d.z) * (65536.0 / std::f32::consts::TAU));
            }
        }
    }
    if t > BEGIN && session.active() {
        if let Some(every) = session.resync {
            session.since_resync += session.dt.unwrap_or(0.0);
            if session.since_resync >= every {
                // The previous tick's result row (the state this tick starts from).
                let r = session.pos.checked_sub(1).and_then(|k| session.targets.get(k)).and_then(|&i| session.rows.get(i)).cloned();
                if let Some(r) = r.filter(|r| r.state == u32::from(super::actor::native_state(&actor))) {
                    actor.teleport = Some(lab_foot(r.pos));
                    let u = lab_heading(r.heading);
                    actor.heading_units = u;
                    actor.target_heading_units = u;
                    actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
                    session.resyncs += 1;
                    session.since_resync = 0.0;
                }
            }
        }
    }
}

/// FixedPreUpdate, before pad::update: this tick's native pad record.
pub fn feed(mut session: ResMut<Session>, mut pad: ResMut<super::pad::Pad>) {
    if !session.active() || session.tick < BEGIN {
        return;
    }
    let (Some(t), Some(dt)) = (session.target().cloned(), session.input().map(|r| r.dt)) else {
        session.done = true;
        pad.synthetic = Some((0, Vec2::ZERO, Vec2::ZERO));
        return;
    };
    pad.synthetic = Some(((t.pad.held & 0xffff) as u16, Vec2::new(t.pad.lx, t.pad.ly), Vec2::new(t.pad.rx, t.pad.ry)));
    pad.kbm = session.kbm;
    session.dt = Some(dt);
}

/// FixedLast: the port's state after this tick, paired with the live row it should match.
pub fn record(
    mut session: ResMut<Session>,
    actor: Res<Control>,
    preview: Res<super::character::Preview>,
    camera_rig: Res<super::camera::CameraRig>,
    mut exit: MessageWriter<AppExit>,
) {
    if session.rows.is_empty() {
        if let Some(e) = session.error.clone().filter(|_| !session.done) {
            session.done = true;
            println!("SESSION passed=false error={e}");
            exit.write(AppExit::error());
        }
        return;
    }
    if session.tick <= BEGIN || session.out.is_none() || session.done {
        return;
    }
    let target = session.target().cloned();
    let live = target.as_ref().map(|r| r.index);
    let input = target.as_ref().map(|r| r.pad.held);
    session.pos += 1;
    let rig = if actor.car.is_some() || actor.flight.is_some() { camera_rig.vehicle.as_ref().or(camera_rig.robot.as_ref()) } else { camera_rig.robot.as_ref() };
    let row = serde_json::json!({
        "tick": session.tick - BEGIN,
        "live": live,
        "dt": session.dt,
        "held": input,
        "state": super::actor::native_state(&actor),
        "phase": actor.phase,
        "vehicle": actor.car.is_some() || actor.flight.is_some(),
        "pos": actor.position.to_array(),
        "vel": actor.motion.velocity.to_array(),
        "heading": actor.heading_units,
        "clip": preview.clip_name,
        "progress": preview.frame_ratio,
        "health": actor.victim.as_ref().map(|v| v.health),
        "eye": rig.map(|r| r.eye.to_array()),
        "look": rig.map(|r| r.look.to_array()),
        "resyncs": session.resyncs,
        "car_speed": actor.car.as_ref().map(|c| c.car.speed),
        // The car runs in the game's own frame: root translation / forward row and +0xc0 velocity compare with
        // the live rigid matrix and car record directly.
        "car_pos": actor.car.as_ref().map(|c| [c.car.root[12], c.car.root[13], c.car.root[14]]),
        "car_fwd": actor.car.as_ref().map(|c| [c.car.root[8], c.car.root[9], c.car.root[10]]),
        "car_vel": actor.car.as_ref().map(|c| c.car.velocity),
        "nitro_used": actor.car.as_ref().map(|c| c.nitro.used),
        "nitro_cooldown": actor.car.as_ref().map(|c| c.nitro.cooldown),
    });
    let finished = session.pos >= session.targets.len();
    if let Some(out) = session.out.as_mut() {
        let _ = writeln!(out, "{row}");
        if finished {
            let _ = out.flush();
        }
    }
    if finished {
        session.done = true;
        println!("SESSION passed=true ticks={} rows={} targets={} resyncs={}", session.tick - BEGIN, session.rows.len(), session.targets.len(), session.resyncs);
        exit.write(AppExit::Success);
    }
}

/// The state dump entry.
pub fn dump(session: &Session) -> serde_json::Value {
    serde_json::json!({"rows": session.rows.len(), "targets": session.targets.len(), "pos": session.pos, "tick": session.tick, "kbm": session.kbm, "resyncs": session.resyncs, "error": session.error, "done": session.done})
}

/// Export (`TF_SESSION_EXPORT=<path>`, from harness tick `TF_SESSION_EXPORT_FROM`, default 120): any lab run
/// writes its own play as a session.jsonl in the recorder's format (game frame: z mirrored back, centre =
/// foot + 2.30375, heading negated), so replaying it with `--autotest session` must reproduce the run. This is
/// the pipeline's self-check (conversions, row-to-tick pairing, comparison script) without the game.
#[derive(Resource, Default)]
pub struct Export {
    out: Option<std::io::BufWriter<std::fs::File>>,
    from: u32,
    tick: u32,
    index: usize,
    pending: Option<serde_json::Value>,
}

impl Export {
    pub fn load() -> Self {
        let Ok(path) = std::env::var("TF_SESSION_EXPORT") else { return Self::default() };
        let from = std::env::var("TF_SESSION_EXPORT_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(BEGIN);
        let out = std::fs::File::create(&path).map(std::io::BufWriter::new).map_err(|e| eprintln!("TF_SESSION_EXPORT {path}: {e}")).ok();
        Self { out, from, ..Self::default() }
    }
}

/// FixedUpdate: the replay's placement at harness tick 62 (motion stopped, the rig rebuilt behind), so an
/// exported run from tick 70 starts from the state a replay of it starts from.
pub fn export_place(ex: Res<Export>, mut actor: ResMut<Control>, mut camera_rig: ResMut<super::camera::CameraRig>) {
    if ex.out.is_some() && ex.tick + 1 == 62 {
        let at = actor.position;
        actor.teleport = Some(at);
        camera_rig.robot = None;
    }
}

/// FixedLast: complete last tick's row with this tick's dt (the dt the game computes at the end of a frame is
/// the next frame's), then keep this tick's state and pad record as the next pending row.
pub fn export(
    mut ex: ResMut<Export>,
    time: Res<Time>,
    pad: Res<super::pad::Pad>,
    actor: Res<Control>,
    preview: Res<super::character::Preview>,
    camera_rig: Res<super::camera::CameraRig>,
) {
    if ex.out.is_none() {
        return;
    }
    ex.tick += 1;
    if ex.tick < ex.from {
        return;
    }
    let pad_json = serde_json::json!({"lx": pad.left.x, "ly": pad.left.y, "rx": pad.right.x, "ry": pad.right.y, "held": pad.held, "press": pad.press, "flags": 0});
    if let Some(mut row) = ex.pending.take() {
        row["dt"] = time.delta_secs().into();
        if let Some(out) = ex.out.as_mut() {
            let _ = writeln!(out, "{row}");
            let _ = out.flush();
        }
    }
    let p = actor.position;
    let v = actor.motion.velocity;
    let vehicle = actor.car.is_some() || actor.flight.is_some();
    let rig = if vehicle { camera_rig.vehicle.as_ref().or(camera_rig.robot.as_ref()) } else { camera_rig.robot.as_ref() };
    let index = ex.index;
    ex.index += 1;
    ex.pending = Some(serde_json::json!({
        "pad": pad_json,
        "index": index, "frame": ex.tick, "caller": 1, "actor": 1, "ok": true, "exported": true,
        "state": super::actor::native_state(&actor),
        "form": if vehicle { 0x40000 } else { 0 },
        "pos": [p.x, p.y + FOOT, -p.z],
        "vel": [v.x, v.y, -v.z],
        "heading": lab_heading(actor.heading_units),
        "clip_name": preview.clip_name,
        "progress": preview.frame_ratio,
        "health": actor.victim.as_ref().map(|v| v.health),
        "eye": rig.map(|r| [r.eye.x, r.eye.y, -r.eye.z]),
        "vehicle_obj": u32::from(actor.car.is_some()),
        "car_speed": actor.car.as_ref().map_or(0.0, |c| c.car.speed),
        "car_pos": actor.car.as_ref().map_or([0.0; 3], |c| [c.car.root[12], c.car.root[13], c.car.root[14]]),
        "car_fwd": actor.car.as_ref().map_or([0.0; 3], |c| [c.car.root[8], c.car.root[9], c.car.root[10]]),
        "car_vel": actor.car.as_ref().map_or([0.0; 3], |c| c.car.velocity),
        "nitro_used": actor.car.as_ref().map_or(0.0, |c| c.nitro.used),
        "nitro_cooldown": actor.car.as_ref().map_or(0.0, |c| c.nitro.cooldown),
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(index: usize, held: u32, vel: f32) -> Row {
        Row { index, dt: 1.0 / 60.0, pad: Pad { held, ..Pad::default() }, actor: 1, pos: [10.0, 2.0, 3.0], vel: [vel, 0.0, 0.0], ..Row::default() }
    }

    #[test]
    fn heading_and_position_conversions() {
        // Native facing -(sin h, cos h) in the game frame is lab facing (sin u, cos u) with z mirrored: u = -h.
        for h in [0u16, 0x1234, 0x4000, 0x8000, 0xfff0] {
            let n = -Vec3::new((f32::from(h) * std::f32::consts::TAU / 65536.0).sin(), 0.0, (f32::from(h) * std::f32::consts::TAU / 65536.0).cos());
            let u = f32::from(lab_heading(h)) * std::f32::consts::TAU / 65536.0;
            assert!((Vec3::new(u.sin(), 0.0, u.cos()) - Vec3::new(n.x, 0.0, -n.z)).length() < 1e-4, "{h:#x}");
        }
        assert_eq!(lab_foot([1.0, 5.0, 3.0]), Vec3::new(1.0, 5.0 - FOOT, -3.0));
    }

    #[test]
    fn still_start_is_the_last_quiet_row_before_input() {
        let mut rows: Vec<Row> = (0..100).map(|i| row(i, 0, 0.05)).collect();
        rows[0].pos = [0.0; 3]; // loading frame at the origin
        rows[1].caller = 7; // another frame function
        rows[2].caller = 7;
        rows[10].pad.held = 0x40;
        rows[45].vel = [1.0, 0.0, 0.0];
        assert_eq!(still_start(&rows), Some(44));
        rows[20].pad.ly = 0.5;
        assert_eq!(still_start(&rows), Some(99));
        rows[60].pad.rx = 0.2;
        assert_eq!(still_start(&rows), Some(99), "61..99 is still 39 rows");
        rows[80].pad.rx = 0.2;
        assert_eq!(still_start(&rows), None);
    }

    #[test]
    fn row_parses_recorder_json() {
        let v = serde_json::json!({"index": 7, "frame": 9, "dt": 0.0166, "pad": {"lx": 0.5, "ly": -1.0, "rx": 0.0, "ry": 0.25, "held": 64}, "actor": 1, "state": 4, "pos": [1.0, 2.0, 3.0], "vel": [0.0, 0.0, 0.0], "heading": 1000, "caller": 5334176, "eye": [4.0, 5.0, 6.0]});
        let r = Row::from_json(&v).unwrap();
        assert_eq!((r.index, r.pad.held, r.state, r.heading, r.caller), (7, 64, 4, 1000, 5334176));
        assert_eq!(r.eye, Some([4.0, 5.0, 6.0]));
        assert!(Row::from_json(&serde_json::json!({"index": 1})).is_err());
    }
}

/// FixedFirst, before the game clock: a replay runs each tick on the recorded native dt.
pub fn force_dt(session: Res<Session>, mut forced: ResMut<tf_bevy::tick::TickOverride>) {
    forced.0 = session.peek_dt();
}
