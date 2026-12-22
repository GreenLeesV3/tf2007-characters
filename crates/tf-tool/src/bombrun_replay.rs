//! `bombrun-replay <capture.jsonl> [choices] [level]`: closed-loop replay of a live CreatureBombingRun
//! (research/scripts/live_bombrun.py capture) through tf_core::bombing_run + tf_core::flight::scripted_follow at
//! the fixed 60 Hz tick, on the live player positions (by game clock), with the level's spline.dat. The module
//! settings are auto6chap1.scp's CreateBR (Spline BR1..BR4, NumRuns 3, UseFirstSpline, SpeedValueMin 150 /
//! Max 600, MeleeScript Combat). `choices` (e.g. "3,2") are the splines the live random draws picked after the
//! first. Prints per run: live vs port duration, the distance where the goal speed left 600 mph, the bomb
//! distances, the position error over the run (time-aligned at each run's start), and the landing.
use anyhow::{Context, Result, anyhow};
use tf_core::glam::Vec3;
use tf_core::bombing_run::{BombingRun, Config, Inputs, Path};
use tf_core::flight::{AirState, ScriptedGoal, scripted_follow};
use tf_source::GameSource;

struct Live {
    now: f32,
    player: Vec3,
    pos: Option<Vec3>,
    mph: f32,
    fire: bool,
    state: u32,
}

fn v3(v: &serde_json::Value) -> Option<Vec3> {
    let a = v.as_array()?;
    Some(Vec3::new(a.first()?.as_f64()? as f32, a.get(1)?.as_f64()? as f32, a.get(2)?.as_f64()? as f32))
}

fn load(path: &str) -> Result<Vec<Live>> {
    let text = std::fs::read_to_string(path).with_context(|| path.to_string())?;
    let mut out = Vec::new();
    for line in text.lines() {
        let j: serde_json::Value = serde_json::from_str(line)?;
        let Some(a) = j["ai"].as_array().and_then(|a| a.first()) else { continue };
        let (Some(now), Some(player)) = (j["now"].as_f64(), v3(&j["player"])) else { continue };
        out.push(Live {
            now: now as f32,
            player,
            pos: v3(&a["pos"]),
            mph: a["goal_mph"].as_f64().unwrap_or(0.0) as f32,
            fire: a["in680"].as_u64().unwrap_or(0) != 0,
            state: a["state"].as_u64().unwrap_or(0) as u32,
        });
    }
    Ok(out)
}

/// Live runs: [start, end) sample ranges with an air object.
fn live_runs(rows: &[Live]) -> Vec<(usize, usize)> {
    let mut runs = Vec::new();
    let mut start = None;
    for (i, r) in rows.iter().enumerate() {
        let air = r.pos.is_some() && r.state == 0xe;
        match (air, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                runs.push((s, i));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(s) = start {
        runs.push((s, rows.len()));
    }
    runs
}

fn player_at(rows: &[Live], now: f32) -> Vec3 {
    rows.iter().rev().find(|r| r.now <= now).or(rows.first()).map_or(Vec3::ZERO, |r| r.player)
}

pub fn run(source: &GameSource, capture: &str, choices: &str, level: &str) -> Result<()> {
    let data = source.read(&format!("levels\\{level}\\spline.dat"))?;
    let splines = tf_formats::spline_dat::parse(&data).map_err(|e| anyhow!(e))?;
    let names = ["A6C1BR1", "A6C1BR2", "A6C1BR3", "A6C1BR4"];
    let paths = names
        .iter()
        .map(|n| tf_formats::spline_dat::find(&splines, n).map(|s| Path::new(&s.points)).ok_or_else(|| anyhow!("spline {n} missing")))
        .collect::<Result<Vec<_>>>()?;
    let rows = load(capture)?;
    let runs = live_runs(&rows);
    println!("live runs (samples with the air object, state 0xe): {}", runs.len());
    let picks: Vec<usize> = choices.split(',').filter_map(|c| c.trim().parse().ok()).collect();
    let mut draws = picks.iter().map(|&i| (i as f32 + 0.5) / names.len() as f32).collect::<Vec<_>>().into_iter();
    let mut rng = move || draws.next().unwrap_or(0.0);
    let cfg = Config { splines: paths, runs: 3, speed_min: 150.0, speed_max: 600.0, use_first: true, melee_script: "Combat".into(), ..Default::default() };
    let mut module = BombingRun::new(cfg);
    let dt = 1.0 / 60.0f32;
    // The sim clock starts so that the first placement coincides with the first live air sample minus the time
    // the live jet had flown from the placement point to its first sampled position.
    let Some(&(s0, _)) = runs.first() else { return Err(anyhow!("no live run")) };
    let mut now = rows[s0].now;
    let mut air: Option<AirState> = None;
    // Per run: (start now, end now, mph-switch distance, bomb distances, positions (dt since start, pos)).
    #[derive(Default)]
    struct Run {
        start: f32,
        end: Option<f32>,
        switch: Option<f32>,
        bombs: Vec<f32>,
        path: Vec<(f32, Vec3)>,
    }
    let mut sim: Vec<Run> = Vec::new();
    let mut landed = None;
    let end_now = rows.last().map_or(now, |r| r.now);
    let mut last_mph = 0.0;
    while now < end_now {
        let player = player_at(&rows, now);
        let flyer = air.map_or(Vec3::ZERO, |a| a.position);
        let forward = air.map_or(Vec3::Z, |a| a.heading);
        let out = module.tick(&Inputs { dt, flyer, forward, player, energy: 1500.0, max_energy: 1500.0 }, &mut rng);
        if let Some((at, dir)) = out.place {
            if let Some(r) = sim.last_mut() {
                r.end.get_or_insert(now);
            }
            air = Some(AirState::from_native(at, Vec3::ZERO, dir.with_y(0.0).normalize_or(Vec3::Z), 0.0, at.y));
            sim.push(Run { start: now, ..Default::default() });
            last_mph = 0.0;
        }
        if !out.flying {
            if let Some(r) = sim.last_mut() {
                r.end.get_or_insert(now);
            }
        }
        if let (Some(a), Some((goal, mph))) = (air.as_mut(), out.goal) {
            a.scripted = Some(ScriptedGoal { goal, arrival: player, speed_mph: mph, height_offset: 0.0, climb: 0.0, look_bias: 0.0 });
            scripted_follow(a, &ScriptedGoal { goal, arrival: player, speed_mph: mph, height_offset: 0.0, climb: 0.0, look_bias: 0.0 }, dt);
            let d = (player - a.position).with_y(0.0).length();
            if let Some(r) = sim.last_mut() {
                if last_mph > 599.0 && mph <= 599.0 && r.switch.is_none() {
                    r.switch = Some(d);
                }
                if out.fire.is_some() {
                    r.bombs.push(d);
                }
                r.path.push((now - r.start, a.position));
            }
            last_mph = mph;
        }
        if out.script.as_deref() == Some("Combat") && landed.is_none() {
            landed = Some((now, air.map_or(Vec3::ZERO, |a| a.position)));
            if let Some(r) = sim.last_mut() {
                r.end.get_or_insert(now);
            }
        }
        now += dt;
    }
    for (k, &(s, e)) in runs.iter().enumerate() {
        let live = &rows[s..e];
        let t0 = live[0].now;
        let dur = live.last().map_or(0.0, |r| r.now) - t0;
        let mut switch = None;
        let mut bombs = Vec::new();
        for w in live.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            let d = b.pos.map_or(0.0, |p| (b.player - p).with_y(0.0).length());
            if a.mph > 599.0 && b.mph <= 599.0 && switch.is_none() {
                switch = Some(d);
            }
            if b.fire && !a.fire {
                bombs.push(d);
            }
        }
        let Some(r) = sim.get(k) else {
            println!("run {k}: live {dur:.2} s, no port run");
            continue;
        };
        let pdur = r.end.unwrap_or(now) - r.start;
        // Position error, aligned at the run starts (live: first sample; port: placement + the live lead).
        let lead = {
            let first = live[0].pos.unwrap_or(Vec3::ZERO);
            // Within the first 3 s of the port run (the paths cross themselves later).
            r.path.iter().filter(|p| p.0 < 3.0).min_by(|a, b| a.1.distance(first).total_cmp(&b.1.distance(first))).map_or(0.0, |p| p.0)
        };
        // Spatial deviation: each live position to the nearest point the port flew in this run (timing is
        // compared by the run durations; the capture may start inside the first run).
        let _ = lead;
        let mut errs: Vec<f32> = live
            .iter()
            .filter_map(|l| {
                let q = l.pos?;
                r.path.iter().map(|p| p.1.distance(q)).min_by(f32::total_cmp)
            })
            .collect();
        errs.sort_by(f32::total_cmp);
        let med = errs.get(errs.len() / 2).copied().unwrap_or(f32::NAN);
        let p90 = errs.get(errs.len() * 9 / 10).copied().unwrap_or(f32::NAN);
        println!(
            "run {k}: duration live {dur:.2} s (from its first sample; lead {lead:.2} s) / port {pdur:.2} s; 600 mph left at live {} / port {} m; bombs live {:?} / port {:?} m; path deviation median {med:.1} m, p90 {p90:.1} m",
            switch.map_or("-".into(), |d| format!("{d:.0}")),
            r.switch.map_or("-".into(), |d| format!("{d:.0}")),
            bombs.iter().map(|d| d.round()).collect::<Vec<_>>(),
            r.bombs.iter().map(|d| d.round()).collect::<Vec<_>>(),
        );
    }
    let live_land = rows.iter().find(|r| r.state == 6).map(|r| (r.now, r.pos.unwrap_or(Vec3::ZERO)));
    println!("landing: live {:?} / port {:?}", live_land.map(|(t, p)| (t, p.round())), landed.map(|(t, p)| (t, p.round())));
    Ok(())
}
