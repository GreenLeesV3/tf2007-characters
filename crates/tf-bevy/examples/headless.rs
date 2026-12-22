//! A character without a window or a GPU: walks, jumps, hits and shoots a host target, climbs a host wall and
//! drives, checking what a host game reads back.
//!   cargo run --offline -p tf-bevy --example headless [character ...]
use bevy::prelude::{Quat, Transform, Vec2, Vec3};
use std::time::Instant;
use tf_bevy::Game;
use tf_bevy::host::{HitKind, Target, Triangle, class, flat_ground};
use tf_bevy::pad::bit;
use tf_bevy::session::{Body, Config, Session};

const FRAME: f32 = 1.0 / 60.0;

fn quad(a: Vec3, b: Vec3, c: Vec3, d: Vec3, class: u8) -> [Triangle; 2] {
    [Triangle { vertices: [a, b, c], class }, Triangle { vertices: [a, c, d], class }]
}

/// A solid box, faces out.
fn block(lo: Vec3, hi: Vec3, class: u8) -> Vec<Triangle> {
    let p = |x: bool, y: bool, z: bool| Vec3::new(if x { hi.x } else { lo.x }, if y { hi.y } else { lo.y }, if z { hi.z } else { lo.z });
    let (o, i) = (false, true);
    [
        quad(p(o, i, o), p(o, i, i), p(i, i, i), p(i, i, o), class),
        quad(p(o, o, i), p(i, o, i), p(i, i, i), p(o, i, i), class),
        quad(p(i, o, o), p(o, o, o), p(o, i, o), p(i, i, o), class),
        quad(p(i, o, i), p(i, o, o), p(i, i, o), p(i, i, i), class),
        quad(p(o, o, o), p(o, o, i), p(o, i, i), p(o, i, o), class),
    ]
    .concat()
}

struct Run {
    s: Session,
    failed: u32,
}

impl Run {
    fn hold(&mut self, seconds: f32, buttons: u16, left: Vec2) {
        self.s.set_input(buttons, left, Vec2::ZERO);
        for _ in 0..(seconds / FRAME).round() as u32 {
            self.s.advance(FRAME);
        }
    }
    /// A button tap with the stick held.
    fn tap(&mut self, buttons: u16, left: Vec2) {
        self.hold(0.1, buttons, left);
        self.hold(0.05, 0, left);
    }
    fn check(&mut self, what: &str, ok: bool, seen: impl std::fmt::Debug) {
        println!("  {} {what}: {seen:?}", if ok { "ok  " } else { "FAIL" });
        self.failed += u32::from(!ok);
    }
}

/// Looking along +Z from behind the start.
fn view() -> Transform {
    Transform::from_xyz(0.0, 6.0, -14.0).with_rotation(Quat::from_rotation_y(std::f32::consts::PI))
}

fn main() -> anyhow::Result<()> {
    let mut wanted: Vec<String> = std::env::args().skip(1).collect();
    if wanted.is_empty() {
        wanted.push("BumbleBee".into());
    }
    let start = Instant::now();
    let game = Game::open(None)?;
    println!("{} characters, install checked in {:.1} s", game.names().count(), start.elapsed().as_secs_f32());
    let first = Config { character: wanted[0].clone(), ..Config::default() };
    let mut r = Run { s: Session::open(game, first)?, failed: 0 };
    for (n, name) in wanted.iter().enumerate() {
        let start = Instant::now();
        if n > 0 {
            r.s.change_character(name)?;
        }
        println!("{name}: in play after {:.1} s", start.elapsed().as_secs_f32());
        r.s.set_camera(Some(view()));
        let mut world = flat_ground();
        world.extend(block(Vec3::new(-20.0, 0.0, 60.0), Vec3::new(20.0, 14.0, 80.0), class::BUILDING));
        r.s.set_world(&world);
        r.s.teleport(Vec3::ZERO, 0.0);
        r.hold(1.0, 0, Vec2::ZERO);
        let at = r.s.state();
        r.check("stands on the ground", at.position.length() < 0.2 && at.health > 0.0 && at.body == Body::Robot, (at.position, at.health));

        r.hold(1.5, 0, Vec2::Y);
        let ran = r.s.state();
        r.check("runs away from the camera", ran.position.z > 5.0 && ran.position.x.abs() < 1.0, (ran.position, ran.velocity.length()));
        r.hold(0.7, 0, Vec2::ZERO);

        r.tap(bit::RDOWN, Vec2::ZERO);
        let mut top = 0.0f32;
        for _ in 0..60 {
            r.s.advance(FRAME);
            top = top.max(r.s.state().position.y);
        }
        r.check("jumps", top > 1.0, top);
        r.hold(1.0, 0, Vec2::ZERO);

        // Punches and a shot at a target in front.
        r.s.take_hits();
        let me = r.s.state();
        let front = me.position + me.rotation * Vec3::Z * 4.0;
        let target = |id, at: Vec3| Target { id, position: at + Vec3::Y * 4.0, radius: 1.5, half_height: 4.0, lockable: true, solid: true };
        r.s.set_targets(vec![target(77, front)]);
        for _ in 0..4 {
            r.tap(bit::RLEFT, Vec2::ZERO);
            r.hold(0.35, 0, Vec2::ZERO);
        }
        r.hold(1.0, 0, Vec2::ZERO);
        let hits = r.s.take_hits();
        let melee: Vec<_> = hits.iter().filter(|h| h.target == 77 && h.kind == HitKind::Melee).map(|h| (h.impact.as_str(), h.damage)).collect();
        r.check("punches the target", !melee.is_empty(), &melee);
        r.s.teleport(Vec3::ZERO, 0.0);
        r.s.set_targets(vec![target(78, Vec3::Z * 22.0)]);
        r.hold(1.0, 0, Vec2::ZERO);
        r.s.take_hits();
        r.hold(0.3, bit::L1, Vec2::ZERO);
        let locked = r.s.state().locked;
        r.hold(2.0, bit::L1 | bit::R2, Vec2::ZERO);
        let shots = r.s.take_hits().iter().filter(|h| h.target == 78 && h.kind == HitKind::Shot).count();
        r.check("locks on and shoots", locked == Some(78) && shots > 0, (locked, shots));
        r.s.set_targets(vec![]);
        r.hold(1.0, 0, Vec2::ZERO);

        // Something the host did to the player.
        let before = r.s.state().health;
        let from = r.s.state().centre + Vec3::Z * 5.0;
        r.s.damage_player("IMPACT_MELEENORMAL_MAX", from)?;
        r.hold(0.3, 0, Vec2::ZERO);
        let after = r.s.state().health;
        r.check("takes damage", after < before, (before, after));
        r.hold(3.0, 0, Vec2::ZERO);

        // The wall of the host's building.
        r.s.teleport(Vec3::new(0.0, 0.0, 52.0), 0.0);
        r.hold(0.5, 0, Vec2::ZERO);
        let mut climbed = false;
        let mut height = 0.0f32;
        for _ in 0..360 {
            r.hold(FRAME, 0, Vec2::Y);
            let t = r.s.state();
            climbed |= t.phase == "climb";
            height = height.max(t.position.y);
        }
        // Starscream and Scorponok cannot climb in the original either.
        r.check("climbs onto the roof", (climbed && height > 13.5) != matches!(name.as_str(), "Starscream" | "Scorponok"), (climbed, height));

        // Transform and drive or fly.
        r.s.teleport(Vec3::new(0.0, 0.0, -300.0), 0.0);
        r.hold(1.0, 0, Vec2::ZERO);
        r.tap(bit::RUP, Vec2::ZERO);
        r.hold(3.0, 0, Vec2::ZERO);
        let form = r.s.state();
        let go = r.s.state().position;
        r.hold(2.0, bit::RDOWN, Vec2::ZERO);
        let went = r.s.state();
        r.check("travels as a vehicle", matches!(went.body, Body::Car | Body::Jet | Body::Helicopter) && went.position.distance(go) > 10.0, (form.body, &went.model, went.position.distance(go)));
        r.tap(bit::RUP, Vec2::ZERO);
        r.hold(5.0, 0, Vec2::ZERO);
        let back = r.s.state();
        r.check("turns back into the robot", back.body == Body::Robot, (&back.phase, back.position));

        // Everything a renderer needs.
        let draws = r.s.draws();
        let skinned = draws.iter().filter(|d| d.skinned).count();
        let vertices: usize = draws.iter().filter_map(|d| r.s.mesh(d.mesh)).map(|m| m.count_vertices()).sum();
        let missing = draws.iter().flat_map(|d| d.material.textures).filter(|t| *t != 0 && r.s.texture(*t).is_none()).count();
        let near = draws.iter().filter(|d| d.skinned).all(|d| d.matrices.iter().all(|m| m.is_finite()));
        r.check("gives its draws", !draws.is_empty() && vertices > 500 && missing == 0 && near, (draws.len(), skinned, vertices, missing));
        let bones = r.s.bones();
        let mean = bones.iter().map(|b| b.2.w_axis.truncate()).sum::<Vec3>() / bones.len().max(1) as f32;
        r.check("gives its skeleton at the player", mean.distance(back.position) < 12.0, (bones.len(), mean));
        let start = Instant::now();
        for _ in 0..300 {
            r.s.advance(1.0 / 30.0);
        }
        println!("       {:.2} ms per 30 Hz tick", start.elapsed().as_secs_f32() * 1000.0 / 300.0);
        // Another Transformer that fights, and something to pick up.
        r.s.teleport(Vec3::new(0.0, 0.0, -60.0), 0.0);
        r.s.spawn_prop("block", Vec3::new(12.0, 0.0, -60.0));
        let ai = r.s.spawn_ai("Barricade", Vec3::new(0.0, 0.0, -40.0));
        let (hits, draws) = (r.s.state().hits_taken, r.s.draws().len());
        r.hold(12.0, 0, Vec2::ZERO);
        let t = r.s.state();
        r.check("an AI Transformer comes and hits", ai.is_ok() && t.hits_taken > hits, (&ai, t.hits_taken - hits, t.health));
        let more = r.s.draws().len();
        r.check("the AI and the prop are drawn", more > draws, (draws, more));
        if let Ok(i) = ai {
            let there = r.s.ai_state(i).map(|a| (a.character, a.health));
            r.s.remove_ai(i);
            r.hold(8.0, 0, Vec2::ZERO);
            let left = r.s.draws().len();
            r.check("the AI leaves again", there.is_some() && r.s.ai_state(i).is_none() && left < more, (there, left));
        }
        if let Some(e) = r.s.error() {
            r.check("no errors", false, e);
        }
    }
    println!("HEADLESS passed={} failures={}", r.failed == 0, r.failed);
    anyhow::ensure!(r.failed == 0, "{} checks failed", r.failed);
    Ok(())
}
