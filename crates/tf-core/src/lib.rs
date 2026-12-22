//! Portable data and host boundary. Game simulation semantics are not yet implemented.
pub use glam;
use serde::Serialize;
pub mod activation;
pub mod grid;
pub mod slowmo;
pub mod ai;
pub mod anim_config;
pub mod audio;
pub mod animation;
pub mod blend;
pub mod boss;
pub mod building;
pub mod camera;
pub mod camera_shake;
pub mod car;
pub mod car_avoid;
pub mod climb;
pub mod combat;
pub mod damage;
pub mod decal;
pub mod crossfade;
pub mod dig;
pub mod facing;
pub mod firing;
pub mod flight;
pub mod jump;
pub mod level;
pub mod locomotion;
pub mod melee;
pub mod mover;
pub mod nav;
pub mod par;
pub mod particles;
pub mod physics;
pub mod energon;
pub mod pickup;
pub mod pose;
pub mod prompts;
pub mod quat_anim;
pub mod radar;
pub mod retarget;
pub mod ribbons;
pub mod root_motion;
pub mod rotation;
pub mod scp;
pub mod shield;
pub mod sweep;
pub mod targeting;
pub mod tols;
pub mod bombing_run;
pub mod light_rig;
pub mod solver;
pub mod static_tree;
pub mod specials;
pub mod strafe;
pub mod traversal;
pub mod vehicle_dress;
pub mod vfx;
pub mod visibility;
pub mod waist;
pub mod vehicle;
pub mod weapons;

#[derive(Debug, Clone, Serialize)]
pub struct Directive {
    pub line: usize,
    pub key: String,
    pub arguments: Vec<String>,
}

/// Retain ordering and duplicate keys. This is a lexical inventory, not a script interpreter.
pub fn directives(text: &str) -> Vec<Directive> {
    text.lines()
        .enumerate()
        .filter_map(|(line, raw)| {
            let raw = raw
                .split("//")
                .next()
                .unwrap_or("")
                .split(';')
                .next()
                .unwrap_or("")
                .trim();
            if raw.is_empty() || raw.starts_with(';') {
                return None;
            }
            let mut words = raw.split_whitespace();
            Some(Directive {
                line: line + 1,
                key: words.next()?.into(),
                arguments: words.map(str::to_owned).collect(),
            })
        })
        .collect()
}

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct CharacterInput {
    pub movement: [f32; 2],
    pub jump: bool,
    pub transform: bool,
    pub primary_fire: bool,
    pub secondary_fire: bool,
    pub melee: bool,
    pub pickup: bool,
    pub block: bool,
}

/// Boundary for future portable simulation; coordinate scale and native tick remain unmeasured.
pub trait HostWorld {
    fn raycast(&self, origin: [f32; 3], direction: [f32; 3], length: f32) -> Option<RayHit>;
}
#[derive(Debug, Clone, Copy)]
pub struct RayHit {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub distance: f32,
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn preserves_order_duplicates_and_source_lines() {
        let rows = directives("// heading\nAbility Walk\nAbility Jump // note\n\n");
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[1].line, 3);
        assert_eq!(rows[0].key, rows[1].key);
        assert_eq!(rows[1].arguments, ["Jump"]);
    }
}
