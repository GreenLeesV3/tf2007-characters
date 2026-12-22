//! EXTENSIONS (not native): characters the shipped data leaves without a player controller made
//! playable by borrowing other characters' configuration. Every borrowed row keeps its donor config
//! path, the record says EXTENSION in its status, and `CharacterRecord::extension` names the donors,
//! which groups came from which, and what was not available. Nothing here is game data: only donor
//! names, key lists and a bone alias table.
use crate::GameSource;
use crate::catalog::SourcedDirective;
use anyhow::Result;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

/// Where a borrowed group's clips come from (retargeted onto the character's rig).
#[derive(Debug, Clone, Serialize)]
pub struct ClipSource {
    pub donor: String,
    pub clip_directory: String,
    pub donor_model: String,
    /// Reference pose clip (frame 0) in the character's own directory and in the donor's.
    pub reference_clip: String,
    /// (character bone, donor bone) pairs for rigs whose names differ; matched by bone name
    /// (namespace stripped) when empty.
    pub aliases: Vec<(String, String)>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Extension {
    /// Gameplay donor (abilities, tuning, weapons and every group not taken from another source).
    pub donor: String,
    pub sources: Vec<ClipSource>,
    /// Borrowed ANIMGROUP name (lowercase) -> index into `sources`.
    pub groups: BTreeMap<String, usize>,
    pub borrowed_rows: usize,
    pub note: String,
}

impl Extension {
    pub fn source_for(&self, group: &str) -> Option<&ClipSource> {
        self.groups.get(&group.to_ascii_lowercase()).and_then(|i| self.sources.get(*i))
    }
}

struct Source {
    donor: &'static str,
    clip_directory: &'static str,
    donor_model: &'static str,
    aliases: &'static [(&'static str, &'static str)],
    /// (config, groups): `None` = every row of the config (groups not taken by a later source);
    /// `Some(groups)` = only these ANIMGROUP blocks plus the non-group rows named in `keys`.
    configs: &'static [(&'static str, Option<&'static [&'static str]>)],
    /// Non-group rows of these keys (`AnimControl <key>` matches its sub-key) borrowed along.
    keys: &'static [&'static str],
    /// `EnableAbility <name>` rows borrowed along (only these names).
    abilities: &'static [&'static str],
}

struct Spec {
    character: &'static str,
    /// The first source is the gameplay donor; later sources take their listed groups.
    sources: &'static [Source],
    /// Borrowed rows moved in front of the character's own rows (file-level defaults: TERRINFO).
    lead: &'static [&'static str],
    note: &'static str,
}

/// Ratchet bone -> BumbleBee bone (same roles; BumbleBee's neck, clavicles, twist and plate bones
/// have no Ratchet counterpart, and Ratchet's pistons, back toes and shoulder flaps none in BumbleBee).
const RATCHET_FROM_BUMBLEBEE: &[(&str, &str)] = &[
    ("root", "bb_robot_root_tracker"),
    ("pelvis", "pelvis"),
    ("waist", "waist"),
    ("chest", "chest"),
    ("head", "head"),
    ("l_leg", "l_hip"),
    ("l_knee", "l_knee"),
    ("l_ankle", "l_ankle"),
    ("l_toe", "l_ball"),
    ("r_leg", "r_hip"),
    ("r_knee", "r_knee"),
    ("r_ankle", "r_ankle"),
    ("r_toe", "r_ball"),
    ("l_arm", "l_arm"),
    ("l_forearm", "l_elbow"),
    ("l_wrist", "l_wrist"),
    ("l_finger_1", "l_index_1"),
    ("l_finger_2", "l_index_2"),
    ("l_thumb_1", "l_thumb_1"),
    ("l_thumb_2", "l_thumb_2"),
    ("l_pinky_1", "l_little_1"),
    ("l_pinky_2", "l_little_2"),
    ("r_arm", "r_arm"),
    ("r_forearm", "r_elbow"),
    ("r_wrist", "r_wrist"),
    ("r_finger_1", "r_index_1"),
    ("r_finger_2", "r_index_2"),
    ("r_thumb_1", "r_thumb_1"),
    ("r_thumb_2", "r_thumb_2"),
    ("r_pinky_1", "r_little_1"),
    ("r_pinky_2", "r_little_2"),
];

/// Groups Ratchet takes from BumbleBee: locomotion and jumps, every pickup / carry / throw group, climbing and the
/// off-wall moves, the kick-to-punch link, and the player-only recoil / flyback landing the drone (an AI) lacks.
const BUMBLEBEE_GROUPS: &[&str] = &[
    "walk", "run", "combat_idle", "jump_launch", "jump_cycle", "jump_land",
    "blockpickupstart", "blockpickup", "blockpickupfail", "blockthrow", "blockwalk", "blockdrop",
    "smallpickupstart", "smallpickup", "smallpickupfail", "smallthrow", "smallwalk", "smallidle", "smalldrop",
    "polepickupstart", "polepickup", "polepickupfail", "poleidle", "polewalk", "polethrow", "poledrop", "poleattack",
    "climb_attach", "climb_idle", "climb_up", "climb_down", "climb_left", "climb_right",
    "offwalljump", "offwallfall", "offwallland", "offwallquickdrop", "jump_on_roof",
    "kick1tocombo2a", "flybackplayerland", "recoilveryhard",
];

const SPECS: &[Spec] = &[Spec {
    character: "Ratchet",
    sources: &[
        Source {
            donor: "DroneArmouredCar",
            clip_directory: "chars\\armouredcar",
            donor_model: "chars\\armouredcar\\robot_pc.ghg",
            aliases: &[],
            configs: &[("chars\\dronearmouredcarsharedattribs.cfg", None), ("chars\\dronearmouredcarsharedanims.cfg", None)],
            keys: &[],
            abilities: &[],
        },
        Source {
            donor: "BumbleBee",
            clip_directory: "chars\\bumblebee",
            donor_model: "chars\\bumblebee\\robot_pc.ghg",
            aliases: RATCHET_FROM_BUMBLEBEE,
            configs: &[
                ("chars\\bumblebeesharedanims.cfg", Some(BUMBLEBEE_GROUPS)),
                // The walk / run speeds that go with BumbleBee's walk and run clips, and the player-side tuning of the
                // abilities taken from him (pickup / carry / throw, climb, wall recoil, transform jumps, side).
                ("chars\\bumblebeesharedattribs.cfg", Some(&[])),
            ],
            keys: &[
                "WalkSpeed",
                "RunSpeed",
                "PickupPoleSpeed",
                "PickupBlockSpeed",
                "PickupSmallSpeed",
                "ThrowScale",
                "SmallDropObjectVelocity",
                "PoleDropObjectVelocity",
                "BlockDropObjectVelocity",
                "PickedupRotation",
                "ClimbSpeedUp",
                "ClimbSpeedDown",
                "ClimbSpeedLateral",
                "HitWallCheckLength",
                "HitWallInterruptFrame",
                "RecoilHitWallEndFrame",
                "RecoilInterruptFrame",
                "RobotToVehicleJumpTime",
                "RobotToVehicleJumpVelocity",
                "VehicleToRobotJumpVelocity",
                "VehicleToRobotJumptime",
                "Side",
            ],
            // The player abilities the drone lacks (its PickupPole / Block / Small rows are commented out). BumbleBee's
            // own SpecialSonicBoom stays his.
            abilities: &["PickupPole", "PickupBlock", "PickupSmall", "Climb", "ClimbOver", "Dodge", "KickToPunch"],
        },
    ],
    lead: &["TERRINFO"],
    note: "EXTENSION (not native): the shipped Ratchet robot has idle and heal clips only. Abilities, \
           tuning, sounds, weapons and the combat / strafe / recoil groups come from DroneArmouredCar \
           (same rig family: 25 of 37 bones by name); walk, run, combat idle and the jump launch / \
           cycle / land, every pickup / carry / throw group, climbing and the off-wall moves, the kick-to-punch link \
           and the player flyback landing come from BumbleBee with their tuning and abilities (bone alias table). Borrowed \
           clips are retargeted onto Ratchet's rig (tf_core::retarget); a borrowed group whose file \
           Ratchet ships itself (transform_land, skid_cycle, ...) plays Ratchet's own clip. Donor POIs \
           0-3 resolve to Ratchet's wrist / ankle locators; 4-6 (chest, lamppostpos, post_collision), \
           which Ratchet's model lacks, are taken from the drone's model onto Ratchet's bones of the same name.",
}];

fn group_name(row: &SourcedDirective) -> Option<String> {
    row.directive
        .key
        .eq_ignore_ascii_case("ANIMGROUP")
        .then(|| row.directive.arguments.first().map(|g| g.to_ascii_lowercase()))
        .flatten()
}

/// Borrow the donor rows for `character` into its expanded rows. Returns the extension record.
pub fn apply(source: &GameSource, character: &str, rows: &mut Vec<SourcedDirective>) -> Result<Option<Extension>> {
    let Some(spec) = SPECS.iter().find(|s| s.character.eq_ignore_ascii_case(character)) else {
        return Ok(None);
    };
    let own: BTreeSet<String> = rows.iter().filter_map(group_name).collect();
    // Groups a later source lists are taken from it, not from the gameplay donor.
    let mut taken: BTreeMap<String, usize> = BTreeMap::new();
    for (index, s) in spec.sources.iter().enumerate().skip(1) {
        for (_, groups) in s.configs {
            for g in groups.iter().flat_map(|g| g.iter()) {
                taken.insert(g.to_ascii_lowercase(), index);
            }
        }
    }
    let mut borrowed: Vec<SourcedDirective> = Vec::new();
    let mut groups = BTreeMap::new();
    let mut sources = Vec::new();
    for (index, s) in spec.sources.iter().enumerate() {
        sources.push(ClipSource {
            donor: s.donor.into(),
            clip_directory: s.clip_directory.into(),
            donor_model: s.donor_model.into(),
            reference_clip: "idle.an3".into(),
            aliases: s.aliases.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
        });
        for (config, wanted) in s.configs {
            let mut donor = Vec::new();
            crate::catalog::expand_config(source, config, &mut donor)?;
            let mut current: Option<String> = None;
            for row in donor {
                let d = &row.directive;
                if let Some(g) = group_name(&row) {
                    current = Some(g);
                }
                let in_group = current.clone();
                if d.key.eq_ignore_ascii_case("ENDANIMGROUP") {
                    current = None;
                }
                if d.key.eq_ignore_ascii_case("INCLUDE") {
                    continue;
                }
                let keep = match (&in_group, wanted) {
                    (Some(g), None) => !own.contains(g) && taken.get(g).is_none_or(|t| *t == index),
                    (Some(g), Some(list)) => !own.contains(g) && list.iter().any(|w| w.eq_ignore_ascii_case(g)),
                    (None, None) => true,
                    (None, Some(_)) if d.key.eq_ignore_ascii_case("EnableAbility") => {
                        d.arguments.first().is_some_and(|a| s.abilities.iter().any(|w| w.eq_ignore_ascii_case(a)))
                    }
                    (None, Some(_)) => {
                        let sub = if d.key.eq_ignore_ascii_case("AnimControl") { d.arguments.first().map(String::as_str) } else { Some(d.key.as_str()) };
                        sub.is_some_and(|k| s.keys.iter().any(|w| w.eq_ignore_ascii_case(k)))
                    }
                };
                if !keep {
                    continue;
                }
                if let Some(g) = &in_group {
                    groups.insert(g.clone(), index);
                }
                borrowed.push(row);
            }
        }
    }
    let count = borrowed.len();
    let (lead, rest): (Vec<_>, Vec<_>) =
        borrowed.into_iter().partition(|r| spec.lead.iter().any(|k| r.directive.key.eq_ignore_ascii_case(k)));
    // Lead rows go before the character's first ANIMGROUP (they are file-level defaults).
    let at = rows.iter().position(|r| group_name(r).is_some()).unwrap_or(rows.len());
    rows.splice(at..at, lead);
    rows.extend(rest);
    Ok(Some(Extension {
        donor: spec.sources[0].donor.into(),
        sources,
        groups,
        borrowed_rows: count,
        note: spec.note.split_whitespace().collect::<Vec<_>>().join(" "),
    }))
}
