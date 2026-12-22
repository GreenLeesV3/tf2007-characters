//! Level ids (`[0x7186c0]+0xc`, the level object's id word): what the character code keys on
//! (the air ceiling 0x41a650 and floor clearance 0x41a6b0 in [`crate::flight`], Barricade's 600-HP window on
//! level id 5 in [`crate::boss`]).
//!
//! The id is the level folder's index in the archive's sorted level list [INFERRED: four live reads match
//! (city 5, demoTranquility 10, qatar 16, AutoCityBoss 2; boss-filters.md 10.1, flight live 2026-11-28, live
//! batch 94), and the flight overrides
//! then fall on exactly the four city-map levels (2 AutoCityBoss, 5 city, 9 DconCityBoss, 15 inthecity, the 50 m
//! ceiling) and Qatar (16, 125 m); the writer of the id is not decoded]. The archive also holds a folder
//! `levels\submissions` without a level.cfg, sorted after startscreen: whether it takes an id is unknown, so
//! testTranquility / Tranquility2 are 18 / 19 here or 19 / 20 in the game [OPEN; no character rule keys on ids
//! above 16]. A host that runs a real level passes
//! `level_id(folder)`; the lab passes `None`.

/// The level folders under `levels\` in the archive's order (index = level id).
pub const LEVEL_FOLDERS: [&str; 20] = [
    "airbase",
    "autobonus1",
    "autocityboss",
    "barricadetranquility",
    "blackouttranquility",
    "city",
    "cview",
    "cybertron",
    "cybertrondcon",
    "dconcityboss",
    "demotranquility",
    "frontend",
    "hooverdam",
    "hooverext",
    "hooverint",
    "inthecity",
    "qatar",
    "startscreen",
    "testtranquility",
    "tranquility2",
];

/// The level id of a level folder name (case-insensitive), `None` for anything else.
pub fn level_id(folder: &str) -> Option<u32> {
    LEVEL_FOLDERS.iter().position(|f| f.eq_ignore_ascii_case(folder)).map(|i| i as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_reads_and_flight_overrides() {
        assert_eq!(level_id("city"), Some(5));
        assert_eq!(level_id("demoTranquility"), Some(10));
        assert_eq!(level_id("Qatar"), Some(16));
        assert_eq!(level_id("AutoCityBoss"), Some(2));
        let low: Vec<&str> = [2u32, 5, 9, 15].iter().map(|&i| LEVEL_FOLDERS[i as usize]).collect();
        assert_eq!(low, ["autocityboss", "city", "dconcityboss", "inthecity"]);
        assert_eq!(level_id("nowhere"), None);
        assert!(LEVEL_FOLDERS.windows(2).all(|w| w[0] < w[1]), "sorted");
    }
}
