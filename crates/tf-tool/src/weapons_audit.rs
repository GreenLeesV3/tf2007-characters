//! Resolve every character WeaponType through weapon -> projectile -> explosion -> impact.
use anyhow::Result;
use serde_json::json;
use std::fs;
use tf_core::weapons::{Catalog, weapon_slots};
use tf_source::GameSource;

pub fn audit(source: &GameSource, report: &str) -> Result<()> {
    let text = |p: &str| -> Result<String> { Ok(String::from_utf8_lossy(&source.read(p)?).into_owned()) };
    let catalog = Catalog::parse(
        &text("weapontypes.cfg")?,
        &text("projectiletypes.cfg")?,
        &text("explosion.cfg")?,
        &text("impacttypes.cfg")?,
    );
    let characters = tf_source::catalog::inspect(source)?;
    let mut rows = Vec::new();
    let mut broken = 0usize;
    let mut issues = Vec::new();
    for c in &characters.characters {
        for row in c.directives.iter().filter(|r| r.directive.key.eq_ignore_ascii_case("WeaponType")) {
            let slots = match weapon_slots(&row.directive.arguments) {
                Ok(s) => s,
                Err(e) => {
                    broken += 1;
                    rows.push(json!({"character": c.name, "error": e}));
                    continue;
                }
            };
            for (slot, name) in [
                ("primary_player", &slots.primary_player),
                ("primary_non_player", &slots.primary_non_player),
                ("secondary", &slots.secondary),
            ] {
                let Some(name) = name else { continue };
                match catalog.chain(name) {
                    Ok(chain) => {
                        let mut local = Vec::new();
                        let damage = chain.impact.and_then(|i| i.number("Damage", &mut local));
                        let range = chain.projectile.number("Range", &mut local);
                        issues.extend(local);
                        rows.push(json!({"character": c.name, "slot": slot, "weapon": name,
                            "projectile": chain.projectile.name,
                            "explosion": chain.explosion.map(|e| e.name.clone()),
                            "impact": chain.impact.map(|i| i.name.clone()),
                            "damage": damage, "range": range,
                            "heat_seek": chain.projectile.flag("HeatSeek")}));
                    }
                    Err(e) => {
                        broken += 1;
                        rows.push(json!({"character": c.name, "slot": slot, "weapon": name, "error": e}));
                    }
                }
            }
        }
    }
    println!(
        "weapons {} projectiles {} explosions {} impacts {}; character slots {} broken {}; duplicates {}; value issues {}",
        catalog.weapons.len(), catalog.projectiles.len(), catalog.explosions.len(), catalog.impacts.len(),
        rows.len(), broken, catalog.duplicates.len(), issues.len()
    );
    fs::write(report, serde_json::to_vec_pretty(&json!({
        "scope": "Source weapon data chains only; firing/aim/flight/damage behaviour not yet specified",
        "counts": {"weapons": catalog.weapons.len(), "projectiles": catalog.projectiles.len(),
            "explosions": catalog.explosions.len(), "impacts": catalog.impacts.len()},
        "broken": broken, "duplicates": catalog.duplicates, "value_issues": issues, "slots": rows,
    }))?)?;
    Ok(())
}
