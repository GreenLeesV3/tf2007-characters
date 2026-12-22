//! Weapon data chain from the source configs: character WeaponType -> Weapon
//! (weapontypes.cfg) -> Projectile (projectiletypes.cfg) -> Explosion (explosion.cfg)
//! -> Impact (impacttypes.cfg). Data only: firing, projectile flight and explosion damage
//! live in [`crate::firing`], lock-on in [`crate::targeting`], hit routing in [`crate::damage`].
//! Unknown keys and values are retained raw; unresolved references and unparsable numbers are
//! reported.
use std::collections::BTreeMap;

/// One `Name ... End` block with ordered, case-preserved entries.
#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    pub name: String,
    pub line: usize,
    pub entries: Vec<(String, Vec<String>)>,
}

impl Block {
    fn values(&self, key: &str) -> Option<&[String]> {
        self.entries
            .iter()
            .rev()
            .find(|(k, _)| k.eq_ignore_ascii_case(key))
            .map(|(_, v)| v.as_slice())
    }
    pub fn text(&self, key: &str) -> Option<&str> {
        self.values(key).and_then(|v| v.first()).map(String::as_str)
    }
    pub fn flag(&self, key: &str) -> bool {
        self.values(key).is_some()
    }
    /// Numbers use the shared source reader; a trailing `f` (e.g. `1.0f`) is accepted
    /// only after the plain form fails, and every such recovery is reported.
    pub fn number(&self, key: &str, issues: &mut Vec<String>) -> Option<f32> {
        let raw = self.text(key)?;
        match crate::anim_config::number(raw) {
            Ok(v) => Some(v),
            Err(_) => match raw.strip_suffix(['f', 'F']).map(crate::anim_config::number) {
                Some(Ok(v)) => {
                    issues.push(format!("{} {key}: '{raw}' read as {v} (suffix f)", self.name));
                    Some(v)
                }
                _ => {
                    issues.push(format!("{} {key}: unparsable '{raw}'", self.name));
                    None
                }
            },
        }
    }
    /// Values of every occurrence, in order (e.g. Spread x y z).
    pub fn numbers(&self, key: &str, issues: &mut Vec<String>) -> Vec<f32> {
        self.values(key)
            .unwrap_or(&[])
            .iter()
            .filter_map(|raw| match crate::anim_config::number(raw) {
                Ok(v) => Some(v),
                Err(_) => {
                    issues.push(format!("{} {key}: unparsable '{raw}'", self.name));
                    None
                }
            })
            .collect()
    }
}

/// Parse `open NAME ... close` blocks. Keywords are case-insensitive; `;` starts a
/// comment. Lines outside blocks are ignored.
pub fn blocks(text: &str, open: &str, close: &str) -> Vec<Block> {
    let mut out = Vec::new();
    let mut current: Option<Block> = None;
    for (index, raw) in text.lines().enumerate() {
        let line = raw.split(';').next().unwrap_or("");
        let mut words = line.split_whitespace();
        let Some(key) = words.next() else { continue };
        if key.eq_ignore_ascii_case(open) {
            if let Some(done) = current.take() {
                out.push(done); // An unterminated block still ends at the next opener.
            }
            current = Some(Block {
                name: words.next().unwrap_or("").to_string(),
                line: index + 1,
                entries: Vec::new(),
            });
        } else if key.eq_ignore_ascii_case(close) {
            out.extend(current.take());
        } else if let Some(block) = current.as_mut() {
            block.entries.push((key.to_string(), words.map(str::to_owned).collect()));
        }
    }
    out.extend(current);
    out
}

#[derive(Debug, Default)]
pub struct Catalog {
    pub weapons: BTreeMap<String, Block>,
    pub projectiles: BTreeMap<String, Block>,
    pub explosions: BTreeMap<String, Block>,
    pub impacts: BTreeMap<String, Block>,
    pub duplicates: Vec<String>,
}

fn index(kind: &str, list: Vec<Block>, duplicates: &mut Vec<String>) -> BTreeMap<String, Block> {
    let mut map = BTreeMap::new();
    for block in list {
        let key = block.name.to_ascii_lowercase();
        if let Some(previous) = map.insert(key, block) {
            // Later definitions replace earlier ones here; native precedence is untraced.
            duplicates.push(format!("{kind} {} (line {})", previous.name, previous.line));
        }
    }
    map
}

impl Catalog {
    pub fn parse(weapons: &str, projectiles: &str, explosions: &str, impacts: &str) -> Self {
        let mut duplicates = Vec::new();
        Self {
            weapons: index("Weapon", blocks(weapons, "Weapon", "EndWeapon"), &mut duplicates),
            projectiles: index("Projectile", blocks(projectiles, "Projectile", "EndProjectile"), &mut duplicates),
            explosions: index("Explosion", blocks(explosions, "Explosion", "EndExplosion"), &mut duplicates),
            impacts: index("Impact", blocks(impacts, "Impact", "ImpactEnd"), &mut duplicates),
            duplicates,
        }
    }

    pub fn weapon(&self, name: &str) -> Option<&Block> {
        self.weapons.get(&name.to_ascii_lowercase())
    }

    /// Follow weapon -> projectile -> explosion -> impact, reporting each broken link.
    pub fn chain(&self, weapon: &str) -> Result<WeaponChain<'_>, String> {
        let w = self.weapon(weapon).ok_or_else(|| format!("Weapon {weapon} undefined"))?;
        let p_name = w.text("Projectile").ok_or_else(|| format!("Weapon {weapon} has no Projectile"))?;
        let p = self
            .projectiles
            .get(&p_name.to_ascii_lowercase())
            .ok_or_else(|| format!("Weapon {weapon}: projectile {p_name} undefined"))?;
        let explosion = p.text("Explosion").map(|e| {
            self.explosions
                .get(&e.to_ascii_lowercase())
                .ok_or_else(|| format!("Projectile {p_name}: explosion {e} undefined"))
        });
        let explosion = explosion.transpose()?;
        let impact = explosion
            .and_then(|x| x.text("ImpactType").map(|i| (x, i)))
            .map(|(x, i)| {
                self.impacts
                    .get(&i.to_ascii_lowercase())
                    .ok_or_else(|| format!("Explosion {}: impact {i} undefined", x.name))
            })
            .transpose()?;
        Ok(WeaponChain { weapon: w, projectile: p, explosion, impact })
    }
}

#[derive(Debug, Clone, Copy)]
pub struct WeaponChain<'a> {
    pub weapon: &'a Block,
    pub projectile: &'a Block,
    pub explosion: Option<&'a Block>,
    pub impact: Option<&'a Block>,
}

/// Character `WeaponType` line: `Weapon1Player`, `Weapon1NonPlayer`, `Weapon1`, `Weapon2`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WeaponSlots {
    pub primary_player: Option<String>,
    pub primary_non_player: Option<String>,
    pub secondary: Option<String>,
}

pub fn weapon_slots(arguments: &[String]) -> Result<WeaponSlots, String> {
    let mut slots = WeaponSlots::default();
    for pair in arguments.chunks(2) {
        let [key, value] = pair else {
            return Err(format!("Odd WeaponType argument list {arguments:?}"));
        };
        let value = Some(value.clone());
        match key.to_ascii_lowercase().as_str() {
            "weapon1player" => slots.primary_player = value,
            "weapon1nonplayer" => slots.primary_non_player = value,
            "weapon1" => {
                slots.primary_player = value.clone();
                slots.primary_non_player = value;
            }
            "weapon2" => slots.secondary = value,
            other => return Err(format!("Unknown WeaponType slot {other}")),
        }
    }
    Ok(slots)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn chain_resolves_and_reports_breaks() {
        let c = Catalog::parse(
            "Weapon Gun ; c\n Projectile Bolt\n ClipSize 10\nEndWeapon\nWeapon Bad\n Projectile Nope\nEndWeapon",
            "Projectile Bolt\n Explosion Boom\n Spread 0.1 0.06 0.1\n HeatSeek\nEndProjectile",
            "Explosion Boom\n Force 15000.0\n CameraShakeTime 1.0f\n ImpactType IMPACT_X\nEndExplosion",
            "IMPACTTYPES\n IMPACT IMPACT_X\n DAMAGE 5.0\n IMPACTEND\nENDIMPACTTYPES",
        );
        let chain = c.chain("gun").unwrap();
        assert!(chain.projectile.flag("heatseek"));
        let mut issues = Vec::new();
        assert_eq!(chain.weapon.number("clipsize", &mut issues), Some(10.0));
        assert_eq!(chain.projectile.numbers("Spread", &mut issues), [0.1, 0.06, 0.1]);
        assert_eq!(chain.explosion.unwrap().number("CameraShakeTime", &mut issues), Some(1.0));
        assert_eq!(issues.len(), 1);
        assert_eq!(chain.impact.unwrap().number("damage", &mut issues), Some(5.0));
        assert!(c.chain("bad").unwrap_err().contains("projectile Nope undefined"));
        let slots = weapon_slots(&["Weapon1".into(), "A".into(), "Weapon2".into(), "B".into()]).unwrap();
        assert_eq!(slots.primary_non_player.as_deref(), Some("A"));
    }
}
