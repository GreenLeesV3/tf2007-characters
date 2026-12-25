//! What another game gives the characters and gets back (docs/CONTRACT.md): its collision, its own creatures as
//! targets, and the hits the player lands on them. Everything is in the host frame: metres, right-handed, +Y up
//! (the original is left-handed: native = (x, y, -z)).
use crate::{LabCamera, actor::Control, actors::AiActors, combat::Combat, level, props::Props, shooting::Shooting};
use bevy::prelude::*;
use std::collections::BTreeMap;
use std::sync::Arc;
use tf_core::combat::HitHistory;

/// Body and lock-entity ids of host targets start here (the lab's own ids stay below).
pub const TARGET_BASE: u32 = 0x1_0000;

/// Terrain classes of the original's collision (dust, footsteps, tyre sounds; only `BUILDING` can be climbed).
pub mod class {
    pub const UNUSED: u8 = 0;
    pub const TARMAC: u8 = 1;
    pub const GRASS: u8 = 2;
    pub const SAND: u8 = 3;
    pub const MUD: u8 = 4;
    pub const BUILDING: u8 = 5;
}

/// One solid triangle of the host's world, counter-clockwise seen from its solid outside.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Triangle {
    pub vertices: [Vec3; 3],
    pub class: u8,
}

/// A host creature or object the player can lock on to, hit and bump into: an upright capsule.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    /// The host's own id, returned with every hit.
    pub id: u32,
    /// Capsule centre.
    pub position: Vec3,
    pub radius: f32,
    /// Half the whole height, caps included.
    pub half_height: f32,
    /// The player's lock-on and melee homing may pick it.
    pub lockable: bool,
    /// It blocks the player's body.
    pub solid: bool,
}

impl Target {
    fn segment(&self) -> (Vec3, Vec3) {
        let h = Vec3::Y * (self.half_height - self.radius).max(0.0);
        (self.position - h, self.position + h)
    }
    pub(crate) fn shape(&self) -> tf_core::solver::DynamicShape {
        let (a, b) = self.segment();
        tf_core::solver::DynamicShape { a, b, radius: self.radius, axes: [Vec3::ZERO; 3], character: true, body: None }
    }
    /// Distance from a point to the capsule's core line.
    fn gap(&self, at: Vec3) -> f32 {
        let (a, b) = self.segment();
        let t = ((at - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
        at.distance(a + (b - a) * t)
    }
    /// Whether a pole that is `at` a place with `radius` sweeps over the target in a swing from `foot` towards `forward`.
    fn swept(&self, at: Vec3, radius: f32, foot: Vec3, forward: Vec3) -> bool {
        let (reach, to) = ((at - foot).with_y(0.0).length() + radius, (self.position - foot).with_y(0.0));
        let (top, bottom) = (self.position.y + self.half_height, self.position.y - self.half_height);
        to.length() <= reach + self.radius && forward.dot(to.normalize_or_zero()) > 0.25 && at.y - top <= SWING_DEPTH && bottom <= at.y + radius
    }
    /// Spheres covering the capsule (the projectile tests know spheres).
    pub(crate) fn spheres(&self) -> impl Iterator<Item = (Vec3, f32)> {
        let (a, b) = self.segment();
        let n = ((b - a).length() / self.radius.max(1e-3)).ceil().min(16.0) as u32;
        let r = self.radius;
        (0..=n).map(move |i| (a.lerp(b, if n == 0 { 0.0 } else { i as f32 / n as f32 }), r))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HitKind {
    /// A fist, foot, flail or held object.
    Melee,
    /// A ground slam or finishing blow around the player.
    Area,
    /// A projectile or its explosion.
    Shot,
}

/// The player hit a host target. The host owns its health and reaction.
#[derive(Debug, Clone, PartialEq)]
pub struct Hit {
    pub target: u32,
    pub kind: HitKind,
    /// The original's impact name (`IMPACT_MELEENORMAL_MED` ...).
    pub impact: String,
    /// That impact's damage in the original's units (a mainline character has 1000 to 3000 health).
    pub damage: f32,
    pub point: Vec3,
    /// Where the blow came from: push the victim away from here.
    pub from: Vec3,
}

/// The player fired: a host can fly the shot through its own world.
#[derive(Debug, Clone, PartialEq)]
pub struct Fired {
    pub slot: u8,
    pub weapon: String,
    pub muzzle: Vec3,
    pub direction: Vec3,
}

/// One of the player's shots has gone off.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blast {
    pub slot: u8,
    pub at: Vec3,
    /// How far its force reaches, in the original's units.
    pub radius: f32,
}

pub use tf_core::pickup::Kind;

/// Something of the host's he can take into his hands: the host moves it with them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Offer {
    pub id: u32,
    pub kind: tf_core::pickup::Kind,
    pub at: Vec3,
    /// Half its greatest length: how far a pole reaches.
    pub half: f32,
}
/// Its place in the list of props, which it is not in.
pub const OFFER: usize = usize::MAX - 1;

/// What a host game can ask for that the original does not do. All off: the original's behaviour.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Rules {
    /// He changes form in a jump or a fall too, and is a car before the wheels touch down.
    pub transform_in_air: bool,
    /// For worlds the original never had: held between steep faces he stands, and a strafe jump on rough ground
    /// neither rolls on the spot nor outlasts its landing. On in a [`crate::session::Session`].
    pub unstick: bool,
    /// He falls no faster than [`FALL_LIMIT`]. No level of the original is deep enough to need it; from high over a
    /// foreign world he would pass through the ground between two ticks. On in a [`crate::session::Session`].
    pub limit_fall: bool,
    /// A pole he swings hits every target of the host's in front of him as far as it reaches. The original tests it at
    /// one moment of the swing, where a tall character's passes over or beside someone of human size.
    pub full_swing: bool,
    /// Every hit hurts an AI Transformer. In the original Barricade, BumbleBee, Ironhide and Megatron as opponents take
    /// damage only after an opening, such as a thrown object that hit them; with this they fight as in that opening.
    pub plain_bosses: bool,
}
/// How far below the pole that is, in metres.
const SWING_DEPTH: f32 = 8.0;
/// Where he stands and looks while he swings.
type Swing = Option<(Vec3, Vec3)>;
/// Metres per second, reached after some 200 m.
pub const FALL_LIMIT: f32 = 60.0;

/// Whom the host keeps the player's aim and fists on, by its own rules instead of the original's lock-on.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Focus {
    /// The original's own lock-on is off.
    pub on: bool,
    /// The point he aims at and turns to while he keeps his aim on someone.
    pub lock: Option<Vec3>,
    /// The one his blows go for.
    pub strike: Option<Vec3>,
}

/// The host's side of a tick.
#[derive(Resource, Default)]
pub struct Host {
    pub targets: Vec<Target>,
    /// Hits since the host last took them.
    pub hits: Vec<Hit>,
    /// The host draws with its own camera: the stick and the free aim follow it.
    pub camera: Option<Transform>,
    /// What the host's crosshair is on (its own ray, through its own world and creatures); None: the original's ray.
    pub aim: Option<Vec3>,
    /// Something of the host's stands at `aim`: a shot at it ends there.
    pub aim_solid: bool,
    pub focus: Focus,
    /// Where shots of the player went off since the host last took them.
    pub blasts: Vec<Blast>,
    /// Shots the player fired since the host last took them.
    pub shots: Vec<Fired>,
    /// The same of the AI Transformers, each with the index of the one it is from.
    pub ai_hits: Vec<(usize, Hit)>,
    pub ai_shots: Vec<(usize, Fired)>,
    pub ai_blasts: Vec<(usize, Blast)>,
    /// By attacker (0 = the player) and target.
    histories: BTreeMap<(usize, u32), HitHistory>,
}

impl Host {
    /// One attacker's blows of this tick on the host's targets, with the tests the actors get (`actors::deliver`): one hit
    /// per attack serial, area blows by the closest point. Answers the hits and the fresh contacts for its hit sounds.
    pub(crate) fn strike(&mut self, by: usize, combat: &Combat, shots: Vec<(u32, String, f32, Vec3)>, swing: Swing) -> (Vec<Hit>, Vec<(u16, Vec3)>) {
        let (mut hits, mut fresh) = (Vec::new(), Vec::new());
        for t in &self.targets {
            for (impact, at, radius, serial, source) in &combat.npc_attacks {
                let swept = combat.pole.is_some_and(|p| p.5 == *serial) && swing.is_some_and(|(foot, forward)| t.swept(*at, *radius, foot, forward));
                if (!swept && t.gap(*at) > radius + t.radius) || !self.histories.entry((by, t.id)).or_default().record_accepted(*serial) {
                    continue;
                }
                fresh.push((*serial, *at));
                let near = if swept { t.position } else { *at };
                hits.push(Hit { target: t.id, kind: HitKind::Melee, impact: impact.clone(), damage: combat.impact_damage(impact), point: near, from: *source });
            }
            for (impact, at, radius) in &combat.npc_area {
                let d = (t.gap(*at) - t.radius).max(0.0);
                if tf_core::combat::area_reach(d, t.half_height.max(t.radius), *radius).is_some() {
                    hits.push(Hit { target: t.id, kind: HitKind::Area, impact: impact.clone(), damage: combat.impact_damage(impact), point: t.position, from: *at });
                }
            }
        }
        for (body, impact, damage, from) in shots {
            let Some(t) = self.body(body) else { continue };
            hits.push(Hit { target: t.id, kind: HitKind::Shot, impact, damage, point: t.position, from });
        }
        (hits, fresh)
    }
    /// What an AI Transformer did to the host's things this tick. Nobody has to ask for it: only the latest are kept.
    pub(crate) fn strike_ai(&mut self, index: usize, combat: &Combat, control: &mut Control) {
        let shots = std::mem::take(&mut control.host_shots);
        let (hits, fresh) = self.strike(index + 1, combat, shots, swing(control));
        control.fresh_hits.extend(fresh);
        self.ai_hits.extend(hits.into_iter().map(|h| (index, h)));
        self.ai_shots.extend(control.host_fired.drain(..).map(|s| (index, s)));
        self.ai_blasts.extend(control.host_blasts.drain(..).map(|b| (index, b)));
        fn latest<T>(v: &mut Vec<T>) {
            v.drain(..v.len().saturating_sub(1024));
        }
        latest(&mut self.ai_hits);
        latest(&mut self.ai_shots);
        latest(&mut self.ai_blasts);
    }
    pub(crate) fn body(&self, body: u32) -> Option<&Target> {
        body.checked_sub(TARGET_BASE).and_then(|i| self.targets.get(i as usize))
    }
}

fn internal_edges(tris: &[Triangle]) -> Vec<u8> {
    let key = |a: Vec3, b: Vec3| {
        let q = |v: Vec3| (v * 1000.0).round().as_ivec3().to_array();
        let (x, y) = (q(a), q(b));
        if x < y { (x, y) } else { (y, x) }
    };
    let normal = |t: &Triangle| (t.vertices[1] - t.vertices[0]).cross(t.vertices[2] - t.vertices[0]).normalize_or_zero();
    let mut edges: std::collections::HashMap<_, Vec<usize>> = std::collections::HashMap::new();
    for (i, t) in tris.iter().enumerate() {
        for e in 0..3 {
            edges.entry(key(t.vertices[e], t.vertices[(e + 1) % 3])).or_default().push(i);
        }
    }
    tris.iter()
        .enumerate()
        .map(|(i, t)| {
            let n = normal(t);
            (0..3).fold(0u8, |bits, e| {
                let (a, b) = (t.vertices[e], t.vertices[(e + 1) % 3]);
                // Internal: shared with a coplanar or concave neighbour that faces the same side of the surface.
                let inside = edges[&key(a, b)].iter().any(|&j| {
                    let far = tris[j].vertices.iter().map(|v| (*v - a).dot(n)).fold(0.0f32, |m, d| if d.abs() > m.abs() { d } else { m });
                    j != i && far > -1e-3 && normal(&tris[j]).dot(n) > -0.999
                });
                bits | (u8::from(inside) << e)
            })
        })
        .collect()
}

/// The two forms the simulation needs: the characters' solver world (host frame) and the rigid bodies' triangles
/// (native frame).
pub(crate) fn worlds(tris: &[Triangle]) -> (tf_core::solver::StaticWorld, tf_core::physics::host::TriangleSoup) {
    const CELL: f32 = 8.0;
    let tris: Vec<Triangle> = tris
        .iter()
        .filter(|t| t.vertices.iter().all(|v| v.is_finite()) && (t.vertices[1] - t.vertices[0]).cross(t.vertices[2] - t.vertices[0]).length_squared() > 1e-10)
        .copied()
        .collect();
    let bits = internal_edges(&tris);
    let mut world = tf_core::solver::StaticWorld::new(tris.iter().map(|t| tf_core::solver::Triangle { vertices: t.vertices, surface: None }).collect());
    world.classes = tris.iter().map(|t| t.class).collect();
    world.internal_edges = bits.clone();
    let m = |v: Vec3| [v.x, v.y, -v.z];
    let soup = tris
        .iter()
        .zip(&bits)
        .map(|(t, b)| {
            let [v0, v1, v2] = t.vertices;
            // The mirror turns the winding: (v0, v2, v1), so edge 0 and edge 2 trade places.
            tf_core::physics::host::Tri::new([m(v0), m(v2), m(v1)], ((b & 1) << 2) | (b & 2) | ((b >> 2) & 1)).with_class(t.class)
        })
        .collect();
    (world.with_grid(CELL), tf_core::physics::host::TriangleSoup { tris: soup, ..default() }.with_grid(CELL))
}

/// Replaces the static world for every character, car and prop. Call between updates, e.g. when the host streams
/// another area in: keep everything within sight of the player, 180 m for flying.
pub fn set_world(world: &mut World, name: &str, tris: &[Triangle]) {
    level::set_host(name, tris);
    let reset = |c: &mut Control| {
        c.reset_worlds();
    };
    reset(&mut world.resource_mut::<Control>());
    world.resource_mut::<Shooting>().reset_world();
    let mut ai = world.resource_mut::<AiActors>();
    for a in &mut ai.actors {
        reset(&mut a.control);
        a.shooting.reset_world();
    }
    world.resource_mut::<Props>().reset_static_world();
}

/// The player's lockable target nearest to it stands in for the lab's neutral target in the specials that seek one.
pub(crate) fn nearest_target(host: &Host, from: Vec3) -> Option<Vec3> {
    host.targets.iter().filter(|t| t.lockable).map(|t| t.position).min_by(|a, b| a.distance_squared(from).total_cmp(&b.distance_squared(from)))
}

fn swing(c: &Control) -> Swing {
    c.rules.full_swing.then(|| (c.position, Quat::from_rotation_y(c.heading) * Vec3::Z))
}

/// FixedUpdate, after the player's attacks and the AI actors: the player's blows on the host's targets.
pub fn deliver(mut host: ResMut<Host>, combat: Res<Combat>, mut control: ResMut<Control>) {
    let host = &mut *host;
    host.shots.append(&mut control.host_fired);
    host.blasts.append(&mut control.host_blasts);
    let live: Vec<u32> = host.targets.iter().map(|t| t.id).collect();
    host.histories.retain(|(_, id), _| live.contains(id));
    let shots = std::mem::take(&mut control.host_shots);
    let (hits, fresh) = host.strike(0, &combat, shots, swing(&control));
    host.hits.extend(hits);
    // Heard on the player's next audio update.
    control.fresh_hits.extend(fresh);
}

/// After the native rig and its shake: the host's own view, for the stick, the aim ray and the effects.
pub fn override_camera(host: Res<Host>, mut control: ResMut<Control>, mut cameras: Query<&mut Transform, With<LabCamera>>) {
    let (Some(view), Ok(mut camera)) = (host.camera, cameras.single_mut()) else { return };
    let scale = control.scale_factor().max(1e-6);
    *camera = Transform { translation: view.translation * scale, rotation: view.rotation, scale: Vec3::ONE };
    if control.enabled {
        control.unshaken_camera = Some(*camera);
    }
}

/// Flat ground at y = 0, the world until the host sets one.
pub fn flat_ground() -> Vec<Triangle> {
    let c = |x: f32, z: f32| Vec3::new(x * 2000.0, 0.0, z * 2000.0);
    [[c(-1.0, -1.0), c(-1.0, 1.0), c(1.0, 1.0)], [c(-1.0, -1.0), c(1.0, 1.0), c(1.0, -1.0)]].map(|vertices| Triangle { vertices, class: class::TARMAC }).to_vec()
}

pub(crate) type SharedWorld = Arc<tf_core::solver::StaticWorld>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ground_is_solid_from_above_and_its_diagonal_is_internal() {
        let g = flat_ground();
        for t in &g {
            assert!((t.vertices[1] - t.vertices[0]).cross(t.vertices[2] - t.vertices[0]).y > 0.0);
        }
        let (world, soup) = worlds(&g);
        assert_eq!(world.internal_edges.iter().map(|b| b.count_ones()).collect::<Vec<_>>(), [1, 1]);
        for t in &soup.tris {
            let v = t.v.map(Vec3::from_array);
            assert!((v[1] - v[0]).cross(v[2] - v[1]).y > 0.0, "the mirrored triangle still faces up");
        }
        // By bounding box, last-listed first: both halves span the whole square.
        assert_eq!(world.query(Vec3::new(1.0, -1.0, 5.0), Vec3::new(2.0, 1.0, 6.0)), [1, 0]);
        assert!(world.query(Vec3::new(1.0, 1.0, 5.0), Vec3::new(2.0, 2.0, 6.0)).is_empty());
    }

    #[test]
    fn ridges_stay_edges_and_valleys_are_internal() {
        // A wall rising from the ground (valley) and a drop at the ground's end (ridge).
        let v = Vec3::new;
        let ground = Triangle { vertices: [v(0.0, 0.0, 0.0), v(0.0, 0.0, 4.0), v(4.0, 0.0, 0.0)], class: 1 };
        let wall = Triangle { vertices: [v(0.0, 0.0, 4.0), v(0.0, 0.0, 0.0), v(0.0, 4.0, 0.0)], class: 5 };
        let drop = Triangle { vertices: [v(0.0, 0.0, 0.0), v(4.0, 0.0, 0.0), v(0.0, -4.0, 0.0)], class: 1 };
        let bits = internal_edges(&[ground, wall, drop]);
        assert_eq!(bits[0], 0b001, "the valley edge only");
        assert_eq!(bits[1] & 1, 1);
        assert_eq!(bits[2], 0);
    }

    #[test]
    fn a_tall_target_is_covered_by_its_spheres() {
        let t = Target { id: 3, position: Vec3::new(0.0, 5.0, 0.0), radius: 1.0, half_height: 5.0, lockable: true, solid: true };
        let s: Vec<_> = t.spheres().collect();
        assert_eq!((s.first().unwrap().0.y, s.last().unwrap().0.y), (1.0, 9.0));
        assert!(s.windows(2).all(|w| w[1].0.y - w[0].0.y <= 1.0 + 1e-6));
        assert!((t.gap(Vec3::new(3.0, 5.0, 0.0)) - 3.0).abs() < 1e-6);
        // He stands 8 m before it and swings a pole that reaches 10 m, out to the side at the moment it counts.
        let foot = t.position - Vec3::new(0.0, t.half_height, 8.0);
        let swept = |up: f32, reach: f32, forward: Vec3| t.swept(foot + Vec3::new(reach, 2.0 * t.half_height + up, 0.0), 0.5, foot, forward);
        assert!(swept(5.0, 10.0, Vec3::Z));
        assert!(!swept(9.0, 10.0, Vec3::Z), "too high");
        assert!(!swept(5.0, 6.0, Vec3::Z), "too short");
        assert!(!swept(5.0, 10.0, Vec3::NEG_Z), "behind him");
    }
}
