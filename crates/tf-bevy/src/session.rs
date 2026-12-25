//! The characters without a window or a GPU, for a game in any other engine (docs/CONTRACT.md): give it input,
//! collision and targets, step it, and read back the state, the hits, the camera and everything to draw.
//!
//! One session per process at a time (the static world, the light records and the tick rate are process-wide), used
//! from the thread that opened it.
use crate::host::{self, Hit, Host, Target, Triangle};
use crate::sides::{Choice, Foe, Form, Order};
use crate::native_material::{NativeMaterial, NativeParams};
use crate::{Game, LabCamera, Library, Options, TransformersPlugin, actor::Control, actors, character::Preview, pad::Pad, props::Props};
use bevy::asset::{AssetEvent, AssetId};
use bevy::camera::visibility::InheritedVisibility;
use bevy::ecs::message::MessageReader;
use bevy::mesh::skinning::{SkinnedMesh, SkinnedMeshInverseBindposes};
use bevy::prelude::*;
use bevy::render::{RenderPlugin, settings::{RenderCreation, WgpuSettings}};
use bevy::time::TimeUpdateStrategy;
use bevy::window::ExitCondition;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

static OPEN: AtomicBool = AtomicBool::new(false);

/// Releases the process-wide claim whichever way a session ends.
struct Claim;
impl Claim {
    fn take() -> anyhow::Result<Self> {
        anyhow::ensure!(!OPEN.swap(true, Ordering::AcqRel), "a session is already open in this process");
        Ok(Self)
    }
}
impl Drop for Claim {
    fn drop(&mut self) {
        OPEN.store(false, Ordering::Release);
    }
}

/// What the player's body is right now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Body {
    Robot,
    /// Between the forms.
    Transforming,
    Car,
    Helicopter,
    Jet,
}

#[derive(Debug, Clone, PartialEq)]
pub struct State {
    /// The definition the player started as (its robot form).
    pub character: String,
    /// The definition drawn now (`character`, or its vehicle form).
    pub model: String,
    pub body: Body,
    /// The original's state number (`tf_core::damage::state`).
    pub native_state: u8,
    /// This port's name of the state: `robot`, `attack`, `jump`, `climb`, `vehicle` ...
    pub phase: String,
    /// On foot: the point between the feet. In a vehicle: its body's origin.
    pub position: Vec3,
    /// Centre of the body, for a host camera or for aiming at the player.
    pub centre: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub health: f32,
    pub max_health: f32,
    pub dead: bool,
    /// Boost left, 0 to 1.
    pub nitro: f32,
    /// The free or locked aim point while on foot.
    pub aim: Option<Vec3>,
    /// The locked host target's id.
    pub locked: Option<u32>,
    pub holding: bool,
    pub weapon_slot: u8,
    /// Hits landed on the player since the session opened.
    pub hits_taken: u32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraState {
    /// Looks along its -Z, +Y up.
    pub transform: Transform,
    /// Vertical field of view, radians.
    pub fov: f32,
}

/// Blending of a draw.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Blend {
    Opaque,
    /// Discard below the cutoff.
    Mask(f32),
    Alpha,
    Add,
    Multiply,
    /// Destination x (1 - source alpha).
    Subtract,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    pub blend: Blend,
    /// 0: cull back faces, 1: cull front faces, 2: draw both.
    pub cull: u8,
    /// Texture ids: base, layer 1, specular, normal, environment cube. 0 = none.
    pub textures: [u32; 5],
    /// The original shader's parameters (native_material.wgsl).
    pub params: NativeParams,
}

/// One thing to draw this frame: characters, weapons, projectiles, props, effects.
#[derive(Debug, Clone, PartialEq)]
pub struct Draw {
    /// Stable while the thing exists.
    pub id: u64,
    pub mesh: u32,
    /// Grows whenever the mesh's vertices change (particles, trails): upload it again.
    pub mesh_revision: u32,
    pub material: Material,
    /// Skinned: the matrix of every joint the vertices index. Rigid: one matrix.
    pub skinned: bool,
    pub matrices: Vec<Mat4>,
    pub owner: Owner,
}

/// Whose body or weapon a draw is.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Owner {
    /// Nobody's: a prop, a projectile, an effect.
    #[default]
    Shared,
    Player,
    Ai(usize),
}

#[derive(Resource, Default)]
struct Revisions(HashMap<AssetId<Mesh>, u32>);

fn count_revisions(mut events: MessageReader<AssetEvent<Mesh>>, mut revisions: ResMut<Revisions>) {
    for e in events.read() {
        match e {
            AssetEvent::Modified { id } => *revisions.0.entry(*id).or_default() += 1,
            AssetEvent::Removed { id } => {
                revisions.0.remove(id);
            }
            _ => {}
        }
    }
}

struct Ids<A: Asset> {
    ids: HashMap<AssetId<A>, u32>,
    assets: HashMap<u32, AssetId<A>>,
    next: u32,
}
impl<A: Asset> Default for Ids<A> {
    fn default() -> Self {
        Self { ids: HashMap::new(), assets: HashMap::new(), next: 1 }
    }
}
impl<A: Asset> Ids<A> {
    fn id(&mut self, asset: AssetId<A>) -> u32 {
        *self.ids.entry(asset).or_insert_with(|| {
            let id = self.next;
            self.next += 1;
            self.assets.insert(id, asset);
            id
        })
    }
    /// Forgets the ids of dropped assets.
    fn prune(&mut self, assets: &Assets<A>) {
        self.ids.retain(|a, id| {
            let keep = assets.contains(*a);
            if !keep {
                self.assets.remove(id);
            }
            keep
        });
    }
}

#[derive(Debug, Clone)]
pub struct Config {
    /// Definition name (`Game::names`).
    pub character: String,
    pub position: Vec3,
    /// Radians about +Y, 0 = facing +Z.
    pub heading: f32,
    pub tick_hz: f64,
    /// Poses between ticks when `advance` runs faster than the ticks.
    pub interpolate: bool,
    /// Play the original's sounds on the default output device.
    pub audio: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self { character: "BumbleBee".into(), position: Vec3::ZERO, heading: 0.0, tick_hz: crate::tick::PLAY_HZ, interpolate: true, audio: false }
    }
}

fn describe(c: &Control, character: String, model: String, locked: Option<u32>) -> State {
    let body = match (&c.flight, &c.car) {
        (Some((spec, _)), _) => if spec.jet { Body::Jet } else { Body::Helicopter },
        (_, Some(_)) => Body::Car,
        _ if matches!(c.phase.as_str(), "to_vehicle" | "to_robot" | "transform_start" | "transform_land" | "vehicle_land" | "vehicle") => Body::Transforming,
        _ => Body::Robot,
    };
    let flip = crate::driving::mirror;
    let velocity = if let Some((_, air)) = &c.flight {
        flip(air.velocity)
    } else if let Some(sim) = &c.car {
        flip(Vec3::from_array(sim.car.velocity))
    } else {
        c.mover.map_or(Vec3::ZERO, |m| m.velocity)
    };
    let rotation = c.car_rotation.filter(|_| c.car.is_some() || c.flight.is_some()).unwrap_or(Quat::from_rotation_y(c.heading));
    State {
        character,
        model,
        body,
        native_state: crate::actor::native_state(c),
        phase: c.phase.clone(),
        position: c.position,
        centre: if matches!(body, Body::Robot) { c.body_centre() } else { c.position },
        rotation,
        velocity,
        health: c.victim.as_ref().map_or(0.0, |v| v.health),
        max_health: c.victim.as_ref().map_or(0.0, |v| v.max_health),
        dead: c.victim.as_ref().is_some_and(|v| v.dead),
        nitro: c.nitro_meter.held,
        aim: c.aim_point,
        locked,
        holding: c.holding,
        weapon_slot: c.weapon_slot,
        hits_taken: c.damage_stats.hits,
    }
}

pub struct Session {
    app: App,
    /// The robot definition the player was started as.
    selection: usize,
    meshes: Ids<Mesh>,
    images: Ids<Image>,
    _claim: Claim,
}

impl Session {
    /// Loads the character and puts it in play on flat ground at y = 0 until [`Session::set_world`].
    pub fn open(mut game: Game, config: Config) -> anyhow::Result<Self> {
        anyhow::ensure!((10.0..=240.0).contains(&config.tick_hz), "tick rate {} outside 10..240", config.tick_hz);
        let claim = Claim::take()?;
        game.select(&config.character)?;
        let selection = game.library.selected;
        let options = Options { tick_hz: config.tick_hz, interpolate: config.interpolate, audio: config.audio, hud: false, lab: false, native_camera: true, npc: None };
        crate::level::clear();
        let mut app = App::new();
        app.add_plugins(
            DefaultPlugins
                .build()
                .disable::<bevy::winit::WinitPlugin>()
                .disable::<bevy::log::LogPlugin>()
                .disable::<bevy::gilrs::GilrsPlugin>()
                .disable::<bevy::app::TerminalCtrlCHandlerPlugin>()
                .disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>()
                .set(TaskPoolPlugin { task_pool_options: TaskPoolOptions::with_num_threads(4) })
                .set(RenderPlugin { render_creation: RenderCreation::Automatic(Box::new(WgpuSettings { backends: None, ..default() })), ..default() })
                // A window record without a window: the aim and the zoom read its shape.
                .set(WindowPlugin { primary_window: Some(Window { resolution: (1280, 720).into(), ..default() }), exit_condition: ExitCondition::DontExit, ..default() }),
        )
        .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(1.0 / config.tick_hz)))
        .init_resource::<Revisions>()
        .add_plugins(TransformersPlugin::new(game, options))
        .add_systems(Last, count_revisions);
        app.world_mut().spawn((Camera3d::default(), Transform::from_xyz(0.0, 6.0, -12.0).looking_at(Vec3::Y * 4.0, Vec3::Y), LabCamera));
        app.finish();
        app.cleanup();
        let mut s = Self { app, selection, meshes: Ids::default(), images: Ids::default(), _claim: claim };
        s.enter(config.position, config.heading)?;
        // A host's world has places the original's levels never had.
        s.set_rules(host::Rules { unstick: true, limit_fall: true, ..default() });
        Ok(s)
    }

    fn tick(&mut self) {
        let dt = Duration::from_secs_f64(1.0 / crate::tick::tick_hz());
        self.app.insert_resource(TimeUpdateStrategy::ManualDuration(dt));
        self.app.update();
    }

    /// Loads the selected definition and starts play mode at a place.
    fn enter(&mut self, position: Vec3, heading: f32) -> anyhow::Result<()> {
        self.app.world_mut().resource_mut::<Library>().selected = self.selection;
        for _ in 0..4 {
            self.tick();
            if self.app.world().resource::<Preview>().selected == Some(self.selection) {
                break;
            }
        }
        if let Some(e) = self.error() {
            anyhow::bail!("{e}");
        }
        self.app.world_mut().resource_mut::<Control>().toggle = true;
        for _ in 0..4 {
            self.tick();
            if self.app.world().resource::<Control>().enabled {
                break;
            }
        }
        let control = self.app.world().resource::<Control>();
        anyhow::ensure!(control.enabled, "play mode did not start: {}", control.status);
        self.teleport(position, heading);
        self.tick();
        self.tick();
        Ok(())
    }

    /// The Bevy app behind the session, for anything this interface lacks.
    pub fn app(&mut self) -> &mut App {
        &mut self.app
    }

    /// Replaces the static world (host::set_world).
    pub fn set_world(&mut self, triangles: &[Triangle]) {
        host::set_world(self.app.world_mut(), "host", triangles);
    }

    /// The controller, held until the next call: buttons as `pad::bit`, sticks in -1..1 (right +, up +).
    pub fn set_input(&mut self, buttons: u16, left: Vec2, right: Vec2) {
        let clean = |v: Vec2| if v.is_finite() { v.clamp(Vec2::NEG_ONE, Vec2::ONE) } else { Vec2::ZERO };
        self.app.world_mut().resource_mut::<Pad>().synthetic = Some((buttons, clean(left), clean(right)));
    }

    /// The host's creatures as they are now (replaces the last list).
    pub fn set_targets(&mut self, targets: Vec<Target>) {
        self.app.world_mut().resource_mut::<Host>().targets = targets;
    }

    /// The host's own camera (None: the original's rig, read it with [`Session::camera`]).
    pub fn set_camera(&mut self, view: Option<Transform>) {
        self.app.world_mut().resource_mut::<Host>().camera = view;
    }

    pub fn teleport(&mut self, position: Vec3, heading: f32) {
        let world = self.app.world_mut();
        world.resource_mut::<Control>().place(position, heading);
        world.resource_mut::<crate::camera::CameraRig>().robot = None;
    }

    /// Another character at the same place, with full health.
    pub fn change_character(&mut self, name: &str) -> anyhow::Result<()> {
        let selection = self.app.world().resource::<Library>().find(name).ok_or_else(|| anyhow::anyhow!("unknown character {name}"))?;
        let (position, heading) = {
            let c = self.app.world().resource::<Control>();
            (c.position, c.heading)
        };
        if self.app.world().resource::<Control>().enabled {
            self.app.world_mut().resource_mut::<Control>().toggle = true;
            self.tick();
        }
        self.selection = selection;
        self.enter(position, heading)
    }

    /// Hits the player with one of the original's impacts (`IMPACT_MELEENORMAL_MED` ...) from a point.
    pub fn damage_player(&mut self, impact: &str, from: Vec3) -> anyhow::Result<()> {
        let world = self.app.world_mut();
        let impact = impact.to_ascii_uppercase();
        anyhow::ensure!(world.resource::<crate::combat::Combat>().knows_impact(&impact), "unknown impact {impact}");
        // Attacker size class 3 = the default of an ordinary robot.
        world.resource_mut::<Control>().incoming.push((impact, from, 3));
        Ok(())
    }

    /// What he and the AI Transformers do that the original does not. A new session has `unstick` and `limit_fall`.
    pub fn set_rules(&mut self, rules: host::Rules) {
        let world = self.app.world_mut();
        world.resource_mut::<Control>().rules = rules;
        for a in &mut world.resource_mut::<actors::AiActors>().actors {
            a.control.rules = rules;
        }
    }

    /// What the host's crosshair is on, until the next call (None: the original's own ray), and whether shots end there.
    pub fn set_aim(&mut self, at: Option<Vec3>, solid: bool) {
        let mut host = self.app.world_mut().resource_mut::<Host>();
        (host.aim, host.aim_solid) = (at, solid);
    }

    /// The host decides whom he aims at and strikes, until the next call.
    pub fn set_focus(&mut self, focus: host::Focus) {
        self.app.world_mut().resource_mut::<Host>().focus = focus;
    }

    /// What he takes at the next grab press; None: nothing of the host's is within reach.
    pub fn set_offer(&mut self, offer: Option<host::Offer>) {
        self.app.world_mut().resource_mut::<Control>().host_offer = offer;
    }

    /// The host's thing in his hands, and where they hold it seen from his feet and heading.
    pub fn load(&self) -> Option<(u32, Option<Mat4>)> {
        let c = self.app.world().resource::<Control>();
        c.host_load.map(|o| (o.id, c.host_grip))
    }

    /// What he has let go of since the last call, and whether he threw it.
    pub fn take_released(&mut self) -> Vec<(u32, bool)> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Control>().host_released)
    }

    /// What he held is gone.
    pub fn lose_load(&mut self) {
        let mut c = self.app.world_mut().resource_mut::<Control>();
        if let Some(o) = c.host_load.take() {
            c.host_released.push((o.id, false));
            c.knocked_release = true;
        }
    }

    /// Where the player's shots went off since the last call.
    pub fn take_blasts(&mut self) -> Vec<host::Blast> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Host>().blasts)
    }

    /// Everything the session has asked to be heard, for checks.
    pub fn sounds(&self) -> serde_json::Value {
        self.app.world().resource::<crate::audio::Sound>().dump()
    }

    /// Gives the player health back, up to the full.
    pub fn heal(&mut self, amount: f32) {
        if let Some(v) = self.app.world_mut().resource_mut::<Control>().victim.as_mut().filter(|v| !v.dead) {
            v.health = (v.health + amount.max(0.0)).min(v.max_health);
        }
    }

    /// The player's shots since the last call.
    pub fn take_shots(&mut self) -> Vec<host::Fired> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Host>().shots)
    }

    /// An AI Transformer with the original's fighting script. Returns its index.
    pub fn spawn_ai(&mut self, name: &str, position: Vec3) -> anyhow::Result<usize> {
        actors::spawn_at(self.app.world_mut(), name, position).map_err(anyhow::Error::msg)
    }

    /// Takes an AI Transformer out of the world. Its index goes to a later [`Session::spawn_ai`].
    pub fn remove_ai(&mut self, index: usize) -> bool {
        actors::remove_at(self.app.world_mut(), index)
    }

    /// An AI Transformer, in the same terms as the player. None: no such actor.
    pub fn ai_state(&self, index: usize) -> Option<State> {
        let w = self.app.world();
        let a = w.resource::<actors::AiActors>().actors.get(index).filter(|a| !a.removed)?;
        let lib = w.resource::<Library>();
        // The vehicle form is another definition; the model tells which one is drawn.
        let model = lib.name(a.preview.selected.unwrap_or(a.selection));
        let foe = match a.will.foe {
            Foe::Host(id) => Some(id),
            _ => None,
        };
        Some(describe(&a.control, a.name.clone(), model, foe))
    }

    fn ai(&mut self, index: usize) -> anyhow::Result<Mut<'_, actors::AiActors>> {
        let ai = self.app.world_mut().resource_mut::<actors::AiActors>();
        anyhow::ensure!(ai.actors.get(index).is_some_and(|a| !a.removed), "no AI actor {index}");
        Ok(ai)
    }

    /// Puts an AI Transformer on the player's side or back on the other. Friends do not hurt each other.
    pub fn set_ai_side(&mut self, index: usize, ally: bool) -> anyhow::Result<()> {
        self.ai(index)?.actors[index].will.ally = ally;
        Ok(())
    }

    /// Whom an AI Transformer fights: the nearest of the other side, or the one the host names, whatever its side.
    pub fn set_ai_foe(&mut self, index: usize, choice: Choice) -> anyhow::Result<()> {
        if let Choice::Host(Foe::Ai(other)) = choice {
            anyhow::ensure!(other != index, "an AI actor cannot fight itself");
            self.ai(other)?;
        }
        self.ai(index)?.actors[index].will.choice = choice;
        Ok(())
    }

    /// Whom it fights now.
    pub fn ai_foe(&mut self, index: usize) -> anyhow::Result<Foe> {
        Ok(self.ai(index)?.actors[index].will.foe)
    }

    /// What an AI Transformer does until the next order.
    pub fn order_ai(&mut self, index: usize, order: Order) -> anyhow::Result<()> {
        self.ai(index)?.actors[index].will.order = order;
        Ok(())
    }

    /// The form it takes as soon as it can.
    pub fn set_ai_form(&mut self, index: usize, form: Form) -> anyhow::Result<()> {
        self.ai(index)?.actors[index].will.form = form;
        Ok(())
    }

    /// [`Session::damage_player`] for an AI Transformer.
    pub fn damage_ai(&mut self, index: usize, impact: &str, from: Vec3) -> anyhow::Result<()> {
        let impact = impact.to_ascii_uppercase();
        anyhow::ensure!(self.app.world().resource::<crate::combat::Combat>().knows_impact(&impact), "unknown impact {impact}");
        self.ai(index)?.actors[index].control.incoming.push((impact, from, 3));
        Ok(())
    }

    /// Gives it health back, up to the full. The dead stay dead.
    pub fn heal_ai(&mut self, index: usize, amount: f32) -> anyhow::Result<()> {
        if let Some(v) = self.ai(index)?.actors[index].control.victim.as_mut().filter(|v| !v.dead) {
            v.health = (v.health + amount.max(0.0)).min(v.max_health);
        }
        Ok(())
    }

    pub fn teleport_ai(&mut self, index: usize, position: Vec3, heading: f32) -> anyhow::Result<()> {
        self.ai(index)?.actors[index].control.place(position, heading);
        Ok(())
    }

    /// [`Control::carry_vehicle`] for an AI Transformer. False: it is not in its vehicle form.
    pub fn carry_ai(&mut self, index: usize, position: Vec3, rotation: Quat, velocity: Vec3) -> anyhow::Result<bool> {
        Ok(self.ai(index)?.actors[index].control.carry_vehicle(position, rotation, velocity))
    }

    /// What the AI Transformers did to the host's targets since the last call, with the index of the one it was.
    pub fn take_ai_hits(&mut self) -> Vec<(usize, Hit)> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Host>().ai_hits)
    }

    pub fn take_ai_shots(&mut self) -> Vec<(usize, host::Fired)> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Host>().ai_shots)
    }

    pub fn take_ai_blasts(&mut self) -> Vec<(usize, host::Blast)> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Host>().ai_blasts)
    }

    /// A throwable object of the original: `block`, `pole`, `small` or a physobjtypes.ini name.
    pub fn spawn_prop(&mut self, name: &str, position: Vec3) {
        self.app.world_mut().resource_mut::<Props>().spawn_requests.push((name.into(), position));
    }

    /// Advances the host's frame time (clamped to 0.25 s) and returns the simulation ticks run.
    pub fn advance(&mut self, dt: f32) -> u32 {
        let dt = if dt.is_finite() { dt.clamp(0.0, 0.25) } else { 0.0 };
        let before = self.app.world().resource::<crate::tick::TickInput>().ticks;
        self.app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f32(dt)));
        self.app.update();
        (self.app.world().resource::<crate::tick::TickInput>().ticks - before) as u32
    }

    /// The first loading or simulation error, if any.
    pub fn error(&self) -> Option<String> {
        let w = self.app.world();
        let first = w.resource::<Preview>().error.clone();
        first.or_else(|| w.resource::<crate::combat::Combat>().error.clone()).or_else(|| w.resource::<Props>().error.clone()).or_else(|| w.resource::<actors::AiActors>().error.clone())
    }

    /// The player's hits on host targets since the last call.
    pub fn take_hits(&mut self) -> Vec<Hit> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Host>().hits)
    }

    pub fn state(&self) -> State {
        let w = self.app.world();
        let (c, lib) = (w.resource::<Control>(), w.resource::<Library>());
        let locked = w.resource::<crate::lock::Lock>().camera_target().and_then(|(e, _)| w.resource::<Host>().body(e)).map(|t| t.id);
        describe(c, lib.name(self.selection), lib.name(lib.selected), locked)
    }

    pub fn camera(&mut self) -> CameraState {
        let world = self.app.world_mut();
        let mut q = world.query_filtered::<(&GlobalTransform, &Projection), With<LabCamera>>();
        let (t, p) = q.single(world).expect("the session's camera");
        CameraState { transform: t.compute_transform(), fov: if let Projection::Perspective(p) = p { p.fov } else { 1.0 } }
    }

    /// The player's skeleton as drawn: bone name, parent and world matrix.
    pub fn bones(&self) -> Vec<(String, Option<usize>, Mat4)> {
        let w = self.app.world();
        let p = w.resource::<Preview>();
        p.joints
            .iter()
            .enumerate()
            .map(|(i, e)| (p.bone_names[i].clone(), p.parents[i], w.get::<GlobalTransform>(*e).map_or(Mat4::IDENTITY, |t| t.to_matrix())))
            .collect()
    }

    /// Everything visible this frame.
    pub fn draws(&mut self) -> Vec<Draw> {
        let world = self.app.world_mut();
        let mut owners: HashMap<Entity, Owner> = HashMap::new();
        owners.extend(world.resource::<Preview>().root.map(|e| (e, Owner::Player)));
        owners.extend(world.resource::<Control>().shield_drawn.root.map(|e| (e, Owner::Player)));
        for (i, a) in world.resource::<actors::AiActors>().actors.iter().enumerate() {
            owners.extend(a.preview.root.into_iter().chain(a.control.shield_drawn.root).map(|e| (e, Owner::Ai(i))));
        }
        let owner = |world: &World, mut e: Entity| loop {
            match (owners.get(&e), world.get::<ChildOf>(e)) {
                (Some(o), _) => return *o,
                (None, Some(up)) => e = up.parent(),
                (None, None) => return Owner::Shared,
            }
        };
        let mut query = world.query::<(
            Entity,
            &Mesh3d,
            Option<&MeshMaterial3d<NativeMaterial>>,
            Option<&MeshMaterial3d<StandardMaterial>>,
            &GlobalTransform,
            &InheritedVisibility,
            Option<&SkinnedMesh>,
        )>();
        let (meshes, images) = (world.resource::<Assets<Mesh>>(), world.resource::<Assets<Image>>());
        let (natives, standards) = (world.resource::<Assets<NativeMaterial>>(), world.resource::<Assets<StandardMaterial>>());
        let binds = world.resource::<Assets<SkinnedMeshInverseBindposes>>();
        let revisions = world.resource::<Revisions>();
        // Props have no record of their own: they take the characters' lights.
        let lit = natives.iter().map(|(_, m)| m.params).find(|p| p.flags2.w < 0.5 && p.light_color[0] != Vec4::ZERO).unwrap_or_default();
        let lights = NativeParams { opacities: Vec4::ONE, scene_ambient: lit.scene_ambient, light_dir: lit.light_dir, light_color: lit.light_color, ..default() };
        self.meshes.prune(meshes);
        self.images.prune(images);
        let mut out = Vec::new();
        for (entity, mesh, native, standard, at, visible, skin) in query.iter(world) {
            if !visible.get() || !meshes.contains(mesh.id()) {
                continue;
            }
            let mut texture = |h: &Option<Handle<Image>>| h.as_ref().map_or(0, |h| self.images.id(h.id()));
            let blend = |mode: AlphaMode| match mode {
                AlphaMode::Mask(c) => Blend::Mask(c),
                AlphaMode::Add | AlphaMode::Premultiplied => Blend::Add,
                AlphaMode::Multiply => Blend::Multiply,
                AlphaMode::Blend => Blend::Alpha,
                _ => Blend::Opaque,
            };
            let material = if let Some(m) = native.and_then(|h| natives.get(h.id())) {
                Material {
                    blend: if m.native_blend == 3 { Blend::Subtract } else { blend(m.alpha_mode) },
                    cull: m.cull.min(2),
                    textures: [texture(&m.base), texture(&m.layer1), texture(&m.specular), texture(&m.normal), texture(&m.env)],
                    params: m.params,
                }
            } else if let Some(m) = standard.and_then(|h| standards.get(h.id())) {
                let colour = Vec4::from_array(m.base_color.to_linear().to_f32_array());
                Material { blend: blend(m.alpha_mode), cull: 0, textures: [texture(&m.base_color_texture), 0, 0, 0, 0], params: NativeParams { flags: Vec4::new(f32::from(m.base_color_texture.is_some()), 0.0, 0.0, 0.0), layer0_diffuse: colour, ..lights } }
            } else {
                continue;
            };
            let matrices = match skin {
                Some(skin) => {
                    let Some(bind) = binds.get(&skin.inverse_bindposes) else { continue };
                    skin.joints.iter().zip(bind.iter()).map(|(j, b)| world.get::<GlobalTransform>(*j).map_or(Mat4::IDENTITY, |t| t.to_matrix()) * *b).collect()
                }
                None => vec![at.to_matrix()],
            };
            out.push(Draw {
                id: entity.to_bits(),
                mesh: self.meshes.id(mesh.id()),
                mesh_revision: revisions.0.get(&mesh.id()).copied().unwrap_or(0),
                material,
                skinned: skin.is_some(),
                matrices,
                owner: owner(world, entity),
            });
        }
        out
    }

    /// A mesh named by a draw. None once it is gone.
    pub fn mesh(&self, id: u32) -> Option<&Mesh> {
        self.app.world().resource::<Assets<Mesh>>().get(*self.meshes.assets.get(&id)?)
    }

    /// A texture named by a draw: block-compressed or plain data with its mip chain.
    pub fn texture(&self, id: u32) -> Option<&Image> {
        self.app.world().resource::<Assets<Image>>().get(*self.images.assets.get(&id)?)
    }
}
