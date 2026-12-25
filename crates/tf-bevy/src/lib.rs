//! The playable Transformers as a Bevy plugin: movement, transforming, driving, flight, melee, weapons, climbing,
//! throwing, damage, AI opponents, camera, animation, effects, HUD and audio, read from the user's own copy of the
//! 2007 PC game at run time. No game content ships with this crate.
//!
//! - A Bevy game adds [`TransformersPlugin`] and sets its input before [`TransformersSet::Input`] ends.
//! - Any other engine uses [`session::Session`] (no window, no GPU), directly or through the C library `tf-capi`.
//!
//! See docs/MODDING.md and docs/CONTRACT.md.
#![recursion_limit = "256"]
use bevy::image::CompressedImageFormats;
use bevy::prelude::*;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};
use tf_source::catalog::{Catalog, CharacterRecord};

pub mod actor;
pub mod actors;
pub mod attachments;
pub mod audio;
pub mod brain;
pub mod camera;
pub mod character;
pub mod combat;
pub mod course;
pub mod creature;
pub mod decals;
pub mod dress;
pub mod driving;
pub mod energon;
pub mod host;
pub mod hud;
pub mod hud_layer;
pub mod level;
pub mod lock;
pub mod native_material;
pub mod npc;
pub mod pad;
pub mod particles;
pub mod prompts;
pub mod props;
pub mod ribbons;
pub mod session;
pub mod sides;
pub mod shield;
pub mod shooting;
pub mod tick;
pub mod vehicle_fx;
pub mod vfx;
pub mod worldbars;

/// Every Transformer definition of the installed game and the one the player controls.
#[derive(Resource, Clone)]
pub struct Library {
    pub catalog: Catalog,
    /// Index into `candidates`.
    pub selected: usize,
    /// Indices into `catalog.characters`: the playable (non-human) definitions.
    pub candidates: Vec<usize>,
    pub entries: usize,
}

/// The camera the native rig drives and the effects face. Exactly one must exist.
#[derive(Component)]
pub struct LabCamera;

pub fn selected(lib: &Library) -> &CharacterRecord {
    &lib.catalog.characters[lib.candidates[lib.selected]]
}

/// Block-compressed formats the textures may stay in: the GPU's own, or every BC format when there is no renderer
/// (a host engine uploads them itself).
#[derive(Resource, Clone, Copy)]
pub struct TextureFormats(pub CompressedImageFormats);

/// Fixed-tick order. The host's own systems go in or before `Input` (set `pad::Pad::synthetic`, move the targets)
/// and after `Effects` (read events, poses and state).
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub enum TransformersSet {
    /// Host input for this tick.
    Input,
    /// The player's state machines, animation, movement and camera.
    Simulation,
    /// Weapons, props, AI actors, rigid bodies, sounds and damage.
    World,
    /// Pickups, prompts, shields, particles and trails.
    Effects,
}

/// What the plugin runs besides the player's character.
#[derive(Resource, Clone, Debug)]
pub struct Options {
    /// Simulation rate. The original's physics is tuned for 30.
    pub tick_hz: f64,
    /// Draw between ticks when the display runs faster than the simulation.
    pub interpolate: bool,
    pub audio: bool,
    /// The game's own HUD, prompts and world health bars.
    pub hud: bool,
    /// The lab's own scenery: neutral target sphere, throwable props on their lane, lab NPC.
    pub lab: bool,
    /// The game's own camera rig (false: the lab orbit camera).
    pub native_camera: bool,
    /// Lab NPC definition name.
    pub npc: Option<String>,
}

impl Default for Options {
    fn default() -> Self {
        Self { tick_hz: tick::PLAY_HZ, interpolate: true, audio: true, hud: true, lab: false, native_camera: true, npc: None }
    }
}

static LAB: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// The lab scene (testbed) instead of a host game's world: [`Options::lab`]. Process-wide, like the static world and
/// the light records: one plugin or session per process at a time.
pub fn lab() -> bool {
    LAB.load(std::sync::atomic::Ordering::Relaxed)
}

/// The lab draws its scene 0.4 above the simulation's ground; a host gets the simulation's own places.
pub(crate) fn lift() -> f32 {
    if lab() { 0.4 } else { 0.0 }
}

static CACHE_DIR: OnceLock<PathBuf> = OnceLock::new();

/// Where the derived indexes go (texture and scene name lookups, rebuilt when missing). Call before loading.
/// Default: `TF_CACHE_DIR`, else the research workspace this repository sits in, else the system's temporary folder.
pub fn set_cache_dir(dir: impl Into<PathBuf>) {
    let _ = CACHE_DIR.set(dir.into());
}

pub fn cache_dir() -> PathBuf {
    CACHE_DIR
        .get_or_init(|| {
            if let Some(dir) = std::env::var_os("TF_CACHE_DIR") {
                return dir.into();
            }
            let workspace = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../research/cache");
            if workspace.is_dir() { workspace } else { std::env::temp_dir().join("transformers-characters") }
        })
        .clone()
}

/// The user's verified install with its character catalog, ready to hand to a plugin or a session.
pub struct Game {
    pub source: Arc<tf_source::GameSource>,
    pub library: Library,
}

impl Game {
    /// Opens and verifies an installation. `None`: `TF_GAME_DIR`, else the default install folder.
    pub fn open(install: Option<PathBuf>) -> anyhow::Result<Self> {
        let root = install.or_else(|| std::env::var_os("TF_GAME_DIR").map(Into::into)).unwrap_or_else(|| tf_source::DEFAULT_INSTALL.into());
        let source = tf_source::GameSource::open(root)?;
        let catalog = tf_source::catalog::inspect(&source)?;
        anyhow::ensure!(catalog.errors.is_empty(), "catalog: {}", catalog.errors.join("; "));
        let candidates: Vec<usize> = catalog
            .characters
            .iter()
            .enumerate()
            .filter(|(_, c)| c.object.is_some() && c.directory.is_some() && !c.is_human())
            .map(|(i, _)| i)
            .collect();
        anyhow::ensure!(!candidates.is_empty(), "no character definitions");
        let entries = source.entries.len();
        Ok(Self { source: Arc::new(source), library: Library { catalog, selected: 0, candidates, entries } })
    }

    /// The definitions by name, in library order.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.library.names()
    }

    pub fn select(&mut self, name: &str) -> anyhow::Result<()> {
        self.library.selected = self.library.find(name).ok_or_else(|| anyhow::anyhow!("unknown character {name}"))?;
        Ok(())
    }
}

impl Library {
    /// The definition name at a list index.
    pub fn name(&self, i: usize) -> String {
        self.catalog.characters[self.candidates[i]].name.clone()
    }
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.candidates.iter().map(|i| self.catalog.characters[*i].name.as_str())
    }
    pub fn find(&self, name: &str) -> Option<usize> {
        self.names().position(|n| n.eq_ignore_ascii_case(name))
    }
}

/// Adds the characters to a Bevy app. Add it after `DefaultPlugins` (or the minimal set `session` uses).
pub struct TransformersPlugin {
    game: Mutex<Option<Game>>,
    pub options: Options,
}

impl TransformersPlugin {
    pub fn new(game: Game, options: Options) -> Self {
        Self { game: Mutex::new(Some(game)), options }
    }
}

fn hud_on(options: Res<Options>) -> bool {
    options.hud
}

impl Plugin for TransformersPlugin {
    fn build(&self, app: &mut App) {
        let game = self.game.lock().unwrap().take().expect("TransformersPlugin built twice");
        // In-game FPU mode: Direct3D runs the game at x87 24-bit precision (rotation kernel and sine
        // table verified against the 0x7f rotation oracle; the scalar sampler against the 0x7f one).
        tf_core::rotation::set_in_game_precision(true);
        let options = self.options.clone();
        tick::set_tick_hz(options.tick_hz);
        LAB.store(options.lab, std::sync::atomic::Ordering::Relaxed);
        if !options.lab && !level::active().is_some_and(|l| l.host) {
            level::set_host("flat ground", &host::flat_ground());
        }
        // The character light rig: the level's records, else The Suburbs'.
        if native_material::lights_path().is_none() {
            if let Err(e) = native_material::init_lights(&game.source) {
                error!("light records: {e:#}");
            }
        }
        app.insert_resource(Time::<Fixed>::from_duration(tick::tick_duration()))
            .insert_resource(audio::Sound::new(options.audio))
            .insert_resource(tick::RenderAlpha::new(options.interpolate))
            .insert_resource(camera::Native(options.native_camera))
            .insert_resource(npc::Npc::new(options.npc.clone()))
            .insert_resource(actors::AiActors::from_env())
            .insert_resource(options)
            .insert_resource(game.library)
            .insert_resource(character::Source(game.source))
            .init_resource::<host::Host>()
            .init_resource::<tick::TickInput>()
            .init_resource::<tick::Interp>()
            .init_resource::<tick::GameClock>()
            .init_resource::<tick::TickOverride>()
            .init_resource::<character::Preview>()
            .init_resource::<character::SharedTextureCache>()
            .init_resource::<actor::Control>()
            .init_resource::<combat::Combat>()
            .init_resource::<combat::Proxies>()
            .init_resource::<shooting::Shooting>()
            .init_resource::<hud::Hud>()
            .init_resource::<prompts::PromptHost>()
            .init_resource::<worldbars::WorldBars>()
            .init_resource::<shield::ShieldAssets>()
            .init_resource::<energon::Energon>()
            .init_resource::<vehicle_fx::VehicleFxStats>()
            .init_resource::<decals::Decals>()
            .init_resource::<pad::Pad>()
            .init_resource::<ribbons::Ribbons>()
            .init_resource::<lock::Lock>()
            .init_resource::<camera::CameraRig>()
            .init_resource::<particles::Particles>()
            .init_resource::<vfx::Vfx>()
            .init_resource::<attachments::Attachments>()
            .init_resource::<props::Props>()
            .init_resource::<dress::Dress>()
            .add_plugins((native_material::NativeMaterialPlugin, hud_layer::HudLayerPlugin, audio::plugin));
        app.configure_sets(
            FixedUpdate,
            (TransformersSet::Input, TransformersSet::Simulation, TransformersSet::World, TransformersSet::Effects).chain(),
        );
        app.add_systems(Startup, (character::start_shared_textures, combat::setup))
            // AI actors run the player's actor pipeline on their own resources (actors.rs).
            .add_systems(
                actors::ActorPipeline,
                (
                    character::refresh,
                    attachments::refresh,
                    // Event consumers 0x46bb00 at the head of the tick, before the states (actor-tick-order.md
                    // 2.3 step 8): they read the slots the previous tick's pose pass armed.
                    combat::resolve,
                    (actor::control, actor::climb_driver).chain(),
                    character::animate,
                    attachments::update,
                    (actor::apply_root_motion, character::vault_root, character::twist_waist, attachments::place, actor::recoil_scheduler).chain(),
                    actor::place,
                    shield::update,
                    vehicle_fx::update,
                    shooting::update,
                    props::update,
                    audio::update,
                )
                    .chain(),
            )
            .add_systems(actors::ActorPublish, (character::publish_affine, attachments::publish).chain())
            // After the HUD, so the radar counts a new NPC from the next tick on.
            .add_systems(FixedUpdate, npc::spawn.after(hud::update))
            // Fixed tick bookkeeping (tick.rs): input handed to the tick, drawn transforms put back to the
            // latest tick before it runs and recorded after it, the blend factor after the loop.
            .add_systems(PreUpdate, tick::gather.after(bevy::input::InputSystems))
            .add_systems(FixedFirst, (tick::begin, tick::restore, character::snapshot_poses, tick::game_clock))
            .add_systems(FixedLast, (tick::end, tick::snapshot, tick::collect_slowmo))
            .add_systems(RunFixedMainLoop, tick::alpha.in_set(RunFixedMainLoopSystems::AfterFixedMainLoop))
            .add_systems(PostUpdate, tick::apply.before(bevy::transform::TransformSystems::Propagate))
            // Gamepad with the game's PC pad layout (pad.rs), after Bevy's input update.
            .add_systems(PreUpdate, (pad::configure, pad::gather).after(bevy::input::InputSystems))
            .add_systems(FixedPreUpdate, (pad::update, pad::log).chain())
            // In-game HUD from gui\game_global.guic (hud.rs); F8 toggles it.
            .add_systems(FixedUpdate, (hud::spawn, hud::update).chain().run_if(hud_on))
            .add_systems(
                PostUpdate,
                (character::publish_affine, attachments::publish, npc::publish, actors::publish, dress::orient_faceons, particles::draw)
                    .chain()
                    .after(bevy::transform::TransformSystems::Propagate)
                    .before(bevy::camera::visibility::VisibilitySystems::CheckVisibility),
            )
            .add_systems(
                FixedUpdate,
                (
                    character::refresh,
                    attachments::refresh,
                    dress::attach,
                    // Event consumers 0x46bb00 at the head of the tick (see the AI pipeline).
                    combat::resolve,
                    (actor::control, actor::climb_driver).chain(),
                    character::animate,
                    attachments::update,
                    (actor::apply_root_motion, character::vault_root, character::twist_waist, attachments::place, actor::recoil_scheduler, actor::nitro_meter).chain(),
                    (actor::place, camera::follow, lock::update, camera::shake, host::override_camera, vehicle_fx::update).chain(),
                    driving::animate_wheels,
                    driving::light_visibility,
                )
                    .chain()
                    .in_set(TransformersSet::Simulation),
            )
            .add_systems(
                FixedUpdate,
                // Systems update 0x512580: every actor's update (the player's and the AI actors' controller solves with
                // their push / press callbacks, actor manager +0x14) runs before the world step 0x504460 of the same frame
                // [Observed, actor-tick-order.md 2.1], so the physics step follows every actor here (COLL-1 solve / step order).
                // actors::bodies (next tick's candidates: prop shapes and character capsules) after the step, so the next
                // solves see the bodies where this step left them, as natively.
                (shooting::update, props::update, npc::update, actors::run, host::deliver, props::physics, props::throw_distances, props::whoosh, actors::bodies, audio::update, props::thrown_hits, decals::update, combat::building_host)
                    .chain()
                    .in_set(TransformersSet::World),
            )
            .add_systems(
                FixedUpdate,
                (
                    // The pose-pass draw after every actor's tick (0x465690): the player's shield sees the AI's hits.
                    // Energon pickups after every actor (the AI death explosions request the drops).
                    (energon::update, energon::draw, prompts::tick, prompts::draw.run_if(hud_on), worldbars::draw.run_if(hud_on), shield::update, vfx::update).chain(),
                    (ribbons::update, particles::update).chain(),
                    attachments::audit,
                )
                    .chain()
                    .in_set(TransformersSet::Effects),
            );
    }

    /// The render device exists only once every plugin has finished.
    fn cleanup(&self, app: &mut App) {
        let formats = app.world().get_resource::<bevy::render::renderer::RenderDevice>().map_or(
            CompressedImageFormats::BC,
            |device| CompressedImageFormats::from_features(device.features()),
        );
        app.insert_resource(TextureFormats(formats));
    }
}

pub mod prelude {
    pub use super::{Game, LabCamera, Library, Options, TransformersPlugin, TransformersSet, actor::Control, host::{Hit, Host, Target, Triangle}, pad::Pad, selected};
}
