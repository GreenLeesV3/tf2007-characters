//! Synthetic playground and installation inspector; source behavior is tracked separately.
#![recursion_limit = "256"]
use bevy::{
    prelude::*,
    render::view::screenshot::{Screenshot, save_to_disk},
    time::TimeUpdateStrategy,
};
use std::path::PathBuf;
mod course_run;
mod forms;
mod rehearsal;
mod root_probe;
mod session;
use tf_bevy::{
    Game, LabCamera, Library, Options, TransformersPlugin, TransformersSet, actor, actors, attachments, audio, camera, character, combat, course, creature,
    dress, driving, energon, hud, level, lock, native_material, npc, pad, particles, prompts, props, selected, shield, shooting, tick,
    worldbars,
};

#[derive(Resource)]
struct Harness {
    frame: u32,
    scenario: Option<String>,
    output: PathBuf,
    trace: Option<std::fs::File>,
    shot_frame: Option<u32>,
    initial_selection: usize,
    tour_results: Vec<serde_json::Value>,
    course_results: Vec<serde_json::Value>,
    flight_frames: u32,
    flight_jet: bool,
    flight_min_forward: f32,
    flight_min_altitude: f32,
    flight_max_altitude: f32,
    drive_max_speed: f32,
    drive_start: Option<Vec3>,
    drive_max_distance: f32,
    /// carturn: frame the turn timeline starts (car braked to rest).
    carturn_start: Option<u32>,
    /// digauto: (frame 300 dug, the attack press frame, the frame the dig left into state 8).
    dig_attack: (bool, Option<u32>, Option<u32>),
    /// carbrake: the frame S was first held.
    carbrake_start: Option<u32>,
    /// carhb nitro mode: the frame the cruise coast began (W released at 6.6 m/s).
    carhb_coast: Option<u32>,
    /// levelwall: the player's foot per tick from the start of the push.
    level_track: Vec<Vec3>,
    drive_frames: u32,
    skid_frames: u32,
    melee_phases: std::collections::BTreeSet<String>,
    melee_capture: Option<u32>,
    melee_step: u32,
    melee_step_frame: u32,
    melee_idle: u32,
    melee_done: Option<u32>,
    special_round: usize,
    /// Climb scenario: stage (0 walk-in/climb/vault, 1 re-attach, 2 jump off, 3 done), stage mark
    /// frame, roof foot height after the vault, attach frame of stage 1.
    /// Pickup scenario: round (0 block throw, 1 small drop, 2 pole attack + throw), stage, mark.
    /// NPC scenario: stage, stage mark, combo presses, lying seen, done frame.
    npc_stage: u8,
    npc_mark: u32,
    npc_combos: u32,
    npc_lying_seen: bool,
    npc_shot: bool,
    /// Frame the NPC shoot stage's Weapon1 hold started (after the camera is on the NPC).
    npc_fire: Option<u32>,
    npc_slam_pressed: bool,
    npc_done: Option<u32>,
    pickup_round: usize,
    /// Camera scenario marks: (label, yaw, distance, r).
    camera_marks: Vec<(&'static str, f32, f32, f32)>,
    pad_seen: std::collections::BTreeSet<String>,
    pad_car_speed: f32,
    pad_car_steer: f32,
    pickup_stage: u8,
    pickup_mark: u32,
    pickup_done: Option<u32>,
    pickup_e: Option<u32>,
    climb_stage: u8,
    climb_mark: u32,
    climb_roof: Option<f32>,
    climb_attach: Option<u32>,
    /// Foot height at the stick-driven attach, and how far the stick then climbed.
    climb_pad_foot: f32,
    /// Drawn pelvis against the actor: how far from its standing place (`climb_stand`) the vault ends, and its fastest
    /// change in the 0.4 s after it (m/s).
    climb_drawn: (f32, f32),
    climb_stand: Vec3,
    climb_body: Option<Vec3>,
    climb_at: Vec3,
    climb_vault_age: u32,
    climb_phase: String,
    /// Attached out of a jump; jumped again after coming off the wall.
    climb_from_jump: bool,
    climb_rejump: bool,
    climb_pad_rise: Option<f32>,
    climb_done: Option<u32>,
    /// aicar scenario: distance to the player when the AI starts driving, and the closest since.
    aicar_start: Option<f32>,
    /// aitols scenario: first frame in vehicle form, first frame back in robot form after it, distance then.
    aitols_vehicle: Option<u32>,
    aitols_robot: Option<(u32, f32)>,
    aicar_min_distance: f32,
    /// shield scenario: the frame of the flash screenshot.
    shield_flash_shot: Option<u32>,
    /// flydeath: the AI's flybackdie clip was seen.
    flydeath_clip: bool,
    /// rehit: timeline of player / drone changes, the last logged key, and the E press frame.
    rehit_log: Vec<serde_json::Value>,
    rehit_last: (String, String, i64, i64, i64),
    rehit_press: Option<u32>,
    /// aircrash: the frame the crash started, the frame it exploded, the crash body's lowest height (VEH-18).
    aircrash: (Option<u32>, Option<u32>, f32),
    /// carblock: the NPC's position when the car starts and the car's top speed (COLL-12).
    carblock: Option<(Vec3, f32)>,
    /// proppush: the Block prop's home and its position at the check (COLL-1).
    proppush: Option<(Vec3, Vec3)>,
    /// propmelee: the frame the walk stopped and the block's position then.
    propmelee: Option<(u32, Vec3)>,
    /// propblast: the target prop's position before the blast and after it settled.
    propblast: Option<(Vec3, Vec3)>,
    /// carprop (VEH-1): the box placed ahead of the car (lab position), its largest displacement, the car's
    /// speed just before the first shared island step and right after it.
    carprop: Option<(Vec3, f32)>,
    carprop_speeds: (f32, f32, u32),
    /// carprop: the largest per-step contact speed sum of the car's entity (0x50a620 +0x3c).
    carprop_contact_sum: f32,
    /// altanim: (recoil1 mapped at load, mapped after the combo POI, clip played by the hit, restored).
    altanim: (Option<String>, Option<String>, Option<String>, Option<String>),
    /// cardamage: health before / after the vehicle-form hit, the phase when it landed.
    cardamage: Option<(f32, f32, String, f32)>,
    special_booms: u32,
    special_g_end: u32,
    flyback_groups: Vec<String>,
    skid_entry_speed: f32,
    /// Heading at the first robot tick after the skid, the largest turn from it, and the walk / run ticks.
    skid_exit_heading: Option<u16>,
    skid_turn: u32,
    skid_steps: u32,
    /// Brawl scenario: the frame it is judged on (0 = no block roll won yet).
    brawl_end: u32,
    /// Pickup scenario: the drawn body's offset from the actor and the actor's place on the last tick, ticks since the
    /// last pickup-state clip, the largest jump in one tick (m) with its clip, the largest one the original also has
    /// (`pickup_native_slide`), and the largest turn just after a clip with no stick held.
    pickup_body: Option<(Vec3, Vec3, bool)>,
    pickup_native_slide: f32,
    pickup_since: u32,
    pickup_snap: (f32, String),
    pickup_exit_heading: u16,
    pickup_turn: u32,
}
#[derive(Component)]
struct Readout;

fn main() -> AppExit {
    let args: Vec<String> = std::env::args().collect();
    let scenario = args.iter().position(|a| a == "--autotest").map(|i| {
        args.get(i + 1)
            .expect("--autotest requires smoke, browse, walk, pose, play or tour")
            .clone()
    });
    if let Some(s) = &scenario {
        assert!(
            [
                "smoke",
                "browse",
                "walk",
                "pose",
                "play",
                "combat",
                "rehearsal",
                "dig-fail",
                "digauto",
                "blend",
                "root-motion",
                "jump",
                "forms",
                "course",
                "flight",
                "shoot",
                "drive",
                "skid",
                "melee",
                "climb",
                "pickup",
                "npc",
                "duel",
                "shield",
                "boss",
                "flydeath",
                "dronedeath",
                "energon",
                "rehit",
                "cardamage",
                "altanim",
                "propblast",
                "proppush",
                "propmelee",
                "proppress",
                "carblock",
                "carrunover",
                "aircrash",
                "airwall",
                "carprop",
                "loco",
                "combo",
                "kickcombo",
                "jumpslam",
                "jumpslamnpc",
                "cardrive",
                "carturn",
                "carbrake",
                "carsteer",
                "carhb",
                "airheli",
                "levelwall",
                "dodgelive",
                "dodgeaxes",
                "blockfire",
                "shockblock",
                "firelive",
                "fight",
                "defend",
                "aifight",
                "aiwave",
                "aiyard",
                "megcharge",
                "bombrun",
                "wallhit",
                "session",
                "ai",
                "brawl",
                "pickup-ai",
                "pickup-ai-creature",
                "knock",
                "camera",
                "pad",
                "keys",
                "aicar",
                "aitols",
                "carcar",
                "aiair",
                "aihover",
                "lock",
                "tour"
            ]
            .contains(&s.as_str()),
            "Unknown scenario {s}"
        );
    }
    let output = args
        .iter()
        .position(|a| a == "--shots")
        .map(|i| PathBuf::from(args.get(i + 1).expect("--shots requires directory")))
        .unwrap_or_else(|| {
            // Beside the repository in the development workspace, else its own ignored folder.
            let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
            let workspace = root.join("../../../research");
            if workspace.is_dir() { workspace.join("captures") } else { root.join("../../private/captures") }
        });
    let run_id = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("system clock")
        .as_millis();
    let output = output.join(format!("run-{run_id}"));
    let mut game = match Game::open(None) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("INSTALLATION ERROR: {e:#}");
            return AppExit::error();
        }
    };
    std::fs::create_dir_all(&output).expect("Capture directory");
    let excluded = game.library.catalog.characters.iter().filter(|c| c.is_human()).map(|c| serde_json::json!({"name":c.name,"config":c.config,"reason":"Human; outside user-requested Transformers scope"})).collect::<Vec<_>>();
    std::fs::write(
        output.join("scope.json"),
        serde_json::to_vec_pretty(
            &serde_json::json!({"included_definitions":game.library.candidates.len(),"excluded":excluded}),
        )
        .unwrap(),
    )
    .expect("Write scope manifest");
    println!(
        "TRANSFORMERS SCOPE: {} definitions; {} human definitions excluded",
        game.library.candidates.len(),
        excluded.len()
    );
    let trace = if scenario.is_some() || std::env::var_os("TF_TRACE").is_some() {
        Some(std::fs::File::create(output.join("trace.jsonl")).expect("Trace output"))
    } else {
        None
    };
    let wanted = std::env::var("TF_CHARACTER").unwrap_or_else(|_| "BumbleBee".into());
    game.select(&wanted).expect("Unknown TF_CHARACTER");
    let selected = game.library.selected;
    let mut app = App::new();
    // Scripted scenarios supply their own inputs. A controller left connected to
    // the host must not steer or fire between scripted steps.
    let mut plugins = DefaultPlugins.build();
    if scenario.is_some() {
        plugins = plugins.disable::<bevy::gilrs::GilrsPlugin>();
    }
    // Autotests stay silent unless TF_AUDIO=1 (requests are still resolved and counted).
    let audio_on = scenario.is_none() || std::env::var("TF_AUDIO").is_ok_and(|v| v == "1");
    // Gameplay runs in FixedUpdate at the tick rate whatever the display rate (tick.rs: 30 Hz in play, 60 Hz
    // in autotests, TF_TICK_HZ overrides). Autotests advance the clock by exactly one tick per frame and draw
    // the latest tick.
    let tick_hz = tick::choose_tick_hz(scenario.is_some());
    println!("TICK: {tick_hz} Hz simulation");
    // TF_FRAME_HZ=N (autotests): N display frames per second instead of one per tick, to check that the
    // simulation does not depend on the frame rate (the per-tick trace must not change).
    let frame_hz = std::env::var("TF_FRAME_HZ").ok().and_then(|v| v.parse::<f64>().ok()).filter(|v| *v > 0.0);
    if scenario.is_some() {
        let frame = frame_hz.map_or(std::time::Duration::from_secs_f64(1.0 / tick_hz), |hz| std::time::Duration::from_secs_f64(1.0 / hz));
        app.insert_resource(TimeUpdateStrategy::ManualDuration(frame));
    }
    let interpolate = (scenario.is_none() || frame_hz.is_some()) && !std::env::var("TF_INTERP").is_ok_and(|v| v == "0");
    // TF_LEVEL: a real level's collision (level.rs) before any world is built.
    level::init(&game.source).expect("TF_LEVEL");
    // The level's .rtl light records (TF_LEVEL, else The Suburbs) for the character light rig.
    native_material::init_lights(&game.source).expect("level lights");
    let options = Options {
        tick_hz,
        interpolate,
        audio: audio_on,
        hud: true,
        lab: true,
        native_camera: camera::Native::choose(scenario.as_deref()).0,
        // carblock needs a standing robot: the lab NPC defaults to BumbleBee there.
        npc: std::env::var("TF_NPC").ok().filter(|v| !v.is_empty()).or_else(|| match scenario.as_deref() {
            // carblock: any standing robot. carrunover: a robot without a boss filter (an AI BumbleBee's closed sonic
            // window zeroes every hit, 0x43aa40), so Jazz.
            Some("carblock") => Some("BumbleBee".to_string()),
            Some("carrunover") => Some("Jazz".to_string()),
            // jumpslamnpc: a creature victim without a boss filter.
            Some("jumpslamnpc") => Some("Jazz".to_string()),
            _ => None,
        }),
    };
    app
    .init_resource::<rehearsal::Rehearsal>()
    .init_resource::<root_probe::RootProbe>()
    .init_resource::<forms::FormsAudit>()
    .insert_resource(session::Session::load(&output))
    .insert_resource(session::Export::load())
    .insert_resource(Harness {
        frame: 0,
        scenario,
        output,
        trace,
        shot_frame: None,
        initial_selection: selected,
        tour_results: Vec::new(),
        course_results: Vec::new(),
        flight_frames: 0,
        flight_jet: false,
        flight_min_forward: f32::MAX,
        flight_min_altitude: f32::MAX,
        flight_max_altitude: f32::MIN,
        drive_max_speed: 0.0,
        drive_start: None,
        drive_max_distance: 0.0,
        carturn_start: None,
        dig_attack: (false, None, None),
        carbrake_start: None,
        carhb_coast: None,
        level_track: Vec::new(),
        drive_frames: 0,
        skid_frames: 0,
        melee_phases: Default::default(),
        melee_capture: None,
        melee_step: 0,
        melee_step_frame: 0,
        melee_idle: 0,
        melee_done: None,
        special_round: 0,
        npc_stage: 0,
        npc_mark: 0,
        npc_combos: 0,
        npc_lying_seen: false,
        npc_shot: false,
        npc_fire: None,
        npc_slam_pressed: false,
        npc_done: None,
        pickup_round: 0,
        camera_marks: Vec::new(),
        pad_seen: Default::default(),
        pad_car_speed: 0.0,
        pad_car_steer: 0.0,
        pickup_stage: 0,
        pickup_mark: 0,
        pickup_done: None,
        pickup_e: None,
        climb_stage: 0,
        climb_mark: 0,
        climb_roof: None,
        climb_attach: None,
        climb_pad_foot: 0.0,
        climb_drawn: (0.0, 0.0),
        climb_stand: Vec3::ZERO,
        climb_body: None,
        climb_at: Vec3::ZERO,
        climb_vault_age: u32::MAX,
        climb_phase: String::new(),
        climb_from_jump: false,
        climb_rejump: false,
        climb_pad_rise: None,
        climb_done: None,
        aicar_start: None,
        aitols_vehicle: None,
        aitols_robot: None,
        aicar_min_distance: f32::MAX,
        shield_flash_shot: None,
        flydeath_clip: false,
        rehit_log: Vec::new(),
        rehit_last: Default::default(),
        rehit_press: None,
        altanim: (None, None, None, None),
        propblast: None,
        proppush: None,
        propmelee: None,
        carblock: None,
        aircrash: (None, None, f32::MAX),
        carprop: None,
        carprop_speeds: (0.0, 0.0, 0),
        carprop_contact_sum: 0.0,
        cardamage: None,
        special_booms: 0,
        special_g_end: 0,
        flyback_groups: Vec::new(),
        skid_entry_speed: 0.0,
        skid_exit_heading: None,
        skid_turn: 0,
        skid_steps: 0,
        brawl_end: 0,
        pickup_body: None,
        pickup_native_slide: 0.0,
        pickup_since: u32::MAX,
        pickup_snap: (0.0, String::new()),
        pickup_exit_heading: 0,
        pickup_turn: 0,
    })
    .insert_resource(ClearColor(Color::srgb(0.025, 0.038, 0.055)))
    .insert_resource(GlobalAmbientLight {
        color: Color::srgb(0.65, 0.72, 0.8),
        // LAB ambient for non-native (StandardMaterial) draws only; the native material
        // takes its rig from the level's .rtl records.
        brightness: 360.0,
        ..default()
    })
    .add_plugins(plugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Transformers 2007 | Character engineering lab".into(),
            // TF_WINDOW=WxH overrides the lab window (harness: HUD comparisons at the game's size).
            resolution: std::env::var("TF_WINDOW")
                .ok()
                .and_then(|v| v.split_once('x').and_then(|(w, h)| Some((w.trim().parse::<u32>().ok()?, h.trim().parse::<u32>().ok()?))))
                .unwrap_or((1280, 800))
                .into(),
            ..default()
        }),
        ..default()
    }))
    .add_plugins(TransformersPlugin::new(game, options))
    .add_systems(Startup, (setup, course::spawn_visual, level::spawn_visual, level::place_player))
    .add_systems(Last, (report_hitches, tick::frame_log))
    .add_systems(FixedFirst, session::force_dt.before(tick::game_clock))
    .add_systems(FixedPreUpdate, session::feed.before(pad::update))
    .add_systems(FixedLast, (session::record, session::export))
    .add_systems(FixedUpdate, (session::setup, session::export_place, inject_scenario, forms::drive, input).chain().in_set(TransformersSet::Input))
    .add_systems(FixedUpdate, course::scale_visual.after(TransformersSet::Simulation).before(TransformersSet::World))
    .add_systems(FixedUpdate, (readout, capture).chain().after(TransformersSet::Effects))
    .run()
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let ground = materials.add(Color::srgb(0.085, 0.11, 0.14));
    let metal = materials.add(Color::srgb(0.18, 0.24, 0.29));
    let amber = materials.add(Color::srgb(0.48, 0.31, 0.12));
    let blue = materials.add(Color::srgb(0.12, 0.3, 0.43));
    let lab_scene = level::active().is_none();
    if lab_scene { commands.spawn((
        // LAB: wide visible floor so driving and flight stay over ground (physics floor +-2000).
        Mesh3d(meshes.add(Cuboid::new(8000.0, 0.5, 8000.0))),
        MeshMaterial3d(ground),
        Transform::from_xyz(0.0, -0.25, 0.0),
    )); }
    for n in (-8..=8).filter(|_| lab_scene) {
        for axis in 0..2 {
            let (size, pos) = if axis == 0 {
                (
                    Vec3::new(160.0, 0.015, 0.04),
                    Vec3::new(0.0, 0.01, n as f32 * 10.0),
                )
            } else {
                (
                    Vec3::new(0.04, 0.015, 160.0),
                    Vec3::new(n as f32 * 10.0, 0.01, 0.0),
                )
            };
            commands.spawn((
                Mesh3d(meshes.add(Cuboid::from_size(size))),
                MeshMaterial3d(metal.clone()),
                Transform::from_translation(pos),
            ));
        }
    }
    if lab_scene { commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(7.0, 0.3))),
        MeshMaterial3d(blue.clone()),
        Transform::from_xyz(0.0, 0.15, 0.0),
    )); }
    for i in (0..5).filter(|_| lab_scene) {
        let h = 2.0 + i as f32 * 3.0;
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(5.0, h, 5.0))),
            MeshMaterial3d(metal.clone()),
            Transform::from_xyz(18.0 + i as f32 * 8.0, h * 0.5, -16.0),
        ));
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(3.0, 3.0, 3.0))),
            MeshMaterial3d(amber.clone()),
            Transform::from_xyz(-15.0 - i as f32 * 7.0, 1.5, -22.0),
        ));
    }
    if lab_scene { commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(12.0, 0.5, 25.0))),
        MeshMaterial3d(blue),
        Transform::from_xyz(25.0, 3.5, 20.0).with_rotation(Quat::from_rotation_x(-0.27)),
    )); }
    commands.spawn((
        DirectionalLight {
            illuminance: 12000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_rotation(Quat::from_euler(EulerRot::XYZ, -0.8, -0.6, 0.0)),
    ));
    commands.spawn((
        Camera3d::default(),
        // On a level the lab camera starts behind the spawn (display scale ~1; the native camera
        // takes over once control is enabled).
        {
            let spawn = level::spawn_foot().unwrap_or(Vec3::ZERO);
            let (eye, at) = if level::active().is_some() { (spawn + Vec3::new(0.0, 12.0, -22.0), spawn + Vec3::Y * 3.0) } else { (Vec3::new(25.0, 15.0, 30.0), Vec3::new(-6.0, 5.0, 0.0)) };
            Transform::from_translation(env_vec3("TF_CAMERA", eye)).looking_at(env_vec3("TF_LOOK_AT", at), Vec3::Y)
        },
        LabCamera,
    ));
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                left: px(22),
                top: px(120),
                width: px(455),
                padding: UiRect::all(px(18)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.025, 0.035, 0.05, 0.94)),
        ))
        .with_children(|parent| {
            parent.spawn((
                Text::new("Loading source inventory"),
                TextFont::from_font_size(15.0),
                TextColor(Color::srgb(0.65, 0.7, 0.74)),
                Readout,
            ));
        });
    commands.spawn((
        Text::new("TRANSFORMERS / 2007\nCHARACTER ENGINEERING LAB"),
        TextFont::from_font_size(22.0),
        TextColor(Color::srgb(0.6, 0.65, 0.7)),
        Node {
            position_type: PositionType::Absolute,
            right: px(24),
            top: px(24),
            ..default()
        },
    ));
    commands.spawn((Text::new("TAB inspect/play | game keys: WASD move | E attack | Q grab | Space jump | Shift block | mouse look, LMB/RMB fire, MMB lock, wheel transform | F5 reset target\n[ / ] character | F12 capture + state | Esc exit | F8 game HUD | TF_LAB_KEYS=1: lab keys | Native behavior subset; full parity pending"),TextFont::from_font_size(13.0),TextColor(Color::srgb(0.6,0.65,0.7)),Node {position_type:PositionType::Absolute,right:px(24),top:px(86),max_width:px(560),..default()}));
}
fn env_vec3(name: &str, default: Vec3) -> Vec3 {
    let Ok(raw) = std::env::var(name) else {
        return default;
    };
    let values = raw
        .split(',')
        .map(|n| {
            n.trim()
                .parse::<f32>()
                .expect("camera components must be numeric")
        })
        .collect::<Vec<_>>();
    assert!(
        values.len() == 3 && values.iter().all(|v| v.is_finite()),
        "{name} requires three finite comma-separated numbers"
    );
    Vec3::new(values[0], values[1], values[2])
}

/// The brawl's AI won a BlockRequest roll and entered BlockAttackBegin.
fn brawl_blocked(ai: &actors::AiActors) -> bool {
    ai.actors.first().and_then(|a| a.brain.as_ref()).is_some_and(|(r, _)| r.entered.iter().any(|e| e.eq_ignore_ascii_case("BlockAttackBegin")))
}

fn a_phase(ai: &actors::AiActors) -> String {
    ai.actors.first().map(|a| a.control.phase.clone()).unwrap_or_default()
}

fn inject_scenario(
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mut h: ResMut<Harness>,
    lib: Res<Library>,
    mut actor: ResMut<actor::Control>,
    preview: Res<character::Preview>,
    mut rehearsal: ResMut<rehearsal::Rehearsal>,
    shooting: Res<shooting::Shooting>,
    combat: Res<combat::Combat>,
    cameras: Query<&Transform, With<LabCamera>>,
    npc: Res<npc::Npc>,
    mut ai: ResMut<actors::AiActors>,
    (mut camera_rig, mut pad, mut props): (ResMut<camera::CameraRig>, ResMut<pad::Pad>, ResMut<props::Props>),
    mut model_shot: Local<Option<u32>>,
) {
    h.frame += 1;
    if h.frame == 1 {
        // Native keyboard sets (pad.rs): interactive play unless TF_LAB_KEYS=1; the `keys` scenario.
        // Their bindings: the user's Mappings.dat in interactive play, TF_MAPPINGS for any run.
        pad.bindings = std::sync::Arc::new(pad::Bindings::load(h.scenario.is_none()));
        pad.native_keys = match h.scenario.as_deref() {
            None => !std::env::var("TF_LAB_KEYS").is_ok_and(|v| v == "1"),
            Some(s) => s == "keys" || s == "dodgelive" || s == "dodgeaxes" || s == "blockfire" || s == "shockblock" || s == "firelive" || s == "loco" || s == "combo" || s == "kickcombo" || s == "cardrive" || s == "carblock" || s == "carrunover" || s == "carturn" || s == "carbrake" || s == "carsteer" || s == "carhb" || s == "airheli" || s == "fight" || s == "defend" || s == "energon" || s == "rehit" || s == "aifight" || s == "aiwave" || s == "aiyard" || s == "megcharge",
        };
    }
    if h.scenario.as_deref() == Some("firelive") {
        // Live fire comparison (research/captures/live/fire1.csv, BumbleBee, native keyboard + mouse): LMB held
        // 4 s (BumbleBeeMachineGun, slot 0), 3 s off, RMB held 4 s (BumbleBeePlasma, slot 1), 3 s off.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let t = f as i64 - 120;
        let mut m = Vec::new();
        if (0..240).contains(&t) { m.push(MouseButton::Left); }
        if (420..660).contains(&t) { m.push(MouseButton::Right); }
        pad.kbm_synthetic = (f > 61).then_some((Vec::new(), m, Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("dodgelive") {
        // Live dodge comparison (research/captures/live/dodge1-3.csv, BumbleBee, native keyboard): W double
        // taps 0.1 / 0.1 / 0.1 s, gap 0.25, a 0.4 s first press, gap 0.4 (no dodge), a chained second double
        // tap 0.3 s after the first; then strafing (LMB held 1 s first): W double tap (strafe_dodge_n), S
        // double tap (strafe_dodge_s), Space (strafe jump). 60 Hz ticks; 3 s apart.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let t = f as i64 - 120;
        let tap = |at: i64, len: i64| (at..at + len).contains(&t);
        let mut k = Vec::new();
        let mut m = Vec::new();
        // (start, first press, gap, second press) in ticks.
        for (s, a, g, b) in [(0, 6, 6, 6), (180, 6, 15, 6), (360, 24, 6, 6), (570, 6, 24, 6), (750, 6, 6, 6), (750 + 18 + 18, 6, 6, 6)] {
            if tap(s, a) || tap(s + a + g, b) { k.push(KeyCode::KeyW); }
        }
        if (960..1140).contains(&t) || (1230..1410).contains(&t) || (1500..1680).contains(&t) { m.push(MouseButton::Left); }
        if tap(1020, 6) || tap(1032, 6) { k.push(KeyCode::KeyW); }
        if tap(1290, 6) || tap(1302, 6) { k.push(KeyCode::KeyS); }
        if tap(1560, 3) { k.push(KeyCode::Space); }
        pad.kbm_synthetic = (f > 61).then_some((k, m, Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("blockfire") {
        // COMB-14 / COMB-3 (live: research/captures/live/blockfire_*.csv, the same native-keyboard script): Shift
        // (block) held 1.0 s at 0, tapped 0.1 s at 3 s, held 2.0 s at 5 s; LMB tapped 0.1 s at 9 s and 12 s, held
        // 1.0 s at 15 s. 60 Hz ticks from 120.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let t = f as i64 - 120;
        let mut k = Vec::new();
        let mut m = Vec::new();
        if (0..60).contains(&t) || (180..186).contains(&t) || (300..420).contains(&t) { k.push(KeyCode::ShiftLeft); }
        if (540..546).contains(&t) || (720..726).contains(&t) || (900..960).contains(&t) { m.push(MouseButton::Left); }
        // TF_BLOCKFIRE_COUNTER=1: an attack (E, the native set) tap 0.1 s into the 2 s block hold -> the block counter
        // (live batch 28: 0xd when the block clip is primary, blockcounter 0.90 s).
        if std::env::var("TF_BLOCKFIRE_COUNTER").is_ok_and(|v| v == "1") && (306..312).contains(&t) { k.push(KeyCode::KeyE); }
        pad.kbm_synthetic = (f > 61).then_some((k, m, Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("shockblock") {
        // The push timer A+0x434 with the skid flag (0x404c80 flag 1 from the blocked SHOCKWAVE knock-back 0x44f1e3):
        // Shift (block) held from 1 s to 4 s, a LAB IMPACT_SHOCKWAVE hit from 4 units ahead at 2 s.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let t = f as i64 - 120;
        if t == 60 {
            actor.lab_hit("IMPACT_SHOCKWAVE");
        }
        let k = if (0..180).contains(&t) { vec![KeyCode::ShiftLeft] } else { Vec::new() };
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("dodgeaxes") {
        // MOVE-5 off-axis dodges (live: research/captures/live/dodgeaxes_*.csv, the same native-keyboard script):
        // double taps of 0.1 s / 0.1 s / 0.1 s, 3 s apart: D, W+D, A; then strafing (LMB held from 1.0 s before):
        // D and W+D. 60 Hz ticks from 120.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let t = f as i64 - 120;
        let tap = |at: i64| (at..at + 6).contains(&t) || (at + 12..at + 18).contains(&t);
        let mut k = Vec::new();
        let mut m = Vec::new();
        if tap(0) || tap(360) { k.push(KeyCode::KeyD); }
        if tap(180) { k.push(KeyCode::KeyW); k.push(KeyCode::KeyD); }
        if tap(360) { k.retain(|x| *x != KeyCode::KeyD); k.push(KeyCode::KeyA); }
        if (540..1080).contains(&t) { m.push(MouseButton::Left); }
        if tap(600) { k.push(KeyCode::KeyD); }
        if tap(840) { k.push(KeyCode::KeyW); k.push(KeyCode::KeyD); }
        pad.kbm_synthetic = (f > 61).then_some((k, m, Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("levelwall") {
        // Real level collision vs the live game (kd-terrain.md 5, terrain2.jsonl): The Suburbs, from the
        // live sample at 10.506 s (centre (189.847, 3.072, 148.715)), run along the live command
        // (-11.436, -11.037) into the slanted wall and the corner where live stopped at
        // (183.931, 3.549, 148.087).
        let f = h.frame;
        if f == 1 {
            assert!(level::active().is_some(), "levelwall needs TF_LEVEL=demotranquility");
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let native_dir = Vec3::new(-11.436_477, 0.0, -11.036_832).normalize();
        if f == 62 {
            actor.teleport = Some(Vec3::new(189.846_73, 3.071_662_7 - 2.30375, -148.715_36));
            // Heading in the lab frame (as the climb scenario), and the camera rig rebuilt behind it.
            let lab_dir = Vec3::new(native_dir.x, 0.0, -native_dir.z);
            let u = ((lab_dir.x.atan2(lab_dir.z) * (65536.0 / std::f32::consts::TAU)).round() as i32) as u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
            camera_rig.robot = None;
        }
        for shot in [66u32, 200, 336] {
            if f == shot { keys.press(KeyCode::F12); }
            if f == shot + 1 { keys.release(KeyCode::F12); }
        }
        if (70..330).contains(&f) {
            actor.stick_override = Some((Vec3::new(native_dir.x, 0.0, -native_dir.z), 1.0));
            h.level_track.push(actor.position);
        } else if f == 330 {
            actor.stick_override = None;
        }
        return;
    }
    if h.scenario.as_deref() == Some("carcar") {
        // VEH-1 car vs car: as aicar, but the player transforms to its car (T) and stays parked, so the AI car drives
        // into it: both mirrors pair, share an island and step together (props::step_car co-step).
        if h.frame == 80 {
            keys.press(KeyCode::KeyT);
        }
        if h.frame == 81 {
            keys.release(KeyCode::KeyT);
        }
    }
    if matches!(h.scenario.as_deref(), Some("aicar") | Some("carcar") | Some("aiair") | Some("aihover") | Some("aitols")) {
        // AI driving (ai-vehicles.md): Barricade runs vehicle.scp (a global script), transforms to its
        // car, parks, then CarDrive gotoopponent overshoot 55 at 90 mph at the standing player.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some(match h.scenario.as_deref() { Some("aiair") => "Starscream", Some("aihover") => "Blackout", Some("aitols") => "DronePickupTruck", _ => "Barricade" }.into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 80.0));
            ai.script = Some(if h.scenario.as_deref() == Some("aihover") { "HoverAttack" } else { "Vehicle" }.into());
            if h.scenario.as_deref() == Some("aitols") {
                // Default.scp (Rules.scp): RuleVehicle = TolsRemainAsCar, RuleCombat = TolsRemainAsRobot with the module
                // band 65 +- 35 m (tf_core::tols): 130 m out it is past the 100 m edge, so after its first 4 s it goes car.
                // An ordinary drone: Barricade (category 11) is held a robot by the boss gate 0x4059d0 while it has a target.
                ai.spawn_at = Some(Vec3::new(0.0, 0.0, 130.0));
                ai.script = Some("Default".into());
            }
        }
        if h.scenario.as_deref() == Some("aitols") {
            if let Some(a) = ai.actors.first() {
                let vehicle = a.control.phase == "vehicle";
                if vehicle && h.aitols_vehicle.is_none() {
                    h.aitols_vehicle = Some(h.frame);
                }
                if h.aitols_vehicle.is_some() && h.aitols_robot.is_none() && a.control.phase == "robot" {
                    h.aitols_robot = Some((h.frame, (a.control.position - actor.position).length()));
                }
            }
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if let Some(a) = ai.actors.first() {
            let d = (a.control.position - actor.position).with_y(0.0).length();
            if a.control.car.is_some() || a.control.flight.is_some() {
                h.aicar_min_distance = h.aicar_min_distance.min(d);
                if h.aicar_start.is_none() && a.control.car_ai.is_some_and(|c| matches!(c, actor::CarAi::Drive { .. })) {
                    h.aicar_start = Some(d);
                }
            }
        }
        for shot in [400, 700] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("lock") {
        // Target lock (targeting.md): an AI drone about 45 ahead; soft lock without input, then LB
        // (synthetic pad L1) for the hard lock and the camera lock turn.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 45.0));
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        // Then the car (COMB-10 vehicle locks): Y transforms at 450; RT held 650..720 latches the ground weapon
        // lock (profile 3 into the controller slot) and fires the vehicle gun at the drone.
        let held = if (300..420).contains(&h.frame) {
            pad::bit::L1
        } else if (450..640).contains(&h.frame) && actor.phase == "robot" && h.frame % 6 < 3 {
            // Y taps until the robot is free to transform (the drone's shots can hold it in recoil).
            pad::bit::RUP
        } else if (650..720).contains(&h.frame) {
            pad::bit::R2
        } else {
            0
        };
        pad.synthetic = (h.frame > 61).then_some((held, Vec2::ZERO, Vec2::ZERO));
        for shot in [250, 400] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("combo") {
        // Live combo comparison (research/captures/live/combo_bb2.csv): native keyboard E taps of 3 frames:
        // one at 120; three 0.25 s apart from 270; three 0.5 s apart from 510.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            // Face the open lane of the lab course (the lab camera's direction) so lunges are measurable.
            let u = 41131u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        let taps = [120u32, 270, 285, 300, 510, 540, 570];
        let mut k = Vec::new();
        if taps.iter().any(|&t| (t..t + 3).contains(&f)) {
            k.push(KeyCode::KeyE);
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, false));
        return;
    }
    if matches!(h.scenario.as_deref(), Some("jumpslam") | Some("jumpslamnpc")) {
        // General-events.md 6 item 6: BumbleBee's jump slam next to the neutral dummy (centre (0, 3, 7), radius 1.5).
        // Jump at 90, attack (J, the lab's native E) at 105 while airborne: jump_slam's `ACTIVATEPOIONCE right_fist 0
        // GENERAL SLAM 4` arms the slot, held until touchdown with the fist within 1.0 of the origin height, then one
        // area MELEESLAM_MIN pass (R 18) reaches the dummy 7 m away.
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true),
            (61, KeyCode::Tab, false),
            (90, KeyCode::Space, true),
            (91, KeyCode::Space, false),
            (105, KeyCode::KeyJ, true),
            (107, KeyCode::KeyJ, false),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key); } else { keys.release(key); }
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("kickcombo") {
        // Live contextual kick (research/captures/live/combo_bc.csv, Barricade, The Hunt for Sam Witwicky): with a
        // kickable object ahead the first attack press plays kick1 (init 0x43afc0 auto-kick). The robot stands
        // 5 m before the first lab prop facing it [LAB: the prop stands in for the mask-0x80 entity]; native E
        // taps of 3 frames 0.25 s apart at 120 / 135 / 150 (the live fast triple), then one tap at 360.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            let fwd = course::forward();
            let heading = fwd.x.atan2(fwd.z).rem_euclid(std::f32::consts::TAU);
            let u = (heading / std::f32::consts::TAU * 65536.0) as u32 as u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
            // The robot stands 2.0 m to the side of the prop's line: still inside the 3.0 auto-kick radius, out of the
            // kick's path (COMB-30: with the prop straight ahead the capsule ran into it and the lunge came out 20 %
            // short). Probe TF_KICK_SIDE (m) overrides the offset.
            let side = std::env::var("TF_KICK_SIDE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(2.0);
            // The test point is (capsule radius + 4) ahead of the body (init 0x43afc0): stand that far behind the prop.
            let radius = actor.mover.map_or(actor.body_radius, |m| m.profile.radius);
            actor.teleport = Some(props::lane_point(12.0 - (radius + 4.0), -8.0 + side));
        }
        let taps = [120u32, 135, 150, 360];
        let mut k = Vec::new();
        if taps.iter().any(|&t| (t..t + 3).contains(&f)) {
            k.push(KeyCode::KeyE);
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, false));
        return;
    }
    // Probe TF_VEHICLE_SHOTIMMUNE=1 (COMB-14): at frame 400 the car body is made shot-immune the way a script's
    // SetPhysicsState immunetoshots=1 does in vehicle form (0x43b5b0 -> 0x437b30 -> the vehicle record), so 0x438720
    // keeps the shield bit and the 0.2 shield draws on the body box (0x44ca60) [LAB trigger, native rules].
    if h.scenario.as_deref() == Some("cardrive") && h.frame == 400 && std::env::var("TF_VEHICLE_SHOTIMMUNE").is_ok_and(|v| v == "1") && actor.in_vehicle_record() {
        let mut bytes = actor.vehicle_body_bytes();
        tf_core::shield::set_immunity(&mut bytes, Some(true), None, None);
        actor.vehicle_susceptibility = Some(bytes);
    }
    if h.scenario.as_deref() == Some("cardrive") {
        // Live car comparison (research/captures/live/car_bb1.csv, BumbleBee, The Suburbs): native keyboard,
        // wheel up (transform) at 1 s; then W 3.0 s, W + D 1.0 s, rest 1.5 s, S 2.5 s, rest. Frames
        // relative to the live wheel-up (0.43 s) and key times (W 3.18 s, D 6.24 s, release 7.26 s, S 8.76 s,
        // release 11.30 s).
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            // Face the lab's open floor (camera-forward) so the run stays clear of the lanes.
            let u = 41131u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        let wheel = f == 120;
        // Live offsets from the wheel-up: W +2.75 s (165), D +5.81 s (349), release +6.83 s (410),
        // S +8.33 s (500), release +10.87 s (652).
        let at = |a: u32, b: u32| (120 + a..120 + b).contains(&f);
        let mut k = Vec::new();
        if at(165, 410) { k.push(KeyCode::KeyW); }
        if at(349, 410) { k.push(KeyCode::KeyD); }
        if at(500, 652) { k.push(KeyCode::KeyS); }
        // RearView (R = pad 0x4000 in the car set) held 60 frames at rest: the ground-vehicle look-back (CAM).
        if at(780, 840) { k.push(KeyCode::KeyR); }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, wheel));
        return;
    }
    if h.scenario.as_deref() == Some("carturn") {
        // Live turn comparison (research/captures/live/car_bb2.csv): from rest in car form, W + D 2.0 s,
        // rest 1.5 s, D 1.0 s, rest. Transform at 1 s; from frame 200 S brakes the transform launch away,
        // and the timeline starts 60 frames after the car is at rest (|v| < 0.05).
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            let u = 41131u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        let wheel = f == 120;
        let mut k = Vec::new();
        let speed = actor.car.as_ref().map(|c| (c.car.speed, c.car.forward_speed));
        // TF_CARTURN_HANDBRAKE=1 (ROS-1): stop with the handbrake (Space) held until the throttle press, as live batch 17
        // did (Space 4.5 s, then W + D), instead of braking with S and resting 60 frames.
        let handbrake = std::env::var("TF_CARTURN_HANDBRAKE").is_ok_and(|v| v == "1");
        if h.carturn_start.is_none() && f >= 200 {
            match speed {
                Some((v, _)) if v < 0.05 => h.carturn_start = Some(f + 60),
                Some((_, vf)) if vf > 0.2 && !handbrake => k.push(KeyCode::KeyS),
                _ => {}
            }
        }
        let s0 = h.carturn_start.unwrap_or(u32::MAX);
        if handbrake && f >= 200 && f < s0 {
            k.push(KeyCode::Space);
        }
        let at = |a: u32, b: u32| f >= s0 && (s0 + a..s0 + b).contains(&f);
        if at(0, 120) { k.push(KeyCode::KeyW); }
        if at(0, 120) || at(210, 270) { k.push(KeyCode::KeyD); }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, wheel));
        return;
    }
    if h.scenario.as_deref() == Some("airheli") {
        // Live helicopter comparison (research/captures/live/air_bo1.csv, Blackout at SOCCENT, native keyboard air
        // set): hovering, W 4.0 s, nothing 3.0 s, D 2.0 s, nothing 2.0 s, S 2.0 s, nothing. Transform by the
        // wheel at frame 120; the timeline starts 120 frames after the air form exists.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        // TF_AIRHELI=xform: the live transform run (research/captures/live/xform_heli.csv, transform-state.md 9):
        // hovering, wheel at 0 s (heli -> robot in the air, fall, transformland), wheel at 6 s (robot -> heli
        // on the ground), no movement keys.
        let xform_run = std::env::var("TF_AIRHELI").is_ok_and(|v| v == "xform");
        let wheel = f == 120 || (xform_run && h.carturn_start.is_some_and(|s0| f == s0 || f == s0 + 360));
        if h.carturn_start.is_none() && actor.flight.is_some() {
            h.carturn_start = Some(f + 120);
        }
        let mut k = Vec::new();
        let mut mouse = Vec2::ZERO;
        // TF_AIRHELI_PITCH=1: the live climb run (air_pitch1.csv): W 10 s; from 2.0 s six mouse moves of 60 counts
        // up (one every 3 ticks), then nothing; the camera pitch caps at +5000 and holds (heli return shape 0).
        let pitch_run = std::env::var("TF_AIRHELI_PITCH").is_ok();
        if let Some(s0) = h.carturn_start.filter(|s0| f >= *s0) {
            let t = f - s0;
            if pitch_run {
                if t < 600 { k.push(KeyCode::KeyW); }
                if (120..138).contains(&t) && (t - 120) % 3 == 0 { mouse = Vec2::new(0.0, -60.0); }
            } else if !xform_run {
                if t < 240 { k.push(KeyCode::KeyW); }
                if (420..540).contains(&t) { k.push(KeyCode::KeyD); }
                if (660..780).contains(&t) { k.push(KeyCode::KeyS); }
            }
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), mouse, wheel));
        return;
    }
    if h.scenario.as_deref() == Some("carsteer") {
        // Live high-speed steer (research/captures/live/car_steer2.csv, the southbound straight): from rest in
        // car form W until the forward speed reaches 22.4 m/s (live steer start; TF_CARSTEER_SPEED), then
        // W + A (full left lock) 0.6 s, then S alone 2.0 s, then nothing 0.5 s.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            let u = 41131u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        let wheel = f == 120;
        let mut k = Vec::new();
        let speed = actor.car.as_ref().map(|c| (c.car.speed, c.car.forward_speed));
        if h.carturn_start.is_none() && f >= 200 {
            match speed {
                Some((v, _)) if v < 0.05 => h.carturn_start = Some(f + 60),
                Some((_, vf)) if vf > 0.2 => k.push(KeyCode::KeyS),
                _ => {}
            }
        }
        let target = std::env::var("TF_CARSTEER_SPEED").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(22.4);
        if let Some(s0) = h.carturn_start.filter(|s0| f >= *s0) {
            match h.carbrake_start {
                None => {
                    if speed.is_some_and(|(_, vf)| vf >= target) {
                        h.carbrake_start = Some(f);
                        k.extend([KeyCode::KeyW, KeyCode::KeyA]);
                    } else if f < s0 + 900 {
                        k.push(KeyCode::KeyW);
                    }
                }
                Some(b) if f < b + 36 => k.extend([KeyCode::KeyW, KeyCode::KeyA]),
                Some(b) if f < b + 156 => k.push(KeyCode::KeyS),
                _ => {}
            }
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, wheel));
        return;
    }
    if h.scenario.as_deref() == Some("carbrake") {
        // Live braking comparison (research/captures/live/car_brake1.csv / car_brake2.csv, the 178 m straight
        // south of (-152.8, -149.7)): from rest in car form, W until the forward speed reaches 16.4 m/s (the
        // live brake speeds 16.1 / 16.7), then S alone 2.5 s (brake, stop, reverse), then nothing 2.0 s.
        // The car starts from rest as in carturn (the transform launch braked away first).
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            let u = 41131u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        let wheel = f == 120;
        let mut k = Vec::new();
        let speed = actor.car.as_ref().map(|c| (c.car.speed, c.car.forward_speed));
        if h.carturn_start.is_none() && f >= 200 {
            match speed {
                Some((v, _)) if v < 0.05 => h.carturn_start = Some(f + 60),
                Some((_, vf)) if vf > 0.2 => k.push(KeyCode::KeyS),
                _ => {}
            }
        }
        if let Some(s0) = h.carturn_start.filter(|s0| f >= *s0) {
            match h.carbrake_start {
                None => {
                    if speed.is_some_and(|(_, vf)| vf >= 16.4) {
                        h.carbrake_start = Some(f);
                        k.push(KeyCode::KeyS);
                    } else if f < s0 + 900 {
                        k.push(KeyCode::KeyW);
                    }
                }
                Some(b) if f < b + 150 => k.push(KeyCode::KeyS),
                _ => {}
            }
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, wheel));
        return;
    }
    if h.scenario.as_deref() == Some("carhb") {
        // Live handbrake / nitro comparison (research/captures/live/car_hb4.csv, car_hbt2.csv, car_nitro2.csv; the
        // southbound straight, car aligned). TF_CARHB picks the run: `hb` (default) W until vf >= 17.85, then
        // Space 3.0 s, nothing 1.0 s; `hbt` W until vf >= 15.30, then Space + D 1.5 s, nothing 2.0 s; `nitro` W
        // until vf >= 6.6, coast until vf <= 6.32 (at most 1 s), then W + Left Shift 2.72 s, S 2.5 s, nothing
        // 5.0 s (the fuel refill); `turn` W until vf >= 15.30, then W + D 1.5 s, nothing 2.0 s; `launch` W from
        // rest 3.0 s, nothing 1.0 s. Flat lab floor (live: the road falls ~3 deg southward).
        let mode = std::env::var("TF_CARHB").unwrap_or_else(|_| "hb".into());
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            let u = 41131u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        let wheel = f == 120;
        let mut k = Vec::new();
        let speed = actor.car.as_ref().map(|c| (c.car.speed, c.car.forward_speed));
        if h.carturn_start.is_none() && f >= 200 {
            match speed {
                Some((v, _)) if v < 0.05 => h.carturn_start = Some(f + 60),
                Some((_, vf)) if vf > 0.2 => k.push(KeyCode::KeyS),
                _ => {}
            }
        }
        // `replay`: TF_CARREPLAY = a JSON list of [t, flags, steer] from a live_car.py CSV (research/scripts/
        // car_replay.py), played from rest with t = 0 at the start tick: flags 2 W, 4 S, 8 Space, 16 Left Shift;
        // steer > 0.5 D, < -0.5 A (the game's own decoded input; ticks quantise it to 1/60 s).
        if mode == "replay" {
            static REPLAY: std::sync::OnceLock<Vec<(f32, u32, f32)>> = std::sync::OnceLock::new();
            let rows = REPLAY.get_or_init(|| {
                let path = std::env::var("TF_CARREPLAY").expect("TF_CARREPLAY");
                let v: Vec<(f32, u32, f32)> = serde_json::from_str(&std::fs::read_to_string(path).expect("replay file")).expect("replay json");
                v
            });
            if let Some(s0) = h.carturn_start.filter(|s0| f >= *s0) {
                if h.carbrake_start.is_none() {
                    h.carbrake_start = Some(s0);
                }
                let t = (f - s0) as f32 / 60.0;
                let i = rows.partition_point(|r| r.0 <= t);
                if i > 0 && i < rows.len() {
                    let (_, fl, st) = rows[i - 1];
                    if fl & 2 != 0 { k.push(KeyCode::KeyW); }
                    if fl & 4 != 0 { k.push(KeyCode::KeyS); }
                    if fl & 8 != 0 { k.push(KeyCode::Space); }
                    if fl & 16 != 0 { k.push(KeyCode::ShiftLeft); }
                    if st > 0.5 { k.push(KeyCode::KeyD); }
                    if st < -0.5 { k.push(KeyCode::KeyA); }
                }
                h.carhb_coast = Some(rows.last().map_or(0, |r| (r.0 * 60.0) as u32));
            }
            pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, wheel));
            return;
        }
        let (target, nitro) = match mode.as_str() {
            "hbt" | "turn" => (15.30, false),
            "launch" => (0.0, false),
            "nitro" | "accel" => (6.6, true),
            _ => (17.85, false),
        };
        if let Some(s0) = h.carturn_start.filter(|s0| f >= *s0) {
            match (h.carbrake_start, h.carhb_coast) {
                (None, None) => {
                    if speed.is_some_and(|(_, vf)| vf >= target) {
                        if nitro {
                            h.carhb_coast = Some(f);
                        } else {
                            h.carbrake_start = Some(f);
                        }
                    } else if f < s0 + 900 {
                        k.push(KeyCode::KeyW);
                    }
                }
                (None, Some(c)) => {
                    let floor = if mode == "accel" { 5.83 } else { 6.32 };
                    if speed.is_some_and(|(_, vf)| vf <= floor) || f >= c + 120 {
                        h.carbrake_start = Some(f);
                    }
                }
                _ => {}
            }
            if let Some(b) = h.carbrake_start {
                let t = f - b;
                match mode.as_str() {
                    "hbt" if t < 90 => k.extend([KeyCode::Space, KeyCode::KeyD]),
                    "turn" if t < 90 => k.extend([KeyCode::KeyW, KeyCode::KeyD]),
                    "launch" if t < 180 => k.push(KeyCode::KeyW),
                    "turn" | "launch" => {}
                    "nitro" if t < 163 => k.extend([KeyCode::KeyW, KeyCode::ShiftLeft]),
                    "accel" if t < 90 => k.push(KeyCode::KeyW),
                    "accel" => {}
                    "nitro" if t < 313 => k.push(KeyCode::KeyS),
                    "hbt" | "nitro" => {}
                    _ if t < 180 => k.push(KeyCode::Space),
                    _ => {}
                }
            }
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, wheel));
        return;
    }
    if h.scenario.as_deref() == Some("loco") {
        // Live locomotion comparison (research/captures/live/loco_bb.csv, BumbleBee, The Suburbs): the
        // same native keyboard timeline: W 3.0 s, rest 2.5 s, D 1.5 s, rest 2.0 s, W 0.3 s, rest.
        let f = h.frame;
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        let mut k = Vec::new();
        if (120..300).contains(&f) || (660..678).contains(&f) {
            k.push(KeyCode::KeyW);
        }
        if (450..540).contains(&f) {
            k.push(KeyCode::KeyD);
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, false));
        return;
    }
    if matches!(h.scenario.as_deref(), Some("pad") | Some("keys")) {
        // Synthetic gamepad (pad.rs): half stick walks, full stick runs (native 0.25 / 0.81 rules), A
        // jumps, X attacks, right stick turns the camera, Y transforms, A accelerates in the car with
        // the left stick steering, Y transforms back.
        use pad::bit;
        let f = h.frame;
        let (mut held, mut left, mut right) = (0u16, Vec2::ZERO, Vec2::ZERO);
        if f == 60 {
            keys.press(KeyCode::Tab);
        }
        if f == 61 {
            keys.release(KeyCode::Tab);
        }
        if (150..240).contains(&f) {
            left = Vec2::new(0.0, 0.7);
        }
        if (260..350).contains(&f) {
            left = Vec2::new(0.0, 1.0);
        }
        if (380..384).contains(&f) {
            held |= bit::RDOWN;
        }
        if (470..474).contains(&f) {
            held |= bit::RLEFT;
        }
        if (540..570).contains(&f) {
            right = Vec2::new(1.0, 0.0);
        }
        if (600..604).contains(&f) {
            held |= bit::RUP;
        }
        if (720..900).contains(&f) {
            held |= bit::RDOWN;
            if (800..900).contains(&f) {
                left = Vec2::new(0.6, 0.0);
            }
        }
        if (920..924).contains(&f) {
            held |= bit::RUP;
        }
        if h.scenario.as_deref() == Some("keys") {
            // The same timeline on the native keyboard sets: W = stick up (robot) / A button (car),
            // D = stick right, Space = A, E = X, wheel up = Y, mouse X = right stick.
            let mut k = Vec::new();
            if left.y > 0.0 || (held & bit::RDOWN != 0 && actor.car.is_some()) {
                k.push(KeyCode::KeyW);
            }
            if left.x > 0.0 {
                k.push(KeyCode::KeyD);
            }
            if held & bit::RDOWN != 0 && actor.car.is_none() {
                k.push(KeyCode::Space);
            }
            if held & bit::RLEFT != 0 {
                k.push(KeyCode::KeyE);
            }
            pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::new(right.x * 25.0, 0.0), held & bit::RUP != 0));
        } else {
            pad.synthetic = (f > 61).then_some((held, left, right));
        }
        match f {
            239 => h.camera_marks.push(("walk", actor.motion.velocity.with_y(0.0).length(), 0.0, 0.0)),
            349 => h.camera_marks.push(("run", actor.motion.velocity.with_y(0.0).length(), 0.0, 0.0)),
            539 => h.camera_marks.push(("yaw_before", camera_rig.robot.as_ref().map_or(0.0, |r| r.yaw), 0.0, 0.0)),
            571 => h.camera_marks.push(("yaw_after", camera_rig.robot.as_ref().map_or(0.0, |r| r.yaw), 0.0, 0.0)),
            _ => {}
        }
        if actor.phase == "jump" {
            h.pad_seen.insert("jump".into());
        }
        if actor.phase == "attack" {
            h.pad_seen.insert("attack".into());
        }
        if actor.phase == "vehicle" {
            h.pad_seen.insert("vehicle".into());
            if let Some(sim) = actor.car.as_ref() {
                h.pad_car_speed = h.pad_car_speed.max(sim.car.forward_speed.abs());
                h.pad_car_steer = h.pad_car_steer.max(sim.car.steer_angle.abs());
            }
        }
        if f > 930 && actor.phase == "robot" {
            h.pad_seen.insert("robot_again".into());
        }
        for shot in [230, 340, 480, 860] {
            if f == shot {
                keys.press(KeyCode::F12);
            }
            if f == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("camera") {
        // Native camera rig (camera.md): stand, run away from the camera (W), run sideways (D: the
        // auto-follow swings the camera), look left (arrow), then R recenters behind.
        let hold = |keys: &mut ButtonInput<KeyCode>, k: KeyCode, from: u32, to: u32| {
            if h.frame == from {
                keys.press(k);
            }
            if h.frame == to {
                keys.release(k);
            }
        };
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        hold(&mut keys, KeyCode::KeyW, 200, 300);
        hold(&mut keys, KeyCode::KeyD, 320, 520);
        hold(&mut keys, KeyCode::ArrowLeft, 560, 575);
        hold(&mut keys, KeyCode::KeyR, 600, 601);
        for shot in [190, 290, 510, 590, 700] {
            hold(&mut keys, KeyCode::F12, shot, shot + 1);
        }
        let r = camera_rig.robot.as_ref();
        match h.frame {
            199 => h.camera_marks.push(("rest", r.map_or(0.0, |r| r.yaw), r.map_or(0.0, |r| r.distance), r.map_or(0.0, |r| r.r))),
            319 => h.camera_marks.push(("after_forward", r.map_or(0.0, |r| r.yaw), r.map_or(0.0, |r| r.distance), r.map_or(0.0, |r| r.r))),
            521 => h.camera_marks.push(("after_sideways", r.map_or(0.0, |r| r.yaw), r.map_or(0.0, |r| r.distance), r.map_or(0.0, |r| r.r))),
            558 => h.camera_marks.push(("before_look", r.map_or(0.0, |r| r.yaw), r.map_or(0.0, |r| r.distance), r.map_or(0.0, |r| r.r))),
            576 => h.camera_marks.push(("after_look", r.map_or(0.0, |r| r.yaw), r.map_or(0.0, |r| r.distance), r.map_or(0.0, |r| r.r))),
            699 => h.camera_marks.push(("after_recenter", r.map_or(0.0, |r| r.yaw), r.map_or(0.0, |r| r.distance), r.map_or(0.0, |r| r.r))),
            _ => {}
        }
        return;
    }
    if h.scenario.as_deref() == Some("knock") {
        // Carry the block, then a LAB melee hit (Z: MELEENORMAL_MED from 4 ahead) knocks it out of the
        // hands (recoil-and-knockout.md B): refused hit, recoil1, prop released with no velocity.
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame == 100 {
            actor.teleport = Some(props::lane_point(1.0, -8.0));
        }
        if h.frame == 110 {
            keys.press(KeyCode::KeyW);
        }
        let target = actor.pickup_candidate.is_some_and(|(_, k)| k == tf_core::pickup::Kind::Block);
        if h.frame > 110 && h.pickup_e.is_none() && keys.pressed(KeyCode::KeyW) && (target || h.frame > 300) {
            keys.release(KeyCode::KeyW);
            h.pickup_e = Some(h.frame + 20);
        }
        if h.pickup_e == Some(h.frame) {
            keys.press(KeyCode::KeyE);
        }
        if h.pickup_e.is_some_and(|e| h.frame == e + 1) {
            keys.release(KeyCode::KeyE);
        }
        if h.pickup_stage == 0 && h.frame > 130 && actor.holding && actor.phase == "robot" {
            h.pickup_stage = 1;
            h.pickup_mark = h.frame;
        }
        if h.pickup_stage == 1 {
            let t = h.frame - h.pickup_mark;
            if t == 10 {
                keys.press(KeyCode::KeyZ);
            }
            if t == 11 {
                keys.release(KeyCode::KeyZ);
            }
            if t == 16 {
                keys.press(KeyCode::F12);
            }
            if t == 17 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("pickup-ai") {
        // A throw drone (DroneDefault: SpecialThrow) next to the lab props, the player 25 units away:
        // combat.scp's CarryOutSpecialMove pickup path walks to a prop, grabs it and throws it.
        if h.frame == 1 && ai.requested.is_none() {
            // Three throw drones: two take the attack ring's melee slots, the third (no slot) throws.
            ai.requested = Some("DroneDefault,DroneDefault,DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(122.0, 0.0, -140.0));
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame == 66 {
            actor.teleport = Some(Vec3::new(125.0, 0.0, -115.0));
        }
        for shot in [400, 800, 1200] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("pickup-ai-creature") {
        // Creature pickup with an AI victim (actor-states.md 11-12, creature.rs): a combat.scp DroneDefault at the lab
        // NPC's spot, clear of the neutral target sphere (LAB health 5000, as the roster NPC's TF_NPC_ENERGY, so combos
        // lay it down instead of killing it).
        // BumbleBee approaches, punches combos until a flyback lays the drone down, grabs it while it lies (lab E =
        // the native keyboard Q, grab bit 0x800), carries it and throws it (E again); the drone flies, lands with
        // the landing damage and gets up.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(npc::SPAWN);
            ai.energy = Some(5000.0);
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        let Some(a) = ai.actors.first() else { return };
        let (drone, centre, lying, picked) = (a.control.position, a.control.body_centre(), a.control.lying(), a.control.phase == "picked_up");
        let in_flyback = a.control.phase == "recoil" && a.control.recoil.as_ref().is_some_and(|r| r.group.starts_with("flyback"));
        let landings = a.control.creature.stats.landings;
        let drone_radius = a.control.mover.map_or(1.5, |m| m.profile.radius);
        h.npc_lying_seen |= lying;
        let t = h.frame.saturating_sub(h.npc_mark);
        // Camera-relative WASD toward a point (Shift beyond 8), as the npc scenario steers.
        let basis = cameras.single().ok().map(|c| ((c.rotation * Vec3::NEG_Z).with_y(0.0).normalize_or_zero(), (c.rotation * Vec3::X).with_y(0.0).normalize_or_zero()));
        let steer = |keys: &mut ButtonInput<KeyCode>, from: Vec3, to: Vec3, stop: f32| -> bool {
            let d = (to - from).with_y(0.0);
            let want = match basis {
                Some((forward, right)) if d.length() > stop => {
                    let (f, r, n) = (d.dot(forward), d.dot(right), d.length() * 0.38);
                    [f > n, f < -n, r > n, r < -n]
                }
                _ => [false; 4],
            };
            let run = d.length() > 8.0 && want.iter().any(|w| *w);
            for (key, on) in [KeyCode::KeyW, KeyCode::KeyS, KeyCode::KeyD, KeyCode::KeyA, KeyCode::ShiftLeft].into_iter().zip(want.into_iter().chain([run])) {
                if on && !keys.pressed(key) {
                    keys.press(key);
                } else if !on && keys.pressed(key) {
                    keys.release(key);
                }
            }
            d.length() <= stop
        };
        let tap = |keys: &mut ButtonInput<KeyCode>, k: KeyCode, at: u32| {
            if t == at {
                keys.press(k);
            }
            if t == at + 1 {
                keys.release(k);
            }
        };
        let contact = actor.mover.map_or(1.0, |m| m.profile.radius) + drone_radius + 0.6;
        let here = actor.position;
        if std::env::var_os("TF_NPC_TRACE").is_some() && h.frame % 10 == 0 {
            eprintln!("CREATURETRACE f={} stage={} t={} lying={lying} picked={picked} drone={centre:?} phase={} rec={:?} actor={here:?} {} heading={} cands={:?} target={:?}", h.frame, h.npc_stage, t, a_phase(&ai), ai.actors.first().and_then(|a| a.control.recoil.as_ref().map(|r| r.group)), actor.phase, actor.heading_units, actor.ai_creature_candidates, creature::target(&actor));
        }
        if h.frame > 100 && h.npc_done.is_none() {
            match h.npc_stage {
                0 => {
                    // Approach; in contact range face the drone (LAB scripting, as brawl / duel) and start a combo.
                    if lying {
                        h.npc_stage = 2;
                        h.npc_mark = h.frame;
                    } else if steer(&mut keys, here, drone, contact) && actor.phase == "robot" && !in_flyback {
                        actor.face(drone - here);
                        h.npc_stage = 1;
                        h.npc_mark = h.frame;
                    }
                    if t > 900 {
                        h.npc_done = Some(h.frame);
                    }
                }
                1 => {
                    // Combo: three presses (hit 1, queued 2, buffered 3).
                    steer(&mut keys, here, here, 1.0);
                    tap(&mut keys, KeyCode::KeyJ, 1);
                    tap(&mut keys, KeyCode::KeyJ, 13);
                    tap(&mut keys, KeyCode::KeyJ, 19);
                    if (lying || in_flyback) && t > 62 && !keys.pressed(KeyCode::KeyJ) && actor.phase == "robot" {
                        h.npc_combos += 1;
                        h.npc_stage = 2;
                        h.npc_mark = h.frame;
                    } else if t > 150 {
                        h.npc_combos += 1;
                        h.npc_mark = h.frame;
                        h.npc_stage = if lying { 2 } else if h.npc_combos >= 12 { 9 } else { 0 };
                    }
                }
                2 => {
                    // Chase the launched drone; grab once it lies and is the frame's creature target.
                    let reached = steer(&mut keys, here, centre, contact);
                    let target = creature::target(&actor).is_some_and(|(c, _)| c == creature::Creature::Ai(1));
                    if lying && target && actor.phase == "robot" && !keys.pressed(KeyCode::KeyE) {
                        steer(&mut keys, here, here, 1.0);
                        keys.press(KeyCode::KeyE);
                        h.npc_stage = 3;
                        h.npc_mark = h.frame;
                    } else if reached && lying && actor.phase == "robot" {
                        actor.face(centre - here);
                    } else if !lying && !in_flyback && t > 10 {
                        h.npc_stage = 0;
                        h.npc_mark = h.frame;
                    }
                }
                3 => {
                    if t == 1 {
                        keys.release(KeyCode::KeyE);
                    }
                    if actor.holding && actor.phase == "robot" && t > 2 {
                        h.npc_stage = 4;
                        h.npc_mark = h.frame;
                    } else if t > 240 || (t > 30 && actor.phase == "robot" && !actor.holding) {
                        h.npc_stage = if h.npc_combos >= 12 { 9 } else { 0 };
                        h.npc_mark = h.frame;
                    }
                }
                4 => {
                    // Carry a moment (screenshot), then throw: the grab key while holding -> state 1 throw.
                    tap(&mut keys, KeyCode::F12, 20);
                    tap(&mut keys, KeyCode::KeyE, 40);
                    if t > 42 {
                        h.npc_stage = 5;
                        h.npc_mark = h.frame;
                    }
                }
                5 => {
                    // Flight, landing, get-up: done one second after the drone left the picked-up state.
                    if landings >= 1 && !picked {
                        h.npc_done = Some(h.frame + 60);
                    } else if t > 900 {
                        h.npc_done = Some(h.frame);
                    }
                }
                _ => h.npc_done = Some(h.frame),
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("brawl") {
        // combat.scp drone vs a player who faces it and punches every 60 frames: exercises the damage
        // path's forced TakenHitMelee state and the script's block / back-off branches.
        if h.frame == 1 && ai.requested.is_none() {
            // LAB health: at its own 600 the drone can die before it wins a block roll.
            ai.energy = Some(2000.0);
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 10.0));
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame > 120 && h.frame % 60 == 57 && actor.phase == "robot" {
            if let Some(a) = ai.actors.first() {
                let to = a.control.position - actor.position;
                actor.face(to);
            }
        }
        // Punches stop after frame 900: with the native BlockChance default (0.5, constructor 0x424e30) the drone's
        // BlockRequest roll sends it into BlockAttackBegin while it is being punched, so it attacks once left alone.
        // The roll is a coin toss at most every 2 s: if none was won by then, the punches go on up to frame 2400.
        if h.brawl_end == 0 && ((h.frame >= 900 && brawl_blocked(&ai)) || h.frame >= 2400) {
            h.brawl_end = h.frame + 601;
        }
        if h.frame > 120 && (h.frame <= 900 || h.brawl_end == 0) && h.frame % 60 == 0 {
            keys.press(KeyCode::KeyJ);
        } else if keys.pressed(KeyCode::KeyJ) {
            keys.release(KeyCode::KeyJ);
        }
        for shot in [400, 800] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("ai") {
        // The shipped combat.scp drives a DroneDefault AI actor (tf_core::scp + brain.rs) against the
        // player, who stands still: it should notice, approach / shoot and attack.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 18.0));
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        for shot in [300, 600, 900] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("wallhit") {
        // Flyback into a wall (actor-states.md recoil tick B): back to the climb-lane wall, a level-3 hit
        // from 4 ahead (LAB key C) throws the player backwards into it -> recoilhitwall.
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame == 100 {
            let f = course::forward();
            actor.teleport = Some(course::lane_origin(course::CLIMB_LANE) + f * (course::WALL_FACE - 5.0));
            actor.face(-f);
        }
        if h.frame == 140 {
            keys.press(KeyCode::KeyC);
        }
        if h.frame == 141 {
            keys.release(KeyCode::KeyC);
        }
        for shot in [175, 200] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("carprop") {
        // VEH-1: the car accelerates into a prop box placed 14 m ahead of it (the first lab prop, a
        // Block record): the car's island merges with the box's, so the car pushes it (native oracle:
        // research/notes/native_vehicle_prop_suite.py, bit-identical in tf-tool vehicle-prop-suite).
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false),
            (170, KeyCode::KeyW, true), (420, KeyCode::KeyW, false),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        if h.frame == 160 {
            if let (Some(sim), Some(p)) = (actor.car.as_ref(), props.props.first_mut()) {
                let r = sim.car.root;
                let native = Vec3::new(r[12], 0.0, r[14]) + Vec3::new(r[8], 0.0, r[10]).normalize_or_zero() * 14.0;
                let at = Vec3::new(native.x, p.ty.size.y * 0.5, -native.z);
                p.position = at;
                p.home = at;
                p.rotation = Quat::IDENTITY;
                p.velocity = Vec3::ZERO;
                p.spin = Vec3::ZERO;
                p.resting = true;
                p.held = false;
                p.thrown = false;
                p.sync = props::Sync::Release;
                h.carprop = Some((at, 0.0));
            }
        }
        if let (Some((at, moved)), Some(p)) = (h.carprop, props.props.first()) {
            h.carprop = Some((at, moved.max(p.position.with_y(0.0).distance(at.with_y(0.0)))));
        }
        if let Some(sim) = actor.car.as_ref() {
            h.carprop_contact_sum = h.carprop_contact_sum.max(sim.contact_speeds.sum);
            let shared = sim.stats.shared_island_substeps;
            if shared == 0 {
                h.carprop_speeds.0 = sim.car.speed;
            } else if h.carprop_speeds.2 == 0 {
                h.carprop_speeds.1 = sim.car.speed;
                h.carprop_speeds.2 = h.frame;
            }
        }
        return;
    }
    if matches!(h.scenario.as_deref(), Some("carblock" | "carrunover")) {
        // COLL-12: the player transforms and drives straight at the standing lab NPC (carblock BumbleBee, carrunover Jazz): the frozen capsule
        // stops the car (frictionless, no bounce) and is not moved by it.
        let f = h.frame;
        // Start 24 m from the robot (on foot), then transform there.
        if f == 20 {
            actor.teleport = Some(npc::SPAWN + Vec3::new(0.0, 0.0, 24.0));
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            let d = npc.position - actor.position;
            let u = (d.x.atan2(d.z).rem_euclid(std::f32::consts::TAU) * 65536.0 / std::f32::consts::TAU) as u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        if f == 150 {
            h.carblock = Some((npc.position, 0.0));
        }
        // Top speed while driving (not the transform launch).
        if let (Some((at, top)), Some(sim)) = (h.carblock, actor.car.as_ref().filter(|_| actor.phase == "vehicle")) {
            h.carblock = Some((at, top.max(sim.car.speed)));
        }
        // carblock holds the car near 6-8 m/s (a closing speed below the 10 of the collision levels: pure blocking);
        // carrunover drives flat out (a run-over).
        let slow = h.scenario.as_deref() == Some("carblock");
        let speed = actor.car.as_ref().map_or(0.0, |s| s.car.speed);
        let mut k = Vec::new();
        if (150..480).contains(&f) {
            if !slow || speed < 6.0 {
                k.push(KeyCode::KeyW);
            } else if speed > 8.0 {
                k.push(KeyCode::KeyS);
            }
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, f == 120));
        return;
    }
    if h.scenario.as_deref() == Some("proppress") {
        // Step-down press 0x4168b0 (COLL-1): the robot is placed on top of the largest resting prop and stands for
        // 2 s; every step-down sweep that ends on the body presses it.
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        if h.frame == 100 {
            let top = props.props.iter().filter(|p| p.resting && !p.held).max_by(|a, b| {
                (a.ty.size.x * a.ty.size.z).total_cmp(&(b.ty.size.x * b.ty.size.z))
            });
            if let Some((position, height, body)) = top.map(|p| (p.position, p.ty.size.y, p.body)) {
                let feet = position + Vec3::Y * (0.5 * height + 0.05);
                actor.teleport = Some(feet);
                h.proppush = Some((position, feet));
                // [LAB set-up] Lab props spawn pinned (PinRelease x Energy) and the press skips a frozen body as
                // natively; the press is tested on a loose prop, as one a car or a push already released.
                if let (Some(id), Some((w, _))) = (body, props.world.as_mut()) {
                    w.unpin(id);
                }
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("proppush") {
        // Character push callback 0x416940 (COLL-1): the robot walks down the lane into the Block prop (the pickup
        // route) and keeps walking for 2 s; no grab key is pressed.
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        if h.frame == 100 {
            actor.teleport = Some(props::lane_point(1.0, -8.0));
            h.proppush = props.props.iter().find(|p| p.ty.kind == tf_core::pickup::Kind::Block).map(|p| (p.home, p.home));
        }
        if h.frame == 110 { keys.press(KeyCode::KeyW); }
        if h.frame == 360 { keys.release(KeyCode::KeyW); }
        return;
    }
    if h.scenario.as_deref() == Some("propmelee") {
        // Melee contact pass 0x507750 on props: the robot walks down the lane toward the Block prop, stops when its
        // feet are within 3.5 of the block and punches (J) three times; each punch sphere that reaches the block
        // pushes it with the request's knock (fists 40000 x 0.025 x clamp(mass, 100, 500) x 0.01).
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        let block = props.props.iter().find(|p| p.ty.kind == tf_core::pickup::Kind::Block).map(|p| p.position);
        if h.frame == 100 {
            actor.teleport = Some(props::lane_point(1.0, -8.0));
        }
        if h.frame == 110 { keys.press(KeyCode::KeyW); }
        if h.frame > 110 && h.propmelee.is_none() {
            if let Some(b) = block {
                let flat = Vec3::new(b.x - actor.position.x, 0.0, b.z - actor.position.z).length();
                if flat < 3.5 || h.frame == 400 {
                    keys.release(KeyCode::KeyW);
                    h.propmelee = Some((h.frame, b));
                }
            }
        }
        if let Some((stop, _)) = h.propmelee {
            for t in [stop + 20, stop + 70, stop + 120] {
                if h.frame == t { keys.press(KeyCode::KeyJ); }
                if h.frame == t + 2 { keys.release(KeyCode::KeyJ); }
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("propblast") {
        // Explosion area pass 0x507460 on props: EFX_IRONHIDESECONDARY (ForcePhysicsScale 3.5) 2 m from the
        // first resting prop pushes it away from the blast (EFX_GENERIC_CAR has no ForcePhysicsScale key, so
        // its impulse is 0 natively).
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        if h.frame == 120 {
            if let Some(p) = props.props.iter().find(|p| p.resting && !p.held) {
                let at = p.position + Vec3::new(2.0, 0.0, 0.0);
                h.propblast = Some((p.position, Vec3::ZERO));
                actor.explosion_requests.push(("EFX_IRONHIDESECONDARY".into(), at));
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("altanim") {
        // UseAlternateAnim (general-events.md 4.5): Blackout's recoil1 plays recoil1_standard from the
        // definition load; punchcombo1's POI at 9/16 maps it to recoil1_alternate, so the next light hit
        // plays takehit_light_interrupted; the recoil end restores the standard clip.
        let mapped = || preview.group_remap.get("recoil1").cloned();
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        if h.frame == 90 {
            h.altanim.0 = mapped();
        }
        if h.frame == 100 { keys.press(KeyCode::KeyJ); }
        if h.frame == 102 { keys.release(KeyCode::KeyJ); }
        if h.altanim.1.is_none() && preview.clip_name.eq_ignore_ascii_case("punchcombo1") && mapped().is_some_and(|m| m.ends_with("_alternate")) {
            h.altanim.1 = mapped();
        }
        // The melee state refuses the hit (its query); back in state 0 the punchcombo1out clip plays and
        // maps recoil1 back to standard at 18/29 (UseStandardAnim), so the alternate window is the out
        // clip's first part: a light hit there plays the interrupted take-hit.
        let in_window = actor.phase == "robot" && preview.clip_name.eq_ignore_ascii_case("punchcombo1out") && preview.frame_ratio < 0.5;
        if in_window && h.altanim.1.is_some() && actor.incoming.is_empty() && h.altanim.2.is_none() && actor.recoil.is_none() {
            let from = actor.position + Quat::from_rotation_y(actor.heading) * Vec3::new(0.0, 0.0, 4.0);
            actor.incoming.push(("IMPACT_MELEENORMAL_MIN".into(), from, 3));
        }
        if h.altanim.1.is_some() && h.altanim.2.is_none() && preview.clip_name.starts_with("recoil1") {
            h.altanim.2 = Some(preview.clip_name.clone());
        }
        if h.altanim.2.is_some() && actor.phase == "robot" && h.altanim.3.is_none() {
            h.altanim.3 = mapped();
        }
        return;
    }
    if h.scenario.as_deref() == Some("cardamage") {
        // Vehicle-form damage (vehicle-damage.md): the player BumbleBee in car form takes a MELEECOMBO_MAX
        // (225, no class factor or rounding) to the shared health; at 50 health a second one kills it.
        for (frame, key, pressed) in [(60, KeyCode::Tab, true), (61, KeyCode::Tab, false), (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false)] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        if h.frame == 300 {
            let before = actor.victim.as_ref().map_or(0.0, |v| v.health);
            h.cardamage = Some((before, before, actor.phase.clone(), f32::NAN));
            let from = actor.position + Vec3::new(0.0, 0.0, 4.0);
            actor.incoming.push(("IMPACT_MELEECOMBO_MAX".into(), from, 3));
        }
        if h.frame == 302 {
            let after = actor.victim.as_ref().map_or(0.0, |v| v.health);
            if let Some(c) = h.cardamage.as_mut() {
                c.1 = after;
            }
            if let Some(v) = actor.victim.as_mut() {
                v.health = 50.0;
            }
            let from = actor.position + Vec3::new(0.0, 0.0, 4.0);
            actor.incoming.push(("IMPACT_MELEECOMBO_MAX".into(), from, 3));
        }
        for frame in [460, 584] {
            if h.frame == frame { keys.press(KeyCode::F12); }
            if h.frame == frame + 1 { keys.release(KeyCode::F12); }
        }
        // TF_CARDAMAGE_MODE2=1 (VEH-15 trigger B probe): a team-1 area request reaches the burning car once its
        // timer is under 4.5 s (H+0xa9 bit 0x2), as a player explosion would on an AI car.
        if std::env::var("TF_CARDAMAGE_MODE2").is_ok_and(|v| v == "1") && actor.car_burn.is_some_and(|(t, _)| t < 4.5) && !actor.car_burn_mode2 {
            actor.car_team1_hit = true;
        }
        if h.frame == 304 {
            let lethal = actor.victim.as_ref().map_or(0.0, |v| v.health);
            if let Some(c) = h.cardamage.as_mut() {
                c.3 = lethal;
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("rehit") {
        // Drone combo re-hits (fight-live.md, live fight1.csv 4.9-7.2 s and 16.2-19.5 s): a DroneForklift
        // 3.5 ahead runs two 2-hit plans (three punches each) on BumbleBee. Combo A: BumbleBee presses E as
        // its recoil ends, so punch 3 lands during its attack (refused, no damage: live raw 80 at 6.85 s).
        // Combo B: its punch 1 then gives recoil2 (the refused hit's STEPBACK level was left pending),
        // the punch-2 re-hit switches to recoil1, punch 3 recoil2 (live 16.6 / 17.2 / 18.1 s). Live, combo B
        // came from a second, fresh drone (successive combos of one actor alternate 2a / 2b), so drone 1
        // steps away at frame 850 and drone 2 is placed 3.5 ahead of BumbleBee at frame 860.
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneForklift,DroneForklift".into());
            ai.spawn_points = vec![Vec3::new(0.0, 0.0, 3.5), Vec3::new(30.0, 0.0, 30.0)];
            ai.punch_every = 0;
            ai.brain = false;
            ai.combos = vec![(0, 120, 2), (1, 900, 2)];
        }
        if f == 70 {
            // Drone 1 faces BumbleBee before its combo (the live drone arrived facing it).
            let me = actor.position;
            if let Some(a) = ai.actors.first_mut() {
                let to = me - a.control.position;
                a.control.face(to);
            }
        }
        if f == 850 {
            if let Some(a) = ai.actors.first_mut() {
                a.control.teleport = Some(Vec3::new(-30.0, 0.0, 30.0));
            }
        }
        if f == 860 {
            let fwd = Quat::from_rotation_y(actor.heading) * Vec3::Z;
            let at = actor.position + fwd * 3.5;
            let back = actor.position - at;
            if let Some(a) = ai.actors.get_mut(1) {
                a.control.teleport = Some(at);
                a.control.face(back);
            }
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            if let Some(a) = ai.actors.first() {
                let to = a.control.position - actor.position;
                actor.face(to);
            }
        }
        // Timeline: player clip / phase / health / pending level, drone clip.
        let near = ai.actors.iter().min_by(|a, b| (a.control.position - actor.position).length_squared().total_cmp(&(b.control.position - actor.position).length_squared()));
        let drone_clip = near.map(|a| a.preview.clip_name.clone()).unwrap_or_default();
        let dist = near.map_or(0.0, |a| (a.control.position - actor.position).with_y(0.0).length());
        let (health, level) = actor.victim.as_ref().map_or((0, 0), |v| (v.health as i64, i64::from(v.level)));
        let drone_health = near.and_then(|a| a.control.victim.as_ref()).map_or(0, |v| v.health as i64);
        let drone_phase = near.map(|a| a.control.phase.clone()).unwrap_or_default();
        let key = (format!("{}|{}|{}", preview.clip_name, actor.phase, drone_phase), drone_clip.clone(), health, level, drone_health);
        if key != h.rehit_last {
            h.rehit_log.push(serde_json::json!({"frame": f, "player_clip": preview.clip_name, "player_phase": actor.phase, "health": health,
                "level": level, "last_damage": actor.victim.as_ref().map(|v| v.last_damage), "drone_clip": drone_clip, "dist": dist, "drone_health": drone_health, "drone_phase": drone_phase,
                "player_pos": actor.position.to_array(), "drone_pos": near.map(|a| a.control.position.to_array())}));
            h.rehit_last = key;
        }
        // Combo A: one E press on the first tick after the player's recoil ends (live 6.745 s).
        let in_recoil = actor.phase == "recoil";
        if h.rehit_press.is_none() && f > 200 && f < 700 && !in_recoil && h.rehit_log.iter().any(|e| e["player_phase"] == "recoil") {
            h.rehit_press = Some(f);
        }
        let k = if h.rehit_press.is_some_and(|p| (p..p + 3).contains(&f)) { vec![KeyCode::KeyE] } else { Vec::new() };
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("dronedeath") {
        // Death explosion 0x44c8b0 (flyback-chain.md 5): an AI DroneDefault (DeathVFX
        // VFX_DEATH_DEFAULTDRONE, DeathVFXTime 0.0) killed by a lethal hit starts its death VFX and
        // the expl_md sound exactly once.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 6.0));
            ai.punch_every = 0;
            ai.brain = false;
        }
        if h.frame == 120 {
            let from = actor.position;
            if let Some(a) = ai.actors.first_mut() {
                if let Some(v) = a.control.victim.as_mut() {
                    v.health = 50.0;
                }
                a.control.incoming.push(("IMPACT_MELEECOMBO_MAX".into(), from, 3));
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("flydeath") {
        // Flyback death chain (flyback-chain.md): an AI Jazz at 150 health takes a lethal
        // MELEECOMBO_MAX (FLYBACK): health stops at 1.0, flybackinair dead -> flybackdie -> death
        // once on the ground and stopped.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("Jazz".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 6.0));
            ai.punch_every = 0;
            ai.brain = false;
        }
        if h.frame == 120 {
            let from = actor.position;
            if let Some(a) = ai.actors.first_mut() {
                if let Some(v) = a.control.victim.as_mut() {
                    v.health = 150.0;
                }
                a.control.incoming.push(("IMPACT_MELEECOMBO_MAX".into(), from, 3));
            }
        }
        if h.frame > 120 {
            if let Some(a) = ai.actors.first() {
                if a.preview.clip_name.eq_ignore_ascii_case("flybackdie") {
                    h.flydeath_clip = true;
                }
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("boss") {
        // Boss filters (boss-filters.md 4): an AI Ironhide in his static phase 0 takes the player's punches
        // with no damage, no flinch and a shield pulse each.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("Ironhide".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 6.0));
            ai.punch_every = 0;
            ai.brain = false;
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame > 100 && h.frame % 90 == 67 && actor.phase == "robot" {
            if let Some(a) = ai.actors.first() {
                let to = a.control.position - actor.position;
                actor.face(to);
            }
        }
        if h.frame > 100 && h.frame % 90 == 70 {
            keys.press(KeyCode::KeyJ);
        } else if keys.pressed(KeyCode::KeyJ) {
            keys.release(KeyCode::KeyJ);
        }
        return;
    }
    if h.scenario.as_deref() == Some("shield") {
        // Block shield (shield.md): the player blocks (L held) facing a drone that punches every 90
        // frames; screenshots of the 0.2 hold and of a hit flash.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 4.5));
            ai.punch_every = 90;
            ai.brain = false;
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame == 95 {
            if let Some(a) = ai.actors.first() {
                let to = a.control.position - actor.position;
                actor.face(to);
            }
        }
        if h.frame == 100 {
            keys.press(KeyCode::KeyL);
        }
        if h.frame == 200 {
            actor.shield_stats.hold_min = f32::MAX;
        }
        if h.frame == 800 {
            keys.release(KeyCode::KeyL);
        }
        let flash = h.shield_flash_shot.is_none() && actor.shield.opacity > 0.9 && h.frame > 100;
        if flash {
            h.shield_flash_shot = Some(h.frame);
        }
        if flash || h.frame == 330 {
            keys.press(KeyCode::F12);
        } else if keys.pressed(KeyCode::F12) {
            keys.release(KeyCode::F12);
        }
        return;
    }
    if h.scenario.as_deref() == Some("aiyard") {
        // The live wave on the level's own path network (ai1.csv): BumbleBee's live spot (7.7, -396.1)
        // is the lab origin, the drones spawn at their live points (-54.2, -409.1) / (-53.2, -382.4),
        // the NorthEast network of levels\demotranquility\ai\tranquility.ai2 drives the jink, and
        // the mission's SetMaxApproachers=1 holds. LAB: the lab floor is flat (the yard is ~2 m lower).
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            let anchor = Vec3::new(7.7, -6.9, -396.1);
            let lab = |x: f32, z: f32| Vec3::new(x - anchor.x, 0.0, -(z - anchor.z));
            ai.requested = Some("DroneForklift,DroneForklift".into());
            ai.spawn_points = vec![lab(-54.2, -409.1), lab(-53.2, -382.4)];
            ai.max_approachers = 1;
            ai.network_request = Some((r"levels\demotranquility\ai\tranquility.ai2".into(), "NorthEast".into(), anchor));
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        pad.kbm_synthetic = (f > 61).then_some((Vec::new(), Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("aiwave") {
        // Live wave comparison (ai1.csv): two DroneForklifts 63 ahead, 6 apart, with the mission's
        // SetMaxApproachers=1 (auto1chap1.scp); BumbleBee stands still for 20 s.
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneForklift,DroneForklift".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 63.0));
            ai.max_approachers = 1;
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        pad.kbm_synthetic = (f > 61).then_some((Vec::new(), Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("bombrun") {
        // CreatureBombingRun (bombing-run.md, live bombrun1.jsonl): Megatron runs DummyAircraft (transform to the
        // jet, wait) and the module flies auto6chap1.scp's CreateBR (BR1..BR4, 3 runs, UseFirstSpline, 150 /
        // 600 mph, MeleeScript Combat) from levels\autocityboss\spline.dat about the live player spot
        // (143.3, 18.1, -0.5) = the lab origin; the player stands there (LAB: lab floor, no city).
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            ai.requested = Some("Megatron".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 60.0));
            ai.script = Some("DummyAircraft".into());
            ai.bombing_request = Some((
                "autocityboss".into(),
                Vec3::new(143.3, 18.086, -0.5),
                actors::BombingSettings {
                    splines: ["A6C1BR1", "A6C1BR2", "A6C1BR3", "A6C1BR4"].map(String::from).to_vec(),
                    runs: 3,
                    speed_min: 150.0,
                    speed_max: 600.0,
                    use_first: true,
                    melee_script: "Combat".into(),
                },
            ));
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        pad.kbm_synthetic = (f > 61).then_some((Vec::new(), Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("megcharge") {
        // Live Megatron charge (research/captures/live/boss_meg3.jsonl, The Ultimate Doom): an AI Megatron
        // running combat.scp in phase 0 (SpecialCharge delay 3 / range 10 / overshoot 3) spawns 60 ahead;
        // the player stands 12 s, then walks right for 2 s every 6 s (LAB: lab floor, no level geometry).
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            ai.requested = Some("Megatron".into());
            // TF_MEG_SPAWN=<z>: spawn distance (the flame comparison: 20, inside the live take's flame range).
            let z = std::env::var("TF_MEG_SPAWN").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(60.0);
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, z));
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        // Probe TF_MEG_EVENT=MegatronToFlail / MegatronToFlame: the level script's event once he is up, so the
        // same timeline compares with live batch 73 (flail / flame phases, research/captures/live/batch73_walk).
        if f == 90 {
            if let Ok(e) = std::env::var("TF_MEG_EVENT") {
                let sent = ai.actors.first_mut().and_then(|a| a.control.victim.as_mut()).is_some_and(|v| v.boss.event(8, &e));
                println!("megcharge event {e}: {sent}");
            }
        }
        let toward = std::env::var("TF_MEG_WALK").is_ok_and(|v| v == "S" || v == "W");
        // Toward him: one 4 s walk in (to ~15-20 m, the live take's flame distances), then stand.
        let walk = if toward { (720..960).contains(&f) } else { f > 720 && (f - 720) % 360 < 120 };
        // TF_MEG_WALK=S: the walk windows step toward him instead of right (camera-relative: he spawns behind
        // the lab camera's view direction; the flame comparison needs the player inside the flame's 15 m
        // range, as the live take's player walked up).
        let key = match std::env::var("TF_MEG_WALK").as_deref() {
            Ok("S") => KeyCode::KeyS,
            Ok("W") => KeyCode::KeyW,
            _ => KeyCode::KeyD,
        };
        pad.kbm_synthetic = (f > 61).then_some((if walk { vec![key] } else { Vec::new() }, Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("aifight") {
        // Live AI comparison (research/captures/live/ai1.csv): a DroneForklift running combat.scp spawns
        // 63 ahead (the live wave spawned at 62-63 m) and attacks BumbleBee, who stands still for 20 s.
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneForklift".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 63.0));
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        pad.kbm_synthetic = (f > 61).then_some((Vec::new(), Vec::new(), Vec2::ZERO, false));
        return;
    }
    if matches!(h.scenario.as_deref(), Some("fight") | Some("defend") | Some("energon")) {
        // `energon` (energon-pickups.md): the `fight` inputs with the player at 1000 / 1500 health
        // (h = 0.667, the 65-100 % PickupSpawn row: exactly one ENERGY_10 cube): the kill drops the
        // cube, the collect heals +0.2 x 1500 = +300 (live fight1.csv: +300 ~0.9 s after each kill).
        if h.scenario.as_deref() == Some("energon") && h.frame == 100 {
            if let Some(v) = actor.victim.as_mut() {
                v.health = 1000.0;
            }
        }
        // Live fight comparison (research/captures/live/fight1.csv, The Suburbs chapter 1 DroneForklifts):
        // `fight`: a passive DroneForklift 3.5 ahead; native keyboard single E taps at 2 s, 4 s and 4.83 s, so
        // the lethal third punch lands during its recoil2 (live: a kill mid-recoil; death1 waits for the lock).
        // `defend`: the drone punches every 150 frames (LAB interval) while BumbleBee stands.
        let defend = h.scenario.as_deref() == Some("defend");
        let f = h.frame;
        if f == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneForklift".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 3.5));
            ai.punch_every = if defend { 150 } else { 0 };
            ai.brain = false;
        }
        if f == 60 { keys.press(KeyCode::Tab); }
        if f == 61 { keys.release(KeyCode::Tab); }
        if f == 62 {
            // Face the drone once (live: the player faced it; melee homing does the rest).
            if let Some(a) = ai.actors.first() {
                let to = a.control.position - actor.position;
                actor.face(to);
            }
        }
        let mut k = Vec::new();
        if !defend && [120u32, 240, 290, 480].iter().any(|&t| (t..t + 3).contains(&f)) {
            k.push(KeyCode::KeyE);
        }
        pad.kbm_synthetic = (f > 61).then_some((k, Vec::new(), Vec2::ZERO, false));
        return;
    }
    if h.scenario.as_deref() == Some("duel") {
        // Player vs an AI actor running the same controller: the drone stands 4.5 ahead facing the
        // player and punches every 90 frames; the player punches every 90 frames, offset by 45.
        if h.frame == 1 && ai.requested.is_none() {
            ai.requested = Some("DroneDefault".into());
            ai.spawn_at = Some(Vec3::new(0.0, 0.0, 4.5));
            ai.punch_every = 90;
            ai.brain = false;
        }
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        if h.frame > 100 && h.frame % 90 == 67 && actor.phase == "robot" {
            // Face the drone before the press (LAB scripting, like the other scenarios' steering).
            if let Some(a) = ai.actors.first() {
                let to = a.control.position - actor.position;
                actor.face(to);
            }
        }
        if h.frame > 100 && h.frame % 90 == 70 {
            keys.press(KeyCode::KeyJ);
        } else if keys.pressed(KeyCode::KeyJ) {
            keys.release(KeyCode::KeyJ);
        }
        for shot in [200, 500] {
            if h.frame == shot {
                keys.press(KeyCode::F12);
            }
            if h.frame == shot + 1 {
                keys.release(KeyCode::F12);
            }
        }
        if h.frame == 900 {
            h.npc_done = Some(h.frame);
        }
        return;
    }
    if h.scenario.as_deref() == Some("npc") {
        // Real input path against the lab NPC (TF_NPC): walk up, punch combos until a flyback lays it
        // down, walk to it while it lies, grab (E), throw (J).
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        h.npc_lying_seen |= npc.lying();
        let t = h.frame.saturating_sub(h.npc_mark);
        let steer = |keys: &mut ButtonInput<KeyCode>, to: Vec3, stop: f32| -> bool {
            let d = (to - actor.position).with_y(0.0);
            let want = if let (true, Ok(camera)) = (d.length() > stop, cameras.single()) {
                let forward = (camera.rotation * Vec3::NEG_Z).with_y(0.0).normalize_or_zero();
                let right = (camera.rotation * Vec3::X).with_y(0.0).normalize_or_zero();
                let (f, r, n) = (d.dot(forward), d.dot(right), d.length() * 0.38);
                [f > n, f < -n, r > n, r < -n]
            } else {
                [false; 4]
            };
            // Run (Shift) while more than 8 units away.
            let run = d.length() > 8.0 && want.iter().any(|w| *w);
            for (key, on) in [KeyCode::KeyW, KeyCode::KeyS, KeyCode::KeyD, KeyCode::KeyA, KeyCode::ShiftLeft].into_iter().zip(want.into_iter().chain([run])) {
                if on && !keys.pressed(key) {
                    keys.press(key);
                } else if !on && keys.pressed(key) {
                    keys.release(key);
                }
            }
            d.length() <= stop
        };
        let tap = |keys: &mut ButtonInput<KeyCode>, k: KeyCode, at: u32| {
            if t == at {
                keys.press(k);
            }
            if t == at + 1 {
                keys.release(k);
            }
        };
        if std::env::var_os("TF_NPC_TRACE").is_some() && h.frame % 10 == 0 {
            let aim = cameras.single().ok().map(|camera| {
                let f = camera.rotation * Vec3::NEG_Z;
                let eye = camera.translation / actor.scale_factor().max(1e-6);
                let to = (npc.centre() - eye).normalize_or_zero();
                (f, to, eye)
            });
            eprintln!("NPCTRACE f={} stage={} t={} lying={} npc={:?} rec={:?} actor={:?} {} cand={:?} aim={:?} strafe={} clip={} slams={}", h.frame, h.npc_stage, t, npc.lying(), npc.centre(), npc.recoil.as_ref().map(|r| r.group), actor.position, actor.phase, actor.npc_candidate, aim, actor.strafe.is_some(), preview.clip_name, actor.jump.map_or(0, |j| j.slams));
        }
        // Stop just outside body contact (player capsule radius + the NPC body sphere).
        let contact = actor.mover.map_or(1.0, |m| m.profile.radius) + actor.npc_capsule_radius.unwrap_or(1.5) + 0.6;
        let in_flyback = npc.recoil.as_ref().is_some_and(|r| r.group.starts_with("flyback"));
        if h.frame > 100 && h.npc_done.is_none() {
            match h.npc_stage {
                0 => {
                    if npc.lying() {
                        // A flyback already laid it down: go grab it.
                        h.npc_stage = 2;
                        h.npc_mark = h.frame;
                    } else {
                        // In range, face it first (stick pushed toward it until within 20 degrees; the
                        // solid body stops the step), as a player would before attacking.
                        let facing = (Quat::from_rotation_y(actor.heading) * Vec3::Z).with_y(0.0).normalize_or_zero();
                        let to = (npc.position - actor.position).with_y(0.0);
                        let in_range = to.length() <= contact;
                        let faced = facing.dot(to.normalize_or_zero()) >= 0.99 || t >= 600;
                        if !in_range || !faced {
                            steer(&mut keys, npc.position, if in_range { 0.0 } else { contact });
                        } else if steer(&mut keys, npc.position, contact) && actor.phase == "robot" && !in_flyback {
                            // First approach of a shooter: a Weapon1 burst at the NPC.
                            h.npc_stage = if actor.can_shoot && !h.npc_shot { 5 } else { 1 };
                            h.npc_shot |= actor.can_shoot;
                            h.npc_mark = h.frame;
                        }
                    }
                    if t > 900 {
                        h.npc_done = Some(h.frame);
                    }
                }
                1 => {
                    // Attempt cycle: combo, jump slam (JumpSlam ability), special (LAB key G held
                    // 4 s, steering into the NPC: Barricade's only melee hits are its flail special).
                    let mut kinds = vec!["combo"];
                    if actor.ability_bits & 0x8000 != 0 {
                        kinds.push("slam");
                    }
                    if !actor.special_kinds.is_empty() {
                        kinds.push("special");
                    }
                    // Probe TF_NPC_KIND=combo|slam|special: start the cycle at that kind (when this character has it).
                    let first = std::env::var("TF_NPC_KIND").ok().and_then(|k| kinds.iter().position(|v| *v == k)).unwrap_or(0);
                    let kind = kinds[(h.npc_combos as usize + first) % kinds.len()];
                    let length = if kind == "special" { 270 } else { 150 };
                    if kind == "slam" {
                        // Jump slam: jump, then attack inside this character's JumpSlamEnable..Disable
                        // window of jump_launch (as the melee scenario's slam step).
                        tap(&mut keys, KeyCode::Space, 1);
                        if t == 1 {
                            h.npc_slam_pressed = false;
                        }
                        let jd = actor.jump_definition;
                        let window = jd.slam_enable_time.max(0.0)..=jd.slam_disable_time.min(1.0);
                        if preview.clip_name.eq_ignore_ascii_case("jump_launch")
                            && actor.jump.is_some_and(|j| j.state == tf_core::jump::State::Jump { substate: 2 })
                            && window.contains(&preview.frame_ratio)
                            && !h.npc_slam_pressed
                        {
                            keys.press(KeyCode::KeyJ);
                            h.npc_slam_pressed = true;
                        } else if keys.pressed(KeyCode::KeyJ) {
                            keys.release(KeyCode::KeyJ);
                        }
                    } else if kind == "special" {
                        if t == 1 {
                            keys.press(KeyCode::KeyG);
                        }
                        if t >= 4 && t < 242 {
                            steer(&mut keys, npc.position, 0.5);
                        }
                        if t == 242 {
                            keys.release(KeyCode::KeyG);
                            steer(&mut keys, actor.position, 1.0);
                        }
                    } else {
                        // Combo: three presses (hit 1, queued 2, buffered 3).
                        tap(&mut keys, KeyCode::KeyJ, 1);
                        tap(&mut keys, KeyCode::KeyJ, 13);
                        tap(&mut keys, KeyCode::KeyJ, 19);
                    }
                    if t == 60 {
                        keys.press(KeyCode::F12);
                    }
                    if t == 61 {
                        keys.release(KeyCode::F12);
                    }
                    if (npc.lying() || in_flyback) && t > 62 && !keys.pressed(KeyCode::KeyJ) && actor.phase == "robot" {
                        // Launched: chase it while it flies, grab it once it lies.
                        h.npc_combos += 1;
                        h.npc_mark = h.frame;
                        h.npc_stage = 2;
                    } else if t > length {
                        h.npc_combos += 1;
                        h.npc_mark = h.frame;
                        h.npc_stage = if npc.lying() { 2 } else if h.npc_combos >= 8 { 9 } else { 0 };
                    }
                }
                2 => {
                    // No pickup abilities: nothing to lift; the run ends once it lies.
                    if actor.pickup_abilities.is_empty() && npc.lying() {
                        h.npc_done = Some(h.frame + 30);
                    }
                    // Chase the launched NPC and grab it while it lies (in reach: the actor's candidate test).
                    let reached = steer(&mut keys, npc.centre(), contact);
                    if (reached || actor.npc_candidate.is_some_and(|c| (c - actor.position).with_y(0.0).length() <= contact + 1.0)) && !keys.pressed(KeyCode::KeyE) && actor.phase == "robot" && npc.lying() {
                        keys.press(KeyCode::KeyE);
                        h.npc_stage = 3;
                        h.npc_mark = h.frame;
                    } else if !npc.lying() && !in_flyback && t > 10 {
                        h.npc_stage = 0;
                        h.npc_mark = h.frame;
                    }
                }
                3 => {
                    if t == 1 {
                        keys.release(KeyCode::KeyE);
                    }
                    if actor.holding && actor.phase == "robot" && t > 2 {
                        h.npc_stage = 4;
                        h.npc_mark = h.frame;
                    } else if t > 240 || (t > 30 && actor.phase == "robot" && !actor.holding) {
                        // Out of reach or it got up first: approach again.
                        h.npc_stage = if h.npc_combos >= 8 { 9 } else { 0 };
                        h.npc_mark = h.frame;
                    }
                }
                4 => {
                    if t == 20 {
                        keys.press(KeyCode::F12);
                    }
                    if t == 21 {
                        keys.release(KeyCode::F12);
                    }
                    tap(&mut keys, KeyCode::KeyJ, 40);
                    if t > 300 {
                        h.npc_stage = 9;
                    }
                }
                5 => {
                    // Turn the lab camera onto the NPC body (arrows: the aim is 60 units along the
                    // camera ray), hold Weapon1 (U) 100 frames, then wait for the strafe linger to end
                    // (attacks are not taken while strafing).
                    let mut aimed = false;
                    if let Ok(camera) = cameras.single() {
                        let f = camera.rotation * Vec3::NEG_Z;
                        let eye = camera.translation / actor.scale_factor().max(1e-6);
                        let to = (npc.centre() - eye).normalize_or_zero();
                        let yaw = f.with_y(0.0).normalize_or_zero().cross(to.with_y(0.0).normalize_or_zero()).y;
                        let pitch = to.y - f.y;
                        let want = [
                            (KeyCode::ArrowLeft, yaw > 0.03),
                            (KeyCode::ArrowRight, yaw < -0.03),
                            (KeyCode::ArrowUp, pitch > 0.03),
                            (KeyCode::ArrowDown, pitch < -0.03),
                        ];
                        for (key, on) in want {
                            if on && !keys.pressed(key) {
                                keys.press(key);
                            } else if !on && keys.pressed(key) {
                                keys.release(key);
                            }
                        }
                        aimed = yaw.abs() <= 0.05 && pitch.abs() <= 0.05;
                    }
                    if aimed && h.npc_fire.is_none() {
                        h.npc_fire = Some(h.frame);
                        keys.press(KeyCode::KeyU);
                    }
                    let fired = h.npc_fire.map_or(0, |f| h.frame - f);
                    if fired == 30 {
                        keys.press(KeyCode::F12);
                    }
                    if fired == 31 {
                        keys.release(KeyCode::F12);
                    }
                    if (fired >= 100 || npc.stats.projectile_hits >= 1) && keys.pressed(KeyCode::KeyU) {
                        keys.release(KeyCode::KeyU);
                    }
                    let done = (fired > 100 || (npc.stats.projectile_hits >= 1 && !keys.pressed(KeyCode::KeyU))) && actor.strafe.is_none() && actor.phase == "robot";
                    if done || t > 600 {
                        for key in [KeyCode::KeyU, KeyCode::ArrowLeft, KeyCode::ArrowRight, KeyCode::ArrowUp, KeyCode::ArrowDown] {
                            keys.release(key);
                        }
                        h.npc_stage = 0;
                        h.npc_mark = h.frame;
                    }
                }
                _ => h.npc_done = Some(h.frame + 30),
            }
        }
    }
    if h.scenario.as_deref() == Some("pickup") {
        // Real input path: teleport before a prop, walk a little to face it, E grabs, carry-walk,
        // then J throws (block), T drops (small) or J pole-attacks then E throws (pole).
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        let order = [tf_core::pickup::Kind::Block, tf_core::pickup::Kind::Small, tf_core::pickup::Kind::Pole];
        if h.frame == 100 {
            h.pickup_mark = 100;
        }
        let t = h.frame.saturating_sub(h.pickup_mark);
        // What the player sees: the drawn pelvis must not jump against the actor during a pickup / swing / throw clip
        // or in the third of a second after it, the actor itself must stay where the clip took it, and the robot
        // must not turn by itself afterwards.
        let pelvis = preview.bone_names.iter().position(|n| n.to_ascii_lowercase().contains("pelvis")).unwrap_or(0);
        // The original decides by the outgoing clip alone whether the drawn body drops the root travel (0x538afb), so a
        // blend from an idle without TRACKROOT (Jazz) slides the body ahead and drops it back: kept, reported apart.
        let slide = preview.incoming_root.as_ref().is_some_and(|r| r.track_root) && preview.current_root.as_ref().is_some_and(|r| !r.track_root);
        let body = preview.pose_world.get(pelvis).map(|p| {
            let turn = Mat4::from_scale_rotation_translation(Vec3::splat(actor.actor_scale), Quat::from_rotation_y(actor.heading), Vec3::ZERO);
            (turn.transform_point3(p.w_axis.truncate()), actor.position, slide)
        });
        if actor.phase == "pickup" {
            h.pickup_since = 0;
            h.pickup_exit_heading = actor.heading_units;
        } else {
            h.pickup_since = h.pickup_since.saturating_add(1);
        }
        if h.pickup_since <= 20 && !(h.pickup_stage == 0 && t <= 3) {
            if let (Some(a), Some(b)) = (h.pickup_body, body) {
                let mut step = (b.0 - a.0).with_y(0.0).length();
                if h.pickup_since > 0 {
                    step = step.max((b.1 - a.1).with_y(0.0).length());
                }
                if a.2 || b.2 {
                    h.pickup_native_slide = h.pickup_native_slide.max(step);
                } else if step > h.pickup_snap.0 {
                    h.pickup_snap = (step, format!("{} {} +{}", preview.clip_name, h.frame, h.pickup_since));
                }
            }
            if h.pickup_since > 0 && !keys.any_pressed([KeyCode::KeyW, KeyCode::KeyA, KeyCode::KeyS, KeyCode::KeyD]) {
                let turned = tf_core::melee::wrap16(i32::from(actor.heading_units) - i32::from(h.pickup_exit_heading)).unsigned_abs();
                h.pickup_turn = h.pickup_turn.max(turned);
            }
        }
        h.pickup_body = body;
        let tap = |keys: &mut ButtonInput<KeyCode>, k: KeyCode, at: u32| {
            if t == at {
                keys.press(k);
            }
            if t == at + 1 {
                keys.release(k);
            }
        };
        if h.frame >= 100 && h.pickup_done.is_none() {
            let kind = order[h.pickup_round.min(2)];
            let index = [tf_core::pickup::Kind::Block, tf_core::pickup::Kind::Pole, tf_core::pickup::Kind::Small].iter().position(|k| *k == kind).unwrap();
            let v = -8.0 + 8.0 * index as f32;
            let can = actor.pickup_abilities.contains(&kind);
            match h.pickup_stage {
                0 => {
                    if t == 1 {
                        actor.teleport = Some(props::lane_point(1.0, v));
                    }
                    // Walk up until this frame's pickup target is the wanted kind (or give up).
                    let target = actor.pickup_candidate.is_some_and(|(_, k)| k == kind);
                    if t == 10 {
                        keys.press(KeyCode::KeyW);
                    }
                    if t > 10 && keys.pressed(KeyCode::KeyW) && (target || t > 200) {
                        keys.release(KeyCode::KeyW);
                        h.pickup_e = Some(t + 20);
                    }
                    if h.pickup_e == Some(t) {
                        keys.press(KeyCode::KeyE);
                    }
                    if h.pickup_e.is_some_and(|e| t == e + 1) {
                        keys.release(KeyCode::KeyE);
                    }
                    if t > 12 && (actor.holding && actor.phase == "robot" || t > 400) {
                        h.pickup_e = None;
                        h.pickup_stage = 1;
                        h.pickup_mark = h.frame;
                    }
                }
                1 => {
                    // Carry walk.
                    if t == 1 {
                        keys.press(KeyCode::KeyW);
                    }
                    if t == 40 {
                        keys.press(KeyCode::F12);
                    }
                    if t == 41 {
                        keys.release(KeyCode::F12);
                    }
                    if t == 60 {
                        keys.release(KeyCode::KeyW);
                    }
                    if t > 80 {
                        h.pickup_e = None;
                        h.pickup_stage = 2;
                        h.pickup_mark = h.frame;
                    }
                }
                2 => {
                    // Only a character holding the prop gets the action keys (T would transform or dig).
                    match kind {
                        _ if !can || !actor.holding && t < 3 => {}
                        tf_core::pickup::Kind::Block => tap(&mut keys, KeyCode::KeyJ, 1),
                        tf_core::pickup::Kind::Small => tap(&mut keys, KeyCode::KeyT, 1),
                        tf_core::pickup::Kind::Pole => {
                            tap(&mut keys, KeyCode::KeyJ, 1);
                            // After the pole attack: E (grab) throws.
                            if t > 3 && actor.phase == "robot" && actor.holding && h.pickup_e.is_none() {
                                keys.press(KeyCode::KeyE);
                                h.pickup_e = Some(t);
                            } else if keys.pressed(KeyCode::KeyE) {
                                keys.release(KeyCode::KeyE);
                            }
                        }
                    }
                    if t == 12 {
                        keys.press(KeyCode::F12);
                    }
                    if t == 13 {
                        keys.release(KeyCode::F12);
                    }
                    // The round ends once the actor is back in the ordinary state (a long pole attack
                    // can delay the throw), capped at 10 s.
                    if (t > 240 && actor.phase == "robot") || t > 600 || (!can && t > 20) {
                        h.pickup_round += 1;
                        h.pickup_stage = 0;
                        h.pickup_mark = h.frame;
                        if h.pickup_round >= 3 {
                            h.pickup_done = Some(h.frame + 10);
                        }
                    }
                }
                _ => {}
            }
        }
    }
    if h.scenario.as_deref() == Some("climb") {
        // Real input path: W walks into the type-5 climb lane wall, then (raw pad stick) climbs up;
        // ClimbOver vaults onto the top. Stage 1 re-attaches and Space jumps off.
        let tap = |keys: &mut ButtonInput<KeyCode>, k: KeyCode, at: u32, frame: u32| {
            if frame == at {
                keys.press(k);
            }
            if frame == at + 1 {
                keys.release(k);
            }
        };
        tap(&mut keys, KeyCode::Tab, 60, h.frame);
        let lane = course::lane_origin(course::CLIMB_LANE);
        let t = h.frame.saturating_sub(h.climb_mark);
        let pelvis = preview.bone_names.iter().position(|n| n.to_ascii_lowercase().contains("pelvis")).unwrap_or(0);
        let body = preview.pose_world.get(pelvis).map(|p| p.w_axis.truncate() * actor.actor_scale);
        // Seconds, not ticks: the scenario runs at 30 and at 60 Hz.
        let ticks = |seconds: f32| (seconds * tick::tick_hz() as f32).round() as u32;
        if h.frame == 100 {
            h.climb_stand = body.unwrap_or_default();
        }
        let vaulting = actor.climb.as_ref().is_some_and(|c| c.sub == 8);
        h.climb_vault_age = if vaulting { 0 } else { h.climb_vault_age.saturating_add(1) };
        let turn = Quat::from_rotation_y(actor.heading);
        if let (Some(a), Some(b)) = (h.climb_body, body) {
            if vaulting {
                h.climb_drawn.0 = b.distance(h.climb_stand);
            } else if h.climb_vault_age <= ticks(0.4) {
                // World positions: body and pose overshoot the split by the same step and cancel out (0x424290).
                h.climb_drawn.1 = h.climb_drawn.1.max((h.climb_at + turn * a).distance(actor.position + turn * b) * tick::tick_hz() as f32);
            }
        }
        h.climb_body = body;
        h.climb_at = actor.position;
        if actor.phase == "climb" && matches!(h.climb_phase.as_str(), "jump" | "fall") {
            h.climb_from_jump = true;
        }
        h.climb_phase = actor.phase.clone();
        match h.climb_stage {
            0 => {
                if h.frame == 100 {
                    actor.teleport = Some(lane);
                    h.climb_mark = 100;
                    if !camera_rig.disabled {
                        // Native camera (TF_NATIVE_CAMERA=1): face the wall and rebuild the rig behind
                        // the player so the camera-relative W walks in, as the lab camera's view does.
                        let f = course::forward();
                        let u = ((f.x.atan2(f.z) * (65536.0 / std::f32::consts::TAU)).trunc() as i32) as u16;
                        actor.heading_units = u;
                        actor.target_heading_units = u;
                        actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
                        camera_rig.robot = None;
                    }
                }
                if h.frame == 110 {
                    keys.press(KeyCode::KeyW);
                }
                let s = &actor.climb_stats;
                let ended = s.vault_ends + s.hang_ends > 0 && actor.phase == "robot";
                if h.frame > 110 && (ended || (!actor.can_climb && t > 400) || t > 1500) {
                    if ended {
                        h.climb_roof = Some(actor.position.y);
                    }
                    keys.release(KeyCode::KeyW);
                    h.climb_stage = 1;
                    h.climb_mark = h.frame;
                }
                if actor.phase == "climb" && actor.climb_stats.climb_ticks == 90 {
                    keys.press(KeyCode::F12);
                }
                if actor.climb.as_ref().is_some_and(|c| c.sub == 8) && actor.climb_stats.vaults == 1 && !keys.pressed(KeyCode::F12) && t % 10 == 0 {
                    keys.press(KeyCode::F12);
                }
            }
            1 => {
                if t == 30 {
                    actor.teleport = Some(lane);
                }
                // This stage drives the stick, not the W key: play has no W key press (pad.rs turns the
                // keyboard and the pad both into the stick), so only the stick proves climbing works in play.
                if t == 40 {
                    pad.synthetic = Some((0, Vec2::Y, Vec2::ZERO));
                }
                if actor.phase == "climb" && h.climb_attach.is_none() {
                    h.climb_attach = Some(h.frame);
                    h.climb_pad_foot = actor.position.y;
                }
                // Tall robots find the ledge a metre up, so the jump off comes as soon as the stick has climbed.
                let rise = h.climb_attach.map(|_| actor.position.y - h.climb_pad_foot);
                if rise.is_some_and(|r| r > 0.5) || t > ticks(7.0) {
                    h.climb_pad_rise = rise;
                    pad.synthetic = None;
                    keys.press(KeyCode::Space);
                    h.climb_stage = 2;
                    h.climb_mark = h.frame;
                }
            }
            2 => {
                // Onto the wall out of a jump: the jump state must hand its permissions back (climb::driver, 0x4637ce).
                if t == 1 {
                    keys.release(KeyCode::Space);
                }
                if t == 6 {
                    keys.press(KeyCode::F12);
                }
                // Away from the wall before the landing: a landed robot may take the wall again at once (Blackout, Megatron).
                if (t >= 4 && actor.phase != "climb") || t > ticks(6.0) {
                    actor.teleport = Some(lane);
                    h.climb_from_jump = false;
                    h.climb_stage = 3;
                    h.climb_mark = h.frame;
                }
            }
            3 => {
                if t == ticks(1.0) {
                    pad.synthetic = Some((0, Vec2::Y, Vec2::ZERO));
                }
                tap(&mut keys, KeyCode::Space, h.climb_mark + ticks(1.0) + 10, h.frame);
                // The stick stays up until the vault; no ClimbOver: a jump off the ledge after a while.
                tap(&mut keys, KeyCode::Space, h.climb_mark + ticks(8.0), h.frame);
                if h.climb_from_jump && vaulting {
                    pad.synthetic = None;
                }
                let down = actor.phase == "robot" && actor.mover.is_some_and(|m| m.support.supported);
                if (h.climb_from_jump && down) || t > ticks(14.0) {
                    pad.synthetic = None;
                    h.climb_stage = 4;
                    h.climb_mark = h.frame;
                }
            }
            4 => {
                tap(&mut keys, KeyCode::Space, h.climb_mark + ticks(0.75), h.frame);
                h.climb_rejump |= t > ticks(0.75) && actor.phase == "jump";
                if t > ticks(1.5) && (actor.phase == "robot" || t > ticks(6.0)) {
                    h.climb_stage = 5;
                    h.climb_done = Some(h.frame);
                }
            }
            _ => {}
        }
        if keys.pressed(KeyCode::F12) && !keys.just_pressed(KeyCode::F12) {
            keys.release(KeyCode::F12);
        }
    }
    if h.scenario.as_deref() == Some("airwall") {
        // VEH-18: face the lab tower (course::tower_center, 600 m camera-left), transform to the jet, fly W into its
        // face. Expect the air sphere's contact loop to run and the jet's nose-first contact to press transform.
        if h.frame == 62 {
            let to = course::tower_center().with_y(0.0).normalize();
            let heading = to.x.atan2(to.z).rem_euclid(std::f32::consts::TAU);
            let u = (heading / std::f32::consts::TAU * 65536.0) as u32 as u16;
            actor.heading_units = u;
            actor.target_heading_units = u;
            actor.heading = f32::from(u) * (std::f32::consts::TAU / 65536.0);
        }
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false),
            (220, KeyCode::KeyW, true),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        if let Some((spec, air)) = actor.flight {
            h.flight_jet = spec.jet;
            let d = (driving::mirror(air.position) - course::tower_center()).with_y(0.0).length();
            h.aircrash.2 = h.aircrash.2.min(d);
        }
        // Takeoff contacts (the ground at the transform) are the baseline; the tower contact comes after the run-up.
        if h.frame == 219 {
            h.carturn_start = Some(actor.air_contact_steps);
        }
        if h.aircrash.0.is_none() && h.frame > 220 && h.carturn_start.is_some_and(|b| actor.air_contact_steps > b) {
            h.aircrash.0 = Some(h.frame);
        }
    }
    if h.scenario.as_deref() == Some("aircrash") {
        // VEH-18 V18.4: fly as in `flight`, then at frame 300 the air form's health drops to 5 (<= 10): the crash.
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false),
            (220, KeyCode::KeyW, true),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        if h.frame == 300 && actor.flight.is_some() {
            if let Some(v) = actor.victim.as_mut() {
                v.health = 5.0;
            }
        }
        if h.aircrash.0.is_none() && actor.air_crashes > 0 {
            h.aircrash.0 = Some(h.frame);
        }
        if h.aircrash.1.is_none() && actor.air_crash_explosions > 0 {
            h.aircrash.1 = Some(h.frame);
        }
        if actor.air_crash.is_some() {
            h.aircrash.2 = h.aircrash.2.min(actor.air_body.map_or(f32::MAX, |b| b.y));
        }
        return;
    }
    if h.scenario.as_deref() == Some("flight") {
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false),
            (220, KeyCode::KeyW, true), (320, KeyCode::KeyD, true), (380, KeyCode::KeyD, false),
            (400, KeyCode::KeyR, true), (460, KeyCode::KeyR, false), (500, KeyCode::KeyW, false),
            (560, KeyCode::KeyT, true), (561, KeyCode::KeyT, false),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        if let Some((spec, air)) = actor.flight {
            h.flight_jet = spec.jet;
            if h.frame > 240 {
                let forward = air.velocity.dot(air.heading);
                h.flight_min_forward = h.flight_min_forward.min(forward);
                h.flight_min_altitude = h.flight_min_altitude.min(air.position.y);
                h.flight_max_altitude = h.flight_max_altitude.max(air.position.y);
                h.flight_frames += 1;
            }
        }
        // Air damage smoke / fire (0x4423b0): health below 75 % from frame 400, below 30 % from 450.
        if let Some(v) = actor.victim.as_mut() {
            if h.frame == 400 {
                v.health = 0.5 * v.max_health;
            } else if h.frame == 450 {
                v.health = 0.2 * v.max_health;
            }
        }
        for frame in [250, 350, 450, 520, 620, 900] {
            if h.frame == frame { keys.press(KeyCode::F12); }
            if h.frame == frame + 1 { keys.release(KeyCode::F12); }
        }
        return;
    }
    if h.scenario.as_deref() == Some("drive") {
        // Transform, accelerate 4 s, steer 1 s, brake, transform back (LAB keys).
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false),
            (220, KeyCode::KeyW, true), (300, KeyCode::KeyU, true), (420, KeyCode::KeyU, false),
            // Horn: toggles the siren on a Barricade (no effect for other cars).
            (190, KeyCode::KeyH, true), (191, KeyCode::KeyH, false),
            // Nitro boost for 1 s (start / loop / end sounds).
            (340, KeyCode::ShiftLeft, true), (400, KeyCode::ShiftLeft, false),
            (460, KeyCode::KeyD, true), (520, KeyCode::KeyD, false),
            (580, KeyCode::KeyW, false), (580, KeyCode::KeyS, true), (700, KeyCode::KeyS, false),
            (760, KeyCode::KeyT, true), (761, KeyCode::KeyT, false),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        if let Some(sim) = actor.car.as_ref() {
            h.drive_frames += 1;
            h.drive_max_speed = h.drive_max_speed.max(sim.car.speed);
            let p = actor.position;
            let start = *h.drive_start.get_or_insert(p);
            h.drive_max_distance = h.drive_max_distance.max(p.with_y(0.0).distance(start.with_y(0.0)));
        }
        for frame in [200, 330, 400, 500, 650] {
            if h.frame == frame { keys.press(KeyCode::F12); }
            if h.frame == frame + 1 { keys.release(KeyCode::F12); }
        }
        return;
    }
    if h.scenario.as_deref() == Some("skid") {
        // Accelerate 4 s, transform out at speed (TransformSkid on landing), wait.
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (80, KeyCode::KeyT, true), (81, KeyCode::KeyT, false),
            (440, KeyCode::KeyT, true), (441, KeyCode::KeyT, false),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        // The pad, as in play: the stick is held sideways right up to the transform, the car drives on its
        // button, and nothing is touched after the transform out. The robot must stay where the skid ends.
        if h.frame > 61 {
            let stick = if h.frame <= 80 { Vec2::X } else { Vec2::ZERO };
            let held = if (200..=440).contains(&h.frame) { pad::bit::RDOWN } else { 0 };
            pad.synthetic = Some((held, stick, Vec2::ZERO));
        }
        if h.skid_frames > 0 && actor.phase == "robot" {
            let exit = *h.skid_exit_heading.get_or_insert(actor.heading_units);
            let turned = tf_core::melee::wrap16(i32::from(actor.heading_units) - i32::from(exit)).unsigned_abs();
            h.skid_turn = h.skid_turn.max(turned);
            if ["walk", "run"].iter().any(|g| preview.clip_name.to_ascii_lowercase().starts_with(g)) {
                h.skid_steps += 1;
            }
        }
        if actor.phase == "transform_land" && actor.transform_sub == 12 {
            if h.skid_frames == 0 {
                h.skid_entry_speed = actor.mover.map_or(0.0, |m| m.velocity.with_y(0.0).length());
            }
            h.skid_frames += 1;
        }
        for frame in [470, 530, 560] {
            if h.frame == frame { keys.press(KeyCode::F12); }
            if h.frame == frame + 1 { keys.release(KeyCode::F12); }
        }
        return;
    }
    if h.scenario.as_deref() == Some("melee") {
        // Reactive step sequence (real input path): each step starts once the actor is back in the
        // ordinary state, not strafing, for 20 frames. Steps: combo (3 presses), block + counter,
        // double-flick dodge, LAB hit level 1, jump + slam in the character's window, strafe +
        // strafe dodge, LAB hit level 3 (flyback), strafe jump. LAB keys J L W X C U S Space.
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        let idle = actor.enabled && actor.phase == "robot" && actor.strafe.is_none();
        if h.frame > 90 && h.melee_step < 10 {
            if h.melee_step_frame == 0 {
                h.melee_idle = if idle { h.melee_idle + 1 } else { 0 };
                if h.melee_idle >= 20 {
                    h.melee_step += 1;
                    h.melee_step_frame = h.frame;
                }
            }
            if h.melee_step_frame > 0 {
                let t = h.frame - h.melee_step_frame;
                let script: &[(u32, KeyCode, bool)] = match h.melee_step {
                    1 => &[(0, KeyCode::KeyJ, true), (1, KeyCode::KeyJ, false), (12, KeyCode::KeyJ, true), (13, KeyCode::KeyJ, false), (18, KeyCode::KeyJ, true), (19, KeyCode::KeyJ, false)],
                    2 => &[(0, KeyCode::KeyL, true), (60, KeyCode::KeyJ, true), (61, KeyCode::KeyJ, false), (62, KeyCode::KeyL, false)],
                    3 => &[(0, KeyCode::KeyW, true), (3, KeyCode::KeyW, false), (7, KeyCode::KeyW, true), (11, KeyCode::KeyW, false)],
                    4 => &[(0, KeyCode::KeyX, true), (1, KeyCode::KeyX, false)],
                    5 => &[(0, KeyCode::Space, true), (1, KeyCode::Space, false)],
                    6 => &[(0, KeyCode::KeyU, true), (15, KeyCode::KeyS, true), (18, KeyCode::KeyS, false), (22, KeyCode::KeyS, true), (26, KeyCode::KeyS, false), (80, KeyCode::KeyU, false)],
                    // HYG-5: a low-health actor (the 300 HP drones) dies to MELEECOMBO_MAX, so its flyback hit moves to
                    // the terminal step (after the strafe jump and the specials).
                    7 if actor.victim.as_ref().is_some_and(|v| v.max_health < 1000.0) => &[],
                    7 => &[(0, KeyCode::KeyC, true), (1, KeyCode::KeyC, false)],
                    8 => &[(0, KeyCode::KeyU, true), (20, KeyCode::Space, true), (21, KeyCode::Space, false), (100, KeyCode::KeyU, false)],
                    // LAB key G: the character's special (natively AI), held 4 s.
                    // F5 first: fresh lab target (200 HP) so the special's own hits are measured.
                    9 => &[(0, KeyCode::F5, true), (1, KeyCode::F5, false), (2, KeyCode::KeyG, true)],
                    _ => &[],
                };
                for &(at, key, pressed) in script {
                    if t == at {
                        if pressed { keys.press(key) } else { keys.release(key) }
                    }
                }
                // G is held 4 s; a sonic round holds until its boom fires (cap 15 s): a character whose
                // sonic clips are missing plays the substituted idle at the entries' RATE (BumbleBee07).
                let sonic = actor.special_kinds.get(h.special_round) == Some(&"sonic");
                let g_end = if sonic && actor.booms <= h.special_booms { 900 } else { 242 };
                if h.melee_step == 9 && t == 2 {
                    h.special_booms = actor.booms;
                }
                if h.melee_step == 9 && t >= g_end && keys.pressed(KeyCode::KeyG) {
                    keys.release(KeyCode::KeyG);
                    h.special_g_end = t;
                }
                // Mad man round: fire1 (U) -> slot 0, both -> slot 2 (IronhideAAGun), fire2 (I) -> slot 1.
                if h.melee_step == 9 && actor.special_kinds.get(h.special_round) == Some(&"mad_man") {
                    for (at, key, pressed) in [(4, KeyCode::KeyU, true), (100, KeyCode::KeyI, true), (160, KeyCode::KeyU, false), (220, KeyCode::KeyI, false)] {
                        if t == at {
                            if pressed { keys.press(key) } else { keys.release(key) }
                        }
                    }
                }
                // Special step: steer at the lab target with WASD from the camera's view, so the
                // charge / flail locomotion carries the FLAIL contact points through it.
                if h.melee_step == 9 && t >= 4 {
                    let steer = [KeyCode::KeyW, KeyCode::KeyS, KeyCode::KeyD, KeyCode::KeyA];
                    let mut want = [false; 4];
                    if let (true, Ok(camera)) = (keys.pressed(KeyCode::KeyG), cameras.single()) {
                        let to = (combat.target.center - actor.position).with_y(0.0);
                        let forward = (camera.rotation * Vec3::NEG_Z).with_y(0.0).normalize_or_zero();
                        let right = (camera.rotation * Vec3::X).with_y(0.0).normalize_or_zero();
                        let (f, r, n) = (to.dot(forward), to.dot(right), to.length() * 0.38);
                        want = [f > n, f < -n, r > n, r < -n];
                    }
                    for (key, on) in steer.into_iter().zip(want) {
                        if on && !keys.pressed(key) {
                            keys.press(key);
                        } else if !on && keys.pressed(key) {
                            keys.release(key);
                        }
                    }
                }
                // Captures part-way through each step.
                let shot = match h.melee_step { 2 => Some(40), 3 => Some(14), 4 => Some(10), 5 => Some(25), 6 => Some(32), 7 => Some(18), 8 => Some(32), 9 => Some(150), _ => None };
                if let Some(shot) = shot {
                    if t == shot { keys.press(KeyCode::F12); }
                    if t == shot + 1 { keys.release(KeyCode::F12); }
                }
                // Slam: attack press inside this character's JumpSlamEnable..Disable window.
                if h.melee_step == 5 {
                    let jd = actor.jump_definition;
                    let window = jd.slam_enable_time.max(0.0)..=jd.slam_disable_time.min(1.0);
                    if preview.clip_name.eq_ignore_ascii_case("jump_launch")
                        && actor.jump.is_some_and(|j| j.state == tf_core::jump::State::Jump { substate: 2 })
                        && window.contains(&preview.frame_ratio)
                        && !h.melee_phases.contains("slam_pressed")
                    {
                        keys.press(KeyCode::KeyJ);
                        h.melee_phases.insert("slam_pressed".into());
                    } else if keys.pressed(KeyCode::KeyJ) {
                        keys.release(KeyCode::KeyJ);
                    }
                }
                // The jump step stays active through the jump so the slam window can be met.
                let last = if h.melee_step == 5 {
                    90
                } else if h.melee_step == 9 {
                    if keys.pressed(KeyCode::KeyG) { u32::MAX - 3 } else { h.special_g_end.max(242) }
                } else {
                    script.iter().map(|k| k.0).max().unwrap_or(0)
                };
                if t > last + 2 {
                    // Step done once its keys ran; the next waits for idle again.
                    h.melee_step_frame = 0;
                    h.melee_idle = 0;
                    if h.melee_step == 9 {
                        // One round per enabled special (G takes the next kind each press).
                        h.special_round += 1;
                        h.melee_step = if h.special_round < actor.special_kinds.len() { 8 } else { 10 };
                    }
                }
            }
        }
        // Last step: V (script kill 0x437eb0) -> death 0x10 plays death1 and is terminal; a J
        // press afterwards must not leave it.
        if h.melee_step == 10 && idle {
            h.melee_step = 11;
            h.melee_step_frame = h.frame;
            // The deferred flyback (HYG-5) is the low-health actor's terminal hit; everyone else takes the V kill.
            let deferred = actor.victim.as_ref().is_some_and(|v| v.max_health < 1000.0);
            keys.press(if deferred { KeyCode::KeyC } else { KeyCode::KeyV });
        }
        if h.melee_step == 11 {
            let t = h.frame - h.melee_step_frame;
            if t == 1 {
                keys.release(KeyCode::KeyV);
                keys.release(KeyCode::KeyC);
            }
            // HYG-6: the deferred flyback hit does not always kill (DroneCement takes 0 damage from it); once the
            // actor is back on its feet alive, the V script kill ends the run as for everyone else.
            if t >= 240 && idle && !actor.death_finished && actor.phase == "robot" && !keys.pressed(KeyCode::KeyV) && h.melee_done.is_none() {
                keys.press(KeyCode::KeyV);
            } else if t >= 241 && keys.pressed(KeyCode::KeyV) {
                keys.release(KeyCode::KeyV);
            }
            if actor.death_finished && h.melee_done.is_none() {
                keys.press(KeyCode::KeyJ);
                h.melee_done = Some(h.frame + 30);
            } else if keys.pressed(KeyCode::KeyJ) {
                keys.release(KeyCode::KeyJ);
            }
            if t == 20 {
                keys.press(KeyCode::F12);
            }
            if t == 21 {
                keys.release(KeyCode::F12);
            }
            if t > 900 && h.melee_done.is_none() {
                h.melee_done = Some(h.frame + 1);
            }
        }
        let phase = actor.phase.clone();
        h.melee_phases.insert(phase.clone());
        if actor.jump.is_some_and(|j| matches!(j.state, tf_core::jump::State::StrafeJump { .. })) {
            h.melee_phases.insert("strafe_jump".into());
        }
        if phase == "recoil" && actor.recoil.as_ref().is_some_and(|r| r.group.starts_with("flyback")) {
            let g = actor.recoil.as_ref().unwrap().group.to_string();
            if h.flyback_groups.last() != Some(&g) {
                h.flyback_groups.push(g);
            }
        }
        if h.melee_capture.is_none() && actor.combo_hits[3..].iter().sum::<u32>() > 0 {
            h.melee_capture = Some(h.frame + 6);
        }
        let third = h.melee_capture;
        for frame in third.into_iter() {
            if h.frame == frame { keys.press(KeyCode::F12); }
            if h.frame == frame + 1 { keys.release(KeyCode::F12); }
        }
        return;
    }
    if h.scenario.as_deref() == Some("shoot") {
        // Weapon1 held 4 s, linger expiry, then a Weapon2 tap (LAB keys U / I).
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true), (61, KeyCode::Tab, false),
            (120, KeyCode::KeyU, true), (360, KeyCode::KeyU, false),
            (600, KeyCode::KeyI, true), (601, KeyCode::KeyI, false),
            // Sideways while firing: the legs turn away from the aim, so the gun arm shows which one it follows.
            (240, KeyCode::KeyA, true), (350, KeyCode::KeyA, false),
        ] {
            if h.frame == frame {
                if pressed { keys.press(key) } else { keys.release(key) }
            }
        }
        // A character whose strafe_idle has no MISSILEPOS muzzle but strafe_n has one (the
        // armoured-car drone) can only fire while strafing forward: hold W through Weapon1.
        if h.frame == 120 {
            let muzzle = |g: &str| preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(g) && e.commands.iter().any(|c| c.arguments.iter().any(|a| a.eq_ignore_ascii_case("MISSILEPOS"))));
            if !muzzle("strafe_idle") && muzzle("strafe_n") {
                keys.press(KeyCode::KeyW);
            }
        }
        if h.frame == 360 && keys.pressed(KeyCode::KeyW) {
            keys.release(KeyCode::KeyW);
        }
        // One extra capture the first time a native projectile model is live.
        if model_shot.is_none() && shooting.model_live > 0 && h.frame > 2 {
            *model_shot = Some(h.frame);
        }
        let extra = model_shot.map(|f| f + 1);
        for frame in [200, 300, 340, 615].into_iter().chain(extra) {
            if h.frame == frame { keys.press(KeyCode::F12); }
            if h.frame == frame + 1 { keys.release(KeyCode::F12); }
        }
        return;
    }
    if h.scenario.as_deref() == Some("course") {
        let mut results = std::mem::take(&mut h.course_results);
        course_run::drive(&h, &mut keys, &mut actor, &mut results);
        h.course_results = results;
        return;
    }
    if h.scenario.as_deref() == Some("root-motion") {
        if h.frame == 60 {
            keys.press(KeyCode::Tab);
        }
        if h.frame == 61 {
            keys.release(KeyCode::Tab);
        }
        for frame in [150, 300, 490, 600] {
            if h.frame == frame {
                keys.press(KeyCode::F12);
            }
            if h.frame == frame + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("blend") {
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true),
            (61, KeyCode::Tab, false),
            (80, KeyCode::KeyW, true),
            (120, KeyCode::ShiftLeft, true),
            (124, KeyCode::ShiftLeft, false),
            (126, KeyCode::ShiftLeft, true),
            (129, KeyCode::KeyW, false),
            (130, KeyCode::ShiftLeft, false),
        ] {
            if h.frame == frame {
                if pressed {
                    keys.press(key);
                } else {
                    keys.release(key);
                }
            }
        }
        for frame in [82, 122, 125, 127, 132, 160] {
            if h.frame == frame {
                keys.press(KeyCode::F12);
            }
            if h.frame == frame + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("rehearsal") {
        let has_transform = selected(&lib)
            .abilities
            .iter()
            .any(|v| v.eq_ignore_ascii_case("Transform"));
        let has_run = selected(&lib)
            .abilities
            .iter()
            .any(|v| v.eq_ignore_ascii_case("Run"));
        let has_dig = preview
            .entries
            .iter()
            .any(|e| e.group.eq_ignore_ascii_case("digundergrounddivein"));
        rehearsal::inject(
            &mut keys,
            h.frame,
            &actor,
            &preview,
            has_transform,
            has_run,
            has_dig,
            &mut rehearsal,
        );
        return;
    }
    if h.scenario.as_deref() == Some("jump") {
        // Standing jump with forward air control, a mid-air press the Jump/Fall
        // permissions must ignore, then a second jump after settling (JUMPPOWER up to 34).
        for (frame, key, pressed) in [
            (60, KeyCode::Tab, true),
            (61, KeyCode::Tab, false),
            (90, KeyCode::Space, true),
            (91, KeyCode::Space, false),
            (95, KeyCode::KeyW, true),
            (115, KeyCode::KeyW, false),
            (130, KeyCode::Space, true),
            (131, KeyCode::Space, false),
            (330, KeyCode::Space, true),
            (331, KeyCode::Space, false),
        ] {
            // TF_JUMP_DOUBLE=1: attack ~0.35 s after the first jump (live presses landed 0.336 s after the launch) = the double jump (jump sub 2, DoubleJump without
            // JumpSlam; live batch 24: Ironhide +16.75 m/s, jump_slam -> jump_slam_fall -> jump_slam_land). The lab
            // keyboard's attack is J (the native set's E is the lab grab key).
            if std::env::var("TF_JUMP_DOUBLE").is_ok_and(|v| v == "1") && (h.frame == 111 || h.frame == 112) {
                if h.frame == 111 {
                    keys.press(KeyCode::KeyJ);
                } else {
                    keys.release(KeyCode::KeyJ);
                }
            }
            if h.frame == frame {
                if pressed {
                    keys.press(key);
                } else {
                    keys.release(key);
                }
            }
        }
        for frame in [92, 120, 150, 175, 340, 370] {
            if h.frame == frame {
                keys.press(KeyCode::F12);
            }
            if h.frame == frame + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("digauto") {
        // MOVE-7: no Transform input at all; on diggable ground (class 2) with the cooldown run out the native state
        // selector 0x44fc10 step 4 dives by itself (Observed live, batch 46).
        if h.frame == 60 { keys.press(KeyCode::Tab); }
        if h.frame == 61 { keys.release(KeyCode::Tab); }
        if h.frame == 200 { keys.press(KeyCode::F12); }
        if h.frame == 201 { keys.release(KeyCode::F12); }
        // Then the attack press underground (lab J = attack 0x02): the attack jump-out ends in state 8 (live batch 46:
        // E underground -> jumpout -> state 8 at +1.44 s).
        if h.frame == 330 && actor.phase == "underground" {
            keys.press(KeyCode::KeyJ);
            h.dig_attack.1 = Some(h.frame);
        }
        if h.frame == 331 { keys.release(KeyCode::KeyJ); }
        return;
    }
    if h.scenario.as_deref() == Some("dig-fail") {
        for (frame, key) in [
            (60, KeyCode::Tab),
            (80, KeyCode::KeyT),
            (100, KeyCode::F12),
            (130, KeyCode::F12),
            (300, KeyCode::F12),
        ] {
            if h.frame == frame {
                keys.press(key);
            }
            if h.frame == frame + 1 {
                keys.release(key);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("combat") {
        for (frame, key) in [
            (60, KeyCode::Tab),
            (80, KeyCode::KeyJ),
            (210, KeyCode::KeyJ),
            (100, KeyCode::F12),
            (230, KeyCode::F12),
            (130, KeyCode::F12),
            (260, KeyCode::F12),
        ] {
            if h.frame == frame {
                keys.press(key);
            }
            if h.frame == frame + 1 {
                keys.release(key);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("play") {
        for (frame, key) in [
            (60, KeyCode::Tab),
            (80, KeyCode::KeyW),
            (160, KeyCode::KeyT),
            (240, KeyCode::KeyT),
            (360, KeyCode::KeyJ),
        ] {
            if h.frame == frame {
                keys.press(key);
            }
            if h.frame == frame + 1 && key != KeyCode::KeyW {
                keys.release(key);
            }
        }
        if h.frame == 140 {
            keys.release(KeyCode::KeyW);
        }
        for frame in [100, 190, 230, 270, 370, 430] {
            if h.frame == frame {
                keys.press(KeyCode::F12);
            }
            if h.frame == frame + 1 {
                keys.release(KeyCode::F12);
            }
        }
        return;
    }
    if h.scenario.as_deref() == Some("pose") {
        if h.frame == 60 {
            keys.press(KeyCode::KeyP);
        }
        if h.frame == 61 {
            keys.release(KeyCode::KeyP);
        }
    }
    if h.scenario.as_deref() == Some("tour") {
        let end = lib.candidates.len() as u32 * 40;
        if h.frame % 40 == 30 && h.frame < end {
            keys.press(KeyCode::F12);
        }
        if h.frame % 40 == 31 {
            keys.release(KeyCode::F12);
        }
        if h.frame % 40 == 0 && h.frame < end {
            keys.press(KeyCode::BracketRight);
        }
        if h.frame % 40 == 1 {
            keys.release(KeyCode::BracketRight);
        }
        return;
    }
    if h.scenario.as_deref() == Some("walk") {
        if h.frame == 60 {
            keys.press(KeyCode::KeyN);
            keys.press(KeyCode::KeyP);
        }
        if h.frame == 61 {
            keys.release(KeyCode::KeyN);
            keys.release(KeyCode::KeyP);
        }
    }
    if h.scenario.as_deref() == Some("browse") {
        if h.frame == 60 {
            keys.press(KeyCode::BracketRight);
        }
        if h.frame == 61 {
            keys.release(KeyCode::BracketRight);
        }
    }
    if h.scenario.is_some() && h.frame == 100 {
        keys.press(KeyCode::F12);
    }
    if h.scenario.is_some() && h.frame == 101 {
        keys.release(KeyCode::F12);
    }
}
fn input(
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time>,
    actor: Res<actor::Control>,
    mut lib: ResMut<Library>,
    mut cameras: Query<&mut Transform, With<LabCamera>>,
    mut exit: MessageWriter<AppExit>,
    native: Res<camera::Native>,
) {
    if keys.just_pressed(KeyCode::Escape) {
        exit.write(AppExit::Success);
    }
    let n = lib.candidates.len();
    if keys.just_pressed(KeyCode::BracketRight) && !actor.enabled {
        lib.selected = (lib.selected + 1) % n;
    }
    if keys.just_pressed(KeyCode::BracketLeft) && !actor.enabled {
        lib.selected = (lib.selected + n - 1) % n;
    }
    let mut cam = cameras.single_mut().expect("one lab camera");
    let dt = time.delta_secs().min(0.1);
    let axis = |positive, negative| {
        (keys.pressed(positive) as u8 as f32) - (keys.pressed(negative) as u8 as f32)
    };
    let local = Vec3::new(
        axis(KeyCode::KeyD, KeyCode::KeyA),
        axis(KeyCode::KeyE, KeyCode::KeyQ),
        axis(KeyCode::KeyS, KeyCode::KeyW),
    );
    let direction = cam.rotation * local.normalize_or_zero();
    if !actor.enabled {
        cam.translation += direction * dt * 22.0;
    }
    // With control enabled the native camera rig (camera.rs) owns the camera and reads the arrows.
    if !actor.enabled || !native.0 {
        cam.rotate_y(axis(KeyCode::ArrowLeft, KeyCode::ArrowRight) * dt);
        cam.rotate_local_x(axis(KeyCode::ArrowUp, KeyCode::ArrowDown) * dt);
    }
}
fn readout(
    lib: Res<Library>,
    preview: Res<character::Preview>,
    actor: Res<actor::Control>,
    combat: Res<combat::Combat>,
    shooting: Res<shooting::Shooting>,
    mut text: Query<&mut Text, With<Readout>>,
) {
    let c = selected(&lib);
    if actor.enabled {
        let weapons = shooting
            .names
            .iter()
            .zip(&shooting.weapons)
            .map(|(n, w)| format!("{} {}", n.as_deref().unwrap_or("-"), w.ammo))
            .collect::<Vec<_>>()
            .join(" | ");
        // Labelled extension (not native): the family's robot record names its donor.
        let extension = actor
            .family
            .as_ref()
            .and_then(|f| lib.candidates.get(f.robot))
            .and_then(|i| lib.catalog.characters.get(*i))
            .unwrap_or(c)
            .extension
            .as_ref()
            .map_or(String::new(), |e| {
                let donors: std::collections::BTreeSet<&str> = e.sources.iter().map(|s| s.donor.as_str()).collect();
                format!("EXTENSION (not native): borrowed from {}\n", donors.into_iter().collect::<Vec<_>>().join(" + "))
            });
        **text.single_mut().expect("one readout") = format!(
            "{}{} / {}\nROBOT REHEARSAL | speed {:.2}\n{} / frame {:.1}\n\nNeutral lab target: {:.0} HP / {} hits\n{} unimplemented attack events\n{} materials with remaining state limits\nWeapons {} | shots {} | strafe {} | shot target {:.0} HP\n\nWASD move / E attack / Q grab / Space jump / Shift block\nmouse look / LMB RMB fire / MMB lock / wheel transform\nTAB inspector / F12 capture (TF_LAB_KEYS=1: J T L U I O)\n\n{}",
            extension,
            c.name,
            actor.phase,
            actor.motion.velocity.length(),
            preview.clip_name,
            preview.clip_frame,
            combat.target.health,
            combat.hits,
            combat.unsupported.len(),
            preview.material_limits.len(),
            weapons,
            shooting.stats.shots,
            if actor.strafe.is_some() { "on" } else { "off" },
            shooting.target.health,
            shooting
                .error
                .as_deref()
                .or(combat.error.as_deref())
                .or(preview.animation_error.as_deref())
                .or(preview.blend_limit.as_deref())
                .unwrap_or(&actor.status)
        );
        return;
    }
    let tune = |key: &str| {
        c.tuning
            .get(key)
            .map(|v| v.join(" "))
            .unwrap_or_else(|| "not declared".into())
    };
    let abilities = c
        .abilities
        .chunks(4)
        .map(|chunk| chunk.join(" / "))
        .collect::<Vec<_>>()
        .join("\n");
    let status=preview.error.clone().or_else(||preview.animation_error.clone()).unwrap_or_else(||format!("{} meshes / {} bones / {} triangles\n{} textures / {} native missing-image materials",preview.meshes,preview.bones,preview.triangles,preview.textures,preview.native_fallback_materials));
    let status = if preview.clip_name.is_empty() {
        status
    } else {
        format!(
            "{status}\nPose: {} {:.1} (native rules; oracle pending)\nN idle/walk / M next clip / P play / B bind",
            preview.clip_name, preview.clip_frame
        )
    };
    let status = if preview.baked_bind {
        format!("{status}\nFull affine matrices (shear preserved)")
    } else {
        status
    };
    let status = if actor.enabled {
        format!(
            "{status}\nCONTROL: {} | speed {:.2}\n{}\nLAB target HP {:.0} / hits {} / F5 reset",
            actor.phase,
            actor.motion.velocity.length(),
            actor.status,
            combat.target.health,
            combat.hits
        )
    } else {
        format!(
            "{status}\nTAB control | Space jump | T transform | J punch / K kick\nLab flat-floor subset; full parity pending"
        )
    };
    **text.single_mut().expect("one readout") = format!(
        "SOURCE DEFINITION  {:02} / {:02}\n{} / {}\n\n{} archive entries verified\n{} configs / {} character definitions\n\nASSET INVENTORY\n{} models / {} animation files in folder\n{} included configuration files\n\nSOURCE VALUES (original units)\nMass: {}  |  Energy: {}\nRun speed: {}\nTransform to vehicle: {}\nTransform to robot: {}\n\nDECLARED ABILITIES\n{}\n\nIMPORT STATUS\n{}",
        lib.selected + 1,
        lib.candidates.len(),
        c.name,
        c.side.as_deref().unwrap_or("undeclared"),
        lib.entries,
        lib.catalog.scanned_configs,
        lib.catalog.characters.len(),
        c.model_files,
        c.animation_files,
        c.includes.len(),
        tune("MASS"),
        tune("ENERGY"),
        tune("AnimControl.RunSpeed"),
        tune("AnimControl.TransformToVehicleTime"),
        tune("AnimControl.TransformToRobotTime"),
        abilities,
        status
    );
}
fn capture(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    lib: Res<Library>,
    preview: Res<character::Preview>,
    actor: Res<actor::Control>,
    combat: Res<combat::Combat>,
    rehearsal: Res<rehearsal::Rehearsal>,
    mut root_probe: ResMut<root_probe::RootProbe>,
    forms_audit: Res<forms::FormsAudit>,
    dress: Res<dress::Dress>,
    shooting: Res<shooting::Shooting>,
    mut h: ResMut<Harness>,
    cameras: Query<&Transform, With<LabCamera>>,
    transforms: Query<&Transform>,
    (attachments, props, sound, npc, ai, hud, camera_rig, pad, lock, shield_assets, particles, game_clock, energon_host, prompt_host, world_bars, session_res): (Res<attachments::Attachments>, Res<props::Props>, Res<audio::Sound>, Res<npc::Npc>, Res<actors::AiActors>, Res<hud::Hud>, Res<camera::CameraRig>, Res<pad::Pad>, Res<lock::Lock>, Res<shield::ShieldAssets>, Res<particles::Particles>, Res<tick::GameClock>, Res<energon::Energon>, Res<prompts::PromptHost>, Res<worldbars::WorldBars>, Res<session::Session>),
    mut exit: MessageWriter<AppExit>,
) {
    use std::io::Write;
    let camera = cameras.single().expect("one lab camera");
    if h.scenario.as_deref() == Some("root-motion") {
        root_probe.observe(&actor, &preview);
    }
    let state = serde_json::json!({"frame":h.frame,"scenario":h.scenario,"character":selected(&lib).name,"selection":lib.selected,"camera_translation":camera.translation.to_array(),"camera_rotation":camera.rotation.to_array(),"model_submitted":preview.meshes>0 && preview.error.is_none(),"mesh_count":preview.meshes,"bone_count":preview.bones,"triangles":preview.triangles,"model_path":preview.path,"model_error":preview.error,"animation_error":preview.animation_error,"clip":preview.clip_name,"clip_frame":preview.clip_frame,"frame_ratio":preview.frame_ratio,"playing":preview.playing,"layer_mask":preview.layer_mask,"pose_convention":"native affine rules; runtime oracle pending","gameplay_ported":false,"native_tick_rate":null,"control_enabled":actor.enabled,"transform_sub":actor.transform_sub,"native_state":actor::native_state(&actor),"strafe_flags":actor.strafe.as_ref().map(|s| s.flags),"actor_phase":actor.phase,"actor_position":actor.position.to_array(),"actor_velocity":actor.motion.velocity.to_array(),"mover_velocity":actor.mover.map(|m| m.velocity.to_array()),"mover_supported":actor.mover.map(|m| m.support.supported),"transitions":actor.transitions,"attacks":actor.attacks,"control_status":actor.status,"dig_terrain_class":actor.dig_terrain,"dig_rejections":actor.dig_rejections,"dig_recovery_cooldown":actor.dig_recovery_cooldown,"dig_walk_ticks":actor.dig_walk_ticks,"dig_auto_gated":actor.dig_auto_gated,"native_fallback_materials":preview.native_fallback_materials,"material_limits":preview.material_limits,"light_rig":native_material::current_rig().map(|r| serde_json::json!({"file":native_material::lights_path(),"scene_ambient":r.scene_ambient.to_array(),"light_dir":r.light_dir.map(|v| v.to_array()),"light_color":r.light_color.map(|v| v.to_array())})),"combat_hits":combat.hits,"combat_damage":combat.damage,"target_health":combat.target.health,"target_center":combat.target.center.to_array(),"attack_center":combat.last_center.map(|v|v.to_array()),"combat_error":combat.error,"unsupported_combat_events":combat.unsupported,"jump":actor.jump_dump()});
    let mut state = state;
    state["heading_units"] = actor.heading_units.into();
    state["combat_by_impact"] = serde_json::json!(combat.by_impact);
    state["combat_routed"] = combat.routed.into();
    state["melee_homing_ticks"] = actor.melee_homing_ticks.into();
    state["hit_sounds"] = actor.hit_sounds.into();
    state["transform_landing_sounds"] = actor.transform_landing_sounds.into();
    state["dig_sounds"] = actor.dig_sounds.into();
    state["loop_sound_ticks"] = serde_json::json!({"skid": actor.skid_sound_ticks, "crawl": actor.crawl_sound_ticks, "burrow": actor.burrow_sound_ticks, "whoosh": actor.whoosh_ticks});
    state["lock_gate"] = serde_json::json!(actor.lock_gate);
    state["combat_pole_hits"] = combat.pole_hits.into();
    state["combat_part_flail_events"] = serde_json::json!(combat.part_flail_events);
    state["sound"] = sound.dump();
    state["npc"] = npc.dump();
    state["ai_actors"] = ai.dump();
    state["hud"] = hud.dump();
    state["prompts"] = prompt_host.dump();
    state["world_bars"] = world_bars.dump();
    state["session"] = session::dump(&session_res);
    state["camera"] = camera_rig.dump();
    state["pad"] = pad.dump();
    state["lock"] = lock.dump();
    state["pickup"] = serde_json::json!({"holding": actor.holding, "kind": actor.carry_kind.map(|k| format!("{k:?}")), "abilities": actor.pickup_abilities.iter().map(|k| format!("{k:?}")).collect::<Vec<_>>(), "candidate": actor.pickup_candidate.map(|c| c.0), "flags": actor.pickup.as_ref().map(|p| p.flags), "stats": actor.pickup_stats.dump(), "props": props.dump()});
    state["damage"] = serde_json::json!({"health": actor.victim.as_ref().map(|v| v.health), "dead": actor.victim.as_ref().map(|v| v.dead), "mercy": actor.victim.as_ref().map(|v| v.mercy), "invulnerable": actor.victim.as_ref().map(|v| v.invulnerable), "size_class": actor.victim.as_ref().map(|v| v.size_class), "death_finished": actor.death_finished, "stats": actor.damage_stats.dump()});
    state["climb"] = serde_json::json!({"can_climb": actor.can_climb, "climb_over": actor.climb_over, "speeds": [actor.climb_speeds.up, actor.climb_speeds.down, actor.climb_speeds.lateral], "on_wall": actor.wall.on_wall, "hang": actor.wall.hang, "cooldown": actor.wall.cooldown, "sub": actor.climb.as_ref().map(|c| c.sub), "stats": actor.climb_stats.dump()});
    state["last_flail"] = serde_json::json!(combat.last_flail.iter().map(|(c, r)| (c.to_array(), *r)).collect::<Vec<_>>());
    state["special"] = serde_json::json!({"kinds": actor.special_kinds, "running": actor.special.as_ref().map(|s| s.name()), "entries": actor.special_entries, "booms": actor.booms, "flame_sound_ticks": actor.flame_sound_ticks, "charge_effects": actor.charge_effects, "electro_victim_state": actor.electro_victim_state, "electro_recoils": actor.electro_recoils, "electro_lunges": actor.electro_lunges, "electro_look": actor.electro_look.map(|v| v.to_array()), "electro_max_residual": actor.electro_max_residual, "mig_fall_ticks": actor.mig_fall_ticks, "mig_fall_speed": actor.mig_fall_speed});
    state["shooting"] = shooting.dump();
    state["attachments"] = attachments.dump();
    state["overwritten_passes"] = preview.overwritten_passes.into();
    state["clip_substitutions"] = serde_json::json!(preview.clip_substitutions);
    state["clipless_requests"] = serde_json::json!(preview.clipless_requests);
    state["extension"] = serde_json::json!(selected(&lib).extension);
    state["dress"] = serde_json::json!({"wheels": dress.wheels, "status": dress.status, "lights": dress.lights, "light_status": dress.light_status, "car_forward_speed": actor.car.as_ref().map(|c| c.car.forward_speed), "brake_flag": actor.car.as_ref().map(|c| c.input.flags & 4 != 0)});
    state["target_heading_units"] = actor.target_heading_units.into();
    state["loco_hold"] = actor.loco_hold.into();
    state["slowmo"] = serde_json::json!({"state": game_clock.slowmo.state, "scale": game_clock.slowmo.scale, "armed": game_clock.slowmo.armed});
    state["flight"] = actor.flight.as_ref().map_or(serde_json::Value::Null, |(spec, air)| serde_json::json!({
        "jet": spec.jet, "position": air.position, "velocity": air.velocity, "heading": air.heading, "forward": air.forward,
        "speed": air.speed, "strafe_filter": air.strafe_filter, "yaw_rate": air.yaw_rate, "top_speed": air.top_speed,
        "target_y": air.target_y, "ground_y": air.ground_y, "boosting": air.boosting,
    }));
    state["car"] = actor.car.as_ref().map_or(serde_json::Value::Null, |sim| {
        let c = &sim.car;
        serde_json::json!({
            "speed": c.speed, "vf": c.forward_speed, "throttle": c.throttle, "steer_lag": c.steer_lag,
            "steer_filter": c.steer_filter, "steer_angle": c.steer_angle, "steer_low": c.steer_low,
            "steer_high": c.steer_high, "steer_rate": c.steer_rate, "airborne": c.airborne,
            "in_flags": sim.input.flags, "in_steer": sim.input.steer, "velocity": c.velocity,
            "forward": [c.root[8], c.root[9], c.root[10]], "position": [c.root[12], c.root[13], c.root[14]],
            "nitro_used": sim.nitro.used, "nitro_cd": sim.nitro.cooldown, "skid_peak": c.skid_peak,
            "body_contact_substeps": sim.stats.body_contact_substeps, "body_rows": sim.stats.body_rows,
            "body_contact_points": sim.stats.body_contact_points, "cache_queries": sim.stats.triangle_cache_queries,
            "upright_resets": sim.stats.upright_resets, "narrow_open": sim.stats.narrow_open_paths,
        })
    });
    state["loco_last"] = serde_json::json!(actor.loco_last.to_array());
    state["facing_evidence"] =
        "Measured ordinary seek; target atan lookup and camera mapping remain approximate".into();
    state["inspector_all_layers"] = preview.inspect_all_layers.into();
    state["locomotion_blend"] = preview.blend_dump();
    state["blend_limit"] = serde_json::json!(preview.blend_limit);
    state["blend_skips"] = preview.blend_skips.into();
    state["event_old_only"] = preview.event_old_only.into();
    state["sound_old_events"] = preview.sound_old_events.into();
    state["nextanim"] = serde_json::json!({"blends": preview.nextanim_blends, "cuts": preview.nextanim_cuts});
    state["decals"] = actor.decal_dump.clone();
    state["building_damage"] = combat::building_dump(&actor);
    state["blend_activations"] = preview.blend_activations.into();
    state["blend_reversals"] = preview.blend_reversals.into();
    state["root_callback_applied"] = preview.root_callback_applied.into();
    state["root_displacement"] = serde_json::json!(actor.root_displacement.to_array());
    state["root_motion_scope"] =
        "Ordinary grounded locomotion; special states and collision pending".into();
    // A session replay writes its own compact trace (session-replay.jsonl); the full row only once a second.
    let full_row = h.scenario.as_deref() != Some("session") || h.frame % 60 == 0;
    if let Some(trace) = h.trace.as_mut().filter(|_| full_row) {
        writeln!(trace, "{state}").expect("write trace");
    }
    // F12, or the env probe TF_SHOT_FRAMES="600,640" (frame numbers): screenshot + state dump.
    let probe_shot = std::env::var("TF_SHOT_FRAMES")
        .ok()
        .is_some_and(|v| v.split(',').any(|f| f.trim().parse::<u32>().ok() == Some(h.frame)));
    if keys.just_pressed(KeyCode::F12) || probe_shot {
        let stem = format!(
            "{}-{:04}",
            h.scenario.as_deref().unwrap_or("manual"),
            h.frame
        );
        let path = h.output.join(&stem);
        let mut shot_state = state.clone();
        shot_state["textures"] = preview.textures.into();
        shot_state["unresolved_material_textures"] = preview.missing_textures.into();
        shot_state["unresolved_texture_details"] = serde_json::json!(preview.unresolved_textures);
        shot_state["native_fallback_materials"] = preview.native_fallback_materials.into();
        shot_state["full_affine_bind_bake"] = preview.baked_bind.into();
        shot_state["bones"] = preview.bone_dump(&transforms);
        if h.scenario.as_deref() == Some("tour") {
            let mut result = state.clone();
            result["unresolved_material_textures"] = preview.missing_textures.into();
            result["png"] = format!("{stem}.png").into();
            result["expected_selection"] =
                ((h.initial_selection + h.tour_results.len()) % lib.candidates.len()).into();
            h.tour_results.push(result);
        }
        std::fs::write(
            path.with_extension("json"),
            serde_json::to_vec_pretty(&shot_state).expect("state serialization"),
        )
        .expect("write state");
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(path.with_extension("png")));
        h.shot_frame = Some(h.frame);
    }
    if h.scenario.as_deref() == Some("tour") && h.frame == lib.candidates.len() as u32 * 40 + 20 {
        let selections = h
            .tour_results
            .iter()
            .filter_map(|r| r["selection"].as_u64())
            .collect::<std::collections::BTreeSet<_>>();
        let valid = h.tour_results.len() == lib.candidates.len()
            && selections.len() == lib.candidates.len()
            && h.tour_results.iter().all(|r| {
                r["model_submitted"] == true
                    && r["selection"] == r["expected_selection"]
                    && r["png"]
                        .as_str()
                        .is_some_and(|p| h.output.join(p).metadata().is_ok_and(|m| m.len() > 1000))
            });
        std::fs::write(h.output.join("tour.json"), serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"expected":lib.candidates.len(),"results":h.tour_results,"scope":"Import and screenshot coverage; original material, pose and gameplay parity require separate checks"})).unwrap()).expect("write tour report");
        println!(
            "CATALOG TOUR: {}/{} definitions captured; passed={valid}",
            h.tour_results.len(),
            lib.candidates.len()
        );
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("aircrash") && h.frame == 960 {
        let (start, blew, low) = h.aircrash;
        let seconds = start.zip(blew).map(|(a, b)| (b - a) as f32 / 60.0);
        let expected: Vec<(&str, bool)> = vec![
            ("the crash started once at health <= 10", actor.air_crashes == 1 && start.is_some_and(|f| f >= 300)),
            ("the hull fell (its centre more than 10 m below the 20 m cruise; a 20 m capsule touches tip-first)", low < 10.0),
            ("it blew up within the 9 s window", seconds.is_some_and(|s| s > 0.2 && s <= 9.05)),
            ("one crash explosion", actor.air_crash_explosions == 1),
            ("the vehicle death followed", actor.phase == "death" || actor.damage_stats.vehicle_deaths >= 1),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("aircrash-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "start": start, "exploded": blew, "seconds": seconds, "lowest": low,
            "phase": actor.phase, "scope": "VEH-18 air crash 0x42d620: falling hull, explode on touch or after 9 s",
        })).unwrap()).expect("Write aircrash result");
        println!("AIRCRASH passed={valid} missing={missing:?} start={start:?} exploded={blew:?} seconds={seconds:?} lowest={low:.2} phase={}", actor.phase);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("airwall") && (h.aircrash.0.is_some_and(|f| h.frame == f + 120) || h.frame == 1800) {
        // Jet: the nose-first press transforms it. Helicopter (TF_CHARACTER=Blackout): no press; it keeps pushing into
        // the face, so the 2 s strike timer A+0x22a stays running (the rotor-ring sparks run while it does).
        let reached = ("the aircraft reached the tower face (air sphere contacts after the run-up)", h.aircrash.0.is_some() && h.aircrash.2 < 45.0);
        let expected: Vec<(&str, bool)> = if h.flight_jet {
            vec![
                reached,
                ("nose-first contact pressed transform (0x42b7b0)", actor.air_nose_presses >= 1),
                ("left the air form after the press", actor.flight.is_none()),
            ]
        } else {
            vec![
                reached,
                ("no nose press for a helicopter", actor.air_nose_presses == 0),
                ("strike timer running against the face", actor.air_strike > 0.0 && actor.flight.is_some()),
                // COMB-29: the blade tip's building request every frame the timer runs (0x42b79d).
                ("blade-tip building requests", actor.building_log.0.get("blade_tip").is_some_and(|n| *n >= 1)),
            ]
        };
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("airwall-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "first_contact_frame": h.aircrash.0, "closest_horizontal": h.aircrash.2,
            "contact_steps": actor.air_contact_steps, "nose_presses": actor.air_nose_presses, "hull_sounds": actor.air_hull_sounds, "jet": h.flight_jet, "strike": actor.air_strike,
            "phase": actor.phase, "scope": "VEH-18 air collision against the LAB tower (course::tower): contact loop 0x42b7b0, jet nose press",
            "building_damage": combat::building_dump(&actor),
        })).unwrap()).expect("Write airwall result");
        println!("AIRWALL passed={valid} missing={missing:?} contact_frame={:?} contact_steps={} nose_presses={}", h.aircrash.0, actor.air_contact_steps, actor.air_nose_presses);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("flight") && h.frame == 960 {
        let landed = actor.phase == "robot"
            && actor.mover.is_some_and(|m| m.support.supported && m.foot().y.abs() < 1e-3);
        let valid = h.flight_frames > 200
            // Native order enforces 41.57 m/s before drag and zero-throttle decel, so a
            // coasting jet settles at 40.22 m/s of stored velocity.
            // (jets only: helicopters hover).
            && (!h.flight_jet || h.flight_min_forward >= 40.0)
            && h.flight_min_altitude >= 19.5
            && h.flight_max_altitude > h.flight_min_altitude + 1.0
            && landed
            && preview.animation_error.is_none();
        std::fs::write(h.output.join("flight-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "frames": h.flight_frames, "min_forward_speed": h.flight_min_forward,
            "min_altitude": h.flight_min_altitude, "max_altitude": h.flight_max_altitude, "landed": landed,
            "state": state, "scope": "Native flight model from the static spec (not oracle-checked); lab pitch input"
        })).unwrap()).expect("Write flight result");
        println!("FLIGHT passed={valid} min_forward={} alt={}..{} landed={landed}", h.flight_min_forward, h.flight_min_altitude, h.flight_max_altitude);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("drive") && h.frame == 1000 {
        let landed = actor.phase == "robot" && actor.car.is_none()
            && actor.mover.is_some_and(|m| m.support.supported);
        let valid = h.drive_frames > 400
            && shooting.stats.vehicle_shots > 0
            && h.drive_max_speed > 15.0
            && h.drive_max_distance > 30.0
            && landed
            && actor.position.is_finite()
            && preview.animation_error.is_none();
        std::fs::write(h.output.join("drive-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "frames": h.drive_frames, "max_speed": h.drive_max_speed,
            "max_distance": h.drive_max_distance, "landed": landed, "state": state,
            "scope": "Native car port (tf_core::car, bit-exact vehicle suite incl. the parking constraint) on the LAB course host"
        })).unwrap()).expect("Write drive result");
        println!("DRIVE passed={valid} max_speed={} distance={} frames={} landed={landed} vehicle_shots={}", h.drive_max_speed, h.drive_max_distance, h.drive_frames, shooting.stats.vehicle_shots);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("skid") && h.frame == 900 {
        let valid = h.skid_frames > 10 && h.skid_entry_speed >= 15.0 && actor.phase == "robot"
            && h.skid_exit_heading.is_some() && h.skid_steps == 0 && h.skid_turn < 0x100
            && preview.animation_error.is_none();
        std::fs::write(h.output.join("skid-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "skid_frames": h.skid_frames, "skid_entry_speed": h.skid_entry_speed, "steps_after_skid": h.skid_steps, "turn_after_skid": h.skid_turn, "skid_timer_grounded": actor.skid_grounded, "state": state,
            "scope": "TransformSkid from the static decode (transform-state.md); LAB course"
        })).unwrap()).expect("Write skid result");
        println!("SKID passed={valid} skid_frames={} entry_speed={} steps={} turn={}", h.skid_frames, h.skid_entry_speed, h.skid_steps, h.skid_turn);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("melee") && (h.melee_done == Some(h.frame) || h.frame == 6000) {
        let hits = actor.combo_hits;
        let slams = actor.jump.map_or(0, |j| j.slams);
        let seen = |p: &str| h.melee_phases.contains(p);
        // Ability-aware expectations: each character is held to the moves its definition enables
        // and its clips support (no invented moves).
        let ab = actor.ability_bits;
        let has = |g: &str| preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case(g));
        let jd = actor.jump_definition;
        let mut expected: Vec<(&str, bool)> = Vec::new();
        let punch = ab & 0x100 != 0 && has("punchcombo1");
        if ab & (0x100 | 0x80) != 0 {
            expected.push(("attack", seen("attack")));
        }
        if punch && (has("punchcombo2a") || has("punchcombo2b")) {
            expected.push(("combo hit 2", hits[1] + hits[2] >= 1));
            if (3..7).any(|i| has(tf_core::melee::COMBO[i])) {
                expected.push(("combo hit 3", hits[3..].iter().sum::<u32>() >= 1));
            }
        }
        if ab & 0x20 != 0 && has("block") {
            expected.push(("block", seen("block")));
            if has("blockcounter") && punch {
                expected.push(("counter", seen("counter")));
            }
        }
        if ab & 0x2000 != 0 && has("strafe_dodge_n") {
            expected.push(("dodge", seen("dodge")));
        }
        if has("recoil1") {
            expected.push(("recoil", seen("recoil")));
        }
        if jd.jump_slam && jd.can_jump && has("jump_slam") && has("jump_launch") {
            expected.push(("slam", slams >= 1));
        }
        if ab & 0x800 != 0 && ab & 0x400 != 0 && has("strafe_dodge_s") && has("strafe_idle") {
            expected.push(("strafe dodge", actor.strafe_dodges >= 1));
        }
        if has("flybackinair") && actor.recoil_types_flyback() {
            expected.push(("flyback", actor.flybacks >= 1));
        }
        if jd.strafe_jump && ab & 0x400 != 0 && has("strafejump_enter") && has("strafejump_fall") && has("strafejump_land") {
            expected.push(("strafe jump", seen("strafe_jump")));
        }
        let special_shots = |k: &str| shooting.stats.special_shots.get(k).copied().unwrap_or(0);
        for kind in actor.special_kinds.clone() {
            expected.push((kind, actor.special_seen.contains(&kind)));
            match kind {
                "sonic" => expected.push(("sonic boom", actor.booms >= 1)),
                "flame" => expected.push(("flame shots", special_shots(kind) >= 1)),
                "megatron_flame" => expected.push(("megatron flame shots", special_shots(kind) >= 1)),
                "mad_man" => expected.push(("mad man shots", special_shots(kind) >= 1)),
                "electrocute" => expected.push(("electrocute recoil", actor.electro_recoils >= 1)),
                _ => {}
            }
        }
        expected.push(("death (terminal)", actor.death_finished && actor.phase == "death"));
        // Sounds: every name the run requested resolves, except the three the shipped game also
        // leaves silent (PLAYSFX names absent from Audio_ng.cfg, audio.md 2.6).
        let silent = ["collision_metal", "melee_jazz_doublesword", "mov_swipe_sma"];
        expected.push(("sound names resolve", sound.stats.unknown.iter().all(|n| silent.iter().any(|s| s.eq_ignore_ascii_case(n))) && sound.stats.load_errors.is_empty()));
        // AUD-5: the played voices reach the output stream as real PCM (muted sinks are pulled at volume 0; the peak is
        // before the sink volume). Only when an output device exists (no device: nothing is pulled, counted as skipped).
        let (pulled, peak) = audio::output_tap();
        if sound.stats.played > 0 && std::env::var("TF_AUDIO_TAP").map_or(true, |v| v != "0") {
            expected.push(("audio output pulled", pulled > 10_000 && peak > 0.01 && peak <= 4.0));
        }
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty()
            && !expected.is_empty()
            && matches!(actor.phase.as_str(), "death")
            && preview.animation_error.is_none();
        std::fs::write(h.output.join("melee-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "expected": expected.iter().map(|(n, _)| *n).collect::<Vec<_>>(), "combo_hits": hits, "phases": h.melee_phases, "slams": slams, "shoot": format!("{:?}", combat.shoot), "strafe_dodges": actor.strafe_dodges, "flybacks": actor.flybacks, "flyback_groups": h.flyback_groups, "state": state,
            "scope": "Native melee states (actor-states.md 6) on the LAB host: combo heap, block/counter, dodge, light recoil"
        })).unwrap()).expect("Write melee result");
        println!("MELEE passed={valid} missing={missing:?} combo_hits={hits:?} slams={slams} strafe_dodges={} phases={:?}", actor.strafe_dodges, h.melee_phases);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("shoot") && h.frame == 820 {
        let s = &shooting.stats;
        let valid = s.shots >= 10
            && s.strafe_entries >= 2
            && actor.strafe.is_none()
            && shooting.error.is_none()
            && preview.animation_error.is_none()
            // The gun arm sits on its joint after the aim twist, in a run that did twist.
            && attachments.arm_gap < 0.01
            && (!attachments.has_gun_arm() || actor.ability_bits & tf_core::strafe::LOCK_WAIST != 0 || attachments.arm_twist > 0x800);
        std::fs::write(h.output.join("shoot-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "shooting": shooting.dump(), "state": state, "auto_requests": preview.auto_requests, "auto_request_frames": preview.auto_request_frames,
            "scope": "Native strafe state (static decode) + native weapon/projectile port on the LAB host"
        })).unwrap()).expect("Write shoot result");
        println!("SHOOT passed={valid} arm_gap={:.4} arm_twist={:#x} shots={} entries={} explosions={} damage={} refused={:?} auto_requests={}", attachments.arm_gap, attachments.arm_twist, s.shots, s.strafe_entries, s.explosions, s.damage, s.refused, preview.auto_requests);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("course") && h.frame == course_run::END {
        let failures = course_run::check(&h.course_results);
        let valid = failures.is_empty()
            && h.course_results.len() == course::LANES.len()
            && actor.solver_stats.cast_iteration_caps == 0;
        std::fs::write(h.output.join("course-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "failures": failures, "lanes": h.course_results, "state": state,
            "scope": "Ported native solver on the synthetic lab course; expectations from the native suite"
        })).unwrap()).expect("Write course result");
        println!("COURSE passed={valid} failures={failures:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    // TF_AIHOVER_AVOID=1: run aihover to 25 s, past hoverattack.scp's AttackPeriodA (15 s), so HoverMain goes to
    // FindNewHoverPositionB (HoverAvoid range 60) and then HoverMainRockets.
    let hover_avoid = h.scenario.as_deref() == Some("aihover") && std::env::var("TF_AIHOVER_AVOID").is_ok_and(|v| v == "1");
    if matches!(h.scenario.as_deref(), Some("aicar") | Some("aiair") | Some("aihover")) && h.frame == if hover_avoid { 1500 } else { 900 } {
        let air = h.scenario.as_deref() == Some("aiair");
        let hover = h.scenario.as_deref() == Some("aihover");
        let avoid_candidates = ai.actors.first().and_then(|a| a.brain.as_ref()).map_or(0, |(_, m)| m.hover_avoid_candidates);
        let final_distance = ai.actors.first().map_or(f32::MAX, |a| (a.control.position - actor.position).with_y(0.0).length());
        let shots = ai.actors.first().and_then(|a| a.brain.as_ref()).map_or(0, |(_, m)| m.hover_shots);
        let a = ai.actors.first();
        let frames = a.map_or(0, |a| a.control.car_ai_frames);
        let top = a.map_or(0.0, |a| a.control.car_ai_max_speed);
        let expected: Vec<(&str, bool)> = vec![
            ("the AI transforms to its vehicle", h.aicar_min_distance < f32::MAX),
            ("CarDrive runs the driver (park / drive frames)", frames > 60),
            // The hover follower moves P kinematically (its velocity field decays): check the displacement.
            ("the AI vehicle moves (top speed > 10 m/s; hover: 20+ units toward the stand-off)", if hover { final_distance < 60.0 } else { top > 10.0 }),
            if hover_avoid {
                ("HoverAvoid tried and accepted a candidate (LAB open corridor: the first)", avoid_candidates >= 1)
            } else if hover {
                ("it holds the 40 stand-off (25 < distance < 60 at the end)", final_distance > 25.0 && final_distance < 60.0)
            } else {
                ("it closes on the player", h.aicar_start.is_some_and(|s| h.aicar_min_distance < s - 20.0))
            },
        ];
        let expected: Vec<(&str, bool)> = if hover { expected.into_iter().chain([("it fires while facing the player", shots > 0)]).collect() } else { expected };
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join(if hover { "aihover-result.json" } else if air { "aiair-result.json" } else { "aicar-result.json" }), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "driver_frames": frames, "top_speed": top, "start_distance": h.aicar_start, "min_distance": h.aicar_min_distance, "final_distance": final_distance, "hover_shots": shots, "hover_avoid_candidates": a.and_then(|a| a.brain.as_ref()).map_or(0, |(_, m)| m.hover_avoid_candidates),
            "car_ai": a.map(|a| format!("{:?}", a.control.car_ai)), "phase": a.map(|a| a.control.phase.clone()),
            "avoid_counts": a.map(|a| a.control.car_avoid_counts), "avoid_offset": a.map(|a| a.control.car_avoid.offset),
            "scope": "AI vehicle driving (ai-vehicles.md): vehicle.scp CarDrive -> driver template -> avoidance 0x429bc0 -> car AI path 0x656af0; LAB: proxy radii (stop-for-lights needs level traffic lights: none in the lab, as natively without them)",
        })).unwrap()).expect("Write aicar result");
        println!("{} passed={valid} missing={missing:?}", if hover { "AIHOVER" } else if air { "AIAIR" } else { "AICAR" });
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("lock") && h.frame == 250 {
        h.camera_marks.push(("soft", lock.t.lock.map_or(0.0, |l| l.entity as f32), if lock.t.reticle.red { 1.0 } else { 0.0 }, if lock.t.latch { 1.0 } else { 0.0 }));
    }
    if h.scenario.as_deref() == Some("lock") && h.frame == 410 {
        h.camera_marks.push(("hard", lock.t.lock.map_or(0.0, |l| l.entity as f32), lock.t.reticle.scale, lock.ramp.t));
    }
    if h.scenario.as_deref() == Some("lock") && h.frame == 700 {
        let toward = lock.weapon.and_then(|_| actor.vehicle_lock).zip(shooting.stats.last_vehicle_direction)
            .map_or(0.0, |((target, body), d)| (target - body).normalize_or_zero().dot(d));
        h.camera_marks.push(("car", lock.weapon.map_or(0.0, |l| l.entity as f32), shooting.stats.vehicle_locked_shots as f32, toward));
    }
    if h.scenario.as_deref() == Some("lock") && h.frame == 760 {
        let mark = |n: &str| h.camera_marks.iter().find(|m| m.0 == n).copied();
        let expected: Vec<(&str, bool)> = vec![
            ("soft lock on a body without input (red reticle, no latch)", mark("soft").is_some_and(|m| m.1 >= 1.0 && m.2 == 1.0 && m.3 == 0.0)),
            ("LB: hard lock, reticle scale toward 0.82, camera ramp running", mark("hard").is_some_and(|m| m.1 >= 1.0 && m.2 > 0.78 && m.3 > 0.5)),
            ("lock-on sound 0xd6", lock.sounds >= 1),
            ("player aims at the locked body", actor.aim_point.is_some()),
            ("car: weapon lock slot holds a body, vehicle shots aim at it", mark("car").is_some_and(|m| m.1 >= 1.0 && m.2 >= 1.0 && m.3 > 0.999)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("lock-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "lock": lock.dump(),
            "marks": h.camera_marks.iter().map(|m| serde_json::json!({"at": m.0, "a": m.1, "b": m.2, "c": m.3})).collect::<Vec<_>>(),
            "scope": "player lock on an AI drone (targeting.md); synthetic pad LB; then the car weapon lock (profile 3) with RT",
        })).unwrap()).expect("Write lock result");
        println!("LOCK passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if matches!(h.scenario.as_deref(), Some("pad") | Some("keys")) && h.frame == 1400 {
        let keys_mode = h.scenario.as_deref() == Some("keys");
        let mark = |n: &str| h.camera_marks.iter().find(|m| m.0 == n).map(|m| m.1);
        let wrap = |a: f32, b: f32| ((a - b + 32768.0).rem_euclid(65536.0)) - 32768.0;
        let expected: Vec<(&str, bool)> = vec![
            if keys_mode {
                ("W runs (keys reach full deflection in 0.1 s; no walk on keys)", mark("walk").is_some_and(|v| v > 12.0))
            } else {
                ("half stick walks (about WalkSpeed / 10)", mark("walk").is_some_and(|v| v > 3.0 && v < 9.0))
            },
            ("full stick runs (about RunSpeed / 10)", mark("run").is_some_and(|v| v > 12.0)),
            ("A jumps", h.pad_seen.contains("jump")),
            ("X attacks", h.pad_seen.contains("attack")),
            // CAM-3 live 2026-12-02 (batch10/stick_yaw.csv): mouse right -> RX + -> the native rig yaw +0x5c rises and the
            // view turns right; the lab rig runs z-mirrored, so a right turn lowers its yaw.
            ("right stick turns the camera right", matches!((mark("yaw_before"), mark("yaw_after")), (Some(a), Some(b)) if wrap(b, a) < -3000.0)),
            ("Y transforms, A accelerates", h.pad_seen.contains("vehicle") && h.pad_car_speed > 10.0),
            ("left stick steers the car", h.pad_car_steer > 1.0),
            ("Y transforms back", h.pad_seen.contains("robot_again")),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("pad-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "seen": h.pad_seen, "car_speed": h.pad_car_speed, "car_steer": h.pad_car_steer,
            "marks": h.camera_marks.iter().map(|m| serde_json::json!({"at": m.0, "value": m.1})).collect::<Vec<_>>(), "pad": pad.dump(),
            "scope": "synthetic gamepad through pad.rs (controls.md): native stick chain values injected after the chain",
        })).unwrap()).expect("Write pad result");
        println!("{} passed={valid} missing={missing:?}", if keys_mode { "KEYS" } else { "PAD" });
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("camera") && h.frame == 701 {
        let mark = |n: &str| h.camera_marks.iter().find(|m| m.0 == n).copied();
        let wrap = |a: f32, b: f32| ((a - b + 32768.0).rem_euclid(65536.0)) - 32768.0;
        let behind = |m: (&str, f32, f32, f32)| wrap(m.1, f32::from(actor.heading_units)).abs();
        let expected: Vec<(&str, bool)> = vec![
            ("rig active (BumbleBee robot profile)", camera_rig.robot.as_ref().is_some_and(|r| r.profile.name.contains("0x721b10")) && !camera_rig.disabled),
            ("rest: behind, r 0.25, distance 13.25", mark("rest").is_some_and(|m| (m.3 - 0.25).abs() < 0.02 && (m.2 - 13.25).abs() < 0.3)),
            ("sideways run swings the camera (auto-follow)", matches!((mark("after_forward"), mark("after_sideways")), (Some(a), Some(b)) if wrap(b.1, a.1).abs() > 2000.0)),
            ("look left turns the yaw up (+)", matches!((mark("before_look"), mark("after_look")), (Some(a), Some(b)) if wrap(b.1, a.1) > 5000.0)),
            ("R recenters behind the heading", mark("after_recenter").is_some_and(|m| behind(m) < 1000.0)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("camera-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "camera": camera_rig.dump(), "heading_units": actor.heading_units,
            "marks": h.camera_marks.iter().map(|m| serde_json::json!({"at": m.0, "yaw": m.1, "distance": m.2, "r": m.3})).collect::<Vec<_>>(),
            "scope": "native camera rig on foot (camera.md 3); arrow keys as the right stick, mouse rule",
        })).unwrap()).expect("Write camera result");
        println!("CAMERA passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("carcar") && h.frame == 900 {
        let s = props.world.as_ref().map(|(w, _)| w.vehicle_stats()).unwrap_or_default();
        let ai_car = ai.actors.first().and_then(|a| a.control.car.as_ref().map(|c| c.car.speed));
        let expected: Vec<(&str, bool)> = vec![
            ("the player is a car", actor.car.is_some()),
            ("the AI drives its car", ai_car.is_some()),
            ("the two car bodies made a pair", s.vehicle_pairs >= 1),
            ("one island step held both cars' hooks", s.multi_vehicle_steps >= 1),
            ("a car co-stepped the other and the other adopted it", props.co_steps >= 1 && props.co_step_adoptions >= 1),
            ("no shared island ran a car without its hooks", s.other_vehicles == 0),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.position.is_finite() && preview.animation_error.is_none();
        std::fs::write(h.output.join("carcar-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "player_car_speed": actor.car.as_ref().map(|c| c.car.speed), "ai_car_speed": ai_car,
            "world": {"solo_steps": s.solo_steps, "shared_steps": s.shared_steps, "multi_vehicle_steps": s.multi_vehicle_steps,
                "vehicle_pairs": s.vehicle_pairs, "other_vehicles": s.other_vehicles, "toi_skipped": s.toi_skipped},
            "co_steps": props.co_steps, "co_step_adoptions": props.co_step_adoptions, "co_step_missing": props.co_step_missing,
            "scope": "VEH-1 car vs car in the lab: the AI Barricade drives into the parked player car; cars sharing an island step together (tf-tool vehicle-car-suite holds the native check)",
        })).unwrap()).expect("Write carcar result");
        println!("CARCAR passed={valid} missing={missing:?} pairs={} two-car steps={} co_steps={} adoptions={}", s.vehicle_pairs, s.multi_vehicle_steps, props.co_steps, props.co_step_adoptions);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("carprop") && h.frame == 600 {
        let world_stats = props.world.as_ref().map(|(w, _)| w.vehicle_stats());
        let shared = actor.car.as_ref().map_or(0, |s| s.stats.shared_island_substeps);
        let moved = h.carprop.map_or(0.0, |c| c.1);
        let (before, after, at) = h.carprop_speeds;
        // The box (no LAB stand-in) is pushed: shared island steps ran and it moved more than a metre.
        let valid = h.carprop.is_some() && shared > 0 && moved > 1.0 && world_stats.is_some_and(|s| s.shared_steps > 0)
            && actor.position.is_finite() && preview.animation_error.is_none();
        std::fs::write(h.output.join("carprop-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "prop_moved": moved, "car_shared_substeps": shared,
            "speed_before_contact": before, "speed_at_first_shared_step": after, "first_shared_frame": at,
            "max_contact_speed_sum": h.carprop_contact_sum, "hit_window_frames": actor.car.as_ref().map_or(0, |s| s.stats.hit_window_frames),
            "world": world_stats.map(|s| serde_json::json!({"solo_steps": s.solo_steps, "shared_steps": s.shared_steps,
                "toi_skipped": s.toi_skipped, "other_vehicles": s.other_vehicles, "vehicle_pairs": s.vehicle_pairs, "multi_vehicle_steps": s.multi_vehicle_steps})),
            "car_co_steps": {"steps": props.co_steps, "adoptions": props.co_step_adoptions, "missing": props.co_step_missing},
            "state": state,
            "scope": "Car body in the props' rigid-body world (tf_core::physics::vehicle; bit-identical with the native car + prop oracle); LAB course",
        })).unwrap()).expect("Write carprop result");
        println!("CARPROP passed={valid} prop_moved={moved:.2} shared_substeps={shared} speed {before:.2} -> {after:.2} at frame {at}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("propblast") && h.frame == 200 {
        if let Some((home, _)) = h.propblast {
            let v = props.props.iter().min_by(|a, b| a.position.distance(home).total_cmp(&b.position.distance(home))).map_or(Vec3::ZERO, |p| p.position);
            h.propblast = Some((home, v));
        }
    }
    if h.scenario.as_deref() == Some("combo") && h.frame == 780 {
        println!("COMBO passed=true frames={}", h.frame);
        exit.write(AppExit::Success);
    }
    if h.scenario.as_deref() == Some("jumpslam") && h.frame == 420 {
        let slam_hits = combat.by_impact.get("IMPACT_MELEESLAM_MIN").copied().unwrap_or(0);
        let expected: Vec<(&str, bool)> = vec![
            ("one slam fired", combat.slams_fired == 1),
            ("none expired unfired", combat.slams_expired == 0),
            ("one MELEESLAM_MIN hit on the dummy", slam_hits == 1),
            // The lab dummy takes the raw impact DAMAGE; a creature victim goes through tf_core::damage, whose
            // shared filter tail 0x44f164 zeroes MELEESLAM damage (scenario jumpslamnpc).
            ("dummy damage 75 (raw MELEESLAM_MIN DAMAGE)", (combat.damage - 75.0).abs() < 1e-3 && combat.hits == 1),
            ("no combat error", combat.error.is_none()),
            // COMB-29: the slam's building request, row 6 (radius 3, damage 1.0 -> 0.55, level 2).
            ("one building request of row 6", actor.building_log.0.get("melee_row6") == Some(&1)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("jumpslam-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "building_damage": combat::building_dump(&actor),
            "passed": valid, "missing": missing, "slams_fired": combat.slams_fired, "slams_expired": combat.slams_expired,
            "hits": combat.hits, "damage": combat.damage, "by_impact": combat.by_impact, "centre": combat.last_center.map(|v| v.to_array()),
            "target_health": combat.target.health, "error": combat.error,
            "scope": "BumbleBee jump slam (general-events.md 2 / 5) against the lab neutral dummy",
        })).unwrap()).expect("Write jumpslam result");
        println!("JUMPSLAM passed={valid} missing={missing:?} fired={} expired={} hits={} damage={} centre={:?}", combat.slams_fired, combat.slams_expired, combat.hits, combat.damage, combat.last_center);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("jumpslamnpc") && h.frame == 420 {
        // The same jump slam with the lab NPC (Jazz at npc::SPAWN, ~9 m from the slam centre) as a creature
        // victim: the area pass reaches it once and IMPACT_MELEESLAM_MIN's CREATURERECOILTYPE FLYBACK picks the
        // flyback group, but the shared tail of the category filters 0x44f164 sets the damage of impacts 30..32
        // (MELEESLAM) to 0 for every category (0x44f1f2; level kept): no health is lost.
        let s = &npc.stats;
        let slam_hits = s.by_impact.get("IMPACT_MELEESLAM_MIN").copied().unwrap_or(0);
        let expected: Vec<(&str, bool)> = vec![
            ("npc spawned", npc.name.is_some() && npc.error.is_none()),
            ("one slam fired", combat.slams_fired == 1 && combat.slams_expired == 0),
            ("one MELEESLAM_MIN hit on the creature", slam_hits == 1),
            ("flyback reaction", s.reactions.keys().any(|k| k.starts_with("flyback"))),
            ("no damage (MELEESLAM zeroed by 0x44f164)", s.damage == 0.0 && s.hits == 1 && s.refused == 0 && s.ignored == 0),
            ("no combat error", combat.error.is_none()),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("jumpslamnpc-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "slams_fired": combat.slams_fired, "npc": npc.dump(),
            "scope": "BumbleBee jump slam (general-events.md 6 item 6) against the lab NPC as a creature victim",
        })).unwrap()).expect("Write jumpslamnpc result");
        println!("JUMPSLAMNPC passed={valid} missing={missing:?} fired={} slam_hits={slam_hits} damage={} reactions={:?}", combat.slams_fired, s.damage, s.reactions);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("kickcombo") && h.frame == 540 {
        let ok = actor.auto_kicks >= 1;
        println!("KICKCOMBO passed={ok} frames={} auto_kicks={}", h.frame, actor.auto_kicks);
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("aiyard") && h.frame == 1260 {
        // The mode-1 moves on the level's networks go through the native follower (tf_core::nav::follow_set), the
        // player's block is relocated every tick, and no read past a table the port cannot model happened.
        let followed: Vec<u32> = ai.actors.iter().map(|a| a.brain.as_ref().map_or(0, |(_, m)| m.lab_paths.iter().filter(|(k, _)| k.starts_with("nav: native follower")).map(|(_, v)| *v).sum())).collect();
        let unmodelled: u32 = ai.actors.iter().map(|a| a.brain.as_ref().map_or(0, |(_, m)| m.lab_paths.iter().filter(|(k, _)| k.starts_with("nav: unmodelled") || k.contains("located per request") || k.contains("without the player's block")).map(|(_, v)| *v).sum::<u32>())).sum();
        let player_net = ai.player_nav.and_then(|p| p.net);
        let ok = ai.actors.len() == 2 && ai.network.is_some() && ai.native_set.is_some() && player_net.is_some() && followed.iter().all(|&n| n > 0) && unmodelled == 0 && ai.actors.iter().all(|a| a.preview.error.is_none() && a.brain.is_some());
        println!(
            "AIYARD passed={ok} frames={} network={} networks={} player_net={player_net:?} followed={followed:?} unmodelled={unmodelled} error={:?}",
            h.frame,
            ai.network.is_some(),
            ai.native_set.as_ref().map_or(0, |s| s.nets.len()),
            ai.error
        );
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("aiwave") && h.frame == 1260 {
        let ok = ai.actors.len() == 2 && ai.actors.iter().all(|a| a.preview.error.is_none() && a.brain.is_some());
        println!("AIWAVE passed={ok} frames={} player_health={:?}", h.frame, actor.victim.as_ref().map(|v| v.health));
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("bombrun") && h.frame == 3600 {
        // Live (bombrun1.jsonl): 3 runs with 1 s holds, 600 mph far / 150 mph near, bombs inside 150 m on the
        // first runs, the last run hands over to Combat near the player.
        let a = ai.actors.first();
        let s = a.map(|a| a.control.bomb_stats.clone()).unwrap_or_default();
        let expected: Vec<(&str, bool)> = vec![
            ("Megatron flies the module (air form)", s.frames > 600),
            ("3 runs placed on the splines", s.runs == 3),
            ("1 s holds between runs (about 2 x 60 frames)", (110..=130).contains(&s.holds)),
            ("600 mph far, 150 mph near", s.max_mph > 590.0 && s.min_mph_near > 0.0 && s.min_mph_near < 160.0),
            ("bombs inside 150 m", !s.presses.is_empty() && s.presses.iter().all(|d| *d < 150.0)),
            ("the last run hands over to Combat", s.scripts.iter().any(|x| x == "Combat") && s.done),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && ai.error.is_none();
        std::fs::write(h.output.join("bombrun-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "error": ai.error,
            "stats": {"frames": s.frames, "runs": s.runs, "holds": s.holds, "presses": s.presses, "scripts": s.scripts, "max_mph": s.max_mph, "min_mph_near": s.min_mph_near, "min_distance": s.min_distance, "landed": s.landed, "done": s.done},
            "scope": "CreatureBombingRun on the lab floor: tf_core::bombing_run + the scripted follower; LAB: the brain keeps DummyAircraft after the handover",
        })).unwrap()).expect("Write bombrun result");
        println!("BOMBRUN passed={valid} missing={missing:?} runs={} presses={:?} landed={:?}", s.runs, s.presses.iter().map(|d| d.round()).collect::<Vec<_>>(), s.landed.map(|p| p.map(f32::round)));
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("megcharge") && h.frame == 2400 {
        // The comparison is offline (research/scripts/charge_port.py on trace.jsonl vs boss_meg3.jsonl).
        let a = ai.actors.first();
        let ok = a.is_some_and(|a| a.preview.error.is_none() && a.brain.is_some() && a.control.category == 8);
        println!("MEGCHARGE passed={ok} frames={} special={:?}", h.frame, a.and_then(|a| a.control.special.as_ref().map(|s| s.name())));
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("aifight") && h.frame == 1260 {
        // The comparison is offline (research/scripts/fight_port.py on trace.jsonl vs ai1.csv).
        let ok = ai.actors.first().is_some_and(|a| a.preview.error.is_none() && a.brain.is_some());
        println!("AIFIGHT passed={ok} frames={} player_health={:?}", h.frame, actor.victim.as_ref().map(|v| v.health));
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if matches!(h.scenario.as_deref(), Some("fight") | Some("defend")) && h.frame == 900 {
        // The comparison is offline (research/scripts/fight_compare.py on trace.jsonl vs the live CSV).
        // fight: the drone died after three 100-damage punches, the lethal one during recoil2, which
        // finished before death1 (lock), and the kill armed the slow motion once (0x438660).
        // defend: five drone punches of 100 each (health 1500 -> 1000), each a recoil1.
        let defend = h.scenario.as_deref() == Some("defend");
        let drone = ai.actors.first();
        let ok = drone.is_some_and(|a| a.preview.error.is_none())
            && if defend {
                actor.victim.as_ref().is_some_and(|v| v.health == 1000.0) && actor.recoil_entries.get("recoil1").copied().unwrap_or(0) == 5
            } else {
                drone.is_some_and(|a| a.control.phase == "death" && a.preview.clip_name.eq_ignore_ascii_case("death1") && a.control.victim.as_ref().is_some_and(|v| v.health == 1.0))
                    && game_clock.slowmo.armed == 1
            };
        println!("{} passed={ok} frames={} slowmo_armed={}", h.scenario.as_deref().unwrap_or("").to_uppercase(), h.frame, game_clock.slowmo.armed);
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("firelive") && h.frame == 120 + 900 {
        // The comparison is offline (research/scripts/fire_compare.py on trace.jsonl vs fire1.csv).
        let shots = shooting.stats.shots;
        // Muzzle effects (weapons.md 2.7, live muzzle1.jsonl): glued to action slot 11 every frame after the spawn.
        let glued = shooting.vfx_stats["muzzle"]["glued_frames"].as_u64().unwrap_or(0);
        let on_slot = shooting.vfx_stats["muzzle"]["on_slot"].as_u64().unwrap_or(0);
        let ok = shots > 0 && glued > 0 && on_slot == glued;
        println!("FIRELIVE passed={ok} frames={} shots={shots} muzzle_glued={glued} on_slot={on_slot}", h.frame);
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("aitols") && h.frame == 1800 {
        let a = ai.actors.first();
        let entered: Vec<String> = a.and_then(|a| a.brain.as_ref()).map_or(Vec::new(), |(r, _)| r.entered.clone());
        let lab: Vec<String> = a.and_then(|a| a.brain.as_ref()).map_or(Vec::new(), |(_, m)| m.lab_paths.keys().filter(|k| k.contains("Tols")).cloned().collect());
        let expected: Vec<(&str, bool)> = vec![
            ("RuleVehicle takes it to its car beyond 100 m (after the 4 s age gate)", h.aitols_vehicle.is_some_and(|f| f > 240)),
            ("vehicle.scp drives (its Attack state runs CarDrive)", entered.iter().any(|e| e == "Attack")),
            ("RuleCombat brings it back to robot form near the player (< 30 m band edge plus transform time)", h.aitols_robot.is_some_and(|(_, d)| d < 60.0)),
            ("combat.scp runs after that (AmIAwakeYet)", entered.iter().any(|e| e == "AmIAwakeYet")),
            ("no Tols condition counted as LAB", lab.is_empty()),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("aitols-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "vehicle_frame": h.aitols_vehicle, "robot_again": h.aitols_robot, "entered": entered,
            "scope": "Default.scp Rules over the Tols conditions (tf_core::tols, ai-vehicles.md \"Tols decoded\"); LAB: module defaults, no module record",
        })).unwrap()).expect("Write aitols result");
        println!("AITOLS passed={valid} missing={missing:?} vehicle={:?} robot={:?}", h.aitols_vehicle, h.aitols_robot);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("shockblock") && h.frame == 120 + 240 {
        // One impulse (the knock-back, 2 m/s), no damage, and the skid sparks on the ticks the body moves faster than
        // 1 m/s within the 1.0 s timer (at most 60 ticks).
        let d = actor.damage_stats.dump();
        let impulses = d["impulses"].as_u64().unwrap_or(0);
        let damage = d["damage"].as_f64().unwrap_or(-1.0);
        let ticks = actor.push_skid_ticks;
        let expected: Vec<(&str, bool)> = vec![
            ("one knock-back impulse", impulses == 1),
            ("no damage", damage == 0.0),
            ("skid sparks", ticks > 0 && ticks <= 60),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("shockblock-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "push_skid_ticks": ticks, "damage": d,
            "scope": "blocked SHOCKWAVE knock-back: 0x404c80 flag 1 / timer 1.0, skid sparks 0x44ae70 (A+0x434)",
        })).unwrap()).expect("Write shockblock result");
        println!("SHOCKBLOCK passed={valid} missing={missing:?} impulses={impulses} damage={damage} skid_ticks={ticks} reactions={}", d["reactions"]);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("blockfire") && h.frame == 120 + 1140 {
        println!("BLOCKFIRE passed=true frames={}", h.frame);
        exit.write(AppExit::Success);
    }
    if h.scenario.as_deref() == Some("dodgeaxes") && h.frame == 120 + 1200 {
        println!("DODGEAXES passed={} frames={} dodges={} strafe_dodges={}", actor.dodge_entries >= 3, h.frame, actor.dodge_entries, actor.strafe_dodges);
        exit.write(if actor.dodge_entries >= 3 { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("dodgelive") && h.frame == 120 + 1750 {
        // The comparison is offline (research/scripts/dodge_compare.py on trace.jsonl vs the live CSVs).
        println!("DODGELIVE passed={} frames={} dodges={} strafe_dodges={}", actor.dodge_entries > 0, h.frame, actor.dodge_entries, actor.strafe_dodges);
        exit.write(if actor.dodge_entries > 0 { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("levelwall") && h.frame == 340 {
        // Stop point vs live (lab frame: z mirrored; foot = centre - 2.30375).
        let live = Vec3::new(183.931_23, 3.548_871_8 - 2.30375, -148.087_04);
        let end = h.level_track.last().copied().unwrap_or(Vec3::ZERO);
        let err = (end - live).length();
        let stopped = h.level_track.len() > 20 && (h.level_track[h.level_track.len() - 20] - end).length() < 1e-3;
        let ok = err < 0.02 && stopped;
        println!("LEVELWALL passed={ok} end={:?} live={:?} error={err:.4} stopped={stopped} level={:?}", end.to_array(), live.to_array(), level::active().map(|l| l.meshes.join(",")));
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    let shot_immune = std::env::var("TF_VEHICLE_SHOTIMMUNE").is_ok_and(|v| v == "1");
    if h.scenario.as_deref() == Some("cardrive") && h.frame == 1020 {
        // The comparison is offline (research/scripts/car_compare.py on trace.jsonl vs the live CSV).
        // Look-back: the rig ran under RearView for (about) the 60 held frames, and only then.
        let look_back = (55..=61).contains(&camera_rig.look_back_frames);
        let s = &actor.shield_stats;
        let shield = if shot_immune {
            s.vehicle_frames > 500 && s.vehicle_drawn > 500 && (actor.shield.opacity - 0.2).abs() < 0.01
        } else {
            s.vehicle_frames == 0 && s.vehicle_drawn == 0
        };
        let ok = actor.car.is_some() && look_back && shield;
        let car_t = actor.car.as_ref().map(|c| [c.car.root[12], c.car.root[13], c.car.root[14]]);
        println!("CARDRIVE passed={ok} look_back_frames={} frames={} vehicle_shield_ticks={} vehicle_shield_drawn={} shield_opacity={:.3} shield_frame={:?} car_root={car_t:?}", camera_rig.look_back_frames, h.frame, s.vehicle_frames, s.vehicle_drawn, actor.shield.opacity, actor.shield_frame.map(|f| (f.rows, f.t)));
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("airheli") && (h.carturn_start.is_some_and(|s0| h.frame == s0 + 860) || h.frame == 2400) {
        // The comparison is offline (research/scripts/air_compare.py on trace.jsonl).
        let ok = actor.flight.is_some() && h.carturn_start.is_some();
        println!("AIRHELI passed={ok} start={:?} frames={}", h.carturn_start, h.frame);
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("carhb") {
        let total = match std::env::var("TF_CARHB").as_deref() {
            Ok("replay") => h.carhb_coast.unwrap_or(600) + 30, Ok("hbt") | Ok("turn") => 210, Ok("launch") => 240, Ok("accel") => 120, Ok("nitro") => 613, _ => 240 };
        if h.carbrake_start.is_some_and(|b| h.frame == b + total) || h.frame == 2400 {
            // The comparison is offline (research/scripts/hb_summary.py / hb_around.py on trace.jsonl).
            let ok = actor.car.is_some() && h.carbrake_start.is_some();
            println!("CARHB passed={ok} start={:?} frames={}", h.carbrake_start, h.frame);
            exit.write(if ok { AppExit::Success } else { AppExit::error() });
        }
    }
    if h.scenario.as_deref() == Some("carsteer") && (h.carbrake_start.is_some_and(|b| h.frame == b + 190) || h.frame == 2400) {
        // The comparison is offline (research/scripts/steer_compare.py on trace.jsonl).
        let ok = actor.car.is_some() && h.carbrake_start.is_some();
        println!("CARSTEER passed={ok} steer_frame={:?} frames={}", h.carbrake_start, h.frame);
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("carbrake") && (h.carbrake_start.is_some_and(|b| h.frame == b + 300) || h.frame == 2400) {
        // The comparison is offline (research/scripts/brake_compare.py on trace.jsonl).
        let ok = actor.car.is_some() && h.carbrake_start.is_some();
        println!("CARBRAKE passed={ok} brake_frame={:?} frames={}", h.carbrake_start, h.frame);
        exit.write(if ok { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("carturn") && h.carturn_start.is_some_and(|s0| h.frame == s0 + 420) {
        println!("CARTURN passed={} frames={}", actor.car.is_some(), h.frame);
        exit.write(if actor.car.is_some() { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("loco") && h.frame == 840 {
        // The comparison is offline (research/scripts/loco_compare.py on trace.jsonl).
        println!("LOCO passed=true frames={}", h.frame);
        exit.write(AppExit::Success);
    }
    if h.scenario.as_deref() == Some("carblock") && h.frame == 480 {
        let (at, top) = h.carblock.unwrap_or((Vec3::ZERO, 0.0));
        let speed = actor.car.as_ref().map_or(f32::MAX, |s| s.car.speed);
        let moved = (npc.position - at).with_y(0.0).length();
        let car_at = actor.car.as_ref().map(|s| driving::mirror(Vec3::from_array(s.car.body.position)));
        let gap = car_at.map_or(0.0, |c| (c - npc.position).with_y(0.0).length());
        let expected: Vec<(&str, bool)> = vec![
            ("in car form", actor.car.is_some()),
            ("the NPC capsule is a world body", props.capsules.contains_key(&2)),
            ("the car touched the capsule", props.capsule_car_contacts >= 1),
            ("the car got going (5..9 m/s)", top > 5.0 && top < 9.0),
            ("no run-over below a closing speed of 10", props.runovers == 0),
            ("held against the robot (< 3 m/s with W held)", speed < 3.0),
            ("the robot was not moved (< 0.2 m)", moved < 0.2),
            ("the car did not pass through (centre gap > 1.5)", gap > 1.5),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("carblock-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "top_speed": top, "end_speed": speed, "npc_moved": moved, "gap": gap,
            "contact_steps": props.capsule_car_contacts, "max_car_speed_in_contact": props.capsule_car_speed,
            "scope": "COLL-12: the car body against a standing robot's frozen capsule (lab NPC BumbleBee)",
        })).unwrap()).expect("Write carblock result");
        println!("CARBLOCK passed={valid} missing={missing:?} top={top:.2} end={speed:.2} moved={moved:.3} gap={gap:.2} contacts={}", props.capsule_car_contacts);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("carrunover") && h.frame == 480 {
        let (at, top) = h.carblock.unwrap_or((Vec3::ZERO, 0.0));
        let moved = (npc.position - at).with_y(0.0).length();
        let last = props.last_runover.clone();
        let expected: Vec<(&str, bool)> = vec![
            ("in car form", actor.car.is_some()),
            ("the car touched the capsule", props.capsule_car_contacts >= 1),
            ("the car got going (> 12 m/s)", top > 12.0),
            ("a run-over landed on the NPC", last.as_ref().is_some_and(|l| l.0 == 0 && l.1 == 2)),
            ("only the largest hit in its window", props.runovers <= 3),
            ("the robot was knocked away (> 1 m)", moved > 1.0),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("carrunover-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "top_speed": top, "npc_moved": moved, "runovers": props.runovers, "last": last,
            "scope": "COLL-12 run-over 0x50a620 / 0x4f39f0: the player's car at full speed into the lab NPC",
        })).unwrap()).expect("Write carrunover result");
        println!("CARRUNOVER passed={valid} missing={missing:?} top={top:.2} moved={moved:.2} runovers={} last={last:?} npc_state={:?} npc_hits={} npc_damage={} refused={} ignored={} invuln={:?}", props.runovers, npc.state, npc.stats.projectile_hits, npc.stats.projectile_damage, npc.stats.refused, npc.stats.ignored, npc.victim.as_ref().map(|v| v.invulnerable));
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("proppress") && h.frame == 240 {
        let (body, feet) = h.proppush.unwrap_or((Vec3::ZERO, Vec3::ZERO));
        let foot = actor.mover.map_or(Vec3::ZERO, |m| m.foot());
        let expected: Vec<(&str, bool)> = vec![
            ("a resting prop to stand on", h.proppush.is_some()),
            ("step-down presses applied (0x4168b0)", props.presses >= 1),
            ("the robot stands on the prop (feet above its centre)", foot.y > body.y),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("proppress-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "body_start": body.to_array(), "placed_feet": feet.to_array(), "foot": foot.to_array(),
            "contacts": props.push_contacts, "pushes": props.pushes, "presses": props.presses,
            "scope": "Step-down press 0x4168b0 on a lab prop (COLL-1)",
        })).unwrap()).expect("Write proppress result");
        println!("PROPPRESS passed={valid} missing={missing:?} presses={} foot_y={:.3}", props.presses, foot.y);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("proppush") && h.frame == 420 {
        let (home, _) = h.proppush.unwrap_or((Vec3::ZERO, Vec3::ZERO));
        let now = props.props.iter().find(|p| p.ty.kind == tf_core::pickup::Kind::Block).map_or(home, |p| p.position);
        let lane = (props::lane_point(1.0, 0.0) - props::lane_point(0.0, 0.0)).normalize_or_zero();
        let moved = (now - home).dot(lane);
        let expected: Vec<(&str, bool)> = vec![
            ("block found", h.proppush.is_some()),
            ("the solver reported prop contacts", props.push_contacts >= 1),
            ("the push callback applied forces", props.pushes >= 1),
            ("block pushed along the walk (> 0.25)", moved > 0.25),
            ("block not grabbed", !actor.holding),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("proppush-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "home": home.to_array(), "position": now.to_array(), "moved_along_lane": moved,
            "contacts": props.push_contacts, "pushes": props.pushes, "presses": props.presses, "no_point": props.push_no_point, "max_dv": props.max_push_dv,
            "scope": "Character push callback 0x416940 on the lab Block prop (COLL-1)",
        })).unwrap()).expect("Write proppush result");
        println!("PROPPUSH passed={valid} missing={missing:?} moved={moved:.3} contacts={} pushes={} presses={} no_point={} max_dv={:.3}", props.push_contacts, props.pushes, props.presses, props.push_no_point, props.max_push_dv);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("propmelee") && h.frame == 600 {
        let (stop, at_stop) = h.propmelee.unwrap_or((0, Vec3::ZERO));
        let now = props.props.iter().find(|p| p.ty.kind == tf_core::pickup::Kind::Block).map_or(at_stop, |p| p.position);
        let lane = (props::lane_point(1.0, 0.0) - props::lane_point(0.0, 0.0)).normalize_or_zero();
        let moved = now - at_stop;
        let expected: Vec<(&str, bool)> = vec![
            ("walk stopped near the block", h.propmelee.is_some_and(|(s, _)| s < 400)),
            ("punch spheres reached the block", props.melee_hits >= 1),
            ("the contact pass pushed it", props.melee_pushes >= 1),
            ("block moved after the punches (> 0.05)", moved.length() > 0.05),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("propmelee-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "stop_frame": stop, "at_stop": at_stop.to_array(), "position": now.to_array(),
            "moved": moved.to_array(), "moved_along_lane": moved.dot(lane),
            "melee": {"hits": props.melee_hits, "pushes": props.melee_pushes, "unpins": props.melee_unpins, "asleep": props.melee_asleep, "max_dv": props.melee_max_dv},
            "scope": "Melee contact pass 0x507750 on the lab Block prop",
            "building_damage": combat::building_dump(&actor),
        })).unwrap()).expect("Write propmelee result");
        println!("PROPMELEE passed={valid} missing={missing:?} moved={:.3} hits={} pushes={} unpins={} asleep={} max_dv={:?}", moved.length(), props.melee_hits, props.melee_pushes, props.melee_unpins, props.melee_asleep, props.melee_max_dv);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("propblast") && h.frame == 240 {
        let (home, v) = h.propblast.unwrap_or((Vec3::ZERO, Vec3::ZERO));
        let expected: Vec<(&str, bool)> = vec![
            ("a resting prop found", h.propblast.is_some()),
            ("the area pass pushed props", props.blasted >= 1),
            ("pushed away from the blast (moved -x)", v.x < home.x - 0.05),
            // IMP_ironhide2 carries PART "IronHideExp" (a NULL-instance trail carrier, misc\general.par): the
            // effect spawns and its parts emit their trails (REND-7 .par).
            ("the PART key spawned a .par effect", shooting.vfx_stats["par"]["fired"].as_u64().unwrap_or(0) >= 1),
            ("its parts emitted trails", shooting.vfx_stats["par"]["trail_frames"].as_u64().unwrap_or(0) >= 1),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("propblast-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "home": home.to_array(), "position_after": v.to_array(), "blasted": props.blasted,
            "par": shooting.vfx_stats["par"].clone(),
            "scope": "Explosion area pass 0x507460 on lab props",
        })).unwrap()).expect("Write propblast result");
        println!("PROPBLAST passed={valid} missing={missing:?} v={v:?} blasted={}", props.blasted);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("knock") && h.frame == 601 {
        let block = props.props.iter().find(|p| p.ty.kind == tf_core::pickup::Kind::Block);
        let expected: Vec<(&str, bool)> = vec![
            ("block grabbed", actor.pickup_stats.grabs >= 1),
            ("melee on the carrier knocks", actor.pickup_stats.knocks == 1),
            ("knocking hit refused (no damage)", actor.damage_stats.applied == 0 && actor.damage_stats.refused >= 1),
            ("recoil1 entered", actor.recoil_entries.get("recoil1").copied().unwrap_or(0) == 1),
            ("prop released by the recoil init, health zeroed", props.knock_releases == 1 && props.knock_health_zero == 1),
            ("prop dropped, not thrown, at rest", block.is_some_and(|p| !p.held && !p.thrown && p.resting && p.health_zeroed)),
            ("holding cleared back in state 0", !actor.holding && actor.phase == "robot"),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("knock-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "pickup": actor.pickup_stats.dump(), "props": props.dump(),
            "damage": {"hits": actor.damage_stats.hits, "applied": actor.damage_stats.applied, "refused": actor.damage_stats.refused, "last": actor.damage_stats.last},
            "recoil_entries": actor.recoil_entries, "phase": actor.phase, "holding": actor.holding,
            "scope": "carry knock (recoil-and-knockout.md B): LAB melee hit from 4 ahead on the carrier",
        })).unwrap()).expect("Write knock result");
        println!("KNOCK passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("pickup-ai") && h.frame == 1801 {
        // The drone that went for a prop (most pickup starts), else the first.
        let a = ai.actors.iter().max_by_key(|a| a.control.pickup_stats.starts);
        let entered: Vec<String> = a.and_then(|a| a.brain.as_ref().map(|(r, _)| r.entered.clone())).unwrap_or_default();
        let has = |s: &str| entered.iter().any(|e| e.eq_ignore_ascii_case(s));
        let expected: Vec<(&str, bool)> = vec![
            ("ai actor spawned and enabled", a.is_some_and(|a| a.control.enabled)),
            ("SpecialPickupAttack or PickupAttack", has("SpecialPickupAttack") || has("PickupAttack")),
            ("ai grabs a prop", a.is_some_and(|a| a.control.pickup_stats.grabs >= 1)),
            ("ai throws it", a.is_some_and(|a| a.control.pickup_stats.throws >= 1)),
            ("thrown prop hits a body (IMPACT_THROWNCOLLISION_*)", props.thrown_hits >= 1),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("pickup-ai-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "ai": ai.dump(), "entered": entered, "props": props.dump(),
            "ai_pickup": a.map(|a| serde_json::json!({"grabs": a.control.pickup_stats.grabs, "throws": a.control.pickup_stats.throws, "throws_aimed": a.control.pickup_stats.throws_aimed, "last_throw_off_deg": a.control.pickup_stats.last_throw_off_deg, "starts": a.control.pickup_stats.starts, "holding": a.control.holding, "phase": a.control.phase})),
            "scope": "combat.scp throw drone on the lab props (ai-pickup.md); LAB stand-ins in brain_lab_paths",
        })).unwrap()).expect("Write pickup-ai result");
        println!("PICKUPAI passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("pickup-ai-creature") && (h.npc_done == Some(h.frame) || h.frame == 4000) {
        let a = ai.actors.first();
        let c = a.map(|a| a.control.creature.stats.clone()).unwrap_or_default();
        // 0x4659a0: 500, DroneCement (categories 24 / 25) 100.
        let landing = if a.is_some_and(|a| matches!(a.control.category, 24 | 25)) { 100.0 } else { 500.0 };
        let has_struggle = a.is_some_and(|a| a.preview.entries.iter().any(|e| e.group.eq_ignore_ascii_case("pickedup_struggle")));
        let expected: Vec<(&str, bool)> = vec![
            ("ai drone spawned and enabled", a.is_some_and(|a| a.control.enabled)),
            ("knocked down: lies after a flyback", h.npc_lying_seen),
            ("player grabs the lying drone (state 2)", c.grabs >= 1 && actor.pickup_stats.grabs >= 1 && c.subs.contains(&0)),
            ("held: struggle sub 1 facing the grabber", c.subs.contains(&1) && c.held_ticks >= 1 && c.held_heading_error_deg <= 0.5),
            ("struggle clip while held (when the model has it)", !has_struggle || c.groups.contains("pickedup_struggle")),
            ("creature throw (40 - 10 f, y + 0.2)", c.throws >= 1 && actor.pickup_stats.creature_throws >= 1 && c.last_throw_speed >= 30.0),
            // The pair is armed at the release (0.01 s) and ends at the first 0x407e30 tick that finds the bodies apart.
            ("flight sub 3; no-collide pair with the thrower armed and ended", c.subs.contains(&3) && c.ignore_ends >= 1),
            ("thrown robot whooshes", c.whoosh_ticks >= 1),
            // REND-8: |v|^2 >= 25 within 20 of the player -> the four keyed speed streaks 0x45da30.
            ("thrown robot draws the speed streaks", actor.robot_streak_ticks >= 1),
            ("lands with the landing damage", c.landings >= 1 && c.landing_damage >= landing),
            ("landing damage applied (IMPACT_CREATURETHROWN, kind 1)", c.landing_applied > 0.0),
            ("recovers to state 0 or dies", c.landing_deaths >= 1 || (c.exits.contains_key("landed") && a.is_some_and(|a| a.control.phase != "picked_up"))),
            ("player let go", !actor.holding && actor.carried.is_none()),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("pickup-ai-creature-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "frame": h.frame, "combos": h.npc_combos, "creature": c.dump(),
            "player_pickup": actor.pickup_stats.dump(), "ai": ai.dump(),
            "scope": "Player creature pickup of a combat.scp AI drone (actor-states.md 11-12): LAB health 5000, LAB facing before combos",
        })).unwrap()).expect("Write pickup-ai-creature result");
        println!("PICKUPAICREATURE passed={valid} missing={missing:?} streak_ticks={} creature={}", actor.robot_streak_ticks, c.dump());
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("brawl") && h.brawl_end == h.frame {
        let a = ai.actors.first();
        let entered: Vec<String> = a.and_then(|a| a.brain.as_ref().map(|(r, _)| r.entered.clone())).unwrap_or_default();
        let has = |s: &str| entered.iter().any(|e| e.eq_ignore_ascii_case(s));
        let expected: Vec<(&str, bool)> = vec![
            ("ai actor spawned and enabled", a.is_some_and(|a| a.control.enabled)),
            ("player hits the ai actor", a.is_some_and(|a| a.hits_taken >= 1)),
            ("damage forces TakenHitMelee", has("TakenHitMelee")),
            ("ai actor hits the player", a.is_some_and(|a| a.hits_dealt + a.shots_landed >= 1)),
            ("BlockRequest roll reaches BlockAttackBegin", has("BlockAttackBegin")),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("brawl-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "ai": ai.dump(), "entered": entered,
            "player_damage": actor.damage_stats.damage, "player_hits": actor.damage_stats.hits,
            "scope": "combat.scp drone vs a punching player; LAB stand-ins listed in brain_lab_paths",
        })).unwrap()).expect("Write brawl result");
        println!("BRAWL passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("ai") && h.frame == 1201 {
        let a = ai.actors.first();
        let entered: Vec<String> = a.and_then(|a| a.brain.as_ref().map(|(r, _)| r.entered.clone())).unwrap_or_default();
        let has = |s: &str| entered.iter().any(|e| e.eq_ignore_ascii_case(s));
        let expected: Vec<(&str, bool)> = vec![
            ("ai actor spawned and enabled", a.is_some_and(|a| a.control.enabled && a.preview.error.is_none())),
            ("scripts loaded", ai.scripts.is_some() && ai.error.is_none()),
            ("combat.scp reaches Alert", has("Alert")),
            ("an attack state (MeleeApproach / AttackRanged / MeleeAttack / CarryOutSpecialMove)", has("MeleeApproach") || has("AttackRanged") || has("MeleeAttack") || has("CarryOutSpecialMove")),
            ("ai actor hits the player (melee or shots)", a.is_some_and(|a| a.hits_dealt + a.shots_landed >= 1)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("ai-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "ai": ai.dump(), "entered": entered,
            "player_damage": actor.damage_stats.damage, "player_hits": actor.damage_stats.hits,
            "scope": "combat.scp on tf_core::scp with brain.rs conditions/actions; LAB stand-ins listed in brain_lab_paths",
        })).unwrap()).expect("Write ai result");
        println!("AI passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("wallhit") && h.frame == 400 {
        let visited = actor.wall_groups.clone();
        let expected: Vec<(&str, bool)> = vec![
            ("flyback started", actor.damage_stats.reactions.contains_key("flybackinair")),
            ("wall hit", actor.wall_hits >= 1),
            ("recoilhitwall played", visited.iter().any(|g| *g == "recoilhitwall")),
            ("back in control", actor.phase == "robot"),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("wallhit-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "wall_hits": actor.wall_hits, "visited": visited, "phase": actor.phase,
            "reactions": format!("{:?}", actor.damage_stats.reactions), "heading_units": actor.heading_units,
            "scope": "Flyback wall hit (recoil tick B 0x468924..0x468b4d): flight-direction ray, recoilhitwall, heading from the normal, impact shake",
        })).unwrap()).expect("Write wallhit result");
        println!("WALLHIT passed={valid} missing={missing:?} visited={visited:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("altanim") && h.frame == 600 {
        let (load, alt, played, restored) = h.altanim.clone();
        let expected: Vec<(&str, bool)> = vec![
            ("recoil1 -> recoil1_standard at load", load.as_deref() == Some("recoil1_standard")),
            ("punchcombo1 POI maps recoil1_alternate", alt.as_deref() == Some("recoil1_alternate")),
            ("the hit plays recoil1_alternate", played.as_deref().is_some_and(|p| p.eq_ignore_ascii_case("recoil1_alternate"))),
            ("recoil end restores recoil1_standard", restored.as_deref() == Some("recoil1_standard")),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("altanim-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "load": load, "alternate": alt, "played": played, "restored": restored,
            "remaps": actor.group_remaps, "scope": "UseAlternateAnim / UseStandardAnim (Blackout punchcombo1)",
        })).unwrap()).expect("Write altanim result");
        println!("ALTANIM passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("cardamage") && h.frame == 720 {
        let (before, after, phase, lethal) = h.cardamage.clone().unwrap_or((0.0, 0.0, String::new(), f32::NAN));
        let v = actor.victim.as_ref();
        let expected: Vec<(&str, bool)> = vec![
            ("hit landed in car form", phase == "vehicle"),
            ("raw 225 taken (no class factor / rounding)", (before - after - 225.0).abs() < 1e-3),
            ("no recoil level", v.is_some_and(|v| v.level == 0)),
            ("lethal hit leaves health <= 0 (floor -0.0001 in the unit test; death finish zeroes the player)", lethal <= 0.0),
            ("vehicle death", actor.damage_stats.vehicle_deaths == 1 && actor.phase == "death"),
            ("6 s death burn ran to its end", actor.car_burn_done && actor.car_burn.is_none()),
            // The burn's one-shot CarTyres goes through the .par effect-row path (0x64ded0): 5 debris parts (VEH-15).
            ("CarTyres .par one-shot spawned", shooting.vfx_stats["par"]["rows"].as_u64().unwrap_or(0) >= 1),
        ];
        let mode2 = std::env::var("TF_CARDAMAGE_MODE2").is_ok_and(|v| v == "1");
        let mut expected = expected;
        if mode2 {
            expected.push(("trigger B switched to mode 2", actor.car_burn_mode2));
            expected.push(("one mode-2 instant explosion, no stage-2 blast", actor.car_instant_explosions == 1 && actor.car_burn_blasts == 0));
        } else {
            expected.push(("mode 1: one stage-2 blast, no instant explosion", actor.car_burn_blasts == 1 && actor.car_instant_explosions == 0));
        }
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("cardamage-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "before": before, "after": after, "after_lethal": lethal, "phase_at_hit": phase,
            "health": v.map(|v| v.health), "phase": actor.phase.clone(), "damage": actor.damage_stats.dump(),
            "scope": "Vehicle-form damage (vehicle-damage.md): player BumbleBee car",
        })).unwrap()).expect("Write cardamage result");
        println!("CARDAMAGE passed={valid} missing={missing:?} before={before} after={after} mode2={} instant={} blasts={} par={}", actor.car_burn_mode2, actor.car_instant_explosions, actor.car_burn_blasts, shooting.vfx_stats["par"]["stats"]);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("energon") && h.frame == 900 {
        let a = ai.actors.first();
        let e = energon_host.dump();
        let events = energon_host.events.clone();
        let first = |name: &str| events.iter().find(|v| v["event"] == name).and_then(|v| v["tick"].as_u64());
        let health = actor.victim.as_ref().map(|v| v.health);
        let unknown_fx: Vec<String> = particles.unknown_types.iter().filter(|n| n.starts_with("PickupHealth")).cloned().collect();
        let expected: Vec<(&str, bool)> = vec![
            ("ai DroneForklift spawned", a.is_some_and(|a| a.control.enabled)),
            ("PickupSpawn rows read (3)", a.is_some_and(|a| a.control.pickup_rows.len() == 3)),
            ("one death explosion", a.is_some_and(|a| a.control.damage_stats.death_explosions == 1)),
            ("one cube spawned", energon_host.manager.spawned == 1),
            ("cube landed or taken in flight", first("land").is_some() || events.iter().any(|v| v["event"] == "collect" && v["in_flight"] == true)),
            ("cube collected", energon_host.manager.collected == 1),
            ("healed +300", health == Some(1300.0)),
            ("heal stamp", actor.heal_stamps == 1),
            ("freed after the fade", energon_host.manager.pickups.is_empty()),
            ("pickup effects known", unknown_fx.is_empty()),
            ("models resolved", energon_host.error.is_none()),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("energon-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "health": health, "energon": e, "unknown_fx": unknown_fx,
            "point_starts": particles.point_starts.iter().filter(|(n, _)| n.starts_with("PickupHealth")).collect::<Vec<_>>(),
            "spawn_tick": first("spawn"), "land_tick": first("land"), "collect_tick": first("collect"),
            "scope": "Energon pickups (energon-pickups.md): death drop, pop, magnet, collect heal",
        })).unwrap()).expect("Write energon result");
        println!("ENERGON passed={valid} missing={missing:?} spawn={:?} land={:?} collect={:?}", first("spawn"), first("land"), first("collect"));
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("rehit") && h.frame == 1500 {
        let a = ai.actors.first();
        // Player recoil clips in order with the damage that started each (from the timeline).
        let mut recoils: Vec<(String, u32)> = Vec::new();
        let mut prev = String::new();
        for e in &h.rehit_log {
            let c = e["player_clip"].as_str().unwrap_or("").to_string();
            if c.starts_with("recoil") && c != prev {
                recoils.push((c.clone(), e["frame"].as_u64().unwrap_or(0) as u32));
            }
            prev = c;
        }
        let health = actor.victim.as_ref().map(|v| v.health);
        let names: Vec<&str> = recoils.iter().map(|r| r.0.as_str()).collect();
        // Hit -> recoil clip in ticks (rows are logged at the tick head): native 2 frames to state 0xf for
        // the player (the attacker ticks after it) + 1 to activate the clip; a drone hit by the player 1 + 1.
        let delay = |hp: &str, clip: &str| -> Option<u64> {
            let tl = &h.rehit_log;
            (1..tl.len()).find(|&i| tl[i][hp].as_i64().zip(tl[i - 1][hp].as_i64()).is_some_and(|(b, a)| b < a && a - b < 1000)).and_then(|i| {
                let f0 = tl[i]["frame"].as_u64()?;
                tl[i..].iter().find(|e| e[clip].as_str().is_some_and(|c| c.starts_with("recoil"))).and_then(|e| e["frame"].as_u64()).map(|f| f - f0)
            })
        };
        let (player_delay, drone_delay) = (delay("health", "player_clip"), delay("drone_health", "drone_clip"));
        let expected: Vec<(&str, bool)> = vec![
            ("ai DroneForklift spawned", a.is_some_and(|a| a.control.enabled)),
            ("two 3-punch combos", ai.actors.len() == 2 && ai.actors.iter().all(|a| a.combos_done == vec![2])),
            ("E pressed after the first recoil", h.rehit_press.is_some()),
            // Live: 1500 -> 1400 (A punch 1), 1300 (B punch 1), 1200 (B punch 3).
            ("damage 100 + 100 + 100", health == Some(1200.0)),
            // Live order: A recoil1 (restarted by the re-hit), B recoil2 (pending level), recoil1, recoil2.
            ("recoils recoil1, recoil2, recoil1, recoil2", names == ["recoil1", "recoil2", "recoil1", "recoil2"]),
            ("re-hit restarted recoil1", actor.recoil_restarts >= 1),
            ("punch 3 refused while attacking", actor.damage_stats.refused >= 1),
            ("drone knocked out of its punch", a.is_some_and(|a| a.control.interrupted_by_reaction >= 1)),
            ("player hit -> recoil clip 3 ticks", player_delay == Some(3)),
            ("drone hit -> recoil clip 2 ticks", drone_delay == Some(2)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("rehit-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "health": health, "player_recoils": recoils, "press_frame": h.rehit_press, "recoil_restarts": actor.recoil_restarts, "hit_to_clip_ticks": {"player": player_delay, "drone": drone_delay}, "drone_interrupts": ai.actors.iter().map(|a| a.control.interrupted_by_reaction).collect::<Vec<_>>(),
            "combos_done": ai.actors.iter().map(|a| a.combos_done.clone()).collect::<Vec<_>>(), "damage": actor.damage_stats.dump(), "timeline": h.rehit_log,
            "live": "fight1.csv: A recoil1 (100), re-hit restart recoil1 (0), punch 3 refused in attack (raw 80); B recoil2 (100), re-hit recoil1 (0), recoil2 (100)",
            "scope": "Drone combo re-hits (fight-live.md)",
        })).unwrap()).expect("Write rehit result");
        println!("REHIT passed={valid} missing={missing:?} recoils={names:?} health={health:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("dronedeath") && h.frame == 600 {
        let a = ai.actors.first();
        let v = a.and_then(|a| a.control.victim.as_ref());
        let expected: Vec<(&str, bool)> = vec![
            ("ai DroneDefault spawned", a.is_some_and(|a| a.control.enabled)),
            ("DeathVFX read", a.is_some_and(|a| a.control.death_vfx.as_ref().is_some_and(|(n, _)| n.eq_ignore_ascii_case("VFX_DEATH_DEFAULTDRONE")))),
            ("death state", a.is_some_and(|a| a.control.phase == "death") && v.is_some_and(|v| v.dead)),
            ("one death explosion", a.is_some_and(|a| a.control.damage_stats.death_explosions == 1)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("dronedeath-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "health": v.map(|v| v.health), "phase": a.map(|a| a.control.phase.clone()),
            "clip": a.map(|a| a.preview.clip_name.clone()), "death_vfx": a.map(|a| format!("{:?}", a.control.death_vfx)),
            "damage": a.map(|a| a.control.damage_stats.dump()),
            "scope": "Death explosion 0x44c8b0 (flyback-chain.md 5): lethal hit on an AI DroneDefault",
        })).unwrap()).expect("Write dronedeath result");
        println!("DRONEDEATH passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("flydeath") && h.frame == 600 {
        let a = ai.actors.first();
        let v = a.and_then(|a| a.control.victim.as_ref());
        let reactions = a.map(|a| a.control.damage_stats.reactions.clone()).unwrap_or_default();
        let expected: Vec<(&str, bool)> = vec![
            ("ai Jazz spawned", a.is_some_and(|a| a.control.enabled)),
            ("flyback reaction", reactions.contains_key("flybackinair")),
            ("health held at 1.0", v.is_some_and(|v| v.health == 1.0)),
            ("flybackdie played", h.flydeath_clip),
            ("death state", a.is_some_and(|a| a.control.phase == "death") && v.is_some_and(|v| v.dead)),
            ("no low-health shortcut", a.is_some_and(|a| a.control.damage_stats.low_health_deaths == 0)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty();
        std::fs::write(h.output.join("flydeath-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "health": v.map(|v| v.health), "dead": v.map(|v| v.dead),
            "phase": a.map(|a| a.control.phase.clone()), "clip": a.map(|a| a.preview.clip_name.clone()),
            "reactions": reactions, "damage": a.map(|a| a.control.damage_stats.dump()),
            "scope": "Flyback death chain (flyback-chain.md): lethal FLYBACK on an AI Jazz",
        })).unwrap()).expect("Write flydeath result");
        println!("FLYDEATH passed={valid} missing={missing:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("boss") && h.frame == 901 {
        let a = ai.actors.first();
        let v = a.and_then(|a| a.control.victim.as_ref());
        let health = v.map_or(0.0, |v| v.health);
        let max = v.map_or(0.0, |v| v.max_health);
        let expected: Vec<(&str, bool)> = vec![
            ("ai Ironhide spawned", a.is_some_and(|a| a.control.enabled && a.control.category == 7)),
            ("player hits land", a.is_some_and(|a| a.hits_taken >= 1)),
            ("static phase: no damage", health == max && max > 0.0),
            ("shield pulses", a.is_some_and(|a| a.control.shield_stats.flashes >= 1)),
            ("boss state initialised in phase 0", v.is_some_and(|v| v.boss.initialised && v.boss.phase == 0)),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.enabled;
        std::fs::write(h.output.join("boss-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "health": health, "max_health": max,
            "hits_taken": a.map(|a| a.hits_taken), "flashes": a.map(|a| a.control.shield_stats.flashes),
            "boss": v.map(|v| format!("{:?}", v.boss)), "reactions": a.map(|a| format!("{:?}", a.control.damage_stats.reactions)),
            "scope": "Boss filters (boss-filters.md): AI Ironhide static phase 0 vs the player's punches",
        })).unwrap()).expect("Write boss result");
        println!("BOSS passed={valid} missing={missing:?} health={health}/{max}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("shield") && h.frame == 901 {
        let s = &actor.shield_stats;
        let spray = tf_core::shield::spray_type(actor.side_decepticon);
        let expected: Vec<(&str, bool)> = vec![
            ("egg models resolve", shield_assets.error.is_none()),
            ("waist joint found", s.no_waist == 0),
            // Between punches 90 frames apart the opacity bottoms out at 0.2 + 0.8 * 2^(-5 * 1.48) = 0.2047.
            ("blocking holds opacity 0.2", (0.195..0.21).contains(&s.hold_min)),
            ("a punch on the blocker flashes", s.flashes >= 1 && s.max_alpha >= 1.0),
            ("shield drawn", s.drawn_frames > 100),
            ("spray type resolves", particles.point_starts.get(spray).is_some_and(|n| *n >= 1) && !particles.unknown_types.contains(spray)),
            ("fades after release", !actor.shield.visible()),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && preview.animation_error.is_none() && actor.enabled;
        std::fs::write(h.output.join("shield-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "stats": format!("{s:?}"), "flash_shot": h.shield_flash_shot,
            "opacity": actor.shield.opacity, "category": actor.category, "block_recoil_notifies": actor.block_recoil_notifies, "block_sub": actor.block.as_ref().map(|b| b.sub), "frame": actor.shield_frame.map(|f| [f.rows[0].to_array(), f.rows[1].to_array(), f.rows[2].to_array(), f.t.to_array()]),
            "assets_error": shield_assets.error, "spray": spray,
            "scope": "Block shield (shield.md): opacity timing, 0x44bb30 flash, waist placement 0x439570, egg models from stuff\\things; LAB punch interval",
        })).unwrap()).expect("Write shield result");
        println!("SHIELD passed={valid} missing={missing:?} stats={s:?}");
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("duel") && h.frame == 901 {
        let a = ai.actors.first();
        let expected: Vec<(&str, bool)> = vec![
            ("ai actor spawned and enabled", a.is_some_and(|a| a.control.enabled && a.preview.error.is_none())),
            ("player hits the ai actor", a.is_some_and(|a| a.hits_taken >= 1)),
            ("ai actor hits the player", a.is_some_and(|a| a.hits_dealt >= 1)),
            ("ai actor took damage", a.is_some_and(|a| a.control.damage_stats.damage > 0.0)),
            ("player took damage", actor.damage_stats.damage > 0.0),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && preview.animation_error.is_none() && actor.enabled;
        std::fs::write(h.output.join("duel-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "ai": ai.dump(), "player_damage": actor.damage_stats.damage,
            "scope": "Player vs an AI actor on the shared controller; LAB input (punch interval), not the native brain",
        })).unwrap()).expect("Write duel result");
        println!("DUEL passed={valid} missing={missing:?} ai={}", ai.dump());
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("npc") && (h.npc_done == Some(h.frame) || h.frame == 4000) {
        let s = &npc.stats;
        let c = &npc.creature.stats;
        let expected: Vec<(&str, bool)> = vec![
            ("npc spawned", npc.name.is_some() && npc.error.is_none()),
            ("hits land", s.hits >= 1 && s.damage > 0.0),
            ("flyback reaction", s.reactions.contains_key("flybackinair")),
            ("lies after the flyback", h.npc_lying_seen),
            // Creature pickup uses the block descriptor: only characters with pickup abilities lift
            // (Scorponok has none, as in the pickup roster).
            ("creature grab (pickup abilities)", actor.pickup_abilities.is_empty() || c.grabs >= 1),
            ("creature throw (pickup abilities)", actor.pickup_abilities.is_empty() || c.throws >= 1),
            ("landing damage 500 (pickup abilities)", actor.pickup_abilities.is_empty() || c.landing_damage >= 500.0),
            ("thrown robot whooshes (pickup abilities)", actor.pickup_abilities.is_empty() || c.whoosh_ticks >= 1),
            ("projectile hits (shooters)", !h.npc_shot || s.projectile_hits >= 1),
            ("no unknown impacts", s.unknown_impacts.is_empty()),
        ];
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && preview.animation_error.is_none() && actor.enabled;
        std::fs::write(h.output.join("npc-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "expected": expected.iter().map(|(n, _)| *n).collect::<Vec<_>>(),
            "combos": h.npc_combos, "state": state,
            "scope": "Player vs the lab NPC (TF_NPC): native damage, recoil/flyback AI paths, creature pickup / picked-up / throw; LAB: no AI brain",
        })).unwrap()).expect("Write npc result");
        println!("NPC passed={valid} missing={missing:?} npc={}", npc.dump());
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("pickup") && (h.pickup_done == Some(h.frame) || h.frame == 3000) {
        let s = &actor.pickup_stats;
        let a = &actor.pickup_abilities;
        let mut expected: Vec<(&str, bool)> = Vec::new();
        use tf_core::pickup::Kind;
        let n = a.len() as u32;
        if n > 0 {
            expected.push(("grab every kind it can lift", s.grabs >= n));
            expected.push(("carry mode", s.carry_ticks > 0));
        }
        if a.contains(&Kind::Block) {
            expected.push(("block throw", s.groups.contains("blockthrow") && props.throws >= 1 && props.max_throw_distance > 3.0));
        }
        if a.contains(&Kind::Small) {
            expected.push(("small drop", s.groups.contains("smalldrop") && props.drops >= 1));
        }
        if a.contains(&Kind::Pole) {
            expected.push(("pole throw", s.groups.contains("polethrow")));
        }
        if n == 0 {
            expected.push(("no pickup without the abilities", s.starts == 0));
        }
        expected.push(("the drawn body never snaps", h.pickup_snap.0 < 0.6));
        expected.push(("no turn or step of its own after a clip", h.pickup_turn < 0x100));
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.phase == "robot" && preview.animation_error.is_none() && actor.enabled && props.error.is_none();
        std::fs::write(h.output.join("pickup-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "expected": expected.iter().map(|(n, _)| *n).collect::<Vec<_>>(),
            "phase": actor.phase, "animation_error": preview.animation_error, "status": actor.status, "state": state,
            "scope": "Pickup state 1 + carry mode on real city PhysObjType props; LAB ballistic props, real E/J/T input",
        })).unwrap()).expect("Write pickup result");
        println!("PICKUP passed={valid} snap={:?} native_slide={:.2} turn_after={} missing={missing:?} stats={} props={}", h.pickup_snap, h.pickup_native_slide, h.pickup_turn, actor.pickup_stats.dump(), props.dump());
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("climb") && (h.climb_done == Some(h.frame) || h.frame == 4000) {
        let s = &actor.climb_stats;
        let mut expected: Vec<(&str, bool)> = Vec::new();
        if actor.can_climb {
            expected.push(("attach", s.attaches >= 2));
            expected.push(("climb up on the pad stick", h.climb_pad_rise.is_some_and(|r| r > 0.5)));
            expected.push(("climb up", s.groups.contains("climb_up") && s.max_foot >= course::CLIMB_HEIGHT * 0.6));
            if actor.climb_over {
                expected.push(("vault onto the top", s.vault_ends >= 1 && h.climb_roof.is_some_and(|y| (y - course::CLIMB_HEIGHT).abs() < 1.0)));
            } else {
                expected.push(("hang at the ledge", s.hang_ends >= 1));
            }
            expected.push(("jump off", s.push_offs >= 1));
            if s.vault_ends > 0 {
                // Mid-vault the clips leap (Jazz flips 2.7 m over the roof); they end on the actor's feet.
                expected.push(("vault ends with the drawn body on the actor", h.climb_drawn.0 < 1.5));
                expected.push(("drawn body does not snap after the vault", h.climb_drawn.1 < 45.0));
            }
            expected.push(("attach out of a jump", h.climb_from_jump));
            expected.push(("jump again after the wall", h.climb_rejump));
        } else {
            // No Climb ability: the wall only blocks.
            expected.push(("no attach without Climb", s.attaches == 0 && s.max_foot < 1.0));
        }
        let missing: Vec<&str> = expected.iter().filter(|(_, ok)| !ok).map(|(n, _)| *n).collect();
        let valid = missing.is_empty() && actor.phase == "robot" && preview.animation_error.is_none() && actor.enabled;
        std::fs::write(h.output.join("climb-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "missing": missing, "expected": expected.iter().map(|(n, _)| *n).collect::<Vec<_>>(),
            "roof_foot": h.climb_roof, "pad_rise": h.climb_pad_rise, "phase": actor.phase, "animation_error": preview.animation_error, "status": actor.status, "state": state,
            "scope": "Climb state 3 + wall driver on the lab climb lane (type-5 primitives); LAB host rays, real W / pad stick / Space input",
        })).unwrap()).expect("Write climb result");
        println!("CLIMB passed={valid} missing={missing:?} drawn={:?} stand={:.2} stats={}", h.climb_drawn, h.climb_stand.y, actor.climb_stats.dump());
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("forms") && h.frame == forms::END {
        let pngs = forms::SHOTS.iter().all(|(f, _)| {
            h.output.join(format!("forms-{f:04}.png")).metadata().is_ok_and(|m| m.len() > 1000)
        });
        let shot_errors = forms_audit.shots.iter().any(|s| !s["model_error"].is_null() || !s["animation_error"].is_null());
        let valid = forms_audit.error.is_none() && pngs && !shot_errors && forms_audit.shots.len() == forms::SHOTS.len();
        std::fs::write(h.output.join("forms-result.json"), serde_json::to_vec_pretty(&serde_json::json!({
            "passed": valid, "error": forms_audit.error, "shots": forms_audit.shots,
            "scope": "Inspection: robot, transition clip endpoints and vehicle at the robot display scale; visual review required, not an automatic shape comparison"
        })).unwrap()).expect("Write forms result");
        println!("FORMS passed={valid} error={:?}", forms_audit.error);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("jump") && h.frame == 520 {
        let j = &actor.jump_stats;
        let d = &actor.jump_definition;
        let foot = actor.mover.map(|m| m.foot().y);
        // Continuous estimate of the apex under both gravity stages (-29.4/s^2); the
        // discrete native recurrence lands within a few percent of it.
        let expected_peak = d.jump_power * d.jump_power / 58.8;
        let mut failure = None;
        let mut check = |ok: bool, what: &str| {
            if !ok && failure.is_none() {
                failure = Some(what.to_string());
            }
        };
        check(actor.enabled, "control disabled");
        check(j.profile_error.is_none(), "TERRINFO profile error");
        check(preview.error.is_none() && preview.animation_error.is_none(), "model/animation error");
        check(preview.pose_world.iter().all(|m| m.is_finite()), "non-finite pose");
        // Solver positions carry f32 rounding (e.g. 2.4e-7) after landing; support is the native test.
        check(actor.phase == "robot" && foot.is_some_and(|y| y.abs() < 1e-5) && actor.mover.is_some_and(|m| m.support.supported), "not settled on the floor");
        check(j.rejected_impulses == 0, "impulse rejected");
        let double = std::env::var("TF_JUMP_DOUBLE").is_ok_and(|v| v == "1");
        if double && d.double_jump {
            // Double-jump variant: one launch, the attack press 20 frames later adds a second JUMPPOWER; continuous
            // estimate of the apex (live batch 24, Ironhide: 13.78-13.93 m with the press 0.336 s after the launch).
            let (p, t) = (d.jump_power, 20.0 / 60.0);
            let expected = (p * t - 14.7 * t * t) + (p - 29.4 * t + p).powi(2) / 58.8;
            check(actor.jump.as_ref().is_some_and(|a| a.double_jumps >= 1), "no double jump");
            check((j.peak_foot - expected).abs() <= 0.05 * expected, "double-jump apex height");
        } else if d.can_jump {
            check(j.impulses == 2, "expected two jumps");
            check(j.landings >= 2 || !d.can_fall, "missing landing");
            check(j.falls == if d.can_fall { 2 } else { 0 }, "Fall hand-over count");
            check((j.peak_foot - expected_peak).abs() <= 0.05 * expected_peak, "apex height");
            check(j.peak_planar > 0.5, "no air control");
        } else {
            check(j.impulses == 0 && j.peak_foot < 1e-5, "jumped without the Jump ability");
        }
        check(
            [92, 120, 150, 175, 340, 370].into_iter().all(|f| {
                h.output
                    .join(format!("jump-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            }),
            "missing capture",
        );
        let valid = failure.is_none();
        std::fs::write(h.output.join("jump-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"failure":failure,"expected_peak":expected_peak,"peak_foot":j.peak_foot,"peak_planar":j.peak_planar,"state":state,"scope":"Real-key ordinary Jump/Fall controllers, native movement step and lock-gated jump groups on a LABORATORY flat floor; jump-group crossfades, narrowphase and base-permission source remain open"})).unwrap()).expect("Write jump result");
        println!("JUMP passed={valid} peak_foot={} landings={} falls={}", j.peak_foot, j.landings, j.falls);
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("blend") && h.frame == 190 {
        let valid = actor.enabled
            && preview.blend_activations >= 5
            && preview.blend_reversals >= 2
            && preview.blend_skips == 0
            && preview.clip_name == "idle"
            && preview.error.is_none()
            && preview.animation_error.is_none()
            && preview.pose_world.iter().all(|m| m.is_finite())
            && [82, 122, 125, 127, 132, 160].into_iter().all(|f| {
                h.output
                    .join(format!("blend-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            });
        std::fs::write(h.output.join("blend-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"state":state,"scope":"Real-key locomotion scalar crossfades, interrupted reversals and final idle; full activation/script/root/collision parity remains separate"})).unwrap()).expect("Write blend result");
        println!("LOCOMOTION BLEND passed={valid}");
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("root-motion") && h.frame == 630 {
        let valid = selected(&lib).name == "Scorponok"
            && selected(&lib)
                .tuning
                .get("SCALE")
                .and_then(|v| v.first())
                .and_then(|v| v.parse::<f32>().ok())
                == Some(1.0)
            && actor.enabled
            && root_probe.passed()
            && preview.error.is_none()
            && preview.animation_error.is_none()
            && preview.blend_skips == 0
            && [150, 300, 490, 600].into_iter().all(|f| {
                h.output
                    .join(format!("root-motion-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            });
        std::fs::write(
            h.output.join("root-motion-result.json"),
            serde_json::to_vec_pretty(
                &serde_json::json!({"passed":valid,"state":state,"root_probe":root_probe.dump(&actor)}),
            )
            .unwrap(),
        )
        .expect("Write root motion result");
        println!("AUTHORED ROOT MOTION passed={valid}");
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("play") && h.frame == 480 {
        let valid = actor.enabled
            && actor.position.length() > 1.0
            && actor.transitions == 2
            && actor.attacks == 1
            && actor.phase == "robot"
            && preview.error.is_none()
            && preview.animation_error.is_none()
            && [100, 190, 230, 270, 370, 430].into_iter().all(|f| {
                h.output
                    .join(format!("play-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            });
        std::fs::write(h.output.join("play-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"state":state,"scope":"Grounded motion and form/attack animation rehearsal; damage/vehicle/air physics parity pending"})).unwrap()).expect("Write play result");
        println!("PLAY REHEARSAL passed={valid}");
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("combat") && h.frame == 340 {
        let valid = actor.enabled
            && actor.attacks == 2
            && actor.phase == "robot"
            && combat.hits == 2
            && combat.damage > 0.0
            && combat.error.is_none()
            && (combat.target.health - (200.0 - combat.damage)).abs() < 0.001
            && preview.error.is_none()
            && preview.animation_error.is_none()
            && [100, 130, 230, 260].into_iter().all(|f| {
                h.output
                    .join(format!("combat-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            });
        std::fs::write(h.output.join("combat-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"state":state,"scope":"Two separate source-timed fist contacts on neutral lab target; creature combat unimplemented"})).unwrap()).expect("Write combat result");
        println!("NEUTRAL TARGET COMBAT passed={valid}");
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("digauto") && h.frame == 300 {
        h.dig_attack.0 = actor.phase.starts_with("dig_") || actor.phase == "underground";
    }
    if h.scenario.as_deref() == Some("digauto") && h.dig_attack.2.is_none() && actor.dig_attack_emergences > 0 {
        h.dig_attack.2 = Some(h.frame);
    }
    if h.scenario.as_deref() == Some("digauto") && h.frame == 520 {
        let dug = h.dig_attack.0;
        let seconds = match h.dig_attack {
            (_, Some(a), Some(b)) => Some((b - a) as f32 / 60.0),
            _ => None,
        };
        let valid = actor.enabled
            && actor.dig_terrain == 2
            && dug
            && actor.dig_auto_gated == 0
            && seconds.is_some()
            && actor.dig.cooldown > 0.0 && actor.dig.cooldown <= tf_core::dig::ATTACK_EMERGE_COOLDOWN_SECONDS
            && !actor.dig.emerged_here
            && preview.error.is_none()
            && preview.animation_error.is_none();
        std::fs::write(h.output.join("digauto-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"phase":actor.phase,"clip":preview.clip_name,"state":state,"scope":"Native automatic dive (0x44fc10 step 4) on a class-2 host floor without Transform input"})).unwrap()).expect("Write digauto result");
        println!("AUTOMATIC DIVE passed={valid} phase={} clip={} attack_emergence_seconds={seconds:?} (live 1.44) cooldown={:.2}", actor.phase, preview.clip_name, actor.dig.cooldown);
        exit.write(if valid { AppExit::Success } else { AppExit::error() });
    }
    if h.scenario.as_deref() == Some("dig-fail") && h.frame == 340 {
        let valid = actor.enabled
            && actor.dig_terrain == 1
            && actor.dig_rejections == 1
            && actor.transitions == 0
            && actor.phase == "robot"
            && preview.clip_name == "idle"
            && preview.error.is_none()
            && preview.animation_error.is_none()
            && [100, 130, 300].into_iter().all(|f| {
                h.output
                    .join(format!("dig-fail-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            });
        std::fs::write(h.output.join("dig-fail-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"state":state,"scope":"Explicit nondiggable class1 host floor selects failure/recovery; no native contact or root-motion parity"})).unwrap()).expect("Write dig failure result");
        println!("NONDIGGABLE FLOOR passed={valid}");
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.as_deref() == Some("rehearsal") && rehearsal.done {
        let screenshots = !rehearsal.capture_frames.is_empty()
            && rehearsal.capture_frames.iter().all(|f| {
                h.output
                    .join(format!("rehearsal-{f:04}.png"))
                    .metadata()
                    .is_ok_and(|m| m.len() > 1000)
            });
        let valid = rehearsal.passed
            && screenshots
            && preview.error.is_none()
            && preview.animation_error.is_none();
        std::fs::write(h.output.join("rehearsal-result.json"),serde_json::to_vec_pretty(&serde_json::json!({"passed":valid,"screenshots_verified":screenshots,"state":state,"rehearsal":rehearsal.diagnostics()})).unwrap()).expect("Write rehearsal result");
        println!("ROSTER REHEARSAL passed={valid}, stage={}", rehearsal.stage);
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
    if h.scenario.is_some()
        && ![
            Some("tour"),
            Some("play"),
            Some("combat"),
            Some("rehearsal"),
            Some("dig-fail"),
            Some("digauto"),
            Some("blend"),
            Some("root-motion"),
            Some("jump"),
            Some("forms"),
            Some("course"),
            Some("flight"),
            Some("shoot"),
            Some("drive"),
            Some("skid"),
            Some("melee"),
            Some("climb"),
            Some("pickup"),
            Some("npc"),
            Some("duel"),
            Some("shield"),
            Some("boss"),
            Some("flydeath"),
            Some("dronedeath"),
            Some("energon"),
            Some("rehit"),
            Some("cardamage"),
            Some("altanim"),
            Some("propblast"),
            Some("proppush"),
            Some("propmelee"),
            Some("proppress"),
            Some("carblock"),
            Some("carrunover"),
            Some("aircrash"),
            Some("carprop"),
            Some("loco"),
            Some("combo"),
            Some("kickcombo"),
            Some("jumpslam"),
            Some("jumpslamnpc"),
            Some("cardrive"),
            Some("carturn"),
            Some("carbrake"),
            Some("carsteer"),
            Some("carhb"),
            Some("airheli"),
            Some("airwall"),
            Some("fight"),
            Some("defend"),
            Some("aifight"),
            Some("aiwave"),
            Some("aiyard"),
            Some("megcharge"),
            Some("bombrun"),
            Some("wallhit"),
            Some("session"),
            Some("ai"),
            Some("brawl"),
            Some("pickup-ai"),
            Some("pickup-ai-creature"),
            Some("knock"),
            Some("camera"),
            Some("pad"),
            Some("keys"),
            Some("aicar"),
            Some("aitols"),
            Some("carcar"),
            Some("aiair"),
            Some("aihover"),
            Some("lock"),
            Some("levelwall"),
            Some("dodgelive"),
            Some("dodgeaxes"),
            Some("blockfire"),
            Some("shockblock"),
            Some("firelive"),
        ]
        .contains(&h.scenario.as_deref())
        && h.frame == 140
    {
        let stem = format!("{}-0100.png", h.scenario.as_deref().unwrap());
        let selection_valid = h.scenario.as_deref() != Some("browse")
            || lib.selected == (h.initial_selection + 1) % lib.candidates.len();
        let pose_valid = h.scenario.as_deref() != Some("walk")
            || (preview.playing && preview.clip_name == "walk" && preview.clip_frame > 0.0);
        let valid = pose_valid
            && (h.scenario.as_deref() != Some("pose")
                || (preview.playing
                    && preview.clip_frame > 0.0
                    && preview.animation_error.is_none()))
            && selection_valid
            && h.shot_frame == Some(100)
            && preview.meshes > 0
            && preview.error.is_none()
            && h.output
                .join(&stem)
                .metadata()
                .is_ok_and(|m| m.len() > 1000);
        if !valid {
            eprintln!(
                "CAPTURE ASSERTION FAILED: pose={pose_valid}, selection={selection_valid}, shot_frame={:?}, meshes={}, model_error={:?}, screenshot={}",
                h.shot_frame,
                preview.meshes,
                preview.error,
                h.output.join(stem).display()
            );
        }
        exit.write(if valid {
            AppExit::Success
        } else {
            AppExit::error()
        });
    }
}

/// LAB diagnostic: report frames that take over 100 ms of wall-clock time (stderr), with the
/// actor phase and the selected definition, so stalls in loading paths can be found.
fn report_hitches(mut last: Local<Option<std::time::Instant>>, control: Res<actor::Control>, lib: Res<Library>) {
    let now = std::time::Instant::now();
    if let Some(previous) = last.replace(now) {
        let ms = now.duration_since(previous).as_secs_f64() * 1000.0;
        if ms > 100.0 {
            eprintln!("HITCH {ms:.0} ms phase {:?} selected {}", control.phase, selected(&lib).name);
        }
    }
}

