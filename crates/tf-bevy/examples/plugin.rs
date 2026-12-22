//! A Bevy game with a Transformer in it.
//!   cargo run --offline -p tf-bevy --example plugin [character]
use bevy::prelude::*;
use tf_bevy::host::{self, Triangle, class};
use tf_bevy::prelude::*;

fn main() -> anyhow::Result<()> {
    let name = std::env::args().nth(1).unwrap_or("BumbleBee".into());
    let mut game = Game::open(None)?;
    game.select(&name)?;
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(TransformersPlugin::new(game, Options::default()))
        .add_systems(Startup, level)
        .add_systems(Update, start)
        .run();
    Ok(())
}

/// The game's own level: a floor and a wall to climb, drawn and handed to the characters.
fn level(world: &mut World) {
    world.spawn((Camera3d::default(), Transform::from_xyz(0.0, 6.0, -14.0).looking_at(Vec3::Y * 4.0, Vec3::Y), LabCamera));
    world.spawn((DirectionalLight::default(), Transform::from_xyz(3.0, 8.0, -4.0).looking_at(Vec3::ZERO, Vec3::Y)));
    let mut triangles = Vec::new();
    for (centre, size, class) in [(Vec3::NEG_Y * 0.5, Vec3::new(400.0, 1.0, 400.0), class::TARMAC), (Vec3::new(0.0, 7.0, 60.0), Vec3::new(40.0, 14.0, 20.0), class::BUILDING)] {
        let mesh = Mesh::from(Cuboid::from_size(size)).translated_by(centre);
        triangles.extend(mesh.triangles().expect("a triangle list").map(|t| Triangle { vertices: t.vertices, class }));
        let mesh = world.resource_mut::<Assets<Mesh>>().add(mesh);
        let material = world.resource_mut::<Assets<StandardMaterial>>().add(Color::srgb(0.3, 0.32, 0.35));
        world.spawn((Mesh3d(mesh), MeshMaterial3d(material)));
    }
    host::set_world(world, "level", &triangles);
}

/// Puts the player in play once the character is loaded.
fn start(mut control: ResMut<Control>, mut done: Local<u32>) {
    *done += 1;
    match *done {
        5 => control.toggle = true,
        10 => control.place(Vec3::ZERO, 0.0),
        _ => {}
    }
}
