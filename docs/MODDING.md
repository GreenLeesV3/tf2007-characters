# Putting the characters into another game

This project is a toolkit: it runs the Transformers of the 2007 PC game inside a game that is not
theirs. The other game brings the world, its creatures and the picture; the characters bring
movement, animation, combat, weapons, forms, effects, AI and their camera.

**No game content is included.** Everything is read from your own installed copy, which is never
changed. A mod built with this must do the same: ship code, never models, textures, sounds or the
cache folder, and ask the player for their own copy. Stay with single-player, offline games.

## Pick a way in

| Your game | Use | Start from |
|---|---|---|
| Any engine or an existing PC game (C, C++, C#, ...) | `tf_characters.dll` + `tf_characters.h` | [examples/host-c](../examples/host-c/README.md) |
| Rust, another engine | `tf_bevy::session::Session` | [headless.rs](../crates/tf-bevy/examples/headless.rs) |
| Bevy | `tf_bevy::TransformersPlugin` | [plugin.rs](../crates/tf-bevy/examples/plugin.rs) |
| Only the rules (own animation, own data) | `tf-core` | its module documentation |

The first two are the same thing: `Session` runs the characters with no window and no GPU, and the
DLL wraps it. [CONTRACT.md](CONTRACT.md) describes every value that crosses the border.

## Build and try it

First set up the tools and the game files: [INSTALL.md](INSTALL.md). Then:

```powershell
.\tools\Build-Plugin.ps1 -Check
.\dist\host.exe OptimusPrime
```

The first command writes the library, its header, its import library and the example game to `dist\`
and runs the example's own check. `-Release` makes the smaller, optimised library to ship. The second
command plays the example: WASD, mouse, E attack, Q grab, Space jump, T transform, mouse buttons
fire, middle button lock on, Escape quits. `TF_GAME_DIR` names an install outside the default folder.

## Adding them to an existing PC game

Usual shape: a small adapter DLL inside the game (an `.asi` plug-in or a script-hook plug-in) that
loads `tf_characters.dll` and talks to both sides. Build it in this order; each step can be tested
alone.

1. **Handshake.** Load the library, compare `tf_contract`, call `tf_load`, list the names. Write a
   log file from the first line on.
2. **Place.** `tf_open` at the player's position, converted to metres and +Y up. Write the conversion
   once, with a test that converts there and back.
3. **Ground.** Send the triangles around the player with `tf_set_world`. If the game only offers ray
   casts, probe a grid around the player and build triangles from the hits. Send them again when the
   player has moved half the grid's size.
4. **Control.** Every frame: input, `tf_advance`, then move the game's own player to
   `TfState.position`. Keep that player, but invisible, without gravity and without its own
   collision, so that missions, triggers and streaming still work.
5. **Picture.** Draw `tf_draws` in the game's own frame: hook its renderer, or feed the meshes to its
   native system. Hide the native player only once the first frame has been drawn, and show it again
   on any error: a player must never be left invisible.
6. **Combat.** Send nearby enemies as targets, turn `TfHit` into the game's damage, and send the
   game's damage to `tf_damage_player`.
7. **Camera.** Start with the original's (`tf_camera`). Use `tf_set_camera` where the game insists.
8. **Going back.** One key returns to the normal player: `tf_close`, collision, gravity and
   visibility restored. Do the same on `TF_FAULTED`.

Notes from the reverse-engineering side of such a game belong in a private research folder, not here.

## Adding them to a Bevy game

```rust
let mut game = Game::open(None)?;
game.select("BumbleBee")?;
App::new()
    .add_plugins(DefaultPlugins)
    .add_plugins(TransformersPlugin::new(game, Options::default()))
```

Spawn a camera with `LabCamera`, hand over the level with `host::set_world`, and put the player in play
with `Control::toggle`. The systems run in `FixedUpdate` in the chained sets `TransformersSet::Input`,
`Simulation`, `World` and `Effects`; order your own systems against those. The plug-in sets the fixed
time step to 30 Hz.

## What is where

| Crate | Contents |
|---|---|
| `tf-formats` | readers for the original's files, no engine |
| `tf-source` | finds and checks the install, reads files in place |
| `tf-core` | the rules: movement, collision, combat, vehicles, flight, AI, camera; no engine |
| `tf-bevy` | the playable characters: Bevy plug-in, `host` (the other game's side), `session` (no window) |
| `tf-capi` | the C library over `session` |
| `tf-tool` | command line: list, read and audit the original's data |
| `tf-testbed` | our own test level and the regression scenarios |

A change to a rule goes into `tf-core` with a test, and is checked in the test level with
`tools\Run.ps1 -Mode <scenario>` before the plug-in is built again.
