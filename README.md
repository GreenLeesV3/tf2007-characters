# tf2007-characters

The playable robots of *Transformers: The Game* (PC, 2007), rebuilt in Rust as a toolkit for putting
them into **other games**. They run, climb, fight, shoot, transform, drive and fly the way they do in
the original. Your game brings the world, the enemies and the screen.

> **No game content is included.** There are no models, textures, sounds, animations or scripts here.
> You need your own installed copy of the PC game. It is read where it is and never changed.

This is an unofficial fan project. It is not affiliated with or endorsed by Hasbro, Activision,
Traveller's Tales or Paramount. Transformers and the character names belong to their owners.

## What you get

| For | Use |
|---|---|
| Any engine, or an existing PC game (C, C++, C#, ...) | `tf_characters.dll` with a plain C header |
| A Bevy game | the `TransformersPlugin` in `tf-bevy` |
| Another Rust engine | `tf_bevy::session::Session`: no window, no GPU |
| Trying it out | an [example game in C](examples/host-c/README.md) and a test level |

15 playable characters: BumbleBee (two versions), Ironhide, Jazz, Optimus Prime, Barricade, Blackout,
Starscream, Megatron, Scorponok, and the five bonus versions. Bosses and drones can be loaded too.
[STATUS](docs/STATUS.md) lists what works and what does not.

## Quick start

Windows 10 or 11, 64-bit. The full walkthrough, with help for every error, is in
**[INSTALL](docs/INSTALL.md)**.

1. **Install the game** from your own copy. Then you should have `Transformers.exe`,
   `Transformers_Hi.DAT` and `Transformers_Lo.DAT` in one folder.
2. **Install the tools:** [Git](https://git-scm.com/), [Rust](https://rustup.rs/) with the GNU
   toolchain, and [WinLibs GCC](https://winlibs.com/).
3. **Get the code** and its libraries, in PowerShell:

   ```powershell
   git clone https://github.com/GreenLeesV3/tf2007-characters
   cd tf2007-characters
   rustup override set stable-x86_64-pc-windows-gnu
   cargo fetch --locked
   ```

4. **Say where the game is**, if it is not in
   `C:\Program Files (x86)\Activision\Transformers - The Game`:

   ```powershell
   $env:TF_GAME_DIR = 'D:\Games\Transformers - The Game'
   ```

5. **Check everything, then build and play:**

   ```powershell
   Set-ExecutionPolicy -Scope Process Bypass
   .\tools\Check-Setup.ps1
   .\tools\Build-Plugin.ps1
   .\dist\host.exe OptimusPrime
   ```

The first build compiles the whole Bevy engine and takes a while. Later ones are short.

## Controls

| | Robot | Car | Jet, helicopter |
|---|---|---|---|
| Move | W A S D, mouse looks | W, S, A, D | mouse turns, W S throttle, A D rudder |
| E | attack | steer right | down |
| Q | grab, throw | steer left | boost, up |
| Space | jump | handbrake | |
| Left Shift | block | boost | |
| Mouse buttons | fire; middle locks on | fire | fire |
| Transform | mouse wheel up | mouse wheel up | mouse wheel up |

These are the original's keys, as used in the test level. A gamepad works there too. The example game
is simpler: T transforms, and it has its own short list of keys in
[its README](examples/host-c/README.md).

## The test level

```powershell
.\tools\Run.ps1 -Mode lab -Character Jazz
```

Press TAB to take control, `[` and `]` to change character, Escape to leave. `tools\Play.cmd` does the
same with a double-click.

## Documentation

| | |
|---|---|
| [INSTALL](docs/INSTALL.md) | game files, tools, building, fixing errors |
| [MODDING](docs/MODDING.md) | putting the characters into your game, step by step |
| [CONTRACT](docs/CONTRACT.md) | the exact interface: units, calls, drawing, hits |
| [STATUS](docs/STATUS.md) | characters, what works, known limits, how it was checked |
| [FORMATS](docs/FORMATS.md) | the original's file formats |
| [CONTRIBUTING](CONTRIBUTING.md) | rules for changes and bug reports |

## How it is built

| Crate | Contents |
|---|---|
| `tf-formats` | readers for archives, models, animation, scripts and levels; no engine |
| `tf-source` | finds and verifies the install, reads files in place |
| `tf-core` | the rules: movement, collision, combat, vehicles, flight, AI, camera; no engine |
| `tf-bevy` | the playable characters: Bevy plug-in, `host` (the other game's side), `session` |
| `tf-capi` | the C library over `session` |
| `tf-tool` | command line: list, read and check the original's data |
| `tf-testbed` | the test level and its scripted scenarios |

Comments mention `research/...`, notes such as `camera.md`, and addresses like `0x4aef10`. They say
where a rule was found. Those notes are private and not needed to build or use anything.

## Licence

The code is yours to use under either the [MIT](LICENSE-MIT) or the [Apache 2.0](LICENSE-APACHE)
licence, at your choice. That covers this project's code only. It gives no rights to the original game,
its content or its trademarks. Please use it for single-player, offline mods, and never ship game files.

Thanks to the authors of the public format research listed in [FORMATS](docs/FORMATS.md).
