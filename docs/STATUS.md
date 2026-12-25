# Status

## Characters

| Name to use | |
|---|---|
| `BumbleBee`, `BumbleBee07`, `Ironhide`, `Jazz`, `OptimusPrime` | Autobots of the campaign |
| `Barricade`, `Blackout`, `Starscream`, `Megatron`, `Scorponok` | Decepticons of the campaign |
| `G1OptimusPrime`, `OptimusPrime01`, `G1Megatron`, `Jazz01`, `Starscream01` | bonus versions |
| `Brawl`, `BoneCrusher` | bosses; made to be opponents |
| `DroneForklift`, `DroneMig`, `DronePickupTruck`, `DroneCement`, `DroneArmouredCar`, `DroneTowTruck`, `EnergonDrone`, `TripleC` and more | drones; minor problems remain |
| `Ratchet` | the game has only idle and healing animations for him; he borrows BumbleBee's movement |

The library offers 138 names in all. Many are vehicle forms, weapons and other parts, not characters.
Humans are left out on purpose.

## What works

| | |
|---|---|
| Moving | walking, running, jumping, double jump, climbing, dodging, strafing, falling, Scorponok's digging |
| Changing form | cars, trucks, jets, helicopters; skids and rolling out of a jump |
| Vehicles | driving, handbrake, boost, flight, collisions with the world, props and each other |
| Fighting | combos, kicks, block and counter, jump slam, finishing hits, special moves, knock-back |
| Shooting | weapons of both forms, aiming, lock-on, projectiles, explosions, ammunition |
| Objects | picking up, swinging and throwing poles, blocks, cars and other robots |
| Opponents | the original's AI scripts for robots and drones |
| Allies | in the library: AI Transformers on the player's side that fight, follow, wait or go where they are told. Not in the original |
| Looks | the original's shading, particles, trails, damage, camera |
| Sound | the characters' own sounds |
| Frame rate | the rules run at 30 steps a second, drawing at any rate; handling does not change with fps |

## Not included

Levels, missions, menus, music, dialogue and humans. The test level has the original's in-game display;
the library does not.

## Known limits

* One real game uses the library so far: [GTA V](https://github.com/GreenLeesV3/gta-transformers), with BumbleBee
  only. The example game in C is the smallest complete host.
* Drones have small problems in movement and behaviour.
* A car takes a slightly different time to coast to a stop, and the camera starts at a slightly
  different distance.
* Swinging a pole can turn the robot by a visible step at the end.
* In the library, AI Transformers feel their way around one obstacle at a time and know no map; loose
  objects are drawn as plain boxes.
* Tested on one Windows 11 computer with one build of the game.

## How it was checked

* The file readers were run over all 6,198 files in the archives of the supported build.
* The rules come from studying that build and were compared with it: recorded play, and single
  calculations of the original's code run in an emulator. Vehicle physics, collision and animation were
  compared number by number.
* Scripted scenarios play every form of movement and combat in the test level.

Comments in the code mark each claim: `[Observed]` was seen in the original's code or play, `[EMU]` was
compared with its emulated code, `[INFERRED]` is a conclusion not yet confirmed, `LAB` is a choice of this
project. The recordings and notes behind them hold material from the game, so they are not published.
This was not a legal "clean room" process.
