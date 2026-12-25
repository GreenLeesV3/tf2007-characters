# Host contract

What a game must give the characters, what it gets back, and who owns what. The C interface is
`crates/tf-capi/include/tf_characters.h` (library `tf_characters.dll`); a Rust game uses the same
things through `tf_bevy::session::Session`, a Bevy game through `tf_bevy::TransformersPlugin`.
How to start a project with it: [MODDING.md](MODDING.md).

## Units and axes

| | |
|---|---|
| Length | 1 unit = 1 metre of the original (BumbleBee runs 16 m/s and jumps 5 m) |
| Axes | right-handed, +Y up; looking along +Z, +X is to the left |
| Heading | radians about +Y, 0 = facing +Z |
| Rotation | quaternion x, y, z, w |
| Matrices | column-major, column vectors (OpenGL order) |
| Position on foot | the point between the feet; in a vehicle, its body's origin |
| Triangles | counter-clockwise from the outside, for collision and drawing |

Convert at the border of your adapter, once. A left-handed game mirrors one axis: negate it in
positions and swap two corners of every triangle.

## Who owns what

| System | Owner | How |
|---|---|---|
| Player movement, climbing, jumping, transforming, driving, flying | characters | the host sends pad input and copies the state back |
| Animation, weapons, attachments, projectiles, effects | characters | the host draws `tf_draws` |
| The world's shape | host | `tf_set_world`: triangles with a terrain class |
| The host's creatures | host | `tf_set_targets` every frame; `tf_take_hits` tells what the player did to them |
| Damage to the host's creatures, their death | host | `TfHit.damage` is the original's number; scale it to your game |
| The player's health, knock-back and death | characters | `tf_damage_player` with one of the original's impacts |
| Reviving, respawning | host | `tf_change_character` (same or another name): full health in the same place |
| Camera | either | read `tf_camera` (the original's camera), or `tf_set_camera` with yours |
| Transformers as enemies | characters | `tf_spawn_ai`: the original's fighting script. They fight the player only, unless the host makes sides (below) |
| Transformers as allies | characters | `tf_ai_side`, `tf_ai_order`: they fight the other side, follow, wait or go where they are told |
| Saves, menus, missions, HUD, pausing | host | `TfState` has what a HUD needs. To pause, stop calling `tf_advance` |
| Sound | characters, optional | `TF_OPEN_AUDIO` plays on the default device; without it there is none |

## Life cycle

```
tf_contract -> tf_load -> tf_open -> tf_set_world -> every frame:
    tf_set_input, tf_set_targets, (tf_set_camera), tf_advance(dt)
    tf_state, tf_take_hits, tf_draw_counts + tf_draws
tf_close -> tf_open again after a level change, or exit
```

* **Check `tf_contract` first**: `magic`, `major`, and the sizes of the blocks you use. Another
  `major` means incompatible. A higher `minor` only adds calls.
* **One session per process, one thread.** All calls come from the thread that called `tf_load`;
  another thread sees no session, and cannot open one while the first is open (`TF_LOAD_FAILED`).
* **`tf_load`** checks the install (known executable, known data). It never writes there.
  `cache_dir` holds derived indexes that can be deleted at any time.
* **`tf_advance(dt)`** takes the frame time of the host. The simulation always runs at the original's
  30 ticks a second and the poses are interpolated, so the frame rate does not change the handling.
  Frames longer than 0.25 s are cut.
* **Input, targets, world and camera stay in force** until the next call.
* The blocks are fixed-size, little-endian and hold no pointers. Nothing the library returns has to
  be freed.

## Errors

A call answers 0 or a count, or one of the negative numbers in the header. `tf_error` gives the text.
Calls that fill an array write all of it or nothing (`TF_TOO_SMALL`); the counting call has no side
effect. A crash inside the library is caught: the call answers `TF_FAULTED`, and so does every later
one until `tf_close`. After that `tf_open` may be tried again, but restart the game if you can.

## World

`tf_set_world` replaces the whole static world and can be called at any time, for example when the
host streams a new area in. Send what is near the player, not a whole city.

* `type` is the original's terrain class. **Only `TF_BUILDING` can be climbed.** Scorponok digs only
  in `TF_GRASS` and `TF_SAND`.
* Triangles are solid from their outside. Set `TF_TWO_SIDED` if the winding of your data is unknown;
  it doubles the cost.
* Moving things belong in the target list (`TF_TARGET_SOLID`), not in the world.

## Targets and hits

A target is an upright capsule: `position` is its centre, `half_height` the distance from the centre to
the top. `TF_TARGET_LOCKABLE` lets the player lock on and home in on it; `TF_TARGET_SOLID` makes it an
obstacle. Keep the `id` stable: the lock and the once-per-swing rule follow it.

`TfHit.impact` is the original's impact name, such as `IMPACT_MELEENORMAL_MED`, `IMPACT_MELEECOMBO_MAX`
or `IMPACT_PROJECTILE_MED`: use it to pick a reaction. The same names work in `tf_damage_player`;
`IMPACT_MELEENORMAL_MAX` staggers. An unknown name answers `TF_NOT_FOUND`.

## What the host decides

A new session behaves like the original, seen from its own camera. A host with its own camera, creatures and
objects takes over what it needs; each call holds until the next one.

| Call | Effect |
|---|---|
| `tf_set_aim` | what the host's crosshair is on; with `solid` shots end there |
| `tf_set_focus` | the host picks whom he keeps his aim on and whom his blows go for, instead of the lock-on |
| `tf_take_shots`, `tf_take_blasts` | the player's shots (muzzle, direction, weapon) and where they went off |
| `tf_set_offer` | something of the host's he takes at the next grab press: a block, a pole or something small |
| `tf_load_held`, `tf_take_released`, `tf_lose_load` | where his hands hold it, when he lets go or throws, and "it is gone" |
| `tf_carry_vehicle` | his car, jet or helicopter follows one the host moves; its engine is then silent. Call it every frame: a flyer not told for four ticks flies by himself again, and one that is shot down falls by himself |
| `tf_heal`, `tf_set_volume` | health back; how loud everything is (from any thread) |
| `tf_set_rules` | what he does that the original does not, see below |

`TF_RULE_UNSTICK` is on in a new session. The original's levels have no steep clefts; in other worlds he could hang
between two faces, falling on the spot, or roll in place on rough ground. `TF_RULE_TRANSFORM_IN_AIR` is off: with
it he changes form in a jump or a fall too, and is a car before the wheels touch down. `TF_RULE_LIMIT_FALL` (since
1.2) is on: he falls at 60 m/s at most, so that from very high up he cannot pass through the ground.
Under a roof (since 1.3) `TF_RULE_UNSTICK` also ends his jump: the original lets him hang there until gravity has used
up his speed. `TF_RULE_FULL_SWING` (since 1.3) is off: with it a pole he swings hits every target in front of him
as far as it reaches. The original tests the pole at one moment of the swing, where a tall character's passes over or
beside someone of human size.
`TF_RULE_PLAIN_BOSSES` (since 1.3) is off: in the original Barricade, BumbleBee, Ironhide and Megatron as opponents
take damage only after an opening, such as a thrown object that hit them, and hardly any from shots. With it they
fight as they do in that opening, and the player and his allies can beat them with fists and guns.
`tf_set_rules` replaces all of them: name every rule you want to keep. They hold for the AI Transformers too.

## Several Transformers

Since 1.3. `index` is what `tf_spawn_ai` answered. Without these calls nothing changes: every AI Transformer is the
player's enemy and fights only him, as in the original.

| Call | What it does |
|---|---|
| `tf_ai_side` | 1: on the player's side. Friends do not hurt each other, and the player's lock-on skips them |
| `tf_ai_set_foe`, `tf_ai_foe` | whom it fights: the nearest of the other side (`TF_FOE_NEAREST`), nobody, the player, another AI Transformer or one of the host's targets, whatever its side; and whom it fights now. When the one the host named is gone, it takes the nearest again |
| `tf_ai_order` | fight (an ally with nobody to fight follows the player), wait, go to a point, or follow the player; until the next order |
| `tf_ai_form` | robot, vehicle, or as it likes: on the way after the player it is a vehicle when he is one |
| `tf_ai_damage`, `tf_ai_heal`, `tf_ai_teleport`, `tf_ai_carry_vehicle` | the same as for the player |
| `tf_take_ai_hits`, `tf_take_ai_shots`, `tf_take_ai_blasts` | what they did to the host's targets, their shots and where those went off, each with the index of the one it was. Ask every frame or not at all: only the latest are kept |
| `TfDraw.owner` | whose body or weapon a draw is |

In a host's world they walk around what is in their way, but they have no map: out of a courtyard or through a
building the host leads them from point to point with `TF_ORDER_GO`.

## Drawing

`tf_draw_counts` captures the frame, `tf_draws` copies it. Every `TfDraw` is one mesh with one
material: characters, weapons, projectiles, props, particles, trails, shields.

* **Meshes** are fetched by id with `tf_mesh_info` and `tf_mesh` and can be cached. When
  `mesh_revision` changes, the vertices changed (particles, trails): fetch it again. Ids are never
  reused within a session; drop your copies at `tf_close`.
* **Rigid** draws have one matrix. **Skinned** ones (`flags` bit 0) have one per joint, already with
  the inverse bind pose: `position = sum(weight * matrix[first_matrix + joint] * position)`.
* **Textures** come in their stored format (`dxgi_format`: BC1, BC2, BC3, RGBA8 or BGRA8) with every
  mip, largest first. The `_SRGB` formats hold colour, the others data. Use the mips (without them the
  reflections sparkle) and the edge modes `address_u` and `address_v` (the models use coordinates outside
  0..1). Slot 5 is a cube with six layers in the usual +X -X +Y -Y +Z -Z order.
* **Blending** (`blend`): draw opaque and masked things first, then the rest without depth writes.

| `blend` | Source factor | Destination factor |
|---|---|---|
| opaque, mask (discard below `cutoff`) | one | zero |
| alpha | source alpha | 1 - source alpha |
| add | source alpha | one |
| multiply | destination colour | zero |
| subtract | zero | 1 - source alpha |

### Material parameters

`TfDraw.params`, 18 vectors. A host that only wants a good picture uses the base texture, the vertex
colour times two and its own light. The full shader is `FRAGMENT_SHADER` in
[host.c](../examples/host-c/host.c) and `native_material.wgsl`; its result is linear light.

| Index | Contents |
|---|---|
| 0 | x base texture used, y layer 1 multiplies, z reflectivity map, w normal map |
| 1 | x environment cube, y Phong highlights, z Fresnel, w unlit |
| 2, 3 | colour of layer 0 (without a base texture) and layer 1; alpha scales the texture's |
| 4 | opacity of layer 0 (x) and layer 1 (y) |
| 5 | highlight power, intensity; Fresnel minimum, exponent |
| 6 | environment: weight of the diffuse light, intensity, weight of the cube's alpha |
| 7 | bump scale, tangent sign, bitangent sign |
| 8 | reflectivity without a map |
| 9, 10, 11 | ambient, glow, the scene's ambient |
| 12 to 14 | direction towards each of three lights; w = diffuse strength |
| 15 to 17 | colour of each light; w = highlight strength |

The normal map stores x in alpha, y in green and z in blue. Skip it for a mesh whose tangents are zero
(it has none). The lights are The Suburbs' own. Replace
vectors 9 to 17 with your scene's light if the characters should match it.

## Known limits

* `tf_set_world` stops the caller for 1 to 3 ms per 1,000 triangles. Send a few thousand around the player.
* Close the session with `tf_close` before the process ends; a debug build aborts otherwise.
* The environment cube is looked up with z negated (see the shader).
* Props cannot be removed one by one; `tf_close` removes them. They are drawn as plain boxes.
* AI Transformers know no paths in the host's world: they feel their way around one obstacle at a time.
* The original's HUD, music, dialogue, missions and level scripts are not part of the library.
* Starscream and Scorponok cannot climb, as in the original.
* What works, what does not, and how it was checked: [STATUS.md](STATUS.md).
