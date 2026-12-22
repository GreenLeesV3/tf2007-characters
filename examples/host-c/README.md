# Example host

A complete small game in one C file that has nothing to do with the original or with Bevy: a Win32
window, its own OpenGL renderer, its own level and one enemy. The Transformer comes from
`tf_characters.dll`.

```powershell
.\tools\Build-Plugin.ps1
.\dist\host.exe BumbleBee
```

Keys: W A S D and the mouse move, E attacks, Q grabs and throws, Space jumps, Left Shift blocks, T or the
mouse wheel transforms, left and right mouse button fire, the middle one locks on, Escape quits. In a car,
Space is the handbrake and Left Shift the boost.

`host.exe --check BumbleBee C:\some\folder` plays a fixed script without showing a window, checks what
the library answers and writes pictures.

| Part of `host.c` | Shows |
|---|---|
| `build_level` | giving the level to `tf_set_world` |
| `enemy_turn`, `enemy_hits` | a creature of the host: targets, hits, damage to the player |
| `FRAGMENT_SHADER` | the original's character shader, ready to translate |
| `mesh`, `texture`, `pose`, `draw_frame` | caching by id, skinning, blending |
| `read_input` | keys and mouse to the original's pad |
| `main` | handshake and the frame loop |
