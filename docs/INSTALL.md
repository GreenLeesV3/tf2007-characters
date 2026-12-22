# Installing

Nothing from the game is downloaded, copied or unpacked by this project. "Installing the game assets"
means having the PC game installed, and telling the project where it is.

## 1. The game files

You need the **PC version** of *Transformers: The Game* (2007), installed from your own copy. The
console versions and the later film games do not work.

Three files are used, all in the game's main folder:

| File | Size in bytes | What it holds |
|---|---|---|
| `Transformers.exe` | 3,702,784 | a few name tables; it is read, never run |
| `Transformers_Hi.DAT` | 1,296,602,768 | high-detail models and textures |
| `Transformers_Lo.DAT` | 594,462,576 | everything else: animation, tuning, scripts, sounds |

Leave them where the game's installer put them. Do not copy them into this repository.

### Is it the right version?

Only one build is supported, because only that one has been checked. Compare its fingerprint:

```powershell
Get-FileHash 'C:\Program Files (x86)\Activision\Transformers - The Game\Transformers.exe'
```

It has to be:

```
5AA3BD490F5B97F614A154FDCA98CAE845BB62C783C48E56042F19AC14AEEFD0
```

With any other executable the project stops and shows the fingerprint it found. Other releases, patches
and languages may differ. If yours is an original copy with another fingerprint, please
[open an issue](https://github.com/GreenLeesV3/tf2007-characters/issues) with the fingerprint, the file
size and which release it is. Do **not** attach the file. This project cannot tell you where to get the
game or another executable.

### Telling the project where the game is

It looks in `C:\Program Files (x86)\Activision\Transformers - The Game`. For another folder, set
`TF_GAME_DIR`. For the current PowerShell window:

```powershell
$env:TF_GAME_DIR = 'D:\Games\Transformers - The Game'
```

For good (open a new window afterwards):

```powershell
[Environment]::SetEnvironmentVariable('TF_GAME_DIR', 'D:\Games\Transformers - The Game', 'User')
```

`Run.ps1` takes the folder as `-GameDir` instead. A game that uses the library can pass it to `tf_load`.

## 2. The tools

| | |
|---|---|
| Windows | 10 or 11, 64-bit, with a graphics card that supports Vulkan or DirectX 12 |
| Memory | at least 3 GB free while building; the scripts check |
| Disk | 5 GB free for the library, 15 GB with the test level and the tests |
| [Git](https://git-scm.com/) | to get the code |
| [Rust](https://rustup.rs/) | 1.96 or newer; tested with 1.100.1 |
| [WinLibs GCC](https://winlibs.com/) | `gcc`, `strip` and `objdump`; the Win64 UCRT build, with its `bin` folder on `PATH` |

With winget:

```powershell
winget install Git.Git
```

```powershell
winget install Rustlang.Rustup
```

```powershell
winget install BrechtSanders.WinLibs.POSIX.UCRT
```

Open a **new** PowerShell window afterwards, then add the GNU toolchain:

```powershell
rustup toolchain install stable-x86_64-pc-windows-gnu
```

The scripts expect the GNU toolchain. The Microsoft one (MSVC) is not tested.

## 3. The code

```powershell
git clone https://github.com/GreenLeesV3/tf2007-characters
```

```powershell
cd tf2007-characters
```

```powershell
rustup override set stable-x86_64-pc-windows-gnu
```

```powershell
cargo fetch --locked
```

The last command downloads the Rust libraries. Do it once: every script builds offline after that.

Windows may refuse to run scripts. This allows them in the current window only:

```powershell
Set-ExecutionPolicy -Scope Process Bypass
```

## 4. Check, build, play

```powershell
.\tools\Check-Setup.ps1
```

This looks for the tools, the libraries and the game files, and says what to do about each problem.

```powershell
.\tools\Build-Plugin.ps1 -Check
```

This builds the library and the example game into `dist\`, then plays a scripted check. It ends with
`HOST passed=true`. The first build compiles the Bevy engine. With a single compile job it
took 46 minutes on the test computer; by default all processor cores are used, which is faster.

```powershell
.\dist\host.exe OptimusPrime
```

For your own mod, `Build-Plugin.ps1 -Release` makes the optimised library. Then go on with
[MODDING](MODDING.md).

## If something goes wrong

| Message | What to do |
|---|---|
| `Transformers.exe not found in ...` | set `TF_GAME_DIR` to the folder that holds the three files |
| `Unsupported Transformers.exe` | another build of the game; see "Is it the right version?" |
| `running scripts is disabled on this system` | `Set-ExecutionPolicy -Scope Process Bypass` in this window |
| `attempting to make an HTTP request, but --offline was specified`, or `no matching package` | `cargo fetch --locked` |
| `gcc`, `strip` or `objdump` is not recognised; `linker ... not found` | install WinLibs, put its `bin` folder on `PATH`, open a new window |
| `Cannot find path ... libtf_characters.dll.a` | the Microsoft toolchain is active; run the `rustup override` line above |
| `Less than 3 GiB physical or 4 GiB commit headroom` | close other programs |
| the computer runs out of memory while building | `$env:CARGO_BUILD_JOBS = 1` (or 2), then build again |
| `Another game/build process is active` | close the game, or wait for the other build |
| `unknown character` | names have no spaces: `OptimusPrime`, `BumbleBee`, `G1Megatron` |

## What is written to your disk

| Where | What | Safe to delete |
|---|---|---|
| `target\` | build files | yes |
| `dist\` | the library and the example game | yes |
| `private\` | pictures and reports from the test level; ignored by git | yes |
| `%TEMP%\transformers-characters\` | name indexes made from your game files (`TF_CACHE_DIR` moves it) | yes |

`private\` and the index folder come from your copy of the game: do not share them. The game's own folder
is never written to.
