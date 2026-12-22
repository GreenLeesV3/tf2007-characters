# Contributing

## The one hard rule

**Never post game content**, in code, issues, pull requests or attachments. That means:

* no files from the game: archives, the executable, models, textures, sounds, scripts
* nothing converted or extracted from them, and nothing from `private\` or the index folder
* no decompiled code

Describe what you found in your own words instead. No links to places that offer the game, either.

Changes for online play, or for getting around anti-cheat or copy protection, are not accepted.

## Reporting a problem

Say which character, which form, what you did, what happened and what the original does. Add the output of
`.\tools\Check-Setup.ps1`. If your copy of the game is not recognised, give the SHA-256 it shows, never the
file.

## Changing the code

* Rules belong in `tf-core`, with a test. Drawing and hosting belong in `tf-bevy`.
* Tests use made-up data, so they run without the game:

  ```powershell
  .\tools\Run.ps1 -Mode test
  ```

* Then try it with the game: `.\tools\Run.ps1 -Mode <scenario> -Character <name>`, for example `melee`,
  `climb`, `forms`, `shoot` or `flight`.
* `cargo run --offline --locked -p tf-tool -- list chars\jazz` lists the original's files; `validate` and
  `audit-assets` run the readers over all of them.
* Say how you know: measured in the original, or a guess. Mark guesses in the code as `[INFERRED]`.
* A change to the C interface needs the header, [CONTRACT](docs/CONTRACT.md) and the example updated
  together.

By contributing you agree that your work is offered under both licences, MIT and Apache 2.0.
