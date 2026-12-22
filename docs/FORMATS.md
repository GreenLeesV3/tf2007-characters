# File formats

What the project knows about the original's files, in our own words. Everything was measured on one build
of the PC game (see [INSTALL.md](INSTALL.md)). The readers are in `tf-formats`, and addresses in the text
name the place in that executable where a rule was found. The files themselves, extracted data and
decompiler output are not published. This is not a claim of a legal clean-room process. Remarks about what
is "not yet" done describe the time of the measurement; [STATUS.md](STATUS.md) has the present state.

## DAT [Observed: full local corpus]

Header: signed little-endian 32-bit table locator, unsigned table byte length. A negative
locator is negated and multiplied by 256. The table ends exactly at EOF. Type is -2.
After type and file count, each 16-byte record contains sector, stored length, decoded length,
and packed flags. Position = sector * 256 + packed high byte; the low 24 bits are storage flags.
The observed flags are 0 (raw) and 2 (chunked LZ2K).

Next is node count, then 8-byte nodes (signed i16 next, signed i16 backlink, signed i32 name
offset), followed by string-pool size, pool, one u32 filename hash per file, and eight zero bytes.
Walk nodes in order. A nonzero backlink restores the saved prefix for that earlier node; save
the current prefix before adding the node name. Positive next denotes a directory; otherwise
emit a file. Hash uppercase ASCII backslash paths with seed 0x811c9dc5, XOR byte, wrapping multiply
by 0x199933. Names map to file records by hash, never by position.

Measured corpus: Hi 188 entries, Lo 6010. All names form a bijection with table hashes.
Every payload range is bounded before the table. Exact table bytes consumed, no unknown trailer.

## LZ2K [Observed: full local corpus decode]

Each chunk has magic LZ2K, u32 decoded size, u32 stored size, then stored bytes. Equal sizes
are copied. Other chunks use MSB-first LH5-style canonical Huffman blocks: 16-bit token count,
19-symbol pre-tree, 510-symbol literal/length tree, 14-symbol distance tree. Literals <256;
match length = symbol - 253. Distance symbol 0 means 1; other symbols p mean
1 + 2^(p-1) + (p-1 extra bits). History is local to a chunk; copies overlap.
The parser rejects out-of-history matches, invalid trees, truncation, output overflow,
unused block tokens, whole trailing bytes, and nonzero bit padding.

Full archive regression: 6198/6198 entries, 2,772,945,345 decoded bytes, zero errors.
This proves storage decoding invariants, not correct model interpretation or rendering.

## NU20 character assets [Observed: full Rust corpus audit]

The PC GHG layout stores texture and geometry payloads before NU20 version-1 metadata.
The reader validates chunk extents, texture descriptors, DDS spans, layers, draw assignments,
materials, vertex/index buffers and bone hierarchy. Logical cubemap slots and empty shared
texture references are retained, not treated as independent DDS files. Shared DDS identities
are resolved locally with explicit source priority and an error for conflicting equal-priority data.

Bone parents are unsigned bytes, with 255 denoting a root. Rigid vertices are bone-local;
skinned vertices use model bind space and eight-entry mesh palettes. Observed skin records
have three active byte weights summing to 255. Supported measured vertex formats are
0x109, 0x909, 0x929, 0x1109, 0x28109, 0x28909 and 0x28929. Unsupported formats fail explicitly.
Measured unskinned shared draws retain model-space positions and empty skin channels.
The lab mirrors model Z and triangle winding for Bevy, validates non-TRS bind handling,
and reports missing material textures. Original shader and visibility semantics remain separate work.

Audit: all 324 physical GHG entries, 19,598 draw meshes, 3,760,567 triangles and 12,900 bones;
zero structural errors. These totals include both archives and repeated draw assignments.

Native material decoding establishes independent two-bit U/V address modes: repeat, clamp,
mirror and border. The normal mesh shader passes UVs through unchanged. All 4,507 material
records in the complete 324-file audit use repeat on both axes. The preview honors these
modes with per-image sampler variants; unverified border-color semantics fail explicitly.
This matters because many source UVs use negative V coordinates. Clamping sampled only an
edge row and incorrectly made painted characters dark. Texture orientation is not repaired
with an invented V flip. Filtering, lighting, alpha, normal maps and effects are not yet native parity.

The render-state reader retains independent blend, alpha-test, reference, depth and
culling fields. The preview maps observed opaque, straight-alpha and additive blending.
The Hi Blackout rotor uses straight-alpha blending, two-sided rendering and no depth
writes. Combined blend/test and other depth/culling combinations remain reported limits.

A full decoded-file scan found only references to thirteen missing image identities.
Native fixup uses an embedded opaque-black 32x32 DXT1 DDS. The source layer locates that
payload by content fingerprint in the verified executable; no game image is embedded
in this repository. Exact shared registration-order emulation remains open.

The physical model audit also validates 1,043 POI records and 1,076 logical slots,
including 33 explicitly absent slots. Logical IDs remap to records, each carrying a
local matrix and optional bone owner. The animated locator is bone-world times local,
or local alone when unowned. Absent slots fail lookup explicitly.

## AN3 animation [Observed: full Rust scalar audit]

ANI4 and relocation-wrapped ANI5 are decoded into nine scalar channels per node. The reader
checks relocation records, constant tables, quantized curves, dimensions, flags and padding.
Scalar decoding does not establish rotation composition, layer events, inverse-scale
compensation or complete animation-controller behavior.
Audit: all 2,029 AN3 entries, 47,872 stored frames and 20,067,777 scalar samples; zero errors.

Bounded native analysis established the normal timeline mapping. For zero-based original
frame f, stored position is clamp((f - start) * (N - 1) / (O - 1), 0, N - 1), where N is
stored count and O original count; N=1 samples zero. The native wrapper uses one-based frames.
Ordinary forward cycles preserve the endpoint, wrapping only beyond O + start and subtracting
O + start - 1. The core implements this ordinary branch; other cycle and movement-driven modes
are not claimed. The playback timestep's full producer remains untraced.

Full affine evaluation preserves record-matrix multiplication, translation insertion,
parent scale ledgers, reciprocal-scale compensation, zero-scale handling and identity
tails for clips with fewer nodes than their rig. Rotation now quantizes radians to native
integer angle units, indexes the reconstructed 32,768-entry sine table and preserves the
measured matrix operation ordering. The table matched the original initializer bit-for-bit
in the local emulator. Full hierarchy comparison still needs the original matrix-multiply
dependency and actor callbacks; a rotation-leaf comparison is not a hierarchy parity claim.

Each track has a control byte following the kind table. Bit zero suppresses interpolation
between stored frames. All 863,946 bytes in the 2,029-file census were zero, but the parser
now represents and honors that native control, with a synthetic nonzero case.

Scalar blend occurs before hierarchy composition: absent incoming translation/rotation
fade toward zero, absent scale toward one, flags OR, and rotations take a wrapped integer-angle
difference only beyond strict +/-pi. Current-context initialization separately fills absent
translation/rotation with zero and scale with one. These are portable core operations; the
complete actor activation/locking/crossfade controller remains separate.

The playground supports the measured equal-priority, unlocked idle/walk/run activation
subset. Both clocks advance; the incoming weight increments by dt/duration with one final
float store, and reaching one promotes the incoming record. Requesting the current walk/run
during a blend swaps the records and complements weight. A third target retains current,
replaces incoming at frame zero and reuses min(weight,1-weight). Idle requests do not use
the reversible flag. Matching NEXTANIM, locks, priorities and shortened-clip contexts are
reported as unsupported; they retain the earlier direct-play lab behavior.

TRACKROOT is inherited from the current parser default when an entry is created. Ordinary
root displacement uses previous minus current raw root samples, with reset on changed
animation identity or decreased frame. Current/incoming histories are independent. The
controller basis includes source scale once; world Y is discarded before blending the two
deltas. Rendering separately clears first-node local translation before children compose,
using CURRENT entry TRACKROOT for that callback. The playground connects this only to its
ordinary grounded locomotion subset; complete state flags, collisions and native input
mapping remain outside that claim.

Ordered config parsing retains groups, entries, RATE, HOLD, layer windows and all other
commands. ENDANIMGROUP implicitly closes an active entry. A name-only ANIMENTRY creates
an event-only entry without a loaded clip. Both native rules are required by Jazz and
Ratchet source data. This is not a complete script interpreter.

## AI2 path networks [Observed: full Rust audit of the 9 shipped files]

`levels\<AI2PATH>\ai\<scene>.ai2`, loader 0x549d20 -> 0x53f430, little-endian, versions 18-19 shipped.
Per network: 16-byte name, node count (u8), link count (u16), links (node a/b, two direction-flag
words, yaw word, type mask, cost, length), nodes (name, position, radius, vertical band, link list),
an N x N next-hop table (entry = index into the node's link list, 0xff = none), zones (none shipped).
Then network groups, areas, locators and locator sets (all 0 shipped) and the creature spawn
records (undecoded tail). `tf_formats::ai2`; `tf-tool ai2-audit` parses all 9 files, validates every
next hop (it indexes the node's own links and leads along a link touching it; diagonal 0xff) and
asserts the census counts (networks / nodes / links / unreachable pairs) per file.

## Public format references

- [TT extractor format reference](https://github.com/linterniGamer/Tt-Games-quickbms-scripts/blob/main/files/ttgames.bms)
- [TTGames Explorer Rebirth DAT reader](https://github.com/AcK77/TTGames-Explorer-Rebirth/blob/main/src/TTGamesExplorerRebirthLib/Formats/DAT/DATArchive.cs)
- [OpenSagaDev LZ2K implementation and MIT license](https://github.com/opensagadev/nudat)
- [TTGames Workshop classic PC format research](https://github.com/Loomirr/TTGames-Workshop/tree/main/formats/classic-pc)

External implementations are format references. No game data or third-party tool binaries
are embedded in the project. Corpus validation is against this installation only.
