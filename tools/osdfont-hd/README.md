# libfpv HD OSD font

`build.py` draws the font libfpv uses for HD OSD canvases (53 × 20 cells)
and writes `assets/fonts/libfpv-hd.osdfont`, which the build embeds, and
`preview.png` (the atlas and a sample HD screen) beside itself.

```sh
uv run tools/osdfont-hd/build.py            # rebuild the font and the preview
uv run tools/osdfont-hd/build.py --check    # fail if the committed font is stale
uv run tools/osdfont-hd/build.py --barlow BarlowSemiCondensed-SemiBold.ttf --inter InterVariable.ttf   # offline
```

It needs only `uv`: the script lists its Python packages inline (skia,
fontTools, zstandard, numpy). Barlow Semi Condensed SemiBold comes from its repository's
1.422 tag and Inter from its 4.1 release, both checked against a pinned
SHA-256 and cached in `$XDG_CACHE_HOME/libfpv-osdfont` (or `~/.cache/libfpv-osdfont`).

## What it draws

Betaflight's 256-slot font map, at three sizes (24 × 36, 36 × 54 and 72 × 108
pixels a glyph, the last for 4K screens); libfpv picks the smallest one at
least about the screen's cell size, so glyphs are only ever scaled down a
little.

- **Letters, digits and punctuation**: Barlow Semi Condensed SemiBold, a
  DIN-like grotesk as HD goggles' lettering is, set as the goggles set
  theirs (capitals 19 units of the cell's 36, centred in it), white with a
  soft shadow cast down and to the right and a faint edge all round, as
  goggles draw theirs (its offset, softness and darkness matched to their
  recordings' edge profiles), so it reads over sky and ground.
- **Symbols** (signal bars, batteries, arrows, units, compass, throttle,
  timers...): drawn here as vector shapes after HD goggles' DVR
  recordings. What each symbol shows, its size and its place in the cell
  were measured off them (a 53 × 20 recording's digits stand as tall as
  ours, so its cells and ours match); the outlines are drawn here. Units
  are small (A and ALT about 8 units tall, centred; V a small italic v),
  the battery is nearly the cell's height, the satellite spans its two
  cells. The crosshair is four thin arms around a gap and a dot, about 30
  units across, so it is drawn whole over its three cells and cut into
  them (no edge where two cells meet); libfpv draws those glyphs half a
  row down on an even row count, so at its default place it is at the
  picture's centre.
  Only the slot numbers follow Betaflight's `osd_symbols.h`; no shape is
  taken from Betaflight's or any goggles' font. `verify_no_bf_match()` scales each drawn symbol down to
  12 × 18 and fails the build if one matches Betaflight's glyph for that
  slot.
- **The boot logo** (slots 0xA0 to 0xFF, 24 × 4 cells): "libfpv" in Inter
  (the libfpv website's typeface) over a line with a small crosshair.

Everything is drawn in cell units (24 × 36) and scaled per size, so both
sizes come from the same outlines, anti-aliased by skia.

## Licence

The font is under the SIL Open Font License 1.1
(`assets/fonts/OFL.txt`): Barlow's and Inter's outlines are OFL (neither
has a Reserved Font Name), and libfpv's symbols and logo are released
under the same terms. This script is MIT.

## File format

`LFPVOSD1`, a little-endian u32 size count, per size a u32 glyph width and
height, then one zstd frame holding, per size, its 16 × 16 glyph grid row
major (glyph `c` at column `c % 16`, row `c / 16`), two bytes a pixel:
luma and straight alpha. libfpv expands it into one RGBA atlas, each
glyph with a one-texel border copying its edge, the biggest size's grid on
the left and the others stacked beside it (`src/client/osd/osd.cpp`).
