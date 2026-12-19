# OSD fonts

## Betaflight's analog font (GPL-3.0)

`betaflight-default.mcm` is copied unmodified from Betaflight Configurator
(`resources/osd/2/default.mcm`, commit `3afbb0e`, GPL-3.0):
https://github.com/betaflight/betaflight-configurator

MAX7456 `.mcm` format: a `MAX7456` header line, then 256 glyphs × 64 lines.
Each line is one byte written as 8 binary digits. Each glyph is 12×18
pixels at 2 bits per pixel: `00` black, `10` white, `01`/`11`
transparent. Only the first 54 bytes of each glyph are pixels; the last
10 are padding. libfpv embeds the file and turns it into an RGBA atlas
at runtime (`src/client/osd/osd.cpp`). Split builds (`LIBFPV_SPLIT_PROCESS`)
don't embed it: it ships in a `libfpv-fonts` folder next to the library,
with this file and the GPL-3.0 text, and is read from there.

## libfpv's HD font (SIL OFL 1.1)

`libfpv-hd.osdfont` is the font libfpv draws HD canvases with (a quad
whose VTX preset is an HD system, 53 × 20 cells): white glyphs with a dark
shadow, anti-aliased, in Betaflight's 256-slot font map, at 24 × 36,
36 × 54 and 72 × 108 pixels. `tools/osdfont-hd/build.py` draws it (see
`tools/osdfont-hd/README.md`): the letters, digits and punctuation are
Barlow's (https://github.com/jpt/barlow, SIL OFL 1.1), the boot logo's
lettering Inter's (https://github.com/rsms/inter, SIL OFL 1.1), and every
symbol is drawn by the script. The font is licensed under the SIL Open
Font License 1.1 (`OFL.txt`); the script under MIT. It is embedded in every
build, split ones included.

Format: `LFPVOSD1`, a u32 size count, per size a u32 glyph width and
height, then one zstd frame holding, per size, its 16 × 16 glyph grid row
major, two bytes a pixel (luma, straight alpha).
