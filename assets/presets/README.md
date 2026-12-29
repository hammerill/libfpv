# Shipped presets

The drones (`quad/`, each a `.json` with an optional Betaflight
`.diff.txt`) and the components they are built from (`motor/`,
`propeller/`, `battery/`, `vtx/`, `camera/`) that libfpv writes into the
player's preset folder on first launch and after an update. Some of them
are exports of SimITL's own presets (https://github.com/AJ92/SimITL,
GPL-3.0); like the rest of libfpv's assets they are GPL-3.0.

libfpv compiles them into the library. Split builds
(`LIBFPV_SPLIT_PROCESS`) don't: they ship in a `libfpv-presets` folder next
to the library, with this file and the GPL-3.0 text, and are read from
there (`LIBFPV_SHIPPED_PRESET_DIR` points elsewhere).

## A propeller's `"sound"`

What a quad with this propeller sounds like, when it was measured on a real
one (`docs/DECISIONS.md`, D66). Without it the drone's generic sound plays.

| Key | What |
|---|---|
| `gain` | The whole sound's level (linear). |
| `rpm` | The rpm the levels below hold at. From twice this on, everything grows with the rpm squared. |
| `tones` | Up to 12: `order` (turns of the shaft, 1 to 24: 1 is an unbalanced prop, the blade count their beat), `level` (dB, rms), `rpmPower` (amplitude ~ rpm^this), `axial` (0..1, the share only sent along the rotors' axis). |
| `noise` | `rpmPower` and `axial` as above, and up to 6 `bands`: `hz`, `q` and `level` (dB per 1 Hz at the middle). |
