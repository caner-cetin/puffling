# Look presets

`movement-capture` applies one of these to a capture before it draws the
overlay. `movement-capture --overlay` uses `clean.look` unless `--no-look`
or `--look <name|path>` says otherwise. The look is offline, so
`--from` re-encodes a saved capture with a different preset without
reopening the engine.

The default `clean.look` has no LUT. A `.cube` can be added with `lut` and
`lut_strength`. The free
[DAEDAL Film & Mono](https://daedal.art/resources/film-and-mono-pack/) and
[Clean Commercial](https://daedal.art/resources/clean-commercial-pack/)
packs are CC0 1.0 and work here. Film-stock LUTs can add a green or yellow
cast to Q3's already warm stone, so try one at 50 to 70 percent before
keeping it. The default stays parametric.

The file is `key = value`, one per line. `#` starts a comment. Unknown
keys and out-of-range values fail the render, so a typo does not pass
silently.

| Key | Range | Meaning |
|---|---|---|
| `exposure` | -4 to 4 | EV multiplier before the grade |
| `contrast` | 0.5 to 2 | 0.5 is flat, 1 is unchanged |
| `lift` | 0 to 0.2 | black level |
| `gain` | 0.5 to 1.5 | white level |
| `saturation` | 0 to 2 | 0 is greyscale |
| `lut` | path | optional 3D `.cube` LUT, relative to this file |
| `lut_strength` | 0 to 1 | blend between the grade and the LUT |
| `bloom` | 0 to 1 | final bloom add |
| `bloom_threshold` | 0 to 1 | luma below this does not bloom |
| `vignette` | 0 to 1 | corner darkening |
| `sharpen` | 0 to 2 | 3x3 unsharp mask on luma |
| `deband` | 0 to 2 | ordered dither in 8-bit code values |
| `grain` | 0 to 1 | animated luma noise |
| `seed` | 0 to 1000000 | grain pattern |

The order is bloom, grade, sharpen, vignette, dither and grain, then the
overlay. The overlay stays outside the grade so the timer and the orange
MOUSE band keep their colors.

`.cube` files use the standard header (`LUT_3D_SIZE`, optional
`DOMAIN_MIN`/`DOMAIN_MAX`) and red varying fastest. 1D `.cube` files are
not supported.

The shipped `clean.look` is deliberately restrained. At 1080x1920 60 the
capture defaults to MSAA 4 with no supersampling or 16-bit FBO; those two
are opt-in because they dropped the capture to 316 of 1140 frames.
