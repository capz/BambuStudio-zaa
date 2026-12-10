# Wave overhangs (experimental)

Wave overhangs fill unsupported areas with successive, overlapping wave fronts
anchored to the layer below. The retained shell walls print after the waves.
Enable **Advanced → Quality → Wave overhangs (Experimental)** in the Process
settings. Existing profiles keep this feature disabled.

The starting settings match the reference implementation: Smart pattern, one
shell wall, 0.1 mm boundary overlap, 0.7 mm minimum width, 0.35 mm spacing,
0.4 mm line width, flow ratio 1, 2 mm/s printing, 40 mm/s travel and 100% fan.
Zero line spacing or width selects the corresponding overhang-flow default.
The shell count is capped to the local wall count. Wave generation requires
walls and is disabled in spiral mode and on the first object layer.

Both Classic and Arachne wall generators support waves. Ordinary bridges remain
preferred unless **Replace bridges with waves** is enabled. Areas without a
usable anchor retain their normal walls, infill and support. **Skip support
under waves** removes automatic support only beneath successfully filled wave
regions; painted support enforcers still apply. Normal, tree and organic
supports use the same coverage mask.

Wave paths retain their propagation order and direction through G-code export
and slicing caches. Wave speed and cooling also apply to retained shell paths
over the filled area. The wave flow multiplier applies only to wave material.

This feature is experimental. Large spans may warp, and suitable cooling, flow
and speed depend on the material and printer. Check the sliced preview and
validate a small physical print before using it on a larger model.

## Regression tests

Configure the normal build with `-DSLIC3R_BUILD_TESTS=ON`, then build and run the
focused target:

```sh
cmake --build build --target wave_overhang_tests
ctest --test-dir build -R '^wave_overhang_tests$' --output-on-failure
```

The focused target covers wave geometry and holes, both wall generators,
exported speed/flow/fan/travel behavior, and normal/tree/organic supports with
explicit enforcers. It can run independently of the older general test suites.

## Native app examples

The settings below were enabled, saved and reopened in the native application.
The preview shows layer 41 at 8.2 mm of a circular shelf: waves grow outward
from the supported central pillar before the outer shell walls print.

![Wave overhang settings](images/wave-overhangs-settings.png)

![First unsupported layer with wave paths](images/wave-overhangs-preview.png)

## Attribution

Ported from [stmcculloch/PrusaSlicer-WaveOverhangs](https://github.com/stmcculloch/PrusaSlicer-WaveOverhangs)
at revision `d9a72cde3a7506983958d259261844aef7a4e2d2`, retaining its AGPLv3-or-later
license headers. The source credits the wave propagation algorithm to
Andersons, Sanchez and Vaneker.
