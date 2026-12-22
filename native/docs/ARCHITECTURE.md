# Trike Sim native engine

C++17 + OpenGL ES 3.0 weight-shift trike simulator. Target device: Moto G23 (Helio G85, Mali-G52 MC2, 4 GB, 720x1600, 60/90 Hz).

## Layers (enforced by CMake link dependencies)
`core` <- `world`, `sim/env` <- `sim/power` <- `sim/fdm`; `input`, `audio` (depend on core only); `render` reads world + fdm state;
`app` (class `Game`) ties everything together; `platform/host` (headless EGL runner) and `platform/android` (NativeActivity) call `Game`.

## Conventions
- SI units, radians, `double` in the simulation, `float` in render. Suffix a name with its unit when it is not SI (`iasKmh`).
- World frame NED (metres from the home airfield; Down negative = up). Body frame x forward, y right, z down.
- Render frame: camera-relative, x = East, y = Up, z = -North. Positions are reduced to camera-relative in double, then cast to float.
- Fixed simulation step 240 Hz; the simulation is deterministic (no wall clock, no `rand`, no libm-dependent branches in world generation).
- No allocation, locks or I/O in per-frame, per-step and audio-callback code.
- `tests/` is the contract. Tests are never edited to make them pass; if one looks wrong, report it.
- `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Werror`.
- Comments state sources (paper, manual) for physical constants; mark a guess `[low]`. Never cite a source that was not consulted.

## Mobile GPU budget (Medium tier)
<= 150 draws, <= 300k triangles, 720p with dynamic resolution, <= 11 ms GPU. Tile-based GPU rules: clear/invalidate attachments, no
mid-frame FBO switches back to a used target, opaque front to back, mediump where precision allows, no per-frame buffer orphaning stalls.
