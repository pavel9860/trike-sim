# Trike Sim

Android ultralight trike (weight-shift) flight simulator for phones. The phone's orientation is the control bar
(roll = wheel, pitch = push/pull bar, yaw = nosewheel). Two versions live here:

- **`native/` – current version.** C++17 and OpenGL ES 3, package `com.trikesim.app`, a 1.2 MB APK without assets:
  world, textures, meshes and sound are generated on the phone.
- `trike/` – the older WebView + Three.js version, package `com.example.trike` (described further down).

## Native version
Controls: throttle slider on the left, brake under it, look stick on the right. Buttons: ignition A/B, start, trim,
vibration, view, center (the current phone pose becomes neutral), pause. While paused the first four are restart,
engine (912/582), wind and time of day.

| Command | Result |
|---|---|
| `native/build_apk.sh` | `TrikeSimNative.apk` (needs `toolchain/` with JDK 17, SDK 34, NDK r27d, Gradle 8.7; CMake and Ninja) |
| `./install_native.sh` | installs it over USB |
| `native/run_tests.sh` | host build and all native tests |
| `native/build/trike_host --help` | headless runner: autopilot flights, screenshots, frame statistics |

Layers in `native/engine`: `core` (maths, RNG), `world` (procedural landscape), `sim/env` (atmosphere, wind, thermals),
`sim/power` (Rotax engines, propeller), `sim/fdm` (two-body flex-wing dynamics), `input`, `audio`, `render`, `app`
(game loop, replay log, scene). `native/platform` holds the Android shell and the host runner.
Conventions and budgets: `native/docs/ARCHITECTURE.md`; rendering features: `native/docs/render.md`.
The simulation is deterministic at 240 Hz: a flight replays bit for bit from its input log.

## WebView version
Throttle slider on the left edge, brake button under it, flaps slider on the right edge, look stick top-right. Rotax 912 / 582 engine models with ignition switches, start,
gearbox/3-blade prop and vibration (also on the phone's haptic motor). WebView + Three.js, Tuscany-style landscape.

### Layout
- `trike/app/src/main/assets/js/` – layers: `util`, `map` (terrain/river), `engine` (Rotax, gearbox, prop, vibration), `phys` (aero, flight step), `weather` (wind/turbulence/wakes/thermals), `control` (orientation to controls, slider logic), `instruments`
- `trike/app/src/main/assets/index.html` – rendering, audio, UI glue; `core.js` aggregates the layers
- `trike/app/src/main/java/` – WebView shell, sensors, haptics bridge
- `tests/` – `bash tests/all.sh` (node, no dependencies): unit, per-layer, autopilot flights and fuzz

### Build / install
Needs JDK 17, Android SDK (platform 34), Gradle 8.7. The scripts expect them in `toolchain/` (not in the repo):
`./build.sh` builds the debug APK, `./install.sh` installs it over USB (adb), `./pull_log.sh` fetches the flight recorder CSV.

### Physics notes
Point-mass flight model: lift/drag with stall, flaps, bar-commanded angle of attack, power-pitch coupling, pitch damping,
roll lag, coordinated turns, density altitude, ground effect, grass rolling resistance, wind with log profile, OU turbulence,
obstacle wakes, ridge lift and cloud thermals. Max L/D about 9 at 81 km/h; stall about 64 km/h; vertical-speed targets 11 m/s (912) and 8 m/s (582).
