# Trike Sim

Android ultralight trike (weight-shift) flight simulator for phones. The phone's orientation is the control wheel
(roll = wheel, pitch = push/pull bar, yaw = nosewheel); throttle slider on the left edge, brake button under it,
flaps slider on the right edge, look stick top-right. Rotax 912 / 582 engine models with ignition switches, start,
gearbox/3-blade prop and vibration (also on the phone's haptic motor). WebView + Three.js, Tuscany-style landscape.

## Layout
- `trike/app/src/main/assets/js/` – layers: `util`, `map` (terrain/river), `engine` (Rotax, gearbox, prop, vibration), `phys` (aero, flight step), `weather` (wind/turbulence/wakes/thermals), `control` (orientation to controls, slider logic), `instruments`
- `trike/app/src/main/assets/index.html` – rendering, audio, UI glue; `core.js` aggregates the layers
- `trike/app/src/main/java/` – WebView shell, sensors, haptics bridge
- `tests/` – `bash tests/all.sh` (node, no dependencies): unit, per-layer, autopilot flights and fuzz

## Build / install
Needs JDK 17, Android SDK (platform 34), Gradle 8.7. The scripts expect them in `toolchain/` (not in the repo):
`./build.sh` builds the debug APK, `./install.sh` installs it over USB (adb), `./pull_log.sh` fetches the flight recorder CSV.

## Physics notes
Point-mass flight model: lift/drag with stall, flaps, bar-commanded angle of attack, power-pitch coupling, pitch damping,
roll lag, coordinated turns, density altitude, ground effect, grass rolling resistance, wind with log profile, OU turbulence,
obstacle wakes, ridge lift and cloud thermals. Max L/D about 9 at 81 km/h; stall about 64 km/h; vertical-speed targets 11 m/s (912) and 8 m/s (582).
