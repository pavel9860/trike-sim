# Element checklist (status after this pass)

| Element | Now | Still weak |
|---|---|---|
| Controls | pose-independent relative rotation from the magnetometer-fused rotation vector, 1€ filter, flight recorder | not yet verified on the phone (needs a recorded flight) |
| Takeoff | steering capped by speed, tested with heavy input noise; neutral AoA 6° | root cause on phone unconfirmed |
| Engines | start / 2 ignitions / idle wander / 582 four-stroking / drop per circuit; climb 11 / 8 m/s | 582 limits from forums, not the manual |
| Wind | log profile, OU turbulence (σ from u*), hangar/village wakes, ridge lift, thermals under clouds | no wind shear/rotor from mountains |
| Clouds | LCL-based flat-base cumulus, streets along wind, shaded puffs | sprites, no volumetric light |
| Trees | clustered groves + hedgerows + riparian, 2 LODs instanced, far forest baked in ground texture | no billboards for >1 km |
| Terrain | island, beach, fields, hills, mountains, river, villages, roads | roads painted (no 3D), no lakes |
| Airfield | grass strip, apron, 3 arched + 1 gable hangars, clubhouse+tower, fuel, cars, 3 aircraft + 3 trikes, windsocks | no fences/lights |
| Trike | hidden LE/cross tubes, 1.5 m bar from bar ends to hang point, wires to bar ends, spats with winglets, wing swings on hang point | no photo comparison possible here |
| Panel | rounded dash, 6 gauges + compass bubble, IGN A/B + START switches (tap in cockpit) | gauge faces are generic |
| Sound | engine idle/start/rough, wind ∝ V, wire whistle, tyres | synthesized, not sampled |

## Native version (`native/`)
What the weak points above became. "Phone" = still to be confirmed on the Moto G23.

| Element | Native version | Still weak |
|---|---|---|
| Controls | gyro-based game rotation vector relative to a neutral pose, 1€ filter, no magnetometer | phone |
| Wind | ridge lift, lee sink and rotor turbulence, building and tree wakes, Dryden turbulence, Allen thermals | no wind-shear layers or fronts |
| Clouds | volumetric cumulus on the simulated thermals, cloud shadows, cirrus | flat grey inside, slightly soft in fast turns |
| Trees | meshes near, impostors to 4.5 km (about 1.1 million) | leaf sprays look coarse very close up |
| Terrain | 20 km map, eroded mountains, rivers, lakes, draped roads and bridges | field shapes follow a 20 m grid |
| Airfield | fences, runway lights, markers, tower, clubhouse, parked trikes and aircraft, windsocks | lights do not illuminate the ground |
| Panel | 9 instruments with lag and glass, compass, slip ball, ignition and start switches | small lettering at 720p |
| Sound | synthesised engine, propeller, wind, wires, tyres, stall buffet | phone; not sampled |
| Flight model | wing and carriage as two bodies, tuned to the Quik GT450 handbook | parameters marked [low] are estimates |
