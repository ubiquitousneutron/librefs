# Physics and systems

Crate `librefs-physics`, no dependencies. Clean start for librefs,
openESP code is not reused, only the lessons: cfg values tuned for
the MSFS multi-surface model do not transfer literally to one rigid
body, and every interpretation factor below is in the code where it
applies.

## What is in

- MSFS 2020/2024 cfg parsing: flight_model.cfg and engines.cfg,
  sections, comma lists, `x:y` tables, modular merge key by key.
  Mass, inertia, wing geometry, lift table with stall break, ground
  effect table, drag coefficients, flap detent scalars and extension
  times, contact points, engine count and static thrust, all
  converted to SI. Body frame forward/right/down at the CG, world NED.
- Rigid body: quaternion attitude, angular velocity with gyroscopic
  term, semi-implicit integration at 240 Hz substeps.
- Aerodynamics: CL from the cfg alpha table plus flap delta and
  ground effect boost, drag polar with induced term, gear, flap and
  spoiler drag, side force, stability derivatives scaled by cfg
  effectiveness and stability scalars.
- Engines: spool lag, idle thrust floor, density and speed lapse,
  fuel burn feeding mass.
- Ground: spring damper gear with stiffness from cfg static
  compression and solved static load shares, tire friction in the
  wheel frame, nose wheel steering with speed fade, brakes and
  parking brake, scrape points for gear-up contact.
- Input: axis deadzone and expo mapping, Linux joystick reader
  (/dev/input/jsN) on a thread, buttons for brakes, gear, flaps.

## Proof

Scripted takeoff against the user installed FlyByWire A32NX cfg
(content stays outside the repo), 64 t, flaps 0.375:

```
aircraft: empty 42500 kg, max 79000 kg, wing 122.4 m2, span 35.8 m,
  engines 2 x 120636 N static, gear points 3, flap systems 3
t=  4.0 ias=    0 kt spool=0.44 thrust= 74 kN gear_load=628 kN
t= 14.0 ias=   45 kt spool=0.97 thrust=222 kN gear_load=594 kN
t= 24.1 ias=  105 kt thrust=222 kN gear_load=452 kN
t= 29.1 ias=  132 kt pitch=0.7 gear_load=277 kN
liftoff t=33.8s ias=150 kt
t= 39.1 ias=  153 kt alt= 242 ft vs=3096 fpm pitch=15.6 alpha=4.1
t= 54.1 ias=  158 kt alt=1075 ft vs=3492 fpm pitch=15.2 alpha=2.9
result: AIRBORNE alt=1422 ft vs=3560 fpm ias=158 kt fuel_burned=94 kg
```

Run it with:

```
cargo run -p librefs-physics --bin takeoff -- \
  --aircraft-dir <SimObjects folder> --mass-kg 64000
```

## Renderer integration

Branch `integration` merges this crate into the renderer main path.
`crates/librefs/src/flight.rs` owns one `FlightSession`: each rendered
frame it steps the flight model, writes the aircraft instance
transform into kajiya (`set_instance_transform`), and publishes an
`AnimState` with actuated gear and flap fractions plus elevator,
aileron, rudder, spoiler and steering demands. Physics NED and body
forward/right/down convert to the Y up renderer frame and the MSFS
glTF model axes (nose +Z, right wing -X, origin at the cfg datum, so
the model offset comes from the cfg CG position).

The `fly` bin is the main path: baked mesh (or split part rig with
`--anim`) in, chase camera, flat
ground quad baked through the same asset pipe until the terra track
lands, per second frame log with IAS, altitude, pitch and the
animation state, liftoff and result lines, nonzero exit if a scripted
departure does not get airborne. Scripted takeoff is the default and
shares `TakeoffPilot` with the headless proof above. `--joystick
/dev/input/js0` switches to manual flight: mapped axes, brake button,
gear toggle and flap detents on button edges. `--fixed-dt` with
`--time-scale` makes the sequence deterministic on slow renderers.

```
cargo run -p librefs --bin fly -- <cache-dir> <mesh-name> <kajiya-dir> \
  --aircraft-dir <SimObjects folder> --mass-kg 64000
cargo run -p librefs --bin fly -- <cache-dir> <mesh-name> <kajiya-dir> \
  --aircraft-dir <SimObjects folder> --joystick /dev/input/js0
```

Measured on llvmpipe with the FlyByWire A32NX LOD02 mesh baked
without the ground quad, 64 t, scripted, 960x540, fixed dt at 90x
time scale: liftoff t=34.5 s at 151 kt, gear animation fraction
1.00 to 0.00 through the climb, flaps held at 0.38, result
AIRBORNE at t=75 s, 2306 ft, 3603 fpm, 158 kt, exit 0. Frames and
the full log live outside the repo with the baked cache. The mesh
still carries its bind pose ground equipment and the known black
mottling; neither is physics.

## Gaps

- One lifting surface, no per-surface MSFS modern model, no
  propwash, no asymmetric thrust or engine failure yet.
- Stability derivatives are standard transport values scaled by cfg
  scalars, not read from the legacy moment coefficients, whose
  scaling is internal to MSFS.
- Flat ground elevation input only, terrain height function and
  runway slope come with the world track.
- No hydraulics or electrics here, those belong to the systems and
  WASM host track. Gear and flap actuation rates are modelled.
- Joystick is Linux only so far, mapping is fixed defaults, and it
  has not been tested on real hardware yet.
- Gear and flaps move visually when the aircraft is baked with
  `bake --split-anim` and flown with `fly --anim`: part instances
  follow `AnimState` fractions through keyframed node deltas.
  Elevator, aileron, rudder and spoiler fractions are published
  but their animations are not in the default split preset yet;
  `--split` can add them per model.
- Ground in `fly` is a flat quad, not a runway. Terrain, airport
  flatten and ground elevation come with the world track.
