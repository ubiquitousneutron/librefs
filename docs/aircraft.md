# Aircraft pipeline

Verified against the FlyByWire A32NX package (MSFS 2024 build) in
December 2026. Aircraft content is user installed and never
committed; bake reads it in place.

## Bake and view

```
bake <model.gltf> <cache-dir> [name] [--ground] [--ground-y Y]
     [--gear-down] [--pose name=0.8,...] [--hide PREFIX,...]
     [--split-anim] [--split driver=anim:scale:offset:reference,...]
     [--no-comp] [--white] [--no-normal] [--drop-blend]
     [--texture-dir <dir>]... [--stats-only]
view <cache-dir> <mesh> <kajiya-dir> [--mesh name]...
     [--camera x,y,z] [--look x,y,z] [--fov deg] [--res WxH]
     [--shading 0..5] [--sun x,y,z] [--sun-size N] [--ev shift]
     [--anim name.anim.json] [--gear 0..1] [--flaps 0..1]
```

Exterior LOD02 bakes to 159,952 vertices and 157,479 triangles with
ground equipment hidden. Interior LOD02 is 130,674 vertices and
150,746 triangles; interior LOD00 is 4.19M triangles with every
switch and circuit breaker animated. Model axes are x right wing
negative, y up, z toward the nose. The datum sits 2.70 m above the
ground with gear down, matching `static_cg_height` in
flight_model.cfg, so the stand ground quad goes at y -2.72.
Captain eyepoint in model space is about (0.55, 1.95, 11.05).

## Pose and animation

Bind pose is not a parked aircraft: main gear is down, nose gear is
up. Named glTF animations sample at normalized time over their key
range. Gear down is frame 160 of the 200 frame gear cycle, 0.8
normalized, from the behavior XML `ANIM_CODE` and `ANIM_LENGTH`.
`--gear-down` poses c_gear, l_gear and r_gear at 0.8. Flaps, slats,
spoilers, doors, control surfaces, reversers and fan rotation pose
the same way. Interior LOD00 carries roughly 700 animations for
switches, knobs and levers.

Ground equipment (cones, chocks, GPU and fuel hoses) hangs under
gear nodes with cancel transforms and is visibility gated by
behavior XML templates. Without that gating a gear pose swings it
metres off the airframe, so stand bakes hide it by node prefix:
`--hide CONE_,CHOCKS_,GROUND_,CH_`.

## Split animated parts

`bake --split-anim` splits the model into one baked mesh per
animated node instead of one posed mesh: body, each gear leg and
door node, each flap, slat and fairing segment. Vertices follow
their dominant joint to the deepest animated ancestor, so wheels
follow the gear leg above them. Geometry bakes at the reference
pose (gear down at 0.8 normalized, flaps up), ground equipment
hides by default, and `<name>.anim.json` beside the part meshes
carries keyframed delta transforms per part at driver values
0.0 to 1.0 in 0.1 steps. Drivers are the `AnimState` fields:
gear drives c_gear, l_gear and r_gear at scale 0.8, flaps drives
l/r_flap_percent_key and l/r_slat_percent_key at scale 1. Other
animations split the same way with `--split
driver=anim:scale:offset:reference`. Missing animations are
reported and produce no parts.

`view --anim <name>.anim.json --gear 0 --flaps 1` instances every
part at those fractions; `fly --anim` does the same per frame from
the flight model, so gear retracts and flaps travel as geometry
at cfg actuation rates. Part motion is rigid per node, exact for
rigidly weighted gear and flap geometry; skin weights blended
across a part boundary follow their dominant joint.

Skinned vertices are authored in model space. The mesh node
transform cancelled out of the blended joint matrix is the bind
transform, not the posed one; cancelling the posed transform breaks
parts whose mesh node is itself animated.

## Materials

MSFS COMP textures are occlusion, roughness, metallic. The bake
swizzles them so roughness and metallic land in the channels the
kajiya shader reads. Alpha-blend shells (livery, decals, metal
flaps) rasterize through alpha discard but carry the
`NO_RAY_CAST` material flag and stay out of the BLAS. As opaque ray
geometry they cast patchy shadows over the whole airframe, which
was the black mottling on the fuselage and wing. Isolation order
that proved it: RTX-off shading clean, diffuse GI grainy but
blotch free, raw shadow mask blotchy, dropping blend primitives
clean but livery gone, excluding blend from ray geometry clean
with livery kept.

VC display surfaces have no texture of their own. The material name
is the panel.cfg texture name and the gauge host paints it. Until
that host exists they bake as dark glass. Environment occluder and
invisible materials are skipped; glass below alpha 0.5 is skipped
because kajiya has no transparent pass yet.

## Systems and displays

`panel.rs` parses panel.cfg into surfaces: texture name, pixel
size, and gauges. A gauge is an HTML instrument under
`html_ui/Pages/VCockpit/Instruments/` or a WASM gauge routed
through `WasmInstrument.html?wasm_module=<file>&wasm_gauge=<name>`.
FBW has 16 painted surfaces (PFD, ND, ECAM, ISIS, clock, DCDU,
MCDU, FCU, RMP, ATC, RTPI, BAT, EFB) and three headless hosts:
systems, fbw, fadec and extra-backend WASM at 1x1, plus JS
SystemsHost and ExtrasHost pages. Terrain on ND is a WASM gauge
under the ND HTML.

Host order, each step verified before the next:

1. SimVar and LVar store with units, plus calculator code
   evaluation for behavior XML `ANIM_CODE` and `VISIBILITY_CODE`.
   This drives pose and visibility from live state instead of bake
   time constants, and it is the API both hosts share.
2. WASM gauge host. Modules import the MSFS gauge ABI:
   `aircraft_varget`, `get_named_variable_value`,
   `register_named_variable`, `execute_calculator_code`,
   `trigger_key_event`, SimConnect client data and events,
   `fsCommBus*`, and WASI basics. Exports are
   `<gauge>_gauge_callback` and `<gauge>_mouse_callback`. Run
   systems.wasm first; it has no rendering and its LVars are
   observable.
3. HTML gauge host. Instruments are Coherent GT pages using
   `SimVar.GetSimVarValue`, `SetSimVarValue`, fast registered
   vars, `RegisterViewListener` and `Coherent.call`/`on`. Each
   surface renders offscreen at its panel.cfg pixel size and the
   texture binds to the interior material of the same name. PFD
   first: one surface, no WASM dependency.
4. Behavior XML: templates, mouse rectangles and animation
   definitions from the interior and exterior model XML, mapping
   cockpit interaction to the same SimVar store.

Open gaps: no transparent pass for glass, no detail maps, no
day/night switch materials, wing flex is a hardcoded NodeAnimation
in the model XML, and display textures are not yet bound into the
bindless set.

Status on the systems branch: steps 1 to 3 have a first working
slice in `crates/systems`. The store converts units on read and
records unwritten reads; calculator code covers A/L reads and
writes, K/H events, if/els, registers and the usual math, and
behavior extraction turns ANIM_CODE into normalized pose and
VISIBILITY_CODE into a hide list. The WASM host (wasmtime)
defines every non-WASI import with the module's declared type and
dispatches by name: varget/varset, named variables, calculator
code, key events and fsCommBus are implemented, WASI preview1
basics are stubbed in host (fd_write captured, clock, random, no
filesystem), and anything else traps by name unless the probe is
run with `--stub`. Proven on a synthetic gauge compiled from
`crates/systems/gauge-fixture` and on a WAT gauge in tests; no
FBW systems.wasm was present on the VM to run. The HTML path
injects a SimVar bridge snapshot, renders one 768x768 PFD_L
surface (headless Chromium, or a node JS host plus SVG raster
where Chromium will not start), and binds the PNG to the
interior material of the same name through
`LoadOptions::display_textures`. Still open: SimConnect client
data, comm bus callbacks into gauges, live HTML updates instead
of a snapshot, Coherent framework surface FBW pages need, and
behavior templates and mouse rectangles.
