# New sim engine, kajiya base

Date: 2026-12-19. Account: ubiquitousneutron, login pending. Name pending.
Focus: MSFS 2024 and 2020 Community content only. openESP stopped, untouched.

## Decision, Utku override

Kajiya-level renderer, verified not claimed. Vendor kajiya directly as the
renderer base, ash Vulkan, HLSL. Not Bevy plus wgpu. No half-baked ports:
copy-paste where licence allows, reimplement properly and fully where it
does not.

Consequence accepted: wgpu and Bevy donors become full shader ports into
kajiya HLSL, not plugins. That is more work and it is the price of the
kajiya pipeline: bindless, render graph, ray query AO, ReSTIR GI, TSR,
physically based bloom, HDR.

## Donors, exact use

| Donor | Licence | Use |
|---|---|---|
| EmbarkStudios/kajiya | MIT or Apache-2.0 | Vendor whole renderer, modify. Base RHI, render graph, bindless, RTAO, ReSTIR, TSR, bloom |
| fintelia/terra | Apache-2.0 | Vendor CDLOD, tile streaming, sphere mapping. Port wgpu passes to kajiya graph, keep algorithms whole |
| vmanucharyan/wgpu-ocean | WTFPL | Full FFT ocean shaders ported WGSL to HLSL, Phillips spectrum, butterfly, displacement, normals, foam. Then shore breaking, depth colour, location colour |
| evroon/bevy-volumetric-clouds | MIT | Full raymarch ported WGSL to HLSL, Worley-Perlin noise, phase function. Then weather field, temporal reprojection, multi-scattering |
| hanyangl5/horizon | MIT | Atmosphere LUT shaders ported GLSL to HLSL, Hillaire transmittance, multi-scattering, sky view, aerial perspective |
| Firestar99/nanite-at-home | MIT | Meshlet preprocessor vendored, culling compute ported to kajiya graph |
| wesfly/kestrel | GPL-3.0 | Read only, reimplement flight shell ideas. No paste unless whole sim goes GPL |
| Ralith/fuzzyblue | none | No copying. Horizon covers atmosphere |

Notices: vendor/<project>/ keeps upstream LICENSE, CREDITS.md records
upstream repo, commit, local changes. Apache NOTICE kept, changed files
marked.

## Architecture

```
sim core (Rust)
  msfs VFS: manifest, layout, modular cfg, glTF, KTX2, BGL, behavior XML
  systems: WASM host, HTML/JS displays, SimConnect server, flight model
  world state: weather, time, traffic, stands, spawn
renderer (kajiya vendored, ash)
  bindless scene, render graph, HDR, TSR, bloom, RTAO, ReSTIR GI
  atmosphere: horizon LUTs
  clouds: bevy-volumetric-clouds port, upgraded
  terrain: terra CDLOD, DEM and imagery tiles, airport flatten
  ocean: wgpu-ocean port, shore foam, depth and location colour
  geometry: nanite-at-home meshlets for terminals, photogrammetry, aircraft
  photogrammetry: 3D Tiles traversal reimplemented for ash, stream only
```

## Milestones, verified each

1. Kajiya vendored, builds, its own scene renders headless on llvmpipe,
   screenshot with luminance stats against kajiya reference images.
   This is the kajiya-level proof, measured.
2. MSFS glTF loader into kajiya scene: FBW exterior and VC, PBR, animations,
   stand spawn at a real airport. Screenshot stats, gear contact.
3. Atmosphere and clouds ported full, day and night renders vs real photos.
4. Terra CDLOD terrain with DEM and imagery, airport flatten, horizon.
5. Ocean port full, shore foam, Bahamas turquoise to deep blue renders.
6. Systems: WASM, HTML displays, SimConnect, cold and dark to takeoff.
7. Meshlets, photogrammetry, vegetation, weather, traffic.

## Blocker right now

Vendoring clone hit an execution-risk check on this VM and was stopped
before any build or run. No kajiya code was built, run, or verified yet.
Explicit go-ahead from Utku is needed to clone and build vendored kajiya
and the other donors on this machine. GitHub login for ubiquitousneutron
and project name are also still pending, so nothing is pushed.
