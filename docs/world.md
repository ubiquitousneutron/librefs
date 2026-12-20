# World track

Branch `world`. Donors vendored under `vendor/` with licence text and a
`VENDOR.md` per tree recording upstream commit and what was kept. The
port lives in `crates/librefs-world` and runs on CPU today with the same
math the GPU passes will use in the kajiya graph. That split is honest:
the algorithms and renders are real, the kajiya graph integration is
the next step, not done here.

## What is in

- Clouds, full port of bevy-volumetric-clouds: atlas and worley noise
  generation, density field, planet sphere ray setup, dual lobe
  Henyey-Greenstein phase, volumetric shadow march, Frostbite energy
  conserving integration, donor config defaults. Added: powder term,
  multi-scattering octaves, weather coverage field, temporal
  reprojection history, in-cloud density hook for rain and moisture.
- Atmosphere after horizon: Bruneton parameters, transmittance LUT
  256x64, multi-scattering approximation LUT, sky-view LUT, sun disk,
  aerial perspective segment transmittance.
- Terrain after terra: CDLOD quadtree selection by range, geomorph
  factor per node, patch meshes morphed toward the parent grid,
  airport flattening, land cover albedo. Height source is real
  elevation by default when tiles are loaded: `dem::DemTerrain`
  fetches terrarium tiles (AWS Open Data, SRTM based) into a disk
  cache, decodes them, samples bilinearly across tile seams in a
  local tangent plane, flattens airports to field elevation, and
  falls back to the procedural coast with bathymetry wherever no
  tile is loaded, so offline or missing tiles degrade instead of
  failing. Raw SRTM .hgt decoding with void fill is in the same
  module for local tile sets. Tests decode real fixture tiles: a
  terrarium tile west of Antalya (min -2 m, max 1984 m) and an SRTM
  crop around Antalya airport (centre sample 51 m).
- Ocean after wgpu-ocean: JONSWAP spectrum with directional spreading
  and swell, three FFT cascades (600 m, 150 m, 38 m), choppy
  displacement, normals, Jacobian foam. Added: shore foam from depth,
  breaking foam, water colour by place (deep ocean, Bahamas,
  Mediterranean, North Sea, lake) with depth absorption.
- Meshlets after nanite-at-home: clustering to at most 64 vertices and
  124 triangles, bounding sphere, normal cone, frustum and cone
  culling, LOD level by vertex clustering with error metric.

GPL and no-licence donors (kestrel, fuzzyblue) stay read only and
reimplemented, per docs/ports.md. Nothing from them is in this tree.

## Renders

`cargo run --release -p librefs-world --bin world-render -- docs/renders`
writes PPM files and stats.txt. PNG copies are committed. Real
terrain over Antalya with airport flatten:

```
cargo run --release -p librefs-world --bin world-render -- out \
  --dem 36.898,30.791,11 --airport LTAJ,36.898,30.791,54,2500
```

Tiles cache under ~/.cache/librefs/dem (`--cache` to move it,
`--offline` to use cache only). stats.txt reports tiles loaded,
fetched, cached, missing, and how many grid samples came from DEM
versus the procedural fallback.

- renders/combined.png: coast scene, all systems together
- renders/clouds.png: cloud layer over sky
- renders/atmosphere.png: noon, afternoon, sunset, dusk panels
- renders/ocean.png: five water places, shore foam at the left of each
- renders/terrain-cdlod.png: top down coast, node boundaries by level
- renders/meshlets.png: terrain patch coloured per meshlet

Measured stats are in renders/stats.txt from the last run.

## Known weak points

- Foreground terrain is a smooth plain. It needs imagery, vegetation
  and detail normal work. DEM elevation is real now, but at tile
  zoom 11 it is about 60 m per sample; approach detail wants zoom
  13 to 14 tiles near the field and imagery on top.
- Clouds read flat white at some angles. Ambient is still high and
  there is no cloud shadow on the ground yet.
- Ocean sparkle aliases at distance. Normal fade helps, mip cascades
  are the real fix.
- No kajiya graph passes yet. CPU renders verify the math only.
