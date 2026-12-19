# Donor ports, stepwise

Order, each verified by render before the next:

1. kajiya vendored whole, hello scene headless llvmpipe, stats vs reference
2. FBW glTF through kajiya asset pipe, exterior and VC, stand spawn
3. horizon atmosphere LUTs, GLSL to HLSL, day and night vs photos
4. bevy-volumetric-clouds raymarch, WGSL to HLSL whole, weather field,
   temporal reprojection, multi-scattering, in-cloud rain hook
5. terra CDLOD vendored, wgpu passes to kajiya graph, DEM and imagery
   tiles, airport flatten, horizon
6. wgpu-ocean FFT whole, WGSL to HLSL, shore breaking foam, Jacobian
   foam, depth and location water colour
7. nanite-at-home meshlet preprocessor vendored, culling compute in graph
8. systems: WASM host, HTML displays, SimConnect, cold and dark to takeoff

GPL donors (kestrel) and no-licence donors (fuzzyblue) are read only and
reimplemented. Everything else is copied or vendored with notices kept.
