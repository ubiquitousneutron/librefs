Vendored from EmbarkStudios/kajiya at 9fdec0f074f9f822d395f9cfd041b58749e32303
MIT or Apache-2.0, licences kept in this tree.

Local changes:
- .cargo/config inline-threshold flag updated for current rustc
- hassle-rs 0.10 to 0.12, com-rs stdcall broke on Linux
- hello and bake link libstdc++ on Linux
- hello resolution 1280x720, car rotation stopped for screenshot
- demo meshes trimmed to 336_lrm and floor, dxcompiler dll/dynlib dropped
- asset-pipe exposes process_triangle_mesh with an output dir, so the
  librefs MSFS loader shares the pack and image pipeline
- DDS bake: DXT1, DXT5 and BC7 formats take sRGB from the material
  gamma, BC5S signed normal maps decode to unorm and recompress,
  and compressed maps carry a view component swizzle (GpuImage
  swizzle field, ImageViewDesc components, bindless view) so MSFS
  COMP occlusion/roughness/metallic lands in the shader channels
- Bezold-Brucke LUT shader writes RWTexture2D to match the 2D image
  view; RWTexture1D left the LUT garbage on llvmpipe and the display
  transform shifted the whole frame green/cyan
- RTX-off shading gets sky-cube IBL ambient and environment
  reflection in light_gbuffer instead of zero GI
- NO_RAY_CAST material flag: alpha-blend shells stay out of the
  BLAS through a filtered RT index list, GpuMesh index_offset
  points at it for the hit shader. MSFS livery and decal shells
  otherwise cast patchy shadows over the airframe
