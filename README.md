# librefs

Flight simulator. MSFS 2024 focus, MSFS 2020 support.

Renderer base is kajiya vendored directly (ash, HLSL), verified against
its own reference scene before any quality claim. Donors: terra CDLOD,
wgpu-ocean FFT ocean with shore foam and place based water colour,
bevy-volumetric-clouds raymarch, horizon atmosphere LUTs,
nanite-at-home meshlets, rust-renderer and vk-graph algorithms.
Copy or vendor where licence allows with notices kept. GPL and
no-licence donors are reimplemented properly, not pasted.

MSFS content is user installed and never committed.
