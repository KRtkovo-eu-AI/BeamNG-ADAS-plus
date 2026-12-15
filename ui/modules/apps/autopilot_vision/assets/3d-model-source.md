The traffic model and ambient-occlusion shadow are from the repository requested
for Autopilot Vision integration:

- https://github.com/shliamin/JS-3D-Car
- `models/ferrari.glb`
- `models/ferrari_ao.png`

The local Three.js, GLTFLoader, Draco decoder, and WASM files are copied from the
same repository's `build/` and `js/libs/draco/gltf/` directories. `traffic3d.js`
loads and simplifies the GLB locally, then projects its live 3D mesh into the
app's Canvas2D layer. This avoids WebGL, which the BeamNG CEF runtime does not
provide; no CDN requests are used.
