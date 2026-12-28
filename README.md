# Stylized Nuclear Bomb Exterior 3D Model (C++17)

A zero-dependency, fast-loading C++17 procedural 3D generator and binary mesh loader for an iconic vintage teardrop aerial bomb exterior casing (museum display silhouette: sculpted fuselage, hazard stripes, bolted equatorial flange, nose collar & probe lugs, box-tail shroud, cruciform stabilizer fins, diagonal support struts, forged top suspension lugs, and bolted circular inspection hatches).

> Exterior artistic/visual 3D geometry only. No internal schematics or engineering data.

## Highlights

- **Fast & cache-friendly**: 32-byte aligned interleaved `Vertex` struct (`pos + normal + uv`), pre-allocated buffers, and indexed triangle meshes.
- **Sub-millisecond loading**: Custom contiguous `.nmb` (Nuclear Model Binary) format loads directly into memory in a single read with zero text parsing.
- **3 LOD levels**:
  - `LOD0` (High Detail): showcase / hero render mesh
  - `LOD1` (Medium): balanced real-time game mesh
  - `LOD2` (Low): lightweight distant/embedded mesh
- **Multi-format export**: Generates Wavefront `.obj` + `.mtl` (Blender, Maya, Unity, Unreal, Windows 3D Viewer), binary `.stl`, and `.nmb`.
- **Optional OpenGL viewer**: Lightweight interactive orbit viewer (`src/viewer_gl.cpp`) with wireframe toggle and live LOD switching.

## Quick Build & Run

### Using Make (Linux / macOS / MinGW)
```bash
make
make run
```

### Using CMake (Cross-Platform including Windows / MSVC)
```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./build/bomb_gen --lod 0 --all-lods --out assets --benchmark
```

### CLI Options
- `--lod <0|1|2>` — Select detail level (`0`=High, `1`=Medium, `2`=Low; default `0`)
- `--out <dir>` — Output directory (default `assets`)
- `--prefix <name>` — Base filename (default `bomb`)
- `--scale <float>` — Uniform scale multiplier (default `1.0`)
- `--all-lods` — Also export `.nmb` binary meshes for all three LODs
- `--benchmark` — Run 100-iteration `.nmb` load timing benchmark

### Optional Interactive OpenGL Viewer
Requires `GLFW3` and OpenGL headers:
```bash
# Ubuntu/Debian: sudo apt install libglfw3-dev libgl1-mesa-dev
make viewer
./bomb_viewer
```
Controls: left-drag to orbit, scroll to zoom, `W` wireframe, `1`/`2`/`3` LOD switch, `R` reset camera, `ESC` quit.

## Directory Layout

- `src/math3d.hpp` — Lightweight inline 3D vector math
- `src/mesh.hpp` — 32-byte `Vertex`, `Material`, `SubMesh`, `AABB`, and `Mesh` containers
- `src/bomb_model.hpp` / `src/bomb_model.cpp` — Procedural exterior geometry & material builder
- `src/exporters.hpp` — `.nmb` binary writer/loader, `.obj` + `.mtl` writer, and binary `.stl` writer
- `src/main.cpp` — CLI generator & load-speed benchmark
- `src/viewer_gl.cpp` — Optional interactive GLFW/OpenGL viewer
- `assets/` — Pre-generated `bomb_lod0.obj`, `bomb_lod0.mtl`, `bomb_lod0.stl`, `bomb_lod{0,1,2}.nmb`, and `preview.png`

## Using the `.nmb` Binary Loader in Your C++ Project

```cpp
#include "exporters.hpp"

nmb::Mesh mesh;
if (nmb::loadBinaryNmb("assets/bomb_lod0.nmb", mesh)) {
    // mesh.vertices  -> contiguous 32-byte Vertex array (ready for glBufferData)
    // mesh.indices   -> contiguous uint32_t index array
    // mesh.submeshes -> material draw ranges
}
```
