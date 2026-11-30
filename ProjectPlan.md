# Conformal Earth Engine: Architecture & Implementation Plan

## 1. Executive Summary & System Composition

The **Conformal Earth Engine** simulates planetary physics, atmospheric circulation, and Age of Discovery naval navigation on a singularity-free spherical grid using **conformal geometry**. 

To deploy directly via a static `index.html` on **GitHub Pages** while retaining native-grade numerical performance, the engine uses a **Hybrid C++20 / WebAssembly (Wasm) + WebGL2 / JavaScript** architecture:

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ GitHub Pages Static Bundle (gh-pages branch)                            │
│                                                                         │
│  ┌──────────────────────┐    Zero-Copy TypedArray  ┌─────────────────┐  │
│  │  Frontend (JS/HTML)  │◄───Memory Views─────────►│ Core Engine     │  │
│  │  - index.html        │                          │ (C++20 -> Wasm) │  │
│  │  - WebGL2 Shaders    │    JSON Config /         │ - Conformal Atlas│  │
│  │  - Möbius Camera     │───►State Serialization──►│ - SWE Atmosphere │  │
│  │  - Ship/Wind HUD     │                          │ - SDF/SH Codec  │  │
│  └──────────────────────┘                          └────────┬────────┘  │
│                                                             │ fetch()   │
│                                                    ┌────────▼────────┐  │
│                                                    │ Binary Assets   │  │
│                                                    │ - coastline.bin │  │
│                                                    │ - topo_sh.json  │  │
│                                                    └─────────────────┘  │
└─────────────────────────────────────────────────────────────────────────┘
```

### Subsystem Breakdown
1. **Topological Atlas & Metric Layer (C++):** Represents $S^2$ as a **6-face Conformal Cubed-Sphere** (Rančić/McGregor analytic mapping). Eliminates polar singularities and provides an isotropic metric tensor $g_{ij} = \lambda^2(u, v)\delta_{ij}$.
2. **Domain Physics Layer (C++):** Solves the Spherical Shallow Water Equations (SWE) and thermal forcing on the 2D charts using precomputed conformal scale factors $\lambda(u, v)$ and ghost-cell halo exchanges across cube edges.
3. **Data Compression Layer (Offline CLI + C++ Runtime):** Combines **Quadtree-culled Narrow-Band Signed Distance Fields (SDF)** for high-resolution coastlines with **Spherical Harmonic (SH)** expansion + wavelet residuals for planetary topography/bathymetry.
4. **Interactive Rendering & Gameplay Layer (WebGL2 + JS):** Renders real-time conformal navigation charts via **Möbius transformations** on stereographic coordinates, simulates Age of Discovery wind-driven sailing, and mounts Wasm memory buffers directly as GPU textures.

---

## 2. Mathematical & Algorithmic Foundations

### A. Conformal Cubed-Sphere Atlas
Each of the 6 cube faces $(u, v) \in [-1, 1]^2$ maps conformally onto $S^2$:
* **Analytic Mapping:** Complex face coordinates $z = u + iv$ are transformed via a truncated Schwarz–Christoffel power series $w = f(z)$ that removes the $120^\circ$ corner singularities of gnomonic projection, followed by inverse stereographic projection onto $S^2$.
* **Simplified Differential Operators:** Because $g_{ij} = \lambda^2 \delta_{ij}$, spherical PDE operators reduce to scaled 2D Cartesian operators:
  * **Gradient:** $\nabla_{S^2} f = \frac{1}{\lambda} \nabla_{\mathbb{R}^2} f$
  * **Divergence:** $\nabla_{S^2} \cdot \mathbf{V} = \frac{1}{\lambda^2} \nabla_{\mathbb{R}^2} \cdot (\lambda \mathbf{V})$
  * **Laplacian:** $\Delta_{S^2} f = \frac{1}{\lambda^2} \Delta_{\mathbb{R}^2} f$
* **Halo Exchange:** Each face is padded with $k$ ghost cells. At each timestep, boundary values are interpolated from adjacent faces and vector fields $(u_{\text{wind}}, v_{\text{wind}})$ are rotated by the local Jacobian transition angle $\alpha(s)$ along the seam.

### B. Dynamic Local Charts via Möbius Transformations
For Age of Discovery navigation, any local sea chart centered at complex stereographic coordinate $z_0 \in \mathbb{C}$ with heading angle $\theta$ and zoom $s$ is generated in real time on the GPU via:
$$M(z) = \frac{e^{i\theta}}{s} \frac{z - z_0}{1 + \bar{z}_0 z}$$
Because compositions of conformal maps are strictly conformal, compass bearings (rhumb lines) and local coastline angles remain distortion-free anywhere on the globe, including across cube seams and poles.

### C. Earth Land–Ocean & Elevation Compression
1. **Quadtree-Culled Narrow-Band SDF (`coastline_sdf.bin`):** Pure ocean (~71% of Earth) and deep interior land nodes are pruned at coarse quadtree levels. Only tiles intersecting coastlines store quantized `int16_t` signed distance values.
2. **Spherical Harmonics (`topo_sh_l128.json`):** Global elevation is projected onto Spherical Harmonics $Y_l^m$ ($L \le 128$), yielding an infinitely differentiable heightfield for atmospheric orographic drag in <300 KB.

---

## 3. Repository Folder Structure

```text
conformal-earth-engine/
├── .github/
│   └── workflows/
│       └── deploy.yml            # CI/CD: Compiles C++ to Wasm & deploys to GitHub Pages
├── CMakeLists.txt                # Master CMake config (Native CLI & Emscripten Wasm)
├── core/                         # C++20 Physics, Codec & Conformal Geometry Engine
│   ├── include/
│   │   ├── atlas/
│   │   │   ├── ConformalCube.hpp # Analytic Rančić mapping & lambda scale factors
│   │   │   └── HaloExchange.hpp  # Ghost-cell interpolation & Jacobian vector rotation
│   │   ├── physics/
│   │   │   └── ShallowWater.hpp  # Atmospheric circulation solver (SWE + Coriolis)
│   │   ├── codec/
│   │   │   ├── QuadtreeSDF.hpp   # Sparse coastline SDF decompressor
│   │   │   └── SphericalHarm.hpp # Spectral elevation reconstructor
│   │   └── EngineAPI.hpp         # C-ABI / Embind exports for JS & JSON state I/O
│   └── src/
│       ├── ConformalCube.cpp
│       ├── HaloExchange.cpp
│       ├── ShallowWater.cpp
│       ├── QuadtreeSDF.cpp
│       ├── SphericalHarm.cpp
│       ├── EngineAPI.cpp
│       └── wasm_bindings.cpp     # Emscripten embind & typed_memory_view exports
├── tools/                        # Offline Asset Compression Tools (Native C++/Python)
│   └── build_earth_assets.cpp    # Converts DEM/GeoTIFF -> compressed .bin & .json
├── web/                          # Frontend Runner & Shaders
│   ├── index.html                # Entry point for GitHub Pages
│   ├── css/
│   │   └── style.css             # Nautical HUD & simulation controls
│   ├── js/
│   │   ├── main.js               # Initializes Wasm module, fetches assets, runs loop
│   │   ├── MobiusCamera.js       # Interactive local conformal chart math
│   │   └── WebGLRenderer.js      # Uploads C++ TypedArrays to GPU textures & renders
│   └── shaders/
│       ├── chart.vert            # Fullscreen quad vertex shader
│       └── conformal_map.frag    # Stereographic + Möbius + SDF coastline fragment shader
├── assets/                       # Pre-compressed Earth data
│   ├── config/
│   │   └── earth_params.json     # Planetary constants, physics tuning & scenarios
│   └── compressed/
│       ├── coastline_sdf.bin     # Quadtree-culled 16-bit narrow-band SDF tiles
│       └── topo_sh_l128.json     # Spherical harmonic coefficients (L=128)
└── tests/                        # Native C++ unit tests
    └── test_conformality.cpp     # Verifies metric isotropy & seam conservation
```

---

## 4. Core Data Structures

### A. C++ Engine Memory Layout (`ConformalCube.hpp`)
Designed as Structure-of-Arrays (SoA) with contiguous linear memory so JavaScript can mount `Float32Array` views directly without copying:

```cpp
#pragma once
#include <vector>
#include <cstdint>

struct ChartFace {
    int face_id;                  // 0..5 (+X, -X, +Y, -Y, +Z, -Z)
    int N;                        // Interior resolution per axis (e.g., 256)
    int halo;                     // Ghost cell width (e.g., 2)
    int stride;                   // N + 2 * halo

    // Precomputed Metric & Static Planetary Fields (size: stride * stride)
    std::vector<float> lambda;    // Conformal scale factor λ(u,v)
    std::vector<float> dln_du;    // ∂(ln λ)/∂u for metric advection terms
    std::vector<float> dln_dv;    // ∂(ln λ)/∂v
    std::vector<float> coriolis;  // f = 2Ω sin(φ)
    std::vector<float> topo_h;    // Reconstructed surface elevation (meters)
    std::vector<float> sdf_coast; // Decompressed signed distance to coastline

    // Prognostic Atmospheric State (Double-buffered for RK3 time-stepping)
    std::vector<float> u_wind;    // Local chart u-velocity (m/s)
    std::vector<float> v_wind;    // Local chart v-velocity (m/s)
    std::vector<float> geopot;    // Geopotential height Φ = gh
    std::vector<float> temp;      // Potential temperature θ
};

struct EdgeNeighbor {
    int target_face;              // Adjacent cube face ID (0..5)
    int edge_rotation;            // 0, 1, 2, 3 (multiples of 90° between chart axes)
    std::vector<float> rot_cos;   // Precomputed Jacobian rotation cos(α) along seam
    std::vector<float> rot_sin;   // Precomputed Jacobian rotation sin(α) along seam
};
```

### B. JSON Configuration & Scenario Schema (`assets/config/earth_params.json`)
```json
{
  "planet": {
    "name": "Earth_1520",
    "radius_m": 6371000.0,
    "omega_rad_s": 7.292115e-5,
    "gravity_m_s2": 9.80665,
    "grid_resolution_per_face": 256
  },
  "atmosphere": {
    "dt_seconds": 180.0,
    "solar_forcing_watts": 1361.0,
    "axial_tilt_deg": 23.44,
    "drag_coeff_land": 0.004,
    "drag_coeff_ocean": 0.0012
  },
  "discovery_scenarios": [
    {
      "id": "magellan_strait",
      "title": "Strait of Magellan Passage (1520)",
      "start_lat_lon": [-52.3, -68.4],
      "target_lat_lon": [-52.7, -74.8],
      "initial_zoom": 4.5
    },
    {
      "id": "cape_good_hope",
      "title": "Rounding the Cape of Good Hope (1488)",
      "start_lat_lon": [-33.9, 18.4],
      "target_lat_lon": [-34.8, 20.0],
      "initial_zoom": 3.8
    }
  ]
}
```

### C. Compressed Coastline Binary Format (`assets/compressed/coastline_sdf.bin`)
```text
[Header: 32 bytes]
  - magic[4]          : "CSDF"
  - version           : uint32_t (1)
  - face_count        : uint32_t (6)
  - max_depth         : uint32_t (e.g., 5)
  - tile_size         : uint32_t (e.g., 32)
  - total_leaf_tiles  : uint32_t
  - sdf_band_meters   : float
  - reserved          : uint32_t

[Quadtree Tile Directory: total_leaf_tiles * 12 bytes]
  - face_id           : uint8_t
  - quad_level        : uint8_t
  - reserved          : uint16_t
  - morton_code       : uint32_t
  - data_offset       : uint32_t

[Payload: Compressed Boundary Tiles]
  - Array of int16_t quantized SDF values (tile_size * tile_size per leaf)
```

---

## 5. Build & Compilation Pipeline (CMake + Emscripten)

### A. Master `CMakeLists.txt`
```cmake
cmake_minimum_required(VERSION 3.20)
project(ConformalEarthEngine CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

file(GLOB_RECURSE CORE_SOURCES "core/src/*.cpp")
include_directories(core/include)

if(EMSCRIPTEN)
    add_executable(engine ${CORE_SOURCES})
    set_target_properties(engine PROPERTIES
        OUTPUT_NAME "engine"
        SUFFIX ".js"
    )
    target_compile_options(engine PRIVATE -O3 -msimd128)
    target_link_options(engine PRIVATE
        -O3
        -msimd128
        --bind
        -sALLOW_MEMORY_GROWTH=1
        -sMODULARIZE=1
        -sEXPORT_NAME="createConformalEngine"
        -sENVIRONMENT=web
    )
else()
    # Native desktop build for unit testing & offline asset generation
    add_library(conformal_core STATIC ${CORE_SOURCES})
    
    add_executable(build_assets tools/build_earth_assets.cpp)
    target_link_libraries(build_assets conformal_core)

    enable_testing()
    add_executable(test_conformality tests/test_conformality.cpp)
    target_link_libraries(test_conformality conformal_core)
    add_test(NAME ConformalityTests COMMAND test_conformality)
endif()
```

### B. C++/JavaScript Interop (`core/src/wasm_bindings.cpp`)
```cpp
#include <emscripten/bind.h>
#include <emscripten/val.h>
#include "EngineAPI.hpp"

using namespace emscripten;

val getFaceFieldView(ConformalEngine& eng, int face_id, const std::string& field) {
    const auto& data = eng.getFaceField(face_id, field);
    return val(typed_memory_view(data.size(), data.data()));
}

EMSCRIPTEN_BINDINGS(ConformalEarth) {
    class_<ConformalEngine>("ConformalEngine")
        .constructor<int>()
        .function("loadConfigJSON", &ConformalEngine::loadConfigJSON)
        .function("loadCompressedSDF", &ConformalEngine::loadCompressedSDF)
        .function("loadTopographySH", &ConformalEngine::loadTopographySH)
        .function("stepSimulation", &ConformalEngine::stepSimulation)
        .function("sampleShipEnvironment", &ConformalEngine::sampleShipEnvironment)
        .function("getFaceFieldView", &getFaceFieldView);
}
```

### C. Local Build Commands
* **Native Build (Testing & Asset Generation):**
  ```bash
  cmake -B build_native -DCMAKE_BUILD_TYPE=Release
  cmake --build build_native --parallel
  ctest --test-dir build_native
  ```
* **WebAssembly Build (Browser Runner):**
  ```bash
  emcmake cmake -B build_wasm -DCMAKE_BUILD_TYPE=Release
  cmake --build build_wasm --parallel
  ```

---

## 6. Interactive Browser Pipeline (`index.html` + WebGL2)

1. **Bootstrap (`web/js/main.js`):**
   * Instantiates the Wasm module via `const Module = await createConformalEngine();`.
   * Fetches `./assets/config/earth_params.json`, `./assets/compressed/topo_sh_l128.json`, and `./assets/compressed/coastline_sdf.bin` in parallel using relative URLs.
   * Allocates Wasm heap memory (`Module._malloc`), copies the binary buffer, and invokes `engine.loadCompressedSDF(...)`.
2. **Zero-Copy Texture Streaming (`web/js/WebGLRenderer.js`):**
   * Obtains direct `Float32Array` views of the 6 faces (`u_wind`, `v_wind`, `sdf_coast`, `topo_h`) via `engine.getFaceFieldView(faceId, fieldName)`.
   * Uploads the 6 faces into WebGL2 `TEXTURE_2D_ARRAY` objects (`gl.texSubImage3D`) every simulation tick without allocating temporary JS arrays.
3. **Real-Time Möbius Chart Shader (`web/shaders/conformal_map.frag`):**
   * Receives camera uniforms (`u_ship_z0`, `u_heading`, `u_zoom`).
   * Maps screen pixel $w$ through the inverse Möbius transformation to stereographic $z \in \mathbb{C}$, then onto $S^2$, selects the dominant cube face, evaluates the inverse Rančić polynomial to obtain $(u, v)$, and samples the `TEXTURE_2D_ARRAY` layers to render crisp SDF coastlines (`smoothstep`), bathymetry contours, and animated wind streamlines.
4. **Age of Discovery Controls:**
   * **Navigation Mode:** Click to plot a rhumb line (constant compass bearing, straight in local conformal space) or a great-circle route.
   * **Sailing Physics:** Queries `engine.sampleShipEnvironment(lat, lon)` from C++ to compute vessel speed from wind angle, ocean current drift, and hull polar curves.

---

## 7. Automated GitHub Pages Deployment

### A. GitHub Actions Workflow (`.github/workflows/deploy.yml`)
```yaml
name: Build Wasm & Deploy to GitHub Pages

on:
  push:
    branches: [ main ]
  workflow_dispatch:

permissions:
  contents: write

jobs:
  build-and-deploy:
    runs-on: ubuntu-latest
    steps:
      - name: Checkout Repository
        uses: actions/checkout@v4

      - name: Setup Emscripten SDK
        uses: mymindstorm/setup-emsdk@v14
        with:
          version: 3.1.64

      - name: Compile C++ Engine to WebAssembly
        run: |
          emcmake cmake -B build_wasm -DCMAKE_BUILD_TYPE=Release
          cmake --build build_wasm --parallel

      - name: Assemble Static Site Bundle
        run: |
          mkdir -p dist/js
          cp -r web/* dist/
          cp -r assets dist/assets
          cp build_wasm/engine.js dist/js/engine.js
          cp build_wasm/engine.wasm dist/js/engine.wasm

      - name: Deploy to GitHub Pages
        uses: peaceiris/actions-gh-pages@v4
        with:
          github_token: ${{ secrets.GITHUB_TOKEN }}
          publish_dir: ./dist
```

### B. GitHub Deployment Checklist
1. **Pages Configuration:** In the GitHub repository, navigate to **Settings $\rightarrow$ Pages $\rightarrow$ Build and deployment**, set **Source** to **Deploy from a branch**, and select the `gh-pages` branch (`/ (root)`).
2. **Relative Asset Paths:** Ensure all paths in `web/index.html` and `web/js/main.js` use relative prefixes (`./js/engine.js`, `./assets/...`) so the app resolves properly under `https://<user>.github.io/<repo>/`.
3. **Single-Threaded SIMD Wasm:** Keep `-pthread` disabled unless using a Cross-Origin Isolation service worker, as GitHub Pages does not allow custom `COOP`/`COEP` HTTP headers required for `SharedArrayBuffer`. Single-threaded Wasm with `-msimd128` runs natively across all browsers with zero header configuration.

---

## 8. Phased Development Schedule

| Phase | Milestone | Key Deliverables & Acceptance Criteria |
| :--- | :--- | :--- |
| **Phase 1** | **Conformal Atlas & Halo Exchange** | Implement `ConformalCube` and `HaloExchange` in C++20. Verify conformal angle preservation and $<10^{-6}$ vector rotation error across all 12 cube seams via native `ctest`. |
| **Phase 2** | **Earth Data Compression** | Build `tools/build_earth_assets.cpp` to convert global DEM & shoreline vectors into `coastline_sdf.bin` (<2 MB) and `topo_sh_l128.json` (<300 KB). |
| **Phase 3** | **Atmospheric Circulation Solver** | Implement RK3 Shallow Water + thermal forcing in `ShallowWater.cpp`. Validate Hadley cells, Coriolis deflection, and trade wind belts. |
| **Phase 4** | **WebAssembly & WebGL2 Runner** | Compile with Emscripten (`wasm_bindings.cpp`), build `web/index.html`, and implement the real-time Möbius + SDF fragment shader. |
| **Phase 5** | **Age of Discovery & CI/CD** | Add ship sailing physics, fog-of-war discovery mechanics, scenario selector from `earth_params.json`, and enable `.github/workflows/deploy.yml`. |