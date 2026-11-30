#include "atlas/ConformalCube.hpp"
#include "codec/QuadtreeSDF.hpp"
#include "codec/SphericalHarm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>

namespace {
bool near(float a, float b, float tol = 1e-3f) {
    return std::fabs(a - b) <= tol;
}
} // namespace

int main() {
    // 1. SphericalHarm round-trip on a smooth zonal + sectoral test function
    auto smooth_fn = [](const Vec3& p) -> float {
        return 1000.0f * p.y + 500.0f * (p.x * p.x - p.z * p.z) - 250.0f;
    };

    SphericalHarm sh;
    sh.projectFromFunction(smooth_fn, 8, 64, 128);

    const std::string json = sh.toJSON(4);
    SphericalHarm sh_loaded;
    if (!sh_loaded.loadFromJSON(json)) {
        std::cerr << "SphericalHarm JSON round-trip failed\n";
        return EXIT_FAILURE;
    }

    const Vec3 probe = normalized({0.4f, 0.7f, -0.5f});
    const float expected = smooth_fn(probe);
    const float actual = sh_loaded.evaluate(probe);
    if (!near(expected, actual, 2.0f)) {
        std::cerr << "SphericalHarm evaluation mismatch: expected=" << expected
                  << " actual=" << actual << "\n";
        return EXIT_FAILURE;
    }

    // 2. QuadtreeSDF culling and binary round-trip
    ConformalCube cube(32, 2);
    auto equator_sdf = [](const Vec3& p) -> float {
        return p.y * 6371000.0f;
    };

    QuadtreeSDF sdf;
    if (!sdf.buildFromFunction(cube, equator_sdf, 3, 16, 250000.0f)) {
        std::cerr << "QuadtreeSDF build failed\n";
        return EXIT_FAILURE;
    }

    // Total possible tiles at depth 3 across 6 faces = 6 * 64 = 384.
    // Equator band should prune polar faces/regions significantly.
    if (sdf.tiles().empty() || sdf.tiles().size() >= 384) {
        std::cerr << "QuadtreeSDF pruning check failed: leaf_tiles=" << sdf.tiles().size() << "\n";
        return EXIT_FAILURE;
    }

    const std::string tmp_bin = "test_coastline.bin";
    if (!sdf.saveToFile(tmp_bin)) {
        std::cerr << "QuadtreeSDF saveToFile failed\n";
        return EXIT_FAILURE;
    }

    QuadtreeSDF sdf_loaded;
    if (!sdf_loaded.loadFromFile(tmp_bin)) {
        std::cerr << "QuadtreeSDF loadFromFile failed\n";
        return EXIT_FAILURE;
    }
    std::filesystem::remove(tmp_bin);

    sh_loaded.reconstructToCube(cube);
    // Set topo_h sign to match equator_sdf for pruned regions
    for (int f = 0; f < 6; ++f) {
        ChartFace& face = cube.face(f);
        for (int iv = 0; iv < face.stride; ++iv) {
            for (int iu = 0; iu < face.stride; ++iu) {
                const float u = 2.0f * static_cast<float>(iu - face.halo) / static_cast<float>(face.N - 1) - 1.0f;
                const float v = 2.0f * static_cast<float>(iv - face.halo) / static_cast<float>(face.N - 1) - 1.0f;
                face.topo_h[face.index(iu, iv)] = cube.mapToSphere(f, u, v).y;
            }
        }
    }

    sdf_loaded.decompressToCube(cube);

    // Check face 2 (+Y north pole) is positive band and face 3 (-Y south pole) is negative band
    const ChartFace& north = cube.face(2);
    const ChartFace& south = cube.face(3);
    const float north_center = north.sdf_coast[north.index(north.halo + north.N / 2, north.halo + north.N / 2)];
    const float south_center = south.sdf_coast[south.index(south.halo + south.N / 2, south.halo + south.N / 2)];
    if (north_center <= 0.0f || south_center >= 0.0f) {
        std::cerr << "QuadtreeSDF polar sign check failed: north=" << north_center
                  << " south=" << south_center << "\n";
        return EXIT_FAILURE;
    }

    // Check equator region on face 0 (+X) matches ground-truth SDF within quantization/interpolation error
    const ChartFace& eq = cube.face(0);
    const int iu_mid = eq.halo + eq.N / 2;
    const int iv_mid = eq.halo + eq.N / 2;
    const float u_mid = 2.0f * static_cast<float>(iu_mid - eq.halo) / static_cast<float>(eq.N - 1) - 1.0f;
    const float v_mid = 2.0f * static_cast<float>(iv_mid - eq.halo) / static_cast<float>(eq.N - 1) - 1.0f;
    const float eq_expected = std::clamp(equator_sdf(cube.mapToSphere(0, u_mid, v_mid)), -250000.0f, 250000.0f);
    const float eq_val = eq.sdf_coast[eq.index(iu_mid, iv_mid)];
    if (std::fabs(eq_val - eq_expected) > 5000.0f) {
        std::cerr << "QuadtreeSDF equator check failed: eq_val=" << eq_val
                  << " expected=" << eq_expected << "\n";
        return EXIT_FAILURE;
    }

    // 3. Verify generated compressed assets if present in repository
    const std::filesystem::path sh_asset = "assets/compressed/topo_sh_l128.json";
    const std::filesystem::path sdf_asset = "assets/compressed/coastline_sdf.bin";
    if (std::filesystem::exists(sh_asset) && std::filesystem::exists(sdf_asset)) {
        const auto sh_size = std::filesystem::file_size(sh_asset);
        const auto sdf_size = std::filesystem::file_size(sdf_asset);
        if (sh_size >= 300 * 1024 || sdf_size >= 2 * 1024 * 1024) {
            std::cerr << "Compressed asset size budget exceeded: sh=" << sh_size
                      << " sdf=" << sdf_size << "\n";
            return EXIT_FAILURE;
        }
        SphericalHarm earth_sh;
        QuadtreeSDF earth_sdf;
        if (!earth_sh.loadFromFile(sh_asset.string()) || !earth_sdf.loadFromFile(sdf_asset.string())) {
            std::cerr << "Failed to load generated Earth assets\n";
            return EXIT_FAILURE;
        }
        if (earth_sh.lMax() != 128 || earth_sdf.tiles().empty()) {
            std::cerr << "Unexpected Earth asset metadata\n";
            return EXIT_FAILURE;
        }
    }

    std::cout << "Phase 2 codec tests passed\n";
    return EXIT_SUCCESS;
}
